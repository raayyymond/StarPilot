"""Fusion of the estimators into one rotation R_VB per pod with honest sigmas (design 7.1-7.3, revision 4).  No joint filter: one quantity,
one rule.

  roll    inverse-variance mean of A1 and G; floor 1.5 deg (A1 alone), 1.0 deg once G is in
  pitch   B from 3 pair blocks (floor 0.5), else A1 (floor 0.9)         sigma = sqrt(floor^2 + s^2 / n)
  yaw     B likewise (floor 0.6), else A1 (floor 1.0)
          s = max(1.0 deg, 1.48 MAD) of the A1 mini-blocks, max(0.3 deg, 1.48 MAD) of the lane pairs, n = blocks in the ring.
The floors are bias terms and are never divided by sqrt(n).  Everything is kept in the comma device frame W (R_WB) and turned into V with
the comma's current calibration when it is used.

NOTHING HERE RAISES A "MOVED" EVENT.  That is the facade's job, from exactly three physical triggers (7.3 M1-M3).  A block that disagrees
with its ring is tracked: T_k = max(floor_k, 3 x 1.48 MAD of the ring), floors 3.0 (A1) / 2.5 (A2) / 1.0 (B pairs, 2.0 single) deg.  One
block beyond T_k is set aside; two in a row inflate the sigma of the axes the source observes to hypot(sigma, |step|) (`sourcesDisagree`);
three in a row that agree with each other re-centre the ring on them; a block inside T_k ends the disagreement.  No progress is reset.

Remount mode (link-up with a stored calibration, or after a "moved" event): a BASE rotation whose yaw is unverified (sigma 45 deg: range 0)
until fresh evidence agrees with it: 2 fresh A1 mini-blocks give the yaw with A1's own sigma; where A1 has no evidence two heading blocks
within 4 deg -> 4 deg, four within 2 deg -> 2 deg; three lane pairs within 1 deg of it -> B's own sigma.  Counts are FRESH ones only.
"""
from dataclasses import dataclass, field
import math

import numpy as np

from . import rot
from .imu_align import wrap

D = math.pi / 180.0
# ---- thresholds (deg unless said)
FLOOR = {"roll_a1": 1.5, "roll_g": 1.25, "roll_fused": 1.0, "pitch_a1": 0.9, "yaw_a": 1.0, "pitch_b": 0.5, "yaw_b": 0.6, "prelim": 5.0,
         "design_lens": 1.0}
SCATTER_MIN = {"a1": 1.0, "b": 0.3}
RING_FLOOR = {"a1": 3.0, "a2": 2.5, "b": 1.0}
ROLL_SOURCES_DISAGREE_DEG = 3.0 * math.hypot(1.5, 1.25)       # |roll_A1 - roll_G| beyond this: `sourcesDisagree` (design 3.4: 5.9 deg)
A1_AGREE_DEG = 3.0                                           # the first two mini-blocks must agree within this
HEADING_MOVED_DEG = 3.0                                      # M1: a fresh A1 heading this far from the stored one
YAW_UNVERIFIED_DEG = 45.0
VISION_DISAGREE_DEG = 12.0
NEED = {"a1": 2, "a2": 1, "b": 3}
KEEP = {"a1": 60, "a2": 20, "b": 50}
REMOUNT_B_AGREE_DEG = 1.0
TIER_LOOSE = (2, 4.0)                            # (blocks, tolerance deg) -> sigma 4 deg
TIER_TIGHT = (4, 2.0)                            # -> sigma 2 deg
KNOCK_CLEAR = {"a1": 2, "b": 3}                  # fresh agreeing blocks that end the yaw inflation after an applied tilt


class Ring:
  """rolling block store.  `offer(value, cen, dist)`: cen(items) -> centre, dist(centre, value) -> angle (rad).  -> 'ok' | 'outlier' |
  'disagree' | 'recentre'.  `disagree` (rad) is the present step while two or more blocks in a row are beyond T_k, else 0."""

  def __init__(self, need, keep, floor_deg, tol_deg=None):
    self.need, self.keep, self.floor = need, keep, floor_deg * D
    self.tol = (tol_deg if tol_deg is not None else floor_deg) * D
    self.clear()

  def clear(self):
    self.items, self.pending, self.cand, self.disagree = [], [], [], 0.0

  @property
  def count(self):
    return len(self.items)

  def threshold(self, cen, dist):
    c = cen(self.items)
    devs = [dist(c, i) for i in self.items]
    return max(self.floor, 3.0 * 1.48 * float(np.median(devs))), c

  def offer(self, value, cen, dist):
    n = len(self.items)
    if n < self.need:                                          # building: the first `need` blocks must agree
      if n == 0:
        self.items = [value]
        return "ok"
      if dist(cen(self.items), value) <= self.tol:
        self.items.append(value)
        self.cand = []
        return "ok"
      for x in self.cand:
        if dist(cen([x]), value) <= self.tol:
          self.items, self.cand = [x, value], []
          return "ok"
      self.cand = (self.cand + [value])[-4:]
      return "outlier"
    t, c = self.threshold(cen, dist)
    d = dist(c, value)
    if d <= t:
      self.items.append(value)
      del self.items[:-self.keep]
      self.pending, self.disagree = [], 0.0
      return "ok"
    self.pending = (self.pending + [value])[-3:]
    if len(self.pending) == 1:
      return "outlier"
    self.disagree = d
    if len(self.pending) >= 3 and all(dist(cen([self.pending[0]]), p) <= t for p in self.pending[1:]):
      self.items, self.pending, self.disagree = list(self.pending), [], 0.0
      return "recentre"
    return "disagree"


def _rot_cen(items):
  """Huber IRLS mean of rotations: scale s = 1.48 MAD (>= 1.0 deg), k = 1.5 s"""
  if len(items) < 3:
    return rot.chordal_mean(items)
  c = rot.chordal_mean(items)
  for _ in range(3):
    d = np.array([rot.angle(c.T @ r) for r in items])
    s = max(SCATTER_MIN["a1"] * D, 1.48 * float(np.median(d)))
    c = rot.chordal_mean(items, np.minimum(1.0, 1.5 * s / np.maximum(d, 1e-9)))
  return c


def _rot_dist(c, v):
  return rot.angle(c.T @ v)


def irls_mean(a, k=1.5, floor_deg=0.15, iters=5):
  """Huber IRLS mean of the rows of a (N, 2) array of small angles (rad): scale = max(floor, 1.48 MAD) per call, k x scale"""
  a = np.asarray(a, float)
  m = np.median(a, axis=0)
  for _ in range(iters):
    d = np.linalg.norm(a - m, axis=1)
    scale = max(floor_deg * D, 1.48 * float(np.median(d)))
    w = np.minimum(1.0, k * scale / np.maximum(d, 1e-12))
    m = (a * w[:, None]).sum(0) / w.sum()
  return m


def _angles(r_vb, d_b, sign, chi):
  """(azimuth + heading in lane, elevation) of the road direction in V under the attitude r_vb; zero for a perfect estimate"""
  m = (r_vb @ d_b) * sign
  return np.array([math.atan2(m[1], m[0]) + chi, math.atan2(m[2], math.hypot(m[0], m[1]))])


def _yaw_mean(ys):
  ys = np.asarray(ys, float)
  return math.atan2(np.sin(ys).mean(), np.cos(ys).mean())


@dataclass
class Estimate:
  r_vb: np.ndarray = None
  r_wb: np.ndarray = None            # pre-B rotation in W (what the rings and the store hold), None without any evidence
  sigma: np.ndarray = None           # roll, pitch, yaw (rad)
  source: str = "none"               # none | prelim | a1 | base
  b_active: bool = False
  vision_disagrees: bool = False
  yaw_tier: str = ""
  g_active: bool = False             # the gravity roll G is fused in
  roll_disagree: bool = False        # A1 and G differ by more than 3 sigma
  sources_disagree: bool = False     # a source used in this estimate disagrees with its ring (inflated sigma) or A1 with G
  a1_scatter_deg: float = 0.0
  b_scatter_deg: float = 0.0


class Fusion:
  def __init__(self, design_lens=False):
    self.design_lens = design_lens
    self.mount_events = 0
    self.reset()

  def reset(self):
    self.a1 = Ring(NEED["a1"], KEEP["a1"], RING_FLOOR["a1"], A1_AGREE_DEG)
    self.a2 = Ring(NEED["a2"], KEEP["a2"], RING_FLOOR["a2"])
    self.bp = Ring(NEED["b"], KEEP["b"], RING_FLOOR["b"])  # lane PAIR blocks: (pod direction m in B, heading in lane)
    self.singles = 0
    self.base = None                # remount mode: dict(r_wb, sigma (rad, 3), n_a1, n_a2, link)
    self.rm_loose, self.rm_tight, self.rm_pend = 0, 0, None
    self.knock, self.knock_fresh = 0.0, {"a1": 0, "b": 0}

  # ------------------------------------------------------------------ block input
  def _knock_block(self, kind, res):
    if self.knock > 0:
      if res == "recentre":
        self.knock = 0.0
      elif res == "ok":
        self.knock_fresh[kind] += 1
        if self.knock_fresh[kind] >= KNOCK_CLEAR[kind]:
          self.knock = 0.0

  def add_a1(self, r_wb, r_vw):
    """a gyro mini-block (a W-frame rotation).  -> 'ok' | 'outlier' | 'disagree' | 'recentre' | 'moved' (M1: the link-up base's heading is
    more than 3 deg from the fresh A1 heading: the stored calibration is dropped)"""
    res = self.a1.offer(r_wb, _rot_cen, _rot_dist)
    self._knock_block("a1", res)
    if self.a1.count >= NEED["a1"] and self.base is not None:
      base, self.base = self.base, None
      self.rm_loose = self.rm_tight = 0
      if base.get("link"):
        yaw = lambda r: rot.to_euler(r_vw @ r)[2]
        if abs(wrap(yaw(_rot_cen(self.a1.items)) - yaw(base["r_wb"]))) > HEADING_MOVED_DEG * D:
          return "moved"
    return res

  def add_a2(self, r_wb, r_vw):
    """a heading block (a W-frame rotation; its yaw in V is what counts).  -> 'ok' | 'outlier' | 'disagree' | 'recentre'"""
    yaw = lambda r: rot.to_euler(r_vw @ r)[2]
    cen = lambda items: _yaw_mean([yaw(i) for i in items[-3:]])          # centre: the last 3 blocks (a yaw, rad)
    dist = lambda c, v: abs(wrap(yaw(v) - c))
    res = self.a2.offer(r_wb, cen, dist)
    if self.base is not None:
      dev = abs(wrap(yaw(r_wb) - yaw(self.base["r_wb"])))
      if dev <= TIER_TIGHT[1] * D:
        self.rm_loose, self.rm_tight, self.rm_pend = self.rm_loose + 1, self.rm_tight + 1, None
      elif dev <= TIER_LOOSE[1] * D:
        self.rm_loose, self.rm_tight, self.rm_pend = self.rm_loose + 1, 0, None
      else:
        self.rm_loose = self.rm_tight = 0                 # a disagreeing block restarts the count: it never raises an event
    return res

  def add_pair(self, m_b, chi, r_vw):
    """one lane PAIR block: m_b = the pod's road direction in B (forward), chi = heading in lane (rad)"""
    r0 = self._r_wb0()[0]
    if r0 is None:
      self.bp.items.append((m_b, chi))
      del self.bp.items[:-self.bp.keep]
      return "ok"
    r_vb = r_vw @ r0
    ang = lambda v: _angles(r_vb, v[0], 1.0, v[1])
    cen = lambda items: irls_mean([ang(i) for i in items])
    dist = lambda c, v: float(np.linalg.norm(ang(v) - c))
    res = self.bp.offer((m_b, chi), cen, dist)
    self._knock_block("b", res)
    return res

  def add_single(self):
    self.singles += 1

  # ------------------------------------------------------------------ mount handling
  def apply_tilt(self, q_w):
    """a tilt change measured by A3 (rotation Q in W): applied to everything, the rings included.  The yaw sigma carries the applied tilt
    until fresh blocks agree (a knock that tilts usually also turns: design 7.3)"""
    r0 = self._r_wb0()[0]
    self.a1.items = [q_w @ r for r in self.a1.items]
    self.a2.items = [q_w @ r for r in self.a2.items]
    if r0 is not None:                                     # the road direction in B changes with the pod: d_B' = R'^T R d_B
      m = r0.T @ q_w.T @ r0
      self.bp.items = [(m @ d, chi) for d, chi in self.bp.items]
    for ring in (self.a1, self.a2, self.bp):
      ring.pending, ring.cand, ring.disagree = [], [], 0.0
    if self.base is not None:
      self.base["r_wb"] = q_w @ self.base["r_wb"]
    self.knock = math.hypot(self.knock, rot.angle(q_w))
    self.knock_fresh = {"a1": 0, "b": 0}

  def mount_event(self, r_wb_current, sigma_current):
    """a "moved" event (M2, M3): remount mode from the current estimate: the yaw is unverified, the fresh blocks are the evidence"""
    n = dict(n_a1=self.a1.count, n_a2=self.a2.count)
    self.a1.clear(), self.a2.clear(), self.bp.clear()
    self.rm_loose = self.rm_tight = 0
    self.rm_pend = None
    self.knock, self.knock_fresh = 0.0, {"a1": 0, "b": 0}
    self.base = None if r_wb_current is None else dict(r_wb=r_wb_current.copy(), sigma=np.array(sigma_current, float), link=False, **n)

  def new_mount(self):
    """the evidence says the stored / base rotation is wrong: drop it, the fresh blocks are the calibration"""
    self.base = None
    self.rm_loose = self.rm_tight = 0
    self.rm_pend = None
    self.bp.clear()

  def restore(self, r_wb, sigma, n_a1, n_a2):
    """link-up with a stored calibration"""
    self.reset()
    self.base = dict(r_wb=np.asarray(r_wb, float), sigma=np.array(sigma, float), n_a1=n_a1, n_a2=n_a2, link=True)

  # ------------------------------------------------------------------ outputs
  def counts(self, stored=False):
    """have counts: FRESH blocks (remount mode never shows stored counts); stored=True for the record to persist"""
    b = self.base if stored else None
    return dict(a1=max(self.a1.count, b["n_a1"] if b else 0), a2=max(self.a2.count, b["n_a2"] if b else 0),
                bf=self.bp.count, br=self.bp.count, pairs=self.bp.count)

  def _r_wb0(self):
    """(pre-B rotation in W, source)"""
    if self.a1.count >= NEED["a1"]:
      return _rot_cen(self.a1.items), "a1"
    if self.base is not None:
      return self.base["r_wb"], "base"
    if self.a1.count:
      return _rot_cen(self.a1.items), "a1"
    return None, "none"

  def estimate(self, r_vw, prelim_wb=None, g_b=None):
    """g_b: the pod's gravity direction in B from `GravityRoll.vector()` (None until it has its 10 blocks): roll is the inverse-variance
    mean of A1 and G (design 3.4)"""
    est = Estimate()
    r_wb0, src = self._r_wb0()
    if r_wb0 is None:
      prelim = rot.chordal_mean(self.a2.items) if self.a2.count else prelim_wb
      if prelim is not None:
        r_wb0, src = prelim, "prelim"
    if r_wb0 is None:
      est.sigma = np.full(3, FLOOR["prelim"] * D)
      return est
    est.r_wb, est.source = r_wb0, src
    # ---- sigmas of the pre-B rotation
    a1_ok = src == "a1" and self.a1.count >= NEED["a1"]
    if a1_ok:
      devs = [rot.angle(r_wb0.T @ r) for r in self.a1.items]
      s = max(SCATTER_MIN["a1"], 1.48 * float(np.median(devs)) / D)             # deg
      est.a1_scatter_deg = s
      k = s / math.sqrt(self.a1.count)
      roll, pitch, yaw = math.hypot(FLOOR["roll_a1"], k), math.hypot(FLOOR["pitch_a1"], k), math.hypot(FLOOR["yaw_a"], k)
    elif src == "base":
      roll, pitch, _ = np.degrees(self.base["sigma"])
      yaw, est.yaw_tier = self._yaw_tier()
    else:                                                   # prelim, or a single A1 block
      roll = pitch = yaw = FLOOR["prelim"]
    r_vb = r_vw @ r_wb0
    # ---- lane direction
    n_b = self.bp.count
    full = n_b >= NEED["b"]
    if full:
      a = np.array([_angles(r_vb, d, 1.0, chi) for d, chi in self.bp.items])
      az, el = irls_mean(a)
      scat = np.linalg.norm(a - np.array([az, el]), axis=1)
      far = math.degrees(math.hypot(az, el))
      if far > VISION_DISAGREE_DEG:
        est.vision_disagrees = True
      elif src == "base" and max(abs(az), abs(el)) > REMOUNT_B_AGREE_DEG * D:
        pass                                               # the stored rotation and the lane pairs disagree: no verification from B
      else:
        r_vb = rot.rot_y(el) @ rot.rot_z(-az) @ r_vb
        s = max(SCATTER_MIN["b"], math.degrees(1.48 * float(np.median(scat))))   # deg: scatter of the pair blocks, never below 0.3 deg
        est.b_scatter_deg = s
        k = s / math.sqrt(n_b)
        pitch, yaw = math.hypot(FLOOR["pitch_b"], k), math.hypot(FLOOR["yaw_b"], k)
        est.b_active, est.yaw_tier = True, "b"
    if g_b is not None and src in ("a1", "base"):
      gv = r_vb @ np.asarray(g_b, float)
      beta = math.atan2(gv[1], gv[2])                       # roll still to be applied for the pod's gravity to read straight up in V
      w_g = (1 / FLOOR["roll_g"] ** 2) / (1 / FLOOR["roll_a1"] ** 2 + 1 / FLOOR["roll_g"] ** 2)
      if abs(beta) > ROLL_SOURCES_DISAGREE_DEG * D:
        est.roll_disagree = est.sources_disagree = True     # A1 and G disagree beyond 3 sigma: sigma = the difference
        roll = math.hypot(roll, abs(beta) / D)
      else:
        r_vb = rot.rot_x(w_g * beta) @ r_vb
        scatter = math.sqrt(max(roll * roll - FLOOR["roll_a1"] ** 2, 0.0))        # the evidence term of A1's roll sigma
        roll = math.hypot(FLOOR["roll_fused"], scatter)                          # 1.0 deg floor once G is in
      est.g_active = True
    # ---- ring disagreement of the sources used here, and the applied-tilt inflation
    if a1_ok and self.a1.disagree > 0:
      st = self.a1.disagree / D
      roll = math.hypot(roll, st)
      est.sources_disagree = True
      if not est.b_active:
        pitch, yaw = math.hypot(pitch, st), math.hypot(yaw, st)
    if est.b_active and self.bp.disagree > 0:
      st = self.bp.disagree / D
      pitch, yaw = math.hypot(pitch, st), math.hypot(yaw, st)
      est.sources_disagree = True
    if src == "prelim" and self.a2.disagree > 0:
      yaw = math.hypot(yaw, self.a2.disagree / D)
      est.sources_disagree = True
    if self.knock > 0:
      yaw = math.hypot(yaw, self.knock / D)
    if self.design_lens:
      pitch, yaw = max(pitch, FLOOR["design_lens"]), max(yaw, FLOOR["design_lens"])
    est.r_vb, est.sigma = r_vb, np.array([roll, pitch, yaw]) * D
    return est

  def _yaw_tier(self):
    """-> (yaw sigma deg, tier name) from the fresh heading blocks in remount mode (the lane tier is decided in estimate())"""
    if self.rm_tight >= TIER_TIGHT[0]:
      return TIER_TIGHT[1], "a2_2"
    if self.rm_loose >= TIER_LOOSE[0]:
      return TIER_LOOSE[1], "a2_4"
    return YAW_UNVERIFIED_DEG, "unverified"
