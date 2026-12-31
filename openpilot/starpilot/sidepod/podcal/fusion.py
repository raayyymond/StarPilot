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

Link-up and "moved" events leave nothing behind here: the facade calls reset() and everything is learned afresh (design 7.3,
revision 4.1: no stored heading, no re-mount tiers).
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
VISION_DISAGREE_DEG = 12.0
NEED = {"a1": 2, "a2": 1, "b": 3}
KEEP = {"a1": 15, "a2": 20, "b": 50}              # [4.3 D7] the A1 ring keeps 15 mini-blocks (5 minutes), was 60 (20 minutes)
KNOCK_CLEAR = {"a1": 2, "b": 3}                  # fresh agreeing blocks that end the yaw inflation after an applied tilt
KNOCK_RECENTRE_DEG = 0.5                         # an applied tilt this large (a knock, not a bump) is followed by a yaw that the old ring does not know:
#                                                  the rings are RE-CENTRED on the fresh blocks (the old ones are only a fallback until then)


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
  source: str = "none"               # none | prelim | a1
  b_active: bool = False
  b_pitch: bool = False              # DPR4B: pitch from B (also while B's yaw is stale after a knock)
  vision_disagrees: bool = False
  yaw_tier: str = ""
  g_active: bool = False             # the gravity roll G is fused in
  roll_disagree: bool = False        # A1 and G differ by more than 3 sigma
  sources_disagree: bool = False     # a source used in this estimate disagrees with its ring (inflated sigma) or A1 with G
  sigma_settled: np.ndarray = None   # sigma without the pending-tilt transient (what the range ceiling is judged against)
  sigma_rss: np.ndarray = None       # [4.3 D2] sigma WITHOUT the measured steps: what the range root-sums (rad)
  bias: np.ndarray = None            # [4.3 D2] the measured, uncorrected steps per axis (roll, pitch, yaw, rad): ring-disagreement steps and the pending tilt
  sigma_settled_rss: np.ndarray = None
  sigma_unwatched: np.ndarray = None  # sigma without the knock watches' addition; `estimate` always sets it (None: an Estimate built elsewhere)
  r_vb_motion: np.ndarray = None     # r_vb as the motion sensors alone give it (before the lane direction) ...
  sigma_motion: np.ndarray = None    # ... and its `bare_sigma` (rad).  What `lane_range` judges: it must not depend on what the lanes say

  @property
  def bare_sigma(self):
    """what the mount bands and the stored record read: a knock watch only lowers the range"""
    return self.sigma if self.sigma_unwatched is None else self.sigma_unwatched
  bias_settled: np.ndarray = None    # the same without the pending tilt (the ceiling)
  a1_scatter_deg: float = 0.0
  b_scatter_deg: float = 0.0


class Fusion:
  def __init__(self, design_lens=False, optics_sigma_deg=None):
    self.design_lens = design_lens
    self.optics_sigma_deg = optics_sigma_deg     # stated uncertainty of the lens and camera angles (deg): replaces the design-lens floor
    self.mount_events = 0
    self.reset()

  def reset(self):
    self.a1 = Ring(NEED["a1"], KEEP["a1"], RING_FLOOR["a1"], A1_AGREE_DEG)
    self.a2 = Ring(NEED["a2"], KEEP["a2"], RING_FLOOR["a2"])
    self.bp = Ring(NEED["b"], KEEP["b"], RING_FLOOR["b"])  # lane PAIR blocks: (pod direction m in B, heading in lane)
    self.singles = 0
    self.kn = {"a1": 0.0, "b": 0.0}                 # rad of yaw inflation per source: what the last applied tilts say the ring does not know
    self.kn_big = {"a1": False, "b": False}
    self.kn_count = {"a1": 0, "b": 0}
    self.knock_fresh = {"a1": [], "b": []}
    self.pending_tilt = 0.0                         # DP4 F4: rad, a tilt change seen by A3 and not applied yet
    self.watch_phi = 0.0                            # rad, the largest turn a knock watch (W1, W2) sees now
    self.a1_step_w, self.bp_step = np.zeros(3), np.zeros(2)     # DPR4B: the last ring step per axis (A1: W rotation vector; B: azimuth, elevation)
    self.s1_phi = 0.0                              # rad: S1 (design 7.3): the pod turned at rest by this much; every sigma carries it while it is set

  # ------------------------------------------------------------------ block input
  @property
  def knock(self):
    """the largest open yaw inflation of any source (rad)"""
    return max(self.kn.values())

  @property
  def knock_effective(self):
    """the yaw inflation the published sigma carries: B's while B drives the yaw, else A1's (rad)"""
    b_stale = self.kn_big["b"] and not self.kn_big["a1"] and self.a1.count >= NEED["a1"]
    return self.kn["b"] if (self.bp.count >= NEED["b"] and not b_stale) else self.kn["a1"]

  @knock.setter
  def knock(self, v):
    self.kn = {"a1": float(v), "b": float(v)}
    self.kn_big = {"a1": False, "b": False}

  def _knock_block(self, kind, res, value, ring, cen, dist):
    """the yaw inflation of a source that follows an applied tilt ends when fresh blocks of THAT source agree.  A small tilt (a bump): 2 fresh
    A1 / 3 fresh pair blocks inside the ring's tolerance.  A knock (>= 0.5 deg): the fresh blocks must agree with EACH OTHER and then replace
    the ring (the old ring does not know the yaw the knock added; B's lane pairs are the only source that sees it to 0.6 deg); until then the
    old ring serves with the inflated sigma."""
    if self.kn[kind] <= 0:
      return
    if res == "recentre":
      self.kn[kind], self.kn_big[kind] = 0.0, False
      return
    if not self.kn_big[kind]:
      if res == "ok":
        self.kn_count[kind] += 1
        if self.kn_count[kind] >= KNOCK_CLEAR[kind]:
          self.kn[kind] = 0.0
      return
    fresh = self.knock_fresh[kind]
    fresh.append(value)
    need = KNOCK_CLEAR[kind]
    while len(fresh) >= need:
      last = fresh[-need:]
      c = cen(last)
      if all(dist(c, v) <= ring.tol for v in last):
        ring.items = list(fresh[-ring.keep:])
        ring.pending, ring.cand, ring.disagree = [], [], 0.0
        self.kn[kind], self.kn_big[kind] = 0.0, False
        self.knock_fresh[kind] = []
        return
      fresh.pop(0)

  def add_a1(self, r_wb, r_vw=None):
    """a gyro mini-block (a W-frame rotation).  -> 'ok' | 'outlier' | 'disagree' | 'recentre'.  A fresh A1 heading always stands: it is
    never compared with a stored one (design 7.3)"""
    c0 = _rot_cen(self.a1.items) if self.a1.count >= self.a1.need else None
    res = self.a1.offer(r_wb, _rot_cen, _rot_dist)
    if self.a1.disagree > 0 and c0 is not None:             # DPR4B: the step per axis (W rotation vector), turned into V when used
      self.a1_step_w = rot.to_rotvec(r_wb @ c0.T)
    self._knock_block("a1", res, r_wb, self.a1, _rot_cen, _rot_dist)
    return res

  def add_a2(self, r_wb, r_vw):
    """a heading block (a W-frame rotation; its yaw in V is what counts).  -> 'ok' | 'outlier' | 'disagree' | 'recentre'"""
    yaw = lambda r: rot.to_euler(r_vw @ r)[2]
    cen = lambda items: _yaw_mean([yaw(i) for i in items[-3:]])          # centre: the last 3 blocks (a yaw, rad)
    dist = lambda c, v: abs(wrap(yaw(v) - c))
    return self.a2.offer(r_wb, cen, dist)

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
    c0 = cen(self.bp.items) if self.bp.count >= self.bp.need else None
    res = self.bp.offer((m_b, chi), cen, dist)
    if self.bp.disagree > 0 and c0 is not None:             # DPR4B: (azimuth, elevation) step, rad
      self.bp_step = np.abs(ang((m_b, chi)) - c0)
    self._knock_block("b", res, (m_b, chi), self.bp, cen, dist)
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
    ang = rot.angle(q_w)
    big = ang >= KNOCK_RECENTRE_DEG * D
    if big:
      for ring in (self.a1, self.a2, self.bp):
        ring.pending, ring.cand, ring.disagree = [], [], 0.0
    else:                                                  # [4.3 D3, P3] a small tilt turns the disagreement evidence like the ring
      for ring in (self.a1, self.a2):
        ring.pending, ring.cand = [q_w @ r for r in ring.pending], [q_w @ r for r in ring.cand]
      if r0 is not None:
        self.bp.pending = [(m @ d, chi) for d, chi in self.bp.pending]
        self.bp.cand = [(m @ d, chi) for d, chi in self.bp.cand]
    for kind in ("a1", "b"):
      if kind == "b" and not self.bp.count:
        continue                                           # no lane pair yet: there is nothing in B's ring that the knock made wrong
      if self.kn_big[kind] and not big:
        # DPR4B: a small applied tilt (A3 noise / a bump: 30-40 per 10 min in the simulator) while a knock's ring replacement is open turns
        # the fresh blocks like the ring; it neither resets their collection nor adds to the open inflation (as built every such tilt
        # cleared the fresh blocks, so 3 fresh pairs rarely survived, and grew the inflation by hypot)
        if kind == "a1":
          self.knock_fresh["a1"] = [q_w @ r for r in self.knock_fresh["a1"]]
        elif r0 is not None:
          self.knock_fresh["b"] = [(m @ d, chi) for d, chi in self.knock_fresh["b"]]
        continue
      self.kn[kind] = math.hypot(self.kn[kind], ang)
      self.kn_big[kind] = self.kn_big[kind] or big
      self.kn_count[kind] = 0
      self.knock_fresh[kind] = []

  def disturb(self, phi, keep_step=False):
    """S1 (design 7.3, 4.2): the pod turned by `phi` (rad) at rest and nobody knows about what axis or whether the tilt has been seen: every
    ring is stale by phi, as after a knock of 0.5 deg or more (the rings are NOT turned: S1 does not know the rotation).
    `keep_step` (S1 and the knock watch W1): a measured disagreement of the sources stays in the sigmas, nothing new has been measured"""
    for ring in (self.a1, self.a2, self.bp):
      ring.pending, ring.cand, ring.disagree = [], [], ring.disagree if keep_step else 0.0
    for kind in ("a1", "b"):
      if kind == "b" and not self.bp.count:
        continue
      self.kn[kind] = math.hypot(self.kn[kind], phi)
      self.kn_big[kind] = self.kn_big[kind] or phi >= KNOCK_RECENTRE_DEG * D
      self.kn_count[kind] = 0
      self.knock_fresh[kind] = []

  # ------------------------------------------------------------------ outputs
  def counts(self):
    """have counts: always the FRESH blocks"""
    return dict(a1=self.a1.count, a2=self.a2.count, bf=self.bp.count, br=self.bp.count, pairs=self.bp.count)

  def _r_wb0(self):
    """(pre-B rotation in W, source)"""
    if self.a1.count >= NEED["a1"]:
      return _rot_cen(self.a1.items), "a1"
    if self.a1.count:
      return _rot_cen(self.a1.items), "a1"
    return None, "none"

  def estimate(self, r_vw, prelim_wb=None, g_b=None, lanes=True):
    """g_b: the pod's gravity direction in B from `GravityRoll.vector()` (None until it has its 10 blocks): roll is the inverse-variance
    mean of A1 and G (design 3.4).  lanes False: as if there were no lane blocks"""
    est = Estimate()
    r_wb0, src = self._r_wb0()
    if r_wb0 is None:
      prelim = rot.chordal_mean(self.a2.items) if self.a2.count else prelim_wb
      if prelim is not None:
        r_wb0, src = prelim, "prelim"
    if r_wb0 is None:
      est.sigma = est.sigma_unwatched = np.full(3, FLOOR["prelim"] * D)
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
    else:                                                   # prelim, or a single A1 block
      roll = pitch = yaw = FLOOR["prelim"]
    r_vb = r_vw @ r_wb0
    # ---- lane direction
    n_b = self.bp.count
    # a knock turned the pod: B's ring still holds the old direction.  Once A1 has re-centred on fresh blocks and B has not, A1 serves the yaw
    # (its ring is the fresher one) until B's own fresh pair blocks agree and replace its ring
    # [4.2] A1 keeps the yaw through later SMALL tilts: B is stale while its own replacement is open and A1's is not (was: while kn["a1"] == 0,
    # which the next small tilt ended)
    b_stale = self.kn_big["b"] and not self.kn_big["a1"] and self.a1.count >= NEED["a1"]
    full = lanes and n_b >= NEED["b"]
    if full:
      a = np.array([_angles(r_vb, d, 1.0, chi) for d, chi in self.bp.items])
      az, el = irls_mean(a)
      scat = np.linalg.norm(a - np.array([az, el]), axis=1)
      far = math.degrees(math.hypot(az, el))
      if far > VISION_DISAGREE_DEG:
        est.vision_disagrees = True
      else:
        s = max(SCATTER_MIN["b"], math.degrees(1.48 * float(np.median(scat))))   # deg: scatter of the pair blocks, never below 0.3 deg
        est.b_scatter_deg = s
        k = s / math.sqrt(n_b)
        if b_stale:                                       # DPR4B: the applied tilt turned B's ring correctly; only its YAW is stale
          r_vb = rot.rot_y(el) @ r_vb                       # pitch from B, yaw stays A1's (the fresher ring)
          pitch = math.hypot(FLOOR["pitch_b"], k)
        else:
          r_vb = rot.rot_y(el) @ rot.rot_z(-az) @ r_vb
          pitch, yaw = math.hypot(FLOOR["pitch_b"], k), math.hypot(FLOOR["yaw_b"], k)
          est.b_active, est.yaw_tier = True, "b"
        est.b_pitch = True
    if g_b is not None and src == "a1":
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
    rss = [roll, pitch, yaw]                                 # [4.3 D2] the same sigmas without the measured steps below (2.2 rule (2): steps add straight)
    bias = np.zeros(3)                                       # [4.4 E2] a YAW entry only: the roll and pitch parts of a step are sigmas (root-summed) below
    step_rss = [0.0, 0.0, 0.0]                               # [4.4 E2] ring steps on the tilt axes (deg): root-summed into the range's sigmas, not part of the ceiling
    # ---- ring disagreement of the sources used here, and the applied-tilt inflation
    # DPR4B: the step of a disagreeing ring inflates each axis by ITS part of the step (design 7.3: "the axes that source observes"), not
    # every axis by the whole angle: a knock's yaw step must not inflate pitch, which dominates the fore-aft budget
    if a1_ok and self.a1.disagree > 0:
      sv = np.abs(r_vw @ self.a1_step_w) / D                # roll, pitch, yaw parts in V, deg
      roll = math.hypot(roll, sv[0])
      step_rss[0] = math.hypot(step_rss[0], sv[0])          # [4.4 E2] a ring step on a tilt axis is not a mount step (A3 applies those): a sigma
      est.sources_disagree = True
      if not est.b_pitch:
        pitch = math.hypot(pitch, sv[1])
        step_rss[1] = math.hypot(step_rss[1], sv[1])
      if not est.b_active:
        yaw = math.hypot(yaw, sv[2])
        bias[2] += sv[2]                                    # the yaw step of the source that serves the yaw: straight (2.2 rule (2))
    if est.b_active and self.bp.disagree > 0:               # [4.4 E2] the ring of B counts only while B serves the yaw (was: or while B serves the pitch)
      st_az, st_el = self.bp_step / D
      pitch = math.hypot(pitch, st_el)
      step_rss[1] = math.hypot(step_rss[1], st_el)
      yaw = math.hypot(yaw, st_az)
      bias[2] += st_az
      est.sources_disagree = True
    if src == "prelim" and self.a2.disagree > 0:
      yaw = math.hypot(yaw, self.a2.disagree / D)
      bias[2] += self.a2.disagree / D
      est.sources_disagree = True
    kn = self.kn["b"] if est.b_active else self.kn["a1"]    # the source that drives the yaw
    rss_kn = list(rss)
    if kn > 0:
      yaw = math.hypot(yaw, kn / D)                          # an allowance for what was NOT measured: root-summed (2.2 rule (3))
      rss_kn[2] = math.hypot(rss[2], kn / D)
    settled = np.array([roll, pitch, yaw])                  # without the transient of a tilt that is seen but not applied yet
    # [4.4 E2] the ceiling is judged on the sigmas with the knock allowance and WITHOUT ring steps and the pending tilt; the published range root-sums the tilt-axis
    # steps, and a measured yaw step at least as large as the knock allowance REPLACES it
    # (the same turn is not counted twice; a smaller step does not stand for the turn, which stays root-summed beside it); `est.sigma` keeps both
    settled_rss, bias_settled = np.array(rss_kn), np.zeros(3)
    rss = [math.hypot(rss[0], step_rss[0]), math.hypot(rss[1], step_rss[1]), rss[2] if bias[2] > 0 and bias[2] >= kn / D else rss_kn[2]]
    if self.pending_tilt > 0:
      pt = self.pending_tilt / D
      roll, pitch, yaw = math.hypot(roll, pt), math.hypot(pitch, pt), math.hypot(yaw, pt)   # a knock that tilts usually also turns
      # [4.3 D2] the 7.3 table (i) (B and G: 7.5 / 6.5 / 5.0 / 3.5 m at p = 0.5 / 1 / 2 / 3 deg) is root-summed on all three axes; read as a straight bias on
      # the two tilt axes it gives 5.5 / 4.5 / 1.5 / 0.5 m.  The numbers of the table win over the sentence of D2 (listed as a mismatch)
      rss[0], rss[1], rss[2] = math.hypot(rss[0], pt), math.hypot(rss[1], pt), math.hypot(rss[2], pt)
    if self.s1_phi > 0:
      sp = self.s1_phi / D
      roll, pitch, yaw = math.hypot(roll, sp), math.hypot(pitch, sp), math.hypot(yaw, sp)
      rss = [math.hypot(x, sp) for x in rss]
    bare = np.array([roll, pitch, yaw])                      # without the knock watches
    if self.watch_phi > 0:                                   # in the published sigmas only, never in the settled ones: gone with the watch
      wp = self.watch_phi / D
      roll, pitch, yaw = math.hypot(roll, wp), math.hypot(pitch, wp), math.hypot(yaw, wp)
      rss = [math.hypot(x, wp) for x in rss]
    floor = self.design_lens and self.optics_sigma_deg is None
    if self.optics_sigma_deg is not None:                    # stated optics: root-summed into every axis of every published set, no floor
      o = self.optics_sigma_deg
      roll, pitch, yaw = math.hypot(roll, o), math.hypot(pitch, o), math.hypot(yaw, o)
      rss = [math.hypot(x, o) for x in rss]
      settled, settled_rss = np.hypot(settled, o), np.hypot(settled_rss, o)
      bare = np.hypot(bare, o)
    if floor:
      pitch, yaw = max(pitch, FLOOR["design_lens"]), max(yaw, FLOOR["design_lens"])
      rss[1], rss[2] = max(rss[1], FLOOR["design_lens"]), max(rss[2], FLOOR["design_lens"])
      settled_rss[1], settled_rss[2] = max(settled_rss[1], FLOOR["design_lens"]), max(settled_rss[2], FLOOR["design_lens"])
    if floor:
      bare[1], bare[2] = max(bare[1], FLOOR["design_lens"]), max(bare[2], FLOOR["design_lens"])
    est.r_vb, est.sigma = r_vb, np.array([roll, pitch, yaw]) * D
    est.sigma_unwatched = bare * D
    est.sigma_settled = settled * D if not floor else np.maximum(settled * D, FLOOR["design_lens"] * D)
    est.sigma_rss, est.bias = np.array(rss) * D, bias * D
    est.sigma_settled_rss, est.bias_settled = settled_rss * D, bias_settled * D
    motion = self.estimate(r_vw, prelim_wb, g_b, lanes=False) if full else est
    est.r_vb_motion, est.sigma_motion = motion.r_vb, motion.bare_sigma
    return est
