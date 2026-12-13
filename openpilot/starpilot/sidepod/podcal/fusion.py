"""Fusion of the estimators into one rotation R_VB per pod with honest sigmas (design 7.1-7.3).  No joint filter: one quantity, one rule.

  roll    A1 only                              sigma sqrt(0.9^2 + scatter^2 / n) deg
  pitch   B when both cameras have >= 6 blocks sqrt(0.5^2 + ...), else A1 sqrt(0.9^2 + ...)
  yaw     B likewise (0.6), else A1 (1.0)      after a mount event / at link-up: by evidence (below)
The floors are bias terms and are never divided by sqrt(n).  Everything is kept in the comma device frame W (R_WB) and turned into V with
the comma's current calibration when it is used.  Rolling blocks as in calibrationd: rings of fixed size, an innovation test at 3 sigma
(one outlier is set aside, two consecutive agreeing outliers are a mount event).

Remount mode (link-up with a stored calibration, or after a mount event): a BASE rotation whose yaw is unverified (sigma 45 deg: range 0)
until fresh evidence agrees with it: two heading blocks within 4 deg -> 4 deg; four within 2 deg -> 2 deg; three lane blocks per camera
within 1 deg of it -> B's own sigma.  A disagreeing block restarts that count; two consecutive disagreeing blocks that agree with each
other are a new mount: the base is dropped.  Three fresh A1 blocks replace the base.
"""
from dataclasses import dataclass
import math

import numpy as np

from . import frames, rot
from .imu_align import wrap

D = math.pi / 180.0
# ---- thresholds (deg unless said)
A1_INNOV, A2_INNOV, B_INNOV = 4.0, 4.0, 0.5      # innovation tests; A1's 4 deg is PROVISIONAL (the design names 0.5 for lane, 4 for heading blocks)
FLOOR = {"roll_a1": 1.5, "roll_g": 1.25, "roll_fused": 1.0, "pitch_a1": 0.9, "yaw_a": 1.0, "pitch_b": 0.5, "yaw_b": 0.6, "prelim": 5.0,
         "design_lens": 1.0}
ROLL_SOURCES_DISAGREE_DEG = 3.0 * math.hypot(1.5, 1.25)       # |roll_A1 - roll_G| beyond this: `sourcesDisagree` (design 3.4: 5.9 deg)
YAW_UNVERIFIED_DEG = 45.0
VISION_DISAGREE_DEG = 12.0
NEED = {"a1": 2, "a2": 1, "b": 3}
KEEP = {"a1": 20, "a2": 20, "b": 50}
REMOUNT_B_NEED, REMOUNT_B_AGREE_DEG = 3, 1.0
TIER_LOOSE = (2, 4.0)                            # (blocks, tolerance deg) -> sigma 4 deg
TIER_TIGHT = (4, 2.0)                            # -> sigma 2 deg


class Ring:
  """rolling block store with the innovation test.  `offer(value, dist)`: dist(items, value) = angle (rad) to the running mean."""

  def __init__(self, need, keep, threshold_deg):
    self.need, self.keep, self.threshold = need, keep, threshold_deg * D
    self.items, self.pending = [], None

  def clear(self):
    self.items, self.pending = [], None

  @property
  def count(self):
    return len(self.items)

  def offer(self, value, dist):
    """-> 'ok' | 'outlier' | 'event'"""
    if len(self.items) >= 2 and dist(self.items, value) > self.threshold:
      if self.pending is not None and dist([self.pending], value) <= self.threshold:
        self.items = [self.pending, value]
        self.pending = None
        return "event"
      self.pending = value
      return "outlier"
    self.pending = None
    self.items.append(value)
    del self.items[:-self.keep]
    return "ok"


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


def _rot_dist(items, v):
  return rot.angle(rot.chordal_mean(items).T @ v)


def _angles(r_vb, d_b, sign, chi):
  """(azimuth + heading in lane, elevation) of the road direction in V under the attitude r_vb; zero for a perfect estimate"""
  m = (r_vb @ d_b) * sign
  return np.array([math.atan2(m[1], m[0]) + chi, math.atan2(m[2], math.hypot(m[0], m[1]))])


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


class Fusion:
  def __init__(self, design_lens=False):
    self.design_lens = design_lens
    self.mount_events = 0
    self.reset()

  def reset(self):
    self.a1 = Ring(NEED["a1"], KEEP["a1"], A1_INNOV)
    self.a2 = Ring(NEED["a2"], KEEP["a2"], A2_INNOV)
    self.bp = Ring(NEED["b"], KEEP["b"], B_INNOV)         # lane PAIR blocks: (pod direction m in B, heading in lane)
    self.singles = 0
    self.base = None                # remount mode: dict(r_wb, sigma (rad, 3), n_a1, n_a2)
    self.rm_loose, self.rm_tight, self.rm_pend = 0, 0, None

  # ------------------------------------------------------------------ block input
  def add_a1(self, r_wb):
    res = self.a1.offer(r_wb, _rot_dist)
    if self.a1.count >= NEED["a1"]:
      self.base = None
    return res

  def add_a2(self, r_wb, r_vw):
    """a heading block (a W-frame rotation; its yaw in V is what counts).  -> 'ok' | 'outlier' | 'event'"""
    yaw = lambda r: rot.to_euler(r_vw @ r)[2]

    def dist(items, v):
      ys = np.array([yaw(i) for i in items])
      return abs(wrap(yaw(v) - math.atan2(np.sin(ys).mean(), np.cos(ys).mean())))

    res = self.a2.offer(r_wb, dist)
    if self.base is None:
      return res
    dev = abs(wrap(yaw(r_wb) - yaw(self.base["r_wb"])))
    if dev <= TIER_TIGHT[1] * D:
      self.rm_loose, self.rm_tight, self.rm_pend = self.rm_loose + 1, self.rm_tight + 1, None
    elif dev <= TIER_LOOSE[1] * D:
      self.rm_loose, self.rm_tight, self.rm_pend = self.rm_loose + 1, 0, None
    else:
      self.rm_loose = self.rm_tight = 0
      if self.rm_pend is not None and abs(wrap(yaw(r_wb) - yaw(self.rm_pend))) <= A2_INNOV * D:
        return "event"                                   # two disagreeing blocks that agree with each other: a new mount
      self.rm_pend = r_wb
    return "event" if res == "event" else res

  def add_pair(self, m_b, chi, r_vw):
    """one lane PAIR block: m_b = the pod's road direction in B (forward), chi = heading in lane (rad)"""
    r0 = self._r_wb0()[0]

    def dist(items, v):
      if r0 is None:
        return 0.0
      r_vb = r_vw @ r0
      mean = np.mean([_angles(r_vb, i[0], 1.0, i[1]) for i in items], 0)
      return float(np.linalg.norm(_angles(r_vb, v[0], 1.0, v[1]) - mean))

    return self.bp.offer((m_b, chi), dist)

  def add_single(self):
    self.singles += 1

  # ------------------------------------------------------------------ mount handling
  def apply_tilt(self, q_w):
    """a tilt change measured by A3 (rotation Q in W): applied to everything, the rings included"""
    r0 = self._r_wb0()[0]
    self.a1.items = [q_w @ r for r in self.a1.items]
    self.a2.items = [q_w @ r for r in self.a2.items]
    if r0 is not None:                                     # the road direction in B changes with the pod: d_B' = R'^T R d_B
      m = r0.T @ q_w.T @ r0
      self.bp.items = [(m @ d, chi) for d, chi in self.bp.items]
      self.bp.pending = None
    self.a1.pending = self.a2.pending = None
    if self.base is not None:
      self.base["r_wb"] = q_w @ self.base["r_wb"]

  def mount_event(self, r_wb_current, sigma_current):
    """enter remount mode from the current estimate: the yaw is unverified, the fresh blocks are the evidence"""
    self.mount_events += 1
    n = dict(n_a1=self.a1.count, n_a2=self.a2.count)
    self.a1.clear(), self.a2.clear()
    self.bp.clear()
    self.rm_loose = self.rm_tight = 0
    self.rm_pend = None
    self.base = None if r_wb_current is None else dict(r_wb=r_wb_current.copy(), sigma=np.array(sigma_current, float), **n)

  def new_mount(self):
    """the evidence says the stored / base rotation is wrong: drop it, calibrate afresh from the blocks that disagreed"""
    self.mount_events += 1
    self.base = None
    self.rm_loose = self.rm_tight = 0
    self.rm_pend = None

  def restore(self, r_wb, sigma, n_a1, n_a2):
    """link-up with a stored calibration"""
    self.reset()
    self.base = dict(r_wb=np.asarray(r_wb, float), sigma=np.array(sigma, float), n_a1=n_a1, n_a2=n_a2)

  # ------------------------------------------------------------------ outputs
  def counts(self):
    """have counts: fresh blocks, or the stored ones while a base is in use"""
    b = self.base
    return dict(a1=max(self.a1.count, b["n_a1"] if b else 0), a2=max(self.a2.count, b["n_a2"] if b else 0),
                bf=self.bp.count, br=self.bp.count, pairs=self.bp.count)

  def _r_wb0(self):
    """(pre-B rotation in W, source)"""
    if self.a1.count >= NEED["a1"]:
      return rot.chordal_mean(self.a1.items), "a1"
    if self.base is not None:
      return self.base["r_wb"], "base"
    if self.a1.count:
      return rot.chordal_mean(self.a1.items), "a1"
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
    if src == "a1" and self.a1.count >= NEED["a1"]:
      sc = rot.spread_rad(self.a1.items, r_wb0) / D
      k = sc / math.sqrt(self.a1.count)
      roll, pitch, yaw = math.hypot(FLOOR["roll_a1"], k), math.hypot(FLOOR["pitch_a1"], k), math.hypot(FLOOR["yaw_a"], k)   # replaced in step 5
    elif src == "base":
      roll, pitch, _ = np.degrees(self.base["sigma"])
      yaw, est.yaw_tier = self._yaw_tier()
    else:                                                   # prelim, or fewer than 3 A1 blocks
      roll = pitch = yaw = FLOOR["prelim"]
    r_vb = r_vw @ r_wb0
    # ---- lane direction
    n_b = self.bp.count
    full = n_b >= NEED["b"]
    verify = False
    if full:
      a = np.array([_angles(r_vb, d, 1.0, chi) for d, chi in self.bp.items])
      az, el = irls_mean(a)
      scat = np.linalg.norm(a - np.array([az, el]), axis=1)
      if math.degrees(math.hypot(az, el)) > VISION_DISAGREE_DEG:
        est.vision_disagrees = True
      else:
        r_vb = rot.rot_y(el) @ rot.rot_z(-az) @ r_vb
        s = max(0.3, math.degrees(1.48 * float(np.median(scat))))          # deg: scatter of the pair blocks, never below 0.3 deg
        k = s / math.sqrt(n_b)
        pitch, yaw = math.hypot(FLOOR["pitch_b"], k), math.hypot(FLOOR["yaw_b"], k)
        est.b_active, est.yaw_tier = True, "b"
    if g_b is not None and src in ("a1", "base"):
      gv = r_vb @ np.asarray(g_b, float)
      beta = math.atan2(gv[1], gv[2])                       # roll still to be applied for the pod's gravity to read straight up in V
      w_g = (1 / FLOOR["roll_g"] ** 2) / (1 / FLOOR["roll_a1"] ** 2 + 1 / FLOOR["roll_g"] ** 2)
      if abs(beta) > ROLL_SOURCES_DISAGREE_DEG * D:
        est.roll_disagree = True                            # A1 and G disagree beyond 3 sigma: sigma = the difference
        roll = math.hypot(roll, abs(beta) / D)
      else:
        r_vb = rot.rot_x(w_g * beta) @ r_vb
        scatter = math.sqrt(max(roll * roll - FLOOR["roll_a1"] ** 2, 0.0))        # the evidence term of A1's roll sigma
        roll = math.hypot(FLOOR["roll_fused"], scatter)                          # 1.0 deg floor once G is in
      est.g_active = True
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
