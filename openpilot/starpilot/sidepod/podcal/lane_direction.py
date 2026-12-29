"""Observable B: the direction of travel from lane lines (design 3.3, revision 4).

The points of one line, turned into rays with the lens model, lie in a plane through the camera whose normal n is perpendicular to the
direction d of the (straight) road.  EVERY test here works on rays: a wrong attitude turns all normals together and changes none of them,
the height does not enter (the revision-3 spacing test projected rays to the ground with the attitude being estimated and rejected
only the forward camera).  No function below takes an attitude or a height, except `near_line_offset`, which exists for the sign
of the side check and never feeds B.

  slot          a line keeps its slot while its normal stays within 3 deg of the slot's last normal
  sub-block     20 accepted frames (1 s) per camera: per slot S_i = sum w n n^T, the slot normal n_i is its principal eigenvector
  T1            coplanarity, >= 3 slots with normals >= 8 deg apart: r_i = asin(n_i . d_-i), d_-i from the OTHER slots.  Parallel lines
                give 0; a line converging at alpha gives alpha h / rho (0.54 deg near, 0.19 deg far at 1:50).  Max |r| > 0.15 deg: drop
  T2            direction of the sub-block against a running median of that camera's last 60 accepted sub-block directions (the only test
                with two lines: two planes always intersect, a taper moves WHERE).  Rejected beyond max(0.30 deg, 3 x 1.48 MAD)
  pair block    5 accepted sub-blocks of BOTH cameras; `pair_direction` (T3) brings the two directions into one pod direction m, which
                cancels horizontal curvature, range bias and vertical curvature (opposite sign in the two cameras) and reports them doubled
                in delta_az / delta_el
  single block  15 sub-blocks of one camera while the other has under 5
"""
from collections import deque
from dataclasses import dataclass, field
import math

import numpy as np

SCORE_MIN = 0.5
MIN_POINTS = 8
MIN_ARC_DEG = 15.0
MAX_RESIDUAL_DEG = 0.3
EDGE_WEIGHT = 0.3
KIND_LANE, KIND_EDGE = 0, 1
MIN_SECOND_EIGEN = 0.004             # second / largest eigenvalue = tan^2(half the angle between two normals): >= ~7 deg apart
SPEED_MIN = 6.7
CURVATURE_MAX = 0.0005               # 1/m
PITCH_RATE_MAX = math.radians(0.3)   # rad/s over the last 2 s (vertical curvature)
BLINKER_CLEAR_S = 3.0
HEADING_IN_LANE_MAX = math.radians(1.0)

SLOT_TOL_DEG = 3.0
SUB_FRAMES = 20
SLOT_MIN_FRAMES = 10                 # a slot counts in a sub-block when it was seen in at least half of its frames
MAX_SLOTS = 8
T1_MIN_SLOTS = 3
T1_MIN_SEP_DEG = 8.0
T1_MAX_R_DEG = 0.15
T2_MIN_REF = 10
T2_RING = 60
T2_MIN_DEG = 0.30
T2_REBUILD = (6, 10)                 # [4.3 D4] 6 of the last 10 sub-blocks rejected (and 5 rejected directions held): a step candidate, computed
PAIR_SUBS, SINGLE_SUBS = 5, 15
PAIR_MAX_EL_DEG, PAIR_MAX_AZ_DEG = 1.0, 2.5       # T3


@dataclass
class LaneLine:
  kind: int
  score: float
  pts: np.ndarray        # (N, 2) sensor pixels


def gate_reason(v, yaw_rate, pitch_rate_2s, blinker_clear_s, chi):
  """None when the frame may be used, else a short reason (design 3.3 gates; chi = heading in lane, rad)"""
  if not all(math.isfinite(x) for x in (v, yaw_rate, pitch_rate_2s, blinker_clear_s, chi)):
    return "garbage"
  if v <= SPEED_MIN:
    return "speed"
  if abs(yaw_rate) / v > CURVATURE_MAX:
    return "curvature"
  if abs(pitch_rate_2s) > PITCH_RATE_MAX:
    return "vertical"
  if blinker_clear_s < BLINKER_CLEAR_S:
    return "blinker"
  if abs(chi) > HEADING_IN_LANE_MAX:
    return "heading"
  return None


def fit_line(lens, line):
  """-> (n, rays) or a reason string.  n = unit normal of the plane through the camera that holds the line's rays."""
  if not (math.isfinite(line.score) and line.score >= SCORE_MIN):
    return "score"
  pts = np.asarray(line.pts, float)
  if pts.ndim != 2 or pts.shape[1] != 2 or not np.isfinite(pts).all():
    return "garbage"
  rays, _, ok = lens.rays(pts)
  rays = rays[ok]
  if len(rays) < MIN_POINTS:
    return "points"
  gram = rays @ rays.T
  if math.degrees(math.acos(max(-1.0, float(gram.min())))) < MIN_ARC_DEG:
    return "arc"
  n = np.linalg.svd(rays, full_matrices=False)[2][2]
  if math.degrees(math.sqrt(float(np.mean((rays @ n) ** 2)))) > MAX_RESIDUAL_DEG:
    return "residual"
  return n, rays


def _ground_xy(rays, r_vc, height):
  rv = rays @ r_vc.T
  keep = rv[:, 2] < -0.05
  s = height / -rv[keep, 2]
  return rv[keep, :2] * s[:, None]


NEAR_LINE_X_M = (2.0, 15.0)          # ground window (m along the car from the camera) of the near-line offset
NEAR_LINE_AT_M = 6.0
# Lines further than this to the side of the car's middle are not used by the side check: where our own lane's line is missed, the next
# one (a lane further out) would be compared with the comma's.  Chosen on four drives of one car.
NEAR_LINE_MAX_SIDE_M = 2.6


def near_line_offset(lens, lines, r_vc, camera_y, height):
  """Lateral position (m, V frame, left positive) of the line nearest to the car, at 6 m from the camera, from its ground points with the
  prior height and the current attitude; None when no line within NEAR_LINE_MAX_SIDE_M qualifies.
  Only changes of it are used (design 6.4 form 1): a wrong height
  scales it, a wrong rotation shifts it, neither flips the sign of a change.  Never used for B."""
  best = None
  for ln in lines:
    f = fit_line(lens, ln)
    if isinstance(f, str):
      continue
    xy = _ground_xy(f[1], r_vc, height)
    xy = xy[(xy[:, 0] > NEAR_LINE_X_M[0]) & (xy[:, 0] < NEAR_LINE_X_M[1])] if len(xy) else xy
    if len(xy) < MIN_POINTS or np.ptp(xy[:, 0]) < 4.0:
      continue
    b, a = np.polyfit(xy[:, 0], xy[:, 1], 1)
    y = camera_y + a + b * NEAR_LINE_AT_M
    if abs(y) > NEAR_LINE_MAX_SIDE_M:
      continue
    if best is None or abs(y) < abs(best):
      best = y
  return best


def _unit(v):
  n = float(np.linalg.norm(v))
  return v / n if n > 1e-12 else v


def _angle(a, b):
  return math.acos(max(-1.0, min(1.0, abs(float(a @ b)))))


def _smallest(s):
  """(direction in front of the camera, second / largest eigenvalue ratio) of a 3x3 sum of n n^T"""
  ev, vec = np.linalg.eigh(s)
  d = vec[:, 0]
  if d[2] < 0:
    d = -d
  return d, float(ev[1] / max(ev[2], 1e-12))


def pair_direction(d_f_b, d_r_b, up_b):
  """T3 (design 3.3): the road direction in front of the forward camera and in front of the rear camera, both in B.  On a straight flat
  road d_r = -d_f.  -> (m, delta_az, delta_el): m = (d_f - d_r) / |...| is the pod direction in which curvature, range bias and vertical
  curvature cancel; delta = the doubled error, split along the vertical `up_b` (rad)"""
  d_f, d_r = np.asarray(d_f_b, float), np.asarray(d_r_b, float)
  m = _unit(d_f - d_r)
  up = _unit(np.asarray(up_b, float) - float(np.asarray(up_b, float) @ m) * m)
  left = np.cross(up, m)
  e = d_f + d_r
  return m, float(e @ left), float(e @ up)


def pair_ok(delta_az, delta_el):
  return abs(delta_el) <= math.radians(PAIR_MAX_EL_DEG) and abs(delta_az) <= math.radians(PAIR_MAX_AZ_DEG)


@dataclass
class SubBlock:
  d: np.ndarray                    # unit direction in the camera frame, in front of the camera (None when rejected)
  s: np.ndarray                    # sum of n n^T of the kept slots
  chi: float
  reason: str = ""                 # "" accepted, else "taper" (T1 / T2) | "slots" | "geometry"
  slots: list = field(default_factory=list)       # [(normal, kept)]
  t1_max_deg: float = 0.0
  t2_deg: float = 0.0


class _Slot:
  __slots__ = ("n", "s", "k")

  def __init__(self, n):
    self.n, self.s, self.k = n, np.zeros((3, 3)), 0


class CameraLanes:
  """the frames of ONE camera -> accepted sub-blocks.  Rays only: nothing here knows an attitude or a height."""

  def __init__(self, lens):
    self.lens = lens
    self.sub_frames = SUB_FRAMES
    self.used = self.rejected = 0
    self.reasons = {}
    self.sub_accepted = self.sub_rejected = 0
    self.reset()

  def reset(self):
    self.slots = []
    self.n = 0
    self.chi_sum = 0.0
    self.ref = deque(maxlen=T2_RING)         # accepted sub-block directions (camera frame)
    self.verdicts = deque(maxlen=T2_REBUILD[1])
    self.rejected_dirs = deque(maxlen=T2_REBUILD[1])
    self.pending = []                         # accepted sub-blocks since the last pair / single block

  def reject(self, why):
    self.rejected += 1
    self.reasons[why] = self.reasons.get(why, 0) + 1
    return why

  def accept_step(self):
    """the fusion has confirmed that the pod itself turned: what T2 keeps rejecting is the new normal"""
    if len(self.rejected_dirs) >= 3:
      self.ref = deque(self.rejected_dirs, maxlen=T2_RING)
    else:
      self.ref.clear()
    self.rejected_dirs.clear()
    self.verdicts.clear()
    self.pending = []

  @property
  def step_candidate(self):
    """[4.3 D4] computed, never latched: 6 of the last 10 verdicts are rejections and 5 rejected directions are held"""
    return sum(self.verdicts) >= T2_REBUILD[0] and len(self.rejected_dirs) >= T2_REBUILD[0] - 1

  def rotate_reference(self, m):
    """an applied tilt change turns every direction seen by this camera: m (3x3, camera frame)"""
    self.ref = deque((_unit(m @ d) for d in self.ref), maxlen=T2_RING)
    self.rejected_dirs = deque((_unit(m @ d) for d in self.rejected_dirs), maxlen=T2_REBUILD[1])      # [4.3 D4] turned with the reference; the verdicts stay
    for sb in self.pending:                  # DP4 F5: turned with the reference, not discarded (every applied tilt lost them)
      sb.s = m @ sb.s @ m.T
      if sb.d is not None:
        sb.d = _unit(m @ sb.d)

  # ------------------------------------------------------------------ frames
  def add_frame(self, lines, chi):
    """lines: [LaneLine] of one frame that passed the gates of `gate_reason`.  -> None when used, else the reason it was rejected.  When
    the frame completes a sub-block, `self.last` holds it (a `SubBlock`), else None."""
    self.last = None
    fits, why = [], "lines"
    for ln in lines:
      f = fit_line(self.lens, ln)
      if isinstance(f, str):
        why = f
        continue
      fits.append((f[0], EDGE_WEIGHT if ln.kind == KIND_EDGE else 1.0))
    if not fits:
      return self.reject(why)
    seen = set()
    for n, w in fits:
      slot = self._slot_for(n)
      if id(slot) in seen:
        continue
      seen.add(id(slot))
      slot.s += w * np.outer(n, n)
      slot.n = n
      slot.k += 1
    self.n += 1
    self.chi_sum += chi
    self.used += 1
    if self.n >= self.sub_frames:
      self.last = self._close()
    return None

  def _slot_for(self, n):
    tol = math.radians(SLOT_TOL_DEG)
    best, ba = None, tol
    for s in self.slots:
      a = _angle(n, s.n)
      if a < ba:
        best, ba = s, a
    if best is None:
      if len(self.slots) >= MAX_SLOTS:
        self.slots.sort(key=lambda s: s.k)
        self.slots.pop(0)
      best = _Slot(n)
      self.slots.append(best)
    return best

  # ------------------------------------------------------------------ sub-blocks
  def _reference(self):
    if len(self.ref) < T2_MIN_REF:
      return None
    d = _unit(np.median(np.array(self.ref), axis=0))
    return d if d[2] >= 0 else -d

  def _close(self):
    usable = [s for s in self.slots if s.k >= SLOT_MIN_FRAMES]
    chi = self.chi_sum / max(self.n, 1)
    infos = []
    for s in usable:
      ev, vec = np.linalg.eigh(s.s)
      infos.append((s, vec[:, 2]))
    n_frames = self.n
    for s in self.slots:                        # the sums restart; slots not seen at all in this sub-block die
      pass
    sums = {id(s): s.s.copy() for s in usable}
    self.slots = [s for s in self.slots if s.k > 0]
    for s in self.slots:
      s.s, s.k = np.zeros((3, 3)), 0
    self.n, self.chi_sum = 0, 0.0
    if not usable:
      return self._verdict(SubBlock(None, None, chi, "slots"), None)
    ref = self._reference()
    kept = list(range(len(usable)))
    t1_max = 0.0
    if len(usable) >= T1_MIN_SLOTS:
      kept, t1_max = self._t1([(sums[id(s)], v) for s, v in infos], ref)
      if kept is None:
        return self._verdict(SubBlock(None, None, chi, "taper", [(v, False) for _, v in infos], t1_max), None)
    s_sum = sum(sums[id(infos[i][0])] for i in kept)
    d, ratio = _smallest(s_sum)
    sb = SubBlock(d, s_sum, chi, "", [(infos[i][1], i in kept) for i in range(len(infos))], t1_max)
    if ratio < MIN_SECOND_EIGEN:
      sb.reason, sb.d = "geometry", None
      return self._verdict(sb, None)
    return self._verdict(sb, ref)

  def _t1(self, items, ref):
    """-> (kept indices, max |r| deg) or (None, max) when the sub-block is dropped"""
    idx = list(range(len(items)))

    def residuals(ix):
      out = {}
      for i in ix:
        others = [j for j in ix if j != i]
        ev, vec = np.linalg.eigh(sum(items[j][0] for j in others))
        if ev[1] < MIN_SECOND_EIGEN * ev[2]:
          continue
        n_i = items[i][1]
        out[i] = math.degrees(math.asin(max(-1.0, min(1.0, float(n_i @ vec[:, 0])))))
      return out

    def separated(ix):
      ns = [items[i][1] for i in ix]
      return any(math.degrees(_angle(a, b)) >= T1_MIN_SEP_DEG for a in ns for b in ns)

    if not separated(idx):
      return idx, 0.0
    r = residuals(idx)
    worst = max((abs(v) for v in r.values()), default=0.0)
    if worst <= T1_MAX_R_DEG:
      return idx, worst
    for _ in range(2):
      if len(idx) >= 4:
        best, bm = None, None
        for drop in idx:
          rest = [i for i in idx if i != drop]
          m = max((abs(v) for v in residuals(rest).values()), default=0.0)
          if bm is None or m < bm:
            best, bm = drop, m
        idx = [i for i in idx if i != best]
        worst = bm
        if worst <= T1_MAX_R_DEG:
          break
    if worst <= T1_MAX_R_DEG:
      return idx, worst
    if len(idx) == 3:                          # the odd one cannot be told: keep the pair nearest the T2 reference, or drop the sub-block
      if ref is None:
        return None, worst
      best, ba = None, None
      for a in range(3):
        pair = [i for k, i in enumerate(idx) if k != a]
        d, ratio = _smallest(sum(items[i][0] for i in pair))
        if ratio < MIN_SECOND_EIGEN:
          continue
        ang = _angle(d, ref)
        if ba is None or ang < ba:
          best, ba = pair, ang
      return (best, worst) if best is not None else (None, worst)
    return None, worst

  def _verdict(self, sb, ref):
    """T2 and the bookkeeping; sets `self.pending`"""
    if sb.reason == "" and ref is not None:
      ang = _angle(sb.d, ref)
      devs = [_angle(d, ref) for d in self.ref]
      thr = max(math.radians(T2_MIN_DEG), 3.0 * 1.48 * float(np.median(devs)))
      sb.t2_deg = math.degrees(ang)
      if ang > thr:
        sb.reason = "taper"
    rejected = sb.reason != ""
    self.verdicts.append(rejected)
    if rejected:
      self.sub_rejected += 1
      self.reasons[sb.reason] = self.reasons.get(sb.reason, 0) + 1
      if sb.d is not None:
        self.rejected_dirs.append(sb.d)
      # a step candidate is computed from the verdicts (`step_candidate`).  A long taper looks the same, so the reference is only rebuilt by
      # `accept_step` when the fusion has other evidence (design 3.3 T2)
    else:
      self.sub_accepted += 1
      self.ref.append(sb.d)
      self.pending.append(sb)
    return sb

  # ------------------------------------------------------------------ blocks
  def close_pending(self):
    """-> (d in the camera frame, chi) of the pending sub-blocks, and clears them; None when degenerate"""
    subs, self.pending = self.pending, []
    s = sum(b.s for b in subs)
    d, ratio = _smallest(s)
    if ratio < MIN_SECOND_EIGEN:
      return None
    return d, float(np.mean([b.chi for b in subs]))


class PodLanes:
  """both cameras of a pod, by ROLE (the library's own): sub-blocks -> pair blocks (5 + 5) and single blocks (15 + under 5)"""

  def __init__(self, lens):
    self.cam = {0: CameraLanes(lens), 1: CameraLanes(lens)}

  def reset(self):
    for c in self.cam.values():
      c.reset()

  def add_frame(self, role, lines, chi):
    """-> (reason or None, [block events]); an event is ("pair", d_f, d_r, chi) or ("single", role, d, chi), directions in the camera frames"""
    c = self.cam[role]
    why = c.add_frame(lines, chi)
    events = []
    f, r = self.cam[0], self.cam[1]
    if len(f.pending) >= PAIR_SUBS and len(r.pending) >= PAIR_SUBS:
      a, b = f.close_pending(), r.close_pending()
      if a is not None and b is not None:
        events.append(("pair", a[0], b[0], 0.5 * (a[1] + b[1])))
      else:
        c.reasons["geometry"] = c.reasons.get("geometry", 0) + 1
    else:
      for role_x, x, other in ((0, f, r), (1, r, f)):
        if len(x.pending) >= SINGLE_SUBS and len(other.pending) < PAIR_SUBS:
          out = x.close_pending()
          if out is not None:
            events.append(("single", role_x, out[0], out[1]))
    return why, events
