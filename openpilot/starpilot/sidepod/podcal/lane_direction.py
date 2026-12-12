"""Observable B: the direction of travel from lane lines, per camera (design 3.3).

The points of one line, turned into rays with the lens model, lie in a plane through the camera whose normal n is perpendicular to the
direction d of the (straight) road.  `S += w n n^T` over the lines and frames of a block; d is the eigenvector of the smallest
eigenvalue, of +-d the one in front of the camera.  d is a direction in the CAMERA frame; fusion.py turns it into pitch and yaw of the
pod (it is independent of roll: the road direction lies on the roll axis).  Systematics dominate noise, hence the gates below and the
trimmed mean over blocks in fusion.py.
"""
from dataclasses import dataclass
import math

import numpy as np

SCORE_MIN = 0.5
MIN_POINTS = 8
MIN_ARC_DEG = 15.0
MAX_RESIDUAL_DEG = 0.3
EDGE_WEIGHT = 0.3
KIND_LANE, KIND_EDGE = 0, 1
FRAMES_PER_BLOCK = 100
MIN_SECOND_EIGEN = 0.10              # second-largest eigenvalue >= 10 % of the largest: two separated normals
BLOCK_RMS_MAX_DEG = 0.5              # PROVISIONAL: normals scatter around the plane of d more than this: not parallel lines / not straight
SPEED_MIN = 6.7
CURVATURE_MAX = 0.0005               # 1/m
PITCH_RATE_MAX = math.radians(0.3)   # rad/s over the last 2 s (vertical curvature)
BLINKER_CLEAR_S = 3.0
HEADING_IN_LANE_MAX = math.radians(1.0)
SPACING_REL_MAX = 0.01               # spacing to the neighbour line may change by this much along the line
SPACING_MIN_OVERLAP_M = 8.0
SPACING_X_RANGE_M = (1.0, 40.0)


@dataclass
class LaneLine:
  kind: int
  score: float
  pts: np.ndarray        # (N, 2) sensor pixels


@dataclass
class LaneBlock:
  d_cam: np.ndarray      # unit direction of the road in the camera frame, in front of the camera
  chi: float             # mean heading in lane (rad, positive = the car points left of the lane), to be subtracted by fusion
  n_frames: int
  rms: float             # rad: scatter of the normals around the plane of d
  t: float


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


def spacing_violations(fits, r_vc, height):
  """indices of lines whose spacing to a neighbour changes along the line by more than 1 % (merge / taper), when that change is
  significant against the fit noise.  Lines are projected on the ground with the current attitude and the prior height; both lines of
  a pair share the projection error, so only the DIFFERENCE of their slopes matters."""
  prof = []
  for i, (_, rays) in enumerate(fits):
    xy = _ground_xy(rays, r_vc, height)
    xy = xy[(xy[:, 0] > SPACING_X_RANGE_M[0]) & (xy[:, 0] < SPACING_X_RANGE_M[1])] if len(xy) else xy
    if len(xy) < MIN_POINTS or np.ptp(xy[:, 0]) < SPACING_MIN_OVERLAP_M:
      prof.append(None)
      continue
    x, y = xy[:, 0], xy[:, 1]
    b, a = np.polyfit(x, y, 1)
    res = float(np.std(y - (a + b * x)))
    prof.append((i, a, b, x.min(), x.max(), res / (math.sqrt(len(x)) * max(float(np.std(x)), 1e-6)), float(np.mean(y))))
  good = sorted((p for p in prof if p is not None), key=lambda p: p[6])
  bad = set()
  for p, q in zip(good, good[1:]):
    lo, hi = max(p[3], q[3]), min(p[4], q[4])
    if hi - lo < SPACING_MIN_OVERLAP_M:
      continue
    spacing = (q[1] + q[2] * (lo + hi) / 2) - (p[1] + p[2] * (lo + hi) / 2)
    ds = (q[2] - p[2]) * (hi - lo)
    se = (hi - lo) * math.hypot(p[5], q[5])
    if spacing > 0.5 and abs(ds) / spacing > SPACING_REL_MAX and abs(ds) > 3.0 * se:
      bad.update((p[0], q[0]))
  return bad


NEAR_LINE_X_M = (2.0, 15.0)          # ground window (m along the car from the camera) of the near-line offset
NEAR_LINE_AT_M = 6.0


def near_line_offset(lens, lines, r_vc, camera_y, height):
  """Lateral position (m, V frame, left positive) of the line nearest to the car, at 6 m from the camera, from its ground points with the
  prior height and the current attitude; None when no line qualifies.  Only changes of it are used (design 6.4c): a wrong height scales
  it, a wrong rotation shifts it, neither flips the sign of a change."""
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
    if best is None or abs(y) < abs(best):
      best = y
  return best


class LaneAccumulator:
  """frames of one camera -> blocks of 100 accepted frames (200 when the comma's lane lines are missing: set `frames_per_block`)"""

  def __init__(self, lens):
    self.lens = lens
    self.frames_per_block = FRAMES_PER_BLOCK
    self.reset()
    self.used = 0
    self.rejected = 0
    self.reasons = {}

  def reset(self):
    self.s = np.zeros((3, 3))
    self.n = 0
    self.chi_sum = 0.0

  def reject(self, why):
    self.rejected += 1
    self.reasons[why] = self.reasons.get(why, 0) + 1
    return why

  def add_frame(self, lines, chi, r_vc, height):
    """lines: [LaneLine] of one frame that passed the gates of `gate_reason`.  -> None when used, else the reason it was rejected"""
    fits, weights = [], []
    for ln in lines:
      f = fit_line(self.lens, ln)
      if isinstance(f, str):
        why = f
        continue
      fits.append(f)
      weights.append(EDGE_WEIGHT if ln.kind == KIND_EDGE else 1.0)
    if not fits:
      return self.reject("lines" if not lines else why)
    if len(fits) > 1:
      bad = spacing_violations(fits, r_vc, height)
      fits = [f for i, f in enumerate(fits) if i not in bad]
      weights = [w for i, w in enumerate(weights) if i not in bad]
      if not fits:
        return self.reject("spacing")
    for (n, _), w in zip(fits, weights):
      self.s += w * np.outer(n, n)
    self.n += 1
    self.chi_sum += chi
    self.used += 1
    return None

  @property
  def ready(self):
    return self.n >= self.frames_per_block

  def close(self, t):
    """-> LaneBlock or None (geometry / consistency not good enough: the block is dropped and counted)"""
    s, n, chi = self.s, self.n, self.chi_sum / max(self.n, 1)
    self.reset()
    ev, vec = np.linalg.eigh(s)
    if ev[1] < MIN_SECOND_EIGEN * ev[2]:
      self.reject("block_geometry")
      return None
    rms = math.sqrt(max(float(ev[0]), 0.0) / max(float(ev.sum()), 1e-12))     # weighted rms of n.d: the normals scatter around the plane of d
    if math.degrees(rms) > BLOCK_RMS_MAX_DEG:
      self.reject("block_residual")
      return None
    d = vec[:, 0]
    if d[2] < 0:
      d = -d
    return LaneBlock(d, chi, n, rms, t)
