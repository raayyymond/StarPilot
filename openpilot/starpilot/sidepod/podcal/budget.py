"""`trustedRangeM` (design 2.2): the largest distance at which the 1-sigma position error of the reference target stays within the bar.

Formulae: the single-error rows of design 2.1 (the review's /tmp/rv/budget.py `err`, reused here: a ground point of the target seen
through a rotated ray and re-intersected with a ground plane at the wrong height), combined by root sum of squares, plus the x / y
position sigmas.  Reference target: the near side of a car in the next lane, TARGET_LATERAL_M to the side of the lens; camera height
0.9 m.  The table of design 2.2 is reproduced in test_podcal_sim.py (`/tmp/rv3_tr.py` is the same arithmetic).
"""
import math

from . import rot

BAR_FOREAFT_M = 1.2                  # 1 sigma [A; owner decision 2]
BAR_SIDEWAYS_M = 0.5
TARGET_LATERAL_M = 1.7
CAMERA_HEIGHT_M = 0.9                # of the reference geometry (the design table); the true height is the prior / override
RANGE_MAX_M = 15.0
RANGE_STEP_M = 0.5
RISE_M_PER_S = 0.5 / 10.0            # rises by at most 0.5 m per 10 s; falls at once


def _ground_error(d, rotation=None, dh=0.0, lateral=TARGET_LATERAL_M, h=CAMERA_HEIGHT_M):
  """(fore-aft, sideways) error in m of the ground point (d, lateral) when the viewing ray is turned by `rotation` or the assumed height is off by dh"""
  p = (rotation @ [d, lateral, -h]) if rotation is not None else [d, lateral, -h]
  scale = (h + dh) / -p[2]
  return p[0] * scale - d, p[1] * scale - lateral


def position_error(d, sigma):
  """-> (fore-aft m, sideways m) 1-sigma at distance d.  sigma = dict roll, pitch, yaw (rad), height, x, y (m)"""
  comps = [_ground_error(d, rotation=rot.rot_y(sigma["pitch"])), _ground_error(d, rotation=rot.rot_z(sigma["yaw"])),
           _ground_error(d, rotation=rot.rot_x(sigma["roll"])), _ground_error(d, dh=sigma["height"])]
  return (math.sqrt(sum(c[0] ** 2 for c in comps) + sigma["x"] ** 2), math.sqrt(sum(c[1] ** 2 for c in comps) + sigma["y"] ** 2))


def bias_error(d, bias):
  """(fore-aft m, sideways m) of MEASURED, uncorrected steps (design 2.2 rule (2), R4d D2): the single-error rows of 2.1 for each axis, added STRAIGHT
  (sum of the absolute values).  bias = dict roll, pitch, yaw (rad); missing / None = no step"""
  fa = sd = 0.0
  for axis, make in (("roll", rot.rot_x), ("pitch", rot.rot_y), ("yaw", rot.rot_z)):
    v = (bias or {}).get(axis, 0.0)
    if v:
      f, s = _ground_error(d, rotation=make(abs(v)))
      fa, sd = fa + abs(f), sd + abs(s)
  return fa, sd


def trusted_range(sigma, bias=None, bar_fa=BAR_FOREAFT_M, bar_side=BAR_SIDEWAYS_M):
  """largest d (0.5 m steps, at most 15 m) with the position error inside the bar; 0 when even 0.5 m is outside; non-finite sigma -> 0.
  `sigma` is root-summed (independent errors); `bias` (measured, uncorrected steps per axis) is added straight onto the root sum (2.2 rule (2))"""
  if not all(math.isfinite(v) and v >= 0 for v in sigma.values()) or not all(math.isfinite(v) for v in (bias or {}).values()):
    return 0.0
  best = 0.0
  for i in range(1, int(RANGE_MAX_M / RANGE_STEP_M) + 1):
    d = i * RANGE_STEP_M
    fa, sd = position_error(d, sigma)
    bf, bs = bias_error(d, bias)
    fa, sd = fa + bf, sd + bs
    if fa > bar_fa or sd > bar_side:
      break
    best = d
  return best


class RangeLimiter:
  """the CEILING of design 2.2: starts at 0, rises at 0.05 m/s from the moment the side is decided (evidence accumulates from then on,
  whether or not the pod is `calibrated` yet), drops to the computed range at once whenever that is lower, restarts at 0 at a link-up that
  counts, a redo, a "moved" event or a side change.  The published range is min(computed, ceiling), 0 while not calibrated and confirmed."""

  def __init__(self):
    self.value, self.t = 0.0, None

  def reset(self, value=0.0):
    self.value, self.t = value, None

  def restart(self):
    """back to 0 (the time base stays)"""
    self.value = 0.0

  def reanchor(self, t):
    """the clock was re-anchored: the value stays, the time base moves, nothing rises"""
    self.t = t

  def update(self, t, computed, armed=True):
    """computed = the range the sigmas allow (None while there is no attitude evidence to compute it from); armed = the side is decided.
    First call, or time going backwards: nothing may rise"""
    rise = RISE_M_PER_S * (t - self.t) if (armed and self.t is not None and t >= self.t) else 0.0
    if self.t is None or t > self.t:
      self.t = t
    v = self.value + rise
    if computed is not None:
      v = min(v, computed)
    self.value = max(0.0, v)
    return self.value
