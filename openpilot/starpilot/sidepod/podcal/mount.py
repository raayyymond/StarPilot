"""Mount bands (design 4.1) and lane / detector window steering (design 4.2).

Bands are defined on each camera's attitude against the ROAD relative to the design attitude (30 deg down, yaw 45 / 135, roll 0): the
rotation E = R_VC R_VC_design^T in the vehicle frame, split into roll (about x), pitch (about y, positive = tilted down) and yaw
(about z, positive = turned left) -- not on a per-car panel angle.
"""
import math

import numpy as np

from . import frames, limits, rot
from .msg import MOUNT_FULL, MOUNT_INVALID, MOUNT_REDUCED, Reason

# ---- graded limits in degrees, (full, reduced); beyond reduced = invalid.  Pitch / yaw: 2026-12-30 (full pitch is the owner's 2026-12-12
# value); roll (the static lean) has no reduced step and comes from limits.py.  One place, change there or here only.
LIMITS_DEG = {"pitch": (10.0, 18.0), "yaw": (12.0, 20.0), "roll": (limits.STATIC_LEAN_LIMIT_DEG, limits.STATIC_LEAN_LIMIT_DEG)}
HYSTERESIS_DEG = 0.5                  # on every boundary
CLIPPED_RANGE_CAP_M = 6.0             # [A] a reduced band while a crop window is clipped; unclipped, the range is what the sigmas allow
CLIPPED_YAW_CAP_DEG = 10.0            # the same cap above this yaw while clipped: the full band's limit until 2026-12-30, so nothing gets looser

# ---- window steering
QUANT_PX = 8
SEND_DIFF_PX = 16
SEND_AFTER_S = 10.0
SEND_MIN_GAP_S = 60.0
LANE_DX_MAX, LANE_DY_MAX, DET_DY_MAX = 320, 256, 86      # sensor px (PL_CFG_WIN_*_MAX; the detector crop leaves +-86 rows)
LANE_CLIPPED, DET_CLIPPED = 1, 2                         # bits of `wanted_window`'s `limited`


def attitude_error_deg(r_vc, r_vc_design):
  """(roll, pitch, yaw) of R_VC R_VC_design^T in degrees"""
  return tuple(math.degrees(a) for a in rot.to_euler(r_vc @ r_vc_design.T))


class BandState:
  """band of one camera: worse when an angle passes a limit, better only 0.5 deg inside it.  The 0.5 deg holds from the first `calibrated`
  evaluation on (`settle`): before that the estimate and its sigma are still moving, and what an early one passed must not be remembered"""

  def __init__(self):
    self.reset()

  def reset(self):
    self.level = {"pitch": 0, "yaw": 0, "roll": 0}      # 0 full, 1 reduced, 2 invalid
    self.settled = False
    self.wide_yaw = False       # yaw above CLIPPED_YAW_CAP_DEG (with the same 0.5 deg on the way back), whatever the band

  def settle(self):
    self.settled = True

  def update(self, angles_deg, side, roll_sigma_deg=0.0):
    """angles_deg = (roll, pitch, yaw).  -> (band, [Reason]).  The roll limits are limits on the TRUE roll while the estimate is known
    only to 1.0-1.5 deg, so the roll is tested on |estimate| + sigma (full up to 7.0 deg at sigma 1.0; 6.5 at 1.5; design 4.1)"""
    ang = {"roll": angles_deg[0], "pitch": angles_deg[1], "yaw": angles_deg[2]}
    reasons = []
    for axis, a in ang.items():
      full, reduced = LIMITS_DEG[axis]
      lvl = self.level[axis]
      m = abs(a) if math.isfinite(a) else math.inf
      if axis == "roll" and math.isfinite(roll_sigma_deg):
        m += abs(roll_sigma_deg)
      want = 0 if m <= full else 1 if m <= reduced else 2
      if want > lvl or not self.settled:
        lvl = want
      else:                                   # improve one level at a time, only when 0.5 deg inside the limit
        while lvl > 0 and m <= LIMITS_DEG[axis][lvl - 1] - HYSTERESIS_DEG:
          lvl -= 1
      self.level[axis] = lvl
      if axis == "yaw":
        self.wide_yaw = m > CLIPPED_YAW_CAP_DEG - (HYSTERESIS_DEG if self.settled and self.wide_yaw else 0.0)
      if lvl:
        if axis == "pitch":
          reasons.append(Reason.tiltedDown if a > 0 else Reason.tiltedUp)
        elif axis == "roll":
          reasons.append(Reason.rolled)
        else:                                 # yaw: positive = turned left; for a left pod that turns a forward camera towards the rear
          toward_rear = a > 0 if side == frames.LEFT else a < 0
          reasons.append(Reason.turnedRearward if toward_rear else Reason.turnedForward)
    band = {0: MOUNT_FULL, 1: MOUNT_REDUCED, 2: MOUNT_INVALID}[max(self.level.values())]
    return band, reasons


def travel_pixel(lens, r_vc, role):
  d = frames.travel_direction_in_camera(r_vc, role)
  return lens.pixels(d[None])[0]


def wanted_window(lens, r_vc, r_vc_design, role):
  """-> (dx, dy, det_dy, limited) in sensor px, quantised to 8 px: where the calibrated travel direction lands minus where the nominal
  mount has it (the crop is moved by that).  `limited` is 0 when nothing was clipped, else the bits LANE_CLIPPED / DET_CLIPPED."""
  est, nom = travel_pixel(lens, r_vc, role), travel_pixel(lens, r_vc_design, role)
  if not (np.isfinite(est).all() and np.isfinite(nom).all()):
    return 0, 0, 0, LANE_CLIPPED | DET_CLIPPED
  q = lambda v, m: int(max(-m, min(m, QUANT_PX * round(v / QUANT_PX))))
  dx, dy = est - nom
  out = (q(dx, LANE_DX_MAX), q(dy, LANE_DY_MAX), q(dy, DET_DY_MAX))
  lane = LANE_CLIPPED if abs(dx) > LANE_DX_MAX or abs(dy) > LANE_DY_MAX else 0
  return (*out, lane | (DET_CLIPPED if abs(dy) > DET_DY_MAX else 0))


class WindowSteer:
  """hysteresis of the published offsets: a new value only when it differs by more than 16 px for 10 s, at most once per 60 s, at
  once on a mount event"""

  def __init__(self):
    self.applied = (0, 0, 0)
    self.pending_since = None
    self.last_sent = None

  def reset(self):
    self.__init__()

  def update(self, t, wanted, mount_event=False):
    if mount_event:
      self.applied, self.pending_since, self.last_sent = tuple(wanted), None, t
      return self.applied
    if max(abs(a - b) for a, b in zip(wanted, self.applied, strict=True)) <= SEND_DIFF_PX:
      self.pending_since = None
      return self.applied
    if self.pending_since is None or t < self.pending_since:
      self.pending_since = t
    if t - self.pending_since >= SEND_AFTER_S and (self.last_sent is None or t - self.last_sent >= SEND_MIN_GAP_S):
      self.applied, self.pending_since, self.last_sent = tuple(wanted), None, t
    return self.applied
