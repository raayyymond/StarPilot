"""Is this pod mounted inside the range the pod's lane model was trained for?  One answer per pod (`Pod.laneMount`), from angles off the
designed mount that contain no lane evidence (`fusion.Estimate.r_vb_motion`), reading PLUS stated error on every axis.  This module holds
the only copy of the limits.  Nothing reads the answer yet."""
from dataclasses import dataclass

# no imports from the package at the top: the release gate loads this file by path
RELEASE_DEG = 0.5                  # back inside only this far inside the limit


@dataclass(frozen=True)
class Row:
  """the angles off the designed mount (deg) where the lane model degrades.  No margin is built in: the stated error of the angles is added
  to the reading on every axis, so a pod is `outside` as soon as it cannot be shown to be inside"""
  down: float                      # lean: the cameras lean towards the ground
  up: float                        # lean: ... away from it
  pitch: float                     # either way
  yaw: float                       # either way


def model_id_of(sha256_head):
  """the id a lane message carries: the first 4 bytes of the model file's sha256, as the pod copies them into a little-endian number.
  `sha256_head`: the hex of the digest, or of at least its first 4 bytes"""
  return int.from_bytes(bytes.fromhex(sha256_head[:8]), "little")


PRODUCT_LANE_MODEL_ID = model_id_of("43963046")       # the lane model the pod ships with: change it here together with the pod's model file
TABLE = {PRODUCT_LANE_MODEL_ID: Row(down=6.0, up=20.0, pitch=10.0, yaw=10.0)}


def strictest():
  """for a model without a row: the smallest limit of every row, on every axis by itself"""
  return Row(*(min(getattr(r, f) for r in TABLE.values()) for f in ("down", "up", "pitch", "yaw")))


def has_row(model_id):
  return model_id in TABLE


def row(model_id):
  return TABLE[model_id] if has_row(model_id) else strictest()


class LaneRange:
  """the answer with its hysteresis, per axis.  Ask it only about a `calibrated` pod: it has no memory of anything else.  `reset` when the
  pod is learned anew"""

  def __init__(self):
    self.reset()

  def reset(self):
    self.out = {"lean": False, "pitch": False, "yaw": False}

  def judge(self, model_id, side, angles_deg, sigma_deg):
    """angles_deg = (roll, pitch, yaw) off the designed mount (`mount.attitude_error_deg`), sigma_deg their stated errors.  A positive roll
    turns a left pod's cameras up and a right pod's down.  Numbers that are not finite read `outside`"""
    from .msg import LaneMount
    lim = row(model_id)
    up = angles_deg[0] if side == "left" else -angles_deg[0]
    err = [abs(s) for s in sigma_deg]
    margins = {"lean": min(lim.up - (up + err[0]), lim.down - (-up + err[0])),
               "pitch": lim.pitch - (abs(angles_deg[1]) + err[1]),
               "yaw": lim.yaw - (abs(angles_deg[2]) + err[2])}
    for axis, margin in margins.items():                       # margin: how far inside the limit (negative: past it)
      self.out[axis] = not margin >= (RELEASE_DEG if self.out[axis] else 0.0)
    return LaneMount.outside if any(self.out.values()) else LaneMount.inRange
