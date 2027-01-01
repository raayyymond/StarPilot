"""What the calibrator assumes about one pod, and where it comes from.  Pure: no file, no message is read here; the daemon hands in the
loaded calibration file (`sidepod/calibration.py`) and the pod's link state.

Four assumptions, each with a built-in value used when nothing better is known:
  body_from_imu  how the motion-sensor chip sits in the pod          built in: chip axes = pod body axes
  lenses         the two real lenses, by WIRE camera                 built in: the design lens (lens.Lens()) for both
  flip           wire camera 0 is the REAR one on a left pod         built in: 0
  body_from_cameras  how each camera sits in the pod body, by BODY SLOT      built in: the drawing (frames.body_from_camera)
The first two and the last come from the optional `podRecord` of the pod's calibration file, the third from the camera positions the pod
announces (never from the file, whose camera yaws are only checked against it).  Measured angles are used only with USE_MEASURED_CAMERA_ANGLES
on; while it is off a good block changes nothing (`angles_not_used` says it is there).  A block that fails its checks - and, with the switch on,
a good one that a refused record takes with it - leaves the drawing's angles with a stated camera-angle error of at least
DESIGN_ANGLE_SIGMA_DEG, and `angles_refused` says why.

`basis()` is a checksum of what is really used.  It is stored with a learned calibration, so that one learned under other assumptions is
dropped.  All built-in values: 0.
"""
from dataclasses import dataclass, field
import json
import math
import zlib

import numpy as np

from .lens import Lens

_IDENTITY = (1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)
DESIGN_ANGLE_SIGMA_DEG = 1.0     # the least stated camera-angle error of a pod whose measured angles are refused
# OFF: a pod's file may hold measured camera angles (`camerasInBody`), and writing them there must not by itself change what the car does.  They
# are still read and checked, a bad block is still refused, and the calibrator uses the drawing's angles.  It may be turned on only when all of
# this holds: the tracker's handling of a car that it holds farther away than it is seen (slice CA-12) is merged and verified again; the camera
# height is corrected in the same step (measured angles with the old height can put a car farther away than it is); and recorded drives have
# been replayed with the angles on, every change of a zone state listed and explained, and the acceptance checks of the design passed.
# Before that, behavioural tests must exist (a test that counts the places using the angles is enough only while this is off):
#   - a simulated pod whose cameras really are turned, with its block, ends within 0.1 deg of the same pod as drawn, on both sides;
#   - a large known turn, tested directly, changes what it should at each place a whole simulated drive does not show: the lane frame of the side
#     check, the check of the blocks' direction, the turning of the lane reference, and the lane pairs, front and rear;
#   - `basis()` changes with the angles of EACH camera.
# And the file must state the block's own errors (slice CA-2).  Turning it on also changes tools/release/sidepod_release_policy.json.
USE_MEASURED_CAMERA_ANGLES = False


@dataclass(frozen=True)
class Assumptions:
  body_from_imu: tuple = None        # 9 numbers, row-major; None: built in
  lenses: tuple = None               # (lens of wire camera 0, of wire camera 1); None: built in
  flip: int = 0
  optics_sigma_deg: float = None     # the file's stated lens and camera-angle uncertainties, root-summed; None: not stated (the floor applies).
  #                                    Not part of `basis`: it changes what is claimed about a result, not what was learned

  stands_in_for_factory: bool = False   # the file asks to be taken for the factory record the pod does not hold; not part of `basis` either

  body_from_cameras: tuple = None    # (9 numbers of body slot 0, of slot 1); None: the drawing
  angles_refused: str = ""           # why measured angles the file states are refused; not part of `basis`
  angles_not_used: bool = field(default=False, compare=False)    # good measured angles, switch off.  Only for the log: no rebuild, no `basis`

  def basis(self):
    body = _IDENTITY if self.body_from_imu is None else tuple(float(x) for x in self.body_from_imu)
    lenses = (Lens(), Lens()) if self.lenses is None else self.lenses
    if body == _IDENTITY and tuple(lenses) == (Lens(), Lens()) and not self.flip and self.body_from_cameras is None:
      return 0
    doc = {"bodyFromImu": [repr(x) for x in body], "flip": int(self.flip),
           "lenses": [[repr(int(c.width)), repr(int(c.height))] + [repr(float(x)) for x in (c.fx, c.fy, c.cx, c.cy, *c.k, c.max_field_deg)]
                       for c in lenses]}
    if self.body_from_cameras is not None:       # a mounting learned under other camera angles is dropped
      doc["bodyFromCamera"] = [[repr(float(x)) for x in r] for r in self.body_from_cameras]
    return zlib.crc32(json.dumps(doc, sort_keys=True, separators=(",", ":")).encode()) or 1

  def calibrator_args(self):
    """keyword arguments of `PodCalibrator`"""
    body = None if self.body_from_imu is None else np.array(self.body_from_imu, float).reshape(3, 3)
    args = {"body_from_imu": body, "lenses": self.lenses, "flip": self.flip, "basis": self.basis(),
            "optics_sigma_deg": self.optics_sigma_deg}
    if self.body_from_cameras is not None:
      args["body_from_cameras"] = tuple(np.array(r, float).reshape(3, 3) for r in self.body_from_cameras)
    if self.angles_refused:
      args["angles_refused"] = True
    return args


DEFAULT = Assumptions()


def from_calibration(cal, flip, sizes):
  """cal: a loaded `PodCalibration` or None; flip: from the link; sizes: {wire camera: (width, height) the pod announces}.
  -> (Assumptions, reason).  reason "" unless the file has a `podRecord` that is refused; the built-in record values are then used."""
  plain = Assumptions(flip=int(flip))
  if cal is None:
    return plain, ""
  rec = cal.pod_record
  # a refused record takes the measured angles with it.  With the switch off they would not be used anyway: only a block found bad counts
  if (USE_MEASURED_CAMERA_ANGLES and cal.states_camera_angles) or (rec is not None and rec.camera_angles_error):
    plain = Assumptions(flip=int(flip), optics_sigma_deg=DESIGN_ANGLE_SIGMA_DEG, angles_refused="record")
  if rec is None:
    return plain, cal.pod_record_error
  cams = [cal.cameras[0], cal.cameras[1]]
  for wire, m in enumerate(cams):
    announced = sizes.get(wire)
    if announced is not None and tuple(announced) != (m.width, m.height):
      return plain, "size"
  if rec.flip != int(flip):                      # the file's camera yaws say another order than the pod does
    return plain, "order"
  lenses = tuple(Lens(m.width, m.height, m.lens.fx, m.lens.fy, m.lens.cx, m.lens.cy, tuple(m.lens.k), rec.cal_field_deg) for m in cams)
  optics = None if rec.lens_sigma_deg is None else math.hypot(rec.lens_sigma_deg, rec.camera_angle_sigma_deg)
  by_slot, not_used = None, False
  if rec.camera_angles is not None and not USE_MEASURED_CAMERA_ANGLES:
    not_used = True
  elif rec.camera_angles is not None:
    by_slot = tuple(rec.camera_angles[slot ^ int(flip)] for slot in (0, 1))
  elif rec.camera_angles_error:        # the drawing's angles, and not trusted more than a pod that states nothing about them
    optics = math.hypot(rec.lens_sigma_deg or 0.0, max(rec.camera_angle_sigma_deg or 0.0, DESIGN_ANGLE_SIGMA_DEG))
  return Assumptions(tuple(rec.body_from_imu), lenses, int(flip), optics, rec.stands_in_for_factory, by_slot, rec.camera_angles_error,
                     not_used), ""


def flip_from_link(lp):
  """0 / 1 from one `PodLinkState.Pod`, or None when this message does not say: no valid effective config, or not both cameras with
  opposite positions.  An unset side counts as left, as in the pod."""
  try:
    cfg = lp.effectiveConfig
    if not bool(cfg.valid):
      return None
    side = int(cfg.side)
    if side not in (0, 1, 2):
      return None
    position = {}
    for c in lp.cameras:
      cam, where = int(c.cam), str(c.position)
      if cam not in (0, 1) or cam in position or where not in ("forward", "rear"):
        return None
      position[cam] = where
    if len(position) != 2 or position[0] == position[1]:
      return None
    return int(position[0] == "rear") ^ int(side == 2)
  except Exception:                              # an unknown enum value, a missing attribute: says nothing
    return None


def sizes_from_link(lp):
  """{wire camera: (width, height)} of the cameras that announce a size"""
  out = {}
  try:
    for c in lp.cameras:
      cam, w, h = int(c.cam), int(c.width), int(c.height)
      if cam in (0, 1) and w > 0 and h > 0:
        out[cam] = (w, h)
  except Exception:
    return {}
  return out
