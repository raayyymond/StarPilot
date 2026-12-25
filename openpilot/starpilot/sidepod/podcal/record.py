"""What the calibrator assumes about one pod, and where it comes from.  Pure: no file, no message is read here; the daemon hands in the
loaded calibration file (`sidepod/calibration.py`) and the pod's link state.

Three assumptions, each with a built-in value used when nothing better is known:
  body_from_imu  how the motion-sensor chip sits in the pod          built in: chip axes = pod body axes
  lenses         the two real lenses, by WIRE camera                 built in: the design lens (lens.Lens()) for both
  flip           wire camera 0 is the REAR one on a left pod         built in: 0
The first two come from the optional `podRecord` of the pod's calibration file, the third from the camera positions the pod announces
(never from the file, whose camera yaws are only checked against it).

`basis()` is a checksum of what is really used.  It is stored with a learned calibration, so that one learned under other assumptions is
dropped.  All built-in values: 0.
"""
from dataclasses import dataclass
import json
import math
import zlib

import numpy as np

from .lens import Lens

_IDENTITY = (1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)


@dataclass(frozen=True)
class Assumptions:
  body_from_imu: tuple = None        # 9 numbers, row-major; None: built in
  lenses: tuple = None               # (lens of wire camera 0, of wire camera 1); None: built in
  flip: int = 0
  optics_sigma_deg: float = None     # the file's stated lens and camera-angle uncertainties, root-summed; None: not stated (the floor applies).
  #                                    Not part of `basis`: it changes what is claimed about a result, not what was learned

  stands_in_for_factory: bool = False   # the file asks to be taken for the factory record the pod does not hold; not part of `basis` either

  def basis(self):
    body = _IDENTITY if self.body_from_imu is None else tuple(float(x) for x in self.body_from_imu)
    lenses = (Lens(), Lens()) if self.lenses is None else self.lenses
    if body == _IDENTITY and tuple(lenses) == (Lens(), Lens()) and not self.flip:
      return 0
    doc = {"bodyFromImu": [repr(x) for x in body], "flip": int(self.flip),
           "lenses": [[repr(int(c.width)), repr(int(c.height))] + [repr(float(x)) for x in (c.fx, c.fy, c.cx, c.cy, *c.k, c.max_field_deg)]
                       for c in lenses]}
    return zlib.crc32(json.dumps(doc, sort_keys=True, separators=(",", ":")).encode()) or 1

  def calibrator_args(self):
    """keyword arguments of `PodCalibrator`"""
    body = None if self.body_from_imu is None else np.array(self.body_from_imu, float).reshape(3, 3)
    return {"body_from_imu": body, "lenses": self.lenses, "flip": self.flip, "basis": self.basis(),
            "optics_sigma_deg": self.optics_sigma_deg}


DEFAULT = Assumptions()


def from_calibration(cal, flip, sizes):
  """cal: a loaded `PodCalibration` or None; flip: from the link; sizes: {wire camera: (width, height) the pod announces}.
  -> (Assumptions, reason).  reason "" unless the file has a `podRecord` that is refused; the built-in record values are then used."""
  plain = Assumptions(flip=int(flip))
  if cal is None:
    return plain, ""
  rec = cal.pod_record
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
  return Assumptions(tuple(rec.body_from_imu), lenses, int(flip), optics, rec.stands_in_for_factory), ""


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
