"""Per-pod calibration files and the fisheye -> virtual pinhole input adapter for the tracker.

File: `<CALIBRATION_DIR>/<name>.json`, `<name>` is the file named by the pod's entry in the side-pod preferences
(`preferences.PodEntry.calibration`).  One strict version-1 document per pod, unknown keys rejected:

  {
    "version": 1,
    "serial": "0123abcd",                      # informational; must equal the serial the preferences map to this file
    "cameras": [                               # one entry per camera; `cam` as on the wire (0 forward, 1 rear)
      {
        "cam": 0,
        "width": 1280, "height": 720,          # sensor pixels of the coordinates the pod sends
        "lens": {                              # OpenCV-fisheye "equidistant" model: theta_d = theta (1 + k1 t^2 + k2 t^4 + k3 t^6 + k4 t^8)
          "fx": 543.0, "fy": 543.0, "cx": 640.0, "cy": 360.0,
          "k": [0.0, 0.0, 0.0, 0.0],           # k1..k4
          "maxFieldDeg": 70.0                  # points farther from the optical axis than this are dropped (default 70)
        },
        "virtual": {"hfovDeg": 100.0},         # optional: horizontal field of view of the virtual pinhole camera (default 100)
        "extrinsics": {                        # camera optical frame -> vehicle frame, see below
          "position": [3.0, 0.95, 0.9],        # m, vehicle frame (x forward, y left, z up, origin rear-axle centre on the ground)
          "yawDeg": 45.0, "pitchDownDeg": 30.0, "rollDeg": 0.0
        }
      }
    ]
  }

Extrinsics: the camera looks along +x of the vehicle when all three angles are 0 (optical axes: x right, y down, z forward);
yawDeg turns it to the left (counter-clockwise seen from above), pitchDownDeg tilts it towards the ground, rollDeg rotates it
about its own optical axis (counter-clockwise seen from behind).  R = Rz(yaw) Ry(pitchDown) Rx(roll) R0.

Pod IMU: each camera entry may carry "imuToCamera", a 3x3 row-major rotation (9 numbers) taking a vector in the pod IMU frame to
the camera optical frame; absent = identity (so the version stays 1).  podtrackd turns the accelerometer into a unit gravity
('down') direction in the camera frame with it.  Measured values belong in the calibration file; the example has none.

Lens model: pixel (u, v) -> x_d = (u - cx) / fx, y_d = (v - cy) / fy, r_d = |(x_d, y_d)| = theta_d; theta from theta_d by Newton
iteration (exact inverse of the polynomial); ray = (sin theta x_d / r_d, sin theta y_d / r_d, cos theta).  The virtual camera
shares the optical axis and centre of the real one and is a plain pinhole with focal length f_v = (width / 2) / tan(hfov / 2) and
principal point at the image centre; a ray maps to f_v (X / Z, Y / Z) + c.  `to_virtual` / `from_virtual` are exact inverses
(tested by round trip) inside the field limit.

PROVISIONAL, NOT APPROVED BY THE OWNER: the research tracker has only a pinhole model.  Its measurement-noise model
(measurement.fit_sigma / covariance), the border margins and the ground-point clamping were calibrated on 1280x720 PandaSet
pinhole images (about 60 degrees horizontal field of view).  A virtual pinhole of 100 degrees keeps the pixel scale near the optical
axis close to the real lens, but a pixel at 60 degrees off axis is stretched about 1/cos^2 in the pinhole image, so the
pixel noise the tracker assumes is too small in the periphery: the accuracy claims of the research (RESEARCH_LOG) do not transfer to
the product lens, and no accuracy figure for the fisheye input exists.  Points beyond `maxFieldDeg` are dropped and counted
(`AdapterStats`), never clamped; a detection loses the keypoints beyond the limit (they become invisible) and is dropped when none
is left; a lane line is cut at dropped points.
"""
from dataclasses import dataclass, field
import json
import math
import os
import re

import numpy as np

from openpilot.starpilot.sidepod.preferences import CALIBRATION_DIR
from openpilot.starpilot.sidepod.track import CameraCalib, Detection, LaneLine

VERSION = 1
MAX_BYTES = 65536
DEFAULT_MAX_FIELD_DEG = 70.0
DEFAULT_VIRTUAL_HFOV_DEG = 100.0
_SERIAL = re.compile(r"[A-Za-z0-9_-]{1,64}")


class CalibrationError(ValueError):
  pass


def _num(value, low=-1e9, high=1e9):
  if type(value) not in (int, float) or isinstance(value, bool) or not math.isfinite(value) or not low <= value <= high:
    raise CalibrationError(f"bad number {value!r}")
  return float(value)


def _keys(obj, required, optional=()):
  if type(obj) is not dict or not set(required) <= set(obj) or not set(obj) <= set(required) | set(optional):
    raise CalibrationError("unexpected keys")


@dataclass(frozen=True)
class Lens:
  fx: float
  fy: float
  cx: float
  cy: float
  k: tuple
  max_field_deg: float = DEFAULT_MAX_FIELD_DEG


@dataclass
class AdapterStats:
  keypoints_dropped: int = 0
  detections_dropped: int = 0
  line_points_dropped: int = 0
  lines_dropped: int = 0


@dataclass
class CameraModel:
  cam: int
  width: int
  height: int
  lens: Lens
  hfov_deg: float
  position: tuple
  yaw_deg: float
  pitch_down_deg: float
  roll_deg: float
  imu_to_camera: np.ndarray = field(default_factory=lambda: np.eye(3))
  stats: AdapterStats = field(default_factory=AdapterStats)

  # ---- extrinsics
  def rotation(self):
    y, p, r = (math.radians(a) for a in (self.yaw_deg, self.pitch_down_deg, self.roll_deg))
    rz = np.array([[math.cos(y), -math.sin(y), 0], [math.sin(y), math.cos(y), 0], [0, 0, 1.0]])
    ry = np.array([[math.cos(p), 0, math.sin(p)], [0, 1.0, 0], [-math.sin(p), 0, math.cos(p)]])
    rx = np.array([[1.0, 0, 0], [0, math.cos(r), -math.sin(r)], [0, math.sin(r), math.cos(r)]])
    r0 = np.array([[0, 0, 1.0], [-1.0, 0, 0], [0, -1.0, 0]])
    return rz @ ry @ rx @ r0

  # ---- virtual pinhole
  @property
  def virtual_f(self):
    return (self.width / 2.0) / math.tan(math.radians(self.hfov_deg) / 2.0)

  def virtual_K(self):
    f = self.virtual_f
    return np.array([[f, 0, self.width / 2.0], [0, f, self.height / 2.0], [0, 0, 1.0]])

  def calib(self, name):
    """CameraCalib of the virtual pinhole camera in the vehicle frame (what PodTracker is given)."""
    return CameraCalib(name, self.virtual_K(), np.c_[self.rotation(), np.array(self.position)], self.width, self.height)

  # ---- lens
  def _theta_d(self, theta):
    t2 = theta * theta
    k = self.lens.k
    return theta * (1.0 + t2 * (k[0] + t2 * (k[1] + t2 * (k[2] + t2 * k[3]))))

  def _dtheta_d(self, theta):
    t2 = theta * theta
    k = self.lens.k
    return 1.0 + t2 * (3 * k[0] + t2 * (5 * k[1] + t2 * (7 * k[2] + t2 * 9 * k[3])))

  def theta_from_distorted(self, theta_d):
    theta = theta_d
    for _ in range(50):
      step = (self._theta_d(theta) - theta_d) / self._dtheta_d(theta)
      theta -= step
      if abs(step) < 1e-14:
        break
    return theta

  def pixel_to_ray(self, u, v):
    """sensor pixel -> unit ray (camera frame x right, y down, z forward) and field angle theta (rad)."""
    l = self.lens
    xd, yd = (u - l.cx) / l.fx, (v - l.cy) / l.fy
    rd = math.hypot(xd, yd)
    if rd < 1e-12:
      return np.array([0.0, 0.0, 1.0]), 0.0
    theta = self.theta_from_distorted(rd)
    s = math.sin(theta) / rd
    return np.array([s * xd, s * yd, math.cos(theta)]), theta

  def ray_to_pixel(self, ray):
    l = self.lens
    x, y, z = ray
    theta = math.atan2(math.hypot(x, y), z)
    rxy = math.hypot(x, y)
    if rxy < 1e-12:
      return l.cx, l.cy
    rd = self._theta_d(theta)
    return l.fx * rd * x / rxy + l.cx, l.fy * rd * y / rxy + l.cy

  def to_virtual(self, u, v):
    """sensor pixel -> virtual pinhole pixel, or None when beyond the field limit (or behind the virtual image plane)."""
    ray, theta = self.pixel_to_ray(u, v)
    if theta > math.radians(self.lens.max_field_deg) or ray[2] <= 1e-6:
      return None
    f = self.virtual_f
    return f * ray[0] / ray[2] + self.width / 2.0, f * ray[1] / ray[2] + self.height / 2.0

  def from_virtual(self, uv, vv):
    """exact inverse of to_virtual (virtual pixel -> sensor pixel)."""
    f = self.virtual_f
    ray = np.array([(uv - self.width / 2.0) / f, (vv - self.height / 2.0) / f, 1.0])
    return self.ray_to_pixel(ray / np.linalg.norm(ray))

  # ---- tracker inputs
  def convert_detection(self, cls, score, kx, ky, vis):
    """-> `Detection` in virtual pixels, or None when no keypoint is inside the field limit."""
    pts, ok = [], []
    for x, y in zip(kx, ky, strict=True):
      p = self.to_virtual(float(x), float(y))
      pts.append(p)
      ok.append(p is not None)
    if not any(ok):
      self.stats.detections_dropped += 1
      return None
    self.stats.keypoints_dropped += ok.count(False)
    good = np.array([p for p in pts if p is not None])
    centre = good.mean(0)
    kp = np.zeros((len(pts), 3))
    for i, p in enumerate(pts):
      kp[i] = (*p, float(vis[i])) if p is not None else (centre[0], centre[1], 0.0)
    # the box of the research is the keypoints' bounding box; a dropped keypoint must not widen it
    x1, x2, y2 = float(good[:, 0].min()), float(good[:, 0].max()), float(good[:, 1].max())
    y1 = float(good[:, 1].min()) - 0.6 * (x2 - x1)
    box = (max(0.0, x1), max(0.0, y1), min(self.width - 1.0, x2), min(self.height - 1.0, y2))
    return Detection(int(cls), float(score), kp, box)

  def convert_line(self, kind, score, xs, ys):
    """-> list of `LaneLine` pieces in virtual pixels (cut where points are beyond the field limit)."""
    pieces, cur = [], []
    for x, y in zip(xs, ys, strict=True):
      p = self.to_virtual(float(x), float(y))
      if p is None:
        self.stats.line_points_dropped += 1
        if len(cur) >= 2:
          pieces.append(cur)
        cur = []
      else:
        cur.append(p)
    if len(cur) >= 2:
      pieces.append(cur)
    if not pieces:
      self.stats.lines_dropped += 1
    return [LaneLine(int(kind), float(score), np.array(p, np.float32)) for p in pieces]


@dataclass(frozen=True)
class PodCalibration:
  serial: str
  cameras: dict  # cam -> CameraModel

  def calibs(self, side):
    """{tracker camera name: CameraCalib}; names are `l0 l1 r0 r1` (side initial + wire cam)."""
    return {camera_name(side, c): m.calib(camera_name(side, c)) for c, m in self.cameras.items()}


def camera_name(side, cam):
  return f"{side[0]}{int(cam)}"


def _rotation(m):
  """optional `imuToCamera`: 3x3 row-major rotation taking a vector in the pod IMU frame to the camera optical frame
  (x right, y down, z forward).  Absent = identity.  Must be orthonormal with determinant +1."""
  if m is None:
    return np.eye(3)
  if type(m) is not list or len(m) != 9:
    raise CalibrationError("imuToCamera")
  r = np.array([_num(v, -1.0001, 1.0001) for v in m]).reshape(3, 3)
  if not (np.allclose(r @ r.T, np.eye(3), atol=1e-3) and abs(np.linalg.det(r) - 1) < 1e-3):
    raise CalibrationError("imuToCamera not a rotation")
  return r


def parse(document):
  _keys(document, {"version", "serial", "cameras"})
  if document["version"] != VERSION or type(document["serial"]) is not str or not _SERIAL.fullmatch(document["serial"]):
    raise CalibrationError("bad version or serial")
  cams = document["cameras"]
  if type(cams) is not list or not 1 <= len(cams) <= 2:
    raise CalibrationError("cameras")
  out = {}
  for c in cams:
    _keys(c, {"cam", "width", "height", "lens", "extrinsics"}, {"virtual", "imuToCamera"})
    cam = c["cam"]
    if type(cam) is not int or cam not in (0, 1) or cam in out:
      raise CalibrationError("cam")
    w, h = c["width"], c["height"]
    if type(w) is not int or type(h) is not int or not (16 <= w <= 8192 and 16 <= h <= 8192):
      raise CalibrationError("size")
    lens = c["lens"]
    _keys(lens, {"fx", "fy", "cx", "cy", "k"}, {"maxFieldDeg"})
    k = lens["k"]
    if type(k) is not list or len(k) != 4:
      raise CalibrationError("k")
    lens_ = Lens(_num(lens["fx"], 1, 1e5), _num(lens["fy"], 1, 1e5), _num(lens["cx"], 0, 8192), _num(lens["cy"], 0, 8192),
                 tuple(_num(v, -10, 10) for v in k), _num(lens.get("maxFieldDeg", DEFAULT_MAX_FIELD_DEG), 1, 89))
    virtual = c.get("virtual", {})
    _keys(virtual, set(), {"hfovDeg"})
    hfov = _num(virtual.get("hfovDeg", DEFAULT_VIRTUAL_HFOV_DEG), 20, 150)
    e = c["extrinsics"]
    _keys(e, {"position", "yawDeg", "pitchDownDeg"}, {"rollDeg"})
    pos = e["position"]
    if type(pos) is not list or len(pos) != 3:
      raise CalibrationError("position")
    out[cam] = CameraModel(cam, w, h, lens_, hfov, tuple(_num(v, -20, 20) for v in pos), _num(e["yawDeg"], -360, 360),
                           _num(e["pitchDownDeg"], -90, 90), _num(e.get("rollDeg", 0.0), -180, 180),
                           _rotation(c.get("imuToCamera")))
  return PodCalibration(document["serial"], out)


def load(name, serial=None, directory=CALIBRATION_DIR):
  """-> PodCalibration or None (missing, unreadable, malformed, or for another serial: the pod is then uncalibrated)."""
  path = os.path.join(directory, name)
  try:
    with open(path, "rb") as f:
      raw = f.read(MAX_BYTES + 1)
    if len(raw) > MAX_BYTES:
      return None
    cal = parse(json.loads(raw))
  except (OSError, ValueError, TypeError, KeyError):
    return None
  if serial is not None and cal.serial != serial:
    return None
  return cal
