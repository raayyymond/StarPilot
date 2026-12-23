"""Per-pod calibration files and the fisheye -> virtual pinhole input adapter for the tracker.

File: `<calibration folder>/<name>.json` (preferences.calibration_dir()), `<name>` is the file named by the pod's entry in the side-pod preferences
(`preferences.PodEntry.calibration`).  One strict version-1 document per pod, unknown keys rejected:

  {
    "version": 1,
    "serial": "0123abcd",                      # informational; must equal the serial the preferences map to this file
    "provenance": "measured",                  # required: "measured" | "nominal" (from CAD) | "example" (never loaded on a device)
    "cameras": [                               # one entry per camera; `cam` as on the wire (0 forward, 1 rear)
      {
        "cam": 0,
        "width": 1280, "height": 720,          # sensor pixels of the coordinates the pod sends
        "lens": {                              # OpenCV-fisheye "equidistant" model: theta_d = theta (1 + k1 t^2 + k2 t^4 + k3 t^6 + k4 t^8)
          "fx": 543.0, "fy": 543.0, "cx": 640.0, "cy": 360.0,
          "k": [0.0, 0.0, 0.0, 0.0],           # k1..k4
          "maxFieldDeg": 50.0                  # points farther from the optical axis than this are dropped (default min(50, hfov / 2));
                                               # must be <= hfovDeg / 2: the virtual image has to cover the whole accepted field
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

Provenance and side: `parse` accepts all three provenance values; `load` (the only path on a device) refuses "example" (the pod is
then uncalibrated).  Only "measured" calibrations may influence a lane-change block: podtrackd publishes `calibrationMeasured` per
zone and the hook ignores a zone whose flag is false.  `PodCalibration.side_mismatch(side)` refuses a calibration whose geometry
does not belong to the side it is assigned to: a left camera sits at y >= +MIN_LATERAL_M, a right one at y <= -MIN_LATERAL_M, and the
yaw of camera 0 / 1 is within YAW_TOLERANCE_DEG of +-45 / +-135 degrees (left positive).  The tolerance (30 degrees) is several times
the +-5-8 degree mounting variation and far below the 90 degrees between a left and a right mount.

Pod IMU: each camera entry may carry "imuToCamera", a 3x3 row-major rotation (9 numbers) taking a vector in the pod IMU frame to
the camera optical frame; absent = identity (so the version stays 1).  podtrackd turns the accelerometer into a unit gravity
('down') direction in the camera frame with it.  Measured values belong in the calibration file; the example has none.

Lens model: pixel (u, v) -> x_d = (u - cx) / fx, y_d = (v - cy) / fy, r_d = |(x_d, y_d)| = theta_d; theta from theta_d by Newton
iteration (exact inverse of the polynomial); ray = (sin theta x_d / r_d, sin theta y_d / r_d, cos theta).  The virtual camera
shares the optical axis and centre of the real one and is a plain pinhole with focal length f_v = (width / 2) / tan(hfov / 2) and
principal point at the image centre; a ray maps to f_v (X / Z, Y / Z) + c.
f_v is raised above that value (the effective field of view is then narrower than `hfovDeg`, see `effective_hfov_deg`) when the in-view
region of the core's fov test (the image plus its FOV_MARGIN_* margins) would otherwise reach beyond `maxFieldDeg`: with the defaults
(1280x720, 100 degrees, 50 degrees) f_v = 706 px, about 84 degrees; setting a larger `maxFieldDeg` (the lens permitting)
gives it back.  `to_virtual` / `from_virtual` are exact inverses
(tested by round trip) inside the field limit.

PROVISIONAL, NOT APPROVED BY THE OWNER: the research tracker has only a pinhole model.  Its measurement-noise model
(measurement.fit_sigma / covariance), the border margins and the ground-point clamping were calibrated on 1280x720 PandaSet
pinhole images (about 60 degrees horizontal field of view).  A virtual pinhole of 100 degrees keeps the pixel scale near the optical
axis close to the real lens, but a pixel at 60 degrees off axis is stretched about 1/cos^2 in the pinhole image, so the
pixel noise the tracker assumes is too small in the periphery: the accuracy claims of the research (RESEARCH_LOG) do not transfer to
the product lens, and no accuracy figure for the fisheye input exists.  Points beyond `maxFieldDeg` are dropped and counted
(`AdapterStats`), never clamped; a detection loses the keypoints beyond the limit (they become invisible) and is dropped when none
is left; a lane line is cut at dropped points.  A point whose virtual pixel falls outside the virtual image is dropped in the same
way (the virtual image is wider than it is high: a point near the top or bottom of the sensor can leave it), never clamped to the
edge, which would look like a cut-off object.
"""
from dataclasses import dataclass, field
import hashlib
import json
import math
import os
import re

import numpy as np

from openpilot.starpilot.sidepod.podcal.lens import bisect_theta, rising_end
from openpilot.starpilot.sidepod.preferences import calibration_dir
from openpilot.starpilot.sidepod.track import CameraCalib, Detection, LaneLine

VERSION = 1
MAX_BYTES = 65536
DEFAULT_MAX_FIELD_DEG = 50.0
DEFAULT_VIRTUAL_HFOV_DEG = 100.0
N_KEYPOINTS = 5
MAX_DEPTH = 16                       # JSON nesting depth a calibration file may have (the document needs 5)
MAX_DETECTIONS = 64                  # per frame: PL_CFG_DET_MAX_MAX of the pod protocol
MAX_LINES = 64                       # lane lines per frame (generous: the decoder reports a handful)
MAX_LINE_POINTS = 1024               # per line: PL_CFG_LANE_PTS_MAX
PIXEL_MARGIN = 0.5                   # a sensor pixel may lie this fraction of the image size beyond the image (truncated objects
                                     # have regressed corners outside it); farther = malformed, never clamped
# The core's in-view test (track/views.py make_fov_fn, mirrored in native geometry.cpp fov_test) counts a ground point as seen when it
# projects into [-FOV_MARGIN_X, width + FOV_MARGIN_X) x [0, height + FOV_MARGIN_BOTTOM) of the virtual image;
# test_podtrackd_verify pins them.
FOV_MARGIN_X = 100.0
FOV_MARGIN_BOTTOM = 40.0
PROVENANCES = ("measured", "nominal", "example")
MIN_LATERAL_M = 0.2                  # a camera of the left (right) pod is at least this far left (right) of the vehicle centre line
YAW_TOLERANCE_DEG = 30.0
NOMINAL_YAW_DEG = {0: 45.0, 1: 135.0}   # left pod, camera 0 forward / 1 rear; the right pod is the mirror image
_SERIAL = re.compile(r"[A-Za-z0-9_-]{1,64}")


class CalibrationError(ValueError):
  pass


def _num(value, low=-1e9, high=1e9):
  try:
    if type(value) in (int, float) and math.isfinite(value) and low <= value <= high:
      return float(value)
  except OverflowError:                 # an integer with hundreds of digits does not convert to a float
    pass
  raise CalibrationError("bad number")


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
  malformed: int = 0               # detections / lines whose arrays have the wrong shape or non-finite scores: dropped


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
    """focal length of the virtual pinhole: the one of `hfovDeg`, or larger when the core's in-view region (the image plus the margins
    of its fov test, FOV_MARGIN_*) would otherwise reach beyond `maxFieldDeg`, where points are dropped: the region the core counts as
    'looked at' must be a region where measurements can arrive, else a track there decays as 'seen nothing' (design 7.4)."""
    f_hfov = (self.width / 2.0) / math.tan(math.radians(self.hfov_deg) / 2.0)
    r_view = math.hypot(self.width / 2.0 + FOV_MARGIN_X, self.height / 2.0 + FOV_MARGIN_BOTTOM)
    return max(f_hfov, r_view / math.tan(math.radians(self.lens.max_field_deg)))

  @property
  def effective_hfov_deg(self):
    return math.degrees(2.0 * math.atan((self.width / 2.0) / self.virtual_f))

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
    """exact inverse of the polynomial on its rising branch: Newton iteration, and bisection where that fails or lands beyond the branch;
    NaN beyond the branch (the lens model has no angle there), so that callers drop the point instead of raising or inventing an angle."""
    theta = theta_d
    step = math.inf
    for _ in range(50):
      slope = self._dtheta_d(theta)
      if not slope > 1e-6:
        break
      step = (self._theta_d(theta) - theta_d) / slope
      theta -= step
      if abs(step) < 1e-14:
        break
    end = rising_end(tuple(self.lens.k))
    if abs(step) < 1e-9 and 0.0 <= theta <= end:
      return theta
    return float(bisect_theta(self._theta_d, theta_d, end))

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
    """sensor pixel -> virtual pinhole pixel, or None when beyond the field limit, behind the virtual image plane, not finite, or
    outside the virtual image (never clamped)."""
    l = self.lens
    end = min(math.radians(l.max_field_deg), rising_end(tuple(l.k)))       # theta_d rises up to here: farther out is dropped without inverting
    if math.hypot((u - l.cx) / l.fx, (v - l.cy) / l.fy) > self._theta_d(end) + 1e-12:
      return None
    ray, theta = self.pixel_to_ray(u, v)
    if not theta <= math.radians(self.lens.max_field_deg) or not ray[2] > 1e-6:
      return None
    f = self.virtual_f
    x, y = f * ray[0] / ray[2] + self.width / 2.0, f * ray[1] / ray[2] + self.height / 2.0
    if not (0.0 <= x <= self.width - 1.0 and 0.0 <= y <= self.height - 1.0):
      return None
    return x, y

  def from_virtual(self, uv, vv):
    """exact inverse of to_virtual (virtual pixel -> sensor pixel)."""
    f = self.virtual_f
    ray = np.array([(uv - self.width / 2.0) / f, (vv - self.height / 2.0) / f, 1.0])
    return self.ray_to_pixel(ray / np.linalg.norm(ray))

  # ---- tracker inputs
  @staticmethod
  def _unit(v):
    """a score / visibility / probability: finite and in [0, 1]."""
    return isinstance(v, (int, float, np.floating)) and 0.0 <= v <= 1.0          # False for NaN

  def _pixel(self, x, y):
    """finite and within PIXEL_MARGIN of the sensor image."""
    mx, my = PIXEL_MARGIN * self.width, PIXEL_MARGIN * self.height
    return -mx <= x <= self.width + mx and -my <= y <= self.height + my          # False for NaN

  def convert_detection(self, cls, score, kx, ky, vis):
    """-> `Detection` in virtual pixels, or None when no keypoint is inside the field limit or the message is malformed
    (not exactly N_KEYPOINTS of each array, non-finite score or visibility); malformed ones are counted in `stats.malformed`."""
    if not (len(kx) == len(ky) == len(vis) == N_KEYPOINTS) or not self._unit(score) or not all(self._unit(v) for v in vis) or \
       not all(self._pixel(x, y) for x, y in zip(kx, ky, strict=True)):
      self.stats.malformed += 1
      return None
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
    """-> list of `LaneLine` pieces in virtual pixels (cut where points are beyond the field limit or outside the virtual image);
    [] and `stats.malformed` when the arrays differ in length or the score is not finite."""
    if len(xs) != len(ys) or len(xs) > MAX_LINE_POINTS or not self._unit(score) or \
       not all(self._pixel(x, y) for x, y in zip(xs, ys, strict=True)):
      self.stats.malformed += 1
      return []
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
  provenance: str = "example"
  digest: str = ""   # sha256 of the canonical document: a changed file (or a different file) is a different calibration

  @property
  def measured(self):
    return self.provenance == "measured"

  def side_mismatch(self, side):
    """None when every camera's position and yaw belong to `side`, else a short reason (see the module docstring)."""
    sign = 1.0 if side == "left" else -1.0
    for cam, m in self.cameras.items():
      if sign * m.position[1] < MIN_LATERAL_M:
        return f"camera {cam} at y={m.position[1]:.2f} m does not belong to the {side} side"
      want = sign * NOMINAL_YAW_DEG[cam]
      diff = abs((m.yaw_deg - want + 180.0) % 360.0 - 180.0)
      if diff > YAW_TOLERANCE_DEG:
        return f"camera {cam} yaw {m.yaw_deg:.0f} deg is {diff:.0f} deg from the {side}-side mount ({want:.0f})"
    return None

  def calibs(self, side):
    """{tracker camera name: CameraCalib}; names are `l0 l1 r0 r1` (side initial + wire cam)."""
    group = 0 if side == "left" else 1          # camera group = pod (docs/POD_TRACKER_TIMING.md D)
    out = {}
    for c, m in self.cameras.items():
      cal = m.calib(camera_name(side, c))
      cal.group = group
      out[camera_name(side, c)] = cal
    return out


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
  _keys(document, {"version", "serial", "provenance", "cameras"})
  if document["version"] != VERSION or type(document["serial"]) is not str or not _SERIAL.fullmatch(document["serial"]):
    raise CalibrationError("bad version or serial")
  if document["provenance"] not in PROVENANCES:
    raise CalibrationError("provenance")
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
    virtual = c.get("virtual", {})
    _keys(virtual, set(), {"hfovDeg"})
    hfov = _num(virtual.get("hfovDeg", DEFAULT_VIRTUAL_HFOV_DEG), 20, 150)
    lens_ = Lens(_num(lens["fx"], 1, 1e5), _num(lens["fy"], 1, 1e5), _num(lens["cx"], 0, 8192), _num(lens["cy"], 0, 8192),
                 tuple(_num(v, -10, 10) for v in k), _num(lens.get("maxFieldDeg", min(DEFAULT_MAX_FIELD_DEG, hfov / 2.0)), 1, 89))
    if lens_.max_field_deg > hfov / 2.0:      # the virtual image must cover every point the lens limit lets through
      raise CalibrationError("maxFieldDeg exceeds half the virtual field of view")
    e = c["extrinsics"]
    _keys(e, {"position", "yawDeg", "pitchDownDeg"}, {"rollDeg"})
    pos = e["position"]
    if type(pos) is not list or len(pos) != 3:
      raise CalibrationError("position")
    out[cam] = CameraModel(cam, w, h, lens_, hfov, tuple(_num(v, -20, 20) for v in pos), _num(e["yawDeg"], -360, 360),
                           _num(e["pitchDownDeg"], -90, 90), _num(e.get("rollDeg", 0.0), -180, 180),
                           _rotation(c.get("imuToCamera")))
    probe = out[cam]       # the distortion polynomial must be increasing over the accepted field (the inverse is then unique)
    if not all(probe._dtheta_d(t) > 0.05 for t in np.linspace(0.0, math.radians(lens_.max_field_deg), 64)):
      raise CalibrationError("lens polynomial not monotonic over the field")
  digest = hashlib.sha256(json.dumps(document, sort_keys=True, separators=(",", ":")).encode()).hexdigest()
  return PodCalibration(document["serial"], out, document["provenance"], digest)


def _depth_ok(raw):
  """True when the JSON text nests at most MAX_DEPTH deep (checked before parsing: the parser recurses)."""
  depth, in_str, esc = 0, False, False
  for b in raw:
    if in_str:
      if esc:
        esc = False
      elif b == 0x5C:
        esc = True
      elif b == 0x22:
        in_str = False
    elif b == 0x22:
      in_str = True
    elif b in (0x5B, 0x7B):
      depth += 1
      if depth > MAX_DEPTH:
        return False
    elif b in (0x5D, 0x7D):
      depth -= 1
  return True


def load(name, serial=None, directory=None, allow_example=False):
  """-> PodCalibration or None (missing, unreadable, malformed, for another serial, or provenance "example" unless
  `allow_example` (tests only): the pod is then uncalibrated)."""
  path = os.path.join(directory or calibration_dir(), name)
  try:
    with open(path, "rb") as f:
      raw = f.read(MAX_BYTES + 1)
    if len(raw) > MAX_BYTES or not _depth_ok(raw):
      return None
    cal = parse(json.loads(raw))
  except Exception:      # anything a file can provoke (OverflowError, RecursionError, MemoryError, ...) is 'no calibration'
    return None
  if serial is not None and cal.serial != serial:
    return None
  if cal.provenance == "example" and not allow_example:
    return None
  return cal
