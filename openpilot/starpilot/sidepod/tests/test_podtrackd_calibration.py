"""Calibration file loading and the fisheye -> virtual pinhole adapter."""
import copy
import json
import math

import numpy as np
import pytest

from openpilot.starpilot.sidepod import calibration
from openpilot.starpilot.sidepod.tests.test_podtrackd_util import EXAMPLE


def doc():
  return json.loads(EXAMPLE.read_text())


def model(k=(0.02, -0.01, 0.003, -0.0005), max_deg=70.0):
  d = doc()
  d["cameras"][0]["lens"]["k"] = list(k)
  d["cameras"][0]["lens"]["maxFieldDeg"] = max_deg
  return calibration.parse(d).cameras[0]


def test_example_parses_and_gives_vehicle_frame_cameras():
  cal = calibration.parse(doc())
  calibs = cal.calibs("left")
  assert set(calibs) == {"l0", "l1"}
  c = calibs["l0"]
  assert abs(c.plane_h - 0.9) < 1e-12                                   # camera height above the ground
  fwd = c.T_cam_to_vehicle[:, :3] @ np.array([0, 0, 1.0])                # optical axis in the vehicle frame
  assert np.allclose(fwd, [math.cos(math.radians(30)) * math.cos(math.radians(45)), math.cos(math.radians(30)) * math.sin(math.radians(45)),
                           -math.sin(math.radians(30))])
  right = c.T_cam_to_vehicle[:, :3] @ np.array([1.0, 0, 0])
  assert abs(np.linalg.norm(right) - 1) < 1e-12 and abs(right @ fwd) < 1e-12
  assert abs(np.linalg.det(c.T_cam_to_vehicle[:, :3]) - 1) < 1e-12      # a proper rotation


def test_round_trip_is_exact_inside_the_field_limit():
  m = model()
  rng = np.random.default_rng(1)
  worst = 0.0
  n = 0
  for _ in range(2000):
    u, v = rng.uniform(0, 1280), rng.uniform(0, 720)
    p = m.to_virtual(u, v)
    if p is None:
      continue
    n += 1
    ub, vb = m.from_virtual(*p)
    worst = max(worst, math.hypot(ub - u, vb - v))
  assert n > 1000 and worst < 1e-6


def test_distortion_polynomial_inverse():
  m = model()
  for theta in np.linspace(0, 1.2, 25):
    assert abs(m.theta_from_distorted(m._theta_d(theta)) - theta) < 1e-12


def test_optical_centre_maps_to_virtual_centre():
  m = model()
  assert np.allclose(m.to_virtual(640.0, 360.0), (640.0, 360.0))


def test_points_beyond_the_field_angle_are_dropped_and_counted_not_clamped():
  m = model(k=(0, 0, 0, 0), max_deg=30.0)
  inside = (640.0 + 543 * math.radians(20), 360.0)            # equidistant: r = f theta
  outside = (640.0 + 543 * math.radians(40), 360.0)
  assert m.to_virtual(*inside) is not None and m.to_virtual(*outside) is None
  det = m.convert_detection(0, 0.9, [inside[0], outside[0], outside[0], inside[0], inside[0]], [360.0] * 5, [1.0] * 5)
  assert det is not None and m.stats.keypoints_dropped == 2
  assert det.kp[1, 2] == 0.0 and det.kp[2, 2] == 0.0 and det.kp[0, 2] == 1.0       # dropped keypoints are invisible, not clamped
  assert det.box[0] >= 0 and det.box[2] <= 1279
  none = m.convert_detection(0, 0.9, [outside[0]] * 5, [360.0] * 5, [1.0] * 5)
  assert none is None and m.stats.detections_dropped == 1


def test_lane_line_is_cut_at_dropped_points():
  m = model(k=(0, 0, 0, 0), max_deg=30.0)
  f = 543.0
  xs = [640.0 + f * math.radians(a) for a in (-10, -5, 0, 50, 5, 10, 15)]
  pieces = m.convert_line(0, 0.8, xs, [360.0] * len(xs))
  assert [len(p.pts) for p in pieces] == [3, 3] and m.stats.line_points_dropped == 1
  assert m.convert_line(1, 0.8, [xs[3]] * 3, [360.0] * 3) == [] and m.stats.lines_dropped == 1


def test_virtual_pinhole_scale_near_the_axis_matches_the_lens():
  m = model(k=(0, 0, 0, 0))
  du = m.to_virtual(640.0 + 5.0, 360.0)[0] - 640.0
  assert abs(du - 5.0 * m.virtual_f / 543.0) < 0.01          # small angles: pinhole and equidistant agree


@pytest.mark.parametrize("edit", [lambda d: d.update(extra=1), lambda d: d.update(version=2), lambda d: d["cameras"][0].update(cam=2),
                                  lambda d: d["cameras"][0]["lens"].update(k=[0, 0]), lambda d: d["cameras"][0]["lens"].update(fx=float("nan")),
                                  lambda d: d["cameras"][0]["extrinsics"].update(position=[1, 2]), lambda d: d["cameras"].clear(),
                                  lambda d: d["cameras"][0]["lens"].update(maxFieldDeg=95), lambda d: d.update(serial="bad serial!")])
def test_strict_parser_rejects(edit):
  d = copy.deepcopy(doc())
  edit(d)
  with pytest.raises(calibration.CalibrationError):
    calibration.parse(d)


def test_load_missing_malformed_and_wrong_serial(tmp_path):
  (tmp_path / "ok.json").write_text(json.dumps({**doc(), "serial": "S1"}))
  (tmp_path / "bad.json").write_text("{not json")
  assert calibration.load("ok.json", "S1", str(tmp_path)) is not None
  assert calibration.load("ok.json", "OTHER", str(tmp_path)) is None
  assert calibration.load("bad.json", "S1", str(tmp_path)) is None
  assert calibration.load("missing.json", "S1", str(tmp_path)) is None
