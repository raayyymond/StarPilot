"""Calibration file loading and the fisheye -> virtual pinhole adapter."""
import copy
import dataclasses
import json
import math

import numpy as np
import pytest

from openpilot.starpilot.sidepod import calibration
from openpilot.starpilot.sidepod.podcal.lens import rising_end
from openpilot.starpilot.sidepod.tests.test_podtrackd_util import EXAMPLE, example_document, mirror


def doc():
  return json.loads(EXAMPLE.read_text())


def model(k=(0.02, -0.01, 0.003, -0.0005), max_deg=50.0):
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
  for _ in range(5000):                  # the accepted part of the sensor is about 40 %: the virtual image lies inside the field limit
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


# the GC2093 wide lens: close to f tan(theta), its curve turns back at 77 deg; a Newton search started at theta = radius / f fails in the corners
GC2093_K = (0.332667621944272, 0.0011779524866091, 0.2553403235047206, -0.1375368302542302)


def test_the_whole_picture_of_the_wide_lens_inverts_and_beyond_the_model_is_nan():
  m = model()
  m = dataclasses.replace(m, lens=calibration.Lens(737.4, 737.4, 960.0, 540.0, GC2093_K, 50.0))
  worst = 0.0
  for u in np.linspace(0.0, 1920.0, 193):
    for v in np.linspace(0.0, 1080.0, 109):                                    # every 10 px, the four corners included
      ray, theta = m.pixel_to_ray(float(u), float(v))
      assert math.isfinite(theta), (u, v)
      ub, vb = m.ray_to_pixel(ray)
      worst = max(worst, abs(ub - u), abs(vb - v))
  assert worst < 1e-6
  end = rising_end(GC2093_K)
  r_max = 737.4 * m._theta_d(end)
  assert math.isfinite(m.pixel_to_ray(960.0 + r_max - 0.01, 540.0)[1])
  assert math.isnan(m.pixel_to_ray(960.0 + r_max + 0.01, 540.0)[1]) and m.to_virtual(960.0 + r_max + 0.01, 540.0) is None


def test_points_beyond_the_field_limit_are_not_inverted_and_the_rest_is_unchanged():
  m = model()
  m = dataclasses.replace(m, width=1920, height=1080, lens=calibration.Lens(737.4, 737.4, 960.0, 540.0, GC2093_K, 50.0))

  def full(u, v):                                                              # to_virtual without its early return
    ray, theta = m.pixel_to_ray(u, v)
    if not theta <= math.radians(50.0) or not ray[2] > 1e-6:
      return None
    x, y = m.virtual_f * ray[0] / ray[2] + 960.0, m.virtual_f * ray[1] / ray[2] + 540.0
    return (x, y) if 0.0 <= x <= 1919.0 and 0.0 <= y <= 1079.0 else None
  inside = outside = 0
  for u in np.linspace(-200.0, 2120.0, 117):
    for v in np.linspace(-200.0, 1280.0, 75):
      p = m.to_virtual(float(u), float(v))
      assert p == full(float(u), float(v)), (u, v)
      inside, outside = inside + (p is not None), outside + (p is None)
  assert inside > 1000 and outside > 1000
  r = 737.4 * m._theta_d(math.radians(50.0))                                    # 850 px: the edge of the field

  def forbidden(theta_d):
    raise AssertionError("inverted a point beyond the field limit")
  m.theta_from_distorted = forbidden
  for u, v in ((960.0 + r + 0.01, 540.0), (0.0, 0.0), (1920.0, 1080.0), (5000.0, 540.0)):
    assert m.to_virtual(u, v) is None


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
                                  lambda d: d["cameras"][0]["lens"].update(maxFieldDeg=95), lambda d: d.update(serial="bad serial!"),
                                  lambda d: d.pop("provenance"), lambda d: d.update(provenance="guess")])
def test_strict_parser_rejects(edit):
  d = copy.deepcopy(doc())
  edit(d)
  with pytest.raises(calibration.CalibrationError):
    calibration.parse(d)


def test_load_missing_malformed_and_wrong_serial(tmp_path):
  (tmp_path / "ok.json").write_text(json.dumps({**doc(), "serial": "S1", "provenance": "measured"}))
  (tmp_path / "bad.json").write_text("{not json")
  assert calibration.load("ok.json", "S1", str(tmp_path)) is not None
  assert calibration.load("ok.json", "OTHER", str(tmp_path)) is None
  assert calibration.load("bad.json", "S1", str(tmp_path)) is None
  assert calibration.load("missing.json", "S1", str(tmp_path)) is None


# ---------------------------------------------------------------- M5: the virtual image must cover the accepted field
def test_max_field_beyond_the_virtual_image_is_refused():
  # before: maxFieldDeg 70 with a 100 degree virtual camera was accepted; points 50-70 degrees off axis mapped to x ~ 2100 px
  d = doc()
  d["cameras"][0]["lens"]["maxFieldDeg"] = 70.0
  with pytest.raises(calibration.CalibrationError):
    calibration.parse(d)
  d["cameras"][0]["lens"]["maxFieldDeg"] = 50.0
  assert calibration.parse(d).cameras[0].lens.max_field_deg == 50.0
  d["cameras"][0]["lens"].pop("maxFieldDeg")                           # the default follows the virtual field of view
  d["cameras"][0]["virtual"]["hfovDeg"] = 60.0
  assert calibration.parse(d).cameras[0].lens.max_field_deg == 30.0


def test_points_outside_the_virtual_image_are_dropped_never_clamped():
  m = model(k=(0, 0, 0, 0))
  # centre column, 5 px from the top of the sensor: 0.654 rad off axis -> virtual row -56 (the virtual image is only 720 rows high)
  assert m.to_virtual(640.0, 5.0) is None
  det = m.convert_detection(0, 0.9, [640.0] * 5, [5.0] * 5, [1.0] * 5)
  assert det is None and m.stats.detections_dropped == 1
  det = m.convert_detection(0, 0.9, [700.0, 760.0, 760.0, 700.0, 640.0], [500.0, 500.0, 440.0, 440.0, 5.0], [1.0] * 5)
  assert det is not None and det.kp[4, 2] == 0.0 and m.stats.keypoints_dropped == 1
  assert m.convert_line(0, 0.8, [640.0] * 3, [4.0, 5.0, 6.0]) == [] and m.stats.line_points_dropped == 3
  inside = [m.to_virtual(float(u), float(v)) for u in range(0, 1280, 40) for v in range(0, 720, 40)]
  assert all(p is None or (0 <= p[0] <= 1279 and 0 <= p[1] <= 719) for p in inside)


# ---------------------------------------------------------------- M1: malformed messages and the Newton step never raise
def test_malformed_detection_and_line_shapes_are_dropped_and_counted():
  m = model()
  five = [700.0, 720.0, 740.0, 760.0, 780.0]
  assert m.convert_detection(0, 0.9, five, five[:4], [1.0] * 5) is None      # before: ValueError from zip(strict=True)
  assert m.convert_detection(0, 0.9, five, five, [1.0] * 4) is None
  assert m.convert_detection(0, 0.9, five[:4], five[:4], [1.0] * 4) is None
  assert m.convert_detection(0, float("nan"), five, five, [1.0] * 5) is None
  assert m.convert_line(0, 0.8, five, five[:3]) == []                         # before: ValueError
  assert m.convert_line(0, float("inf"), five, five) == []
  assert m.stats.malformed == 6
  assert m.convert_detection(0, 0.9, five, [500.0] * 5, [1.0] * 5) is not None and m.stats.malformed == 6


def test_vanishing_distortion_derivative_drops_the_point_instead_of_raising():
  m = model(k=(0, 0, 0, 0))
  bad = dataclasses.replace(m, lens=dataclasses.replace(m.lens, k=(-1.0 / 3.0, 0.0, 0.0, 0.0)))   # d theta_d / d theta = 0 at theta = 1
  assert bad._dtheta_d(1.0) == 0.0
  assert math.isnan(bad.theta_from_distorted(1.0))                           # before: ZeroDivisionError
  assert bad.to_virtual(640.0 + 543.0, 360.0) is None
  assert bad.convert_line(0, 0.8, [640.0 + 543.0] * 3, [360.0] * 3) == []
  d = doc()
  d["cameras"][0]["lens"]["k"] = [-1.0 / 3.0, 0.0, 0.0, 0.0]
  d["cameras"][0]["lens"]["maxFieldDeg"] = 50.0
  assert calibration.parse(d)                                                # monotonic over 50 degrees (0.87 rad < 1): fine
  d["cameras"][0]["lens"]["k"] = [-1.0, 0.0, 0.0, 0.0]
  with pytest.raises(calibration.CalibrationError):                          # a lens that turns back inside the accepted field
    calibration.parse(d)


# ---------------------------------------------------------------- M6: provenance and side
def test_provenance_is_required_and_example_never_loads_outside_tests(tmp_path):
  for provenance, loads in (("measured", True), ("nominal", True), ("example", False)):
    (tmp_path / f"{provenance}.json").write_text(json.dumps({**doc(), "serial": "S1", "provenance": provenance}))
    assert (calibration.load(f"{provenance}.json", "S1", str(tmp_path)) is not None) is loads, provenance
  assert calibration.load("example.json", "S1", str(tmp_path), allow_example=True).provenance == "example"
  d = doc()
  del d["provenance"]
  (tmp_path / "none.json").write_text(json.dumps({**d, "serial": "S1"}))
  assert calibration.load("none.json", "S1", str(tmp_path)) is None
  assert EXAMPLE.read_text().count('"provenance": "example"') == 1          # the shipped example says what it is


def test_calibration_digest_follows_the_content():
  a, b = calibration.parse(doc()), calibration.parse(doc())
  d = doc()
  d["cameras"][1]["extrinsics"]["yawDeg"] = 140.0
  assert a.digest == b.digest != "" and calibration.parse(d).digest != a.digest


def test_side_rule_accepts_the_mount_variation_and_refuses_the_other_side():
  left, right = example_document("L"), mirror(example_document("L"))
  assert calibration.parse(left).side_mismatch("left") is None and calibration.parse(right).side_mismatch("right") is None
  assert "right" in calibration.parse(left).side_mismatch("right")           # a left geometry under a right entry (before: accepted)
  assert "left" in calibration.parse(right).side_mismatch("left")
  for jitter in (-8.0, 8.0, 25.0):                                           # the +-5-8 degree mounting variation, and up to 25
    d = example_document("L")
    for c in d["cameras"]:
      c["extrinsics"]["yawDeg"] += jitter
    assert calibration.parse(d).side_mismatch("left") is None, jitter
  d = example_document("L")
  d["cameras"][0]["extrinsics"]["yawDeg"] = 45.0 + 35.0
  assert calibration.parse(d).side_mismatch("left") is not None             # 35 degrees off the nominal mount
  d = example_document("L")
  d["cameras"][1]["extrinsics"]["yawDeg"] = 45.0                             # camera 1 pointing forward: not a rear camera
  assert calibration.parse(d).side_mismatch("left") is not None
  d = example_document("L")
  d["cameras"][0]["extrinsics"]["position"][1] = 0.05                        # on the centre line: belongs to neither side
  assert calibration.parse(d).side_mismatch("left") is not None and calibration.parse(d).side_mismatch("right") is not None


def test_the_other_camera_order_is_accepted_only_with_a_valid_pod_record():
  from openpilot.starpilot.sidepod.tests.test_podcal_record import odd_document
  # the file rule wants camera 0 forward on the car on either side; with the pod's body the right pod's camera 0 is forward only when flip is 1
  for side, other, flip in (("left", "right", 1), ("right", "left", 0)):
    swapped = calibration.parse(odd_document(side=side, flip=flip))
    assert swapped.side_mismatch(side) is None
    assert swapped.side_mismatch(other) is not None                                      # the positions still say which side
    assert set(swapped.calibs(side)) == {f"{side[0]}0", f"{side[0]}1"}
    assert calibration.parse(odd_document(side=side, flip=flip, block=False)).side_mismatch(side) is not None
    refused = odd_document(side=side, flip=flip)
    refused["podRecord"]["calFieldDeg"] = 20.0
    assert calibration.parse(refused).side_mismatch(side) is not None
  half = odd_document(flip=1)
  half["cameras"][0]["extrinsics"]["yawDeg"] = 100.0                                     # one camera near neither mount
  assert calibration.parse(half).side_mismatch("left") is not None
