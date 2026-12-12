"""Frame chain of the pod calibration on physical facts (design 3.1): gravity, braking, turning, mirrored pods, nominal camera directions.

A recorded comma route (rlog.zst) is used when present: PODCAL_ROUTE = a route directory (segments `<route>--N/rlog.zst`), one segment
directory or one rlog.zst file; default /home/dudei/realdata.  Without it, or without capnp / zstandard / the cereal schema, the
route tests skip; the literal-number tests below carry the numbers measured on route 000000a3--80c8489766 (segment 4).
"""
import math
import os
from pathlib import Path

import numpy as np
import pytest

from openpilot.starpilot.sidepod.podcal import frames, rot
from openpilot.starpilot.sidepod.podcal.lens import Lens

G = frames.G
ROUTE_DIR = os.environ.get("PODCAL_ROUTE", "/home/dudei/realdata")
D = math.pi / 180.0


# ---------------------------------------------------------------- comma chain, literal numbers measured on a real route
# route 000000a3--80c8489766, segment 4, standstill samples: mean `accelerometer.acceleration.v`
S_AT_REST = np.array([9.68, 0.65, 0.36])


def test_comma_gravity_at_rest_reads_plus_g_on_vehicle_z():
  v = frames.vehicle_from_sensord((0.0, 0.0, 0.0)) @ S_AT_REST
  assert v[2] == pytest.approx(9.68) and v[2] > 0.95 * G
  assert abs(v[0]) < 0.5 and abs(v[1]) < 1.0
  d = frames.device_from_sensord(S_AT_REST)               # device z is down: the accelerometer reads up
  assert d[2] < -0.95 * G


def test_comma_braking_gives_negative_x_and_left_turn_positive_yaw():
  to_v = frames.vehicle_from_sensord((0.0, 0.0, 0.0))
  # a vehicle braking at 3 m/s^2: specific force (-3, 0, +g) in V; recorded comma axes: S = (g, 0, 3) (x of S is vertical, z of S points rearward)
  s = np.array([G, 0.0, 3.0])
  assert (to_v @ s)[0] == pytest.approx(-3.0) and (to_v @ s)[2] == pytest.approx(G)
  # a left turn at 0.2 rad/s: the recorded gyro x axis is the vertical one and reads positive
  w = to_v @ np.array([0.2, 0.0, 0.0])
  assert w[2] == pytest.approx(0.2) and abs(w[0]) < 1e-12 and abs(w[1]) < 1e-12


def test_calibration_hops_agree_with_openpilot_and_are_inverse():
  rpy = np.array([0.0, 0.03, -0.02])
  assert np.allclose(frames.device_from_calibrated(rpy) @ frames.calibrated_from_device(rpy), np.eye(3))
  try:
    from openpilot.common.transformations.orientation import rot_from_euler
  except ImportError:
    pytest.skip("openpilot.common.transformations not importable")
  assert np.allclose(frames.device_from_calibrated(rpy), rot_from_euler(rpy))
  # a vector that is straight ahead in the calibrated frame is straight ahead of the vehicle (x unchanged, y and z flipped by the axes)
  assert np.allclose(frames.vehicle_from_device(rpy) @ (frames.device_from_calibrated(rpy) @ [1.0, 0, 0]), [1.0, 0, 0])
  assert np.allclose(frames.VEHICLE_FROM_CALIBRATED @ [0, 1.0, 0], [0, -1.0, 0]) and np.linalg.det(frames.DEVICE_FROM_SENSORD) == pytest.approx(1.0)


# ---------------------------------------------------------------- pod chain on the bench
def test_pod_upright_reads_plus_g_on_body_z_and_tilts_have_the_stated_signs():
  r_vb = frames.vehicle_from_body_nominal(frames.LEFT)
  up_b = r_vb.T @ np.array([0, 0, G])                      # specific force of an upright pod, in B
  assert np.allclose(up_b, [0, 0, G])
  # tip the outward face (+y of B) down by 10 deg: B y reads negative (the pod is rotated by -10 deg about x)
  tipped = rot.from_euler(-10 * D, 0, 0)
  assert (tipped.T @ np.array([0, 0, G]))[1] < -1.0
  # rotating the pod counter-clockwise seen from above is positive gyro z in B and in V (the right pod too: z is not turned over)
  for side in frames.SIDES:
    w_b = frames.vehicle_from_body_nominal(side).T @ np.array([0, 0, 0.3])
    assert w_b[2] == pytest.approx(0.3)


def test_right_pod_is_the_left_pod_turned_180_deg_about_z():
  left, right = frames.vehicle_from_body_nominal(frames.LEFT), frames.vehicle_from_body_nominal(frames.RIGHT)
  assert np.allclose(right @ [1.0, 0, 0], [-1.0, 0, 0]) and np.allclose(right @ [0, 0, 1.0], [0, 0, 1.0])
  assert np.allclose(left, np.eye(3))
  # B x points towards physical camera 0: forward on the left, rearward on the right; the role map follows
  assert [frames.role_of_physical(frames.LEFT, p) for p in (0, 1)] == [frames.ROLE_FORWARD, frames.ROLE_REAR]
  assert [frames.role_of_physical(frames.RIGHT, p) for p in (0, 1)] == [frames.ROLE_REAR, frames.ROLE_FORWARD]


def _camera_vectors(side, role):
  r = frames.nominal_vehicle_from_camera(side, frames.physical_of_role(side, role))
  return r[:, 0], r[:, 1], r[:, 2]                         # right, down, optical axis in V


@pytest.mark.parametrize("role", [frames.ROLE_FORWARD, frames.ROLE_REAR])
def test_left_and_right_pods_map_to_mirrored_extrinsics(role):
  m = np.diag([1.0, -1.0, 1.0])
  rl, dl, fl = _camera_vectors(frames.LEFT, role)
  rr, dr, fr = _camera_vectors(frames.RIGHT, role)
  assert np.allclose(fr, m @ fl) and np.allclose(dr, m @ dl)         # optical axis and down mirror
  assert np.allclose(rr, -(m @ rl))                                    # the picture is not mirrored: right turns into -(mirror)
  want_yaw = {frames.ROLE_FORWARD: 45.0, frames.ROLE_REAR: 135.0}[role]
  assert math.degrees(math.atan2(fl[1], fl[0])) == pytest.approx(want_yaw)
  assert math.degrees(math.atan2(fr[1], fr[0])) == pytest.approx(-want_yaw)
  assert math.degrees(math.asin(-fl[2])) == pytest.approx(30.0)       # 30 deg down


def test_nominal_chain_reproduces_the_design_directions_and_pixels():
  lens = Lens()                                           # design lens: 1920 x 1280, equidistant f = 815 px
  for side in frames.SIDES:
    for role, want_u in ((frames.ROLE_FORWARD, 1624.7), (frames.ROLE_REAR, 295.3)):
      # the right pod's picture is the left pod's picture: same pixels for the same role
      r_vc = frames.nominal_vehicle_from_camera(side, frames.physical_of_role(side, role))
      d = frames.travel_direction_in_camera(r_vc, role)
      assert math.degrees(math.acos(d[2])) == pytest.approx(52.2, abs=0.1)         # design 3.3: 52.2 deg off the optical axis
      u, v = lens.pixels(d[None])[0]
      # side-dependent: for the right pod the road runs to the other side of the picture
      if side == frames.LEFT:
        assert u == pytest.approx(want_u, abs=0.5) and v == pytest.approx(307.7, abs=0.5)
      else:
        assert u == pytest.approx(1920 - want_u, abs=0.5) and v == pytest.approx(307.7, abs=0.5)
  # independent trigonometry for the left forward camera: right = (sin y, -cos y, 0), down = (-sin p cos y, -sin p sin y, -cos p)
  y, p = 45 * D, 30 * D
  d = np.array([math.sin(y), -math.sin(p) * math.cos(y), math.cos(p) * math.cos(y)])
  assert np.allclose(frames.travel_direction_in_camera(frames.nominal_vehicle_from_camera(frames.LEFT, 0), frames.ROLE_FORWARD), d)


def test_travel_direction_is_in_front_of_the_camera_for_both_roles():
  for side in frames.SIDES:
    for role in (frames.ROLE_FORWARD, frames.ROLE_REAR):
      r = frames.nominal_vehicle_from_camera(side, frames.physical_of_role(side, role))
      assert frames.travel_direction_in_camera(r, role)[2] > 0.5


# ---------------------------------------------------------------- a recorded comma route
def _segments():
  p = Path(ROUTE_DIR)
  if p.is_file():
    return [p]
  if (p / "rlog.zst").is_file():
    return [p / "rlog.zst"]
  return sorted(p.glob("*/rlog.zst")) if p.is_dir() else []


def _read_segment(path):
  """-> dict of arrays {acc (t, 3 numbers), gyro, car (t, vEgo, aEgo, steer deg, standstill)} or skips"""
  capnp = pytest.importorskip("capnp")
  zstandard = pytest.importorskip("zstandard")
  cereal = Path(__file__).resolve().parents[3] / "cereal"
  car = cereal.parents[1] / "opendbc_repo" / "opendbc" / "car"
  if not (cereal / "log.capnp").is_file() or not car.is_dir():
    pytest.skip("cereal schema not found")
  try:
    capnp.remove_import_hook()
    log = capnp.load(str(cereal / "log.capnp"), imports=[str(car), str(cereal)])
  except Exception as e:                                   # the schema is shared with other work in progress: skip, do not fail
    pytest.skip(f"cereal schema does not load: {type(e).__name__}")
  with open(path, "rb") as f:
    raw = zstandard.ZstdDecompressor().stream_reader(f).read()
  acc, gyro, car_rows = [], [], []
  for e in log.Event.read_multiple_bytes(raw):
    w = e.which()
    if w == "accelerometer":
      acc.append([e.logMonoTime * 1e-9, *e.accelerometer.acceleration.v])
    elif w == "gyroscope" and e.gyroscope.which() == "gyroUncalibrated":
      gyro.append([e.logMonoTime * 1e-9, *e.gyroscope.gyroUncalibrated.v])
    elif w == "carState":
      car_rows.append([e.logMonoTime * 1e-9, e.carState.vEgo, e.carState.aEgo, e.carState.steeringAngleDeg, float(e.carState.standstill)])
  return {"acc": np.array(acc), "gyro": np.array(gyro), "car": np.array(car_rows)}


@pytest.fixture(scope="module")
def route_facts():
  """accumulates standstill / braking / turning evidence over the first segments of the route"""
  segs = _segments()
  if not segs:
    pytest.skip(f"no recorded comma route (set PODCAL_ROUTE; looked in {ROUTE_DIR})")
  to_v = frames.vehicle_from_sensord((0.0, 0.0, 0.0))
  rest, brake, left, right = [], [], [], []
  for path in segs[:8]:
    s = _read_segment(path)
    if len(s["car"]) < 100 or len(s["acc"]) < 100 or len(s["gyro"]) < 100:
      continue
    t = s["car"][:, 0]
    a_v = np.stack([np.interp(t, s["acc"][:, 0], (to_v @ s["acc"][:, 1:].T)[k]) for k in range(3)], 1)
    w_v = np.stack([np.interp(t, s["gyro"][:, 0], (to_v @ s["gyro"][:, 1:].T)[k]) for k in range(3)], 1)
    v, a, steer, still = s["car"][:, 1], s["car"][:, 2], s["car"][:, 3], s["car"][:, 4] > 0
    rest += list(a_v[still])
    brake += list(a_v[(a < -1.0) & (v > 2.0)] - a_v[still].mean(0) if still.any() else [])
    left += list(w_v[(steer > 20) & (v > 3)])
    right += list(w_v[(steer < -20) & (v > 3)])
    if len(rest) > 100 and len(brake) > 20 and len(left) > 20 and len(right) > 20:
      break
  return {k: np.array(x) for k, x in (("rest", rest), ("brake", brake), ("left", left), ("right", right))}


def test_route_gravity_at_standstill_is_plus_g_on_vehicle_z(route_facts):
  r = route_facts["rest"]
  if len(r) < 100:
    pytest.skip("no standstill in the route")
  m = r.mean(0)
  assert m[2] > 0.95 * G and abs(m[0]) < 2.0 and abs(m[1]) < 2.0


def test_route_braking_is_negative_along_vehicle_x(route_facts):
  b = route_facts["brake"]
  if len(b) < 20:
    pytest.skip("no braking after a standstill in the route")
  assert b[:, 0].mean() < -0.5


def test_route_turns_have_the_signs_of_yaw_about_vehicle_z(route_facts):
  if len(route_facts["left"]) < 20 or len(route_facts["right"]) < 20:
    pytest.skip("route has no left and right turns")
  assert route_facts["left"][:, 2].mean() > 0.01 and route_facts["right"][:, 2].mean() < -0.01
