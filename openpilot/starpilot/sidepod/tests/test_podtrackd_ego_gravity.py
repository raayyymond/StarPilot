"""Ego yaw rate (gyroscope, standstill bias, carState fallback, fail-safe) and pod-IMU gravity into the core."""
import copy
import json

import numpy as np
import pytest

from openpilot.common.transformations.orientation import rot_from_euler
from openpilot.starpilot.sidepod import calibration
from openpilot.starpilot.sidepod.tests.test_podtrackd_util import (EXAMPLE, MS, T0, FakeCore, car_det, car_msg, extrinsics_msg, feed_stream,
                                                                   gyro_msg, imu_msg, loader, mirror, new_daemon, prime_bias, zone)

HZ104 = 9_615_385


def drive_gyro(d, t0, seconds, z, standstill, v=0.0, yaw_rate=0.0, car_every=10 * MS):
  """gyroscope at ~104 Hz plus carState at 100 Hz on one simulated clock; returns the end time."""
  t, next_g, next_c = t0, t0, t0
  end = t0 + int(seconds * 1e9)
  while t < end:
    if t >= next_g:
      d.on_gyro(gyro_msg(0.0, 0.0, z, t), t)
      next_g += HZ104
    if t >= next_c:
      d.on_car_state(car_msg(t, v=v, yaw_rate=yaw_rate, standstill=standstill), t)
      next_c += car_every
    t += MS
  return t


def test_standstill_bias_converges_and_freezes_when_moving():
  d = new_daemon()
  true_bias = 0.02                                                  # device z down axis reads -yaw; identity mount
  t = drive_gyro(d, T0, 90.0, -true_bias, standstill=True)
  assert abs(d.bias - true_bias) < 1e-3
  t = drive_gyro(d, t, 5.0, -(true_bias + 0.10), standstill=False, v=10.0)    # a 0.10 rad/s left turn on top of the bias
  assert abs(d.bias - true_bias) < 1e-3                             # frozen while moving
  assert abs(d.ego[-1].yaw_rate - 0.10) < 2e-3
  m = d.build(t)
  assert m.podTracks.health.yawSource == 1 and abs(m.podTracks.health.yawBiasRadS - true_bias) < 1e-3
  assert m.podTracks.health.mountIdentity                           # no extrinsicsCalibration yet


def test_standstill_bias_ignores_a_turning_car_that_claims_standstill():
  d = new_daemon()
  t = drive_gyro(d, T0, 20.0, -0.01, standstill=True)
  t = drive_gyro(d, t, 3.0, -0.5, standstill=True)                  # far from the bias: not bias
  assert abs(d.bias - 0.01) < 1e-3


def test_mount_rotation_from_extrinsics_and_flag():
  d = new_daemon()
  prime_bias(d)                                                    # a gyroscope without a standstill bias estimate is not trusted
  rpy = (0.02, 0.05, 0.1)
  d.on_extrinsics(extrinsics_msg(rpy))
  omega_calib = np.array([0.01, -0.02, -0.30])                     # calibrated frame: z down, so a left turn is negative z
  v = rot_from_euler(np.array(rpy)) @ omega_calib                  # what the device gyro measures
  d.on_car_state(car_msg(T0, v=10.0), T0)
  d.on_gyro(gyro_msg(*v, t_ns=T0 + MS), T0 + MS)
  d.on_car_state(car_msg(T0 + 2 * MS, v=10.0), T0 + 2 * MS)
  assert abs(d.ego[-1].yaw_rate - 0.30) < 1e-6
  assert not d.build(T0 + 3 * MS).podTracks.health.mountIdentity
  d.on_extrinsics(extrinsics_msg(rpy, calibrated=False))           # calibration lost: identity and flagged
  d.on_gyro(gyro_msg(*v, t_ns=T0 + 4 * MS), T0 + 4 * MS)
  assert d.build(T0 + 5 * MS).podTracks.health.mountIdentity


def test_source_selection_gyro_then_carstate_when_gyro_absent_or_gone():
  d = new_daemon()
  prime_bias(d)
  d.on_car_state(car_msg(T0, v=10.0, yaw_rate=0.07), T0)           # no gyroscope ever
  assert d.ego[-1].yaw_rate == pytest.approx(0.07) and d.build(T0 + MS).podTracks.health.yawSource == 2
  d.on_gyro(gyro_msg(0, 0, -0.30, T0 + 10 * MS), T0 + 10 * MS)
  d.on_car_state(car_msg(T0 + 20 * MS, v=10.0, yaw_rate=0.07), T0 + 20 * MS)
  assert d.ego[-1].yaw_rate == pytest.approx(0.30) and d.build(T0 + 21 * MS).podTracks.health.yawSource == 1
  d.on_car_state(car_msg(T0 + 300 * MS, v=10.0, yaw_rate=0.07), T0 + 300 * MS)    # gyroscope silent for 290 ms
  assert d.ego[-1].yaw_rate == pytest.approx(0.07) and d.build(T0 + 301 * MS).podTracks.health.yawSource == 2


def test_car_that_reports_zero_yaw_rate_still_gets_the_real_rotation_from_the_gyro():
  d = new_daemon()
  prime_bias(d)
  drive_gyro(d, T0, 2.0, -0.15, standstill=False, v=12.0, yaw_rate=0.0)       # a Honda: carState.yawRate stays 0
  assert all(abs(s.yaw_rate - 0.15) < 1e-6 for s in d.ego[-20:])


def test_no_ego_source_makes_both_sides_unknown_ego():
  d = new_daemon()
  t = feed_stream(d, T0, T0 + 1500 * MS, dets=lambda c, mid: [car_det()])
  assert zone(d.build(t), "left")[0] == "free"
  t = feed_stream(d, t, t + 450 * MS, dets=lambda c, mid: [car_det()], car=False)
  m = d.build(t)
  assert zone(m, "left") == ("unknown", "ego") and zone(m, "right") == ("unknown", "ego")
  assert m.podTracks.health.yawSource == 0 and len(m.podTracks.tracks) == 0
  t = feed_stream(d, t, t + 100 * MS, dets=lambda c, mid: [car_det()])           # back: warm-up first, never straight to free
  assert zone(d.build(t), "left")[0] == "unknown"


# ---------------------------------------------------------------- pod IMU gravity
REST = (0.0, -9.81, 0.0)           # camera-like frame, y down: the accelerometer reads +g upward = -y


def grav_calls(core):
  return [(cam, g) for call in core.gravity for cam, g in call]


def test_gravity_reaches_the_core_per_camera_and_health_mask():
  FakeCore.instances.clear()
  d = new_daemon()
  t = feed_stream(d, T0, T0 + 1200 * MS, dets=lambda c, mid: [car_det()], imu=REST)
  core = FakeCore.instances[-1]
  seen = grav_calls(core)
  assert len(seen) > 20 and all(g is not None for _, g in seen[4:])
  for _, g in seen[4:]:
    assert np.allclose(g, [0, 1, 0], atol=1e-6) and abs(np.linalg.norm(g) - 1) < 1e-9
  assert d.build(t).podTracks.health.gravityMask == 0b1111


def test_gravity_is_rotated_by_imu_to_camera_and_low_passed():
  doc = json.loads(EXAMPLE.read_text())
  for c in doc["cameras"]:
    c["imuToCamera"] = [0, 0, 1, 1, 0, 0, 0, 1, 0]                 # a proper rotation (cyclic axes)
  FakeCore.instances.clear()
  d = new_daemon()
  d.load_calibration = lambda name, serial: calibration.parse({**(mirror(doc) if serial.startswith("R") else copy.deepcopy(doc)), "serial": serial})
  d.set_preferences(d.prefs)
  t = feed_stream(d, T0, T0 + 600 * MS, dets=lambda c, mid: [car_det()], imu=(0.0, 0.0, 9.81))
  R = np.array([[0, 0, 1], [1, 0, 0], [0, 1, 0]], float)
  g = [g for _, g in grav_calls(FakeCore.instances[-1]) if g is not None][-1]
  assert np.allclose(g, R @ np.array([0, 0, -1.0]), atol=1e-6)    # imu gravity (0, 0, -1) -> camera frame
  # a single 3 g spike is smoothed (low-pass), the direction moves only slightly
  d.on_imu(imu_msg("left", [t + 10 * MS], [(9.81 * 3, 0, 9.81)]), t + 10 * MS)
  raw = -np.array([9.81 * 3, 0, 9.81]) / np.linalg.norm([9.81 * 3, 0, 9.81])
  rest = np.array([0, 0, -1.0])
  assert np.linalg.norm(d.imu["left"][1][-1] - rest) < 0.7 * np.linalg.norm(raw - rest)


def test_no_gravity_when_podimu_absent_or_stale():
  FakeCore.instances.clear()
  d = new_daemon()
  t = feed_stream(d, T0, T0 + 1000 * MS, dets=lambda c, mid: [car_det()])
  assert all(g is None for _, g in grav_calls(FakeCore.instances[-1]))
  assert d.build(t).podTracks.health.gravityMask == 0
  FakeCore.instances.clear()
  d = new_daemon()
  t = feed_stream(d, T0, T0 + 1500 * MS, dets=lambda c, mid: [car_det()], imu=REST, imu_until=T0 + 700 * MS)
  seen = grav_calls(FakeCore.instances[-1])
  assert any(g is not None for _, g in seen) and all(g is None for _, g in seen[-8:])      # IMU went silent: back to None
  assert d.build(t).podTracks.health.gravityMask == 0


def test_one_side_without_imu_only_loses_its_own_gravity():
  FakeCore.instances.clear()
  d = new_daemon()
  d.imu["right"] = ([], [])
  orig = d.on_imu
  d.on_imu = lambda msg, now: orig(msg, now) if str(msg.podImu.side) == "left" else None
  t = feed_stream(d, T0, T0 + 1000 * MS, dets=lambda c, mid: [car_det()], imu=REST)
  assert d.build(t).podTracks.health.gravityMask == 0b0011


def test_imu_refused_when_unsynced_or_malformed():
  d = new_daemon()
  m = imu_msg("left", [T0], [REST])
  m.podImu.syncState = "lost"
  d.on_imu(m, T0)
  m = imu_msg("left", [T0], [(0.0, 0.0, 0.0)])                      # zero accel: free fall or a dead sensor, not a direction
  d.on_imu(m, T0)
  m = imu_msg("left", [T0], [REST])
  m.podImu.timesConverted = False
  d.on_imu(m, T0)
  assert d.imu["left"][0] == []


def test_calibration_imu_to_camera_optional_and_validated():
  doc = json.loads(EXAMPLE.read_text())
  assert np.allclose(calibration.parse(doc).cameras[0].imu_to_camera, np.eye(3))
  doc["cameras"][0]["imuToCamera"] = [0, 0, 1, 1, 0, 0, 0, 1, 0]
  assert np.allclose(calibration.parse(doc).cameras[0].imu_to_camera[0], [0, 0, 1])
  for bad in ([1, 0, 0], [2, 0, 0, 0, 1, 0, 0, 0, 1], [1, 0, 0, 0, 1, 0, 0, 0, -1], "x"):
    d2 = copy.deepcopy(doc)
    d2["cameras"][0]["imuToCamera"] = bad
    with pytest.raises(calibration.CalibrationError):
      calibration.parse(d2)
  assert loader("a.json", "S") is not None
