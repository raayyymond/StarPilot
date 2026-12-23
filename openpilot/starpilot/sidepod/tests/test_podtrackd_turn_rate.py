"""The daemon reads the turn rate from the field sensord publishes (gyroscope.gyroUncalibrated, sensord frame): a live message, the same
message read back from a log, and static points through a constant turn."""
import math

import numpy as np
import pytest

from openpilot.cereal import log, messaging
from openpilot.starpilot.sidepod.podcal import frames as F
from openpilot.starpilot.sidepod.tests.test_podtrackd_util import MS, T0, car_msg, new_daemon, prime_bias
from openpilot.starpilot.sidepod.track.ego import EgoSample, EgoTrack

HZ104 = 9_615_385


def sensord_gyro(yaw_rate, t):
  """as openpilot's sensord publishes it (lsm6ds3_gyro.py), on a comma whose S0 axis points up: a left turn is +v[0]."""
  m = messaging.new_message("gyroscope")
  m.gyroscope.init("gyroUncalibrated").v = [float(yaw_rate), 0.0, 0.0]
  m.gyroscope.timestamp = int(t)
  m.logMonoTime = int(t)
  return m


def turn(daemon, yaw_rate, seconds, transform=lambda m: m, v=10.0):
  """gyroscope ~104 Hz, carState 100 Hz; this car's carState.yawRate is always 0."""
  t, next_g, next_c = T0, T0, T0
  while t < T0 + int(seconds * 1e9):
    if t >= next_g:
      daemon.on_gyro(transform(sensord_gyro(yaw_rate, t)), t)
      next_g += HZ104
    if t >= next_c:
      daemon.on_car_state(car_msg(t, v=v, yaw_rate=0.0), t)
      next_c += 10 * MS
    t += MS
  return [(s.t, s.speed, s.yaw_rate) for s in daemon.ego if s.t >= T0 * 1e-9]


def recorded(m):
  """the message as a replay gets it: written to a log as bytes and read back."""
  return next(iter(log.Event.read_multiple_bytes(m.to_bytes())))


def test_the_turn_rate_sensord_publishes_reaches_the_ego_motion():
  d = new_daemon()
  prime_bias(d)
  ego = turn(d, 0.2, 1.0)
  assert d.counters.ego_refused == 0
  assert ego[-1][2] == pytest.approx(0.2, abs=1e-6)       # float32 on the wire
  assert d.build(T0 + 1000 * MS).podTracks.health.yawSource == 1


def test_live_and_recorded_messages_give_the_same_ego_motion():
  live, replay = new_daemon(), new_daemon()
  prime_bias(live)
  prime_bias(replay)
  a, b = turn(live, -0.15, 1.0), turn(replay, -0.15, 1.0, transform=recorded)
  assert a == b and a[-1][2] == pytest.approx(-0.15, abs=1e-6)
  # the offline review tool's own reading of the same message: left positive = -z of the device frame
  assert -F.device_from_sensord([-0.15, 0.0, 0.0])[2] == pytest.approx(a[-1][2], abs=1e-6)


def test_a_constant_turn_keeps_static_points_still():
  d = new_daemon()
  prime_bias(d)
  w, v, secs = 0.2, 10.0, 3.0
  samples = turn(d, w, secs, v=v)
  track = EgoTrack()
  track.add([EgoSample(*s) for s in samples])
  t0, t1 = samples[0][0], samples[-1][0]
  p0 = np.array([15.0, 4.0, 1.0])                          # a static point, in the vehicle frame at t0
  got = np.linalg.inv(track.T(t1)) @ track.T(t0) @ p0
  dpsi = w * (t1 - t0)                                     # truth: a circular arc of radius v / w
  o = np.array([v / w * math.sin(dpsi), v / w * (1 - math.cos(dpsi))])
  c, s = math.cos(dpsi), math.sin(dpsi)
  truth = np.array([[c, s], [-s, c]]) @ (p0[:2] - o)
  assert np.hypot(*(got[:2] - truth)) < 0.05


def test_a_gyroscope_message_of_another_kind_is_refused_not_read():
  d = new_daemon()
  m = messaging.new_message("gyroscope")
  m.gyroscope.init("acceleration").v = [9.8, 0.0, 0.0]
  m.logMonoTime = m.gyroscope.timestamp = T0
  d.on_gyro(m, T0)
  assert d.counters.ego_refused == 1 and d.gyro_ns is None


def test_an_uncalibrated_gyroscope_message_is_not_counted_as_malformed():
  d = new_daemon()
  m = messaging.new_message("gyroscope")
  m.gyroscope.init("gyroUncalibrated").v = [0.1, 0.0, 0.0]
  m.logMonoTime = m.gyroscope.timestamp = T0
  d.dispatch("gyroscope", messaging.log_from_bytes(m.to_bytes()), T0)
  assert d.counters.malformed == 0 and d.gyro_ns == T0
