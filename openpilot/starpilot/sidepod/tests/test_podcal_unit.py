"""podcal: unit tests without the simulator: range table (design 2.2), mount bands and windows, store round trip and corruption,
garbage rejection and bounded memory of the facade, the sensord numbers (no capnp, no native build)."""
import math

import numpy as np
import pytest

from openpilot.starpilot.sidepod.podcal import budget, frames, mount, store
from openpilot.starpilot.sidepod.podcal.facade import PodCalibrator
from openpilot.starpilot.sidepod.podcal.lens import Lens
from openpilot.starpilot.sidepod.podcal.msg import MOUNT_FULL, MOUNT_INVALID, MOUNT_REDUCED, Reason

D = math.pi / 180


def sig(pitch, yaw, roll, h, x, y):
  return dict(pitch=pitch * D, yaw=yaw * D, roll=roll * D, height=h / 100, x=x / 100, y=y / 100)


@pytest.mark.parametrize("row,expect", [
  ((0.9, 1.0, 0.9, 10, 30, 6), 7.0),
  ((0.5, 0.6, 0.9, 10, 30, 6), 8.0),
  ((0.5, 0.6, 0.9, 2, 5, 3), 11.0),
  ((0.5, 4.0, 0.9, 10, 30, 6), 6.0),
  ((0.5, 2.0, 0.9, 10, 30, 6), 8.0),
])
def test_range_table_of_design_2_2(row, expect):
  assert budget.trusted_range(sig(*row)) == expect


def test_range_garbage_and_limiter():
  bad = sig(0.5, 0.6, 0.9, 10, 30, 6)
  bad["yaw"] = float("nan")
  assert budget.trusted_range(bad) == 0.0
  lim = budget.RangeLimiter()
  assert lim.update(0.0, 8.0) == 0.0                       # first call: nothing rises
  assert lim.update(10.0, 8.0) == pytest.approx(0.5)
  assert lim.update(20.0, 8.0) == pytest.approx(1.0)
  assert lim.update(21.0, 0.2) == 0.2                      # falls at once
  lim2 = budget.RangeLimiter()
  lim2.update(100.0, 0.0)
  v = lim2.update(50.0, 8.0)
  assert v == 0.0


def test_bands_and_hysteresis():
  b = mount.BandState()
  assert b.update((0, 9.9, 0), frames.LEFT)[0] == MOUNT_FULL
  band, reasons = b.update((0, 11.0, 0), frames.LEFT)
  assert band == MOUNT_REDUCED and Reason.tiltedDown in reasons
  assert b.update((0, 9.8, 0), frames.LEFT)[0] == MOUNT_REDUCED          # inside the limit but not by 0.5 deg
  assert b.update((0, 9.4, 0), frames.LEFT)[0] == MOUNT_FULL
  assert b.update((0, 0, 16.0), frames.LEFT)[0] == MOUNT_INVALID
  b = mount.BandState()
  assert b.update((9.0, 0, 0), frames.LEFT)[0] == MOUNT_REDUCED            # roll: full only to 8 deg
  assert b.update((13.0, 0, 0), frames.LEFT)[0] == MOUNT_INVALID
  assert b.update((float("nan"), 0, 0), frames.LEFT)[0] == MOUNT_INVALID


def test_window_offsets_quantised_and_limited():
  lens = Lens()
  nominal = frames.nominal_vehicle_from_camera(frames.LEFT, frames.ROLE_FORWARD)
  dx, dy, ddy, limited = mount.wanted_window(lens, nominal, nominal, frames.ROLE_FORWARD)
  assert (dx, dy, ddy, limited) == (0, 0, 0, False)
  tilted = np.array([[math.cos(0.05), 0, math.sin(0.05)], [0, 1, 0], [-math.sin(0.05), 0, math.cos(0.05)]]) @ nominal
  dx, dy, ddy, limited = mount.wanted_window(lens, tilted, nominal, frames.ROLE_FORWARD)
  assert dx % 8 == 0 and dy % 8 == 0 and abs(dy) <= 256 and abs(ddy) <= 86 and abs(dx) <= 320
  far = np.array([[math.cos(0.5), 0, math.sin(0.5)], [0, 1, 0], [-math.sin(0.5), 0, math.cos(0.5)]]) @ nominal
  assert mount.wanted_window(lens, far, nominal, frames.ROLE_FORWARD)[3]


def test_window_steer_hysteresis():
  s = mount.WindowSteer()
  assert s.update(0.0, (8, 8, 8)) == (0, 0, 0)               # within 16 px: nothing
  assert s.update(1.0, (24, 0, 0)) == (0, 0, 0)
  assert s.update(5.0, (24, 0, 0)) == (0, 0, 0)               # not yet 10 s
  assert s.update(12.0, (24, 0, 0)) == (24, 0, 0)
  assert s.update(30.0, (80, 0, 0)) == (24, 0, 0)             # at most once per 60 s
  assert s.update(75.0, (80, 0, 0)) == (80, 0, 0)
  assert s.update(76.0, (-40, 8, 0), mount_event=True) == (-40, 8, 0)    # immediately on a mount event


def _record(serial="P0", crc=7):
  return store.PodRecord(serial, crc, (0.0, 0.0, 1.0), (0.01, -0.02, 0.0), tuple(np.eye(3).ravel()), (0.01, 0.01, 0.02), 4, 3)


def test_store_round_trip_and_corruption():
  raw = store.dumps([_record("P0"), _record("P1", 9)], car="X")
  out, why = store.loads(raw, car="X")
  assert why == "" and set(out) == {"P0", "P1"} and out["P1"].factory_crc == 9
  assert store.loads(raw, car="Y")[1] == "other car"
  assert store.loads(b"", car="X")[0] == {}
  assert store.loads(b"\xff\xfe", car="X")[0] == {}
  bad = raw.replace(b'"nA1": 4', b'"nA1": 5')
  assert store.loads(bad, car="X")[1] == "crc"
  for cut in range(0, len(raw), 7):
    assert isinstance(store.loads(raw[:cut], car="X")[0], dict)           # never raises
  rng = np.random.default_rng(3)
  for _ in range(200):                                                     # random byte damage is never half-used
    b = bytearray(raw)
    b[int(rng.integers(len(b)))] = int(rng.integers(256))
    out, why = store.loads(bytes(b), car="X")
    assert (not out) or bytes(b) == raw or why == ""
  assert store.loads(b"x" * 20000, car="X")[1] == "empty or too large"
  assert len(store.loads(store.dumps([_record(f"P{i}") for i in range(12)], car="X"), car="X")[0]) == 8


def _fed(c, n=500):
  for i in range(n):
    t = i * 0.01
    c.feed_comma_imu(t, (9.8, 0.1, 0.2), (0.0, 0.0, 0.0))
    c.feed_pod_imu(t, (0.1, 0.2, 9.8), (0.0, 0.0, 0.0))
    c.feed_car(t, 10.0, False, True, 0.0, False)


def test_garbage_is_rejected_and_counted():
  c = PodCalibrator("P0")
  nan, inf = float("nan"), float("inf")
  c.feed_comma_imu(nan, (0, 0, 0), (0, 0, 0))
  c.feed_comma_imu(1.0, (nan, 0, 0), (0, 0, 0))
  c.feed_comma_imu(1.0, (0, 0), (0, 0, 0))
  c.feed_pod_imu(1.0, (inf, 0, 0), (0, 0, 0))
  c.feed_pod_imu(1.0, None, (0, 0, 0))
  c.feed_car(nan, 1.0, False, True, 0.0, False)
  c.feed_car(1.0, -1.0, False, True, nan, False)
  c.feed_comma_lanes(1.0, nan, 0.9, 0.0, 0.9, 0.0)
  c.feed_comma_calibration((nan, 0, 0), True)
  c.feed_pod_lanes(1.0, 5, 0, [])
  c.feed_pod_lanes(1.0, 0, 0, "not a list")
  c.feed_object(nan, 0, True)
  assert c.stats.get("garbage", 0) + c.al.counters.get("garbage") >= 8
  _fed(c, 300)
  c.feed_pod_imu(0.5, (0.1, 0.2, 9.8), (0, 0, 0))               # time going backwards
  c.feed_comma_imu(0.5, (9.8, 0.1, 0.2), (0, 0, 0))
  p = c.step(3.0)
  assert p.status.name in ("uncalibrated", "calibrating") and not p.sideConfirmed and p.side == "unknown"
  assert all(cam.trustedRangeM == 0.0 for cam in p.cameras)
  assert c.step(nan) is not None


def test_memory_is_bounded():
  c = PodCalibrator("P0")
  sizes = []
  for k in range(3):
    _fed(c, 4000)
    sizes.append((len(c.v_hist), len(c.al.__dict__), sum(len(v) if hasattr(v, "__len__") else 0 for v in c.__dict__.values())))
  assert sizes[1] == sizes[2] or sizes[2][2] <= sizes[1][2] + 5


def test_sensord_numbers_are_the_vehicle_frame_reversed():
  """at rest the comma's sensord accelerometer reads (+g, 0, 0) with the device level: V z up reads +g (design 3.1 row 1 corrected)"""
  r = frames.vehicle_from_sensord((0.0, 0.0, 0.0))
  assert np.allclose(r @ np.array([frames.G, 0, 0]), [0, 0, frames.G], atol=1e-9)
  assert np.allclose(r @ r.T, np.eye(3)) and np.linalg.det(r) == pytest.approx(1.0)
