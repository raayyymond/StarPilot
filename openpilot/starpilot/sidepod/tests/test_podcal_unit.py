"""podcal: unit tests without the simulator: range table (design 2.2), mount bands and windows, store round trip and corruption,
garbage rejection and bounded memory of the facade, the sensord numbers (no capnp, no native build)."""
import math

import numpy as np
import pytest

from openpilot.starpilot.sidepod.podcal import budget, frames, mount, rot, store
from openpilot.starpilot.sidepod.podcal.facade import PodCalibrator
from openpilot.starpilot.sidepod.podcal.lens import Lens, rising_end
from openpilot.starpilot.sidepod.podcal.msg import MOUNT_FULL, MOUNT_INVALID, MOUNT_REDUCED, Reason

D = math.pi / 180


def sig(pitch, yaw, roll, h, x, y):
  return dict(pitch=pitch * D, yaw=yaw * D, roll=roll * D, height=h / 100, x=x / 100, y=y / 100)


@pytest.mark.parametrize("row,expect", [                     # (pitch, yaw, roll deg; height, x, y cm) -> m: the table of design 2.2, revision 4
  ((1.2, 1.3, 1.5, 10, 30, 6), 6.0),                         # first A1 evidence (2 mini-blocks)
  ((1.06, 1.15, 1.5, 10, 30, 6), 6.5),                       # A1 with 5-8 mini-blocks
  ((0.9, 1.0, 1.5, 10, 30, 6), 7.0),                         # IMU alignment mature, no lane lines
  ((0.55, 0.65, 1.5, 10, 30, 6), 7.5),                       # + lane direction B from its first 3 pairs, before G
  ((0.5, 0.6, 1.0, 10, 30, 6), 8.0),                         # + B and G, generic priors: the normal prototype state
  ((0.5, 0.6, 1.0, 2, 5, 3), 11.0),                          # + developer height override
  ((0.5, 0.6, 1.5, 2, 5, 3), 10.5),                          # ... before G
  ((0.5, 4.0, 1.0, 10, 30, 6), 6.0),                         # after a re-mount, heading sigma 4 deg
  ((0.5, 2.0, 1.0, 10, 30, 6), 8.0),                         # heading sigma 2 deg
])
def test_range_table_of_design_2_2(row, expect):
  assert budget.trusted_range(sig(*row)) == expect


def test_ceiling_starts_at_zero_rises_from_the_decided_side_and_restarts():
  lim = budget.RangeLimiter()
  for t in range(0, 20):
    assert lim.update(float(t), None, armed=False) == 0.0      # side not decided: nothing rises
  assert lim.update(20.0, None, armed=True) == pytest.approx(0.05)
  assert lim.update(60.0, None, armed=True) == pytest.approx(2.05)    # 0.05 m/s from the moment the side is decided, whatever the sigmas
  assert lim.update(61.0, 6.0, armed=True) == pytest.approx(2.10)
  assert lim.update(62.0, 1.0, armed=True) == 1.0              # drops to the computed value at once
  lim.restart()
  assert lim.update(63.0, 8.0, armed=True) == pytest.approx(0.05)


def test_roll_band_is_tested_on_the_estimate_plus_sigma():
  for sigma, full_to in ((1.0, 19.0), (1.5, 18.5)):
    b = mount.BandState()
    assert b.update((full_to - 0.1, 0, 0), frames.LEFT, sigma)[0] == MOUNT_FULL
    b = mount.BandState()
    assert b.update((full_to + 0.1, 0, 0), frames.LEFT, sigma)[0] == MOUNT_INVALID           # roll has no reduced band
  assert mount.BandState().update((0, 9.9, 0), frames.LEFT, 1.5)[0] == MOUNT_FULL      # pitch and yaw are tested on the estimate alone


def test_store_version_2_and_an_old_record_needs_calibration():
  assert store.VERSION == 2
  raw = store.dumps([_record("P0")], car="X")
  old = raw.replace(b'"version": 2', b'"version": 1')
  assert old != raw
  out, why = store.loads(old, car="X")
  assert out == {} and why == "version"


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
  b.settle()
  assert b.update((0, 9.9, 0), frames.LEFT)[0] == MOUNT_FULL
  band, reasons = b.update((0, 11.0, 0), frames.LEFT)
  assert band == MOUNT_REDUCED and Reason.tiltedDown in reasons
  assert b.update((0, 9.8, 0), frames.LEFT)[0] == MOUNT_REDUCED          # inside the limit but not by 0.5 deg
  assert b.update((0, 9.4, 0), frames.LEFT)[0] == MOUNT_FULL
  assert b.update((0, 0, 20.5), frames.LEFT)[0] == MOUNT_INVALID
  b = mount.BandState()
  assert b.update((19.9, 0, 0), frames.LEFT)[0] == MOUNT_FULL              # roll: the static lean limit of 20 deg, no reduced step
  assert b.update((20.1, 0, 0), frames.LEFT)[0] == MOUNT_INVALID
  assert b.update((float("nan"), 0, 0), frames.LEFT)[0] == MOUNT_INVALID


@pytest.mark.parametrize("axis,full,reduced", [(1, 10.0, 18.0), (2, 12.0, 20.0)])
def test_the_pitch_and_yaw_bands_at_their_limits(axis, full, reduced):
  for sign in (1.0, -1.0):
    for angle, band in ((full - 0.1, MOUNT_FULL), (full + 0.1, MOUNT_REDUCED), (reduced - 0.1, MOUNT_REDUCED), (reduced + 0.1, MOUNT_INVALID)):
      ang = [0.0, 0.0, 0.0]
      ang[axis] = sign * angle
      assert mount.BandState().update(ang, frames.LEFT)[0] == band, (angle, sign)


def test_lens_rays_cover_the_whole_picture_of_the_wide_lens():
  # the GC2093 wide lens: a Newton search started at theta = radius / f fails in the corners
  lens = Lens(1920, 1080, 737.4, 737.4, 960.0, 540.0, (0.332667621944272, 0.0011779524866091, 0.2553403235047206, -0.1375368302542302), 89.0)
  u, v = np.meshgrid(np.linspace(0.0, 1920.0, 385), np.linspace(0.0, 1080.0, 217))       # every 5 px, the four corners included
  uv = np.stack([u.ravel(), v.ravel()], 1)
  rays, _, ok = lens.rays(uv)
  assert ok.all() and np.abs(lens.pixels(rays) - uv).max() < 1e-6
  r_max = 737.4 * lens._theta_d(rising_end(lens.k))                                      # beyond the model: invalid, not a wrong ray
  _, t, ok = lens.rays([[960.0 + r_max - 0.01, 540.0], [960.0 + r_max + 0.01, 540.0], [960.0, 540.0 + 3 * r_max], [np.nan, 540.0]])
  assert ok.tolist() == [True, False, False, False] and t[0] < rising_end(lens.k)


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


def pitched(deg, role=frames.ROLE_FORWARD):
  nominal = frames.nominal_vehicle_from_camera(frames.LEFT, role)
  return rot.rot_y(math.radians(deg)) @ nominal, nominal


def test_the_detector_window_clip_is_flagged_like_the_lane_windows():
  lens = Lens()
  seen = {}
  for deg in (0.0, 3.0, 9.0, 25.0):
    tilted, nominal = pitched(deg)
    seen[deg] = mount.wanted_window(lens, tilted, nominal, frames.ROLE_FORWARD)[3]
  assert seen[0.0] == seen[3.0] == 0
  assert seen[9.0] == mount.DET_CLIPPED                              # the detector crop has less room than the lane crop
  assert seen[25.0] == mount.DET_CLIPPED | mount.LANE_CLIPPED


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
  c.feed_pod_lanes(1.0, 5, [])
  c.feed_pod_lanes(1.0, 0, "not a list")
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
