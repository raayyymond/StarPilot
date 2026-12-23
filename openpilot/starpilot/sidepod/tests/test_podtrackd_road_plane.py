"""What the daemon's tracker may take from the pod's sensors (first recorded drive, 2026-12):
  - the road plane is the mounting calibration's, constant: the pod accelerometer also reads braking and turning (1 m/s2 = 5.8 deg of
    'tilt'), and the cars-of-standard-size correction made the front and rear camera disagree more (podtrackd.POD_PLANE_MODE)."""
import dataclasses

import numpy as np
import pytest

from openpilot.starpilot.sidepod.tests.test_podtrackd_util import new_daemon
from openpilot.starpilot.sidepod.tests.test_track_scene import Car, make_calib, render
from openpilot.starpilot.sidepod.track import Measurements, PodTracker, native
from openpilot.starpilot.sidepod.track.ego import EgoSample

CORES = ["python", "native"]
G = 9.80665


def make(core, cfg):
  calibs = {n: make_calib(n) for n in ("L0", "L1", "R0", "R1")}
  return (PodTracker if core == "python" else native.NativePodTracker)(cfg, list(calibs.values())), calibs


def drive(core, cfg, car, accel=0.0, t_accel=6.0, n=75):
  """`car` seen for n cycles of 100 ms; from t_accel on the pod accelerometer also reads `accel` m/s2 along the vehicle x axis."""
  tr, calibs = make(core, cfg)
  outs = []
  for k in range(n):
    t = (k + 1) * 0.1
    frames = render([car], calibs, lambda j, t=t: t - 0.01 * (3 - j), t)
    a = accel if t > t_accel else 0.0
    for f in frames:
      g = calibs[f.cam].T_cam_to_vehicle[:, :3].T @ np.array([-a, 0.0, -G])
      f.gravity_cam = g / np.linalg.norm(g)
    idx = (0, 1, 2) if k == 0 else (1, 2)
    outs.append(tr.step(t, Measurements(frames), [EgoSample(round(k * 0.1 + 0.05 * i, 9), 15.0, 0.0) for i in idx]))
  return tr, outs


def positions(outs):
  """per cycle: (x, y, measured in this cycle) per track: a track that only coasts because its picture point left the road must not pass."""
  return [[(o.x, o.y, float(bool(o.seen_by))) for o in out.tracks] for out in outs]


def assert_near(a, b, tol):
  assert len(a) == len(b)
  for k, (p, q) in enumerate(zip(a, b, strict=True)):
    assert len(p) == len(q), f"cycle {k}: {len(p)} tracks, {len(q)} expected"
    if p:
      assert np.abs(np.array(p) - np.array(q)).max() <= tol, f"cycle {k}: {p} != {q}"


# a car 10 m from the left forward camera (lens at x 2.0, y 0.95), along its optical axis
CAR_10M = Car(0.0, 8.0, 0.0, 9.1)


@pytest.mark.parametrize("core", CORES)
@pytest.mark.parametrize("accel", [-3.0, 3.0])
def test_braking_does_not_move_a_ground_point_at_10_m(core, accel):
  cfg = new_daemon().config
  steady = positions(drive(core, cfg, CAR_10M)[1])
  assert steady[-1], "the scene has no track"
  assert np.hypot(steady[-1][0][0] - 9.1, steady[-1][0][1] - 8.0) < 0.3
  assert_near(positions(drive(core, cfg, CAR_10M, accel)[1]), steady, 0.03)


def test_braking_scene_is_sensitive_to_the_accelerometer_plane():
  """positive control: the research plane mode, fed the same input, does move (else the test above proves nothing)."""
  cfg = dataclasses.replace(new_daemon().config, plane_mode="imu+scene")
  steady, braking = positions(drive("python", cfg, CAR_10M)[1]), positions(drive("python", cfg, CAR_10M, -3.0)[1])
  assert any(len(p) != len(q) or (p and np.abs(np.array(p) - np.array(q)).max() > 0.5) for p, q in zip(steady, braking, strict=True))


@pytest.mark.parametrize("core", CORES)
def test_python_and_native_agree_under_the_pod_plane_mode(core):
  cfg = new_daemon().config
  assert_near(positions(drive(core, cfg, CAR_10M, -3.0)[1]), positions(drive("python", cfg, CAR_10M, -3.0)[1]), 1e-6)


def test_apparent_car_size_does_not_move_the_road_plane():
  big = Car(0.0, 5.0, 0.0, 10.0, length=5.4, width=2.2)          # 9 m from the lens: inside the observation range (6-40 m)
  cfg = new_daemon().config
  assert cfg.plane_mode, "a calibration refinement needs the plane filter (else the daemon re-seats and drops the tracks)"
  tr, outs = drive("python", cfg, big)
  assert any(o.tracks for o in outs) and tr.pe
  for name, est in tr.pe.items():
    assert np.allclose(est.normal(), tr.cams[name].plane_n, atol=1e-12) and est.height() == tr.cams[name].plane_h
  moved, _ = drive("python", dataclasses.replace(cfg, plane_mode="scene"), big)          # still selectable
  assert any(abs(est.height() - moved.cams[name].plane_h) > 0.02 for name, est in moved.pe.items())
