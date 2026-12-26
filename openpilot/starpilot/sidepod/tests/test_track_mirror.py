"""Left and right behave as mirror images (the product is one pod turned round for the other side): a mirrored scene must give the mirrored lines.
All numbers here are made up."""
import math

import numpy as np
import pytest

from openpilot.starpilot.sidepod.tests import test_track_nearedge as TN
from openpilot.starpilot.sidepod.track import CameraCalib, CameraFrame, EgoSample, LaneLine, Measurements, PodTracker
from openpilot.starpilot.sidepod.track import native as N
from openpilot.starpilot.sidepod.track.lanes import DetFrame, LaneConfig

CORES = [PodTracker, pytest.param(N.NativePodTracker, marks=TN.needs_native)] if TN.NATIVE else [PodTracker]
# distances (m) of several pieces of one picture from the car's centre line, on one side
SCENES = {
  'three, the middle one nearer the inner': (2.0, 2.55, 3.15),
  'three, all one line': (2.0, 2.3, 2.75),
  'four': (1.9, 2.35, 3.0, 3.45),
  'two pairs': (2.1, 2.4, 4.6, 4.9),
}


def frame(lines):
  df = DetFrame(LaneConfig())
  x = np.arange(-3.0, 3.01, 0.5)
  for y, rng in lines:
    df.add('edge', np.c_[x, np.full(len(x), y), np.full(len(x), rng)])
  return df.boundaries('edge', 0.0)


def test_candidates_of_a_mirrored_frame_are_the_mirrored_candidates():
  r = np.random.default_rng(7)
  for _ in range(2000):
    n = int(r.integers(1, 7))
    ys, rng = r.uniform(-4.0, 4.0, n), r.uniform(1.0, 10.0, n)
    a = frame(zip(ys, rng, strict=True))
    order = r.permutation(n)
    b = frame(zip(-ys[order], rng[order], strict=True))
    assert a == [(-y, s) for y, s in b[::-1]], (ys, rng)


@pytest.mark.parametrize('sd', [1, -1], ids=['left', 'right'])
def test_each_side_is_merged_outward_from_the_car(sd):
  """2.0 and 2.3 first (2.15), then 2.75 into that (2.45): on the right exactly as on the left."""
  (y, s), = frame([(sd * 2.0, 1.0), (sd * 2.3, 9.0), (sd * 2.75, 9.0)])
  assert y == pytest.approx(sd * 2.45) and s == pytest.approx(frame([(2.0, 1.0)])[0][1])
  assert [y for y, _ in frame([(sd * 1.0, 1.0), (sd * 2.0, 1.0)])] == pytest.approx(sorted([sd * 1.0, sd * 2.0]))   # further apart: kept apart


@pytest.mark.parametrize('sd', [1, -1], ids=['left', 'right'])
def test_two_pieces_close_across_the_centre_line_are_one_candidate(sd):
  for near, far in ((1.0, 9.0), (9.0, 1.0)):                        # the smaller sigma is kept, whichever side brings it
    (y, s), = frame([(sd * 0.5, near), (sd * -0.2, far)])
    assert y == pytest.approx(sd * 0.15) and s == frame([(2.0, 1.0)])[0][1]


def over_the_centre_line(cls, sd, this=0.5, other=0.2):
  """a camera 3 m above the centre line, looking down and 20 deg forward, sees painted lines `this` m out on side `sd` and `other` m out on the other."""
  tilt = math.radians(20.0)
  ahead = np.array([math.sin(tilt), 0.0, -math.cos(tilt)])
  right = np.array([0.0, -1.0, 0.0])
  R, p = np.stack([right, np.cross(ahead, right), ahead], 1), np.array([0.0, 0.0, 3.0])
  K = np.array([[300.0, 0.0, 639.5], [0.0, 300.0, 360.0], [0.0, 0.0, 1.0]])
  cam = CameraCalib('c', K, np.c_[R, p], 1280, 720)
  cfg = TN.config()
  cfg.lane.band_top = 0.0
  tr = cls(cfg, [cam])
  x = np.arange(-2.1, 2.3, 0.21)
  for i in range(12):
    t = 100.0 + 0.1 * i
    lines = []
    for y in (sd * this, sd * -other):
      q = (np.c_[x, np.full(len(x), y), np.zeros(len(x))] - p) @ R
      lines.append(LaneLine(0, 0.9, (q / q[:, 2:]) @ K[:2].T))
    out = tr.step(t, Measurements([CameraFrame('c', t - 0.02, [], lines)], None, {}), [EgoSample(t - 0.05, 0.0, 0.0), EgoSample(t, 0.0, 0.0)])
  return {b.key: b for b in out.lanes}


@pytest.mark.parametrize('cls', CORES)
@pytest.mark.parametrize('sd', [1, -1], ids=['left', 'right'])
def test_a_line_seen_on_both_sides_of_the_centre_line_is_one_line(cls, sd):
  lanes = over_the_centre_line(cls, sd)
  here, there = (lanes['L1'], lanes['R1']) if sd > 0 else (lanes['R1'], lanes['L1'])
  i = list(here.x).index(0.0)
  assert here.known[i] and not there.known[i]
  assert here.y[i] == pytest.approx(sd * 0.15, abs=0.005)


@TN.needs_native
@pytest.mark.parametrize('sd', [1, -1], ids=['left', 'right'])
def test_the_two_cores_agree_on_the_join_across_the_centre_line(sd):
  """position and variance: the variance shows which of the two pieces' sigmas was kept."""
  a, b = over_the_centre_line(PodTracker, sd), over_the_centre_line(N.NativePodTracker, sd)
  for key in a:
    np.testing.assert_array_equal(a[key].known, b[key].known, err_msg=key)
    np.testing.assert_allclose(a[key].y, b[key].y, atol=1e-9, err_msg=key)
    np.testing.assert_allclose(a[key].var, b[key].var, rtol=1e-9, atol=0, err_msg=key)


@pytest.mark.parametrize('cls', CORES)
def test_two_lines_further_apart_across_the_centre_line_stay_two(cls):
  """0.85 m apart, just over the join limit of 0.8 m: each side keeps its own line (with a limit of 0.9 m they would be one)."""
  for sd in (1, -1):
    lanes = over_the_centre_line(cls, sd, 0.45, 0.4)
    here, there = (lanes['L1'], lanes['R1']) if sd > 0 else (lanes['R1'], lanes['L1'])
    i = list(here.x).index(0.0)
    assert here.known[i] and there.known[i], sd
    assert (here.y[i], there.y[i]) == pytest.approx((sd * 0.45, sd * -0.4), abs=0.005), sd


def line(cam, y, kind):
  """a straight line `y` m from the centre line as `cam` sees it.  Its point spacing and length are uneven on purpose: a length that is an exact
  multiple of the core's 0.5 m node step gives one node more or fewer on the last bit of a float."""
  R, p = cam.T_cam_to_vehicle[:, :3], cam.T_cam_to_vehicle[:, 3]
  q = (np.c_[np.arange(-3.87, 6.9, 0.237), np.zeros((46, 2))] + [0.0, y, 0.0] - p) @ R
  uv = (q / q[:, 2:]) @ cam.K.T
  keep = (q[:, 2] > 0.3) & (uv[:, 0] >= 0) & (uv[:, 0] <= cam.width - 1) & (uv[:, 1] >= 272) & (uv[:, 1] < cam.height)
  return LaneLine(kind, 0.9, uv[keep, :2])


def drive(cls, sd, offsets, kind, n=25, then_nothing=0, focal=None):
  """one pod on side `sd` seeing lines `offsets` m out on that side, then `then_nothing` pictures without a line."""
  cam = TN.camera('c', sd, 0 if sd > 0 else 1)
  cam.K[0, 2] = (cam.width - 1) / 2     # the core keeps pixels 0 .. width - 1: only this principal point mirrors onto itself
  if focal is not None:
    cam.K[0, 0] = focal
  tr = cls(TN.config(), [cam])
  for i in range(n + then_nothing):
    t = 100.0 + 0.1 * i
    f = CameraFrame(cam.name, t - 0.02, [], [line(cam, sd * y, kind) for y in offsets] if i < n else [])
    out = tr.step(t, Measurements([f], None, {}), [EgoSample(t - 0.05, 0.0, 0.0), EgoSample(t, 0.0, 0.0)])
  return out


@pytest.mark.parametrize('cls', CORES)
@pytest.mark.parametrize('kind', [1, 0], ids=['road edge', 'painted line'])
@pytest.mark.parametrize('scene', SCENES)
def test_a_right_pod_is_the_mirror_image_of_a_left_pod(cls, kind, scene):
  a, b = drive(cls, 1, SCENES[scene], kind), drive(cls, -1, SCENES[scene], kind)
  la, lb = ({x.key: x for x in o.lanes + o.edges} for o in (a, b))
  pairs = (('EL', 'ER'), ('ER', 'EL')) if kind else (('L1', 'R1'), ('L2', 'R2'), ('R1', 'L1'), ('R2', 'L2'))
  assert la[pairs[0][0]].known.any(), 'the scene must reach the tracked line'
  for p, q in pairs:
    np.testing.assert_array_equal(la[p].known, lb[q].known, err_msg=p)
    np.testing.assert_allclose(la[p].y, -lb[q].y, atol=1e-9, err_msg=p)
    np.testing.assert_allclose(la[p].var, lb[q].var, atol=1e-9, err_msg=p)
  for x, y in (('left', 'right'), ('right', 'left')):
    u, v = a.near[x], b.near[y]
    assert (u.valid, u.reason, u.pictures) == (v.valid, v.reason, v.pictures)
    assert u.dist == pytest.approx(v.dist, abs=1e-9)


@TN.needs_native
@pytest.mark.parametrize('kind', [1, 0], ids=['road edge', 'painted line'])
@pytest.mark.parametrize('sd', [1, -1], ids=['left', 'right'])
def test_the_two_cores_agree_on_merged_pieces(sd, kind):
  for name, offsets in SCENES.items():
    a, b = drive(PodTracker, sd, offsets, kind), drive(N.NativePodTracker, sd, offsets, kind)
    for p, q in zip(a.lanes + a.edges, b.lanes + b.edges, strict=True):
      np.testing.assert_allclose(p.y, q.y, atol=1e-9, err_msg=f'{name} {p.key}')
      np.testing.assert_array_equal(p.known, q.known, err_msg=f'{name} {p.key}')


@pytest.mark.parametrize('cls', CORES)
def test_a_station_on_the_edge_of_the_picture_ages_alike_on_both_sides(cls):
  """the focal length puts the station 5 m ahead on a line 2.5 m out half a pixel beyond the outer column: no line is looked for there on
  either side, so neither side may forget it sooner."""
  cam = TN.camera('c', 1, 0)
  q = (np.array([5.0, 2.5, 0.0]) - cam.T_cam_to_vehicle[:, 3]) @ cam.T_cam_to_vehicle[:, :3]
  focal = (cam.width - 0.5 - (cam.width - 1) / 2) * q[2] / q[0]
  a, b = (drive(cls, sd, (2.5,), 1, n=20, then_nothing=12, focal=focal) for sd in (1, -1))
  p, q = ({x.key: x for x in o.edges} for o in (a, b))
  np.testing.assert_array_equal(p['EL'].known, q['ER'].known)
  np.testing.assert_allclose(p['EL'].var, q['ER'].var, atol=1e-9)
  assert p['EL'].known[list(p['EL'].x).index(5.0)], 'the station must still be known for this scene to test anything'
