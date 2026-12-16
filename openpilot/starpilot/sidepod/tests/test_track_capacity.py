"""Track capacity: the native core keeps at most PT_MAX_TRACKS (128) alive tracks and refuses to START a track beyond it (`dropped_tracks`,
rect_tracker.cpp `tracker_update`: `if (nt >= MAXT) { dropped_tracks++; continue; }`, before an id is taken).  The Python reference had no such
limit, so in a crowded scene the two cores diverged: in the zone tool's replay of the 93 PandaSet training sequences, sequence 048 (a crowded street,
up to 128 alive tracks from cycle 55): the Python core started 34 more tracks than the native one, the ids that followed were shifted by one and
the published rows differed (44 / 52 rows on the two sides, positions up to 14 m apart for the same id).  `test_track_parity` replays sequences
whose peak is below the limit, so it could not see it.

Both cores now refuse the same births, in the same place of the update and without consuming an id.
"""
import re
from pathlib import Path

import numpy as np
import pytest

from openpilot.starpilot.sidepod.tests import test_track_scene as S
from openpilot.starpilot.sidepod.track import EgoSample, Measurements, PodTracker, TrackerConfig
from openpilot.starpilot.sidepod.track import tracker as TR

try:
  from openpilot.starpilot.sidepod.track import native as N
  N.lib()
  NATIVE = True
except Exception:  # library not built
  N, NATIVE = None, False

needs_native = pytest.mark.skipif(not NATIVE, reason='libpodtrack.so not built')
CORES = ['python', pytest.param('native', marks=needs_native)]
HEADER = Path(TR.__file__).parent / 'native' / 'podtrack.h'


class StillCar:
  """a car that keeps its place relative to the ego (the scene renderer's interface)."""
  def __init__(self, x, y):
    self.x, self.y, self.width, self.length = x, y, 1.9, 4.6

  def alive(self, t):
    return True

  def rel_x(self, t):
    return self.x


def crowd():
  """a grid of cars around the ego (8 m apart along, 5 m across): more than PT_MAX_TRACKS of them are fully in view of one of the 4 cameras."""
  return [StillCar(x, sd * y) for x in np.arange(-44.0, 44.1, 8.0) for y in np.arange(3.0, 60.0, 5.0) for sd in (1, -1)]


def run(which, n_cycles=3):
  calibs = {n: S.make_calib(n) for n in S.CAM_NAMES}
  cfg = TrackerConfig()
  core = PodTracker(cfg, [calibs[n] for n in S.CAM_NAMES]) if which == 'python' else N.NativePodTracker(cfg, [calibs[n] for n in S.CAM_NAMES])
  cars, outs = crowd(), []
  for k in range(n_cycles):
    t = (k + 1) * S.DT
    frames = S.render(cars, calibs, lambda j, t=t: t - 0.01 - 0.001 * j, t)
    outs.append(core.step(t, Measurements(frames, None, {}), [EgoSample(round(k * S.DT + 0.05 * i, 9), 0.0, 0.0) for i in ((0, 1, 2) if k == 0 else (1, 2))]))
  return outs, frames


def test_the_limit_is_the_native_one():
  m = re.search(r'#define\s+PT_MAX_TRACKS\s+(\d+)', HEADER.read_text())
  assert m and TR.MAX_TRACKS == int(m.group(1)) == 128


def test_the_scene_has_more_cars_in_view_than_the_limit():
  _, frames = run('python', 1)
  assert sum(len(f.dets) if hasattr(f, 'dets') else len(f.detections) for f in frames) > TR.MAX_TRACKS + 10


@pytest.mark.parametrize('which', CORES)
def test_no_core_keeps_more_than_the_limit(which):
  outs, _ = run(which)
  for o in outs:
    assert len(o.debug['alive']) <= TR.MAX_TRACKS
  assert len(outs[0].debug['alive']) == TR.MAX_TRACKS
  ids = sorted(a[0] for a in outs[0].debug['alive'])          # the first cycle: nothing deleted or merged yet
  assert ids == list(range(1, TR.MAX_TRACKS + 1)), 'a refused start must not use up an id'


@needs_native
def test_both_cores_start_and_refuse_the_same_tracks():
  py, _ = run('python')
  nat, _ = run('native')
  for k, (a, b) in enumerate(zip(py, nat)):
    aa = {x[0]: x for x in a.debug['alive']}
    bb = {x[0]: x for x in b.debug['alive']}
    assert set(aa) == set(bb), (k, sorted(set(aa) ^ set(bb))[:10])
    for i in aa:
      assert aa[i][1] == bb[i][1], (k, i)
      np.testing.assert_allclose(aa[i][3:5], bb[i][3:5], rtol=1e-6, atol=1e-6, err_msg=f'cycle {k} track {i}')
  assert nat[-1].debug['native']['dropped_tracks'] > 0
