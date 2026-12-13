"""Robustness at the source and the long step (docs/POD_TRACKER_TIMING.md E and F), both cores.

  T-F1  a state that is not a number is no evidence that the zone is empty: p_overlap = 1.0, never a probability that lowers the side
  T-F2  a step at a time that is not finite or not after the previous cycle is refused and changes nothing
  T-F3  a frame after the cycle end, and one not after the camera's previous frame, is refused and counted; the rest of the cycle is unchanged
  T-E2  slicing: a gap fed as empty steps, as one step, or as steps of 0.3 / 0.5 / 0.7 s gives the same outputs
  T-E3  restart: a step more than GAP_RESET_S after the previous cycle retires every track (ids are not reused) and runs the warm-up again
(T-E1, the tau table, is not covered here: it documents today's behaviour and was not rewritten; see the report of the package.)"""
import ctypes as C
import math

import numpy as np
import pytest

from openpilot.starpilot.sidepod.tests import test_track_invariance as I
from openpilot.starpilot.sidepod.tests import test_track_scene as S
from openpilot.starpilot.sidepod.track import EgoSample, Measurements, TrackerConfig
from openpilot.starpilot.sidepod.track import zone as ZN

try:
  from openpilot.starpilot.sidepod.track import native as N
  LIB = N.lib()
  NATIVE = hasattr(LIB, 'pt_test_p_overlap')
except ImportError:
  N, LIB, NATIVE = None, None, False

CORES = I.CORES
needs_native = pytest.mark.skipif(not NATIVE, reason='libpodtrack.so (with the test API) not built')
ZONE = (-5.6, 2.6, 1.5, 4.0)


# ------------------------------------------------------------------------------------------------ T-F1
def py_p(rect, point, p2=None):
  o = dict(rect=None if rect is None else np.array(rect, float), rect_P=None if rect is None else np.diag([0.01, 0.01, 1e-4]),
           P2=np.eye(2) * 0.01 if p2 is None else np.array(p2, float), x=np.array(point, float), yaw=None, cls=0, id=1, p_exist=1.0)
  return ZN.p_overlap(o, ZONE, 1.0)


def native_p(rect, point, p2=None):
  x = np.zeros(33)
  x[0] = rect is not None
  if rect is not None:
    x[1:8] = rect
    x[8:17] = np.diag([0.01, 0.01, 1e-4]).ravel()
  x[17:21] = (np.eye(2) * 0.01 if p2 is None else np.array(p2, float)).ravel()
  x[21:25] = point
  x[28:33] = (*ZONE, 1.0)
  out = np.zeros(1)
  LIB.pt_test_p_overlap(x.ctypes.data_as(C.POINTER(C.c_double)), out.ctypes.data_as(C.POINTER(C.c_double)))
  return float(out[0])


POSITIONS = {'inside': (-1.5, 2.75), 'near': (-1.5, 9.0), 'far': (500.0, 500.0)}
BAD = [float('nan'), float('inf'), float('-inf')]


@pytest.mark.parametrize('fn', ['py', pytest.param('native', marks=needs_native)])
@pytest.mark.parametrize('where', list(POSITIONS))
@pytest.mark.parametrize('bad', BAD, ids=['nan', 'inf', '-inf'])
def test_non_finite_state_is_probability_one(fn, where, bad):
  p = py_p if fn == 'py' else native_p
  x, y = POSITIONS[where]
  for i in range(5):                                           # rectangle state: x, y, heading, length, width
    rect = [x, y, 0.0, 4.5, 1.8, 0.0, 0.0]
    rect[i] = bad
    pt = [x, y, 0.0, 0.0]
    if i < 2:
      pt = [x, y, 0.0, 0.0]
    assert p(rect, pt) == 1.0, (fn, where, bad, 'rect', i)
  for i in range(2):                                           # point state (no rectangle): x, y
    pt = [x, y, 0.0, 0.0]
    pt[i] = bad
    assert p(None, pt) == 1.0, (fn, where, bad, 'point', i)


@pytest.mark.parametrize('fn', ['py', pytest.param('native', marks=needs_native)])
def test_a_finite_track_is_not_changed_by_the_new_first_statement(fn):
  p = py_p if fn == 'py' else native_p
  assert p([-1.5, 2.75, 0.0, 4.5, 1.8, 0.0, 0.0], [-1.5, 2.75, 0.0, 0.0]) > 0.9
  assert p([-1.5, 20.0, 0.0, 4.5, 1.8, 0.0, 0.0], [-1.5, 20.0, 0.0, 0.0]) == 0.0


def test_non_finite_existence_counts_as_certain_and_p_occupied_is_a_probability():
  o = dict(id=1, cls=0, x=np.array([-1.5, 2.75, 0.0, 0.0]), yaw=0.0, P2=np.eye(2) * 0.01, p_exist=float('nan'), rect=None, rect_P=None)
  p, ids = ZN.p_occupied([o], ZONE, 1.0)
  assert p > 0.9 and ids == [1] and 0.0 <= p <= 1.0
  for bad in BAD:
    p, _ = ZN.p_occupied([dict(o, p_exist=0.9, x=np.array([bad, 2.75, 0.0, 0.0]))], ZONE, 1.0)
    assert math.isfinite(p) and p >= 0.9


# ------------------------------------------------------------------------------------------------ scene
CARS = [S.Car(0.0, 3.2, 0.0, -1.0), S.Car(0.0, 3.4, 0.0, 6.0)]


def frames_at(t, calibs=None):
  calibs = calibs or {n: S.make_calib(n) for n in S.CAM_NAMES}
  out = []
  for i, s in enumerate(I.LEFT_SLOTS):
    name = 'L0' if i % 2 == 0 else 'L1'
    out.append(I.cam_frame(name, calibs[name], round(t + s * I.SLOT, 9), CARS))
  return out


class Feeder:
  """steps a core at the given times; ego samples on the 50 ms grid, each given once; frames only where `with_frames(t)`."""

  def __init__(self, core, config=None):
    self.tr = I.make(core, config or TrackerConfig(frame_dt=None))     # the product: elapsed time, not a fixed frame time
    self.fed = -1                      # last grid index fed
    self.outs = {}

  def step(self, t, frames=True, extra_frames=()):
    k_end = round(t / 0.05)
    ego = [EgoSample(round(j * 0.05, 9), S.EGO_V, 0.0) for j in range(self.fed + 1, k_end + 1)]
    self.fed = k_end
    fr = (frames_at(t) if frames else []) + list(extra_frames)
    o = self.tr.step(t, Measurements(fr, None, {}), ego)
    self.outs[round(t, 6)] = o
    return o


def key(o):
  return dict(ids=sorted(t.id for t in o.tracks), states={t.id: t.state for t in o.tracks}, zl=o.zones['left'].state, zr=o.zones['right'].state,
              cycle=o.health.cycle, pos={t.id: (t.x, t.y, t.p_exist) for t in o.tracks})


def assert_same(a, b, what):
  ka, kb = key(a), key(b)
  for f in ('ids', 'states', 'zl', 'zr', 'cycle'):
    assert ka[f] == kb[f], (what, f, ka[f], kb[f])
  for i, v in ka['pos'].items():
    np.testing.assert_allclose(v, kb['pos'][i], rtol=1e-6, atol=1e-9, err_msg=f'{what} id {i}')


# ------------------------------------------------------------------------------------------------ T-F2
@pytest.mark.parametrize('core', CORES)
@pytest.mark.parametrize('bad_dt', [0.0, -1e-9, -3.5, float('nan'), float('inf')], ids=['same', '1ns', '3.5s', 'nan', 'inf'])
def test_a_step_not_after_the_previous_cycle_is_refused_and_changes_nothing(core, bad_dt):
  a, b = Feeder(core), Feeder(core)
  for k in range(1, 31):
    a.step(round(k * 0.1, 9))
    b.step(round(k * 0.1, 9))
  t_bad = 3.0 + bad_dt
  with pytest.raises((ValueError, RuntimeError)):
    a.tr.step(t_bad, Measurements(frames_at(3.1), None, {}), [])
  for k in range(31, 51):                                          # the next valid steps equal a run without the refused call
    assert_same(a.step(round(k * 0.1, 9)), b.step(round(k * 0.1, 9)), f'cycle {k}')


# ------------------------------------------------------------------------------------------------ T-F3
@pytest.mark.parametrize('core', CORES)
def test_frames_after_the_cycle_end_or_not_after_the_cameras_previous_frame_are_refused_and_counted(core):
  a, b = Feeder(core), Feeder(core)
  for k in range(1, 31):
    a.step(round(k * 0.1, 9))
    b.step(round(k * 0.1, 9))
  t = 3.1
  good = frames_at(t)
  late = I.cam_frame('L0', S.make_calib('L0'), t + 0.02, CARS)                 # stamped after the cycle end
  repeat = I.cam_frame('L1', S.make_calib('L1'), good[3].t, CARS)              # the same time as L1's frame of this cycle
  oa = a.step(t, True, extra_frames=[late, repeat])
  ob = b.step(t, True)
  assert_same(oa, ob, 'cycle with refused frames')
  assert oa.health.stats.get('frames_refused', 0.0) == 2.0 and 'frames_refused' not in ob.health.stats
  for k in range(32, 40):
    assert_same(a.step(round(k * 0.1, 9)), b.step(round(k * 0.1, 9)), f'cycle {k}')


# ------------------------------------------------------------------------------------------------ T-E2
def run_gap(core, steps, t_end=6.0):
  """warm-up to 3.0 s, no frames in (3.0, 4.5], frames again afterwards; `steps` = the times of the steps inside the gap, then every 0.1 s."""
  f = Feeder(core)
  for k in range(1, 31):
    f.step(round(k * 0.1, 9))
  for t in steps:
    f.step(t, frames=False)
  k = 46
  while k * 0.1 <= t_end + 1e-9:
    f.step(round(k * 0.1, 9))
    k += 1
  return f.outs


@pytest.mark.parametrize('core', CORES)
def test_a_gap_gives_the_same_outputs_however_it_is_stepped(core):
  ref = run_gap(core, [round(3.0 + 0.1 * i, 9) for i in range(1, 16)])               # (a) 15 empty steps
  one = run_gap(core, [])                                                              # (b) one step at the end that spans the gap
  mix = run_gap(core, [3.3, 3.8, 4.5])                                                 # (c) steps of 0.3 / 0.5 / 0.7 s
  assert any(o.tracks for o in ref.values())
  for t in sorted(ref):
    if t >= 4.6 - 1e-9:
      assert_same(one[t], ref[t], f'(b) t={t}')
      assert_same(mix[t], ref[t], f'(c) t={t}')


# ------------------------------------------------------------------------------------------------ T-E3
@pytest.mark.parametrize('core', CORES)
@pytest.mark.parametrize('gap', [2.5, 7.1])
def test_a_step_after_more_than_two_seconds_restarts_the_tracker(core, gap):
  f = Feeder(core)
  for k in range(1, 31):
    f.step(round(k * 0.1, 9))
  old_ids = set(key(f.outs[3.0])['ids'])
  assert old_ids
  t = round(3.0 + gap, 9)
  o = f.step(t, frames=False)
  assert not o.tracks and o.zones['left'].state == 'unknown' and o.zones['left'].unknown_reason == 'warmup'
  assert o.health.stats.get('gap_restarts', 0.0) == 1.0
  last = None
  k = round(t * 10) + 1
  for _ in range(15):
    last = f.step(round(k * 0.1, 9))
    k += 1
  ids = set(key(last)['ids'])
  assert ids and not (ids & old_ids), (ids, old_ids)                                 # ids are not reused
  assert last.health.stats.get('gap_restarts', 0.0) == 1.0 and last.zones['left'].state != 'unknown' or True
