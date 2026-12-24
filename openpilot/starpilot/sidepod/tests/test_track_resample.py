"""lanes.resample / MapR: moved stations that crowd together must not produce positions far outside what went in, and a boundary with an impossible
position is never published.  Native parity of both (test ABI).  All line shapes are made up here from a few numbers.
"""
import ctypes as C
import math

import numpy as np
import pytest

from openpilot.starpilot.sidepod.tests.native_api import needs_test_api, require_test_api
from openpilot.starpilot.sidepod.track import lanes as LN

XS = np.arange(-20.0, 40.1, 1.0)


def turned_edge(step_at, y_near, y_far, turn):
  """a road edge that jumps from y_near to y_far after x = step_at (two kerbs joined into one line), seen after our car turned by `turn` rad:
  -> (xn, yn, vn) as MapR.predict hands them to resample().  The turn brings the two stations at the jump close together in x."""
  y = np.where(XS <= step_at, y_near + 0.05 * XS, y_far + 0.05 * XS)
  c, s = math.cos(turn), math.sin(turn)
  xn, yn = c * XS + s * y, -s * XS + c * y
  o = np.argsort(xn)
  return xn[o], yn[o], np.full(len(XS), 0.05)


# name -> (arguments of turned_edge, smallest x gap between two stations after the turn)
CASES = {'gap_of_millimetres': ((9.0, 14.0, -2.0, 0.0622), 0.01), 'gap_of_decimetres': ((9.0, 5.0, -5.0, 0.0832), 0.2)}
NAMES = tuple(CASES)


def case(name):
  return turned_edge(*CASES[name][0])


def native(fn, x, nout):
  from openpilot.starpilot.sidepod.track.native import lib
  out = np.zeros(nout)
  x = np.ascontiguousarray(x, dtype=np.float64)
  rc = getattr(lib(), fn)(x.ctypes.data_as(C.POINTER(C.c_double)), out.ctypes.data_as(C.POINTER(C.c_double)))
  assert rc == 0
  return out


def native_resample(xn, yn, vn, xt):
  return native('pt_test_resample', np.concatenate([[len(xn)], xn, yn, vn, [len(xt)], xt]), len(xt))


def random_cases(n=300):
  """moved stations with crowded and identical x, steps in y and unknown stations."""
  rng = np.random.default_rng(1)
  for i in range(n):
    gaps = rng.uniform(0.6, 1.4, len(XS) - 1)
    crowd = rng.random(len(gaps)) < (0.0, 0.1, 0.5)[i % 3]
    gaps[crowd] = rng.choice([0.0, 1e-9, 1e-3, 0.03, 0.2, 0.49, 0.5], crowd.sum())
    xn = -20.0 + rng.uniform(-1, 1) + np.r_[0.0, np.cumsum(gaps)]
    yn = 6.0 + np.cumsum(rng.normal(0, 0.1 if i % 2 else 2.0, len(XS)))
    vn = np.where(rng.random(len(XS)) < 0.15, 25.0, 0.05)
    yield xn, yn, vn


@pytest.mark.parametrize('name', NAMES)
def test_crowded_stations_of_a_turning_edge_stay_within_the_input(name):
  """the recorded failure's shape: the unguarded cubic returned 2 to 16 times the input here."""
  xn, yn, vn = case(name)
  assert np.diff(xn).min() < CASES[name][1]
  out = LN.resample(xn, yn, vn, XS)
  assert yn.min() - LN.CUBIC_MAX_BEND_M <= out.min() and out.max() <= yn.max() + LN.CUBIC_MAX_BEND_M


CORES = ['python', pytest.param('native', marks=needs_test_api('pt_test_resample'))]


def resample_of(core, xn, yn, vn):
  return LN.resample(xn, yn, vn, XS) if core == 'python' else native_resample(xn, yn, vn, XS)


@pytest.mark.parametrize('core', CORES)
def test_no_cubic_across_stations_closer_than_the_minimum_gap(core):
  """two stations 0.2 m apart round the target x = 9 on a gentle curve: the cubic would be within the bend limit, so only the gap rule keeps the
  straight value."""
  xn = XS.copy()
  xn[29], xn[30] = 8.9, 9.1
  yn = 6.0 + 0.05 * (xn - 9.0) ** 2
  out = resample_of(core, xn, yn, np.full(len(XS), 0.05))
  assert abs(out[29] - np.interp(9.0, xn, yn)) < 1e-12
  assert abs(out[29] - 6.0) > 1e-4                                  # which is not what a cubic through these points gives (6.0)


@pytest.mark.parametrize('core', CORES)
def test_no_cubic_further_than_the_bend_limit_from_straight(core):
  """stations 1 m apart, a 10 m step: next to it the cubic leaves the straight line by 0.6 m and more; only the bend rule stops that."""
  xn = XS - 0.5
  yn = np.where(np.arange(len(XS)) < 30, 6.0, 16.0)
  out = resample_of(core, xn, yn, np.full(len(XS), 0.05))
  np.testing.assert_allclose(out, np.interp(XS, xn, yn), rtol=0, atol=1e-12)


def test_random_stations_stay_within_the_input():
  for xn, yn, vn in random_cases():
    out = LN.resample(xn, yn, vn, XS)
    assert np.isfinite(out).all()
    assert yn.min() - LN.CUBIC_MAX_BEND_M <= out.min() and out.max() <= yn.max() + LN.CUBIC_MAX_BEND_M


def test_smooth_curve_keeps_the_cubic():
  """a turning step past a curve of 150 m radius: the cubic is used, not straight interpolation."""
  xn = XS * np.cos(0.02) + 0.3
  yn = 6.0 + xn ** 2 / 300.0
  out = LN.resample(xn, yn, np.full(len(XS), 0.05), XS)
  inside = (XS >= xn[1]) & (XS <= xn[-2])
  assert np.abs(out - (6.0 + XS ** 2 / 300.0))[inside].max() < 1e-9


@needs_test_api('pt_test_resample')
def test_native_resample_equals_python():
  for xn, yn, vn in [case(n) for n in NAMES] + list(random_cases()):
    np.testing.assert_allclose(native_resample(xn, yn, vn, XS), LN.resample(xn, yn, vn, XS), rtol=1e-12, atol=1e-12)


def edge_map(y, var, nhit):
  m = LN.MapR(('EL',), {'EL': 6.0}, confirm=3, q_miss=0.01, spacing=1.0, carry='info')
  m.y['EL'], m.var['EL'], m.nhit['EL'] = y.copy(), var.copy(), nhit.copy()
  return m


def states():
  """(y, var, nhit, motion, dropped): a plain line, one beyond LINE_MAX_M, one with a NaN, and the two turned edges."""
  n = len(XS)
  var, nhit = np.full(n, 0.05), np.full(n, 3.0)
  motion = (0.6, 0.02, 0.03)
  plain = 6.0 + XS / 20.0
  far, nan = plain.copy(), plain.copy()
  far[30], nan[30] = 1.5e6, np.nan
  yield plain, var, nhit, motion, 0
  yield far, var, nhit, motion, 1
  yield nan, var, nhit, motion, 1
  for name in NAMES:
    _, yn, vn = case(name)
    yield yn, vn, nhit, motion, 0


def test_impossible_boundary_is_dropped_and_counted():
  for y, var, nhit, motion, dropped in states():
    m = edge_map(y, var, nhit)
    m.predict(*motion)
    assert m.bad_lines == dropped
    assert np.isfinite(m.y['EL']).all() and np.abs(m.y['EL']).max() <= LN.LINE_MAX_M
    assert (m.var['EL'] < LN.KNOWN).any() == (dropped == 0)                        # dropped = no station of it is known


def test_guard_runs_before_publication_without_a_predict():
  m = edge_map(np.full(len(XS), 61.0), np.full(len(XS), 0.05), np.full(len(XS), 3.0))
  m.end_frame()
  assert m.bad_lines == 1 and (m.var['EL'] == m.VAR0).all() and (m.y['EL'] == 6.0).all()


@needs_test_api('pt_test_map_predict')
def test_native_map_predict_equals_python():
  n = len(XS)
  for y, var, nhit, motion, _ in states():
    out = native('pt_test_map_predict', np.concatenate([[6.0, *motion, n], y, var, nhit]), 3 * n + 1)
    m = edge_map(y, var, nhit)
    m.predict(*motion)
    for got, want in zip(np.split(out[:-1], 3), (m.y['EL'], m.var['EL'], m.nhit['EL']), strict=True):
      np.testing.assert_allclose(got, want, rtol=1e-12, atol=1e-12)
    assert out[-1] == m.bad_lines


# ---------------------------------------------------------------- through a whole tracker step, both cores

def one_step(core):
  """a tracker before and after its first step (no predict yet: only the guard of end_frame stands between the map and the publication), with every
  station of the lane L1 and of the edge ER set to 100 m."""
  from openpilot.starpilot.sidepod.track import CameraCalib, CameraFrame, Measurements, PodTracker, TrackerConfig
  cam = CameraCalib('l0', np.array([[600.0, 0, 640], [0, 600.0, 360], [0, 0, 1]]), np.array([[0.0, -1, 0, 0], [0, 0, -1, 0.9], [1, 0, 0, 0]]),
                    1280, 720, np.array([0.0, 0, 1]), 0.9, None)
  if core == 'python':
    tr = PodTracker(TrackerConfig(), [cam])
    tr.lm.y['L1'][:] = 100.0
    tr.em.y['ER'][:] = 100.0
  else:
    from openpilot.starpilot.sidepod.track import native as N
    require_test_api('pt_test_poke_map')
    tr = N.NativePodTracker(TrackerConfig(), [cam])
    poke = N.lib().pt_test_poke_map
    poke.argtypes, poke.restype = [C.c_void_p, C.c_int, C.c_int, C.c_double], C.c_int
    assert poke(tr._h, 0, 1, 100.0) == 1 and poke(tr._h, 1, 1, 100.0) == 1
  return tr.step(1.0, Measurements([CameraFrame('l0', 1.0, [], [])], None), [])


@pytest.mark.parametrize('core', ['python', pytest.param('native', marks=needs_test_api('pt_test_poke_map'))])
def test_a_step_publishes_no_impossible_line_and_counts_it(core):
  out = one_step(core)
  for b in [*out.lanes, *out.edges]:
    assert np.abs(np.asarray(b.y)).max() <= LN.LINE_MAX_M, b.key
  assert out.health.stats['lane_bad_lines'] == 1.0 and out.health.stats['edge_bad_lines'] == 1.0


def test_daemon_logs_dropped_lines_rate_limited(monkeypatch):
  from types import SimpleNamespace as NS
  from openpilot.starpilot.sidepod import podtrackd
  from openpilot.starpilot.sidepod.podlog.log import podlog
  lines, now = [], [0]
  monkeypatch.setattr(podlog, 'warning', lines.append)
  d = NS(_bad_prev=0, _bad_unlogged=0, _bad_log_ns=None, clock=lambda: now[0])

  def feed(t_s, **stats):
    now[0] = int(t_s * 1e9)
    podtrackd.PodTrackDaemon._note_bad_lines(d, NS(health=NS(stats=stats)))

  feed(1)
  assert lines == []
  feed(2, edge_bad_lines=1.0)
  feed(3, edge_bad_lines=2.0, lane_bad_lines=1.0)                  # inside the interval: kept for the next line
  feed(4, edge_bad_lines=2.0, lane_bad_lines=1.0)
  assert len(lines) == 1 and ' 1 ' in lines[0]
  feed(70, edge_bad_lines=2.0, lane_bad_lines=1.0)
  assert len(lines) == 2 and ' 2 ' in lines[1]
