"""The published position floor reads the noise of ONE picture, so it is limited (tracker.OUT_FLOOR_MAX_M, rect_tracker.cpp OUT_FLOOR_MAX_M).

A box whose ground point is near the horizon has hundreds of metres of noise.  The filter rightly ignores it, but the published variance is raised
to a fraction of it: without a limit it passes the sanity check of the output (200 m), and the daemon then drops every track of both sides.  The
sanity check itself is unchanged: a state that is broken still fails it.

  leaf (both cores)   the published covariance function: limited to 100 m, unchanged below the limit, equal in both cores
  core (Python)       one picture with such a box on a car beside us: the output stays valid, the next cycle is normal.  The box's noise is planted
                      (the measurement function is wrapped): the native core has no hook for it and is covered by the leaf
"""
import ctypes as C
import math
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.starpilot.sidepod import podtrackd as D
from openpilot.starpilot.sidepod.tests import test_track_scene as S
from openpilot.starpilot.sidepod.track import PodTracker
from openpilot.starpilot.sidepod.track import measurement as MM
from openpilot.starpilot.sidepod.track import tracker as TK

try:
  from openpilot.starpilot.sidepod.track import native as N
  LIB = N.lib()
  NATIVE = hasattr(LIB, 'pt_test_published_cov')
except ImportError:
  N, LIB, NATIVE = None, None, False

CORES = ['python', pytest.param('native', marks=pytest.mark.skipif(not NATIVE, reason='libpodtrack.so (with the test API) not built'))]
MAX_M = 100.0


def published(which, P5, R_last, vel_scale=1.25, floor=0.55):
  """-> the published 4x4 covariance of a point filter with covariance P5 whose last sighting had the noise R_last."""
  if which == 'python':
    tr = SimpleNamespace(kf=SimpleNamespace(P=P5), R_last=R_last)
    me = SimpleNamespace(P=SimpleNamespace(OUT_VEL_SCALE=vel_scale, OUT_POS_FLOOR=floor))
    return TK.Tracker.published_cov(me, tr)
  x = np.zeros(35)
  x[:25] = P5.ravel()
  x[25:29] = R_last.ravel()
  x[29:31] = vel_scale, floor
  out = np.zeros(16)
  LIB.pt_test_published_cov(x.ctypes.data_as(C.POINTER(C.c_double)), out.ctypes.data_as(C.POINTER(C.c_double)))
  return out.reshape(4, 4)


def filter_cov(sigma=0.3):
  return np.diag([sigma ** 2, sigma ** 2, 1.0, 1.0, 0.1])


def noise(s0, s1, angle=0.0):
  c, s = math.cos(angle), math.sin(angle)
  V = np.array([[c, -s], [s, c]])
  return V @ np.diag([s0 ** 2, s1 ** 2]) @ V.T


def spreads(P4):
  """the two principal position spreads, m."""
  return np.sqrt(np.linalg.eigvalsh(P4[:2, :2]))


@pytest.mark.parametrize('core', CORES)
@pytest.mark.parametrize('angle', [0.0, 0.7])
@pytest.mark.parametrize('s0,s1', [(2000.0, 900.0), (600.0, 0.5), (1e6, 1e6)])
def test_the_noise_of_a_horizon_box_is_limited(core, angle, s0, s1):
  got = spreads(published(core, filter_cov(), noise(s0, s1, angle)))
  assert got.max() <= MAX_M * (1 + 1e-9)
  assert got.max() >= MAX_M * (1 - 1e-6)                    # the floor still applies, up to its limit
  assert got.max() < D.POS_VAR_MAX ** 0.5                   # the output passes the sanity check


@pytest.mark.parametrize('core', CORES)
@pytest.mark.parametrize('s', [0.5, 20.0, 181.0])           # 0.55 x 181 m = 99.55 m: just under the limit
def test_below_the_limit_the_floor_is_as_it_was(core, s):
  got = spreads(published(core, filter_cov(), noise(s, 0.1)))
  assert math.isclose(got.max(), max(0.55 * s, 0.3), rel_tol=1e-9)


@pytest.mark.parametrize('core', CORES)
def test_a_filter_spread_above_the_limit_is_not_cut(core):
  """only the SIGHTING's noise is limited: a filter that says it does not know where the car is still says so, and fails the sanity check."""
  got = spreads(published(core, filter_cov(500.0), noise(1000.0, 1000.0)))
  assert np.allclose(got, 500.0) and got.max() > D.POS_VAR_MAX ** 0.5


@pytest.mark.skipif(not NATIVE, reason='libpodtrack.so (with the test API) not built')
def test_the_cores_agree():
  rng = np.random.default_rng(5)
  for _ in range(300):
    A = rng.normal(0.0, 1.0, (5, 5))
    P5 = A @ A.T * 10.0 ** rng.uniform(-2, 2)
    R = noise(10.0 ** rng.uniform(-1, 4), 10.0 ** rng.uniform(-1, 4), rng.uniform(0, math.pi))
    a, b = published('python', P5, R), published('native', P5, R)
    assert np.allclose(a, b, rtol=1e-9, atol=1e-9 * max(1.0, np.abs(a).max()))


def test_one_horizon_box_does_not_break_the_output(monkeypatch):
  """a car beside the pod: one picture in which its box reads with a noise of kilometres (the mean stays where the car is)."""
  real = MM.measure
  planted = []

  def measure(*a, **k):
    m = real(*a, **k)
    if m is not None and dr.k == 20:
      planted.append(1)
      m = dict(m, R=np.asarray(m['R'], float) * 1e8)
    return m

  monkeypatch.setattr(MM, 'measure', measure)
  calibs = {n: S.make_calib(n) for n in S.CAM_NAMES}
  dr = S.Drive(PodTracker, calibs, duration=5, cars=[S.Car(0.0, 3.2, 0.0, -5.0)])
  outs = dr.run(23)
  assert planted and outs[19].tracks and max(tr.R_last.max() for tr in dr.core.tracker.tracks) < 1e3      # normal again by now
  for o in outs[19:]:
    assert D.valid_output(o)
    assert all(spreads(t.point_cov).max() <= MAX_M + 0.1 for t in o.tracks), [spreads(t.point_cov).tolist() for t in o.tracks]
    assert o.zones['left'].state == 'occupied'
  assert spreads(outs[20].tracks[0].point_cov).max() > 10.0                          # the planted noise reached the floor
  assert spreads(outs[22].tracks[0].point_cov).max() < 2.0


def test_a_broken_state_still_fails_the_sanity_check():
  calibs = {n: S.make_calib(n) for n in S.CAM_NAMES}
  o = S.Drive(PodTracker, calibs, duration=5, cars=[S.Car(0.0, 3.2, 0.0, -5.0)]).run(20)[-1]
  assert D.valid_output(o) and o.tracks
  o.tracks[0].point_cov[0, 0] = float('nan')
  assert not D.valid_output(o)
