"""Rectangle starts from ill-conditioned fits: the cores cannot agree, because the fit itself does not.

Found by the zone tool's replay of the 93 PandaSet training sequences with both cores (sidepod 248a9932de): five sequences diverge through a
rectangle START whose fit (`rect_fit.fit`, native `rf_fit`: Levenberg-Marquardt, numeric Jacobian, several starts) is chaotic: changing ONE
keypoint coordinate by one ulp moves the Python fit by metres and up to 0.6 rad, so the last-bit differences between numpy and the C++ loops
decide the outcome.  Then a discrete step follows and the tracks part:
  seq020_cycle77_track213   a car cut by the bottom / right image edge 1.8 m from the camera: Python's fit passes `cov_ok` (trace 90 < 100,
                            the 100 m^2 floor), the native fit does not -> one core has a rectangle, the other not (published position 2 m apart).
  seq044_cycle2_track12     keypoints on the horizon: both cores START a rectangle 3.7 km away (trace 1.5e6 < r^2 = 1.4e7), with headings
                            0.14 rad apart; the K2 tie at the next miss gives the point filter that heading (0.45-0.9 m apart for 2 s).
The same mechanism: 027 (a start 560 m away), 037 (1.9 km), 123 (a border-only view: singular in Python, accepted in native).
Neither core is wrong; the specification lets a decision depend on digits that carry no information.  These tests pin what any fix must give
(the same start decision in both cores and, for an accepted start, the same state); they FAIL on 248a9932de and are expected to until the
start rule is made robust (change list: the start gate of docs/POD_TRACKER_TIMING.md G.3 (a) and a conditioning bound on the fit), so they are
marked xfail (not strict: the outcome depends on the platform's floating point).
Inputs: tests/track_fit_chaos.npz, the flat 94-value input of the `pt_test_rf_fit` leaf (layout in test_track_native_leaves.py), cut from the
Python core's own call (keypoints, box, class, camera geometry of that frame).
"""
from pathlib import Path

import numpy as np
import pytest

from openpilot.starpilot.sidepod.tests import test_track_native_leaves as LV
from openpilot.starpilot.sidepod.track import rect_fit as RF

CASES = np.load(Path(__file__).parent / 'track_fit_chaos.npz')
needs_native = pytest.mark.skipif(not LV.HAVE_TEST_API, reason='libpodtrack.so with the test API not built')


def decision(out):
  """(started, s) of a flat rf_fit output: a start needs a fit, an invertible information matrix and cov_ok (RectTracker.update)."""
  if out[0] == 0:
    return False, None
  try:
    P = np.linalg.inv(out[7:43].reshape(6, 6))
  except np.linalg.LinAlgError:
    return False, None
  return bool(np.all(np.isfinite(P)) and RF.cov_ok(P, out[1:7])), out[1:7]


@needs_native
@pytest.mark.xfail(reason='spec gap: a rectangle start from a chaotic fit (see the module text); fails on sidepod 248a9932de', strict=False, raises=AssertionError)
@pytest.mark.parametrize('case', sorted(CASES.files))
def test_a_rectangle_start_is_decided_alike_in_both_cores(case):
  x = CASES[case]
  ok_py, s_py = decision(LV.py_rf_fit(x))
  ok_nat, s_nat = decision(LV.call('rf_fit', x))
  assert ok_py == ok_nat, (case, 'python starts' if ok_py else 'native starts')
  if ok_py:
    np.testing.assert_allclose(s_nat[:3], s_py[:3], atol=1e-3, err_msg=case)


@pytest.mark.xfail(reason='spec gap: a rectangle start from a chaotic fit (see the module text); fails on sidepod 248a9932de', strict=False, raises=AssertionError)
@pytest.mark.parametrize('case', sorted(CASES.files))
def test_a_rectangle_start_does_not_hang_on_the_last_bit(case):
  """the Python reference alone: one ulp on any one keypoint pixel coordinate leaves the start decision, and an accepted start's position and
  heading, unchanged (to 1 mm / 1 mrad).  Without this property no second implementation can agree with it."""
  x = CASES[case]
  ok0, s0 = decision(LV.py_rf_fit(x))
  for i in range(10):
    for d in (+1.0, -1.0):
      y = x.copy()
      k = 3 * (i // 2) + (i % 2)
      y[k] = np.nextafter(y[k], y[k] + d)
      ok, s = decision(LV.py_rf_fit(y))
      assert ok == ok0, (case, k, d)
      if ok:
        np.testing.assert_allclose(s[:3], s0[:3], atol=1e-3, err_msg=f'{case} keypoint value {k}')
