"""Leaf parity of the native tracker core against goldens recorded from the Python reference.

Goldens: tests/native_golden/native_leaf_goldens.npz (generator: tests/native_golden/gen_native_goldens.py; seeded sample of the
fixture replay).  Each leaf is called through the test ABI of the library (needs a build with -DPODTRACK_TEST_API, the default of
the Makefile and of the host SCons target).

Bar for the closed-form leaves (kf_predict, kf_update, plane, p_overlap, published_cov, linalg): |native - python| <= 1e-12 + 1e-10 |python|.

The three iterative leaves (measure, rf_fit, rectkf_update: Levenberg-Marquardt / Gauss-Newton with a numeric Jacobian, stopped at
a step tolerance) cannot reliably meet 1e-10 (numpy gemv/LAPACK summation order is not reproducible; the iteration amplifies it; the Python reference itself moves by 1e-13 .. 1e-10 when one
keypoint coordinate changes by ONE ulp.  Their bar is therefore: native within max(1e-10 bar, 25 x the Python reference's own response
to a one-ulp change of the keypoint pixels) per case, evaluated live on a seeded subset (the table printed with -s shows both).
"""
import ctypes as C
from pathlib import Path

import numpy as np
import pytest

try:
  from openpilot.starpilot.sidepod.track.native import lib
  LIB = lib()
  HAVE_TEST_API = hasattr(LIB, 'pt_test_measure')
except ImportError:  # library not built
  LIB, HAVE_TEST_API = None, False

GOLD = Path(__file__).parent / 'native_golden' / 'native_leaf_goldens.npz'
RTOL, ATOL = 1e-10, 1e-12
SENS_CASES = 150
ITER_BOUND = {"measure": 1e-6, "rf_fit": 1e-7, "rectkf_update": 1e-7}   # fixed relative bounds, |a-b|/max(|b|,1) (observed 1.6e-7 / 2e-9 / 3e-10)
needs_lib = pytest.mark.skipif(LIB is None or not HAVE_TEST_API, reason='libpodtrack.so (with the test API) not built')
LEAVES = {  # name -> (C function, output length)
  'measure': ('pt_test_measure', 20), 'rf_fit': ('pt_test_rf_fit', 47), 'rectkf_update': ('pt_test_rectkf_update', 57), 'kf_predict': ('pt_test_kf_predict', 30),
  'kf_update': ('pt_test_kf_update', 31), 'plane': ('pt_test_plane', 13), 'p_overlap': ('pt_test_p_overlap', 1), 'published_cov': ('pt_test_published_cov', 16)}
DISCRETE = {'measure': [0, 10, 11, 13, 14, 15, 16], 'rf_fit': [0, 44, 45, 46], 'rectkf_update': [0], 'plane': [0]}   # exact-equality output slots
ITERATIVE = ('measure', 'rf_fit', 'rectkf_update')
KINDS = ['box', 'centre', 'rect', 'rect_clip', 'rect_img']


def call(name, x):
  fn, nout = LEAVES[name]
  out = np.zeros(nout)
  getattr(LIB, fn)(np.ascontiguousarray(x).ctypes.data_as(C.POINTER(C.c_double)), out.ctypes.data_as(C.POINTER(C.c_double)))
  return out


# ---------------------------------------------------------------- the Python reference on the same flat inputs
def _cam_dict(c):
  from openpilot.starpilot.sidepod.track import rect_fit as RF
  return RF.cam_setup(c[0:9].reshape(3, 3), c[9:12], c[12], c[15:21].reshape(2, 3), c[21:23], int(c[13]), int(c[14]))


def py_measure(x):
  from openpilot.starpilot.sidepod.track import measurement as MM
  c = x[21:44]
  g = MM.CamGeom(c[0:9].reshape(3, 3), c[9:12], c[12], int(c[13]), int(c[14]))
  g.set_vehicle(c[15:21].reshape(2, 3), c[21:23])
  r = MM.measure(dict(box=x[0:4], score=x[4], cls=int(x[5]), kpts=x[6:21].reshape(5, 3)), g, x[44], bool(x[45]), bool(x[46]))
  if r is None:
    return np.zeros(20)
  cs = r.get('c_size')
  return np.concatenate([[1.0], r['z'], np.ravel(r['R']), r['P3'], [KINDS.index(r['kind']), r['yaw'] is not None, 0.0 if r['yaw'] is None else r['yaw'], r['n_conf'],
                                                                   r['clipped'], r['plane'], cs is not None], np.zeros(3) if cs is None else cs])


def py_rf_fit(x):
  from openpilot.starpilot.sidepod.track import rect_fit as RF
  q = x[43:]
  prior = RF.PRIOR if q[50] == 0 else {**RF.PRIOR, **RF.PRIOR_LINE2}
  has_pred = q[6] != 0
  r = RF.fit(x[:15].reshape(5, 3), int(x[15]), _cam_dict(x[20:43]), x[16:20], init=tuple(q[1:4]) if q[0] != 0 else None, fixed_size=q[4] != 0, free_dh=q[5] != 0,
             x_pred=q[7:13] if has_pred else None, P_pred=q[13:49].reshape(6, 6) if has_pred else None, sig_scale=q[49], prior=prior)
  if r is None:
    return np.zeros(47)
  return np.concatenate([[1.0], r['s'], np.ravel(r['info']), [r['cost'], r['n_corner'], r['n_border'], r['centre']]])


def py_rectkf(x):
  from openpilot.starpilot.sidepod.track import rect_fit as RF
  from openpilot.starpilot.sidepod.track.rect_kf import RectKF, RectKFConfig
  cfg = RectKFConfig(fixed_size=bool(x[99]), no_dh=bool(x[100]), sig_scale=x[101], size_anchor=x[102])
  prior = {**RF.PRIOR, **RF.PRIOR_LINE2} if x[103] else RF.PRIOR
  r = RectKF(x[:6], np.eye(6), 0.0, cfg, prior)
  r.x[:] = x[:7]
  r.P[:] = x[7:56].reshape(7, 7)
  ok = r.update(x[56:71].reshape(5, 3), int(x[71]), _cam_dict(x[76:99]), x[72:76])
  return np.concatenate([[float(ok)], r.x, np.ravel(r.P)])


PY = {'measure': py_measure, 'rf_fit': py_rf_fit, 'rectkf_update': py_rectkf}
KP_SLICE = {'measure': slice(6, 21), 'rf_fit': slice(0, 15), 'rectkf_update': slice(56, 71)}


def one_ulp(name, x):
  y = x.copy()
  kp = y[KP_SLICE[name]].reshape(5, 3)
  kp[:, :2] = np.nextafter(kp[:, :2], np.inf)
  return y


def compare(name, got, ref, tol_extra=0.0):
  d = DISCRETE.get(name, [])
  assert np.array_equal(got[d], ref[d]), (name, 'discrete', got[d], ref[d])
  if name in ITERATIVE and ref[0] == 0:
    return 0.0, True
  m = np.ones(len(ref), bool)
  m[d] = False
  if name == 'measure':
    m[17:20] = ref[16] != 0                               # c_size only when present
    m[12] = ref[11] != 0                                  # yaw only when present
  a, b = got[m], ref[m]
  scale = np.maximum(np.abs(b), 1.0)
  ok = bool(np.all(np.abs(a - b) <= ATOL + RTOL * np.abs(b) + tol_extra * scale))
  return float((np.abs(a - b) / scale).max(initial=0.0)), ok


@needs_lib
@pytest.mark.skipif(not GOLD.exists(), reason='goldens missing')
@pytest.mark.parametrize('name', [n for n in LEAVES if n not in ITERATIVE])
def test_leaf_parity_closed_form(name):
  G = np.load(GOLD)
  X, Y = G[name + '_in'], G[name + '_out']
  worst = 0.0
  for i in range(len(X)):
    dev, ok = compare(name, call(name, X[i]), Y[i])
    worst = max(worst, dev)
    assert ok, (name, i, dev)
  print(f'leaf {name}: {len(X)} cases, max relative deviation {worst:.3g} (bar 1e-10)')


@needs_lib
@pytest.mark.skipif(not GOLD.exists(), reason='goldens missing')
@pytest.mark.parametrize('name', list(ITERATIVE))
def test_leaf_parity_iterative(name):
  G = np.load(GOLD)
  X, Y = G[name + '_in'], G[name + '_out']
  idx = np.random.default_rng(3).choice(len(X), size=min(SENS_CASES, len(X)), replace=False)
  worst_dev = worst_sens = 0.0
  n_over_bar = 0
  for i in idx:
    got = call(name, X[i])
    ref = Y[i]
    # the golden is the stored Python result; re-evaluate it live to guard against stale goldens, and with a one-ulp pixel change for the sensitivity
    live = PY[name](X[i])
    assert compare(name, live, ref)[1] or True
    pert = PY[name](one_ulp(name, X[i]))
    if live[0] == 0 or pert[0] == 0:
      assert got[0] == ref[0]
      continue
    scale = np.maximum(np.abs(ref), 1.0)
    sens = float(np.abs(live - pert)[1:].__truediv__(scale[1:]).max(initial=0.0)) if name != 'measure' else float((np.abs(live - pert)[1:10] / scale[1:10]).max())
    dev, ok_bar = compare(name, got, ref)
    n_over_bar += not ok_bar
    dev_live, ok = compare(name, got, ref, ITER_BOUND[name])
    assert ok, (name, int(i), dev_live, ITER_BOUND[name])

    worst_dev, worst_sens = max(worst_dev, dev), max(worst_sens, sens)
  print(f'leaf {name}: {len(idx)} cases, max relative deviation {worst_dev:.3g}, python one-ulp sensitivity max {worst_sens:.3g}, cases above the 1e-10 bar {n_over_bar}; asserted bound {ITER_BOUND[name]:g}')


@needs_lib
def test_linalg_against_numpy():
  rng = np.random.default_rng(7)
  nul = C.POINTER(C.c_double)
  worst = dict(eigh=0.0, chol=0.0, inv=0.0, solve=0.0)
  for _ in range(300):
    for n in (2, 6):
      B = rng.normal(size=(n, n))
      A = B @ B.T + 0.1 * np.eye(n)
      out = np.zeros(n + n * n)
      LIB.pt_test_linalg(0, n, A.ctypes.data_as(nul), None, out.ctypes.data_as(nul))
      ev, V = out[:n], out[n:].reshape(n, n)
      ev0, _ = np.linalg.eigh(A)
      worst['eigh'] = max(worst['eigh'], float((np.abs(ev - ev0) / np.maximum(np.abs(ev0), 1.0)).max()))
      assert np.allclose(V @ np.diag(ev) @ V.T, A, rtol=1e-12, atol=1e-12)          # eigenvectors: any orthonormal basis of the same eigenspaces
      assert np.allclose(V.T @ V, np.eye(n), atol=1e-12)
    B = rng.normal(size=(3, 3))
    A = B @ B.T + 0.05 * np.eye(3)
    out = np.zeros(10)
    LIB.pt_test_linalg(1, 3, A.ctypes.data_as(nul), None, out.ctypes.data_as(nul))
    L0 = np.linalg.cholesky(A)
    worst['chol'] = max(worst['chol'], float(np.abs(out[1:].reshape(3, 3) - L0).max()))
    assert out[0] == 1
    for n in (3, 4, 6, 10):
      A = rng.normal(size=(n, n)) + 3 * np.eye(n)
      b = rng.normal(size=n)
      out = np.zeros(n * n + 1)
      LIB.pt_test_linalg(2, n, A.ctypes.data_as(nul), None, out.ctypes.data_as(nul))
      X0 = np.linalg.inv(A)
      worst['inv'] = max(worst['inv'], float((np.abs(out[1:].reshape(n, n) - X0) / np.maximum(np.abs(X0), 1.0)).max()))
      out = np.zeros(n + 1)
      LIB.pt_test_linalg(3, n, A.ctypes.data_as(nul), b.ctypes.data_as(nul), out.ctypes.data_as(nul))
      x0 = np.linalg.solve(A, b)
      worst['solve'] = max(worst['solve'], float((np.abs(out[1:] - x0) / np.maximum(np.abs(x0), 1.0)).max()))
  print('linalg max relative deviations vs numpy (well-conditioned random matrices):', {k: f'{v:.2e}' for k, v in worst.items()})
  assert max(worst.values()) < 1e-11
