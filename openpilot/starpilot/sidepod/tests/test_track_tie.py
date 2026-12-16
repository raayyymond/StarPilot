"""K2, the tie at the first miss (package S2 of docs/POD_TRACKER_LATENCY_ONE_STATE.md, section 7): in the first cycle in which a track that has a
rectangle is not detected, the point filter and the rectangle filter are both set to their covariance-intersection fusion and coast as one.

  T-S2a  a car whose two estimates have separated while it is detected, then 25 cycles without a detection: the two states are the same point and
         the same velocity vector in EVERY coasting cycle, to 1e-9 (before: the distance grows with every cycle), in both cores
  T-S2a' the tie happens once per coast: a car that is lost, found again and lost again is tied twice (`rect_tie` = 2), identical in both cores
  T-S2b  the fused covariance: symmetric, positive definite, equal to an independently coded covariance intersection, never smaller than the fusion
         of independent estimates (trace and determinant), and bounded by A / w and B / (1 - w) (the weight is a convex weight)
  T-S2c  two estimates that agree exactly are left unchanged
  T-S2d  the writes: the speed s = u . v_fused goes to the rectangle, the point gets the velocity s u, cross-covariances to heading / size / height
         (rectangle) and to the plane bias (point) are zero, heading / size / height / bias untouched
  T-S2e  cross-core: the fusion of the two cores on seeded cases and on every state the scene presents to it, within TOL_TIE
"""
import math
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.starpilot.sidepod.tests import test_track_scene as S
from openpilot.starpilot.sidepod.track import PodTracker
from openpilot.starpilot.sidepod.track import rect_tracker as RT

try:
  from openpilot.starpilot.sidepod.track import native as N
  N.lib()
  NATIVE = hasattr(N, 'NativePodTracker')
except ImportError:
  N, NATIVE = None, False

CORES = ['python', pytest.param('native', marks=pytest.mark.skipif(not NATIVE, reason='libpodtrack.so not built'))]
needs_leaf = pytest.mark.skipif(not NATIVE or not hasattr(N.lib(), 'pt_test_tie'), reason='libpodtrack.so (with the test API and pt_test_tie) not built')
TOL_COAST = 1e-9           # m and m/s: the two states after the tie (they move by the same arithmetic up to rounding)
TOL_TIE = dict(rtol=1e-9, atol=1e-11)   # fused values, Python against native (measured worst relative difference 1.5e-12 on 302 cases: see the printout of test_cross_core_fusion)


class Acc(S.Car):
  """a car whose speed relative to the ego changes (rel_x = x0 + v s + a s^2 / 2), detected only while t < t_end (and in the windows of `windows`)."""

  def __init__(self, ts, y, rel_v, x0, acc, t_end, windows=None):
    super().__init__(ts, y, rel_v, x0)
    self.acc, self.t_end, self.windows = acc, t_end, windows

  def rel_x(self, t):
    s = t - self.ts
    return self.x0 + self.rel_v * s + 0.5 * self.acc * s * s

  def alive(self, t, x_lo=-16.0, x_hi=30.0):
    ok = t < self.t_end if self.windows is None else any(a <= t < b for a, b in self.windows)
    return ok and super().alive(t, x_lo, x_hi)


def make_core(core, cfg, calibs):
  return PodTracker(cfg, calibs) if core == 'python' else N.NativePodTracker(cfg, calibs)


def drive(core, cars, n_cycles, noise_px=1.5, seed=3):
  """a Drive through the scene with deterministic keypoint noise (1.5 px) so that the two estimates of a car separate as they do in practice;
  -> list of TrackerOutput."""
  rng = np.random.RandomState(seed)
  calibs = {n: S.make_calib(n) for n in S.CAM_NAMES}
  d = S.Drive(lambda cfg, cl: make_core(core, cfg, cl), calibs, duration=10.0, cars=cars)
  orig = d.core.step

  def step(t, meas, ego):
    for f in meas.frames:
      for det in f.detections:
        det.kp = det.kp + np.c_[rng.randn(5, 2) * noise_px, np.zeros(5)]
    return orig(t, meas, ego)
  d.core.step = step
  return d.run(n_cycles)


def pair_of(out):
  """per published track with a rectangle: (id, state, distance of the two centres, norm of the difference of the two velocity vectors)."""
  rows = []
  for o in out.debug['outs']:
    r = o['rect']
    if r is None:
      continue
    x = np.asarray(o['x'], float)
    u = np.array([math.cos(r[2]), math.sin(r[2])])
    rows.append((o['id'], o['state'], float(math.hypot(r[0] - x[0], r[1] - x[1])), float(np.hypot(*(x[2:4] - r[6] * u)))))
  return rows


@pytest.mark.parametrize('core', CORES)
def test_states_stay_together_while_coasting(core):
  outs = drive(core, [Acc(0.0, 3.2, -1.0, 6.0, 1.0, 2.0)], 45)
  rows = [(k, *r) for k, o in enumerate(outs) for r in pair_of(o)]
  last_detected = [r for r in rows if r[2] == 'confirmed'][-1]
  coast = [r for r in rows if r[2] == 'coasting']
  assert last_detected[3] > 0.05 and last_detected[4] > 0.1, last_detected      # the premise: while detected the two estimates had separated
  assert len(coast) >= 20, len(coast)                                           # not vacuous: the track coasts for 20 cycles or more
  assert max(r[3] for r in coast) < TOL_COAST and max(r[4] for r in coast) < TOL_COAST, [r for r in coast if r[3] >= TOL_COAST][:3]
  assert outs[-1].health.stats['rect_tie'] == 1


@pytest.mark.parametrize('core', CORES)
def test_one_tie_per_coast(core):
  outs = drive(core, [Acc(0.0, 3.2, -1.0, 6.0, 0.3, 0.0, windows=[(0.0, 2.0), (2.8, 4.0)])], 80)
  assert outs[-1].health.stats['rect_tie'] == 2
  for o in outs:
    for _id, state, d, dv in pair_of(o):
      if state == 'coasting':
        assert d < TOL_COAST and dv < TOL_COAST


def test_tie_counter_identical_in_both_cores():
  if not NATIVE:
    pytest.skip('libpodtrack.so not built')
  cars = [Acc(0.0, 3.2, -1.0, 6.0, 0.3, 0.0, windows=[(0.0, 2.0), (2.8, 4.0)])]
  a, b = drive('python', cars, 60), drive('native', cars, 60)
  assert a[-1].health.stats['rect_tie'] == 2
  assert [o.health.stats.get('rect_tie', 0) for o in a] == [o.health.stats.get('rect_tie', 0) for o in b]
  assert list(a[-1].health.stats) == list(b[-1].health.stats)


# ------------------------------------------------------------------------------------------------ the fusion itself
def rng_state(rs, cond=1e3, vel=3.0):
  """a random pair of estimates: point (x 4, P 4x4) and a rectangle-like object (x 7, P 7x7), both SPD with the given condition number."""
  def spd(n, scale):
    Q, _ = np.linalg.qr(rs.randn(n, n))
    ev = scale * np.exp(rs.uniform(0.0, math.log(cond), n)) / cond
    return Q @ np.diag(ev) @ Q.T
  x = np.r_[rs.uniform(-8, 8, 2), rs.uniform(-vel, vel, 2)]
  P = spd(4, rs.uniform(0.05, 4.0))
  rx = np.r_[x[:2] + rs.randn(2) * 0.5, rs.uniform(-math.pi, math.pi), rs.uniform(3.5, 6.5), rs.uniform(1.6, 2.1), 0.0, rs.uniform(-6, 6)]
  rP = spd(7, rs.uniform(0.02, 2.0))
  return x, P, rx, rP


def rect_obj(rx, rP):
  return SimpleNamespace(x=np.array(rx, float), P=np.array(rP, float))


def reference_fusion(x, P, rx, rP):
  """covariance intersection coded independently of `tie_fuse` (solve instead of inv, explicit weights)."""
  c, s = math.cos(rx[2]), math.sin(rx[2])
  b = np.array([rx[0], rx[1], rx[6] * c, rx[6] * s])
  R = np.array([[c, -s], [s, c]])
  B = np.zeros((4, 4))
  B[:2, :2] = rP[:2, :2] + 0.0025 * np.eye(2)
  B[2:, 2:] = R @ np.diag([rP[6, 6] + 0.25, rx[6] ** 2 * rP[2, 2] + 0.25]) @ R.T
  A = P[:4, :4]
  ta, tb = np.trace(A[:2, :2]), np.trace(B[:2, :2])
  w = tb / (ta + tb)
  info = w * np.linalg.solve(A, np.eye(4)) + (1 - w) * np.linalg.solve(B, np.eye(4))
  Pc = np.linalg.solve(info, np.eye(4))
  xc = np.linalg.solve(info, w * np.linalg.solve(A, x[:4]) + (1 - w) * np.linalg.solve(B, b))
  return xc, Pc, A, B, w


def test_fusion_properties():
  rs = np.random.RandomState(11)
  for i in range(300):
    x, P, rx, rP = rng_state(rs, cond=10 ** rs.uniform(1, 5))
    r = rect_obj(rx, rP)
    xc, Pc = RT.tie_fuse(x, P, r)
    xr, Pr, A, B, w = reference_fusion(x, P, rx, rP)
    assert 0.0 < w < 1.0
    np.testing.assert_allclose(Pc, Pr, rtol=1e-8, atol=1e-12)
    np.testing.assert_allclose(xc, xr, rtol=1e-8, atol=1e-10)
    assert np.abs(Pc - Pc.T).max() <= 1e-9 * np.abs(Pc).max()                              # symmetric
    assert np.linalg.eigvalsh(0.5 * (Pc + Pc.T)).min() > 0                                   # positive definite
    # never smaller than the fusion of independent estimates (which double counts): trace and determinant
    Pind = np.linalg.inv(np.linalg.inv(A) + np.linalg.inv(B))
    assert np.trace(Pc) >= np.trace(Pind) * (1 - 1e-9)
    assert np.linalg.det(Pc) >= np.linalg.det(Pind) * (1 - 1e-9)
    # a convex weight: Pc <= A / w and Pc <= B / (1 - w) (the information of the fusion is at least w A^-1 and (1 - w) B^-1)
    assert np.linalg.eigvalsh(0.5 * (A / w - Pc + (A / w - Pc).T)).min() > -1e-9 * np.abs(A / w).max()
    assert np.linalg.eigvalsh(0.5 * (B / (1 - w) - Pc + (B / (1 - w) - Pc).T)).min() > -1e-9 * np.abs(B / (1 - w)).max()


def test_fusion_of_equal_estimates_changes_nothing():
  rs = np.random.RandomState(5)
  for i in range(50):
    _x, _P, rx, rP = rng_state(rs)
    r = rect_obj(rx, rP)
    a, A = RT.rect_view(r)
    xc, Pc = RT.tie_fuse(a, A, r)                                                          # the point filter holds exactly what the rectangle says
    np.testing.assert_allclose(xc, a, rtol=1e-11, atol=1e-11)
    np.testing.assert_allclose(Pc, A, rtol=1e-9, atol=1e-12)


def test_fusion_weight_when_both_positions_are_exact():
  x, P, rx, rP = rng_state(np.random.RandomState(2))
  P[:2, :] = 0.0
  P[:, :2] = 0.0
  P[:2, :2] = 1e-300 * np.eye(2)                                       # not exactly zero (a singular matrix has no inverse): the weight is finite
  xc = RT.tie_fuse(x, P, rect_obj(rx, rP))
  assert xc is None or np.all(np.isfinite(xc[0]))


def test_singular_input_changes_nothing():
  x, P, rx, rP = rng_state(np.random.RandomState(9))
  P[1, :] = P[0, :]
  P[:, 1] = P[:, 0]
  assert RT.tie_fuse(x, P, rect_obj(rx, rP)) is None


@pytest.mark.parametrize("ulps", [1, 4, 64])
def test_singular_to_working_precision_changes_nothing(ulps):
  """the device case on any platform: the duplicated row of the test above, one element moved by a few ulp.  An exact-zero pivot test passes this
  (on the comma the elimination's own rounding did the same and the "inverse" was ~1e17); the condition limit refuses it."""
  x, P, rx, rP = rng_state(np.random.RandomState(9))
  P[1, :] = P[0, :]
  P[:, 1] = P[:, 0]
  v = P[1, 1]
  for _ in range(ulps):
    v = np.nextafter(v, np.inf)
  P[1, 1] = v
  assert RT.tie_fuse(x, P, rect_obj(rx, rP)) is None


class Captured:
  """RectTracker._tie wrapped: the states the tracker presents to it, before and after."""

  def __init__(self):
    self.cases = []

  def __enter__(self):
    self.orig = RT.RectTracker._tie
    cases = self.cases

    def tie(tr_self, tr, r):
      before = (tr.kf.x.copy(), tr.kf.P.copy(), r.x.copy(), r.P.copy())
      self.orig(tr_self, tr, r)
      cases.append((before, (tr.kf.x.copy(), tr.kf.P.copy(), r.x.copy(), r.P.copy())))
    RT.RectTracker._tie = tie
    return self

  def __exit__(self, *a):
    RT.RectTracker._tie = self.orig


def test_what_is_written_to_each_state():
  with Captured() as cap:
    drive('python', [Acc(0.0, 3.2, -1.0, 6.0, 1.0, 2.0)], 30)
  assert len(cap.cases) == 1
  (kx0, kP0, rx0, rP0), (kx1, kP1, rx1, rP1) = cap.cases[0]
  u = np.array([math.cos(rx0[2]), math.sin(rx0[2])])
  xc, Pc = RT.tie_fuse(kx0, kP0, rect_obj(rx0, rP0))
  s = float(u @ xc[2:4])
  # the rectangle: position and speed s along its own heading; heading, size, height untouched
  assert np.array_equal(rx1[:2], xc[:2]) and rx1[6] == s and np.array_equal(rx1[2:6], rx0[2:6])
  assert np.array_equal(rP1[:2, :2], Pc[:2, :2]) and rP1[6, 6] == max(float(u @ Pc[2:, 2:] @ u), 1e-4)
  for i in (0, 1, 6):                                                      # cross-covariances to everything else, and between position and speed
    for j in range(7):
      if (i, j) not in ((0, 0), (0, 1), (1, 0), (1, 1), (6, 6)):
        assert rP1[i, j] == 0.0 and rP1[j, i] == 0.0
  assert np.array_equal(rP1[2:6, 2:6], rP0[2:6, 2:6])
  # the point: position and the velocity s u (NOT the fused velocity: its component across the heading is dropped), fused 4x4 block, bias untouched
  assert np.array_equal(kx1[:2], xc[:2]) and np.array_equal(kx1[2:4], s * u) and kx1[4] == kx0[4]
  assert np.array_equal(kP1[:4, :4], Pc) and kP1[4, 4] == kP0[4, 4] and not kP1[4, :4].any() and not kP1[:4, 4].any()
  assert np.hypot(*(xc[2:4] - s * u)) > 1e-3                              # the premise: the fused velocity had a component across the heading


# ------------------------------------------------------------------------------------------------ cross-core
def tie_leaf(x5, P5, rx, rP):
  import ctypes as C
  a = np.r_[x5, np.ravel(P5), rx, np.ravel(rP)].astype(np.float64)
  o = np.zeros(87)
  assert N.lib().pt_test_tie(a.ctypes.data_as(C.POINTER(C.c_double)), o.ctypes.data_as(C.POINTER(C.c_double))) == 0
  return int(o[0]), o[1:6], o[6:31].reshape(5, 5), o[31:38], o[38:87].reshape(7, 7)


def python_tie(x5, P5, rx, rP):
  tr = SimpleNamespace(kf=SimpleNamespace(x=np.array(x5, float), P=np.array(P5, float)))
  r = rect_obj(rx, rP)
  t = RT.RectTracker.__new__(RT.RectTracker)
  from collections import defaultdict
  t.stats = defaultdict(float)
  t._tie(tr, r)
  return int(t.stats['rect_tie']), tr.kf.x, tr.kf.P, r.x, r.P


@needs_leaf
def test_cross_core_fusion():
  rs = np.random.RandomState(21)
  cases = []
  for i in range(300):
    x, P, rx, rP = rng_state(rs, cond=10 ** rs.uniform(1, 5))
    x5 = np.r_[x, rs.randn() * 0.01]
    P5 = np.zeros((5, 5))
    P5[:4, :4] = P
    P5[4, 4] = 8e-5
    P5[:2, 4] = P5[4, :2] = rs.randn(2) * 1e-5                              # a plane-bias cross term that the tie must zero
    cases.append((x5, P5, rx, rP))
  with Captured() as cap:
    drive('python', [Acc(0.0, 3.2, -1.0, 6.0, 1.0, 2.0)], 30)
    drive('python', [Acc(0.0, 3.2, -0.5, 9.0, -0.6, 3.0)], 40, seed=8)
  cases += [c[0] for c in cap.cases]
  assert len(cap.cases) >= 2
  worst = 0.0
  for x5, P5, rx, rP in cases:
    py, nt = python_tie(x5, P5, rx, rP), tie_leaf(x5, P5, rx, rP)
    assert py[0] == nt[0] == 1
    for a, b in zip(py[1:], nt[1:], strict=True):
      np.testing.assert_allclose(b, a, **TOL_TIE)
      worst = max(worst, float((np.abs(b - a) / (np.abs(a) + 1e-3)).max()))
  print(f'cross-core tie: {len(cases)} cases, worst relative difference {worst:.3g}')


@needs_leaf
def test_cross_core_refusal_agrees():
  """a singular input is refused by both cores and nothing is written."""
  x, P, rx, rP = rng_state(np.random.RandomState(9))
  P[1, :] = P[0, :]
  P[:, 1] = P[:, 0]
  x5, P5 = np.r_[x, 0.0], np.zeros((5, 5))
  P5[:4, :4] = P
  P5[4, 4] = 1e-4
  py, nt = python_tie(x5, P5, rx, rP), tie_leaf(x5, P5, rx, rP)
  assert py[0] == nt[0] == 0
  assert np.array_equal(nt[1], x5) and np.array_equal(nt[2], P5) and np.array_equal(nt[3], rx) and np.array_equal(nt[4], rP)
