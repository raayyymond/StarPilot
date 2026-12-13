"""The singular-rectangle-start defect and its guard, in BOTH cores (Python `PodTracker`, native `NativePodTracker`).

Defect (it pre-dates the live-reconfiguration work; the research tracker has it too): a rectangle filter was started from `inv(info)` of the
fit with a finiteness check only.  A car cut by the image edges (0 corners, 3-4 border keypoints) gives a singular information matrix (the
position along the border is unobservable); its inverse is ~1e18 and indefinite, the track lived on with `rect_P` ~1e18, `p_overlap` sampled a
1e9 m spread and a car centred in the zone read as ABSENT (a wrong "free" of an advisory blind-spot zone); nothing was inf / NaN.

Guard (`rect_fit.cov_ok`, native `rf_cov_ok`; start and update): the 6x6 covariance must pass a Cholesky (lower triangle, plain loop, `d > 0`
at every pivot) AND trace(P[:3, :3]) <= max(100, |s[:2]|^2).  Zone (`zone.p_overlap`, native twin): a covariance that is not finite, not
positive definite after the 0.1 m / 1 deg floor, or has a position variance above (200 m)^2 counts as overlapping with probability 1 (the
zone reads occupied) instead of being sampled.

  decision tests        both cores decide identically on constructed vectors at and around every threshold, and on random ones
  fixture replay        cycles 70-86 of the parity fixture (no reconfiguration): every alive rectangle P positive definite and bounded
                        (cycle 85 held a 1.4e18 indefinite one before the fix)
  border-only views     a detection with 0 corners and 3 / 4 border keypoints starts no rectangle (both cores), a normal view later does
  scenario              a car beside the pod seen only by border keypoints for 2.5 s while centred in the zone: occupied, never free
  zone                  invalid covariances never give a confident 0.0 (both cores)
"""
import ctypes as C
import math

import numpy as np
import pytest

from openpilot.starpilot.sidepod.tests import test_track_parity as TP
from openpilot.starpilot.sidepod.tests import test_track_scene as S
from openpilot.starpilot.sidepod.track import CameraFrame, Detection, Measurements, PodTracker, TrackerConfig
from openpilot.starpilot.sidepod.track import rect_fit as RF
from openpilot.starpilot.sidepod.track import zone as ZN

try:
  from openpilot.starpilot.sidepod.track import native as N
  LIB = N.lib()
  NATIVE = hasattr(LIB, 'pt_test_cov_ok') and hasattr(N.NativePodTracker, 'set_camera')
except ImportError:
  N, LIB, NATIVE = None, None, False

needs_native = pytest.mark.skipif(not NATIVE, reason='libpodtrack.so (with the test API, ABI 2) not built')
CORES = ['python', pytest.param('native', marks=needs_native)]
POS_VAR_MAX = 200.0 ** 2


def make_core(which, calibs):
  return PodTracker(TrackerConfig(), calibs) if which == 'python' else N.NativePodTracker(TrackerConfig(), calibs)


def native_cov_ok(P, s):
  x = np.ascontiguousarray(np.concatenate([np.asarray(P, float).ravel(), np.asarray(s, float)[:6]]))
  out = np.zeros(1)
  LIB.pt_test_cov_ok(x.ctypes.data_as(C.POINTER(C.c_double)), out.ctypes.data_as(C.POINTER(C.c_double)))
  return bool(out[0])


def s_at(r):
  return np.array([r, 0.0, 0.0, 4.6, 1.9, 0.0])


def P_with(p00, p11=0.5, p22=1e-4):
  return np.diag([p00, p11, p22, 0.01, 0.01, 0.01])


# ============================================================================================ the decision
def test_cov_ok_python_decisions():
  ok = RF.cov_ok
  assert ok(P_with(1.0), s_at(0.0))                       # normal
  assert ok(P_with(2e4), s_at(200.0))                     # a normal start at 200 m (the reviewer's figure): bound 4e4
  assert not ok(P_with(1.4e18), s_at(30.0))               # the defect: huge
  assert not ok(P_with(1.0, p11=-1e-3), s_at(30.0))       # indefinite
  assert not ok(P_with(np.nan), s_at(30.0)) and not ok(P_with(np.inf), s_at(30.0))
  assert not ok(P_with(1.0, p22=0.0), s_at(30.0))         # a zero pivot is not positive definite
  assert ok(P_with(100.0 - 0.5 - 1e-4), s_at(0.0))        # the bound never goes below 100 m^2 (a start at the vehicle)
  assert not ok(P_with(100.0), s_at(0.0))
  rank_def = np.ones((6, 6))                              # exactly singular
  assert not ok(rank_def, s_at(30.0))


@needs_native
@pytest.mark.parametrize('r', [0.0, 5.0, 30.0, 200.0])
def test_cov_ok_both_cores_decide_identically_at_the_threshold(r):
  """the trace bound: at max(100, r^2) +- 1e-6 / 1e-10 relative (the two cores run the same arithmetic on the same doubles: no band at all
  for identical inputs; the covariances themselves differ between the cores by ~1e-12 relative, which is the only band)."""
  bound = max(100.0, r * r)
  s = s_at(r)
  for eps in (-1e-6, -1e-10, -1e-13, 1e-13, 1e-10, 1e-6):
    tr = bound * (1.0 + eps)
    P = P_with(tr - 0.5 - 1e-4)                            # trace(P[:3,:3]) = tr
    want = (P[0, 0] + P[1, 1] + P[2, 2]) <= bound
    assert RF.cov_ok(P, s) == native_cov_ok(P, s), (r, eps)
    if abs(eps) >= 1e-10:
      assert RF.cov_ok(P, s) == (eps < 0) == want, (r, eps)


@needs_native
def test_cov_ok_both_cores_decide_identically_at_the_cholesky_threshold():
  for delta in (-1e-6, -1e-9, -1e-12, 0.0, 1e-12, 1e-9, 1e-6):
    P = P_with(1.0)
    P[3:5, 3:5] = [[1.0, 1.0], [1.0, 1.0 + delta]]          # the pivot of the second row is delta
    assert RF.cov_ok(P, s_at(30.0)) == native_cov_ok(P, s_at(30.0)), delta
    assert RF.cov_ok(P, s_at(30.0)) == (delta > 0.0), delta


@needs_native
def test_cov_ok_both_cores_decide_identically_on_random_covariances():
  rng = np.random.default_rng(20261212)
  n_ok = n_bad = 0
  for k in range(3000):
    A = rng.normal(size=(6, rng.integers(1, 8))) * 10.0 ** rng.uniform(-3, 4, size=(6, 1))      # rank 1..6 (7 columns: full rank), scaled rows
    P = A @ A.T
    if k % 3 == 1:
      P = P + np.diag(10.0 ** rng.uniform(-6, 3, size=6))
    if k % 3 == 2:
      P = P - np.diag(rng.uniform(0, 1, size=6) * np.diag(P))                                  # may be indefinite
    s = s_at(float(rng.uniform(0.0, 250.0)))
    a, b = RF.cov_ok(P, s), native_cov_ok(P, s)
    assert a == b, (k, a, b)
    n_ok += a
    n_bad += not a
  assert n_ok > 100 and n_bad > 100          # both outcomes are exercised


@needs_native
def test_cov_ok_refuses_the_inverse_of_a_singular_information_matrix_in_both_cores():
  """what the defect produced: inv(info) of a rank-deficient info (the numbers of the two cores' inverses differ wildly: 'chaos'); whatever
  they are, both cores refuse."""
  rng = np.random.default_rng(7)
  for _ in range(200):
    A = rng.normal(size=(6, 5)) * 10.0 ** rng.uniform(-2, 2)
    info = A @ A.T                                         # rank 5
    with np.errstate(all='ignore'):
      try:
        P = np.linalg.inv(info)
      except np.linalg.LinAlgError:
        continue
    if not np.isfinite(P).all():
      continue
    s = s_at(float(rng.uniform(5, 100)))
    assert not RF.cov_ok(P, s) and not native_cov_ok(P, s)


# ============================================================================================ fixture replay (a)
def run_fixture(which, cycles):
  F = TP.load_fixture()
  cams = TP.make_calibs(F)
  tracker, cur, fed = None, None, -np.inf
  for ci in cycles:
    si = int(F['c_seq'][ci])
    if si != cur:
      tracker, cur, fed = make_core(which, cams), si, -np.inf
    t = float(F['c_t'][ci])
    ego = TP.ego_samples(F, si, fed, t + 0.15)
    fed = max([fed] + [s.t for s in ego])
    yield ci, tracker, tracker.step(t, TP.cycle_measurements(F, ci), ego)


def assert_rect_cov_ok(P, where):
  P = np.asarray(P, float)
  assert np.isfinite(P).all(), where
  np.linalg.cholesky(0.5 * (P + P.T))                                      # raises when not positive definite
  assert float(np.linalg.eigvalsh(0.5 * (P[:3, :3] + P[:3, :3].T)).max()) <= POS_VAR_MAX, (where, 'position / heading variance above the bound')


@pytest.mark.parametrize('which', CORES)
def test_fixture_cycles_70_to_86_every_alive_rectangle_is_positive_definite_and_bounded(which):
  """parity sequence 1 from its first cycle (70) to 86 with no reconfiguration: the track started at cycle 85 from a border-only view used to
  carry a 1.4e18 indefinite rect_P.  Python: every rectangle of every alive track (published or not); native: every published one."""
  n_rect = 0
  for ci, tracker, out in run_fixture(which, range(70, 87)):
    if which == 'python':
      for tr in tracker.tracker.tracks:
        r = getattr(tr, 'rect', None)
        if r is not None:
          assert_rect_cov_ok(r.P[:6, :6], (ci, tr.id))
          assert np.isfinite(r.P).all() and r.P[6, 6] > 0
          n_rect += 1
    for o in out.debug['outs']:
      if o['rect_P'] is not None:
        assert_rect_cov_ok(o['rect_P'], (ci, o['id']))
        n_rect += 1
    for t in out.tracks:
      assert np.abs(t.cov).max() <= POS_VAR_MAX, (ci, t.id)
  assert n_rect > 10


# ============================================================================================ border-only views (b), (d)
def frame_for(name, t, kp, calibs):
  gc = calibs[name].T_cam_to_vehicle[:, :3].T @ np.array([0.0, 0.0, -1.0])
  return CameraFrame(name, t - 0.01, [Detection(0, 0.9, np.array(kp, float).reshape(5, 3))] if kp is not None else [], None, gc)


def car_pixels(calibs, name, xc, yc, mode, keep=(0, 1, 2, 3)):
  """keypoints (FL FR RR RL centre) of a 4.6 x 1.9 m car at (xc, yc) as camera `name` sees it.  mode 'normal': the true projection.
  mode 'border': every corner is cut by the image edge (pushed onto the left / right image edge at its own row; only the corners in `keep`
  have confidence, the others 0) and the centre is missing: 0 corners, 3-4 border keypoints, the position along the border unobservable."""
  from openpilot.starpilot.sidepod.track.geometry import rect_corners
  c = calibs[name]
  R, tc = c.T_cam_to_vehicle[:, :3], c.T_cam_to_vehicle[:, 3]
  kp = []
  for j, p in enumerate(np.vstack([rect_corners(np.array([xc, yc]), 0.0, 1.9, 4.6), [xc, yc]])):
    pc = R.T @ (np.array([p[0], p[1], 0.0]) - tc)
    assert pc[2] > 0.5
    u, v, w = c.K @ pc
    u, v = u / w, v / w
    if mode == 'border':
      u = 2.0 if u < 640.0 else 1277.0
      conf = 1.0 if j in keep else 0.0
    else:
      conf = 1.0
    kp += [u, v, conf]
  return kp


def border_only_run(which, n_cycles, xc=-1.5, yc=3.2, keep=(0, 1, 2, 3), normal_from=None):
  """a car at (xc, yc) moving with the ego, seen by camera L1 only; border-only until `normal_from`, then normally.  -> outs."""
  calibs = {n: S.make_calib(n) for n in S.CAM_NAMES}
  core = make_core(which, [calibs[n] for n in S.CAM_NAMES])
  outs = []
  for k in range(n_cycles):
    t = (k + 1) * S.DT
    mode = 'normal' if normal_from is not None and k >= normal_from else 'border'
    frames = [frame_for(n, t, car_pixels(calibs, 'L1', xc, yc, mode, keep) if n == 'L1' else None, calibs) for n in S.CAM_NAMES]
    outs.append(core.step(t, Measurements(frames, None, {}), S.ego_samples(k)))
    if which == 'python' and mode == 'border':
      assert all(getattr(tr, 'rect', None) is None for tr in core.tracker.tracks), ('a rectangle was started from a border-only view', k)
  return outs, core


# (kept corners, car position): 4 and 3 border keypoints, 0 corners, the centre missing.  Whether a border-only fit is singular depends on the
# geometry (a car at (0, 2.8) with all four corners gets a valid start, as do 3 corners (0, 1, 2) at (-1.5, 3.2)); these are singular ones.
BORDER_ONLY = [((0, 1, 2, 3), (-1.5, 3.2)), ((0, 1, 2, 3), (-3.0, 3.0)), ((0, 1, 3), (-1.5, 3.2)), ((0, 2, 3), (-1.5, 3.2)), ((1, 2, 3), (-1.5, 3.2))]


@pytest.mark.parametrize('keep,pos', BORDER_ONLY)
@pytest.mark.parametrize('which', CORES)
def test_a_border_only_detection_starts_no_rectangle(which, keep, pos):
  outs, _ = border_only_run(which, 25, xc=pos[0], yc=pos[1], keep=keep)
  seen = 0
  for k, o in enumerate(outs):
    for t in o.tracks:
      seen += 1
      assert not t.has_rect, (k, t.id)
      assert np.abs(t.cov).max() <= POS_VAR_MAX
    for d in o.debug['outs']:
      assert d['rect'] is None and d['rect_P'] is None, k
  assert seen > 10                                         # the track exists and is published (as a point track)


@pytest.mark.parametrize('which', CORES)
def test_the_rectangle_starts_when_a_normal_view_arrives(which):
  """the refusal is a retry, not a ban: the same car seen normally from cycle 12 gets its rectangle at once, with a sane covariance."""
  outs, _ = border_only_run(which, 20, normal_from=12)
  assert not any(t.has_rect for o in outs[:12] for t in o.tracks)
  assert any(t.has_rect for o in outs[12:] for t in o.tracks)
  for o in outs[12:]:
    for d in o.debug['outs']:
      if d['rect_P'] is not None:
        assert_rect_cov_ok(d['rect_P'], d['id'])


@pytest.mark.parametrize('keep,pos', BORDER_ONLY)
@pytest.mark.parametrize('which', CORES)
def test_a_car_beside_the_pod_seen_only_by_border_keypoints_is_never_free(which, keep, pos):
  """the scenario of the defect: a car centred in the left zone seen for 2.5 s only through border keypoints.  Before the fix the track got a
  1e18 (or, in the native core, chaotic) rectangle covariance, p_overlap fell to 0 in some cycles and the zone read FREE once the 0.3 s hold ran out;
  now every cycle after the 0.5 s warm-up reads occupied on the RAW probability (no hold needed)."""
  outs, _ = border_only_run(which, 25, xc=pos[0], yc=pos[1], keep=keep)
  states = [o.zones['left'].state for o in outs]
  assert 'free' not in states, states
  assert all(s in ('occupied', 'unknown') for s in states)
  assert all(s == 'occupied' for s in states[8:]), states                                   # after the warm-up and the track's confirmation
  assert all(o.zones['left'].raw_on and o.zones['left'].p_occupied >= 0.9 for o in outs[8:]), [round(o.zones['left'].p_occupied, 2) for o in outs]
  assert all(o.zones['right'].state != 'occupied' for o in outs)                          # nothing on the other side
  for o in outs:
    for t in o.tracks:
      assert t.cov.shape == (3, 3) and np.abs(t.cov).max() <= POS_VAR_MAX


# ============================================================================================ zone: invalid covariance
ZONE = (-5.6, 2.6, 1.5, 4.0)
RECT_IN_ZONE = [0.0, 2.75, 0.0, 4.6, 1.9, 0.0, 0.0]


def py_p_overlap(rect, rect_P, scale=1.0, p2=None):
  o = dict(rect=None if rect is None else np.array(rect, float), rect_P=None if rect_P is None else np.array(rect_P, float),
           P2=np.zeros((2, 2)) if p2 is None else np.array(p2, float), x=np.zeros(4), yaw=None, cls=0, id=1, p_exist=1.0)
  return ZN.p_overlap(o, ZONE, scale)


def native_p_overlap(rect, rect_P, scale=1.0, p2=None):
  x = np.zeros(33)
  x[0] = rect is not None
  if rect is not None:
    x[1:8] = rect
  if rect_P is not None:
    x[8:17] = np.asarray(rect_P, float).ravel()
  if p2 is not None:
    x[17:21] = np.asarray(p2, float).ravel()
  x[21:25] = 0.0
  x[25], x[26], x[27] = 0.0, 0.0, 0.0
  x[28:33] = (ZONE[0], ZONE[1], ZONE[2], ZONE[3], scale)
  out = np.zeros(1)
  LIB.pt_test_p_overlap(x.ctypes.data_as(C.POINTER(C.c_double)), out.ctypes.data_as(C.POINTER(C.c_double)))
  return float(out[0])


INVALID = {
  'huge_pd': np.diag([1.4e18, 1.4e18, 6.25]),
  'huge_indefinite': np.array([[1.4e18, 1.4e18 + 1e3, 0.0], [1.4e18 + 1e3, 1.4e18, 0.0], [0.0, 0.0, 0.01]]),
  'negative_eigenvalue': np.diag([1.0, -0.5, 0.001]),
  'over_bound': np.diag([POS_VAR_MAX * 1.01, 1.0, 0.001]),
  'nan': np.diag([np.nan, 1.0, 0.001]),
  'inf': np.diag([np.inf, 1.0, 0.001]),
}


@pytest.mark.parametrize('name', sorted(INVALID))
def test_an_invalid_covariance_is_not_evidence_of_an_empty_zone_python(name):
  assert py_p_overlap(RECT_IN_ZONE, INVALID[name]) == 1.0
  assert py_p_overlap(None, None, p2=INVALID[name][:2, :2]) == 1.0          # a point track with an invalid covariance
  far = list(RECT_IN_ZONE)
  far[0] = -40.0
  assert py_p_overlap(far, INVALID[name]) == 0.0                           # centre beyond the 8 m reach of the zone: unchanged


@needs_native
@pytest.mark.parametrize('name', sorted(INVALID))
def test_an_invalid_covariance_is_not_evidence_of_an_empty_zone_native(name):
  assert native_p_overlap(RECT_IN_ZONE, INVALID[name]) == 1.0
  assert native_p_overlap(None, None, p2=INVALID[name][:2, :2]) == 1.0
  far = list(RECT_IN_ZONE)
  far[0] = -40.0
  assert native_p_overlap(far, INVALID[name]) == 0.0


@needs_native
def test_valid_covariances_are_sampled_as_before_in_both_cores():
  for P in (np.diag([0.1, 0.1, 0.01]), np.diag([4.0, 4.0, 0.05]), np.diag([30.0, 30.0, 0.5]), np.diag([POS_VAR_MAX, POS_VAR_MAX, 1.0])):
    a, b = py_p_overlap(RECT_IN_ZONE, P), native_p_overlap(RECT_IN_ZONE, P)
    assert a == b and 0.0 <= a <= 1.0, (P.diagonal(), a, b)
  assert py_p_overlap(RECT_IN_ZONE, np.diag([0.1, 0.1, 0.01])) == 1.0       # a confident car in the zone is 1.0
  assert not math.isclose(py_p_overlap(RECT_IN_ZONE, np.diag([POS_VAR_MAX, POS_VAR_MAX, 1.0])), 1.0)     # a valid but vague one is sampled
