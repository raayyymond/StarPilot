"""One car seen by both pods (package S5 of docs/POD_TRACKER_LATENCY_ONE_STATE.md 7.6), scene test T-X1 and the cross-pod residual.

The follower drives in the own lane 9 m behind the rear axle; the rear cameras of the left (`L1`) and the right pod (`R1`, camera group 1) both see it
(wide lens: the 45 degree overlap straight behind), their frames interleaved at an arbitrary phase.  Both cores.
  (a) exactly one track on the car in every cycle once confirmed, `seen_by` holding cameras of both pods;
  (b) with a 0.5 degree pitch error in one pod's calibration: still exactly one track, position error not larger than with the one pod alone, speed
      noise not larger than 1.5 times it  [if this is red, S5 items 1-2 (the cross-pod tolerance) are built; see the printed numbers];
  (c) with one pod removed the track continues with the other: same id, no second track;
  (d) the two arrival orders of the two frames of a cycle give the same discrete outputs and floats within the invariance tolerances.
Cross-pod residual: the innovation of a measurement of one pod on a track last updated by the other pod, per range bin, counted in the health
statistics `xpod_n_<bin>` and `xpod_r_<bin>` (sum of the component along the line of sight), bins [0,5) [5,10) [10,15) [15,25) [25,inf) m; both cores equal;
a camera placed 0.5 m off along x shows as a mean of tenths of a metre, no error as a mean near zero.  A PITCH error of one pod does NOT show in this
statistic in this scene: the point state takes its plane from the pod's gravity vector, so only the rectangle state (extrinsics + keypoints) is displaced
by it (the track position of the right pod alone moves 0.12 m at 0.5 degree, 2.6 m at 2 degrees, while the point innovations stay at the centimetre
level).  A monitor of pitch differences has to read the rectangle-centre innovation: noted for S6.
"""
import math
from dataclasses import replace

import numpy as np
import pytest

from openpilot.starpilot.sidepod.tests import test_track_scene as S
from openpilot.starpilot.sidepod.tests.test_track_comp import CORES
from openpilot.starpilot.sidepod.tests.test_track_invariance import TOL
from openpilot.starpilot.sidepod.track import Measurements, PodTracker, TrackerConfig

try:
  from openpilot.starpilot.sidepod.track import native as N
  N.lib()
except ImportError:
  N = None

K_WIDE = np.array([[320.0, 0.0, 640.0], [0.0, 320.0, 360.0], [0.0, 0.0, 1.0]])      # about 125 degrees across: the rear fisheyes' overlap behind
NAMES = ('L1', 'R1')
GAP = -9.0
N_CYC = 45
CONFIRMED_FROM = 12


def calibs(err_deg=0.0, err_cam='R1', dx=0.0):
  """-> (true, given): the true mounting, and what the core is told (one camera turned by err_deg about the pitch axis and / or placed dx metres off
  along the vehicle x axis)."""
  true = {}
  for n in S.CAM_NAMES:
    c = S.make_calib(n)
    true[n] = replace(c, K=K_WIDE.copy(), group=1 if n[0] == 'R' else 0)
  given = dict(true)
  if err_deg:
    given[err_cam] = S.moved(true[err_cam], 'pitch', err_deg)
  if dx:
    T = given[err_cam].T_cam_to_vehicle.copy()
    T[0, 3] += dx
    given[err_cam] = replace(given[err_cam], T_cam_to_vehicle=T)
  return true, given


def core_of(kind, given, names=NAMES):
  cal = [given[n] for n in names]
  return PodTracker(TrackerConfig(), cal) if kind == 'python' else N.NativePodTracker(TrackerConfig(), cal)


def run(kind, err_deg=0.0, names=NAMES, order=(0, 1), drop_from=None, phase=(0.013, 0.047), dx=0.0):
  """-> (outputs, truth x of the follower).  `names`: the cameras the core knows and is fed; `order`: the order the two frames of a cycle are given;
  `drop_from`: from this cycle the right pod is removed (frames stop and the camera is removed from the core)."""
  true, given = calibs(err_deg, dx=dx)
  core = core_of(kind, given, names)
  car = [S.Car(0.0, 0.0, 0.0, GAP)]
  outs = []
  for k in range(N_CYC):
    if drop_from is not None and k == drop_from:
      core.remove_camera('R1')
    t = (k + 1) * S.DT
    ph = {'L1': phase[0], 'R1': phase[1]}
    frames = {f.cam: f for f in S.render(car, true, lambda j: t - ph.get(S.CAM_NAMES[j], 0.0), t) if f.cam in names}
    live = [n for n in names if not (drop_from is not None and k >= drop_from and n == 'R1')]
    seq = [frames[n] for n in (NAMES if order == (0, 1) else NAMES[::-1]) if n in live]
    outs.append(core.step(t, Measurements(seq, None, {}), S.ego_samples(k)))
  return outs


def near(out, k):
  """tracks on the follower: within 3 m longitudinally and 2 m laterally of the truth."""
  return [t for t in out.tracks if abs(t.x - GAP) < 3.0 and abs(t.y) < 2.0]


def test_the_follower_is_seen_by_both_rear_cameras_at_every_cycle():
  true, _ = calibs()
  car = [S.Car(0.0, 0.0, 0.0, GAP)]
  for k in range(N_CYC):
    t = (k + 1) * S.DT
    seen = {f.cam for f in S.render(car, true, lambda j: t, t) if f.detections}
    assert seen == {'L1', 'R1'}, (k, seen)


@pytest.mark.parametrize('kind', CORES)
def test_a_one_confirmed_track_seen_by_both_pods(kind):
  outs = run(kind)
  for k in range(CONFIRMED_FROM, N_CYC):
    tr = near(outs[k], k)
    assert len(tr) == 1 and tr[0].state == 'confirmed', (k, [(t.id, t.state) for t in outs[k].tracks])
    assert {'L1', 'R1'} <= set(tr[0].seen_by), (k, tr[0].seen_by)
    assert len(outs[k].tracks) == 1


def stats_of(outs, k0=CONFIRMED_FROM):
  tr = [near(o, 0)[0] for o in outs[k0:]]
  err = [math.hypot(t.x - GAP, t.y) for t in tr]
  spd = [t.speed for t in tr]
  return float(np.mean(err)), float(np.std(spd))


@pytest.mark.parametrize('kind', CORES)
def test_b_a_half_degree_pitch_error_in_one_pod(kind):
  both_ok = run(kind)
  solo = run(kind, names=('L1',))
  off = run(kind, err_deg=0.5)
  for k in range(CONFIRMED_FROM, N_CYC):
    assert len(near(off[k], k)) == 1 and len(off[k].tracks) == 1, (k, [(t.id, t.x, t.y) for t in off[k].tracks])
  e_solo, s_solo = stats_of(solo)
  e_off, s_off = stats_of(off)
  e_ok, s_ok = stats_of(both_ok)
  print(f'[T-X1 b, {kind}] position error m / speed std m/s: one pod alone {e_solo:.3f} / {s_solo:.3f}; both pods exact {e_ok:.3f} / {s_ok:.3f}; '
        f'both pods, 0.5 degree error in R1 {e_off:.3f} / {s_off:.3f}')
  assert e_off <= e_solo + 1e-9 and s_off <= 1.5 * s_solo + 1e-9


@pytest.mark.parametrize('kind', CORES)
def test_c_one_pod_removed_the_track_continues(kind):
  outs = run(kind, drop_from=25)
  ids = {near(o, k)[0].id for k, o in enumerate(outs) if k >= CONFIRMED_FROM}
  assert len(ids) == 1
  for k in range(CONFIRMED_FROM, N_CYC):
    assert len(near(outs[k], k)) == 1 and len(outs[k].tracks) == 1, (k, [(t.id, t.state) for t in outs[k].tracks])
  assert set(near(outs[N_CYC - 1], 0)[0].seen_by) == {'L1'}


@pytest.mark.parametrize('kind', CORES)
def test_d_the_arrival_order_of_the_two_frames_does_not_matter(kind):
  a, b = run(kind, order=(0, 1)), run(kind, order=(1, 0))
  for k in range(CONFIRMED_FROM, N_CYC):
    ta, tb = near(a[k], k)[0], near(b[k], k)[0]
    assert (ta.id, ta.state, ta.cls, set(ta.seen_by)) == (tb.id, tb.state, tb.cls, set(tb.seen_by)), k
    assert math.hypot(ta.x - tb.x, ta.y - tb.y) <= TOL['pos'] * 40 and abs(ta.speed - tb.speed) <= TOL['speed'] * 40, (k, ta.x, tb.x)


# ---------------------------------------------------------------------------------------------- the cross-pod residual
def xpod(outs):
  s = outs[-1].health.stats
  n = np.array([s.get(f'xpod_n_{b}', 0.0) for b in range(5)])
  r = np.array([s.get(f'xpod_r_{b}', 0.0) for b in range(5)])
  return n, r


@pytest.mark.parametrize('kind', CORES)
def test_the_residual_is_counted_per_range_bin_and_shows_the_calibration_difference(kind):
  n0, r0 = xpod(run(kind))
  n1, r1 = xpod(run(kind, dx=0.5))
  assert n0.sum() > 10 and n1.sum() > 10 and n0[1] == n0.sum() and n1[1] == n1.sum()                   # the follower is 9 m behind the origin: bin 1, [5,10) m
  m0, m1 = abs(r0.sum() / n0.sum()), abs(r1.sum() / n1.sum())
  print(f'[cross-pod residual, {kind}] mean |radial innovation| m: exact {m0:.3f} ({int(n0.sum())} updates), camera 0.5 m off in x {m1:.3f} ({int(n1.sum())})')
  assert m1 > 5 * m0 and m1 > 0.1


@pytest.mark.skipif(N is None, reason='libpodtrack.so not built')
def test_the_two_cores_count_the_same_residual():
  for err in (0.0, 0.5):
    (np_, rp), (nn, rn) = xpod(run('python', dx=err)), xpod(run('native', dx=err))
    assert np.array_equal(np_, nn) and np.allclose(rp, rn, rtol=1e-6, atol=1e-6), (err, np_, nn, rp, rn)


@pytest.mark.parametrize('kind', CORES)
def test_one_pod_alone_counts_nothing(kind):
  n, r = xpod(run(kind, names=('L1',)))
  assert n.sum() == 0 and r.sum() == 0
