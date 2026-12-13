"""Live reconfiguration of the tracker core (POD_TRACKER_HANDOVER.md): `set_camera` / `remove_camera`, REFINE and RESEAT, on the Python core
and (when libpodtrack.so is built with ABI 2) the native core.  Acceptance tests A1-A12 that concern the cores, on the synthetic drive of
test_track_scene.py (two pods, cars in and crossing the zones, detections rendered with the TRUE mounting); the daemon-level parts of
A3-A6, A9-A11 (`unknown` for an untrusted pod, `calibJumpUnannounced`, `calibRejected`, publish cadence, replay of the daemon log) belong to
podtrackd and are not tested here.  Parity of the two cores through update sequences (P1-P7, A12): test_track_native_reconfig.py.
"""
import dataclasses
import functools
import time

import numpy as np
import pytest

from openpilot.starpilot.sidepod.tests import test_track_scene as S
from openpilot.starpilot.sidepod.tests.native_golden import gen_reconfig_goldens as G
from openpilot.starpilot.sidepod.track import MAX_CAMERAS, CameraSlotsFull, Measurements, PodTracker, TrackerConfig
from openpilot.starpilot.sidepod.track.types import CameraCalib

try:
  from openpilot.starpilot.sidepod.track import native as N
  N.lib()
  NATIVE = hasattr(N.NativePodTracker, 'set_camera')
except ImportError:
  N, NATIVE = None, False

CORES = ['python', pytest.param('native', marks=pytest.mark.skipif(not NATIVE, reason='libpodtrack.so (ABI 2) not built'))]
# step time budget of an update step over the p99 of plain steps (POD_TRACKER_HANDOVER.md 7, A8)
BUDGET_MS = {'python': 5.0, 'native': 1.0}


@pytest.fixture(params=CORES)
def core(request):
  return request.param


def factory(which):
  return PodTracker if which == 'python' else N.NativePodTracker


def named(name):
  return dataclasses.replace(S.make_calib('L0'), name=name)


def truth():
  return {n: S.make_calib(n) for n in S.CAM_NAMES}


def drive(which, true=None, initial=None, duration=30.0, names=S.CAM_NAMES, cars=None):
  return S.Drive(lambda c, cal: factory(which)(c, cal), true or truth(), initial, duration, cars, names=names)


def snaps(outs):
  return [G.snapshot(o, S.CAM_NAMES) for o in outs]


def assert_identical(a, b, cats=tuple(G.BOUNDS), what=''):
  """two output lists: every category of every cycle equal bit for bit (NaN equal)."""
  assert len(a) == len(b)
  for k, (sa, sb) in enumerate(zip(snaps(a), snaps(b), strict=True)):
    for c in cats:
      assert np.array_equal(sa[c][0], sb[c][0]), (what, 'cycle', k, c, 'discrete')
      assert np.array_equal(sa[c][1], sb[c][1], equal_nan=True), (what, 'cycle', k, c, 'floats')


def right_side(out, ids=True):
  """everything the right zone and the tracks on the right say: (discrete values, state floats, covariance floats)."""
  tr = [t for t in out.tracks if t.y < 0]
  z = out.zones['right']
  disc = ([(t.id if ids else 0, t.state, t.age, t.hits, t.miss, t.n_meas) for t in tr], z.state, z.raw_on, z.unknown_reason, z.lane_occupied,
          tuple(z.occupying_ids) if ids else ())
  state = np.array([z.p_occupied] + [v for t in tr for v in (t.p_exist, t.x, t.y, t.heading, t.length, t.width, t.speed, *t.point)])
  cov = np.array([v for t in tr for v in (*t.cov.ravel(), *t.point_cov.ravel())])
  return disc, state, cov


def same_right(a, b, tol=0.0, tol_cov=None):
  """right sides equal: discrete values exactly, floats bit for bit (tol = 0) or within tol (state) / tol_cov (covariances), relative to
  max(|a|, 1).  -> (worst state deviation, worst covariance deviation)."""
  assert a[0] == b[0], (a[0], b[0])
  worst = []
  for fa, fb, t in ((a[1], b[1], tol), (a[2], b[2], tol if tol_cov is None else tol_cov)):
    assert fa.shape == fb.shape
    worst.append(float((np.abs(fa - fb) / np.maximum(np.abs(fa), 1.0)).max(initial=0.0)))
    assert worst[-1] <= t, worst
  return tuple(worst)


def ids_of(out, sign=0):
  return {t.id for t in out.tracks if sign == 0 or t.y * sign > 0}


def zone_states(outs, side):
  return [o.zones[side].state for o in outs]


def check_publish(outs, n_expected, frames_per_cycle=None):
  """A7: one output per cycle, none missing, time and cycle counter advance by exactly one cycle."""
  assert len(outs) == n_expected
  for k, o in enumerate(outs):
    assert o.health.cycle == k + 1
    assert abs(o.t - (k + 1) * S.DT) < 1e-9
    if frames_per_cycle is not None:
      assert o.health.n_frames == frames_per_cycle[k]


# ============================================================================================ creation, slots, errors
def test_zero_cameras_then_add(core):
  tr = factory(core)(TrackerConfig(), [])
  assert tr.slots == {}
  d = S.Drive(lambda c, cal: tr, truth(), names=())             # frames of unknown cameras are refused, the tracker runs
  d.blocked = set()
  d.run(5)
  assert all(o.health.n_frames == 0 and not o.tracks for o in d.outs)
  assert [tr.set_camera(S.make_calib(n), 'reseat') for n in S.CAM_NAMES] == [0, 1, 2, 3]
  d.run(60)
  assert d.outs[-1].health.n_frames == 4 and d.outs[-1].tracks
  assert d.outs[-1].health.calib_seq == 4 and d.outs[-1].health.reseat_retired == 0


def test_slots_are_stable_and_reused(core):
  tr = factory(core)(TrackerConfig(), [S.make_calib('L0'), S.make_calib('L1')])
  assert tr.slots == {'L0': 0, 'L1': 1}
  assert tr.set_camera(S.make_calib('R0')) == 2                    # unknown name: added (mode ignored)
  assert tr.set_camera(S.moved(S.make_calib('L1'), 'pitch', 0.1), 'refine') == 1
  assert tr.set_camera(S.moved(S.make_calib('L1'), 'pitch', 0.1), 'reseat') == 1
  tr.remove_camera('L0')
  assert tr.slots == {'L1': 1, 'R0': 2}
  assert tr.set_camera(S.make_calib('R1'), 'refine') == 0           # the freed slot is reused
  assert tr.slots == {'L1': 1, 'R0': 2, 'R1': 0}
  for i in range(3, MAX_CAMERAS):
    assert tr.set_camera(named(f'X{i}')) == i
  assert len(tr.slots) == MAX_CAMERAS
  with pytest.raises(CameraSlotsFull):                              # PT_ERR_FULL; a ValueError as every refusal
    tr.set_camera(named('X9'))
  assert isinstance(CameraSlotsFull('x'), ValueError) and len(tr.slots) == MAX_CAMERAS and 'X9' not in tr.slots
  assert tr.set_camera(S.make_calib('R0'), 'refine') == 2           # replacing still works when full
  tr.remove_camera('X5')
  assert tr.set_camera(named('X9')) == 5


def bad_calls(tr):
  """every refusal of set_camera / remove_camera (A10): each must raise ValueError and change nothing."""
  good = S.make_calib('L0')
  R = good.T_cam_to_vehicle.copy()
  R[:, :3] *= 1.001
  nan_k = good.K.copy()
  nan_k[0, 0] = np.nan
  other_k = good.K.copy()
  other_k[0, 0] += 1.0
  skew = good.T_cam_to_vehicle.copy()
  skew[0, :3] = skew[1, :3]
  calls = [lambda: tr.set_camera(None), lambda: tr.set_camera(good, 'wrong'), lambda: tr.set_camera(good, None),
           lambda: tr.set_camera(CameraCalib('L0', good.K, R, 1280, 720)),
           lambda: tr.set_camera(CameraCalib('L0', good.K, skew, 1280, 720)),
           lambda: tr.set_camera(CameraCalib('L0', nan_k, good.T_cam_to_vehicle, 1280, 720)),
           lambda: tr.set_camera(CameraCalib('L0', good.K, good.T_cam_to_vehicle, 1280, 720, plane_h=float('inf'))),
           lambda: tr.set_camera(CameraCalib('L0', good.K, good.T_cam_to_vehicle, 1280, 720, ego_mask_row=float('nan'))),
           lambda: tr.set_camera(CameraCalib('L0', good.K, good.T_cam_to_vehicle, 1280, 720, trusted_range_m=float('nan'))),
           lambda: tr.set_camera(CameraCalib('L0', good.K, good.T_cam_to_vehicle, 0, 720), 'reseat'),
           lambda: tr.set_camera(CameraCalib('L0', good.K, good.T_cam_to_vehicle, 1280, -1), 'reseat'),
           lambda: tr.set_camera(CameraCalib('L0', other_k, good.T_cam_to_vehicle, 1280, 720), 'refine'),     # REFINE must not change K
           lambda: tr.set_camera(CameraCalib('L0', good.K, good.T_cam_to_vehicle, 640, 360), 'refine'),       # ... or the image size
           lambda: tr.set_camera(CameraCalib('', good.K, good.T_cam_to_vehicle, 1280, 720)),
           lambda: tr.set_camera(CameraCalib('n' * 32, good.K, good.T_cam_to_vehicle, 1280, 720)),
           lambda: tr.remove_camera('nobody'), lambda: tr.remove_camera('')]
  for c in calls:
    with pytest.raises(ValueError):
      c()


def test_errors_leave_the_tracker_unchanged(core):
  """A10 at the core: refused calls (bad rotation, REFINE with another K, ...) change nothing, the outputs equal a run without them."""
  a = drive(core)
  a.run(150)
  b = drive(core)
  for k in (30, 70, 110):
    b.events[k] = lambda d: bad_calls(d.core)
  b.run(150)
  assert_identical(a.outs, b.outs, what='refused calls')
  assert b.outs[-1].health.calib_seq == 0 and b.core.slots == a.core.slots
  # a refusal in the middle of a successful update sequence does not disturb it either
  c = drive(core)
  c.events[60] = lambda d: [d.core.set_camera(S.moved(S.make_calib(n), 'yaw', 0.05), 'refine') for n in S.CAM_NAMES]
  c.run(100)
  e = drive(core)
  e.events[60] = lambda d: (bad_calls(d.core), [d.core.set_camera(S.moved(S.make_calib(n), 'yaw', 0.05), 'refine') for n in S.CAM_NAMES])
  e.run(100)
  assert_identical(c.outs, e.outs, what='refused calls between updates')
  assert e.outs[-1].health.calib_seq == 4


def test_trusted_range_is_stored_and_inert(core):
  """P7 at the core: a REFINE that only sets trusted_range_m changes no output (the zone rule that uses it is not in the core yet)."""
  a = drive(core)
  a.run(120)
  b = drive(core)
  b.events[50] = lambda d: [d.core.set_camera(S.make_calib(n, trusted=12.0), 'refine') for n in S.CAM_NAMES]
  b.run(120)
  assert_identical(a.outs, b.outs, cats=('trk', 'alive', 'zone', 'lane', 'stats'), what='trusted_range_m')
  assert b.core.cams['L0'].trusted_range_m == 12.0 and not a.core.cams['L0'].trusted_range_m
  


def test_health_counters_and_reset(core):
  d = drive(core)
  d.run(70)
  tr = d.core
  tr.set_camera(S.moved(S.make_calib('L0'), 'pitch', 0.05), 'refine')
  assert d.core.step(7.1, Measurements([], None, {}), S.ego_samples(70)).health.calib_seq == 1
  tr.set_camera(S.make_calib('L1'), 'reseat')
  tr.remove_camera('R1')
  o = tr.step(7.2, Measurements([], None, {}), S.ego_samples(71))
  assert o.health.calib_seq == 3 and o.health.reseat_retired >= 1
  retired = o.health.reseat_retired
  tr.reset()                                                        # state cleared, the cameras and the counters are kept
  assert sorted(tr.slots) == ['L0', 'L1', 'R0']
  o = tr.step(7.3, Measurements([], None, {}), S.ego_samples(72))
  assert o.health.calib_seq == 3 and o.health.reseat_retired == retired and not o.tracks and o.health.cycle == 1


# ============================================================================================ rules of section 1 (Python core internals)
def test_refine_keeps_everything_and_rebases_the_plane():
  d = drive('python')
  d.run(60)
  tr = d.core
  tracks_before = list(tr.tracker.tracks)
  boxes_before = [dict(t.boxes) for t in tracks_before]
  n_deleted = len(tr.tracker.deleted)
  est = tr.pe['L0']
  n0, h0 = est.normal(), est.height()
  P, t_, nobs, om_imu = est.P.copy(), est.t, est.n_obs, est.omega_imu.copy()
  gh, lf = len(tr.ghist['L0']), tr.last_frame['L0']
  assert est.w[0] != 0.0 or est.w[1] != 0.0 or est.n_obs > 0            # a filter that has learned something
  new = S.moved(S.make_calib('L0'), 'pitch', 1.0)
  tr.set_camera(new, 'refine')
  assert tr.tracker.tracks == tracks_before and all(a is b for a, b in zip(tr.tracker.tracks, tracks_before, strict=True))
  assert [dict(t.boxes) for t in tr.tracker.tracks] == boxes_before and len(tr.tracker.deleted) == n_deleted
  assert np.array_equal(est.P, P) and est.t == t_ and est.n_obs == nobs and np.array_equal(est.omega_imu, om_imu)
  assert len(tr.ghist['L0']) == gh and tr.last_frame['L0'] is lf
  assert np.array_equal(est.n0, new.plane_n) and est.h == new.plane_h              # the nominal plane is the new one ...
  assert np.arccos(np.clip(est.normal() @ n0, -1, 1)) < 1e-4 and abs(est.height() - h0) < 1e-9     # ... the estimated plane did not move
  assert np.isclose(np.linalg.norm(est.rt), 1) and abs(est.rt @ new.plane_n) < 1e-12
  assert tr.cams['L0'] is not new and np.array_equal(tr.cams['L0'].K, new.K) and tr.slots['L0'] == 0


def test_refine_without_a_plane_filter_only_replaces_the_calibration():
  tr = PodTracker(TrackerConfig(), [S.make_calib('L0')])
  tr.set_camera(S.moved(S.make_calib('L0'), 'yaw', 0.5), 'refine')
  assert 'L0' not in tr.pe and tr.calib_seq == 1


def test_reseat_rules():
  d = drive('python')
  d.run(80)                                                          # car 1 was handed over from L0 to L1, car 3 is seen by L0
  tr = d.core
  trk = tr.tracker
  src = {t.id: t.kf.src for t in trk.tracks}
  assert 'L0' in src.values() or 'L1' in src.values()
  from_l0 = {i for i, s in src.items() if s == 'L0'}
  others = [t for t in trk.tracks if t.kf.src != 'L0']
  assert from_l0 and any('L0' in t.boxes for t in others), 'scene must have tracks of both kinds at the update'
  next_id = trk._next_id
  other_state = {t.id: (t.kf.x.copy(), t.kf.P.copy(), t.state, t.hits, t.p, t.age) for t in others}
  lm_y, ego_t = {k: v.copy() for k, v in tr.lm.y.items()}, tr.ego.t.copy()
  tr.set_camera(S.moved(S.make_calib('L0'), 'pitch', 5.0), 'reseat')
  assert {t.id for t in trk.tracks} == {t.id for t in others} and tr.reseat_retired == len(from_l0)
  assert [r for _i, _t, r, *_ in trk.deleted if r == 'reseat'] == ['reseat'] * len(from_l0)
  assert all('L0' not in t.boxes for t in trk.tracks)
  for t in trk.tracks:
    x, P, st, hits, p, age = other_state[t.id]
    assert np.array_equal(t.kf.x, x) and np.array_equal(t.kf.P, P) and (t.state, t.hits, t.p, t.age) == (st, hits, p, age)
  assert 'L0' not in tr.pe and 'L0' not in tr.ghist and 'L0' not in tr.last_frame
  assert tr.slots['L0'] == 0 and trk._next_id == next_id                # same slot, the id counter never goes back
  assert all(np.array_equal(tr.lm.y[k], lm_y[k]) for k in lm_y) and np.array_equal(tr.ego.t, ego_t)
  assert {'L1', 'R0', 'R1'} <= set(tr.pe)                              # the other cameras are untouched
  d.run(40)
  keep_ids = {x.id for x in others}
  assert min(t.id for o in d.outs[80:] for t in o.tracks if t.id not in keep_ids) >= next_id
  assert not any(t.id in from_l0 for o in d.outs[80:] for t in o.tracks)


def test_remove_camera_applies_the_reseat_rules_and_frees_the_slot():
  d = drive('python')
  d.run(50)
  tr = d.core
  n_src = sum(t.kf.src == 'L0' for t in tr.tracker.tracks)
  tr.remove_camera('L0')
  assert 'L0' not in tr.cams and 'L0' not in tr.slots and 'L0' not in tr.pe and 'L0' not in tr.last_frame
  assert tr.reseat_retired == n_src and all(t.kf.src != 'L0' for t in tr.tracker.tracks)
  d.blocked.add('L0')
  d.run(10)
  assert d.outs[-1].health.n_frames == 3 and 'L0' not in d.outs[-1].health.camera_age_s


# ============================================================================================ acceptance tests
@functools.lru_cache(maxsize=None)
def a1_runs(core, mix):
  """a calibration 0.25 deg off in each rotation axis of `mix` and 2.5 cm off (or only yaw 0.5 deg and 5 cm for 'yaw+pos') is refined by
  0.05 deg / 5 mm every 5 s (20 updates of all four cameras, last one at 97.5 s) to the true mounting; the reference has the true mounting
  from the start.  -> (reference outputs, refined run outputs, total angle, total position change, pitch / roll part of the angle)."""
  tru = truth()
  kinds = ('yaw', 'pitch', 'roll', 'pos') if mix == 'all' else ('yaw', 'pos')
  amount = {'yaw': 0.25 if mix == 'all' else 0.5, 'pitch': 0.25, 'roll': 0.25}
  init = {}
  for n in S.CAM_NAMES:
    c = tru[n]
    for kind in kinds[:-1]:
      c = S.moved(c, kind, amount[kind])
    init[n] = S.moved(c, 'pos', 0.025 if mix == 'all' else 0.05)
  theta = max(S.rot_angle(init[n], tru[n]) for n in S.CAM_NAMES)
  theta_pr = float(np.sqrt(sum(np.radians(amount[k]) ** 2 for k in kinds[:-1] if k != "yaw")))
  ref = drive(core, tru, duration=100)
  ref.run(1000)
  run = drive(core, tru, init, duration=100)
  for u in range(20):
    def update(d, u=u):
      kind = kinds[u % len(kinds)]
      step = 0.005 if mix == 'all' else 0.01
      for n in S.CAM_NAMES:
        d.core.set_camera(S.moved(d.core.cams[n], kind, -(step if kind == 'pos' else 0.05)), 'refine')
    run.events[50 * u + 25] = update
  run.run(1000)
  return ref.outs, run.outs, theta, 0.025 if mix == 'all' else 0.05, theta_pr


def a1_checks(core, mix, bound):
  """ids identical to the reference in every cycle, zones identical up to a transition shifted by one cycle, no `unknown`, nothing missed;
  every track within bound(r, theta, dpos, theta_pr) of the reference.  -> worst excess over the bound."""
  ref, run, theta, dpos, theta_pr = a1_runs(core, mix)
  check_publish(run, 1000)
  assert run[-1].health.calib_seq == 80
  worst = -1e9
  for k, (a, b) in enumerate(zip(ref, run, strict=True)):
    assert [t.id for t in a.tracks] == [t.id for t in b.tracks], k
    ta = {t.id: t for t in a.tracks}
    for t in b.tracks:
      r = float(np.hypot(t.x, t.y))
      worst = max(worst, float(np.hypot(t.x - ta[t.id].x, t.y - ta[t.id].y)) - bound(r, theta, dpos, theta_pr))
  for side in ('left', 'right'):
    za, zb = zone_states(ref, side), zone_states(run, side)
    for k in range(1, 999):
      if za[k] != zb[k]:
        assert za[k - 1] != za[k] or za[k] != za[k + 1] or zb[k - 1] != zb[k] or zb[k] != zb[k + 1], (side, k)
    assert 'unknown' not in zb[6:], side
  print(f'A1 {core} {mix}: worst position error beyond the bound {worst:.4f} m (angle {theta:.4f} rad, position {dpos} m)')
  return worst


def spec_bound(r, theta, dpos, _theta_pr):
  return r * theta + dpos + 0.05                      # POD_TRACKER_HANDOVER.md 7, A1


def test_A1_refinement_every_5_s_for_100_s_yaw_and_position(core):
  """A1 as specified, for refinements of yaw and position: position within r * angle + position change + 0.05 m of the reference."""
  assert a1_checks(core, 'yaw+pos', spec_bound) <= 0.0


def test_A1_refinement_every_5_s_for_100_s_all_axes(core):
  """A1 with pitch and roll in the mix (P1 alternates all four): ids, zones, no `unknown`, nothing missed as specified; the position bound
  needs the range amplification of a pitch / roll error (a 30 deg down-tilted camera 0.9 m high: dr = r^2 / h * dangle)."""
  assert a1_checks(core, 'all', lambda r, th, dp, pr: r * th + dp + 0.05 + r * r / 0.9 * pr) <= 0.0


@pytest.mark.xfail(strict=True, reason='FINDING: A1 bounds the position error by r * total angle + position change + 0.05 m.  With pitch / roll in the '
                   'miscalibration the range error is r^2 / h * angle (0.25 deg at 14 m: 0.25 m measured against 0.18 m allowed): the bound holds '
                   'for yaw and position only.')
def test_A1_position_bound_as_specified_with_pitch_and_roll(core):
  assert a1_checks(core, 'all', spec_bound) <= 0.0


@pytest.mark.parametrize('axis', ['yaw', 'pitch', 'roll'])
def test_A2_one_degree_refine_with_cars_in_the_zone(core, axis):
  tru = truth()
  init = {n: S.moved(tru[n], axis, 1.0) for n in S.CAM_NAMES}
  theta = 1.0 * np.pi / 180
  ref = drive(core, tru)
  ref.run(110)
  noupd = drive(core, tru, init)
  noupd.run(110)
  run = drive(core, tru, init)
  run.events[60] = lambda d: [d.core.set_camera(tru[n], 'refine') for n in S.CAM_NAMES]
  run.run(110)
  check_publish(run.outs, 110)
  assert any(o.zones['left'].state == 'occupied' for o in run.outs[55:70]), 'a car must be in the left zone at the update'
  for k in range(6, 110):
    assert all(run.outs[k].zones[s].state != 'unknown' for s in ('left', 'right'))
  # (a) a track is not lost or started by the update; (b) no new id within 1 s that the reference lacks
  before, after = ids_of(run.outs[59]), ids_of(run.outs[60])
  assert before - after <= ids_of(noupd.outs[59]) - ids_of(noupd.outs[60]), 'a track was lost by the update'
  for k in range(60, 71):
    assert ids_of(run.outs[k]) - before <= ids_of(ref.outs[k]), ('new id the reference lacks', k)
  # (c) the step of every track in the update cycle against the same cycle without the update
  worst = 0.0
  na = {t.id: t for t in noupd.outs[60].tracks}
  assert na
  for t in run.outs[60].tracks:
    r = np.hypot(t.x, t.y)
    step = np.hypot(t.x - na[t.id].x, t.y - na[t.id].y)
    worst = max(worst, step)
    assert step <= r * theta + 0.02, (axis, t.id, step, r * theta + 0.02)
  # (d) no zone transition that the reference lacks (window of the update)
  for side in ('left', 'right'):
    zr, zu = zone_states(ref.outs, side), zone_states(run.outs, side)
    for k in range(60, 100):
      if zu[k] != zu[k - 1]:
        assert any(zr[j] != zr[j - 1] for j in (k - 1, k, k + 1)), (axis, side, k)
  print(f'A2 {core} {axis}: worst track step in the update cycle {worst:.4f} m')


def mount_event(d, names, deg=5.0):
  """the pod's mounting changes physically (the scene) and is re-proved (RESEAT); its frames are not fed meanwhile."""
  for n in names:
    new = S.moved(d.true[n], 'pitch', deg)
    d.true[n] = new
    d.core.set_camera(new, 'reseat')


def test_A3_reseat_of_the_left_pod_leaves_the_right_side_bit_identical(core):
  ref = drive(core)
  run = drive(core)
  for d in (ref, run):
    d.events[100] = lambda d_: (d_.blocked.update(('L0', 'L1')), d_.unknown.update(left='recalibrating'))
    d.events[130] = lambda d_: (d_.blocked.difference_update(('L0', 'L1')), d_.unknown.clear())
  old = {}
  run.events[100] = lambda d_: (old.update(ids=ids_of(d_.outs[-1], +1)), d_.blocked.update(('L0', 'L1')),
                                d_.unknown.update(left='recalibrating'), mount_event(d_, ('L0', 'L1')))
  ref.run(200)
  run.run(200)
  check_publish(run.outs, 200)
  assert old['ids'], 'left tracks must exist at the event'
  # right side: values bit-identical in every cycle, ids identical until the first track is created after the pod is back
  for k in range(200):
    same_right(right_side(ref.outs[k], ids=False), right_side(run.outs[k], ids=False))
    if k < 130:
      same_right(right_side(ref.outs[k]), right_side(run.outs[k]))
  # left side: the tracks of the pod are gone at once, never come back; later ids are larger than every old one
  max_old = max(max(ids_of(o)) for o in run.outs[:100] if o.tracks)
  for o in run.outs[100:]:
    assert not (ids_of(o) & old['ids'])
    assert all(t.id > max_old for t in o.tracks if t.y > 0)
  assert not [t for t in run.outs[100].tracks if t.y > 0]
  assert run.outs[100].health.reseat_retired >= len(old['ids'])
  # what the daemon says is unknown stays unknown: the core passes the reason through and never says free / occupied meanwhile
  assert all(o.zones['left'].state == 'unknown' and o.zones['left'].unknown_reason == 'recalibrating' for o in run.outs[100:130])
  assert any(t.y > 0 for o in run.outs[130:] for t in o.tracks), 'the left side tracks again after the pod is back'


def a5_runs(core):
  right_only = drive(core, names=('R0', 'R1'))
  right_only.run(200)
  conn = drive(core, names=('R0', 'R1'))
  conn.events[80] = lambda d: (d.blocked.difference_update(('L0', 'L1')), [d.core.set_camera(S.make_calib(n)) for n in ('L0', 'L1')])
  conn.run(200)
  disc = drive(core)
  disc.events[110] = lambda d: (d.blocked.update(('L0', 'L1')), [d.core.remove_camera(n) for n in ('L0', 'L1')], d.unknown.update(left='disconnected'))
  disc.run(200)
  return right_only, conn, disc


def test_A5_pod_connects_and_disconnects(core):
  """a pod joins / leaves: the other side keeps every discrete value (zone, track states and counters) and its state estimate to 5e-2 (measured worst 2.1 %),
  its covariances within a factor of 2 (growth of coasting tracks; measured below); the leaving pod's tracks are retired at once; no error, nothing missed.  (Bit-identity to a
  one-pod run is NOT reachable: see test_A5_other_side_bit_identical.)"""
  right_only, conn, disc = a5_runs(core)
  for name, run in (('connect', conn), ('disconnect', disc)):
    check_publish(run.outs, 200)
    worst = np.max([same_right(right_side(right_only.outs[k], ids=False), right_side(run.outs[k], ids=False), tol=5e-2, tol_cov=1.0)
                    for k in range(200)], axis=0)
    print(f'A5 {core} {name}: worst deviation of the other side from a one-pod run: state {worst[0]:.2e}, covariances {worst[1]:.2e} (relative)')
  for k in range(80):                                              # before the pod joins nothing differs at all
    same_right(right_side(right_only.outs[k]), right_side(conn.outs[k]))
  assert not [t for t in conn.outs[79].tracks if t.y > 0] and [t for o in conn.outs[80:] for t in o.tracks if t.y > 0]
  assert [t for t in disc.outs[109].tracks if t.y > 0] and not [t for o in disc.outs[110:] for t in o.tracks if t.y > 0]
  assert disc.outs[-1].health.calib_seq == 2 and disc.outs[110].health.reseat_retired >= 1
  assert disc.outs[-1].health.n_frames == 2


@pytest.mark.xfail(strict=True, reason='FINDING: POD_TRACKER_HANDOVER.md A5 asks for bit-identity to a one-pod run.  A second pod\'s frames add '
                   'predict sub-steps (one per image time) to the filters of the other side (the process noise of a predict is not additive in dt), so '
                   'the other side differs in its numbers (measured in test_A5_pod_connects_and_disconnects), in both cores.  Everything '
                   'discrete is identical.')
def test_A5_other_side_bit_identical(core):
  right_only, conn, _disc = a5_runs(core)
  for k in range(200):
    same_right(right_side(right_only.outs[k], ids=False), right_side(conn.outs[k], ids=False))


def test_A6_side_swap_of_one_pod(core):
  """the pod's cameras leave under their old names and join under new ones: no track last updated by the pod survives, the other pod's
  side is bit-identical, ids are never reused."""
  ref = drive(core)
  ref.run(160)
  run = drive(core)

  def swap(d):
    d.rename.update(L0='S0', L1='S1')
    for n, s in (('L0', 'S0'), ('L1', 'S1')):
      d.core.remove_camera(n)
    for n, s in (('L0', 'S0'), ('L1', 'S1')):
      d.core.set_camera(dataclasses.replace(S.make_calib(n), name=s), 'reseat')
  run.events[100] = swap
  old = {}
  run.events[99] = lambda d: old.update(ids=ids_of(d.outs[-1], +1))
  run.run(160)
  check_publish(run.outs, 160)
  assert old['ids']
  max_old = max(max(ids_of(o)) for o in run.outs[:100] if o.tracks)
  for o in run.outs[100:]:
    assert not (ids_of(o) & old['ids'])
    assert all(t.id > max_old for t in o.tracks if t.y > 0)
  for k in range(160):
    same_right(right_side(ref.outs[k], ids=False), right_side(run.outs[k], ids=False))
  assert run.core.slots == {'R0': 2, 'R1': 3, 'S0': 0, 'S1': 1}
  assert any(t.y > 0 and set(t.seen_by) & {'S0', 'S1'} for o in run.outs[100:] for t in o.tracks)


def test_A7_no_cycle_is_missed_through_updates(core):
  d = drive(core)
  tr = d.core
  d.events[40] = lambda d_: [d_.core.set_camera(S.moved(S.make_calib(n), 'yaw', 0.05), 'refine') for n in S.CAM_NAMES]
  d.events[70] = lambda d_: [d_.core.set_camera(S.moved(S.make_calib('L0'), 'pitch', 5.0), 'reseat')]
  d.events[90] = lambda d_: d_.core.remove_camera('R1')
  d.events[100] = lambda d_: d_.core.set_camera(S.make_calib('R1'))
  d.run(150)
  fed = [4] * 90 + [3] * 10 + [4] * 50
  check_publish(d.outs, 150, fed)
  assert d.core is tr and all(np.isfinite(o.health.ego_age_s) for o in d.outs)
  assert sum(1 for o in d.outs[10:] if o.zones['left'].state == 'unknown' or o.zones['right'].state == 'unknown') == 0


def test_A8_update_step_time(core):
  """the step that carries an update (four set_camera calls and the step) takes at most `BUDGET_MS` longer than the p99 of plain steps
  (measured here, this machine)."""
  d = drive(core, duration=40)
  rec, ev = [], []
  orig = d.core.step

  def timed(*a):
    t0 = time.perf_counter()
    r = orig(*a)
    rec.append(time.perf_counter() - t0)
    return r
  d.core.step = timed

  def update(d_):
    kind = ('yaw', 'pitch', 'roll')[(d_.k // 20) % 3]
    t0 = time.perf_counter()
    for n in S.CAM_NAMES:
      d_.core.set_camera(S.moved(d_.core.cams[n], kind, 0.05), 'refine')
    ev.append(time.perf_counter() - t0)
  for k in range(10, 400, 20):
    d.events[k] = update
  d.run(400)
  upd_idx = list(range(10, 400, 20))
  plain = np.array([r for i, r in enumerate(rec) if i not in upd_idx and i >= 10]) * 1e3
  upd = np.array([rec[i] + e for i, e in zip(upd_idx, ev, strict=True)])[1:] * 1e3
  p99 = float(np.percentile(plain, 99))
  print(f'A8 {core}: plain step p50 {np.median(plain):.2f} ms p99 {p99:.2f} ms; step carrying 4 updates: median {np.median(upd):.2f} ms, '
        f'p90 {np.percentile(upd, 90):.2f} ms, max {upd.max():.2f} ms; four set_camera calls {np.median(ev) * 1e3:.3f} ms')
  assert float(np.percentile(upd, 90)) <= p99 + BUDGET_MS[core]
  cal = d.core.cams['L0']
  per = []
  for _ in range(200):
    t0 = time.perf_counter()
    d.core.set_camera(cal, 'refine')
    per.append((time.perf_counter() - t0) * 1e6)
  # best of 200 calls = the cost of the call itself (robust on a loaded machine: some call always runs unpreempted); the median only has a
  # generous bound that still catches an allocation / re-fit per call
  print(f'A8 {core}: set_camera alone (through the binding): best {min(per):.1f} us, median {np.median(per):.1f} us')
  assert min(per) <= 200.0
  assert float(np.median(per)) <= 5000.0


def test_A11_determinism(core):
  """the same update script twice: byte-identical outputs."""
  def script(which):
    d = drive(which)
    d.events[30] = lambda d_: [d_.core.set_camera(S.moved(S.make_calib(n), 'pitch', 0.5), 'refine') for n in S.CAM_NAMES]
    d.events[60] = lambda d_: d_.core.set_camera(S.moved(S.make_calib('R0'), 'yaw', 3.0), 'reseat')
    d.events[80] = lambda d_: d_.core.remove_camera('L1')
    d.events[90] = lambda d_: d_.core.set_camera(S.make_calib('L1'))
    d.run(130)
    return d.outs
  assert_identical(script(core), script(core), what='determinism')
