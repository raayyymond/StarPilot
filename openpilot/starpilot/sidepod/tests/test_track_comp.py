"""Delay compensation of the tracker's output (package T7 of docs/POD_TRACKER_LATENCY_ONE_STATE.md, 2.8): the published tracks and zone states are predicted from
the core's time to a reference time `t_ref = receive stamp + T_PROC`, for the OUTPUT only.

  T-C1  one track, constant velocity, lead 0 / 60 / 100 / 160 ms: the output is the analytic prediction (position 1e-9), the covariance is `predict` on a
        copy, and the tracker's state is byte-identical before and after the call (both cores)
  T-C2  a car closing from behind into the zone and leaving at the front, frames delivered 80 ms after their photon time: the first `occupied` is published
        as many tens of ms earlier relative to the truth as the delivery delay allows; the release is not later than without compensation
  T-C3  the bound: a lead above COMP_MAX is clamped and counted, a negative lead is zero and counted, nothing raises
  T-C4  the other pod: the left side's verdicts and occupying ids do not change with the right pod's frames, the left tracks within the invariance
        tolerances of test_track_invariance.py (the other pod's frames add predict steps: equal up to rounding, not bit for bit)
  T-C6  `comp` = published minus uncompensated, exactly; without a reference time nothing changes (bit-identical, no new counter)
  (T-C5, parity of the two cores: test_track_comp_parity.py; T-C7 the consumer: test_podtrackd_comp.py)
"""
import copy
import math

import numpy as np
import pytest

from openpilot.starpilot.sidepod.tests import test_track_scene as S
from openpilot.starpilot.sidepod.tests.test_track_invariance import TOL
from openpilot.starpilot.sidepod.track import Measurements, PodTracker, TrackerConfig
from openpilot.starpilot.sidepod.track import compensate as CP
from openpilot.starpilot.sidepod.track.kalman import EgoMotion

try:
  from openpilot.starpilot.sidepod.track import native as N
  N.lib()
  NATIVE = hasattr(N, 'NativePodTracker')
except ImportError:
  N, NATIVE = None, False

CORES = ['python', pytest.param('native', marks=pytest.mark.skipif(not NATIVE, reason='libpodtrack.so not built'))]
needs_native_comp = pytest.mark.skipif(not NATIVE or not hasattr(N.lib(), 'pt_set_out_ref'), reason='libpodtrack.so with delay compensation not built')


def make_core(core, cfg=None, names=S.CAM_NAMES):
  calibs = [S.make_calib(n) for n in names]
  return PodTracker(cfg or TrackerConfig(), calibs) if core == 'python' else N.NativePodTracker(cfg or TrackerConfig(), calibs)


def drive(core, cars, n, ref_delay=None, names=S.CAM_NAMES, ref_fn=None, k0=0, calibs=None):
  """n cycles of the scene through `core`; before each step the reference time t + ref_delay (or ref_fn(t)) is set.  -> outputs."""
  calibs = calibs or {nm: S.make_calib(nm) for nm in S.CAM_NAMES}
  outs = []
  for k in range(k0, k0 + n):
    t = (k + 1) * S.DT
    frames = [f for f in S.render(cars, calibs, lambda j: t - 0.01 * (3 - j), t) if f.cam in names]
    ref = ref_fn(t) if ref_fn is not None else (None if ref_delay is None else t + ref_delay)
    if ref is not None:
      core.set_out_ref(ref)
    outs.append(core.step(t, Measurements(frames, None, {}), S.ego_samples(k)))
  return outs


def one_car():
  return [S.Car(0.0, 3.2, -3.0, 6.0)]


# ------------------------------------------------------------------------------------------------ T-C1
def tracker_bytes(core):
  """every byte of every track's filters, for the 'state untouched' check (Python core only: the native state is not exposed)."""
  out = []
  for tr in core.tracker.tracks:
    r = getattr(tr, 'rect', None)
    out.append((tr.id, tr.kf.x.tobytes(), tr.kf.P.tobytes(), tr.kf.q_scale, None if r is None else (r.x.tobytes(), r.P.tobytes()), tr.p, tr.state))
  return out


@pytest.mark.parametrize('lead', [0.0, 0.06, 0.1, 0.16])
def test_out_predict_is_the_analytic_prediction_and_writes_nothing(lead):
  core = make_core('python')
  drive(core, one_car(), 30)
  assert core.tracker.tracks
  before = tracker_bytes(core)
  t0 = core.tracker.t
  got_lead, clamped, view = core.out_predict(t0 + lead)
  assert tracker_bytes(core) == before and not clamped and abs(got_lead - lead) < 1e-12
  lead = got_lead                  # t_ref - t_core as the float it is (0.06 + 3.0 - 3.0 is not 0.06)
  ego = EgoMotion.from_can_imu(float(core.tracker.ego_v[0]), float(core.tracker.yaw_rate), lead) if lead > 0 else None
  assert (len(view) == len(core.tracker.tracks)) if lead > 0 else view == {}
  for tr in core.tracker.tracks if lead > 0 else []:
    kf, r = view[tr.id]
    v = tr.kf.x[2:4]
    want = tr.kf.x[:2] + v * lead - np.array([ego.dx, ego.dy])
    assert np.abs(kf.x[:2] - want).max() < 1e-9                                       # constant velocity, the car's own arc taken off
    ref = copy.deepcopy(tr.kf)
    ref.predict(ego)
    assert kf.P.tobytes() == ref.P.tobytes() and kf.x.tobytes() == ref.x.tobytes()      # covariance = predict on a copy, bit for bit
    if r is not None:
      c, s = math.cos(tr.rect.x[2]), math.sin(tr.rect.x[2])
      wantr = tr.rect.x[:2] + tr.rect.x[6] * lead * np.array([c, s]) - np.array([ego.dx, ego.dy])
      assert np.abs(r.x[:2] - wantr).max() < 1e-9
      rr = copy.deepcopy(tr.rect)
      rr.predict(ego.dt, np.array([ego.dx, ego.dy]), ego.dpsi)
      assert r.P.tobytes() == rr.P.tobytes()


@pytest.mark.parametrize('core', CORES)
@pytest.mark.parametrize('lead', [0.06, 0.1, 0.16])
def test_published_track_is_the_analytic_prediction_of_the_core_time_track(core, lead):
  """both cores: the same inputs with and without the reference time; the published rectangle centre moved by speed x lead along the heading, the
  car's own motion taken off (position 1e-9), `comp` is that difference exactly, the covariance is not smaller."""
  a, b = make_core(core), make_core(core)
  drive(a, one_car(), 29)
  drive(b, one_car(), 29)
  pa = drive(a, one_car(), 1, k0=29)[-1]
  pb = drive(b, one_car(), 1, ref_delay=lead, k0=29)[-1]
  assert pb.t_ref == pytest.approx(pb.t + lead, abs=1e-12) and pb.lead_s == pytest.approx(lead, abs=1e-12) and pa.t_ref is None
  assert len(pa.tracks) == len(pb.tracks) >= 1
  for x, y in zip(pa.tracks, pb.tracks, strict=True):
    assert x.id == y.id and x.has_rect and y.has_rect
    rect = pa.debug['outs'][0]['rect']
    c, s = math.cos(rect[2]), math.sin(rect[2])
    v_ego = S.EGO_V
    assert abs(y.x - (x.x + rect[6] * c * lead - v_ego * lead)) < 1e-9 and abs(y.y - (x.y + rect[6] * s * lead)) < 1e-9
    assert y.comp is not None and x.comp is None
    assert abs(y.x - x.x - y.comp[0]) < 1e-9 and abs(y.y - x.y - y.comp[1]) < 1e-9
    assert np.all(np.diag(y.cov)[:2] >= np.diag(x.cov)[:2])


# ------------------------------------------------------------------------------------------------ T-C6
@pytest.mark.parametrize('core', CORES)
def test_without_a_reference_time_nothing_changes(core):
  a, b = make_core(core), make_core(core)
  oa = drive(a, S.traffic(8.0), 60)
  ob = drive(b, S.traffic(8.0), 60, ref_fn=lambda t: None)
  for x, y in zip(oa, ob, strict=True):
    assert x.t_ref is None and x.lead_s == 0.0
    assert 'comp_clamped' not in x.health.stats
    for ta, tb in zip(x.tracks, y.tracks, strict=True):
      assert ta.comp is None and np.array_equal(ta.cov, tb.cov) and (ta.x, ta.y, ta.heading) == (tb.x, tb.y, tb.heading)


@pytest.mark.parametrize('core', CORES)
def test_zero_lead_changes_no_published_number(core):
  """a reference time equal to the core's time: the output is bit-identical to the uncompensated one (lead 0 = off)."""
  a, b = make_core(core), make_core(core)
  oa = drive(a, S.traffic(8.0), 60)
  ob = drive(b, S.traffic(8.0), 60, ref_delay=0.0)
  for x, y in zip(oa, ob, strict=True):
    assert [t.id for t in x.tracks] == [t.id for t in y.tracks]
    for ta, tb in zip(x.tracks, y.tracks, strict=True):
      assert np.array_equal(ta.cov, tb.cov) and (ta.x, ta.y, ta.heading, ta.speed) == (tb.x, tb.y, tb.heading, tb.speed)
    for s in ('left', 'right'):
      assert (x.zones[s].state, x.zones[s].p_occupied, x.zones[s].occupying_ids) == (y.zones[s].state, y.zones[s].p_occupied, y.zones[s].occupying_ids)


@pytest.mark.parametrize('core', CORES)
def test_comp_is_exactly_what_the_compensation_added(core):
  a, b = make_core(core), make_core(core)
  oa = drive(a, S.traffic(10.0), 80)
  ob = drive(b, S.traffic(10.0), 80, ref_delay=0.09)
  n = 0
  for x, y in zip(oa, ob, strict=True):
    for ta, tb in zip(x.tracks, y.tracks, strict=True):       # same ids: the filters are never touched by the compensation
      assert ta.id == tb.id
      n += 1
      assert abs((tb.x - tb.comp[0]) - ta.x) < 1e-6 and abs((tb.y - tb.comp[1]) - ta.y) < 1e-6
      assert abs(((tb.heading - tb.comp[2]) - ta.heading + math.pi) % (2 * math.pi) - math.pi) < 1e-6
  assert n > 100


# ------------------------------------------------------------------------------------------------ T-C3
@pytest.mark.parametrize('core', CORES)
def test_the_lead_is_clamped_and_counted(core):
  a = make_core(core)
  outs = drive(a, one_car(), 24, ref_fn=lambda t: t + 0.30 if abs(t - 2.0) < 1e-6 else (t - 0.05 if abs(t - 2.1) < 1e-6 else t + 0.09))
  by_t = {round(o.t, 6): o for o in outs}
  hi, lo, ok = by_t[2.0], by_t[2.1], by_t[1.9]
  assert hi.lead_s == pytest.approx(CP.COMP_MAX_S) and hi.t_ref == pytest.approx(2.0 + CP.COMP_MAX_S)
  assert lo.lead_s == 0.0 and lo.t_ref == pytest.approx(2.1)                      # never negative
  assert ok.lead_s == pytest.approx(0.09) and 'comp_clamped' not in ok.health.stats
  assert hi.health.stats['comp_clamped'] == 1.0 and lo.health.stats['comp_clamped'] == 2.0 and outs[-1].health.stats['comp_clamped'] == 2.0
  for o in (hi, lo):
    assert all(np.isfinite([t.x, t.y, t.heading]).all() for t in o.tracks)
  assert hi.tracks and hi.tracks[0].comp is not None and lo.tracks[0].comp is None       # nothing added at lead 0 (None = zero)


# ------------------------------------------------------------------------------------------------ T-C2
ENTRY, EXIT = -7.9, 4.9        # relative x of the car's centre at which its 4.6 m body first reaches / last leaves the zone (x from -5.6 to 2.6)
V_CLOSE = 5.0
DELIVERY = 0.08


def first_occupied(outs, delay):
  """-> (publication time of the first occupied side-frame of the left zone, of the first free one after it); a cycle ending at t is published at
  t + delay + T_PROC."""
  pub = lambda o: o.t + delay + CP.T_PROC_S      # noqa: E731
  on = next(o for o in outs if o.zones['left'].state == 'occupied')
  off = next(o for o in outs if o.t > on.t and o.zones['left'].state == 'free')
  return pub(on), pub(off)


@pytest.mark.parametrize('core', CORES)
def test_a_car_closing_from_behind_is_read_occupied_sooner(core):
  """the delay of the delivery is 80 ms: published 90 ms after the photon.  The verdict published with the reference time is about the scene at that
  moment, so the first `occupied` comes about the delivery delay sooner; the release is not later."""
  lag_u, lag_c, rel_u, rel_c = [], [], [], []
  for phase in (0.0, 0.02, 0.04, 0.06, 0.08):
    t_in = phase + (ENTRY + 14.0) / V_CLOSE                 # the truth: the car (starting at -14 m at t = phase) reaches the zone
    t_out = phase + (EXIT + 14.0) / V_CLOSE
    cars = [S.Car(phase, 3.2, V_CLOSE, -14.0)]
    u = drive(make_core(core), cars, 70)
    c = drive(make_core(core), cars, 70, ref_delay=DELIVERY + CP.T_PROC_S)
    pu, ru = first_occupied(u, DELIVERY)
    pc, rc = first_occupied(c, DELIVERY)
    lag_u.append(pu - t_in)
    lag_c.append(pc - t_in)
    rel_u.append(ru - t_out)
    rel_c.append(rc - t_out)
  print(core, 'entry lag (published - true entry) mean s: uncompensated %.3f compensated %.3f; release: %.3f / %.3f' % (
    np.mean(lag_u), np.mean(lag_c), np.mean(rel_u), np.mean(rel_c)))
  assert np.mean(lag_u) - np.mean(lag_c) >= 0.06           # about the delivery delay, 80 ms, less the 100 ms cycle's quantisation
  assert np.mean(lag_c) <= 0.05                            # published within half a cycle (the 100 ms step of this scene) of the truth on average
  assert max(lag_c) <= 0.1
  assert np.mean(rel_c) <= np.mean(rel_u) + 1e-9           # the release is not later than today's
  assert all(a <= b + 1e-9 for a, b in zip(rel_c, rel_u, strict=True))


# ------------------------------------------------------------------------------------------------ T-C4
@pytest.mark.parametrize('core', CORES)
def test_the_other_pod_cannot_change_the_left_side(core):
  """left car from t = 0, right car from t = 3: with the right pod's cameras fed or not, every left-side track (bit for bit) and the left verdict are
  identical, with compensation on."""
  cars = [S.Car(0.0, 3.2, -3.0, 14.0), S.Car(3.0, -3.2, 3.0, -14.0)]
  both = drive(make_core(core), cars, 70, ref_delay=0.09)
  left = drive(make_core(core, names=('L0', 'L1')), cars, 70, ref_delay=0.09, names=('L0', 'L1'))
  n = 0
  for x, y in zip(both, left, strict=True):
    lx = [t for t in x.tracks if t.id == 1]
    ly = [t for t in y.tracks if t.id == 1]
    assert len(lx) == len(ly)
    for ta, tb in zip(lx, ly, strict=True):
      n += 1
      # the other pod's frames add predict steps (the process noise is additive in time: the same numbers up to rounding, 4e-9 here): the
      # invariance tolerances of test_track_invariance.py
      assert np.allclose(ta.cov, tb.cov, rtol=TOL['cov_rel'], atol=1e-9) and np.abs(np.array([ta.x, ta.y, *ta.comp[:2]]) - [tb.x, tb.y, *tb.comp[:2]]).max() <= TOL['pos']
      assert abs(ta.speed - tb.speed) <= TOL['speed'] and abs(math.degrees(ta.heading - tb.heading)) <= TOL['heading_deg']
    assert (x.zones['left'].state, x.zones['left'].occupying_ids) == (y.zones['left'].state, y.zones['left'].occupying_ids)
    assert abs(x.zones['left'].p_occupied - y.zones['left'].p_occupied) < 1e-9
  assert n > 40
