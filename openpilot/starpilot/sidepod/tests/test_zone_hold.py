"""How long a track that is no longer detected keeps a side `occupied` (rv_review_experiments/track-hold/REPORT.md, TH-1, TH-2, TH-4, TH-5):
  1. last seen overlapping the zone: held while the predicted footprint still overlaps it, at most UNSEEN_IN_S (then the zone hold on top);
  2. last seen outside: at most UNSEEN_OUT_S after that detection;
  3. then `free`, or `unknown` when the place cannot be seen.
Lost data publishes `unknown`, which the lane-change block treats like `occupied` (test_podtrackd_hook), so it never releases early.
Before: the existence decay alone decided (an unseen track raised the alarm for about 3.6 s, and could drop one below P = 0.3 earlier)."""
# ruff: noqa: C408
import math
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.starpilot.sidepod import blindspot, podtrackd, sight
from openpilot.starpilot.sidepod.tests import test_track_scene as S
from openpilot.starpilot.sidepod.track import PodTracker
from openpilot.starpilot.sidepod.track.zone import HIDDEN, OCCLUDED, UNSEEN_IN_S, UNSEEN_OUT_S, SideZone, ZoneConfig

CORES = {'python': PodTracker}
try:
  from openpilot.starpilot.sidepod.track.native import NativePodTracker, lib
  lib()
  CORES['native'] = NativePodTracker
except Exception:
  pass

SEEN = 5.0      # the time of the track's last detection in the unit tests
IN, OUT = 2.7, 6.5


def rec(y=IN, p=0.99, t_seen=SEEN, hidden=False, x=-1.0, tid=1):
  return dict(id=tid, cls=0, x=np.array([x, y, 0.0, 0.0]), rect=None, rect_P=None, yaw=None, P2=np.eye(2) * 0.05, p_exist=p, t_seen=t_seen, hidden=hidden)


def states(rows, dt=0.05):
  """rows: f(age) -> records.  -> [(age, state, reason)] from the detection on, every dt."""
  z = SideZone(1, ZoneConfig())
  out = []
  for k in range(int(round(4.0 / dt)) + 1):
    age = round(k * dt, 9)
    v = z.update(SEEN + age, 0.0, rows(age))
    out.append((age, v['state'], v['unknown_reason']))
  return out


def last_occupied(out):
  return max(a for a, s, _ in out if s == 'occupied')


def test_the_numbers_are_the_reports():
  c = ZoneConfig()
  assert (UNSEEN_IN_S, UNSEEN_OUT_S) == (c.unseen_in_s, c.unseen_out_s) == (2.0, 0.3)


@pytest.mark.parametrize('gap', [0.25, 0.86, 1.9])
def test_a_gap_on_a_car_in_the_zone_stays_occupied_without_existence(gap):
  # the existence decays as the tracker's would, faster even: the hold does not depend on it
  out = states(lambda age: [rec(p=0.99 * math.exp(-age / 0.6), t_seen=SEEN if age < gap else SEEN + gap)])
  assert all(s == 'occupied' for a, s, _ in out if a <= gap + 0.3), out


def test_clause_1_ends_two_seconds_after_the_last_detection_plus_the_zone_hold():
  out = states(lambda age: [rec(p=0.99 * math.exp(-age / 3.0))])
  assert last_occupied(out) == pytest.approx(UNSEEN_IN_S + 0.35)
  assert out[-1][1] == 'free'


def test_clause_1_predicted_to_have_left_only_the_zone_hold_remains():
  out = states(lambda age: [rec(y=IN if age < 0.5 else OUT)])
  assert last_occupied(out) == pytest.approx(0.45 + 0.35)


@pytest.mark.parametrize('dt', [0.05, 0.1])
def test_clause_2_a_track_last_seen_outside_raises_for_at_most_03_s(dt):
  out = states(lambda age: [rec(y=OUT if age < dt / 2 else IN)], dt)
  assert any(s == 'occupied' for a, s, _ in out if a <= UNSEEN_OUT_S)          # it may
  assert last_occupied(out) <= UNSEEN_OUT_S + 0.05 + 1e-9                      # and no longer (0.05: the frame-time tolerance)
  late = states(lambda age: [rec(y=OUT if age < 0.4 else IN)])
  assert all(s != 'occupied' for _, s, _ in late)                             # predicted inside: `unknown` (its own test below)


def test_clause_3_free_only_when_the_place_can_be_seen():
  assert states(lambda age: [rec()])[-1][1:] == ('free', None)
  out = states(lambda age: [rec(hidden=age > 0)])
  assert all(s == 'occupied' for a, s, _ in out if a <= UNSEEN_IN_S)
  assert out[-1][1:] == ('unknown', OCCLUDED)
  assert states(lambda age: [rec(y=OUT, hidden=age > 0)])[-1][1] == 'free'     # a hidden track elsewhere says nothing about this zone


def test_a_new_detection_restarts_the_hold_and_an_external_reason_stays():
  z = SideZone(1, ZoneConfig())
  assert z.update(SEEN, 0.0, [rec()])['state'] == 'occupied'
  assert z.update(SEEN + 3.0, 0.0, [rec(t_seen=SEEN + 1.5)])['state'] == 'occupied'
  assert z.update(SEEN + 3.0, 0.0, [rec(t_seen=SEEN + 1.5)], unknown_reason='stale')['state'] == 'unknown'


# ---------------------------------------------------------------- through the whole tracker, both cores
class Gappy(S.Car):
  """a car the detector does not report in [t0, t0 + gap): the frames arrive, without it."""
  def __init__(self, t0, gap, *a, **kw):
    super().__init__(*a, **kw)
    self.t0, self.gap = t0, gap

  def alive(self, t, x_lo=-16.0, x_hi=30.0):
    return not self.t0 <= t < self.t0 + self.gap and super().alive(t, x_lo, x_hi)


def drive(core, gap, rel_v=0.0, blocked=(), t_cut=3.0, n=70):
  calibs = {name: S.make_calib(name) for name in S.CAM_NAMES}
  car = Gappy(t_cut, gap, 0.0, 3.0, rel_v, -1.5)
  d = S.Drive(core, calibs, cars=[car])
  if blocked:
    d.events[int(round(t_cut / S.DT))] = lambda dr: dr.blocked.update(blocked)
  outs = d.run(n)
  return {round((k + 1) * S.DT, 9): (o.zones['left'].state, o.zones['left'].unknown_reason) for k, o in enumerate(outs)}


@pytest.mark.parametrize('core', list(CORES))
@pytest.mark.parametrize('gap', [0.25, 0.86, 1.9])
def test_the_tracker_holds_a_car_beside_us_over_a_detector_gap(core, gap):
  z = drive(CORES[core], gap)
  assert z[2.9][0] == 'occupied'
  assert all(s == 'occupied' for t, (s, _) in z.items() if t >= 1.0), {t: v for t, v in z.items() if v[0] != 'occupied'}


@pytest.mark.parametrize('core', list(CORES))
def test_the_tracker_releases_a_car_that_stays_undetected(core):
  z = drive(CORES[core], 100.0, n=60)
  last = max(t for t, (s, _) in z.items() if s == 'occupied')
  assert 3.0 + 1.6 <= last <= 3.0 + UNSEEN_IN_S + 0.4, last


@pytest.mark.parametrize('core', list(CORES))
@pytest.mark.parametrize('blocked', [('L1',), ('L0', 'L1', 'R0', 'R1')])
def test_stopped_cameras_never_release_early_and_never_end_in_free_when_all_stop(core, blocked):
  z = drive(CORES[core], 100.0 if len(blocked) == 1 else 0.0, blocked=blocked, n=60)
  assert all(s == 'occupied' for t, (s, _) in z.items() if 1.0 <= t <= 4.5), z
  if len(blocked) == 4:
    assert all(s != 'free' for t, (s, _) in z.items() if t >= 1.0), {t: v for t, v in z.items() if v[0] == 'free'}


@pytest.mark.skipif(len(CORES) < 2, reason='no native core')
@pytest.mark.parametrize('gap,rel_v', [(0.86, 0.0), (100.0, 0.0), (100.0, -3.0)])
def test_both_cores_give_the_same_states(gap, rel_v):
  assert drive(CORES['python'], gap, rel_v) == drive(CORES['native'], gap, rel_v)


# ---------------------------------------------------------------- predicted inside after being seen outside (review of 6d2469b165, finding 2)
def test_a_car_predicted_inside_is_never_free_until_the_hold_is_over():
  for hidden in (False, True):
    out = states(lambda age, h=hidden: [rec(y=OUT if age < 0.01 else IN, hidden=h and age > 0)])
    assert all(s != 'free' for a, s, _ in out if UNSEEN_OUT_S + 0.4 <= a <= UNSEEN_IN_S), out
    assert out[-1][1] == 'free'


@pytest.mark.parametrize('core', list(CORES))
@pytest.mark.parametrize('side', [1, -1])
@pytest.mark.parametrize('rel_v', [3.0, 5.0])
@pytest.mark.parametrize('gap', [0.45, 0.69, 0.86])
def test_an_overtaking_car_lost_as_it_enters_never_reads_free_inside(core, side, rel_v, gap):
  calibs = {name: S.make_calib(name) for name in S.CAM_NAMES}
  x0, length = -15.0, 4.6
  # the zone reaches 5.6 m behind the origin: the car's front is 0.3 m inside it at
  t_in = (-5.6 + 0.3 - length / 2 - x0) / rel_v
  car = Gappy(round(t_in - 0.4, 2), gap, 0.0, side * 3.0, rel_v, x0, length)
  outs = S.Drive(core and CORES[core], calibs, cars=[car]).run(int((t_in + 2.0) / S.DT))
  name = 'left' if side > 0 else 'right'
  free = [round((k + 1) * S.DT, 1) for k, o in enumerate(outs)
          if (k + 1) * S.DT >= t_in and car.rel_x((k + 1) * S.DT) <= 2.0 and o.zones[name].state == 'free']
  assert not free, free


def test_hidden_cannot_stick():
  """`hidden` stops a steered change, so it must end: at most UNSEEN_IN_S after the last detection, however long the track lives on."""
  out = states(lambda age: [rec(y=OUT if age < 0.01 else IN, hidden=age > 0)])
  ages = [a for a, _, r in out if r == HIDDEN]
  assert ages and max(ages) <= UNSEEN_IN_S + ZoneConfig().hold_s and out[-1][1] == 'free', ages


def _may_start(zone_out):
  """the real hook and DesireHelper on one side's verdict, as the daemon publishes it -> (a steered change may start, an automatic one may start)."""
  from openpilot.starpilot.sidepod.tests import test_podtrackd_hook as H
  reason = zone_out.unknown_reason or 'none'
  z = SimpleNamespace(state=podtrackd.outward(zone_out.state, reason, sight.ASSUMED), reason=reason, calibrationMeasured=True)
  sm = H.FakeSM('free', 'free', 20_000_000)
  sm.data['podTracks'] = SimpleNamespace(left=z, right=z)
  pod = blindspot.PodBlindspot(None, read=lambda _p: True, boot_clock=lambda: None).sample(sm, H.NOW)
  return not H.attempt(True, False, pod)[0], not H.attempt_auto(True, False, pod)[0]


@pytest.mark.parametrize('core', list(CORES))
@pytest.mark.parametrize('side', [1, -1])
@pytest.mark.parametrize('rel_v', [2.0, 3.0, 5.0, 8.0])
@pytest.mark.parametrize('gap', [0.45, 0.69, 0.86, 1.15])
def test_no_lane_change_starts_beside_an_overtaking_car_lost_as_it_enters(core, side, rel_v, gap):
  calibs = {name: S.make_calib(name) for name in S.CAM_NAMES}
  x0, length = -15.0, 4.6
  t_in = (-5.6 + 0.3 - length / 2 - x0) / rel_v                        # the car's front is 0.3 m inside the zone (it reaches 5.6 m back)
  car = Gappy(round(t_in - 0.1, 2), gap, 0.0, side * 3.0, rel_v, x0, length)
  outs = S.Drive(CORES[core], calibs, cars=[car]).run(int((t_in + 2.0) / S.DT))
  name = 'left' if side > 0 else 'right'
  bad = []
  for k, o in enumerate(outs):
    t = round((k + 1) * S.DT, 1)
    if t >= t_in and car.rel_x(t) <= 2.0:
      steered, auto = _may_start(o.zones[name])
      if steered or auto:
        bad.append((t, o.zones[name].state, o.zones[name].unknown_reason, steered, auto))
  assert not bad, bad


# the same two reasons through the whole tracker, in BOTH cores (the daemon runs the native one)
@pytest.mark.parametrize('core', list(CORES))
@pytest.mark.parametrize('side', [1, -1])
@pytest.mark.parametrize('rel_v', [2.0, 3.0, 5.0])
def test_hidden_ends_two_seconds_after_the_last_detection(core, side, rel_v):
  """a car lost just before it enters and never detected again: `hidden` (which stops a steered change) does not outlast the limit."""
  calibs = {name: S.make_calib(name) for name in S.CAM_NAMES}
  x0, length = -15.0, 4.6
  t_lost = round((-5.6 - length / 2 - x0) / rel_v - 0.2, 2)
  car = Gappy(t_lost, 100.0, 0.0, side * 3.0, rel_v, x0, length)
  outs = S.Drive(CORES[core], calibs, cars=[car]).run(int((t_lost + 6.0) / S.DT))
  zone = 'left' if side > 0 else 'right'
  hid = [round((k + 1) * S.DT - t_lost, 2) for k, o in enumerate(outs) if o.zones[zone].unknown_reason == HIDDEN]
  assert hid and max(hid) <= UNSEEN_IN_S + ZoneConfig().hold_s, hid


@pytest.mark.parametrize('core', list(CORES))
def test_an_expired_hold_on_a_place_no_camera_sees_reads_occluded(core):
  """a car seen inside, then the one camera that covers it goes silent: `occluded`, never `hidden`.  Not clear while the side still has a
  view; without one the daemon's view gate makes it `noView`, not functional, first (test_three_states.py)."""
  calibs = {name: S.make_calib(name) for name in S.CAM_NAMES}
  d = S.Drive(CORES[core], calibs, cars=[Gappy(3.0, 100.0, 0.0, 3.0, 0.0, -1.5)])
  d.events[int(round(3.0 / S.DT))] = lambda dr: dr.blocked.update(('L1',))
  zones = [o.zones['left'] for o in d.run(80)]
  assert (zones[-1].state, zones[-1].unknown_reason) == ('unknown', OCCLUDED)
  assert HIDDEN not in [z.unknown_reason for z in zones]
  assert _may_start(zones[-1]) == (False, False)
