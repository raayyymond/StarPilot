"""Rectangle consistency (docs/POD_TRACKER_TIMING.md G): the start gate and the either-state zone probability behind ONE flag
(`TrackerConfig.rect_consistency`, default OFF since package S0; OFF = the code as before).

  T-G1  start gate: a fit 5 m / 30 m from its own detection's plane point is no start (the track keeps its point state, `rect_start_refused`), a
        fit 3 m away is installed as before; flag OFF: installed in every case
  T-G3  zone: a track whose point and rectangle states disagree counts if EITHER overlaps (the larger of the two single-state probabilities);
        a consistent track is bit-identical to the rule without the flag; flag OFF: the rectangle alone
  T-G5  the daemon marks such a track with Track.flags bit 3
  T-G4  flag OFF = the old fixture test (test_track_parity.test_replay_old_fixture runs with it OFF)
The cross-core comparison with the flag ON is test_track_native_replay.test_native_vs_python_live_flag_on (strict xfail: start gate G is not cross-core
stable; replaced by K1 in package S1)."""
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.starpilot.sidepod.tests import test_track_invariance as I
from openpilot.starpilot.sidepod.tests import test_track_scene as S
from openpilot.starpilot.sidepod.tests.test_podtrackd_util import MS, T0, new_daemon
from openpilot.starpilot.sidepod.track import Measurements, PodTracker, TrackerConfig
from openpilot.starpilot.sidepod.track.zone import SideZone, ZoneConfig, inconsistent, p_occupied, p_overlap

_b = ZoneConfig().bsz(1)
ZONE = (_b[0], _b[1], _b[2][0], _b[2][1])                 # left blind-spot zone (placeholder geometry of the zone config)
ZX, ZY = 0.5 * (ZONE[0] + ZONE[1]), 0.5 * (ZONE[2] + ZONE[3])


# ------------------------------------------------------------------------------------------------ S0: the flag is OFF by default
def test_flag_default_is_off_in_both_cores_and_the_daemon():
  """package S0 of docs/POD_TRACKER_LATENCY_ONE_STATE.md: rect_consistency defaults to OFF in the Python core, the native core and the daemon."""
  import ctypes as C
  assert TrackerConfig().rect_consistency is False
  try:
    from openpilot.starpilot.sidepod.track import native as N
    N.lib()
  except ImportError:
    N = None
  if N is not None:
    c = N.Config()
    N.lib().pt_config_default(C.byref(c))
    assert int(c.rect_consistency) == 0
  assert not new_daemon().config.rect_consistency


# ------------------------------------------------------------------------------------------------ T-G1: the start gate
def start_with_shift(shift, flag):
  """PodTracker with one camera; the detection's plane point is moved by `shift` m along y AFTER the measurement is built, so that the rectangle
  fitted from its keypoints lies `shift` m from the plane point it is started for (the runaway of the review's sequences 033 / 035)."""
  calib = S.make_calib('L0')
  pt = PodTracker(TrackerConfig(rect_consistency=flag), [calib])
  orig = pt.tracker.update

  def shifted(meas, cam, *a, **k):
    for m in meas:
      m['zv'] = np.asarray(m['zv'], float) + np.array([0.0, shift])
    return orig(meas, cam, *a, **k)
  pt.tracker.update = shifted
  t = 3.0
  fr = I.cam_frame('L0', calib, t - 0.02, [S.Car(0.0, 3.4, 0.0, 6.0)])
  assert len(fr.detections) == 1
  pt.step(t, Measurements([fr], None, {}), S.ego_samples(29))
  return pt


def has_rect(pt):
  return [getattr(tr, 'rect', None) is not None for tr in pt.tracker.tracks]


@pytest.mark.parametrize('shift', [5.0, 30.0, -5.0])
def test_start_gate_refuses_a_fit_far_from_its_detection(shift):
  pt = start_with_shift(shift, True)
  assert len(pt.tracker.tracks) == 1 and has_rect(pt) == [False]
  assert pt.tracker.stats['rect_start_refused'] == 1 and pt.tracker.stats.get('rect_init', 0) == 0


def test_start_gate_installs_a_close_fit():
  pt = start_with_shift(3.0, True)
  assert has_rect(pt) == [True]
  assert pt.tracker.stats['rect_init'] == 1 and pt.tracker.stats.get('rect_start_refused', 0) == 0


@pytest.mark.parametrize('shift', [3.0, 5.0, 30.0])
def test_flag_off_installs_the_fit_as_before(shift):
  pt = start_with_shift(shift, False)
  assert has_rect(pt) == [True]
  assert pt.tracker.stats.get('rect_start_refused', 0) == 0


# ------------------------------------------------------------------------------------------------ T-G3: either state
def track(rect_xy, point_xy=None, has_rect=True, p=1.0):
  px, py = point_xy or (ZX, ZY)
  o = dict(id=1, cls=0, x=np.array([px, py, 0.0, 0.0]), yaw=0.0, P2=np.eye(2) * 0.01, p_exist=p, rect=None, rect_P=None)
  if has_rect:
    o['rect'] = np.array([rect_xy[0], rect_xy[1], 0.0, 4.5, 1.8, 0.0, 0.0])
    o['rect_P'] = np.diag([0.01, 0.01, 1e-4])
  return o


@pytest.mark.parametrize('far', [5.0, 20.0, 160.0])
def test_either_state_counts_a_point_state_in_the_zone(far):
  o = track((ZX, ZY + far))                                             # point in the zone, rectangle far away
  assert inconsistent(o)
  rect_only, point_only = p_overlap(o, ZONE, 1.0), p_overlap(track(None, has_rect=False), ZONE, 1.0)
  assert rect_only == 0.0 and point_only > 0.9
  assert p_overlap(o, ZONE, 1.0, either=True) == max(rect_only, point_only)
  assert p_overlap(o, ZONE, 1.0, either=False) == rect_only


@pytest.mark.parametrize('far', [5.0, 20.0, 160.0])
def test_either_state_counts_a_rectangle_in_the_zone(far):
  o = track((ZX, ZY), point_xy=(ZX, ZY + far))                          # rectangle in the zone, point state away
  assert inconsistent(o)
  assert p_overlap(o, ZONE, 1.0, either=True) == p_overlap(o, ZONE, 1.0) > 0.9


def test_either_state_is_the_larger_of_the_two_single_state_values():
  for ry in (ZONE[3] + 0.6, ZONE[3] + 1.4, ZONE[3] + 2.4):             # partly overlapping at the zone edge: 48-sample fractions
    o = track((ZX, ry), point_xy=(ZX, ZONE[3] + 1.9))
    a = p_overlap(o, ZONE, 1.0)
    b = p_overlap(dict(o, rect=None, rect_P=None), ZONE, 1.0)
    assert p_overlap(o, ZONE, 1.0, either=True) == max(a, b)


def test_a_consistent_track_is_bit_identical_with_and_without_the_flag():
  for dy in (0.0, 0.5, 1.9):                                           # within max(2 m, 15 % of range)
    o = track((ZX, ZY + dy))
    assert not inconsistent(o)
    assert p_overlap(o, ZONE, 1.0, either=True) == p_overlap(o, ZONE, 1.0)
  o = track(None, has_rect=False)
  assert not inconsistent(o) and p_overlap(o, ZONE, 1.0, either=True) == p_overlap(o, ZONE, 1.0)


def test_zone_never_free_while_either_state_overlaps():
  """the P x existence >= 0.3 rule: the side reads occupied when the point state is in the zone, even when the rectangle is far away (the review's
  sequence 035: the rectangle 156 m from the point state, the zone read `free` with a car beside the ego)."""
  outs = [track((ZX, ZY + 160.0), p=0.97)]
  p, ids = p_occupied(outs, ZONE, 1.0, either=True)
  assert p >= 0.3 and ids == [1]
  assert SideZone(1, ZoneConfig(), either=True).update(2.0, 0.0, outs)['state'] == 'occupied'
  assert SideZone(1, ZoneConfig(), either=False).update(2.0, 0.0, outs)['state'] == 'free'
  p, _ = p_occupied([track((ZX, ZY + 160.0), p=0.1)], ZONE, 1.0, either=True)
  assert p < 0.3                                                         # a decayed ghost is still not an occupation


# ------------------------------------------------------------------------------------------------ daemon: Track.flags bit 3
def test_daemon_sets_flag_bit_3_for_a_track_whose_point_and_rectangle_disagree():
  d = new_daemon()
  m = d.build(T0 + 10_000 * MS)

  def tr(i, x, y, point):
    return SimpleNamespace(id=i, class_probs={0: 1.0}, p_exist=0.9, x=x, y=y, heading=0.0, length=4.5, width=1.8, speed=5.0, cov=np.eye(3),
                           point_cov=np.eye(4), point=np.array(point, float), nearest=(x, y), state="confirmed", cls=0, age=10, seen_by=("l0",))
  out = SimpleNamespace(tracks=[tr(1, -1.0, 2.8, (-1.0, 2.8, 0.0, 0.0)),             # consistent
                                tr(2, -1.0, 162.8, (-1.0, 2.8, 0.0, 0.0)),           # rectangle 160 m from the point state (sequence 035)
                                tr(3, -1.0, 4.5, (-1.0, 2.8, 0.0, 0.0))])            # 1.7 m: inside max(2 m, 15 %)
  d._fill_tracks(m.podTracks, out)
  assert [int(t.flags) >> 3 & 1 for t in m.podTracks.tracks] == [0, 1, 0]
