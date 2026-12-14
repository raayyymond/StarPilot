"""One published estimate, one zone footprint per track (packages S1' and S3 of docs/POD_TRACKER_LATENCY_ONE_STATE.md, K4).

The either-state path of docs/POD_TRACKER_TIMING.md G (`TrackerConfig.rect_consistency`: start gate G and the zone counting either state of a track whose
states disagree) is removed in both cores, the daemon and the ABI (PT_ABI_VERSION 4).  What replaces it is the publish-time gate P (test_track_pubgate.py).

  T-S3a  a track whose point and rectangle states disagree contributes exactly ONE footprint to the zone: the rectangle's when it is published, else the
         point state's with the class-size box; the value is the single-state value, never the larger of two (the old `either` rule)
  T-S3b  the flag is gone: TrackerConfig, the Python zone functions, SideZone, the native config struct (ABI test in test_track_native_reconfig.py) and the
         daemon's config have no `rect_consistency` / `either`; a start that the old gate refused (a fit 5 m / 30 m from its detection's plane point) is
         installed as in the flag-OFF code
  T-G5   the daemon marks a track whose point and rectangle states disagree with Track.flags bit 3 (kept as a diagnostic)
"""
import dataclasses
import inspect
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.starpilot.sidepod.tests import test_track_invariance as I
from openpilot.starpilot.sidepod.tests import test_track_scene as S
from openpilot.starpilot.sidepod.tests.test_podtrackd_util import MS, T0, new_daemon
from openpilot.starpilot.sidepod.track import Measurements, PodTracker, TrackerConfig, zone
from openpilot.starpilot.sidepod.track.rect_tracker import RectTracker
from openpilot.starpilot.sidepod.track.zone import SideZone, ZoneConfig, p_occupied, p_overlap

_b = ZoneConfig().bsz(1)
ZONE = (_b[0], _b[1], _b[2][0], _b[2][1])                 # left blind-spot zone (placeholder geometry of the zone config)
ZX, ZY = 0.5 * (ZONE[0] + ZONE[1]), 0.5 * (ZONE[2] + ZONE[3])


# ------------------------------------------------------------------------------------------------ T-S3b: the flag is gone
def test_the_flag_and_the_either_parameter_are_gone():
  assert 'rect_consistency' not in {f.name for f in dataclasses.fields(TrackerConfig)}
  with pytest.raises(TypeError):
    TrackerConfig(rect_consistency=False)
  for fn in (p_overlap, p_occupied, SideZone.__init__, RectTracker.__init__):
    assert 'either' not in inspect.signature(fn).parameters and 'consistency' not in inspect.signature(fn).parameters, fn
  assert not hasattr(zone, 'inconsistent') and not hasattr(RectTracker, '_start_ok')
  assert not hasattr(new_daemon().config, 'rect_consistency')
  assert not hasattr(SideZone(1), 'either')


# ------------------------------------------------------------------------------------------------ the start gate is gone
def start_with_shift(shift):
  """PodTracker with one camera; the detection's plane point is moved by `shift` m along y AFTER the measurement is built, so that the rectangle
  fitted from its keypoints lies `shift` m from the plane point it is started for (the runaway of the review's sequences 033 / 035)."""
  calib = S.make_calib('L0')
  pt = PodTracker(TrackerConfig(), [calib])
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


@pytest.mark.parametrize('shift', [3.0, 5.0, 30.0, -5.0])
def test_a_fit_far_from_its_detection_starts_a_rectangle_as_before(shift):
  pt = start_with_shift(shift)
  assert [getattr(tr, 'rect', None) is not None for tr in pt.tracker.tracks] == [True]
  assert pt.tracker.stats.get('rect_start_refused', 0) == 0 and pt.tracker.stats['rect_init'] == 1


# ------------------------------------------------------------------------------------------------ T-S3a: one footprint per track
def track(rect_xy, point_xy=None, has_rect=True, p=1.0):
  px, py = point_xy or (ZX, ZY)
  o = dict(id=1, cls=0, x=np.array([px, py, 0.0, 0.0]), yaw=0.0, P2=np.eye(2) * 0.01, p_exist=p, rect=None, rect_P=None)
  if has_rect:
    o['rect'] = np.array([rect_xy[0], rect_xy[1], 0.0, 4.5, 1.8, 0.0, 0.0])
    o['rect_P'] = np.diag([0.01, 0.01, 1e-4])
  return o


def single(o, rect=True):
  return p_overlap(o if rect else dict(o, rect=None, rect_P=None), ZONE, 1.0)


@pytest.mark.parametrize('far', [5.0, 20.0, 160.0])
def test_disagreeing_states_contribute_the_published_footprint_only(far):
  o = track((ZX, ZY + far))                                             # point in the zone, rectangle far away, the rectangle IS the published estimate
  assert single(o) == 0.0 and single(o, rect=False) > 0.9
  assert p_overlap(o, ZONE, 1.0) == 0.0                                 # the old rule counted the point state as well: max(0, > 0.9)
  assert p_occupied([o], ZONE, 1.0) == (0.0, [])                        # one footprint: the track does not appear
  w = dict(o, rect=None, rect_P=None)                                   # gate P withheld the rectangle: the point state with the class-size box is the footprint
  assert p_overlap(w, ZONE, 1.0) == single(o, rect=False) > 0.9
  p, ids = p_occupied([w], ZONE, 1.0)
  assert p >= 0.3 and ids == [1]
  assert SideZone(1, ZoneConfig()).update(2.0, 0.0, [w])['state'] == 'occupied'


@pytest.mark.parametrize('far', [5.0, 20.0, 160.0])
def test_a_rectangle_in_the_zone_with_the_point_state_away_counts_once(far):
  o = track((ZX, ZY), point_xy=(ZX, ZY + far))
  assert p_overlap(o, ZONE, 1.0) == single(o) > 0.9
  p, ids = p_occupied([o], ZONE, 1.0)
  assert ids == [1] and p == pytest.approx(1.0 - (1.0 - single(o)), abs=1e-15)      # exactly one factor of the product


def test_the_probability_of_a_partly_overlapping_track_is_the_single_state_value():
  for ry in (ZONE[3] + 0.6, ZONE[3] + 1.4, ZONE[3] + 2.4):             # partly overlapping at the zone edge: 48-sample fractions
    o = track((ZX, ry), point_xy=(ZX, ZONE[3] + 1.9))
    assert p_overlap(o, ZONE, 1.0) == single(o)


def test_in_a_full_zone_pass_one_track_is_counted_once():
  """through the whole tracker: a withheld-rectangle track is read from its point state, one footprint, once in the occupying ids."""
  from openpilot.starpilot.sidepod.tests.test_track_pubgate import run_planted
  outs, tid = run_planted('python', 160.0)
  z = outs[-1].debug['zone'][1]
  assert z['ids'].count(tid) == 1 and z['raw_on']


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
