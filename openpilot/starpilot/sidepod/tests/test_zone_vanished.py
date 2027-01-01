"""The zone rule's memory of a road user that vanished in the zone (track/zone.py `vanished_t`).  Made-up tracks.  The native core has the same
rule; test_view_monitor.py runs a scene through both."""
# ruff: noqa: C408
import numpy as np

from openpilot.starpilot.sidepod.track.zone import SideZone, ZoneConfig


def track(x, y, t_seen, tid=7):
  return dict(id=tid, x=np.array([x, y, 0.0, 0.0]), rect=np.array([x, y, 0.0, 4.5, 1.8]), rect_P=np.eye(3) * 0.01, P2=np.eye(2) * 0.01,
              p_exist=0.99, cls=0, t_seen=t_seen)


def test_the_memory_of_the_zone_rule():
  z = SideZone(1, ZoneConfig())

  def run(t, outs):
    return z.update(t, 0.0, outs)["vanished_t"]

  assert run(1.0, [track(0.0, 2.6, 1.0)]) is None
  assert run(1.5, [track(0.0, 2.6, 1.0)]) is None                    # not seen, still within the hold
  assert run(2.0, [track(0.0, 2.6, 2.0)]) is None and not z.lost     # seen again
  assert run(2.5, [track(0.0, 2.6, 2.0)]) is None
  assert run(3.0, [track(-30.0, 2.6, 2.0)]) is None and not z.lost   # predicted to have left
  assert run(4.0, [track(0.0, 2.6, 4.0)]) is None
  assert run(4.5, [track(0.0, 2.6, 4.0)]) is None
  assert run(4.6, []) == 4.0                                        # deleted while predicted in the zone: the memory survives the track
  assert run(30.0, []) == 4.0
  assert run(31.0, [track(0.0, 2.6, 31.0, tid=8)]) == 4.0
  assert run(34.0, [track(0.0, 2.6, 31.0, tid=8)]) == 31.0            # still predicted there when its hold is over
  outside = SideZone(1, ZoneConfig())
  assert outside.update(1.0, 0.0, [track(-30.0, 2.6, 1.0)])["vanished_t"] is None
  assert outside.update(5.0, 0.0, [])["vanished_t"] is None          # never in the zone


def test_the_same_road_user_seen_again_is_not_vanished():
  z = SideZone(1, ZoneConfig())

  def run(t, outs):
    return z.update(t, 0.0, outs)["vanished_t"]

  run(1.0, [track(0.0, 2.6, 1.0, tid=1), track(-1.0, 2.6, 1.0, tid=2)])
  run(2.0, [track(0.0, 2.6, 1.0, tid=1), track(-1.0, 2.6, 1.0, tid=2)])
  assert run(3.5, [track(0.0, 2.6, 1.0, tid=1)]) == 1.0                                          # both vanished: 2 deleted, 1 unseen
  assert run(3.6, [track(0.0, 2.6, 3.6, tid=1)]) == 1.0                                          # 1 is back, 2 is not
  run(4.0, [track(0.0, 2.6, 4.0, tid=3)])
  assert run(6.5, [track(0.0, 2.6, 4.0, tid=3)]) == 4.0
  assert run(6.6, [track(0.0, 2.6, 6.6, tid=3)]) == 1.0                                          # the older one counts again
  assert run(6.7, [track(0.0, 2.6, 6.7, tid=2)]) is None


def test_a_bounded_number_is_remembered_and_the_newest_stay():
  z = SideZone(1, ZoneConfig())
  t = 0.0
  for tid in range(20):
    z.update(t, 0.0, [track(0.0, 2.6, t, tid=tid)])
    z.update(t + 2.5, 0.0, [track(0.0, 2.6, t, tid=tid)])
    t += 3.0
  assert sorted(z.gone) == list(range(12, 20))


def test_only_a_new_detection_of_the_same_track_cancels():
  z = SideZone(1, ZoneConfig())

  def run(t, outs):
    return z.update(t, 0.0, outs)["vanished_t"]

  run(1.0, [track(0.0, 2.6, 1.0, tid=1)])
  run(2.0, [track(0.0, 2.6, 1.0, tid=1)])
  assert run(3.5, [track(0.0, 2.6, 1.0, tid=1)]) == 1.0
  assert run(3.6, [track(-30.0, 2.6, 1.0, tid=1)]) == 1.0                                         # predicted out, not detected
  assert run(3.7, [track(-30.0, 2.6, 1.0, tid=1), track(0.0, 2.6, 3.7, tid=2)]) == 1.0            # another car, detected
  assert run(3.8, [track(-30.0, 2.6, 3.8, tid=1)]) is None                                       # the same one, detected (wherever it is)
