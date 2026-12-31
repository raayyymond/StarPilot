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
