"""Made-up scenes for the reference tracker (track/world/tracker.py): the two motion guesses, start / merge / end, own-car levels, the zone
through the whole tracker, late pictures, mirroring, publishing."""
import math
from dataclasses import fields

import numpy as np
import pytest

from openpilot.starpilot.sidepod.track.world import WorldConfig
from openpilot.starpilot.sidepod.track.world.config import SOURCE_LETTERS, sources
from openpilot.starpilot.sidepod.track.world.tracker import OWN, PARTIAL
from openpilot.starpilot.sidepod.tests.world_util import ZCFG, World, moving, standing


def car(w):
  return [tv for tv in w.trk.publish() if tv.cls in (0, 1)]


def passing(side="left", factor=1.0, T=2.5):
  """a car standing 4 m beside our lane, passed at 10 m/s."""
  s = 1 if side == "left" else -1
  w = World(side)
  w.run(T, {"a": standing(20.0, s * 4.0)}, a=dict(factor=factor))
  return w


def test_every_constant_has_a_source():
  src = sources()
  assert set(src) == {f.name for f in fields(WorldConfig)}
  assert all(v.split(":")[0].split(" ")[0].strip(",") in SOURCE_LETTERS for v in src.values()), src


def test_standing_car_passed_at_speed():
  w = passing()
  (a,) = car(w)
  X = w.pose(w.trk.t)[0]
  assert a.speed == 0.0
  assert math.hypot(a.x + X - 20.0, a.y - 4.0) < 0.5


def test_range_error_is_solved_by_the_changing_direction():
  w = passing(factor=0.75, T=2.6)
  (a,) = car(w)
  X = w.pose(w.trk.t)[0]
  assert abs(a.speed) < 0.5
  assert math.hypot(a.x + X - 20.0, a.y - 4.0) < 1.0


@pytest.mark.parametrize("share", [1.0, 0.5, 0.35])
def test_mover_in_our_direction_is_not_called_standing(share):
  w = World()
  out = []
  cars = {"a": moving(5.0, 3.5, share * w.v)}
  for _ in range(40):
    w.run(0.05, cars)
    out += [tv.speed == 0.0 for tv in car(w)]
  assert out and sum(out[10:]) * 0.05 <= 0.5


def test_oncoming_car_is_not_called_standing():
  w = World()
  out = []
  cars = {"a": moving(30.0, 4.0, -w.v, math.pi)}
  for _ in range(40):
    w.run(0.05, cars)
    out += [tv.speed == 0.0 for tv in car(w)]
  assert out and sum(out[10:]) * 0.05 <= 0.5


def test_one_number_from_front_camera_to_rear():
  w = World()
  ids = set()
  cars = {"a": standing(15.0, 4.0)}
  for _ in range(60):
    w.run(0.05, cars)
    ids |= {tv.id for tv in car(w)}
  assert len(ids) == 1


def test_two_boxes_of_one_picture_start_one_track():
  w = World(v=0.0)
  w.run(1.0, {"a": standing(9.0, 4.0), "b": standing(9.1, 4.05)})
  assert len(w.trk.tracks) == 1


@pytest.mark.parametrize("score,n", [(0.3, 0), (0.5, 1)])
def test_start_score_away_from_the_zone(score, n):
  w = World(v=0.0)
  w.run(1.0, {"a": standing(9.0, 9.0)}, a=dict(score=score))
  assert len(car(w)) == n


def test_weak_box_near_the_zone_may_start():
  w = World(v=0.0)
  w.run(2.0, {"a": standing(5.0, 3.0)}, a=dict(score=0.25))
  assert len(w.trk.tracks) == 1


def test_own_boxes_never_start_confirm_or_occupy():
  w = World()
  out = w.run(3.0, {"glow": lambda t: (w.v * t + 1.0, 2.9, 0.0)}, glow=dict(own=OWN))
  assert not w.trk.tracks and all(a.cause not in ("vehicle", "hold") for _, a in out)


def test_partial_box_never_starts():
  w = World(v=0.0)
  w.run(2.0, {"a": standing(5.0, 3.0)}, a=dict(own=PARTIAL))
  assert not w.trk.tracks


def test_partial_box_feeds_a_confirmed_track_for_one_second_only():
  w = World(v=0.0)
  cars = {"a": standing(5.0, 3.0)}
  w.run(1.0, cars)
  w.run(0.9, cars, a=dict(own=PARTIAL))
  assert w.trk.tracks[0].t_seen > 1.8 and w.trk.tracks[0].t_clear < 1.0
  w.run(1.0, cars, a=dict(own=PARTIAL))
  assert w.trk.tracks[0].t_seen < 2.1


def test_no_start_inside_our_own_car():
  w = World(v=0.0)
  w.run(1.0, {"a": standing(1.0, 1.0)})
  assert not w.trk.tracks


def test_car_beside_us_dropped_for_3_s_stays_occupied():
  w = World(v=0.0)
  w.run(1.5, {"a": standing(1.0, 3.2)})
  out = w.run(3.0, {})
  assert all(a.state == "occupied" for _, a in out)
  assert out[-1][1].cause == "hold" and w.trk.tracks          # not ended by misses while the zone holds it


def test_dropped_car_is_released_when_the_zone_is_seen_empty():
  w = World(v=0.0)
  w.run(1.5, {"a": standing(1.0, 3.2)})
  assert w.run(2.0, {}, rays=True)[-1][1].state == "free"


def test_dropped_car_is_released_after_the_cap():
  w = World(v=0.0)
  w.run(1.5, {"a": standing(1.0, 3.2)})
  assert w.run(11.0, {})[-1][1].state == "unknown" and not w.trk.tracks


def test_standing_car_in_the_zone_longer_than_the_cap():
  w = World(v=0.0)
  out = w.run(13.0, {"a": standing(1.0, 3.2)})
  assert all(a.state == "occupied" for _, a in out[40:])


@pytest.mark.parametrize("y", [2.0, 1.6])
def test_published_rectangle_never_overlaps_ours(y):
  w = World(v=0.0)
  w.run(1.5, {"a": standing(5.0, y)})
  (a,) = car(w)
  c, s = abs(math.cos(a.heading)), abs(math.sin(a.heading))
  assert a.y - (s * a.length + c * a.width) / 2 >= ZCFG.ego_half_width - 0.02


def test_mirrored_scene_gives_the_mirrored_answer():
  res = {}
  for side, s in (("left", 1), ("right", -1)):
    w = World(side)
    cars = {"a": standing(18.0, s * 3.5), "b": moving(-8.0, s * 3.2, 13.0)}
    ans = w.run(3.0, cars, rays=True)
    res[side] = ([(tv.id, round(tv.x, 6), round(s * tv.y, 6), round(tv.speed, 6)) for tv in car(w)], [(a.state, a.cause) for _, a in ans])
  assert res["left"] == res["right"]


def test_late_picture_matches_in_order():
  w, ref = World(), World()
  cars = {"a": moving(5.0, 3.5, 7.0)}
  w.run(1.0, cars)
  ref.run(1.0, cars)
  p0, p1 = w.picture(1.0, "front", cars), w.picture(1.03, "rear", cars)
  assert ref.trk.frame(p0) and ref.trk.frame(p1)
  assert w.trk.frame(p1) and w.trk.frame(p0)                   # the older one arrives second
  a, b = car(w)[0], car(ref)[0]
  assert math.hypot(a.x - b.x, a.y - b.y) < 0.15 and w.trk.t == pytest.approx(1.03)


def test_too_old_picture_is_refused():
  w = World()
  cars = {"a": standing(12.0, 4.0)}
  w.run(1.0, cars)
  assert not w.trk.frame(w.picture(0.5, "front", cars)) and w.trk.stats["refused_late"] == 1


def test_publish_at_reference_time_is_output_only():
  w = World()
  w.run(2.0, {"a": moving(2.0, 3.5, 13.0)})
  (a,) = car(w)
  x0 = w.trk.tracks[0].xM.copy()
  (b,) = [t for t in w.trk.publish(w.trk.t + 0.1, w.pose(w.trk.t + 0.1)) if t.cls == 0]
  assert b.x - a.x == pytest.approx((a.speed - w.v) * 0.1, abs=0.05)
  assert np.array_equal(x0, w.trk.tracks[0].xM)


def test_calibration_change_keeps_the_tracks():
  w = passing(T=1.5)
  ids = [k.id for k in w.trk.tracks]
  w.trk.set_calibration(("left", "front"))
  w.run(0.3, {"a": standing(20.0, 4.0)})
  assert [k.id for k in w.trk.tracks] == ids


def test_non_finite_state_is_dropped_and_the_zone_keeps_holding():
  w = World(v=0.0)
  w.run(1.5, {"a": standing(1.0, 3.2)})
  w.trk.tracks[0].xS[:] = np.nan
  w.trk.tracks[0].xM[:] = np.nan
  out = w.run(0.5, {})
  assert not w.trk.tracks and w.trk.stats["non_finite_dropped"] == 1 and out[-1][1].state == "occupied"


def test_capacity():
  w = World(v=0.0, cfg=WorldConfig(max_tracks=3))
  w.run(1.0, {f"c{i}": standing(4.0 + 6.0 * (i % 3), 5.0 + 6.0 * (i // 3)) for i in range(6)})
  assert len(w.trk.tracks) <= 3


def test_edge_reaches_the_zone_answer():
  xs = np.arange(-20.0, 20.1, 1.0)
  e = {"left": (xs, np.full(len(xs), 0.93 + 1.5), np.ones(len(xs), bool), np.full(len(xs), 0.01))}
  w = World(v=5.0, cfg=WorldConfig(no_lane=True))
  out = w.run(2.0, {}, rays=True, edges=e)
  assert (out[-1][1].state, out[-1][1].cause) == ("occupied", "noLane") and w.trk.edges["left"].dist == pytest.approx(1.5)


def test_clear_is_free_and_nothing_seen_is_unknown():
  assert World().run(1.0, {}, rays=True)[-1][1].state == "free"
  a = World().run(1.0, {})[-1][1]
  assert (a.state, a.cause) == ("unknown", "noEvidence")


def test_left_and_right_pod_in_one_list():
  w = World(v=0.0, sides=("left", "right"))
  w.run(1.0, {"a": standing(1.0, 3.2)})
  assert w.trk.answers["left"].state == "occupied" and w.trk.answers["right"].state == "unknown"


def test_line_map_near_edge_is_taken_as_it_is():
  from openpilot.starpilot.sidepod.track.world import NearEdge
  w = World(v=5.0, cfg=WorldConfig(no_lane=True))
  out = w.run(2.0, {}, rays=True, edges={"left": NearEdge(True, 1.2, 0.1, -1.0, 3.7, 0.2, 4)})
  assert w.trk.edges["left"].line_id == 4 and out[-1][1].cause != "noLane"      # the line map never raises noLane


def test_edge_not_known_is_never_free_by_itself():
  from openpilot.starpilot.sidepod.track.world import NearEdge
  w = World(v=5.0)
  assert w.run(1.0, {}, edges={"left": NearEdge()})[-1][1].state == "unknown"
