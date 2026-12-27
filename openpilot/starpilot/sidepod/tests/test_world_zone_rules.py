"""Safety rules of the side zone (track/world/rules.py), made-up scenes only.  Every rule: the frozen behaviour reads free (or lets go) where it must
not, the rule closes it."""
import dataclasses
import math

import numpy as np
import pytest

from openpilot.starpilot.sidepod.tests.world_util import ZCFG, World, moving
from openpilot.starpilot.sidepod.track.world import NearEdge, WorldConfig, ZoneRules
from openpilot.starpilot.sidepod.track.world.zone import SideZone, ZoneTrack, quad_in_rect

CFG = WorldConfig()
FROZEN, NEW = ZoneRules.as_ported(), ZoneRules()
H = ZCFG.ego_half_width
FRONT = np.array([2.5, H])


def zone(rules, side=1):
  z = SideZone(side, ZCFG, CFG, rules)
  z.t0 = -10.0
  return z


def crosses(o, p, r):
  """does the straight line o -> p cross the upright rectangle r = (x0, x1, y0, y1)?"""
  t0, t1, d = 0.0, 1.0, p - o
  for i, (a, b) in enumerate(((r[0], r[1]), (r[2], r[3]))):
    if abs(d[i]) < 1e-9:
      if not a <= o[i] <= b:
        return False
    else:
      u, v = sorted(((a - o[i]) / d[i], (b - o[i]) / d[i]))
      t0, t1 = max(t0, u), min(t1, v)
  return t0 <= t1


def lane_line(z, t, y, hidden_by=None, side=1):
  """a painted line beside us, seen every 0.25 m by the front lens wherever nothing stands in between."""
  o = FRONT * (1, side)
  P = np.array([[x, side * y] for x in np.arange(-25, 25.01, 0.25)])
  if hidden_by is not None:
    x0, x1, y0, y1 = hidden_by
    r = (x0, x1, *sorted((side * y0, side * y1)))
    P = np.array([p for p in P if not crosses(o, p, r)])
  d = P - o
  z.add_view(t, o, np.arctan2(d[:, 1], d[:, 0]), np.hypot(d[:, 0], d[:, 1]))


def all_seen(z, t):
  az = np.arange(-math.pi, math.pi, 0.01)
  z.add_view(t, FRONT, az, np.full(len(az), 50.0))


def tk(tid=1, x=1.0, y=2.8, age=0.0, cls=0, L=4.6, W=1.85):
  return ZoneTrack(tid, cls, x, y, 0.0, L, W, np.diag([0.04, 0.04, 0.01]), age)


# ---------------------------------------------------------------- 1  seen empty
def free_places(rules, side, gap=0.3):
  """an undetected motorcycle (2.1 x 0.8 m) at every place along the zone -> the places at which the zone reads free."""
  out, n = [], 0
  x0, x1 = ZCFG.ego_rear - ZCFG.bsz_behind, ZCFG.ego_front
  for x in np.arange(x0 + 0.2, x1 - 0.2, 0.2):
    z = zone(rules, side)
    for t in (0.0, 0.1, 0.2, 0.3):
      lane_line(z, t, H + 3.3, (x - 1.05, x + 1.05, H + gap, H + gap + 0.8), side)
      a = z.step(t, [])
    n += 1
    out += [round(float(x), 1)] if a.state == "free" else []
  return out, n


@pytest.mark.parametrize("side", [1, -1])
def test_an_undetected_motorcycle_beside_us_never_reads_free(side):
  was, n = free_places(FROZEN, side)
  assert len(was) >= 5 and n > 30          # the hole of the 90 % rule is real ...
  assert free_places(NEW, side)[0] == []   # ... and closed


def test_a_really_empty_road_still_reads_free():
  z = zone(NEW)
  for t in np.arange(0.0, 1.0, 0.05):
    lane_line(z, t, H + 3.3)
    a = z.step(t, [])
  assert (a.state, a.block) == ("free", "")


def test_old_evidence_does_not_count():
  for rules, want in ((FROZEN, "free"), (NEW, "unknown")):
    z = zone(rules)
    for t in np.arange(0.0, 1.0, 0.05):
      all_seen(z, t)
      z.step(t, [])
    assert z.step(1.7, []).state == want


def test_the_hold_of_a_motorcycle_is_not_released_with_points_missing():
  """the vehicle is held, its boxes stop, the points beside it are seen, those behind it are not."""
  got = {}
  for name, rules in (("frozen", FROZEN), ("new", NEW)):
    z = zone(rules)
    z.step(0.0, [tk(x=2.8, y=H + 0.7, cls=2, L=2.1, W=0.8)])
    for t in np.arange(1.1, 2.0, 0.05):
      lane_line(z, t, H + 3.3, (3.2, 5.3, H + 0.3, H + 1.1))
      got[name] = z.step(t, [])
  assert got["new"].state == "occupied" and got["new"].cause == "hold"
  assert got["frozen"].state == "free"


# ---------------------------------------------------------------- 2  a false edge
def test_a_false_edge_inside_the_zone_does_not_make_free_easier():
  got = {}
  for name, rules in (("frozen", FROZEN), ("new", NEW)):
    z = zone(rules)
    e = NearEdge(True, 1.4, 0.05, -10.0, 10.0, 0.0, source="slot")
    for t in np.arange(0.0, 1.0, 0.05):
      z.window.append((t, 0, z.drivable(e)))         # only the points before the edge are seen
      got[name] = z.step(t, [], e)
  assert got["frozen"].state == "free" and got["new"].state == "unknown"


# ---------------------------------------------------------------- 3  tracks and boxes that are not (yet) a confirmed vehicle
def test_a_tentative_track_in_the_zone_blocks_free():
  for rules, want in ((FROZEN, ("free", "")), (dataclasses.replace(FROZEN, tentative_p=0.15), ("unknown", "tentative"))):
    z = zone(rules)
    all_seen(z, 0.0)
    a = z.step(0.0, [], None, None, [tk()])
    assert (a.state, a.block) == want


def test_a_tentative_track_elsewhere_or_long_unseen_does_not_block():
  z = zone(dataclasses.replace(FROZEN, tentative_p=0.15))
  all_seen(z, 0.0)
  assert z.step(0.0, [], None, None, [tk(y=8.0), tk(tid=2, age=0.5)]).state == "free"


def test_first_picture_with_a_car_beside_us_is_not_free():
  """FR-11 as far as `free` goes: the zone was seen empty, a car appears: from its first box on the zone does not read free."""
  w = World(rules=NEW)
  w.run(1.0, {}, rays=True)
  assert w.trk.answers["left"].state == "free"
  got = w.run(0.3, {"a": lambda t: (10.0 * t - 3.0, 3.0, 0.0)}, rays=True)
  first = next(i for i, (_, a) in enumerate(got) if a.state != "free")
  assert first <= 1 and all(a.state != "free" for _, a in got[first:])


def test_weak_boxes_in_the_zone_block_free():
  """boxes too weak to start a track (score 0.25 at the front of the zone, no track confirmed)."""
  rules = dataclasses.replace(FROZEN, weak_n=3)
  z = zone(rules)
  for k in range(3):
    all_seen(z, 0.05 * k)
    z.add_against(0.05 * k, "weak", 1)
    a = z.step(0.05 * k, [])
    assert (a.state, a.block) == (("free", "") if k < 2 else ("unknown", "weakBox"))
  all_seen(z, 0.7)
  assert z.step(0.7, []).state == "free"          # nothing is held: it ends with the boxes


def test_weak_boxes_reach_the_zone_through_the_tracker():
  w = World(rules=dataclasses.replace(FROZEN, weak_n=3, weak_score=0.12))
  w.run(1.0, {}, rays=True)
  got = w.run(0.4, {"a": lambda t: (10.0 * t - 3.0, 3.0, 0.0)}, rays=True, a=dict(score=0.13))        # below every score that starts a track
  assert not w.trk.tracks and got[-1][1].block == "weakBox"


def test_withheld_boxes_block_free():
  z = zone(dataclasses.replace(FROZEN, withheld_n=3))
  all_seen(z, 0.0)
  z.add_against(0.0, "withheld", 3)
  assert z.step(0.0, []).block == "withheld"
  z.drop_camera(None)
  all_seen(z, 0.1)
  assert z.step(0.1, []).state == "free"


def test_the_outline_of_a_long_vehicle_reaches_the_zone_without_a_corner_in_it():
  assert quad_in_rect([(9, 3), (9, 1), (-9, 1), (-9, 3)], (-4, 3.5, 1.4, 3.9))
  assert quad_in_rect([(9, 9), (9, -9), (-9, -9), (-9, 9)], (-4, 3.5, 1.4, 3.9))          # all around it
  assert not quad_in_rect([(9, 6), (9, 4), (-9, 4), (-9, 6)], (-4, 3.5, 1.4, 3.9))


# ---------------------------------------------------------------- 4  high trailers
def test_a_held_large_vehicle_is_not_released_by_the_road_seen_under_it():
  for rules, want in ((FROZEN, "free"), (dataclasses.replace(FROZEN, large_no_release=True), "occupied")):
    z = zone(rules)
    z.step(0.0, [tk(cls=1, L=9.0, W=2.5)])
    for t in np.arange(1.1, 3.0, 0.05):
      all_seen(z, t)                       # every ray from a lens at 0.9 m to the road stays below a deck at 1.1 m
      a = z.step(t, [])
    assert a.state == want


def test_a_large_vehicle_that_stops_just_outside_the_zone_blocks_free():
  """only the cab is placed; the trailer behind it is not."""
  for rules, want in ((FROZEN, "free"), (dataclasses.replace(FROZEN, large_p=0.3), "unknown")):
    z = zone(rules)
    all_seen(z, 0.0)
    assert z.step(0.0, [tk(cls=1, x=ZCFG.ego_front + 1.0 + 3.0, L=6.0, W=2.5)]).state == want
  z = zone(dataclasses.replace(FROZEN, large_p=0.3))
  all_seen(z, 0.0)
  assert z.step(0.0, [tk(cls=0, x=ZCFG.ego_front + 1.0 + 3.0, L=6.0)]).state == "free"         # a car there does not


# ---------------------------------------------------------------- 5  a box is no proof for its own place
def test_a_box_beside_the_zone_clears_no_point():
  got = {}
  for name, rules in (("off", FROZEN), ("on", dataclasses.replace(FROZEN, box_clear_margin=1.5))):
    w = World(rules=rules)
    w.run(0.6, {"far": lambda t: (10.0 * t + 1.0, H + 3.0 + 0.4 + 0.92, 0.0)}, far=dict(score=0.9))
    got[name] = max(z[2].sum() for z in w.trk.zones["left"].window)
  assert got["off"] > 0 and got["on"] == 0


# ---------------------------------------------------------------- 6  time
def test_free_needs_the_dwell():
  z = zone(dataclasses.replace(FROZEN, free_dwell_s=0.15))
  got = []
  for k in range(6):
    all_seen(z, 0.05 * k)
    got.append(z.step(0.05 * k, []).state)
  assert got == ["unknown"] * 3 + ["free"] * 3


def test_free_needs_three_consecutive_clear_cycles():
  """SR-01: 0.1 s cycles; one cycle that is not clear starts the count again."""
  z = zone(NEW)
  got = []
  for k in range(8):
    all_seen(z, 0.1 * k)
    got.append(z.step(0.1 * k, [], None, None, [tk()] if k == 4 else []).state)
  assert got == ["unknown"] * 2 + ["free"] * 2 + ["unknown"] * 3 + ["free"]
  z = zone(FROZEN)
  all_seen(z, 0.0)
  assert z.step(0.0, []).state == "free"


def test_no_free_from_a_tracker_that_gets_no_pictures():
  for rules, want in ((FROZEN, "free"), (dataclasses.replace(FROZEN, free_max_age_s=0.3), "unknown")):
    w = World(rules=rules)
    w.run(1.0, {}, rays=True)
    w.trk.publish(w.t + 0.1)
    assert w.trk.published["left"].state == "free"
    w.trk.publish(w.t + 2.0)
    assert w.trk.published["left"].state == want


# ---------------------------------------------------------------- the set as a whole
def random_scene(rng, rules, cfg=None):
  w = World(rules=rules, cfg=cfg)
  cars = {f"c{i}": moving(float(rng.uniform(-20, 20)), float(rng.uniform(2.0, 9.0)), float(rng.uniform(4, 16))) for i in range(4)}
  opts = {n: dict(score=float(rng.uniform(0.12, 0.9)), cls=int(rng.integers(0, 2))) for n in cars}
  out = []
  for k in range(6):
    out += w.run(0.5, cars, rays=bool(rng.random() < 0.7), **opts)
  return out


@pytest.mark.parametrize("seed", range(6))
def test_the_rules_never_read_free_where_the_frozen_zone_does_not(seed):
  a = random_scene(np.random.default_rng(seed), FROZEN)
  b = random_scene(np.random.default_rng(seed), NEW)
  assert all(x.state == "free" for (_, x), (_, y) in zip(a, b, strict=True) if y.state == "free")


def test_the_rules_are_the_default():
  a = random_scene(np.random.default_rng(9), None)          # nothing said: the default set
  b = random_scene(np.random.default_rng(9), NEW)
  assert [x for _, x in a] == [y for _, y in b] and NEW == ZoneRules.recommended() != FROZEN


@pytest.mark.parametrize("seed", range(3))
def test_left_and_right_give_the_same_answers(seed):
  out = []
  for side, s in (("left", 1), ("right", -1)):
    rng = np.random.default_rng(100 + seed)
    w = World(side=side, rules=NEW)
    cars = {f"c{i}": moving(float(rng.uniform(-15, 15)), s * float(rng.uniform(2.0, 9.0)), float(rng.uniform(6, 14))) for i in range(4)}
    out.append([(a.state, a.cause, a.block) for _, a in w.run(3.0, cars, rays=True)])
  assert out[0] == out[1]


# ---------------------------------------------------------------- the release of a hold is a question of its own
def held_zone(rules):
  z = zone(rules)
  z.step(0.0, [tk()])
  return z


def test_a_hold_needs_two_cycles_of_an_empty_zone():
  """one picture that happens to clear every point does not let go; the same over a whole cycle (0.1 s) does."""
  rules = dataclasses.replace(FROZEN, release_share=1.0, release_window_s=0.05, release_dwell_s=0.1)
  for n, want in ((1, "hold"), (3, "")):
    z = held_zone(rules)
    for k in range(5):
      t = 1.1 + 0.05 * k
      if k < n:
        all_seen(z, t)
      a = z.step(t, [])
      if k == 0:
        assert a.cause == "hold"
    assert (len(z.latch) == 0) == (want == "")


def test_a_hold_that_runs_out_is_unknown_and_never_free():
  got = {}
  for name, rules in (("frozen", FROZEN), ("new", dataclasses.replace(FROZEN, release_share=1.0, release_window_s=0.5, release_dwell_s=0.1, expired_unknown=True))):
    z = held_zone(rules)
    for t in np.arange(0.5, CFG.latch_s + 2.0, 0.05):      # all points but three: enough for free, by the frozen rule also for a release
      z.window.append((t, 0, np.arange(len(z.cells)) >= 3))
      got[name] = z.step(t, [])
      if name == "new":
        assert got[name].state != "free"
  assert got["frozen"].state == "free" and (got["new"].state, got["new"].block) == ("unknown", "expired")
  for t in np.arange(12.1, 12.5, 0.05):                    # seen completely empty: free again
    all_seen(z, t)
    a = z.step(t, [])
  assert a.state == "free"


@pytest.mark.parametrize("rules, share", [(NEW, 0.0), (FROZEN, 1.0)], ids=["default", "as_ported"])
def test_a_late_picture_does_not_count_longer_than_the_window(rules, share):
  """a picture that arrives after a newer one: the ported zone keeps it as long as the newer one before it (found by the native parity test)."""
  z = SideZone(1, ZCFG, WorldConfig(), rules)
  z.window.append((9.9, 0, np.zeros(len(z.cells), bool)))
  z.window.append((8.5, 0, np.ones(len(z.cells), bool)))
  assert z.seen_share(10.0, None, within=rules.free_window_s) == share


# ---------------------------------------------------------------- 7  a long vehicle whose track goes elsewhere (long_hold, off unless asked for)
# The scenes take `make(side, rules) -> (zone, see, step)`, so that test_world_native_zone.py runs the same ones on the C++ beside the reference.
LONG = dataclasses.replace(NEW, long_hold=True)
ENOUGH = 24          # of the 33 sample points: 23 are under 70 %


def reference_zone(side, rules):
  z = zone(rules, side)

  def see(t, n):
    z.window.append((t, 0, np.arange(33) < n))
  return z, see, z.step


class Held:
  """one vehicle that was in the zone at t = 0 and has stopped getting boxes there."""

  def __init__(self, make, side=1, rules=LONG, L=7.0, W=2.5, cls=0, both=False):
    self.side, self.L, self.W, self.cls, self.both = side, L, W, cls, both
    self.z, self.see, self._step = make(side, rules)
    self.step(0.0, [self.track(2.8)])

  def track(self, y, **kw):
    a = {"tid": 1, "x": 1.0, "y": self.side * y, "L": self.L, "W": self.W, "cls": self.cls}
    a.update(kw)
    return dataclasses.replace(tk(**a), both=self.both)

  def step(self, t, tracks=()):
    return self._step(t, list(tracks))

  def out(self, t):
    """its track is now well outside the zone."""
    return self.step(t, [self.track(9.0)])


def held(a):
  return (a.state, a.cause, a.ids) == ("occupied", "hold", (1,))


def scene_jump_out_while_road_unseen(make, side=1, **kw):
  v = Held(make, side, **kw)
  for t, n in ((0.1, 0), (0.2, 10), (0.3, ENOUGH - 1), (0.4, ENOUGH - 1)):
    v.see(t, n)
    assert held(v.out(t)), (t, n)


def scene_leaves_and_the_road_is_seen(make, side=1):
  v = Held(make, side)
  v.see(0.1, 10)
  assert held(v.out(0.1))
  v.see(0.2, ENOUGH)
  a = v.out(0.2)
  assert a.ids == () and (a.state, a.cause) == ("occupied", "hold")      # the usual short hold after "tracked elsewhere"
  a = v.out(0.6)
  assert a.state == "unknown" and a.ids == ()                              # not `free`: that still asks for every point


def scene_the_track_dies_while_held(make, side=1):
  v = Held(make, side)
  v.see(0.1, 10)
  assert held(v.out(0.1))
  v.see(0.2, ENOUGH - 1)
  assert held(v.step(0.2))
  v.see(0.5, ENOUGH)
  a = v.step(0.5)
  assert a.state == "unknown" and a.ids == ()


def scene_length_and_both_cameras(make, side=1):
  for kw, kept in (({"L": 5.5}, True), ({"L": 5.499}, False), ({"L": 4.6, "both": True}, True), ({"L": 4.6}, False), ({"L": 12.0, "both": True}, True)):
    v = Held(make, side, **kw)
    v.see(0.1, 10)
    a = v.out(0.1)
    assert held(a) == kept, (kw, a)
    v.see(0.2, 10)
    assert held(v.step(0.2)) == kept, kw


def scene_the_class_is_not_asked(make, cls, side=1):
  scene_jump_out_while_road_unseen(make, side, cls=cls)
  v = Held(make, side, cls=cls, L=4.6)
  v.see(0.1, 10)
  assert not held(v.out(0.1))


def scene_kept_stays_kept(make, side=1):
  """the second camera lapses, the fitted length shrinks: the vehicle the rule kept still waits for the road."""
  v = Held(make, side, L=6.0, both=True)
  v.see(0.1, 10)
  assert held(v.out(0.1))
  v.L, v.both = 4.0, False
  v.see(0.2, 10)
  assert held(v.out(0.2))


def scene_old_and_early_views_do_not_count(make, side=1):
  for seen_at, jump_at, goes in ((0.5, 1.4999, True), (0.5, 1.500002, False)):      # within the last 1.0 s
    v = Held(make, side)
    v.see(seen_at, ENOUGH)
    assert held(v.out(jump_at)) != goes, (seen_at, jump_at)
  v = Held(make, side)                                                               # and after its last moment in the zone
  v.see(0.1, ENOUGH)
  v.step(0.2, [v.track(2.8)])
  assert held(v.out(0.3))


def scene_back_in_the_zone_it_is_an_ordinary_hold(make, side=1):
  v = Held(make, side)
  v.see(0.1, 10)
  assert held(v.out(0.1))
  v.step(0.2, [v.track(2.8)])
  for t in (0.3, 0.4, 0.5):                       # lost inside the zone: every point, as ever
    v.see(t, ENOUGH + 5)
    assert held(v.step(t)), t


def scene_a_track_that_dies_inside_asks_for_every_point(make, side=1):
  v = Held(make, side)
  for t in (0.4, 0.5, 0.6):
    v.see(t, 32)
    assert held(v.step(t)), t


def scene_the_time_limit_is_unchanged(make, side=1):
  v = Held(make, side)
  assert held(v.out(0.1))
  v.see(9.9, 10)
  assert held(v.step(9.9))
  v.see(10.01, 10)
  a = v.step(10.01)
  assert (a.state, a.block, a.ids) == ("unknown", "", ())


def scene_a_longer_window_is_kept(make, side=1):
  v = Held(make, side, rules=dataclasses.replace(LONG, long_hold_window_s=2.0))
  v.see(0.1, ENOUGH)
  v.see(1.6, 0)
  assert not held(v.out(1.6))


def scene_off_it_goes_at_once(make, side=1):
  for rules in (NEW, FROZEN):
    v = Held(make, side, rules=rules, L=9.0, both=True)
    v.see(0.1, 0)
    assert not held(v.out(0.1))


def scene_merged(make, side=1):
  """the tracker merges two tracks: a hold that asks for every point keeps the joint hold asking for it."""
  for other_held, kept_by_rule_only in ((False, True), (True, False)):
    v = Held(make, side)
    if other_held:
      v.step(0.05, [v.track(2.8), v.track(2.8, tid=2)])
    v.see(0.1, 0)
    v.out(0.1)
    v.merged(1, 2)
    v.see(0.3, ENOUGH)
    a = v.step(0.3)
    assert (a.ids == ()) == kept_by_rule_only, (other_held, a)


def on_body(t, track):
  """a box partly on our own body tied to this track at `t`; with no other box of it the track grows old."""
  return dataclasses.replace(track, t_body=t)


def scene_body_boxes_do_not_renew_a_kept_hold(make, side=1):
  """its track is elsewhere and boxes partly on our body keep coming: the time limit stays a limit ..."""
  v = Held(make, side)
  for i in range(1, 100):
    assert held(v.step(i / 10, [on_body(i / 10, v.track(9.0))])), i
  for i in range(100, 200):
    a = v.step(i / 10, [on_body(i / 10, v.track(9.0))])
    if i >= 103:
      assert a.ids == () and a.state == "unknown", (i, a)


def scene_body_boxes_do_not_cancel_the_seen_road(make, side=1):
  """... and road seen empty lets a kept vehicle go although they keep coming."""
  v = Held(make, side)
  v.see(0.1, 10)
  assert held(v.step(0.1, [on_body(0.1, v.track(9.0))]))
  v.see(0.2, ENOUGH)
  a = v.step(0.2, [on_body(0.2, v.track(9.0))])
  assert a.ids == (), a
  a = v.step(0.7, [on_body(0.7, v.track(9.0))])
  assert a.state == "unknown" and a.ids == (), a


def scene_a_vehicle_half_hidden_by_our_body_stays(make, side=1):
  """only boxes on our body and its footprint in the zone: held for as long as they come, however much road is seen."""
  for went_first in (False, True):
    v = Held(make, side)
    if went_first:                                  # its track was elsewhere once and the rule kept it
      v.see(0.1, 10)
      assert held(v.out(0.1))
    for i in range(2, 300):
      v.see(i / 10, 33)
      a = v.step(i / 10, [on_body(i / 10, v.track(2.8, age=1.0))])
      assert held(a), (went_first, i, a)


Held.merged = lambda self, a, b: self.z.merged(a, b)

SCENES_7 = [scene_jump_out_while_road_unseen, scene_leaves_and_the_road_is_seen, scene_the_track_dies_while_held, scene_length_and_both_cameras,
            scene_kept_stays_kept, scene_old_and_early_views_do_not_count, scene_back_in_the_zone_it_is_an_ordinary_hold,
            scene_a_track_that_dies_inside_asks_for_every_point, scene_the_time_limit_is_unchanged, scene_a_longer_window_is_kept,
            scene_off_it_goes_at_once, scene_merged, scene_body_boxes_do_not_renew_a_kept_hold, scene_body_boxes_do_not_cancel_the_seen_road,
            scene_a_vehicle_half_hidden_by_our_body_stays]


def test_long_hold_is_off_in_both_sets_with_these_values():
  for r in (NEW, FROZEN):
    assert (r.long_hold, r.long_hold_length, r.long_hold_both_s, r.long_hold_share, r.long_hold_window_s) == (False, 5.5, 0.5, 0.7, 1.0)


@pytest.mark.parametrize("side", [1, -1])
@pytest.mark.parametrize("scene", SCENES_7, ids=lambda f: f.__name__[6:])
def test_long_hold(scene, side):
  scene(reference_zone, side=side)


def test_long_hold_never_answers_less_than_without_it():
  """random tracks in, out and gone, random looks: with the rule on the answer is never nearer to free than with it off."""
  rank = {"free": 0, "unknown": 1, "occupied": 2}
  stricter = 0
  for seed in range(20):
    rng = np.random.default_rng([seed, 7])
    side = 1 if seed % 2 else -1
    pair = [zone(NEW, side), zone(LONG, side)]
    t, ys = 0.0, {}
    for _ in range(400):
      t += float(rng.choice([0.05, 0.1, 0.35, 2.0], p=[0.6, 0.25, 0.13, 0.02]))
      for i in (1, 2, 3):
        if i not in ys or rng.random() < 0.05:
          ys[i] = float(rng.choice([2.8, 9.0]))
      tracks = [tk(tid=i, y=side * y, L=float(rng.choice([4.0, 8.0])), age=float(rng.choice([0.0, 0.0, 0.5]))) for i, y in ys.items() if rng.random() < 0.6]
      got = np.arange(33) < int(rng.choice([0, 10, ENOUGH - 1, ENOUGH, 33], p=[0.4, 0.3, 0.14, 0.14, 0.02]))
      old = int(rng.integers(1, 4)) if rng.random() < 0.02 else None
      answers = []
      for z in pair:
        z.window.append((t, 0, got))
        if old:
          z.merged(old, old % 3 + 1)
        answers.append(z.step(t, tracks))
      off, on = answers
      assert rank[on.state] >= rank[off.state], (seed, t, off, on)
      stricter += rank[on.state] > rank[off.state]
  assert stricter > 20, stricter


@pytest.mark.parametrize("went", [False, True])
def test_long_hold_does_not_keep_the_track_alive(went):
  """a hold the rule keeps does not keep its track: the tracker goes on as without the rule."""
  trk, k = tracked(LONG, {})
  z = trk.zones["left"]
  z.latch[k.id] = trk.t
  if went:
    z.went[k.id] = 1
  k.l = -50.0
  assert (k.id in {q.id for q in trk._zone_tracks(trk.pose)}) is not went
  assert (k.id in {q.id for q in trk._tentative(trk.pose)}) is went
  trk._prune()
  assert (k in trk.tracks) is not went


@pytest.mark.parametrize("cls", [0, 1, 2, 4])
def test_long_hold_does_not_ask_the_class(cls):
  scene_the_class_is_not_asked(reference_zone, cls)


CAMS = [
  ({("left", "front"): 0.0, ("left", "rear"): 0.0}, True),
  ({("right", "front"): 0.0, ("right", "rear"): -0.49}, True),
  ({("left", "front"): 0.0, ("left", "rear"): -0.5}, False),
  ({("left", "rear"): 0.0}, False),
  ({("left", "front"): 0.0, ("right", "rear"): 0.0}, False),          # one camera of each pod is not "both cameras of a pod"
  ({}, False),
]


def tracked(rules, cams):
  """a tracker with one real track (a car beside us), last seen by `cams` (s before now)."""
  w = World(sides=("left", "right"), rules=rules)
  w.run(0.6, {"a": moving(1.0, 2.8, 10.0)})
  k = w.trk.tracks[0]
  k.last_cam_t = {c: w.trk.t + t for c, t in cams.items()}
  return w.trk, k


@pytest.mark.parametrize("cams, both", CAMS)
def test_long_hold_both_cameras_of_one_pod(cams, both):
  """what the tracker tells the zone about a track."""
  for rules, want in ((LONG, both), (NEW, False)):
    trk, k = tracked(rules, cams)
    assert trk._zone_track(k, trk.pose, 0.0).both is want


# ---------------------------------------------------------------- long_hold never makes `free` come more often
def random_story(rng, side, steps=250):
  """made-up zone input: views (some late, each a part of the zone from either end), up to three tracks that come, leave, age,
  get boxes on our body and are sometimes merged."""
  t, state = 0.0, {}
  for _ in range(steps):
    t += float(rng.choice([0.05, 0.1, 0.35, 1.2], p=[0.45, 0.35, 0.18, 0.02]))
    views = []
    for _ in range(int(rng.integers(0, 3))):
      got = np.arange(33) < int(rng.choice([0, 10, 23, 24, 32, 33], p=[0.2, 0.2, 0.15, 0.15, 0.1, 0.2]))
      views.append((t - float(rng.choice([0.0, 0.05, 0.4, 1.5], p=[0.6, 0.2, 0.1, 0.1])), got[::-1] if rng.random() < 0.3 else got))
    for i in (1, 2, 3):
      if rng.random() < 0.04:
        state[i] = None if i in state and state[i] else (float(rng.choice([4.0, 8.0])), int(rng.choice([0, 1, 2], p=[0.7, 0.2, 0.1])))
      elif i not in state:
        state[i] = None
    tracks = []
    for i, kind in state.items():
      if kind and rng.random() < 0.8:
        k = tk(tid=i, y=side * float(rng.choice([2.8, 9.0])), L=kind[0], cls=kind[1], age=float(rng.choice([0.0, 0.0, 0.5])))
        tracks.append(on_body(t, k) if rng.random() < 0.25 else k)
    merge = (int(rng.integers(1, 4)), int(rng.integers(1, 4))) if rng.random() < 0.02 else None
    yield t, views, tracks, merge


def never_more_free(make, preset, window, seeds=6):
  """the same story with the rule off and on: at no step is the answer with it nearer to free -> (free without, steps made stricter)."""
  rank = {"free": 0, "unknown": 1, "occupied": 2}
  base = ZoneRules() if preset == "default" else ZoneRules.as_ported()
  on_rules = dataclasses.replace(base, long_hold=True, long_hold_window_s=window)
  free = stricter = 0
  for seed in range(seeds):
    side = 1 if seed % 2 else -1
    pair = [make(side, base), make(side, on_rules)]
    for t, views, tracks, merge in random_story(np.random.default_rng([seed, 11]), side):
      answers = []
      for z, _, step in pair:
        if merge and merge[0] != merge[1]:          # before the views: the paired zone compares both states here
          z.merged(*merge)
        getattr(z, "py", z).window.extend((tv, 0, got) for tv, got in views)
        answers.append(step(t, tracks))
      off, on = answers
      assert rank[on.state] >= rank[off.state], (preset, window, seed, t, off, on)
      free += off.state == "free"
      stricter += rank[on.state] > rank[off.state]
  return free, stricter


WINDOWS = [0.2, 0.5, 1.0, 1.5, 3.0, 5.0]


@pytest.mark.parametrize("window", WINDOWS)
@pytest.mark.parametrize("preset", ["default", "as_ported"])
def test_long_hold_never_makes_free_more_often(preset, window):
  free, stricter = never_more_free(reference_zone, preset, window)
  assert free > 20 and stricter > 0, (free, stricter)


def scene_a_long_window_does_not_reach_free(make, side=1):
  """without the strict set `free` counts every view still kept: the rule must not keep views for it."""
  v = Held(make, side, rules=dataclasses.replace(FROZEN, long_hold=True, long_hold_window_s=3.0))
  v.see(0.1, 33)
  a = v.out(0.1)
  assert a.ids == ()
  for t in (2.0, 2.5):
    assert v.step(t).state == "unknown", t


SCENES_7.append(scene_a_long_window_does_not_reach_free)


def scene_the_dwell_of_a_kept_hold_is_not_carried_over(make, side=1):
  """road seen empty while the rule kept a hold (and off had long dropped it) must not count for the same track's next hold."""
  v = Held(make, side, rules=dataclasses.replace(LONG, long_hold_window_s=0.2))
  assert held(v.out(0.1))
  v.see(0.2, 33)
  assert held(v.out(0.5))                         # every point seen for the release, not lately enough for long_hold
  v.step(2.0, [v.track(2.8)])
  v.see(2.4, 33)
  assert held(v.step(2.4))                        # a new hold: it starts its release_dwell_s now


SCENES_7.append(scene_the_dwell_of_a_kept_hold_is_not_carried_over)


def scene_a_second_time_limit_starts_its_own_dwell(make, side=1):
  """a kept hold runs into the time limit first (without the rule there is none): the next one's "seen empty since the limit" starts anew."""
  v = Held(make, side)
  v.step(0.2, [v.track(2.8, tid=2)])              # vehicle 1 last in the zone at 0, vehicle 2 at 0.2
  assert v.step(0.25, [v.track(9.0)]).ids == (1, 2)
  a = v.step(10.11)                               # the first hold's limit; nothing seen
  assert (a.state, a.ids) == ("occupied", (2,)), a
  v.see(10.15, 33)
  v.step(10.15)
  v.see(10.25, 33)
  a = v.step(10.25)                               # the second hold's limit
  assert (a.state, a.block, a.ids) == ("unknown", "expired", ()), a


SCENES_7.append(scene_a_second_time_limit_starts_its_own_dwell)


def scene_a_merge_does_not_carry_the_dwell_of_a_kept_hold(make, side=1):
  """a kept hold that takes over an ordinary one becomes ordinary: its release dwell starts anew."""
  v = Held(make, side, rules=dataclasses.replace(LONG, long_hold_window_s=0.2))
  assert held(v.out(0.1))
  v.see(0.1, 33)
  assert v.step(0.35, [v.track(2.8, tid=2)]).ids == (1, 2)    # every point seen, not lately enough for long_hold: vehicle 1's dwell starts
  v.merged(2, 1)
  v.see(0.4, 33)
  assert held(v.step(0.5))


def scene_a_kept_hold_starts_its_own_dwell(make, side=1):
  """its release dwell had started when its track turned up elsewhere and the rule kept it: the dwell starts anew."""
  v = Held(make, side, rules=dataclasses.replace(LONG, long_hold_window_s=0.2))
  v.see(0.1, 33)
  assert held(v.step(0.35))
  assert held(v.out(0.5))


SCENES_7.append(scene_a_kept_hold_starts_its_own_dwell)
SCENES_7.append(scene_a_merge_does_not_carry_the_dwell_of_a_kept_hold)
