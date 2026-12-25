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
