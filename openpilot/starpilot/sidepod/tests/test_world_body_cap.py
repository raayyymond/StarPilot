"""Rule body_cap (track/world/rules.py, off in both sets), made-up scenes only: a hold that only boxes partly on our own body carry answers `unknown`
after body_cap_s of renewal while we move; never `free`."""
import dataclasses

import numpy as np
import pytest

from openpilot.starpilot.sidepod.tests import test_world_zone_rules as ZR
from openpilot.starpilot.sidepod.tests.world_util import World, moving, standing
from openpilot.starpilot.sidepod.track.world import ZoneRules
from openpilot.starpilot.sidepod.track.world.tracker import PARTIAL

CAP = dataclasses.replace(ZR.NEW, body_cap=True, body_cap_s=3.0)
MOVING = 10.0


def capped(a):
  return (a.state, a.cause, a.block, a.ids, a.probability) == ("unknown", "noEvidence", "bodyCap", (), 0.0)


class Ghost:
  """one vehicle that was in the zone at t = 0; from then on only boxes partly on our body carry its hold (its track grows old)."""

  def __init__(self, make, side=1, rules=CAP, y=2.8):
    self.side, self.y, self.t = side, y, 0.0
    self.seen_at = 0.0                            # its last normal box
    self.z, self.see, self._step = make(side, rules)
    self.step_at(0.0, [self.track()])

  def track(self, tid=1, **kw):
    a = {"tid": tid, "x": 1.0, "y": self.side * self.y}
    a.update(kw)
    return ZR.tk(**a)

  def step_at(self, t, tracks, speed=MOVING):
    return self._step(t, list(tracks), speed=speed)

  def run(self, seconds, speed=MOVING, body=True, more=(), gone=False):
    """10 Hz -> the answers.  gone: the tracker has no track of it any more."""
    out = []
    for _ in range(round(seconds * 10)):
      self.t = round(self.t + 0.1, 6)
      k = self.track(age=round(self.t - self.seen_at, 6))
      mine = [] if gone else [ZR.on_body(self.t, k) if body else k]
      out.append(self.step_at(self.t, [*mine, *more], speed))
    return out

  def fired_after(self, limit=1000.0, speed=MOVING):
    """-> the time of the first answer that is not `occupied` (then it must be the cap's)."""
    while self.t < limit:
      a = self.run(0.1, speed)[0]
      if a.state != "occupied":
        assert capped(a), (self.t, a)
        return self.t
    return None


def scene_the_cap_ends_the_hold_as_unknown(make, side=1):
  g = Ghost(make, side)
  assert 3.2 <= g.fired_after() <= 3.6           # the sighting counts for zone_seen_s, then 3 s of body boxes
  assert all(capped(a) for a in g.run(30.0))


def scene_a_track_drifted_out_of_the_zone(make, side=1):
  """no normal box has shown it outside, so the hold is still there; the cap ends it all the same."""
  g = Ghost(make, side)
  g.run(0.3)
  g.y = 9.0
  assert 3.2 <= g.fired_after() <= 3.6
  assert all(capped(a) for a in g.run(10.0))


def scene_the_default_values(make, side=1):
  """the 300 s of body boxes only of the review: unknown from 30 s of driving on."""
  g = Ghost(make, side, rules=dataclasses.replace(ZR.NEW, body_cap=True))
  assert 30.2 <= g.fired_after(40.0) <= 30.6
  assert all(capped(a) for a in g.run(300.0 - g.t))


def scene_a_red_light_is_not_counted(make, side=1):
  g = Ghost(make, side)
  g.run(0.4, speed=0.0)
  for speed in (0.0, 1.0, -1.0):                 # standing, and not faster than body_cap_speed
    assert all((a.state, a.cause, a.ids) == ("occupied", "hold", (1,)) for a in g.run(60.0, speed=speed)), speed


def scene_reversing_is_moving(make, side=1):
  g = Ghost(make, side)
  assert g.fired_after(speed=-3.0) is not None


def scene_stop_and_go_adds_up(make, side=1):
  g = Ghost(make, side)
  assert all(a.state == "occupied" for a in g.run(2.0))
  assert all(a.state == "occupied" for a in g.run(20.0, speed=0.0))       # standing: nothing counted, nothing cleared
  t = g.t
  assert 1.1 <= g.fired_after() - t <= 1.6


def scene_a_footprint_seen_again_clears_the_count(make, side=1):
  g = Ghost(make, side)
  g.run(2.5)
  g.t = g.seen_at = 2.6
  assert g.step_at(2.6, [g.track()]).cause == "vehicle"
  assert 3.2 <= g.fired_after() - 2.6 <= 3.6


def scene_a_clear_box_in_the_zone_clears_the_count(make, side=1):
  g = Ghost(make, side)
  g.run(2.5)
  getattr(g.z, "py", g.z).note_clear(2.6)
  t = g.fired_after()
  assert 5.6 <= t <= 6.2, t


def scene_an_unconfirmed_track_in_the_zone_clears_the_count(make, side=1):
  g = Ghost(make, side)
  g.run(2.5)
  g.t = 2.6
  g._step(2.6, [ZR.on_body(2.6, g.track(age=2.6))], speed=MOVING, tentative=[g.track(tid=9)])
  assert 2.9 <= g.fired_after() - 2.6 <= 3.6


def scene_a_real_vehicle_ends_the_unknown(make, side=1):
  g = Ghost(make, side)
  g.fired_after()
  g.t = g.seen_at = round(g.t + 0.1, 6)
  a = g.step_at(g.t, [g.track()])
  assert (a.state, a.cause, a.ids) == ("occupied", "vehicle", (1,))
  t = g.t
  assert 3.2 <= g.fired_after() - t <= 3.6       # and counts from nothing


def scene_another_vehicle_in_the_zone_wins(make, side=1):
  g = Ghost(make, side)
  g.fired_after()
  a = g.run(0.1, more=[g.track(tid=2)])[0]
  assert (a.state, a.cause) == ("occupied", "vehicle") and 2 in a.ids, a


def scene_free_has_to_be_earned(make, side=1):
  """after the cap: road seen empty does not make it free while the body boxes keep coming; once they stop it does, by the normal rules."""
  g = Ghost(make, side)
  g.fired_after()
  for _ in range(30):
    g.see(round(g.t + 0.1, 6), 33)
    assert capped(g.run(0.1)[0])
  states = []
  for _ in range(40):
    g.see(round(g.t + 0.1, 6), 33)
    states.append(g.run(0.1, gone=True)[0])
  assert capped(states[0]) and states[-1].state == "free", states[-1]
  first = next(i for i, a in enumerate(states) if a.state == "free")
  assert first >= 4 and all(a.state in ("unknown",) for a in states[:first]), first


def scene_an_unseen_road_stays_unknown(make, side=1):
  """the body boxes stop and nothing is seen: the entry runs out at the time limit and leaves `unknown`."""
  g = Ghost(make, side)
  g.fired_after()
  assert all(a.state == "unknown" for a in g.run(30.0, gone=True))


def scene_a_kept_hold_is_not_counted(make, side=1):
  """long_hold: its track went elsewhere and the rule keeps it; body boxes renew nothing, the time limit stands, the cap does not touch it."""
  g = Ghost(make, side, rules=dataclasses.replace(CAP, long_hold=True, long_hold_length=1.0, body_cap_s=1.0))
  out = []
  for i in range(1, 100):
    out.append(g.step_at(i / 10, [ZR.on_body(i / 10, g.track(y=side * 9.0))]))
  assert all((a.state, a.cause, a.ids) == ("occupied", "hold", (1,)) for a in out), out[-1]


def scene_long_hold_on_an_ordinary_hold_is_capped(make, side=1):
  g = Ghost(make, side, rules=dataclasses.replace(CAP, long_hold=True, long_hold_length=1.0))
  assert 3.2 <= g.fired_after() <= 3.6


def two(g, age1, body1, age2, body2):
  """one step with vehicles 1 and 2, each with or without a box partly on our body."""
  g.t = round(g.t + 0.1, 6)
  k1, k2 = g.track(age=round(g.t - age1, 6)), g.track(tid=2, age=round(g.t - age2, 6))
  return g.step_at(g.t, [ZR.on_body(g.t, k1) if body1 else k1, ZR.on_body(g.t, k2) if body2 else k2])


def scene_merged_counts_the_lesser(make, side=1):
  g = Ghost(make, side)
  g.step_at(0.0, [g.track(tid=2)])
  for _ in range(20):
    two(g, 0.0, True, 0.0, False)               # only vehicle 1 collects time
  for _ in range(5):
    two(g, 0.0, True, 0.0, True)                # vehicle 2: half a second
  g.z.merged(1, 2)
  t = g.t
  while g.t < t + 5.0:
    g.t = round(g.t + 0.1, 6)
    a = g.step_at(g.t, [ZR.on_body(g.t, g.track(tid=2, age=g.t))])
    if a.state != "occupied":
      break
  assert capped(a) and 2.2 <= g.t - t <= 2.9, (g.t - t, a)


def scene_merged_is_capped_only_if_all_were(make, side=1):
  g = Ghost(make, side)
  g.step_at(0.0, [g.track(tid=2)])
  out = [two(g, 0.0, True, 0.0, False) for _ in range(40)]
  assert (out[-1].state, out[-1].ids) == ("occupied", (2,)), out[-1]      # vehicle 1 is capped, vehicle 2 is not
  g.z.merged(1, 2)
  a = g.step_at(round(g.t + 0.1, 6), [ZR.on_body(round(g.t + 0.1, 6), g.track(tid=2, age=round(g.t + 0.1, 6)))])
  assert (a.state, a.ids) == ("occupied", (2,)), a


def scene_a_clock_restart_keeps_the_count(make, side=1):
  g = Ghost(make, side)
  g.run(2.5)
  g.z.restart(500.0)
  getattr(g.z, "py", g.z).t0 = 490.0
  g.t = 500.0
  t = g.fired_after(600.0)
  assert t - 500.0 <= 1.5, t


def scene_a_long_gap_counts_once(make, side=1):
  g = Ghost(make, side)
  g.run(1.0)
  g.t += 8.0
  assert g.run(0.1)[0].state == "occupied"


SCENES = [v for k, v in sorted(globals().items()) if k.startswith("scene_")]


def reference_zone(side, rules):
  z = ZR.zone(rules, side)

  def see(t, n):
    z.window.append((t, 0, np.arange(33) < n))
  return z, see, z.step


def test_body_cap_is_off_in_both_sets_with_these_values():
  for r in (ZR.NEW, ZR.FROZEN):
    assert (r.body_cap, r.body_cap_s, r.body_cap_speed) == (False, 30.0, 1.0)


@pytest.mark.parametrize("side", [1, -1])
@pytest.mark.parametrize("scene", SCENES, ids=lambda f: f.__name__[6:])
def test_body_cap(scene, side):
  scene(reference_zone, side=side)


def test_off_holds_as_before():
  g = Ghost(reference_zone, rules=ZR.NEW)
  g.run(0.4)
  assert all((a.state, a.cause, a.ids) == ("occupied", "hold", (1,)) for a in g.run(300.0))
  assert g.z.body_s == {} and g.z.capped == {} and g.z.t_prev is None


# ---------------------------------------------------------------- never a `free` that the zone without the rule would not give
def cap_never_more_free(make, preset, long_hold, seeds=4):
  """the same story with the rule off and on: the answer is the same, or `occupied` without it and `unknown` with it.  -> (free, capped steps)."""
  base = dataclasses.replace(ZoneRules() if preset == "default" else ZoneRules.as_ported(), long_hold=long_hold)
  on_rules = dataclasses.replace(base, body_cap=True, body_cap_s=0.3)
  free = changed = 0
  for seed in range(seeds):
    side = 1 if seed % 2 else -1
    pair = [make(side, base), make(side, on_rules)]
    rng = np.random.default_rng([seed, 23])
    speed = 0.0
    for t, views, tracks, merge in ZR.random_story(np.random.default_rng([seed, 11]), side, steps=350):
      if rng.random() < 0.05:
        speed = float(rng.choice([0.0, 0.5, 5.0, 20.0]))
      tracks = [ZR.on_body(t, dataclasses.replace(k, age=1.0)) if rng.random() < 0.5 else k for k in tracks]
      answers = []
      for z, _, step in pair:
        if merge and merge[0] != merge[1]:
          z.merged(*merge)
        getattr(z, "py", z).window.extend((tv, 0, got) for tv, got in views)
        answers.append(step(t, tracks, speed=speed))
      off, on = answers
      if off.state != on.state:
        assert (off.state, on.state, on.block) == ("occupied", "unknown", "bodyCap"), (preset, seed, t, off, on)
        changed += 1
      assert (off.state == "free") == (on.state == "free"), (preset, seed, t, off, on)
      free += off.state == "free"
  return free, changed


@pytest.mark.parametrize("long_hold", [False, True])
@pytest.mark.parametrize("preset", ["default", "as_ported"])
def test_body_cap_never_makes_free_more_often(preset, long_hold):
  free, changed = cap_never_more_free(reference_zone, preset, long_hold)
  assert free > 20 and changed > 20, (free, changed)


# ---------------------------------------------------------------- through the whole tracker
def ghost_drive(make_world, side, seconds, v=MOVING, rules=None, rays=True):
  """a car beside us, seen clearly for 2 s, then only in boxes partly on our body -> [(t, answer)] of the second part."""
  s = 1.0 if side == "left" else -1.0
  w = make_world(side=side, v=v, rules=rules)
  cars = {"a": moving(1.0, s * 3.2, v) if v else standing(1.0, s * 3.2)}
  w.run(2.0, cars, rays=rays)
  assert w.trk.answers[side].cause == "vehicle"
  return w.run(seconds, cars, a=dict(own=PARTIAL), rays=rays)


@pytest.mark.parametrize("side", ["left", "right"])
def test_the_tracker_answers_unknown_after_the_cap(side):
  rules = dataclasses.replace(ZR.NEW, body_cap=True, body_cap_s=5.0)
  out = ghost_drive(World, side, 20.0, rules=rules)
  first = next(i for i, (_, a) in enumerate(out) if a.state != "occupied")
  assert 5.0 <= out[first][0] - 2.0 <= 7.0
  assert all(a.state == "unknown" and a.block == "bodyCap" and not a.ids for _, a in out[first:])
  off = ghost_drive(World, side, 20.0, rules=ZR.NEW)
  assert all(a.state == "occupied" for _, a in off)


def test_the_tracker_over_300_s_of_body_boxes():
  out = ghost_drive(World, "left", 300.0, rules=dataclasses.replace(ZR.NEW, body_cap=True))
  first = next(i for i, (_, a) in enumerate(out) if a.state != "occupied")
  assert 30.0 <= out[first][0] - 2.0 <= 33.0, out[first]
  assert all(a.state == "unknown" and a.block == "bodyCap" for _, a in out[first:])


@pytest.mark.parametrize("side", ["left", "right"])
def test_the_tracker_at_a_red_light(side):
  out = ghost_drive(World, side, 60.0, v=0.0, rules=dataclasses.replace(ZR.NEW, body_cap=True))
  assert all(a.state == "occupied" for _, a in out)


def test_the_tracker_notes_clear_boxes_in_the_zone():
  """a second car clear of our body that reaches into the zone is evidence: the ghost's count does not run while it is there."""
  rules = dataclasses.replace(ZR.NEW, body_cap=True, body_cap_s=2.0)
  w = World(v=0.0, rules=rules)
  w.run(2.0, {"b": standing(1.0, 3.2)})
  z = w.trk.zones["left"]
  assert z.clear_t is not None and z.clear_t > 1.9
  t = z.clear_t
  w.run(1.0, {"b": standing(1.0, 3.2)}, b=dict(own=PARTIAL))
  assert z.clear_t == t
