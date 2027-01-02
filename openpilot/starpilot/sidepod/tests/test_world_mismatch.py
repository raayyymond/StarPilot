"""Rule 9 of the new tracker's zone (track/world): a confirmed track that stays away from its own sightings may not let the zone it could be in read
free.  Made-up scenes and made-up states only; the C++ is held against the Python reference."""
import dataclasses
import math
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.starpilot.sidepod.tests import world_compare as WC, world_scenes as S, world_state as WS
from openpilot.starpilot.sidepod.tests.native_api import needs_test_api
from openpilot.starpilot.sidepod.tests.test_world_native_step import rand_case
from openpilot.starpilot.sidepod.tests.world_util import ZCFG, World, standing
from openpilot.starpilot.sidepod.track.world import WorldTracker, ZoneRules, tracker as T, wiring
from openpilot.starpilot.sidepod.track.world.config import WorldConfig
from openpilot.starpilot.sidepod.track.world.zone import SideZone, ZoneTrack

NEW = ZoneRules()
OFF = dataclasses.replace(NEW, mismatch_m=None)
ONLY = dataclasses.replace(ZoneRules.as_ported(), mismatch_m=2.0)
O = (2.5, 0.9)                              # the front camera of the left pod
IN_ZONE, FAR = (0.0, 2.5), (14.0, 2.5)


@pytest.fixture(autouse=True)
def rules(monkeypatch):
  return WS.use_rules(monkeypatch, "default")


# ---------------------------------------------------------------- the rule itself
class Bench:
  """one confirmed track at `at`; see(t, g) = a clear box whose ground point is g."""

  def __init__(self, at, rules=NEW):
    self.w = WorldTracker(ZCFG, None, ("left",), rules=rules)
    self.k = T.Track(1, 0.0)
    self.k.conf, self.k.stand = True, True
    self.k.xS = np.array([at[0], at[1], 0.0])

  def see(self, t, g, own=0):
    d = (g[0] - O[0], g[1] - O[1])
    self.w._mismatch(self.k, SimpleNamespace(own=own, R=math.hypot(*d), az=math.atan2(d[1], d[0])), SimpleNamespace(t=t, pose=(0.0, 0.0, 0.0)), O)
    return 1 in self.w.zones["left"].mis

  def run(self, g, n=11, t0=10.0, dt=0.05, **kw):
    return [self.see(t0 + i * dt, g, **kw) for i in range(n)]


def test_it_fires_after_half_a_second_and_not_before():
  assert Bench(FAR).run(IN_ZONE) == [False] * 10 + [True]
  assert not any(Bench(FAR).run(IN_ZONE, n=9))          # 0.4 s


@pytest.mark.parametrize("at, g", [(FAR, IN_ZONE), (IN_ZONE, FAR)])
def test_either_place_in_the_zone_counts(at, g):
  assert Bench(at).run(g)[-1]


def test_far_from_the_zone_nothing_is_marked():
  assert not any(Bench((20.0, 8.0)).run((12.0, 8.0), n=40))


@pytest.mark.parametrize("r, off, counts", [(4.0, 1.9, False), (4.0, 2.1, True), (20.0, 4.8, False), (20.0, 5.2, True)])
def test_the_allowed_distance_is_the_larger_of_two_metres_and_a_quarter_of_the_range(r, off, counts):
  g = (O[0] - r, O[1])
  b = Bench((g[0] + off, g[1]))
  b.see(10.0, g)
  assert (b.k.mis_since == 10.0) is counts


def test_one_agreeing_sighting_clears_it():
  b = Bench(FAR)
  assert b.run(IN_ZONE)[-1]
  assert not b.see(10.55, (14.2, 2.5))
  assert not any(b.run(IN_ZONE, n=10, t0=10.6))           # and the half second starts again
  assert b.see(11.1, IN_ZONE)


def test_a_long_pause_starts_the_count_again():
  b = Bench(FAR)
  b.run(IN_ZONE, n=8)                                     # 0.35 s
  assert not any(b.run(IN_ZONE, n=10, t0=11.0))
  assert b.see(11.5, IN_ZONE)


def test_what_does_not_count():
  assert not any(Bench(FAR).run(IN_ZONE, n=30, own=1))
  b = Bench(FAR)
  b.k.conf = False
  assert not any(b.run(IN_ZONE, n=30))
  assert not any(Bench(FAR, OFF).run(IN_ZONE, n=30))


# ---------------------------------------------------------------- the zone
def zone(rules=ONLY):
  z = SideZone(1, ZCFG, WorldConfig(), rules)
  z.t0 = -10.0
  return z


def seen_empty(z, t):
  az = np.arange(-math.pi, math.pi, 0.01)
  z.add_view(t, np.array(O), az, np.full(len(az), 50.0))


def test_the_mark_withholds_free_for_as_long_as_the_sightings_are_recent():
  z = zone()
  z.mis[1] = 1.0
  got = []
  for t in (1.0, 1.3, 1.35):
    seen_empty(z, t)
    got.append(z.step(t, []))
  assert [(a.state, a.block) for a in got] == [("unknown", "mismatch"), ("unknown", "mismatch"), ("free", "")]


def test_the_mark_never_touches_occupied_and_goes_with_a_restart():
  z = zone()
  z.mis[1] = 1.0
  seen_empty(z, 1.0)
  assert z.step(1.0, [ZoneTrack(1, 0, 0.0, 2.6, 0.0, 4.6, 1.85, np.diag([0.04, 0.04, 0.01]), 0.0)]).state == "occupied"
  c = z.copy()
  c.mis.clear()
  assert z.mis == {1: 1.0}
  z.restart(1.1)
  assert not z.mis


# ---------------------------------------------------------------- whole scenes: a car that stands behind us, whose range reading changes
SCENES = [(-6.0, 6.2, 1.8, 0.8), (-6.0, 5.5, 0.7, 1.5), (-6.0, 6.2, 0.6, 1.4), (-9.0, 6.2, 0.6, 1.4), (-7.5, 5.5, 0.7, 1.5)]


def pictures(w, x, y, f1, f2):
  """the made-up drive: empty road, 1 s with the range read at f1, then 1.5 s at f2."""
  for seconds, cars, f in ((1.0, {}, 1.0), (1.0, {"a": standing(x, y)}, f1), (1.5, {"a": standing(x, y)}, f2)):
    for _ in range(int(round(seconds / 0.025))):
      yield w.picture(w.t, "front" if w.k % 2 == 0 else "rear", cars, rays=True, a=dict(factor=f))
      w.k += 1
      w.t += 0.025


def answers(scene, rules):
  w = World(v=0.0, rules=rules)
  out = []
  for pic in pictures(w, *scene):
    w.trk.frame(pic)
    a = w.trk.answers.get("left")
    out.append(None if a is None else (a.state, a.block))
  return out


@pytest.mark.parametrize("scene", SCENES)
def test_a_scene_reads_unknown_where_it_read_free(scene):
  on, off = answers(scene, NEW), answers(scene, OFF)
  changed = [(a, b) for a, b in zip(on, off, strict=True) if a != b]
  assert changed and any(a == ("unknown", "mismatch") and b == ("free", "") for a, b in changed)
  for a, b in changed:                                     # only ever toward unknown; never free, never from occupied
    assert a[0] == "unknown" and a[1] in ("mismatch", "dwell") and b[0] in ("free", "unknown")


@needs_test_api("pt_test_world_state_new", "pt_test_world_state_row")
@pytest.mark.parametrize("scene", SCENES)
def test_the_cores_agree_on_the_scenes(scene, rules):
  w = World(v=0.0, rules=rules)
  nat = WS.NativeWorld(ZCFG, None, ("left",), rules=rules)
  blocks = set()
  for i, pic in enumerate(pictures(w, *scene)):
    WS.compare_frame(w.trk, nat, pic, step=i)
    a = w.trk.answers.get("left")
    blocks.add(None if a is None else a.block)
  assert "mismatch" in blocks


@needs_test_api("pt_test_world_state_new", "pt_test_world_state_row")
def test_the_cores_agree_on_made_up_states(rules):
  """many tracks, boxes and late pictures, with runs of disagreement already under way."""
  marked = started = cleared = 0
  for seed in range(1200):
    trk, pic = rand_case(seed)
    rng = np.random.default_rng([seed, 5])
    for k in trk.tracks:
      if rng.random() < 0.7:
        k.mis_seen = trk.t - float(rng.uniform(0, 0.8))
        k.mis_since = k.mis_seen - float(rng.uniform(0, 1.0)) if rng.random() < 0.8 else math.inf
    for z in trk.zones.values():
      z.mis = {int(i): trk.t - float(rng.uniform(0, 0.6)) for i in rng.choice(8, int(rng.integers(0, 3)), replace=False)}
    before = {k.id: k.mis_since for k in trk.tracks}
    nat = WS.NativeWorld(ZCFG, None, tuple(trk.zones), rules=rules)
    WS.compare_frame(trk, nat, pic, step=seed)
    marked += any(z.mis for z in trk.zones.values())
    started += any(k.mis_since == pic.t and before.get(k.id) == math.inf for k in trk.tracks)
    cleared += any(k.mis_since == math.inf and before.get(k.id, math.inf) < math.inf for k in trk.tracks)
  assert marked > 100 and started > 30 and cleared > 100, (marked, started, cleared)


FIRES = {"gap_hold": 1}      # steps of the ordinary scenes with a track that far off: after a car was unseen for seconds and came back


@pytest.mark.parametrize("name", list(S.SCENES))
def test_without_a_track_that_disagrees_the_output_is_the_same(name):
  """the ordinary made-up scenes: every track and number is equal with the rule on and off, and every zone answer but those listed."""
  head, cycles = S.scene(name)
  cycles = list(cycles)
  on, off = (list(WC.run((head, cycles), wiring.WorldPipe(rules=r))) for r in (NEW, OFF))
  differ = [(a, b) for a, b in zip(on, off, strict=True) if a != b]
  assert len(differ) == FIRES.get(name, 0)
  for a, b in differ:
    assert a["tracks"] == b["tracks"]
    for side, z in a["zones"].items():
      if z != b["zones"][side]:
        assert (b["zones"][side]["state"], z["state"], z["block"]) == ("free", "unknown", "mismatch")
