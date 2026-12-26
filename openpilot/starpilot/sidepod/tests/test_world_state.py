"""The parity harness of the native world tracker (package 6): the state exchange, the stage runner, the comparison and the synthetic scenes.
Everything here is made up from seeds and round numbers."""
import collections
import copy
import dataclasses
import json
import math

import numpy as np
import pytest

from openpilot.starpilot.sidepod.tests import world_compare as WC, world_scenes as S, world_state as WS
from openpilot.starpilot.sidepod.tests.native_api import needs_test_api
from openpilot.starpilot.sidepod.track.world import WorldTracker, tracker as T, wiring
from openpilot.starpilot.sidepod.track.world.edge import NearEdge
from openpilot.starpilot.sidepod.track.world.rules import ZoneRules
from openpilot.starpilot.sidepod.track.world.zone import ZoneAnswer
from openpilot.starpilot.sidepod.track.zone import ZoneConfig

native = needs_test_api("pt_test_world_state_new")
ZCFG = ZoneConfig(**S.ZONE)
SIDE_SETS = (("left",), ("right",), ("left", "right"))


# ---------------------------------------------------------------- random reference trackers, every attribute filled
def random_tracker(seed):
  rng = np.random.default_rng(seed)
  num = lambda: float(rng.normal(0, 100))
  whole = lambda lo=-5, hi=200: int(rng.integers(lo, hi))
  flag = lambda: bool(rng.integers(2))
  maybe = lambda f: f() if rng.random() < 0.7 else None
  some = lambda ids, f: {i: f() for i in rng.permutation(ids)[:whole(0, len(ids) + 1)].tolist()}
  cam = lambda: maybe(lambda: WS.cam_name(whole(0, 4)))
  mat = lambda n: rng.normal(0, 9, (n, n))
  edge = lambda: NearEdge(flag(), num(), num(), num(), num() if flag() else math.nan, num(), whole(), "slot" if flag() else "map")
  answer = lambda: ZoneAnswer(str(rng.choice(WS.STATES)), str(rng.choice([*WS.CAUSES, "link", "calibration"])), flag(), float(rng.random()),
                              tuple(sorted(rng.choice(50, whole(0, 6), replace=False).tolist())), float(rng.random()))
  sides = SIDE_SETS[whole(0, 3)]
  trk = WorldTracker(ZCFG, None, sides, rules=ZoneRules.as_ported())
  ids = sorted(rng.choice(np.arange(1, 90), whole(0, 7), replace=False).tolist())
  for i in ids:
    k = T.Track(i, num())
    k.t_seen, k.t_clear, k.t_body = num(), num(), num() if flag() else -math.inf
    k.cls_w = {int(c): float(rng.random()) + 0.01 for c in rng.permutation(5)[:whole(1, 6)]}
    k.cls, k.stand, k.conf, k.in_view, k.occluded = whole(0, 5), flag(), flag(), flag(), flag()
    k.p_stand, k.az_last = float(rng.random()), num()
    k.xS, k.PS, k.xM, k.PM = rng.normal(0, 9, 3), mat(3), rng.normal(0, 9, 5), mat(5)
    k.cam, k.last_cam_t = cam(), {WS.cam_name(c): num() for c in range(4) if flag()}
    k.l, k.rate, k.n_opp, k.score_mean, k.hits = num(), num(), num(), num(), whole(0, 5000)
    k.hist, k.h, k.L, k.vL, k.W, k.vW, k.n_shape = rng.normal(0, 9, T.S.NB), num(), num(), num(), num(), num(), whole(0, 900)
    others = [j for j in ids if j != i]
    k.ov, k.twin, k.distinct = some(others, num), some(others, whole), some(others, whole)
    trk.tracks.append(k)
  trk.next_id, trk.t = 100 + whole(0, 100), maybe(num)
  trk.pose, trk.speed = (num(), num(), num()), num()
  trk.still_since, trk._ahead, trk._back = maybe(num), maybe(num), maybe(num)
  for side in sides:
    z, f = trk.zones[side], trk.edge_filters[side]
    z.window.extend((num(), cam(), rng.random(len(z.cells)) < 0.5) for _ in range(whole(0, 6)))
    z.latch, z.body = some(range(1, 30), num), some(range(1, 30), num)
    z.released_t, z.t0 = maybe(num), maybe(num)
    z.nl_since, z.nl_last = (num(), num()) if flag() else (None, None)
    f.since = maybe(num)
    f.last = maybe(lambda: (num(), num(), num(), num(), num()))
    y = np.random.default_rng([seed, side == "left"])           # the safety rules' state, from its own stream
    at = lambda: float(y.normal(0, 100))
    z.against.extend((at(), WS.cam_name(int(y.integers(4))), str(y.choice(WS.AGAINST)), int(y.integers(1, 9))) for _ in range(int(y.integers(0, 4))))
    z.ok_since, z.expired = (None if y.random() < 0.4 else at() for _ in range(2))
    z.kind = {int(i): int(y.integers(5)) for i in y.choice(np.arange(1, 30), int(y.integers(0, 4)), replace=False)}
    z.empty_since = {int(i): at() for i in y.choice(np.arange(1, 30), int(y.integers(0, 4)), replace=False)}
    if y.random() < 0.4:
      z.empty_since["expired"] = at()
    trk.edges[side] = edge()
    trk._map_edge[side] = maybe(lambda: (num(), edge()))
    if flag():
      trk.reason[side] = str(rng.choice(["link", "calibration"]))
    if flag():
      trk.answers[side] = dataclasses.replace(answer(), block=str(y.choice(WS.BLOCKS)))
  trk.held = {i: dict(cls=whole(0, 5), pos=rng.normal(0, 9, 2), h=num(), L=num(), W=num(), cov=mat(2), l=num(), car=flag())
              for i in sorted(rng.choice(np.arange(1, 90), whole(0, 4), replace=False).tolist())}
  trk.stats = {k: whole(1, 99) for k in WS.STATS if flag()}
  return trk, sides


# ---------------------------------------------------------------- equality of two reference trackers, attribute by attribute (no field list)
def unequal(a, b, path="trk", out=None):
  out = [] if out is None else out
  if isinstance(a, np.ndarray) or isinstance(b, np.ndarray):
    x, y = np.asarray(a), np.asarray(b)
    if x.shape != y.shape or x.dtype.kind != y.dtype.kind or not np.array_equal(x, y, equal_nan=x.dtype.kind == "f"):
      out.append(path)
  elif isinstance(a, dict) and isinstance(b, dict):
    if path.endswith((".reason", "._map_edge", ".stats")):              # None / 0 and "absent" mean the same there
      a, b = ({k: v for k, v in d.items() if v not in (None, 0)} for d in (a, b))
    if set(a) != set(b):
      out.append(f"{path} keys {sorted(a, key=repr)} {sorted(b, key=repr)}")
    for k in set(a) & set(b):
      unequal(a[k], b[k], f"{path}.{k}", out)
  elif isinstance(a, (list, tuple, collections.deque)):
    if type(a) is not type(b) or len(a) != len(b):
      out.append(path + " (type / length)")
    else:
      for i, (x, y) in enumerate(zip(a, b, strict=True)):
        unequal(x, y, f"{path}[{i}]", out)
  elif isinstance(a, float):
    if not isinstance(b, float) or not (a == b or (math.isnan(a) and math.isnan(b))):
      out.append(f"{path}: {a!r} {b!r}")
  elif dataclasses.is_dataclass(a) and type(a).__name__.endswith("Config"):
    if a != b:
      out.append(path)
  elif hasattr(a, "__dict__"):
    if type(a) is not type(b):
      out.append(path + " (type)")
    else:
      unequal({k: v for k, v in vars(a).items() if k != "published"}, {k: v for k, v in vars(b).items() if k != "published"}, path, out)
  elif a != b or isinstance(a, bool) != isinstance(b, bool):
    out.append(f"{path}: {a!r} {b!r}")
  return out


def through_native(trk, sides):
  nat = WS.NativeWorld(trk.zone_cfg, trk.cfg, sides)
  nat.set(WS.state_of(trk))
  return nat, WS.restore(nat.get(), trk.zone_cfg, trk.cfg, sides, trk.meas_cfg)


# ---------------------------------------------------------------- the state
def test_every_field_of_the_reference_is_in_the_exchange_tables():
  assert WS.unknown_fields() == []
  for seed in range(20):
    assert WS.unknown_fields(random_tracker(seed)[0]) == []


def test_every_part_of_the_rules_state_is_ported():
  assert not any(f.get("not_ported") for f in WS.FIELDS.values())


def test_a_new_field_of_the_reference_is_reported(monkeypatch):
  trk, _ = next(x for x in map(random_tracker, range(20)) if x[0].tracks)
  trk.tracks[0].brand_new = 1
  trk.zones[trk.sides[0]].other_new = 2
  assert WS.unknown_fields(trk) == ["SideZone.other_new", "Track.brand_new"]
  monkeypatch.setitem(WS.FIELDS["Track"], "state", set())
  assert "p_stand" in WS.unknown_fields()             # the scan of the reference's source alone sees it too


@native
def test_random_states_go_to_cpp_and_back_exactly():
  for seed in range(300):
    trk, sides = random_tracker(seed)
    _, back = through_native(trk, sides)
    assert unequal(trk, back) == [], f"seed {seed}"


@native
def test_cpp_holds_every_value_under_its_own_name():
  """the round trip alone would not see two numbers swapped on the way in and swapped back: the native listing by name is written separately."""
  for seed in range(100):
    trk, sides = random_tracker(seed)
    nat, _ = through_native(trk, sides)
    want, got = WS.named(trk), nat.dump()
    assert sorted(set(want) ^ set(got)) == [], f"seed {seed}"
    bad = [(k, want[k], got[k]) for k in want if not (want[k] == got[k] or (math.isnan(want[k]) and math.isnan(got[k])))]
    assert bad == [], f"seed {seed}"


def test_every_attribute_counts_in_the_round_trip_comparison():
  """a codec that forgets a field gives back the default: the attribute-by-attribute comparison must see each one."""
  trk = None
  for seed in range(200):
    trk, sides = random_tracker(seed)
    z = [trk.zones[s] for s in sides]
    if len(trk.tracks) > 1 and trk.held and sides == ("left", "right") and all(v.window and v.latch for v in z):
      break
  fresh = WorldTracker(ZCFG, None, sides, rules=ZoneRules.as_ported())
  checked = 0
  for pick in (lambda t: t, lambda t: t.tracks[0], lambda t: t.zones["left"], lambda t: t.edge_filters["left"]):
    for name in list(vars(pick(trk))):
      lost = copy.deepcopy(trk)
      obj = pick(lost)
      old = vars(obj)[name]
      if name in ("cfg", "zone_cfg", "meas_cfg", "sides", "published", "side", "half_width", "zone", "cells"):
        continue
      default = vars(pick(fresh) if pick(trk) is not trk.tracks[0] else T.Track(obj.id, 0.0)).get(name)
      setattr(obj, name, "lost" if default is old or (isinstance(default, type(old)) and np.array_equal(default, old)) else default)
      assert unequal(trk, lost), name
      checked += 1
  assert checked > 50


@native
def test_scene_states_survive_and_keep_their_names():
  trk = drive("both_pods", every=40)
  assert len(trk) >= 3 and any(x.tracks for x in trk)
  for x in trk:
    nat, back = through_native(x, x.sides)
    assert unequal(x, back) == []
    want, got = WS.named(x), nat.dump()
    assert sorted(set(want) ^ set(got)) == [] and all(want[k] == got[k] or math.isnan(want[k]) for k in want)


@native
def test_wrong_length_or_order_is_refused():
  trk, sides = random_tracker(3)
  nat = WS.NativeWorld(ZCFG, None, sides)
  good = WS.flat(WS.state_of(trk))
  nat.set_flat(good)
  for bad in (good[:-1], np.append(good, 0.0), np.insert(good, 9, 1e9), np.zeros(0)):
    with pytest.raises(ValueError):
      nat.set_flat(bad)
  assert np.array_equal(nat.get_flat(), good, equal_nan=True)           # nothing changed


def drive(name, every):
  """copies of the reference tracker taken along a scene."""
  pics, _ = S.pictures(S.scene(name))
  h, _ = S.scene(name)
  trk, out, n = WorldTracker(S.zone_of(h), None, tuple(h["calibration"]), rules=ZoneRules.as_ported()), [], 0
  for item in pics:
    apply_item(trk, item)
    n += item[0] == "picture"
    if item[0] == "picture" and n % every == 0:
      out.append(own_copy(trk))
  return out


def own_copy(trk):
  return WS.restore(WS.state_of(trk), trk.zone_cfg, trk.cfg, trk.sides, trk.meas_cfg)


def apply_item(trk, item):
  if item[0] == "picture":
    trk.frame(item[1])
  elif item[0] == "reset":
    trk.reset()
  else:
    getattr(trk, item[0])(*item[1:])


# ---------------------------------------------------------------- the stage runner
@pytest.mark.parametrize("name", ["on_body", "clock", "right_pod", "camera_removed", "recalibrate", "parked_row"])
def test_the_reference_stage_by_stage_is_the_reference(name):
  """py_stage repeats the body of tracker.py frame(); a change there that is not repeated shows here."""
  h, _ = S.scene(name)
  pics, _ = S.pictures(S.scene(name))
  a = WorldTracker(S.zone_of(h), None, tuple(h["calibration"]), rules=ZoneRules.as_ported())
  b = WorldTracker(S.zone_of(h), None, tuple(h["calibration"]), rules=ZoneRules.as_ported())
  nat = None
  for n, item in enumerate(pics):
    if item[0] != "picture":
      apply_item(a, item), apply_item(b, item)
      continue
    ok = a.frame(item[1])
    assert WS.compare_frame(b, nat, item[1], stages=()) == ok
    if n % 25 == 0 or n == len(pics) - 1:
      assert WS.differences(WS.state_of(a), WS.state_of(b)) == [], f"{name} picture {n}"


def pictures_with_work():
  """a tracker, a picture and its Work half way through a scene."""
  h, _ = S.scene("on_body")
  pics, models = S.pictures(S.scene("on_body"))
  trk = WorldTracker(S.zone_of(h), None, ("left",), rules=ZoneRules.as_ported())
  for item in pics[:150]:
    apply_item(trk, item)
  pic = next(p[1] for p in pics[150:] if len(p[1].boxes) >= 2 and len(p[1].rays[0]))
  w = WS.new_work()
  WS.py_stage(trk, "time_guard", pic, w)
  for stage in ("begin", "boxes", "slow", "pair", "reattach", "update", "body"):
    WS.py_stage(trk, stage, pic, w)
  return trk, pic, w, models


@native
def test_picture_and_work_go_to_cpp_and_back():
  trk, pic, w, models = pictures_with_work()
  nat = WS.NativeWorld(ZCFG, None, ("left",))
  for cam, m in models.items():
    nat.set_lens(cam, m)
  nat.picture(pic, now=pic.t + 0.001, reason={"left": "link"})
  want = WS.work_state(w)
  assert want["boxes"] and want["pairs"] and want["used_b"]
  nat.set_work(want)
  assert WS.differences(want, nat.work()) == []
  bad = copy.deepcopy(want)
  bad["boxes"][0]["i"] = len(pic.boxes)                  # a box of no detection
  with pytest.raises(ValueError):
    nat.set_work(bad)
  nat.picture(dataclasses.replace(pic, edges={"left": NearEdge(True, 1.0, 0.1, -2.0, 3.0, 0.0, 4, "slot")}, view=None, placer=None))
  nat.picture(dataclasses.replace(pic, edges={"right": ([0.0, 1.0], [2.0, 2.0], [True, False], None)}, rays=([], [])))


@native
def test_a_stage_that_differs_is_named(monkeypatch):
  trk, pic, w, _ = pictures_with_work()
  nat = WS.NativeWorld(ZCFG, None, ("left",))
  held = {}

  def fake_stage(name, arg=0.0):              # stands in for a native stage: gives back the reference's result with one number off
    ref = WS.restore(nat.get(), trk.zone_cfg, trk.cfg, trk.sides)
    WS.py_stage(ref, name, pic, WS.new_work())
    s = WS.state_of(ref)
    s["tracks"][0]["p_stand"] += held["off"]
    nat.set(s)
    return 0
  monkeypatch.setattr(nat, "stage", fake_stage)
  state = WS.state_of(trk)
  assert state["tracks"]
  held["off"] = 0.0
  WS.compare_frame(WS.restore(state, trk.zone_cfg, trk.cfg, trk.sides), nat, pic, stages=("guard",))
  held["off"] = 1e-6
  with pytest.raises(WS.Difference) as e:
    WS.compare_frame(WS.restore(state, trk.zone_cfg, trk.cfg, trk.sides), nat, pic, stages=("guard",), step=7)
  assert e.value.stage == "guard" and e.value.step == 7 and e.value.diffs[0][0] == f"tracks[id={state['tracks'][0]['id']}].p_stand"
  assert "step 7, stage guard" in str(e.value)


@native
def test_native_publish_of_an_empty_tracker():
  nat = WS.NativeWorld(ZCFG, None, ("left",))
  assert nat.publish(0.0, (0.0, 0.0, 0.0)) == ([], {})


def test_differences_wrap_angles_and_report_missing_tracks():
  assert WS.differences({"h": math.pi}, {"h": -math.pi}, 1e-9) == []
  assert WS.differences({"l": math.pi}, {"l": -math.pi}, 1e-9)
  assert WS.differences({"a": math.nan, "b": -math.inf}, {"a": math.nan, "b": -math.inf}) == []
  assert WS.differences({"a": 1.0}, {"a": None})
  assert WS.differences({"tracks": [{"id": 1}]}, {"tracks": []})[0][1:] == ([1], 0)


# ---------------------------------------------------------------- whole runs: the comparison, proven on the reference with faults put in
@pytest.fixture(scope="module")
def reference():
  stream = S.scene("both_pods")
  return stream, list(WC.run(stream, wiring.WorldPipe(rules=ZoneRules.as_ported())))


def busy_step(records):
  return next(i for i, r in enumerate(records) if i > 40 and len(r["tracks"]) >= 2 and r["zones"])


def test_a_pure_copy_and_a_second_run_give_no_alarm(reference):
  stream, ref = reference
  for mode in ("recording", "exact"):
    for other in (copy.deepcopy(ref), WC.run(stream, wiring.WorldPipe(rules=ZoneRules.as_ported()))):
      rep = WC.compare(ref, other, mode)
      assert rep.ok and rep.notes == 0 and rep.steps == len(ref) == 160 and rep.answered > 150, str(rep)
  assert rep.worst == 0.0 and rep.states >= {"free", "occupied", "unknown"}


@pytest.mark.parametrize("fault,stage,field", [
  (lambda r: r["tracks"][1].update(x=r["tracks"][1]["x"] + 0.06), "tracks", "position of track"),
  (lambda r: r["tracks"][0].update(y=r["tracks"][0]["y"] - 0.06), "tracks", "position of track"),
  (lambda r: r["zones"]["left"].update(state="free" if r["zones"]["left"]["state"] != "free" else "occupied"), "zone", "left.state"),
  (lambda r: r["zones"]["right"].update(cause="hold" if r["zones"]["right"]["cause"] != "hold" else "vehicle"), "zone", "right.cause"),
  (lambda r: r["zones"]["left"].update(narrow=not r["zones"]["left"]["narrow"]), "zone", "left.narrow"),
  (lambda r: r["tracks"].pop(), "tracks", "number of tracks"),
  (lambda r: r["zones"].pop("right"), "zone", "sides answered"),
])
def test_an_injected_fault_is_caught_and_located(reference, fault, stage, field):
  _, ref = reference
  bad = copy.deepcopy(ref)
  k = busy_step(ref)
  fault(bad[k])
  for mode in ("recording", "exact"):
    rep = WC.compare(ref, bad, mode)
    assert not rep.ok and rep.bad_steps == 1 and rep.first[0] == k and rep.first[1] == ref[k]["t"] and rep.first[2] == stage, str(rep)
    if mode == "recording":
      assert field in rep.first[3], str(rep)
  assert f"step {k}" in str(rep) and "reference" in str(rep) and "candidate" in str(rep)


def test_within_five_centimetres_and_other_track_numbers_pass_on_a_recording_only(reference):
  _, ref = reference
  other = copy.deepcopy(ref)
  for r in other:
    for t in r["tracks"]:
      t["x"], t["y"], t["id"] = t["x"] + 0.028, t["y"] - 0.028, t["id"] + 1000           # 4 cm
    for z in r["zones"].values():
      z["ids"] = [i + 1000 for i in z["ids"]]
  rep = WC.compare(ref, other, "recording")
  assert rep.ok and rep.notes == 0 and 0.039 < rep.worst < 0.041, str(rep)
  assert not WC.compare(ref, other, "exact").ok
  k = busy_step(ref)
  other[k]["zones"]["left"]["ids"] = [424242]
  rep = WC.compare(ref, other)
  assert rep.ok and rep.notes == 1 and "other tracks" in rep.first_note, str(rep)


def test_matching_takes_the_largest_set_of_near_pairs():
  a = [dict(x=0.0, y=0.0), dict(x=0.07, y=0.0)]
  b = [dict(x=0.04, y=0.0), dict(x=-0.04, y=0.0)]        # nearest first alone would leave one without a partner
  assert WC.match_by_place(a, b, 0.05) == {0: 1, 1: 0}
  a, b = ([dict(x=x, y=0.0) for x in xs] for xs in ((0.11, 0.15, 0.17), (0.17, 0.15, 0.07)))    # fewest choices first is not enough either
  assert len(WC.match_by_place(a, b, 0.05)) == 3


def test_a_one_step_delay_and_a_shorter_run_are_caught(reference):
  _, ref = reference
  late = [ref[0], *ref[:-1]]
  rep = WC.compare(ref, late)
  assert not rep.ok and rep.bad_steps > 20, str(rep)
  rep = WC.compare(ref, ref[:-1])
  assert not rep.ok and rep.first[3] == "length", str(rep)
  assert not WC.compare([], []).ok                                     # nothing compared is not a pass


class Faulty(wiring.WorldPipe):
  """the reference with a fault inside: the harness must catch it through run() too."""

  def __init__(self, fault, rules=None):
    super().__init__(rules=rules or ZoneRules.as_ported())
    self.fault, self.n, self.prev = fault, 0, None

  def cycle(self, frames, specs, zone, outlines, ego, edges, t_ref):
    self.n += 1
    if self.fault == "delay":              # the pictures arrive one cycle late
      frames, self.prev = self.prev or [], frames
    got = super().cycle(frames, specs, zone, outlines, ego, edges, t_ref)
    if got is None or self.n < 60:
      return got
    views, answers, sides = got
    if self.fault == "shift":
      views = [dataclasses.replace(v, x=v.x + 0.06) for v in views]
    elif self.fault == "flip":
      answers = {s: dataclasses.replace(a, state="free") for s, a in answers.items()}
    elif self.fault == "drop":
      views = views[1:]
    return views, answers, sides


@pytest.mark.parametrize("fault", ["shift", "flip", "drop", "delay"])
def test_a_fault_inside_a_tracker_is_caught(reference, fault):
  stream, ref = reference
  rep = WC.compare(ref, WC.run(stream, Faulty(fault)), keep_going=False)
  assert not rep.ok and rep.bad_steps == 1, str(rep)


# ---------------------------------------------------------------- scenes and the runner
def test_the_same_seed_gives_the_same_stream_and_another_seed_another():
  assert json.dumps(S.scene("pass", 5)) == json.dumps(S.scene("pass", 5))
  assert json.dumps(S.scene("pass", 5)) != json.dumps(S.scene("pass", 6))
  a, b = S.traffic(2, 20.0), S.traffic(2, 20.0)
  assert json.dumps([a[0], list(a[1])]) == json.dumps([b[0], list(b[1])])


def test_the_mirrored_scene_is_the_right_pod():
  left, right = S.scene("on_body"), S.mirror(S.scene("on_body"))
  right = (right[0], list(right[1]))
  a, b = list(WC.run(left, wiring.WorldPipe(rules=ZoneRules.as_ported()))), list(WC.run(right, wiring.WorldPipe(rules=ZoneRules.as_ported())))
  assert [(r["zones"]["left"]["state"], r["zones"]["left"]["cause"]) for r in a] == \
         [(r["zones"]["right"]["state"], r["zones"]["right"]["cause"]) for r in b]
  for p, q in zip(a, b, strict=True):
    flipped = dict(tracks=[dict(t, y=-t["y"]) for t in p["tracks"]], zones={})
    assert WC.step_differences(flipped, dict(tracks=q["tracks"], zones={}), "recording")[0] == []


def test_the_scenes_reach_the_hard_places():
  seen, stats = set(), collections.Counter()
  for name in ("clock", "cap_10s", "camera_removed"):
    pipe = wiring.WorldPipe(rules=ZoneRules.as_ported())
    records = list(WC.run(S.scene(name), pipe))
    seen |= {(z["state"], z["cause"]) for r in records for z in r["zones"].values()}
    stats.update(pipe.trk.stats)
    if name == "cap_10s":
      hold = sum(z["cause"] == "hold" for r in records for z in r["zones"].values())
      assert 90 <= hold <= 100, hold                                  # held to the 10 s cap, then unknown
  assert seen >= {("unknown", "warmup"), ("free", ""), ("occupied", "vehicle"), ("occupied", "hold"), ("unknown", "noEvidence")}
  assert stats["restart"] >= 2 and stats["refused_late"] >= 1 and stats["refused_ahead"] >= 1
  pics, _ = S.pictures(S.scene("on_body"))
  assert any(b.own for p in pics if p[0] == "picture" for b in p[1].boxes)          # boxes partly on our body reach the tracker


def test_the_runner_reads_a_stream_file_and_says_where_it_differs(tmp_path, capsys):
  path = tmp_path / "s.jsonl.gz"
  WC.save_stream(path, S.scene("pass"))
  assert WC.main([str(path), "--candidate", "python", "--mode", "exact"]) == 0
  assert "140 steps" in capsys.readouterr().out
  assert WC.main([str(path), "--candidate", f"{__name__}:ShiftedPipe"]) == 1
  out = capsys.readouterr().out
  assert "first difference: step" in out and "position of track" in out
  with pytest.raises(SystemExit):                      # a stream inside the repository is refused
    WC.main([__file__])


class ShiftedPipe(Faulty):
  def __init__(self):
    super().__init__("shift", ZoneRules())                             # the runner's own reference runs the default set
