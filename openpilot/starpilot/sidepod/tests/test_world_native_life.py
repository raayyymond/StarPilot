"""The life half of the native world tracker (track/native/src/world_life.cpp) against the reference (track/world/tracker.py):

  scenes        every seeded scene and a long mixed drive, stage by stage from the reference's own state (births, merges, ends, zones, held,
                publish, restart, reconfiguration)
  random        thousands of made-up states, crowded so that merges, deaths, ties and capacity happen
  closed loop   the native life stages keep the state over a long drive (the step half stays the reference's): same tracks as the reference
  rules         one test per rule with a made-up state: run on both sides, then the decision itself is asserted

Everything is made up (world_scenes, random numbers)."""
import dataclasses
import functools
import math
import os
from collections import Counter

import numpy as np
import pytest

from openpilot.starpilot.sidepod.ownmask import OWN
from openpilot.starpilot.sidepod.tests import world_scenes as S
from openpilot.starpilot.sidepod.tests import world_state as WS
from openpilot.starpilot.sidepod.tests.native_api import needs_test_api
from openpilot.starpilot.sidepod.track import measure as ME
from openpilot.starpilot.sidepod.track.world import WorldTracker, tracker as T
from openpilot.starpilot.sidepod.track.world.config import WorldConfig
from openpilot.starpilot.sidepod.track.world.edge import NearEdge
from openpilot.starpilot.sidepod.track.zone import ZoneConfig

pytestmark = needs_test_api("pt_test_world_state_new", "pt_test_world_state_stage")

LIFE = ("twins", "births", "exclude", "guard", "prune", "forget", "zones")
ZONE = ZoneConfig(**S.ZONE)

@pytest.fixture(autouse=True, params=list(WS.PRESETS))
def preset(request, monkeypatch):
  """every test of this file with every rule off and with the strict set."""
  return WS.use_rules(monkeypatch, request.param)


@functools.lru_cache(maxsize=None)
def pictures(name):
  head, _ = S.scene(name)
  items, _ = S.pictures(S.scene(name))
  return head, items


def same(want, got, step=None, stage="", tol=1e-9):
  if WS.close(WS.flat(want), WS.flat(got), tol):
    return
  d = WS.differences(want, got, tol)
  if d:
    raise WS.Difference(stage, d, step)


def pick(rng, values):
  return values[int(rng.integers(len(values)))]


# ---------------------------------------------------------------- driving a stream
def drive(head, items, publish_every=3):
  """the reference runs the stream; every life stage, publish, restart and reconfiguration is also run natively from the reference's state."""
  seen = Counter()
  zone, sides = S.zone_of(head), tuple(head["calibration"])
  trk = WorldTracker(zone, None, sides, rules=WS.RULES)
  nat = WS.NativeWorld(zone, None, sides)
  step = 0

  def restart(t):
    before = WS.state_of(trk)
    WorldTracker._restart(trk, t)
    nat.set(before)
    nat.stage("restart", t)
    same(WS.state_of(trk), nat.get(), step, "restart")
    seen["restart"] += 1
  trk._restart = restart

  def reconfigure(name, run_reference, run_native):
    nat.set(WS.state_of(trk))
    run_native()
    run_reference()
    same(WS.state_of(trk), nat.get(), step, name)
    seen[name] += 1

  for item in items:
    if item[0] == "reset":
      reconfigure("reset", trk.reset, lambda: nat.stage("reset"))
      trk._restart = restart
    elif item[0] == "set_zone":
      reconfigure("set_zone", lambda z=item[1]: trk.set_zone(z), lambda z=item[1]: nat.set_zone(z))
    elif item[0] == "set_camera":
      code = WS.cam_code(item[1])
      reconfigure("set_calibration", lambda c=item[1]: trk.set_calibration(c), lambda code=code: nat.stage("set_calibration", code))
      if item[2] == "reseat":
        reconfigure("remove_camera", lambda c=item[1]: trk.remove_camera(c), lambda code=code: nat.stage("remove_camera", code))
    else:
      step += 1
      ids = {k.id for k in trk.tracks}
      WS.compare_frame(trk, nat, item[1], stages=LIFE, step=step)
      after = {k.id for k in trk.tracks}
      seen["born"] += len(after - ids)
      seen["ended"] += len(ids - after)
      seen["pictures"] += 1
      if publish_every and step % publish_every == 0 and trk.t is not None:
        ahead = (0.0, 0.05, 0.16, 0.5, -0.2)[step // publish_every % 5]
        pose = (trk.pose[0] + 0.3, trk.pose[1] - 0.1, trk.pose[2] + 0.02)
        WS.compare_publish(trk, nat, trk.t + ahead, pose, step=step)
        seen["published"] += 1
  print(dict(seen))
  return seen


@pytest.mark.parametrize("name", sorted(S.SCENES))
def test_scene_stage_by_stage(name):
  head, items = pictures(name)
  seen = drive(head, items)
  assert seen["pictures"] > 50 and seen["born"] > 0, seen
  if name == "clock":
    assert seen["restart"] >= 2, seen
  if name == "reset":
    assert seen["reset"] == 1, seen
  if name == "set_zone":
    assert seen["set_zone"] >= 1, seen
  if name == "recalibrate":
    assert seen["set_calibration"] >= 2 and seen["remove_camera"] >= 2, seen


@pytest.mark.parametrize("seed,sides", [(3, ("left",)), (4, ("left", "right"))])
def test_long_mixed_traffic_stage_by_stage(seed, sides):
  head, lazy = S.traffic(seed, 45, sides)
  items, _ = S.pictures((head, list(lazy)))
  seen = drive(head, items, publish_every=7)
  assert seen["pictures"] > 1500 and seen["ended"] > 3, seen


# ---------------------------------------------------------------- random states
def psd(rng, n, scale):
  a = rng.normal(0, 1, (n, n)) * scale
  return (a @ a.T + np.eye(n) * 0.01).tolist()


def random_edge(rng):
  if rng.random() < 0.4:
    return WS.edge_of(NearEdge())
  x0 = float(rng.uniform(-3, 1))
  return WS.edge_of(NearEdge(True, float(rng.uniform(0.3, 5)), float(rng.uniform(0.05, 0.4)), x0, x0 + float(rng.uniform(0.5, 5)),
                             float(rng.uniform(0, 0.2)), int(rng.integers(-1, 5)), pick(rng, ["map", "slot"])))


def random_track(rng, tid, t, ids):
  stand = bool(rng.random() < 0.5)
  base = np.array([pick(rng, [-12.0, -4.0, 0.5, 6.0, 30.0]), pick(rng, [-3.4, 2.3, 3.3, 3.4, 5.5, 0.2])])
  p = base + rng.normal(0, pick(rng, [0.05, 0.4, 2.0]), 2)
  if rng.random() < 0.02:
    p = p + 80.0                                                # beyond max_range
  cls = pick(rng, [0, 0, 0, 0, 1, 1, 2, 3, 4])
  w = [0.0] * 5
  w[cls] = float(rng.uniform(0.2, 3))
  others = [i for i in ids if i != tid]

  def some(values):
    keys = sorted({pick(rng, others + [10_000 + tid]) for _ in range(int(rng.integers(0, 4)))}) if others else []
    return {i: pick(rng, values) for i in keys}

  xs = [float(p[0]), float(p[1]), float(rng.normal(0, 0.2))]
  xm = [float(p[0] + rng.normal(0, 0.1)), float(p[1] + rng.normal(0, 0.1)), float(rng.normal(0, 8)), float(rng.normal(0, 1)), float(rng.normal(0, 0.2))]
  wide = pick(rng, [0.3, 0.3, 0.3, 3.0])
  return dict(
    id=tid, cls=cls, t0=t - pick(rng, [0.0, 0.2, 1.2, 1.2000001, 5.0]), t_seen=t - pick(rng, [0.0, 0.05, 0.1, 0.3, 0.3000001, 0.6, 1.2, 1.3, 6.1, 20.0]),
    t_clear=t - pick(rng, [0.0, 0.5, 3.0]), t_body=pick(rng, [-math.inf, -math.inf, t, t - 0.2, t - 2.0]), cls_w=w, stand=stand,
    mis_since=pick(np.random.default_rng([tid, 4]), [math.inf, t - 0.6]), mis_seen=pick(np.random.default_rng([tid, 5]), [-math.inf, t - 0.1]),
    conf=bool(rng.random() < 0.6), in_view=bool(rng.random() < 0.6), occluded=bool(rng.random() < 0.2), p_stand=float(rng.uniform(0.01, 0.99)),
    az_last=float(rng.uniform(-3, 3)), xS=xs, PS=psd(rng, 3, wide), xM=xm, PM=psd(rng, 5, wide), cam=pick(rng, [-1, 0, 1, 2]),
    last_cam_t=[pick(rng, [-math.inf, -math.inf, t, t - 0.1001, t - 0.1, t - 1.0]) for _ in range(4)],
    l=pick(rng, [-3.5, -3.0, -0.6, -0.5, -0.2, 0.0, 0.3, 2.5, 5.0, float(rng.uniform(-4, 5))]), rate=float(rng.uniform(0.1, 1)),
    n_opp=float(rng.integers(1, 40)), score_mean=float(rng.uniform(0.1, 0.9)), hits=pick(rng, [1, 2, 3, 8, 59, 60, 61, 90]),
    hist=(-rng.uniform(0, 3, 72)).tolist(), h=float(rng.choice([0.0, 0.05, math.pi / 2, -3.1, 3.1]) + rng.normal(0, 0.1)),
    L=float(rng.uniform(1.5, 8)), vL=float(rng.uniform(0.01, 1)), W=float(rng.uniform(0.5, 2.6)), vW=float(rng.uniform(0.01, 0.2)),
    n_shape=int(rng.integers(0, 12)), ov=some([t, t - 0.05, t - 0.15, t - 0.3, t - 1.0, t - 2.0]), twin={i: pick(rng, [-20, -4, 0, 5, 5, 5, 6]) for i in others if rng.random() < 0.5},
    distinct=some([1, 4, 5, 9]))


def random_state(rng):
  t = float(rng.uniform(100, 1000))
  n = int(rng.integers(0, 14))
  ids = sorted(int(i) for i in rng.choice(np.arange(1, 4 * n + 8), n, replace=False))
  tracks = [random_track(rng, i, t, ids) for i in ids]
  gone = [500, 501]
  sides, held = [], {}
  for _ in WS.SIDES:
    latch = {i: t - pick(rng, [0.0, 0.3, 1.0, 1.1, 9.9, 11.0]) for i in ids + gone if rng.random() < 0.2}
    window = [dict(t=t - q, cam=pick(rng, [0, 1, 2]), seen=int(rng.integers(0, 2 ** 33)) if rng.random() < 0.5 else 2 ** 33 - 1)
              for q in sorted((float(rng.uniform(0, 1.3)) for _ in range(int(rng.integers(0, 5)))), reverse=True)]
    d = dict(window=window, latch=latch, body={i: t - pick(rng, [0.0, 0.5, 2.0]) for i in latch if rng.random() < 0.3},
             released_t=pick(rng, [None, t - 0.1, t - 1.0]), t0=pick(rng, [None, t - 0.2, t - 50.0]), nl_since=None, nl_last=None,
             filter_since=None, filter_last=None, edge=random_edge(rng), map=None, reason=pick(rng, [0, 0, 0, 1, 2]), answer=None)
    if rng.random() < 0.3:
      d["filter_since"], d["filter_last"] = t - 2.0, [t - pick(rng, [0.0, 0.1, 0.2]), 1.5, 0.1, -1.0, 2.0]
    if rng.random() < 0.4:
      d["map"] = dict(t=t - pick(rng, [0.0, 0.1, 0.15, 0.4]), edge=random_edge(rng))
    if rng.random() < 0.7:
      d["answer"] = dict(state=1, cause=0, reason=0, narrow=False, share=0.5, probability=0.25, ids=sorted(latch)[:2], block=0)
    y = np.random.default_rng([int(t * 1e6), len(sides)])          # the safety rules' state, from its own stream
    ago = lambda y=y: t - float(y.choice([0.0, 0.1, 0.2, 0.4, 1.0]))
    d["against"] = [dict(t=ago(), cam=int(y.integers(2)), kind=int(y.integers(2)), n=int(y.integers(1, 4))) for _ in range(int(y.integers(0, 3)))]
    d["ok_since"], d["expired"] = (None if y.random() < p else ago() for p in (0.4, 0.8))
    d["kind"] = {i: int(y.integers(3)) for i in latch if y.random() < 0.7}
    d["empty_since"] = {i: ago() for i in latch if y.random() < 0.3}
    d["expired_since"] = None if d["expired"] is None or y.random() < 0.5 else ago()
    w = np.random.default_rng([int(t * 1e6), len(sides), 1])       # holds long_hold keeps: they do not keep their track (also its own stream)
    d["went"] = {i: 1 for i in latch if w.random() < 0.3}
    u = np.random.default_rng([int(t * 1e6), len(sides), 2])       # body_cap's state (its own stream)
    d["body_s"] = {i: float(u.choice([0.1, 5.0, 29.99])) for i in latch if u.random() < 0.3}
    d["capped"] = {i: 1 for i in latch if u.random() < 0.2}
    d["t_prev"], d["clear_t"] = (None if u.random() < 0.5 else t - float(u.choice([0.0, 0.1, 1.0])) for _ in range(2))
    v = np.random.default_rng([int(t * 1e6), len(sides), 3])       # rule mismatch's marks (its own stream)
    d["mis"] = {i: t - float(v.choice([0.0, 0.1, 1.0])) for i in latch if v.random() < 0.2}
    if y.random() < 0.6:                                           # everything seen empty, nothing against it: `free` under the strict set too
      d.update(window=[dict(t=t - 0.01, cam=0, seen=(1 << 33) - 1)], latch={}, body={}, against=[], ok_since=t - 1.0, kind={}, empty_since={}, went={}, body_s={}, capped={}, mis={},
               expired=None, expired_since=None, released_t=None, t0=t - 50.0, reason=0)
    sides.append(d)
  for i in sorted({i for d in sides for i in d["latch"]}):
    if rng.random() < 0.8:
      held[i] = dict(cls=pick(rng, [0, 1, 2]), pos=[float(rng.uniform(-8, 6)), float(rng.uniform(-5, 5))], h=float(rng.uniform(-3, 3)),
                     L=float(rng.uniform(2, 6)), W=float(rng.uniform(0.8, 2.2)), cov=psd(rng, 2, 0.3), l=float(rng.uniform(-1, 3)),
                     car=bool(rng.random() < 0.3))
  return dict(t=t, pose=[float(rng.uniform(-3, 3)), float(rng.uniform(-3, 3)), float(rng.uniform(-3, 3))], speed=float(rng.uniform(0, 20)),
              still_since=pick(rng, [None, t - 1.0, t - 5.0]), ahead=None, back=None, next_id=max(ids + [501]) + 1, tracks=tracks, sides=sides,
              held=held, stats={k: int(rng.integers(0, 3)) for k in WS.STATS})


def random_box(rng, state, i):
  X, Y = state["pose"][0], state["pose"][1]
  if state["tracks"] and rng.random() < 0.4:                 # near an existing track: duplicate starts
    k = pick(rng, state["tracks"])
    p = np.array(k["xS"][:2] if k["stand"] else k["xM"][:2]) + rng.normal(0, 0.8, 2)
  else:
    psi = state["pose"][2]
    car = np.array([rng.uniform(-9, 7), pick(rng, [0.0, 1.4, 1.6, 3.3, -3.3, 6.0])]) + rng.normal(0, 0.3, 2)
    c, s = math.cos(psi), math.sin(psi)
    p = np.array([X + c * car[0] - s * car[1], Y + s * car[0] + c * car[1]])
  d = p - (X, Y)
  R = max(math.hypot(*d), 0.3)
  b = T._Box()
  b.m, b.i, b.cls, b.score = None, i, pick(rng, [0, 0, 0, 1, 2, 3, 4]), pick(rng, [0.05, 0.1, 0.19, 0.2, 0.3, 0.44, 0.45, 0.5, 0.7, 0.9])
  b.own = pick(rng, [0, 0, 0, 0, 1])
  b.az, b.lr, b.R = math.atan2(d[1], d[0]), math.log(R), R
  b.sa, b.sr, b.sb = float(rng.uniform(0.005, 0.05)), float(rng.uniform(0.03, 0.2)), float(rng.uniform(0.1, 0.4))
  b.centre_ok = bool(rng.random() < 0.8)
  width = pick(rng, [0.0, 0.01, 0.3, 1.5])
  b.paz = b.az + rng.uniform(-width, width, 4) + pick(rng, [0.0, 0.0, 2 * math.pi, -2 * math.pi])
  b.pR = R + rng.uniform(-1, 1, 4)
  b.pok = np.ones(4, bool) if rng.random() < 0.7 else rng.random(4) < 0.5
  b.pcut = rng.random(4) < 0.2
  return b


def meas_of(b, origin):
  return ME.BoxMeas(b.cls, b.score, b.own, origin, 1.0, b.az, b.lr, b.sa, b.sr, b.sb, not b.centre_ok, np.zeros(5), np.ones(5), np.zeros(5),
                    np.ones(5, bool), np.zeros(5, bool))


def random_work(rng, state):
  """-> (Picture, Work) for the life stages."""
  w = WS.new_work()
  n = int(rng.integers(0, 6))
  w.boxes = [random_box(rng, state, i) for i in range(n)]
  w.O = np.array([state["pose"][0], state["pose"][1]]) + rng.normal(0, 0.5, 2)
  w.psi = state["pose"][2]
  w.used_b = {i for i in range(n) if rng.random() < 0.25}
  w.used_t = {k["id"] for k in state["tracks"] if rng.random() < 0.6}
  m = int(rng.integers(0, 40))
  rays = (rng.uniform(-math.pi, math.pi, m), rng.uniform(0.5, 40, m))
  edges = {}
  for side in WS.SIDES:
    r = rng.random()
    if r < 0.25:
      edges[side] = WS._near(random_edge(rng))
    elif r < 0.5:
      y = (1.0 if side == "left" else -1.0) * (ZONE.ego_half_width + float(rng.uniform(0.1, 6.5)))
      edges[side] = (np.arange(-6.0, 7.0), y + rng.normal(0, 0.05, 13), rng.random(13) < 0.9, np.full(13, 0.02))
  pic = T.Picture(state["t"], ("left", pick(rng, ["front", "rear"])), (float(rng.uniform(0, 3)), float(rng.uniform(-1, 1))), tuple(state["pose"]),
                  state["speed"], [meas_of(b, w.O) for b in w.boxes], None, rays, None, edges)
  return pic, w


class Pair:
  """one native tracker, and a reference rebuilt from each injected state."""
  def __init__(self, cfg=None, sides=("left", "right")):
    self.cfg, self.sides = cfg or WorldConfig(), sides
    self.nat = WS.NativeWorld(ZONE, self.cfg, sides)

  def reference(self, state):
    if len(self.sides) < 2:       # a side without a pod keeps nothing
      empty = WS.state_of(WorldTracker(ZONE, self.cfg, (), rules=WS.RULES))["sides"]
      state = dict(state, sides=[d if s in self.sides else empty[i] for i, (s, d) in enumerate(zip(WS.SIDES, state["sides"], strict=True))])
    return WS.restore(state, ZONE, self.cfg, self.sides)

  def run(self, state, stage, pic=None, w=None, arg=0.0, step=None):
    """the stage on both sides from `state`, states compared.  -> (reference after, native state after), (None, None) where both raise."""
    trk = self.reference(state)
    pic = pic or T.Picture(state["t"] or 0.0, ("left", "front"), (0.0, 0.0), tuple(state["pose"]), state["speed"], edges={})
    w = w or WS.new_work()
    self.nat.set(WS.state_of(trk))
    self.nat.picture(pic)
    self.nat.set_work(WS.work_state(w))
    got = self.nat.stage(stage, arg)
    try:
      WS.py_stage(trk, stage, pic, w, arg=arg)
    except (ValueError, OverflowError):
      assert got == 2, (step, stage, "the reference raises, the native side does not report it")
      return None, None
    assert got != 2, (step, stage, "the native side reports a failure the reference does not have")
    native = self.nat.get()
    same(WS.state_of(trk), native, step, stage)
    return trk, native


def test_random_states_every_life_stage():
  rng = np.random.default_rng(11)
  small = dataclasses.replace(WorldConfig(), max_tracks=4)
  pairs = [Pair(), Pair(sides=("left",)), Pair(sides=("right",)), Pair(small)]
  seen = Counter()
  for i in range(2500):
    p = pairs[i % 4]
    state = random_state(rng)
    pic, w = random_work(rng, state)
    n0, stats = len(state["tracks"]), state["stats"]
    for stage in LIFE:
      trk, _ = p.run(state, stage, pic, w, step=i)
      seen[stage] += 1
      if stage in ("twins", "exclude", "prune", "guard"):
        seen[stage + " ended"] += n0 - len(trk.tracks)
      if stage == "births":
        seen["born"] += len(trk.tracks) - n0
        seen["inside"] += trk.stats.get("start_inside_ego", 0) - stats["start_inside_ego"]
        seen["duplicate"] += trk.stats.get("duplicate_start", 0) - stats["duplicate_start"]
      if stage == "prune":
        seen["capacity"] += trk.stats.get("capacity", 0) - stats["capacity"]
      if stage == "zones":
        for a in trk.answers.values():
          seen[a.state] += 1
    for stage, arg in (("set_calibration", pick(rng, [0, 1, 2, 3])), ("remove_camera", pick(rng, [0, 1, 2])), ("restart", state["t"] + 5.0),
                       ("reset", 0.0)):
      p.run(state, stage, arg=arg, step=i)
      seen[stage] += 1
  print(dict(seen))
  assert min(seen[s] for s in LIFE) >= 2500, seen
  for k in ("twins ended", "exclude ended", "prune ended", "born", "inside", "duplicate", "capacity", "occupied", "free", "unknown"):
    assert seen[k] > 50, (k, seen)


def test_random_states_publish():
  rng = np.random.default_rng(12)
  pairs = [Pair(), Pair(sides=("left",))]
  seen = Counter()
  for i in range(2500):
    p = pairs[i % 2]
    state = random_state(rng)
    if i % 50 == 0:
      state["t"], state["tracks"], state["held"] = None, [], {}
    t = state["t"] or 0.0
    t_ref = t + pick(rng, [-1.0, 0.0, 0.05, 0.16, 0.1600001, 2.0, math.nan])
    pose = tuple(float(v) for v in rng.uniform(-3, 3, 3))
    reason = pick(rng, [None, {}, {"left": "link"}, {"left": None, "right": "off"}])
    trk = p.reference(state)
    WS.compare_publish(trk, p.nat, t_ref, pose, reason, step=i)
    views = trk.publish(t_ref, pose, reason)
    live = {k.id for k in trk.tracks}
    seen["tracks"] += len(views)
    seen["held gone"] += sum(v.id not in live for v in views)
    seen["coasting"] += sum(v.state == "coasting" for v in views)
  print(dict(seen))
  assert seen["tracks"] > 2000 and seen["held gone"] > 100 and seen["coasting"] > 100, seen


def test_random_non_finite_tracks_are_dropped():
  rng = np.random.default_rng(13)
  p = Pair()
  dropped = 0
  for i in range(2000):
    state = random_state(rng)
    for k in state["tracks"]:
      if rng.random() < 0.3:
        name = pick(rng, ["xS", "PS", "xM", "PM"])
        bad = pick(rng, [math.nan, math.inf, -math.inf, -1.0])
        n = len(k[name])
        a = int(rng.integers(n))
        if name in ("xS", "xM"):
          if bad != -1.0:
            k[name][a] = bad
        else:
          k[name][a][a if bad == -1.0 else int(rng.integers(n))] = bad
    trk, _ = p.run(state, "guard", step=i)
    dropped += len(state["tracks"]) - len(trk.tracks)
  print(dropped)
  assert dropped > 2000


# ---------------------------------------------------------------- the closed loop: the native side carries the state through its stages
def adopt(trk, state):
  """the native state into the reference tracker `trk`, keeping the Track objects the step half still holds."""
  r = WS.restore(state, trk.zone_cfg, trk.cfg, trk.sides, trk.meas_cfg)
  by_id = {k.id: k for k in trk.tracks}
  tracks = []
  for k in r.tracks:
    if k.id in by_id:
      by_id[k.id].__dict__.update(k.__dict__)
      tracks.append(by_id[k.id])
    else:
      tracks.append(k)
  r.tracks = tracks
  trk.__dict__.update({n: v for n, v in r.__dict__.items() if n != "published"})


def closed_loop(head, items):
  """two references on the same pictures; in one the life stages are replaced by the native ones, whose result is what it goes on with."""
  seen = Counter()
  zone, sides = S.zone_of(head), tuple(head["calibration"])
  ref, hyb = WorldTracker(zone, None, sides, rules=WS.RULES), WorldTracker(zone, None, sides, rules=WS.RULES)
  nat = WS.NativeWorld(zone, None, sides)
  step = 0

  def native(stages, pic, w):
    nat.set(WS.state_of(hyb))
    nat.picture(pic)
    nat.set_work(WS.work_state(w))
    for s in stages:
      assert nat.stage(s) != 2, (step, s)
    adopt(hyb, nat.get())

  for item in items:
    if item[0] != "picture":
      for trk in (ref, hyb):
        if item[0] == "reset":
          trk.reset()
        else:
          getattr(trk, item[0])(*item[1:])
      continue
    pic, w = item[1], WS.new_work()
    step += 1
    took = ref.frame(pic)
    assert WS.py_stage(hyb, "time_guard", pic, w) == took, step
    if not took:
      continue
    for s in ("begin", "boxes", "slow", "pair", "reattach", "update", "body"):
      WS.py_stage(hyb, s, pic, w)
    native(["twins"], pic, w)           # w.pairs keeps the objects of a merged track, as in the reference
    WS.py_stage(hyb, "distinct", pic, w)
    if not w.lag:
      WS.py_stage(hyb, "miss", pic, w)
    native(["births", "exclude", "guard", "prune", "forget"] + ([] if w.lag else ["zones"]), pic, w)
    same(WS.state_of(ref), WS.state_of(hyb), step, "closed loop", 1e-6)
    seen["pictures"] += 1
    seen["most tracks"] = max(seen["most tracks"], len(ref.tracks))
    seen["ids"] = max(seen["ids"], ref.next_id - 1)
  print(dict(seen))
  return seen


@pytest.mark.parametrize("name", ["stop_and_go", "clock", "both_pods", "gap_hold", "ties"])
def test_closed_loop_scenes(name):
  assert closed_loop(*pictures(name))["pictures"] > 50


def test_closed_loop_long_drive():
  """WORLD_LIFE_LONG_S: seconds of the drive (40 pictures a second)."""
  head, lazy = S.traffic(7, float(os.environ.get("WORLD_LIFE_LONG_S", "120")))
  items, _ = S.pictures((head, list(lazy)))
  seen = closed_loop(head, items)
  assert seen["pictures"] > 4000 and seen["ids"] > 20, seen


# ---------------------------------------------------------------- one test per rule
T_NOW = 200.0


def plain_track(tid, x, y, **kw):
  """a quiet confirmed standing car at road place (x, y); our pose in `plain_state` is the origin."""
  t = T_NOW
  w = [0.0] * 5
  w[kw.get("cls", 0)] = 1.0
  d = dict(id=tid, cls=0, t0=t - 5, t_seen=t, t_clear=t, t_body=-math.inf, mis_since=math.inf, mis_seen=-math.inf, cls_w=w, stand=True, conf=True, in_view=True, occluded=False,
           p_stand=0.9, az_last=0.0, xS=[x, y, 0.0], PS=(np.eye(3) * 0.04).tolist(), xM=[x, y, 0.0, 0.0, 0.0], PM=(np.eye(5) * 0.04).tolist(),
           cam=0, last_cam_t=[t, -math.inf, -math.inf, -math.inf], l=3.0, rate=0.6, n_opp=10.0, score_mean=0.6, hits=10, hist=[0.0] * 72,
           h=0.0, L=4.6, vL=0.1, W=1.85, vW=0.01, n_shape=5, ov={}, twin={}, distinct={})
  d.update(kw)
  return d


def held_entry(x, y, **kw):
  d = dict(cls=0, pos=[x, y], h=0.0, L=4.6, W=1.85, cov=[[0.04, 0.0], [0.0, 0.04]], l=2.0, car=False)
  d.update(kw)
  return d


def plain_state(tracks, latch=None, held=None, **kw):
  s = WS.state_of(WorldTracker(ZONE, None, ("left", "right"), rules=WS.RULES))
  s.update(t=T_NOW, tracks=sorted(tracks, key=lambda k: k["id"]), next_id=1000, held=held or {})
  if latch:
    s["sides"][0]["latch"] = dict(latch)
  s.update(kw)
  return s


def one_box(x, y, score=0.9, own=0, cls=0, centre_ok=True):
  """-> (Picture, Work) with one box at road place (x, y) seen from the origin."""
  b = T._Box()
  b.m, b.i, b.cls, b.score, b.own = None, 0, cls, score, own
  b.az, b.R = math.atan2(y, x), math.hypot(x, y)
  b.lr, b.sa, b.sr, b.sb, b.centre_ok = math.log(b.R), 0.02, 0.1, 0.2, centre_ok
  b.paz = b.az + np.array([0.05, -0.05, -0.04, 0.04])
  b.pR, b.pok, b.pcut = np.full(4, b.R), np.ones(4, bool), np.zeros(4, bool)
  w = WS.new_work()
  w.boxes = [b]
  return T.Picture(T_NOW, ("left", "front"), (0.0, 0.0), (0.0, 0.0, 0.0), 10.0, [meas_of(b, w.O)], edges={}), w


def born(x, y, tracks=(), **kw):
  pic, w = one_box(x, y, **kw)
  trk, _ = Pair().run(plain_state(list(tracks)), "births", pic, w)
  return len(trk.tracks) - len(tracks), trk.stats


def test_births_thresholds_and_places():
  assert born(10.0, 3.3, score=0.45)[0] == 1
  assert born(30.0, 3.3, score=0.44)[0] == 0                  # weak and far from the zone
  assert born(-1.0, 3.3, score=0.2)[0] == 1                   # weak but near the zone
  assert born(-1.0, 3.3, score=0.19)[0] == 0
  assert born(-1.0, 3.3, score=0.3, cls=3)[0] == 0            # a weak person starts nothing
  assert born(10.0, 3.3, own=1)[0] == 0                       # a box partly on our body starts nothing
  n, stats = born(1.0, 1.4)
  assert n == 0 and stats["start_inside_ego"] == 1            # it would stand in our car
  assert born(1.0, 1.4, centre_ok=False)[0] == 1
  assert born(1.0, 1.7)[0] == 1
  n, stats = born(10.0, 3.3, tracks=[plain_track(1, 10.4, 3.4)])
  assert n == 0 and stats["duplicate_start"] == 1
  assert born(10.0, 3.3, tracks=[plain_track(1, 10.4, 3.4, cls=3)])[0] == 1          # another group


def test_births_a_second_box_on_the_same_car_is_a_duplicate_and_numbers_rise():
  pic, w = one_box(10.0, 3.3)
  w.boxes = [w.boxes[0], one_box(10.2, 3.3)[1].boxes[0], one_box(20.0, 3.3)[1].boxes[0]]
  for i, b in enumerate(w.boxes):
    b.i = i
  pic.boxes = pic.boxes * 3
  trk, _ = Pair().run(plain_state([]), "births", pic, w)
  assert [k.id for k in trk.tracks] == [1000, 1001] and trk.next_id == 1002 and trk.stats["duplicate_start"] == 1


def twin_pass(a, b, used, held=None, latch=None):
  w = WS.new_work()
  w.used_t = set(used)
  trk, _ = Pair().run(plain_state([a, b], latch=latch, held=held), "twins", w=w)
  return trk


def test_twins_merge_after_six_and_keep_confirmed_then_seen_more_then_the_lower_number():
  def two(ka=None, kb=None):
    return plain_track(1, 10.0, 3.3, **(ka or {})), plain_track(2, 10.3, 3.3, twin={1: 5}, **(kb or {}))

  def kept(pair, used=(2,)):
    return [k.id for k in twin_pass(*pair, used).tracks]

  assert kept(two()) == [1]                                             # all equal: the lower number
  assert kept(two({"hits": 3})) == [2]
  assert kept(two({"conf": False, "hits": 99})) == [2]
  assert kept(two(), used=()) == [1, 2]                                 # neither seen: nothing counts
  trk = twin_pass(*two(), [1, 2])                                       # both seen in one picture: the count goes back
  assert len(trk.tracks) == 2 and trk.tracks[1].twin[1] == 1
  a, b = two()
  b["twin"] = {1: -19}
  assert twin_pass(a, b, [1, 2]).tracks[1].twin[1] == -20
  a, b = two()
  b["xS"] = [20.0, 3.3, 0.0]
  assert twin_pass(a, b, [2]).tracks[1].twin == {}                      # apart: forgotten


def test_a_merge_hands_hold_times_and_confirmation_to_the_kept_track():
  a = plain_track(1, 10.0, 3.3, l=1.0, t_seen=T_NOW - 1, t_clear=T_NOW - 2, hits=20, conf=False)
  b = plain_track(2, 10.3, 3.3, l=4.0, t_body=T_NOW - 0.1, twin={1: 5}, hits=5, conf=False)
  trk = twin_pass(a, b, [2], held={2: held_entry(10.3, 3.3)}, latch={2: T_NOW - 0.5})
  k = trk.tracks[0]
  assert (k.id, k.l, k.t_seen, k.t_clear, k.t_body, k.conf) == (1, 4.0, T_NOW, T_NOW, T_NOW - 0.1, False)
  assert dict(trk.zones["left"].latch) == {1: T_NOW - 0.5} and list(trk.held) == [1]
  a["conf"] = True
  assert twin_pass(a, b, [2]).tracks[0].conf


def overlapping(age_of_timer, a_kw=None, b_kw=None, together=0, gap=0.2):
  a = plain_track(1, 10.0, 3.3, **(a_kw or {}))
  b = plain_track(2, 10.0 + gap, 3.3, **(b_kw or {}))
  if together:
    a["distinct"], b["distinct"] = {2: together}, {1: together}
  if age_of_timer is not None:
    a["ov"], b["ov"] = {2: T_NOW - age_of_timer}, {1: T_NOW - age_of_timer}
  trk, _ = Pair().run(plain_state([a, b]), "exclude")
  return trk


def test_two_vehicles_cannot_share_road_timers_and_who_stays():
  fresh = overlapping(None)
  assert len(fresh.tracks) == 2 and fresh.tracks[0].ov == {2: T_NOW}            # the timer starts now
  assert len(overlapping(0.04).tracks) == 2 and len(overlapping(0.051).tracks) == 1            # nearly one on the other: 0.05 s
  assert len(overlapping(0.29, gap=3.0).tracks) == 2 and len(overlapping(0.31, gap=3.0).tracks) == 1
  assert len(overlapping(0.16, gap=3.0, b_kw={"conf": False}).tracks) == 1                     # a new one goes sooner
  assert len(overlapping(0.9, together=5).tracks) == 2 and len(overlapping(1.01, together=5).tracks) == 1
  assert [k.id for k in overlapping(2.0).tracks] == [1]                                        # all equal: the lower number
  assert [k.id for k in overlapping(2.0, a_kw={"hits": 3}).tracks] == [2]
  assert [k.id for k in overlapping(2.0, a_kw={"hits": 61}, b_kw={"hits": 90}).tracks] == [1]  # past 60 seniority does not grow
  assert [k.id for k in overlapping(2.0, a_kw={"t0": T_NOW - 1}).tracks] == [2]                # the older one
  assert [k.id for k in overlapping(2.0, a_kw={"conf": False}).tracks] == [2]
  far = overlapping(2.0, gap=8.5)
  assert len(far.tracks) == 2 and far.tracks[0].ov == {} and far.tracks[1].ov == {}


def survive(k, latched=False):
  trk, _ = Pair().run(plain_state([k], latch={k["id"]: T_NOW - 0.5} if latched else None), "prune")
  return len(trk.tracks) == 1


def test_a_standing_vehicle_held_by_the_zone_is_never_ended_by_the_unseen_rules():
  old = dict(t_seen=T_NOW - 30, in_view=False, l=-5.0, PS=(np.eye(3) * 400).tolist())
  k = plain_track(1, -1.0, 3.3, **old)
  assert survive(k, latched=True) and not survive(k)
  assert not survive(plain_track(1, 70.0, 3.3, **old), latched=True)            # only out of range


def test_end_rules_of_a_track_nobody_holds():
  t = T_NOW

  def k(**kw):
    return plain_track(1, kw.pop("x", 10.0), 3.3, **kw)

  assert survive(k(l=-0.5)) and not survive(k(l=-0.51))
  assert survive(k(conf=False, l=-2.9, t0=t - 1)) and not survive(k(conf=False, l=-3.1, t0=t - 1))
  assert not survive(k(conf=False, t0=t - 1.3))
  assert not survive(k(conf=False, t0=t - 1, t_seen=t - 0.7))
  assert survive(k(stand=False, t_seen=t - 1.1)) and not survive(k(stand=False, t_seen=t - 1.3))
  assert survive(k(t_seen=t - 7)) and not survive(k(t_seen=t - 7, in_view=False))
  wide = (np.eye(3) * 25).tolist()
  assert not survive(k(t_seen=t - 0.2, PS=wide)) and survive(k(t_seen=t - 0.05, PS=wide))
  assert not survive(k(x=61.0))


def test_a_full_list_keeps_held_then_confirmed_then_certain_then_low_numbers():
  tracks = [plain_track(1, 10, 3.3, conf=False, l=1.0), plain_track(2, 14, 3.3, l=2.0), plain_track(3, 18, 3.3, l=4.0),
            plain_track(4, 22, 3.3, l=2.0), plain_track(5, -1, 3.3, conf=False, l=0.0)]
  cfg = dataclasses.replace(WorldConfig(), max_tracks=3)
  trk, _ = Pair(cfg).run(plain_state(tracks, latch={5: T_NOW}), "prune")
  assert [k.id for k in trk.tracks] == [2, 3, 5] and trk.stats["capacity"] == 1
  trk, _ = Pair().run(plain_state([plain_track(i, -20 + 0.5 * i, 3.3) for i in range(1, 71)]), "prune")
  assert [k.id for k in trk.tracks] == list(range(1, 65))


def test_dead_numbers_leave_every_per_pair_map():
  k = plain_track(1, 10, 3.3, ov={2: T_NOW, 7: T_NOW}, twin={7: 2}, distinct={2: 1, 9: 3})
  trk, _ = Pair().run(plain_state([k, plain_track(2, 30, 3.3)]), "forget")
  assert trk.tracks[0].ov == {2: T_NOW} and trk.tracks[0].twin == {} and trk.tracks[0].distinct == {2: 1}


def published(pair, state, t_ref, pose=(0.0, 0.0, 0.0)):
  WS.compare_publish(pair.reference(state), pair.nat, t_ref, pose)
  return pair.nat.publish(t_ref, pose)


def test_publish_looks_ahead_at_most_lead_max_s_and_never_back():
  state = plain_state([plain_track(1, 10, 3.3, stand=False, xM=[10.0, 3.3, 10.0, 0.0, 0.0])])
  pair = Pair()
  x = {d: published(pair, state, T_NOW + d)[0][0]["x"] for d in (-1.0, 0.0, 0.1, 0.16, 1.0)}
  assert x[1.0] == x[0.16] == pytest.approx(11.6)
  assert x[0.1] == pytest.approx(11.0)
  assert x[-1.0] == x[0.0] == pytest.approx(10.0)


def test_publish_leaves_out_weak_and_inside_tracks_but_names_every_id_of_an_answer():
  pair = Pair()
  tracks = [plain_track(1, 10, 3.3, conf=False), plain_track(2, 1.0, 0.0, t_seen=T_NOW - 1), plain_track(3, 12, 3.3, l=-0.1), plain_track(4, 14, 3.3)]
  state = plain_state(tracks)
  state["sides"][0]["answer"] = dict(state=1, cause=0, reason=0, narrow=False, share=1.0, probability=0.0, ids=[], block=0)
  assert [t["id"] for t in published(pair, state, T_NOW)[0]] == [4]
  state["sides"][0]["latch"] = {1: T_NOW, 3: T_NOW, 9: T_NOW}
  state["held"] = {9: held_entry(-1.0, 3.3)}
  got, zones = published(pair, state, T_NOW)
  assert [t["id"] for t in got] == [1, 3, 4, 9]
  assert set(zones["left"]["ids"]) <= {t["id"] for t in got}
  assert got[-1]["coasting"] and got[-1]["speed"] == 0.0 and got[-1]["seen"] == 0


def test_a_restart_keeps_the_holds_in_our_frame_and_counts_them_from_the_new_time():
  held = {7: held_entry(5.0, 4.0, h=0.5, cov=[[0.04, 0.0], [0.0, 0.09]])}
  state = plain_state([plain_track(7, 5, 4)], latch={7: T_NOW - 3}, held=held, pose=[1.0, 2.0, math.pi / 2])
  trk, _ = Pair().run(state, "restart", arg=T_NOW + 50)
  assert trk.tracks == [] and trk.t is None
  assert dict(trk.zones["left"].latch) == {7: T_NOW + 50}
  h = trk.held[7]
  assert h["car"] and list(h["pos"]) == pytest.approx([2.0, -4.0]) and h["h"] == pytest.approx(0.5 - math.pi / 2)
  assert h["cov"].tolist() == [[0.04, 0.0], [0.0, 0.09]]                       # as the reference: the covariance is not turned
  again, _ = Pair().run(dict(WS.state_of(trk), t=T_NOW + 50), "restart", arg=T_NOW + 90)
  assert list(again.held[7]["pos"]) == pytest.approx([2.0, -4.0])              # not turned a second time


def test_reset_keeps_only_the_next_number_and_forgets_the_counters():
  state = plain_state([plain_track(1, 5, 4)], latch={1: T_NOW}, stats={k: 3 for k in WS.STATS})
  _, native = Pair().run(state, "reset")
  assert native["next_id"] == 1000 and native["tracks"] == [] and native["held"] == {} and native["t"] is None
  assert not any(native["stats"].values())


def test_an_impossible_car_changes_nothing():
  pair = Pair()
  state = plain_state([plain_track(1, 5, 4)])
  state["sides"][0]["window"] = [dict(t=T_NOW, cam=0, seen=5)]
  for bad in (dataclasses.replace(ZONE, ego_front=-2.0), dataclasses.replace(ZONE, ego_half_width=0.0), dataclasses.replace(ZONE, lat_max=math.nan)):
    pair.nat.set(state)
    pair.nat.set_zone(bad)
    same(state, pair.nat.get())
    with pytest.raises(ValueError):
      pair.reference(state).set_zone(bad)


def test_the_native_side_reports_where_the_reference_raises():
  pair = Pair()
  w = WS.new_work()                                                    # one vehicle infinitely far in the same direction: math.log(0)
  w.used_t = {2}
  state = plain_state([plain_track(1, math.inf, 0.0), plain_track(2, 5.0, 0.0)])
  assert pair.run(state, "twins", w=w) == (None, None)
  pic, w = one_box(10.0, 3.3)                                          # a corner direction that is not a number: int(nan)
  w.boxes[0].paz = np.array([math.nan, 0.1, 0.2, 0.3])
  assert pair.run(plain_state([]), "zones", pic, w) == (None, None)
  pair.run(plain_state([]), "reset")


def test_a_published_list_that_is_full_never_loses_the_zone_answer():
  """64 live tracks and 100 held ones whose tracks are gone, all named by the zone: the 128-entry list cannot hold them; the answer stays."""
  pair = Pair()
  live = [plain_track(i, -20 + 0.5 * i, 3.3) for i in range(1, 65)]
  state = plain_state(live, latch=dict.fromkeys(range(1, 165), T_NOW), held={i: held_entry(-1.0, 3.3) for i in range(65, 165)})
  state["sides"][0]["answer"] = dict(state=1, cause=0, reason=0, narrow=False, share=1.0, probability=0.0, ids=[], block=0)
  state["sides"][0]["t0"] = T_NOW - 100          # long past the warm-up
  want = pair.reference(state)
  want.publish(T_NOW, (0.0, 0.0, 0.0))
  pair.nat.set(state)
  got, zones = pair.nat.publish(T_NOW, (0.0, 0.0, 0.0))
  assert len(got) == 128 and len({t["id"] for t in got}) == 128
  assert WS.STATES[zones["left"]["state"]] == want.published["left"].state == "occupied"
  assert set(zones["left"]["ids"]) == set(want.published["left"].ids) and len(zones["left"]["ids"]) > 100


# ---------------------------------------------------------------- what the safety rules take from a picture and from publish(), at their limits
def zones_picture(boxes=(), withheld=0):
  """a left picture with boxes (cls, score, own, y): all four road corners at (0, y) of our car."""
  made = [ME.BoxMeas(cls, score, own, np.array([0.0, y]), 1.0, None, None, None, None, None, True, np.zeros(5), np.zeros(5), np.zeros(5),
                     np.ones(5, bool), np.zeros(5, bool)) for cls, score, own, y in boxes]
  return T.Picture(T_NOW, ("left", "front"), (0.0, 0.0), (0.0, 0.0, 0.0), 1.0, made, None, (np.zeros(0), np.zeros(0)), None, {}, {"left": withheld})


@pytest.mark.parametrize("box, counted", [((0, 0.2, 0, 2.5), 1), ((0, 0.1999999, 0, 2.5), 0), ((1, 0.9, 1, 2.5), 1), ((2, 0.9, 0, 2.5), 1),
                                          ((4, 0.9, 0, 2.5), 1), ((3, 0.9, 0, 2.5), 0), ((0, 0.9, OWN, 2.5), 0), ((0, 0.9, 0, 30.0), 0),
                                          ((0, 0.9, 0, -2.5), 0)])
def test_which_boxes_count_against_an_empty_zone(box, counted):
  trk, _ = Pair().run(plain_state([]), "zones", zones_picture([box]))
  assert sum(n for _, _, kind, n in trk.zones["left"].against if kind == "weak") == (counted if WS.RULES.weak_n else 0)


def test_withheld_boxes_of_a_picture_reach_the_zone():
  trk, _ = Pair().run(plain_state([]), "zones", zones_picture(withheld=2))
  assert [(kind, n) for _, _, kind, n in trk.zones["left"].against] == ([("withheld", 2)] if WS.RULES.withheld_n else [])


def all_seen_empty(tracks=()):
  state = plain_state(list(tracks), t=0.0)
  for d in state["sides"]:
    d.update(window=[dict(t=0.0, cam=0, seen=(1 << 33) - 1)], ok_since=-1.0, t0=-50.0,
             answer=dict(state=0, cause=0, reason=0, narrow=False, share=1.0, probability=0.0, ids=[], block=0))
  return state


@pytest.mark.parametrize("ahead, stale", [(0.0, False), (0.3, False), (0.3000001, True), (2.0, True)])
def test_no_free_from_an_old_picture(ahead, stale):
  got = published(Pair(), all_seen_empty(), ahead)[1]["left"]
  assert (WS.STATES[got["state"]], WS.BLOCKS[got["block"]]) == (("unknown", "stale") if stale and WS.RULES.free_max_age_s else ("free", ""))


def test_publish_asks_about_unconfirmed_tracks():
  k = plain_track(1, 0.0, 2.6, conf=False, t_seen=0.0)
  got = published(Pair(), all_seen_empty([k]), 0.0)[1]["left"]
  assert (WS.STATES[got["state"]], WS.BLOCKS[got["block"]]) == (("unknown", "tentative") if WS.RULES.tentative_p else ("free", ""))
