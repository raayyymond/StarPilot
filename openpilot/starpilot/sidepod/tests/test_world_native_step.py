"""Native tracker stages of world_step.cpp (time guard, stages 1-6 and 8, the order of a picture) against the Python reference.  Owner: package 4.

  scenes        every picture of the made-up scenes and of long mixed traffic: the reference's state is loaded into the native tracker before each
                of these stages, one stage runs on both, state and work are compared (world_state.compare_frame)
  random        thousands of made-up states and pictures: many tracks and boxes, late pictures, gaps, corner-placed and partly hidden boxes, NaN
  rules         equal-cost associations, empty inputs, the body rule, the time guard and where the reference would raise, each named

What the other tracker half (world_life.cpp) provides while it is missing: `restart`.  Until it is there the reference's restart is switched off as
well, and the whole-picture comparison is skipped; both switch over by themselves."""
import copy
import math
from collections import Counter

import numpy as np
import pytest

from openpilot.starpilot.sidepod.tests import world_scenes as S
from openpilot.starpilot.sidepod.tests import world_state as WS
from openpilot.starpilot.sidepod.tests.native_api import needs_test_api
from openpilot.starpilot.sidepod.track import measure as ME
from openpilot.starpilot.sidepod.track.world import Picture, WorldTracker, tracker as T
from openpilot.starpilot.sidepod.track.world.config import WorldConfig

pytestmark = needs_test_api("pt_test_world_state_new", "pt_test_world_state_row")

MINE = ("time_guard", "begin", "boxes", "slow", "pair", "reattach", "update", "body", "distinct", "miss")
ZCFG = S.zone_of({"zone": S.ZONE})
TOL = 1e-9


def life_is_native():
  """is world_life.cpp written (does the native restart do anything)?"""
  trk = WorldTracker(ZCFG)
  trk.t = 1.0
  trk.tracks = [rand_track(np.random.default_rng(0), 1, 1.0, (0.0, 0.0, 0.0))]
  trk.next_id = 2
  nat = WS.NativeWorld(ZCFG)
  nat.set(WS.state_of(trk))
  nat.stage("restart", 5.0)
  return not nat.get()["tracks"]


def reference(*args, **kw):
  trk = WorldTracker(*args, **kw)
  if not life_is_native():
    trk._restart = lambda t: None
  return trk


# ---------------------------------------------------------------- made-up states and pictures
def cov(rng, n, scale):
  a = rng.normal(0, 1, (n, n)) * np.asarray(scale)[:, None]
  return a @ a.T + np.diag(np.asarray(scale) ** 2 * 0.05)


def rand_track(rng, tid, t, pose, side=1.0):
  k = T.Track(tid, t - float(rng.uniform(0, 8)))
  k.cls = int(rng.choice([0, 0, 0, 0, 1, 2, 3, 4]))
  k.cls_w = {k.cls: float(rng.uniform(0.2, 3))}
  if rng.random() < 0.4:
    k.cls_w[int(rng.integers(0, 5))] = float(rng.uniform(0.2, 3))
  r, a = float(rng.uniform(1.0, 30)), float(rng.uniform(0.0, math.pi)) * side + pose[2]
  x, y = pose[0] + r * math.cos(a), pose[1] + side + r * math.sin(a)
  standing = rng.random() < 0.5
  k.stand = bool(standing)
  k.p_stand = float(rng.uniform(0.001, 0.999) if rng.random() < 0.85 else rng.choice([0.004, 0.015, 0.04, 0.96, 0.999]))
  k.xS = np.array([x, y, rng.normal(0, 0.2)])
  v = (0.0, 0.0) if standing and rng.random() < 0.5 else tuple(rng.normal(0, 8, 2))
  k.xM = np.array([x + rng.normal(0, 0.4), y + rng.normal(0, 0.4), v[0], v[1], rng.normal(0, 0.2)])
  k.PS = cov(rng, 3, [0.6, 0.6, 0.2])
  k.PM = cov(rng, 5, [0.6, 0.6, 2.0, 1.0, 0.2])
  k.az_last = float(rng.uniform(-math.pi, math.pi))
  cams = [("left", "front"), ("left", "rear"), ("right", "front"), ("right", "rear")]
  k.cam = None if rng.random() < 0.1 else cams[int(rng.integers(0, 2 if side > 0 else 4))]
  k.last_cam_t = {c: t - float(rng.uniform(0, 1.2)) for c in cams if rng.random() < 0.4}
  if k.cam is not None:
    k.last_cam_t[k.cam] = t - float(rng.uniform(0, 1.2))
  k.t_seen = t - float(rng.uniform(0, 1))
  k.t_clear = k.t_seen - float(rng.uniform(0, 2) if rng.random() < 0.3 else 0.0)
  k.t_body = -math.inf if rng.random() < 0.7 else t - float(rng.uniform(0, 1))
  k.conf, k.in_view, k.occluded = bool(rng.random() < 0.65), bool(rng.random() < 0.8), bool(rng.random() < 0.2)
  k.l = float(rng.uniform(-3, 5))
  k.rate, k.n_opp = float(rng.uniform(0, 1)), float(rng.choice([4.0, rng.uniform(1, 40), 40.0]))
  k.score_mean, k.hits = float(rng.uniform(0.1, 0.9)), int(rng.integers(1, 10))
  k.hist = -rng.uniform(0, 6, T.S.NB)
  k.hist -= k.hist.max()
  k.h = float(rng.uniform(-math.pi, math.pi))
  pr = T.S.PRIOR[k.cls]
  k.L, k.vL, k.W, k.vW = pr[0] * float(rng.uniform(0.8, 1.2)), pr[1] ** 2, pr[2] * float(rng.uniform(0.8, 1.2)), pr[3] ** 2
  k.n_shape = int(rng.integers(0, 14))
  return k


def rand_box(rng, x, y, h, origin, cls, score=None, own=None, from_corners=False, factor=1.0, noise=1.0):
  """a BoxMeas of a car at (x, y, heading), vehicle frame."""
  ox, oy = origin
  length, width = T.S.PRIOR[cls][0], T.S.PRIOR[cls][2]
  c, s = math.cos(h), math.sin(h)
  pts = [(x + c * a * length - s * b * width, y + s * a * length + c * b * width) for a, b in T.S.CORN] + [(x, y)]
  az = np.array([math.atan2(py - oy, px - ox) for px, py in pts]) + noise * rng.normal(0, 0.004, 5)
  R = np.array([math.hypot(px - ox, py - oy) for px, py in pts]) * factor * (1 + noise * rng.normal(0, 0.02, 5))
  R = np.maximum(R, 0.5)
  if rng.random() < 0.05:
    R[int(rng.integers(0, 4))] = math.nan
  centre = float(R[4]) if np.isfinite(R[4]) else 5.0
  if own is None:
    own = int(rng.choice([0, 0, 0, 0, 0, 1, 1, 2]))
  return ME.BoxMeas(cls, float(rng.uniform(0.08, 0.97)) if score is None else score, own, np.array(origin, float), 1.0,
                    float(az[4]), math.log(centre), float(rng.uniform(0.01, 0.06)), float(rng.uniform(0.1, 0.3)),
                    None if rng.random() < 0.3 else float(rng.uniform(0.05, 0.4)), bool(from_corners), az, R,
                    rng.uniform(0.0, 1.35, 5), rng.random(5) < 0.93, rng.random(5) < 0.04)


def placer(m, heading, length, width):
  return ME.centre_from_corners(m, heading, length, width)


def flat_view(cam):
  """the flat rule the test library has for pictures without a lens (world_testapi.world_flat_view)."""
  yaw = math.radians((45.0 if cam[1] == "front" else 135.0) * (1.0 if cam[0] == "left" else -1.0))
  return lambda az, R: 0.75 if abs(T.wrap(az - yaw)) < math.radians(60) and R < 30 else 0.0


def rand_case(seed):
  """-> (reference tracker, picture): a state with tracks and a picture with boxes mostly near them."""
  rng = np.random.default_rng([seed, 77])
  side = 1.0 if rng.random() < 0.8 else -1.0
  sides = ("left",) if side > 0 else ("left", "right")
  trk = reference(ZCFG, None, sides)
  t = 100.0 + float(rng.uniform(0, 5))
  pose = (float(rng.uniform(-200, 200)), float(rng.uniform(-200, 200)), float(rng.uniform(-math.pi, math.pi)))
  trk.t, trk.pose, trk.speed = t, pose, float(rng.choice([0.0, 0.3, 12.0]))
  trk.still_since = t - float(rng.uniform(0, 8)) if trk.speed < 0.5 else None
  n_tracks = int(rng.choice([0, 1, 2, 3, 5, 8, 14]))
  trk.tracks = [rand_track(rng, i + 1, t, pose, side) for i in range(n_tracks)]
  if n_tracks > 3 and rng.random() < 0.3:       # a parked row, so that the neighbours' heading is used
    for i, k in enumerate(trk.tracks[:4]):
      k.cls, k.cls_w, k.stand, k.conf, k.n_shape, k.h = 0, {0: 1.0}, True, True, 5, pose[2] + 0.05 * i
      k.xS[:2] = (pose[0] + 3.0 + 2.5 * i, pose[1] + 3.0 * side)
    trk.speed, trk.still_since = 0.0, t - 6.0
  trk.next_id = n_tracks + 1
  for k in trk.tracks:                          # very sure of itself: a box that moved is outside its gate and can only be re-attached
    if rng.random() < 0.3:
      k.conf, k.PS, k.PM = True, k.PS * 1e-3, k.PM * 1e-3

  u = rng.random()
  dt = 0.0 if u < 0.1 else -float(rng.uniform(0.0, 0.14)) if u < 0.3 else float(rng.uniform(0.001, 0.1)) if u < 0.9 else float(rng.uniform(0.5, 1.9))
  step = trk.speed * max(dt, 0.0)
  now_pose = (pose[0] + step * math.cos(pose[2]), pose[1] + step * math.sin(pose[2]), pose[2] + float(rng.normal(0, 0.01)))
  cam = ("left" if side > 0 or rng.random() < 0.5 else "right", "front" if rng.random() < 0.5 else "rear")
  origin = (2.5 if cam[1] == "front" else 2.0, 1.0 if cam[0] == "left" else -1.0)
  c, s = math.cos(now_pose[2]), math.sin(now_pose[2])
  boxes = []
  for _ in range(int(rng.choice([0, 1, 2, 3, 5, 8, 16]))):
    if trk.tracks and rng.random() < 0.8:
      k = trk.tracks[int(rng.integers(0, len(trk.tracks)))]
      p = k.pos() + k.vel() * dt
      dx, dy = p[0] - now_pose[0], p[1] - now_pose[1]
      x, y, h, cls = c * dx + s * dy, -s * dx + c * dy, k.h - now_pose[2], k.cls
      spread = float(rng.choice([0.02, 0.05, 0.3, 1.5]))
      x, y = x + float(rng.normal(0, spread)), y + float(rng.normal(0, spread))
    else:
      x, y, h = float(rng.uniform(-20, 20)), float(rng.uniform(1.5, 8)) * side, float(rng.uniform(-math.pi, math.pi))
      cls = int(rng.choice([0, 1, 2, 3, 4]))
    if rng.random() < 0.1:
      cls = int(rng.integers(0, 5))
    boxes.append(rand_box(rng, x, y, h, origin, cls, from_corners=rng.random() < 0.25, factor=float(rng.choice([1.0, 1.1, 0.9, 1.45]))))
    if rng.random() < 0.12:
      boxes.append(copy.deepcopy(boxes[-1]))          # the same box twice: equal score
  pic = Picture(t + dt, cam, origin, now_pose, trk.speed, boxes, flat_view(cam) if rng.random() < 0.9 else None,
                placer=placer if rng.random() < 0.9 else None)
  return trk, pic


# ---------------------------------------------------------------- running and counting
def counting(monkeypatch, seen):
  """count what the reference did in each stage, to know that the comparisons went through every rule."""
  py_stage = WS.py_stage

  def wrapped(trk, name, pic, w, *a, **kw):
    before = {k.id: (k.conf, k.stand) for k in trk.tracks} if name == "update" else None
    n_pairs = len(w.pairs) if name == "reattach" else 0
    r = py_stage(trk, name, pic, w, *a, **kw)
    if name in MINE:
      seen[name] += 1
    if name == "begin" and w.lag:
      seen["late"] += 1
    elif name == "boxes":
      seen["boxes_seen"] += len(w.boxes)
      seen["corner_boxes"] += sum(not b.centre_ok for b in w.boxes)
      seen["merged"] += sum(m.own != T.OWN for m in pic.boxes) - len(w.boxes)
    elif name == "pair":
      seen["paired"] += len(w.pairs)
      seen["free_boxes"] += len(w.boxes) - len(w.used_b)
    elif name == "reattach":
      seen["reattached"] += len(w.pairs) - n_pairs
    elif name == "update":
      for k, b in w.pairs:
        seen["new_conf"] += k.conf and not before[k.id][0]
        seen["flip"] += k.stand != before[k.id][1]
        seen["length"] += trk._length(k, b) is not None
        seen["partial_pair"] += b.own == T.PARTIAL
        seen["row"] += k.cls in (0, 1) and trk._row(k) is not None
    elif name == "body":
      seen["body"] += len(w.body)
    elif name == "miss":
      for k in trk.tracks:
        if k.id not in w.used_t and k.id not in w.body:
          seen["missed"] += 1
          seen["occluded"] += k.occluded
          seen["unseen"] += not k.in_view
    return r
  monkeypatch.setattr(WS, "py_stage", wrapped)


def native_for(zone, sides, lenses, cfg=None):
  nat = WS.NativeWorld(zone, cfg, sides)
  for cam, model in lenses.items():
    nat.set_lens(cam, model)
  return nat


def run_stream(stream):
  """every picture of a scene, my stages compared.  -> number of pictures compared."""
  head, cycles = stream
  items, lenses = S.pictures((head, list(cycles)))
  sides = tuple(head["calibration"])
  zone = S.zone_of(head)
  trk = reference(zone, None, sides)
  nat = native_for(zone, sides, lenses)
  n = done = 0
  for item in items:
    if item[0] != "picture":
      if item[0] == "reset":
        trk.reset()
        if not life_is_native():
          trk._restart = lambda t: None
      else:
        getattr(trk, item[0])(*item[1:])
        if item[0] == "set_zone":
          nat = native_for(item[1], sides, lenses)
      continue
    n += 1
    run_mine(trk, nat, item[1], step=n, whole=True)
    done += 1
  return done


@pytest.mark.parametrize("name", list(S.SCENES))
def test_stages_on_every_picture_of_a_scene(name, monkeypatch):
  seen = Counter()
  counting(monkeypatch, seen)
  assert run_stream(S.scene(name)) > 200
  assert seen["paired"] > 50 and seen["boxes_seen"] > 50, seen


@pytest.mark.parametrize(("seed", "sides"), [(3, ("left",)), (4, ("left", "right"))])
def test_stages_on_long_mixed_traffic(seed, sides, monkeypatch):
  seen = Counter()
  counting(monkeypatch, seen)
  assert run_stream(S.traffic(seed, 150, sides=sides)) > 5000
  assert all(seen[s] >= 2000 for s in MINE), seen
  # (re-attach, a paired box on our body and the parked row are rare in this traffic: the random states and the named tests hold them)
  for what in ("corner_boxes", "merged", "paired", "free_boxes", "new_conf", "flip", "length", "body", "missed", "occluded", "unseen"):
    assert seen[what] > 0, (what, seen)


def test_stages_on_thousands_of_random_states(monkeypatch):
  seen = Counter()
  counting(monkeypatch, seen)
  nat = {s: WS.NativeWorld(ZCFG, None, s) for s in (("left",), ("left", "right"))}
  for seed in range(3000):
    trk, pic = rand_case(seed)
    run_mine(trk, nat[trk.sides], pic, step=seed)
  assert all(seen[s] >= 2000 for s in MINE), seen
  want = dict(late=300, corner_boxes=500, merged=500, paired=2000, free_boxes=1000, reattached=20, new_conf=100, flip=100, length=100,
              partial_pair=100, row=50, body=100, missed=2000, occluded=100, unseen=100)
  assert not {k: (seen[k], v) for k, v in want.items() if seen[k] < v}, seen


def test_nan_inputs_are_carried_as_the_reference_carries_them(monkeypatch):
  seen = Counter()
  counting(monkeypatch, seen)
  nat = WS.NativeWorld(ZCFG, None, ("left",))
  ran = 0
  for seed in range(1500):
    rng = np.random.default_rng([seed, 5])
    trk, pic = rand_case(seed)
    if trk.sides != ("left",):
      continue
    what = seed % 8
    if what == 0:
      pic.speed = math.nan
    elif what == 1:
      pic.pose = (math.nan, pic.pose[1], pic.pose[2])
    elif what == 2:
      pic.pose = (pic.pose[0], pic.pose[1], math.nan)
    elif what == 3 and pic.boxes:
      pic.boxes[0].az = math.nan
    elif what == 4 and pic.boxes:
      pic.boxes[0].lr = math.nan
      pic.boxes[0].sigma_bias = 0.2
    elif what == 5 and pic.boxes:
      pic.boxes[0].pt_az[:] = math.nan
      pic.boxes[0].pt_R[:] = math.inf
      pic.boxes[0].pt_theta[:] = math.nan
    elif what == 6 and trk.tracks:
      # (a track with a NaN state is dropped by the guard before it is ever paired; a NaN pairing COST, which needs p_stand below
      # pair_stand_min on top, has no defined place in the reference's sort and is left out)
      k = trk.tracks[int(rng.integers(len(trk.tracks)))]
      k.xS[0], k.p_stand = math.nan, 0.5
    elif what == 7 and trk.tracks:
      trk.tracks[int(rng.integers(len(trk.tracks)))].h = math.nan
    try:
      probe = WS.restore(WS.state_of(trk), trk.zone_cfg, trk.cfg, trk.sides)
      w = WS.new_work()
      for name in WS.FRAME_ORDER[:10]:
        if name in MINE and not (w.lag and name == "miss"):
          WS.py_stage(probe, name, pic, w)
    except (ValueError, ZeroDivisionError, OverflowError):
      continue                                          # where it raises: test_where_the_reference_raises
    ran += 1
    run_mine(trk, nat, pic, step=seed)
  assert ran > 800, ran


def close(want, got):
  """two flat forms within the tolerance (quick; a difference is then named by world_state.differences, which also knows angles)."""
  if len(want) != len(got):
    return False
  with np.errstate(invalid="ignore"):
    return bool(np.all((want == got) | (np.isnan(want) & np.isnan(got)) | (np.abs(want - got) <= TOL * (1 + np.abs(want)))))


def run_mine(trk, nat, pic, step=None, stages=MINE, reason=None, now=None, whole=False):
  """world_state.compare_frame for the stages of this package: before each, the reference's state and work are loaded into the native tracker, the
  stage runs on both and they are compared.  whole=False stops after the last of them (the other half of the reference is then not run).  -> the Work."""
  w = WS.new_work()
  state = None                                          # the reference's state now, flat
  for name in ("time_guard", *(WS.FRAME_ORDER if whole else WS.FRAME_ORDER[:10])):
    if w.lag and name in WS.NOT_ON_LATE:
      continue
    check = name in stages
    if check:
      state = WS.flat(WS.state_of(trk)) if state is None else state
      nat.set_flat(state)
      nat.picture(pic, now, reason)
      if name not in ("time_guard", "begin"):
        nat.set_work(WS.work_state(w))
      got = nat.stage(name)
    want = WS.py_stage(trk, name, pic, w, reason, now)
    state = None
    if check:
      state = WS.flat(WS.state_of(trk))
      bad = got == 2 or (name == "time_guard" and bool(want) != bool(got)) or not close(state, nat.get_flat())
      if not bad and name != "time_guard":
        bad = not close(WS.flat_work(WS.work_state(w)), WS.flat_work(nat.work()))
      if bad:
        d = WS.differences(WS.state_of(trk), nat.get(), TOL)
        if got == 2:
          d.insert(0, ("failed", False, True))
        if name == "time_guard" and bool(want) != bool(got):
          d.insert(0, ("return", bool(want), bool(got)))
        if name != "time_guard":
          d += WS.differences(WS.work_state(w), nat.work(), TOL, "work")
        if d:
          raise WS.Difference(name, d, step)
    if name == "time_guard" and not want:
      break
  return w


# ---------------------------------------------------------------- ties: equal-cost associations
def one_track(tid, x, y, conf=True, cls=0, t=100.0, **kw):
  k = T.Track(tid, t - 2.0)
  k.cls, k.cls_w, k.conf, k.l, k.hits = cls, {cls: 1.0}, conf, 2.5, 5
  k.xS = np.array([x, y, 0.0])
  k.xM = np.array([x, y, 0.0, 0.0, 0.0])
  k.PS = np.diag([0.3, 0.3, 0.04])
  k.PM = np.diag([0.3, 0.3, 4.0, 1.0, 0.04])
  k.p_stand, k.stand, k.t_seen, k.t_clear = 0.8, True, t - 0.05, t - 0.05
  k.hist, k.h, k.n_shape = np.zeros(T.S.NB), 0.0, 0
  pr = T.S.PRIOR[cls]
  k.L, k.vL, k.W, k.vW = pr[0], pr[1] ** 2, pr[2], pr[3] ** 2
  k.az_last = math.atan2(y - 1.0, x - 2.5)
  k.cam, k.last_cam_t = ("left", "front"), {("left", "front"): t - 0.05}
  for n, v in kw.items():
    setattr(k, n, v)
  return k


def exact_box(x, y, score=0.8, own=0, cls=0):
  return rand_box(np.random.default_rng(1), x, y, 0.0, (2.5, 1.0), cls, score=score, own=own, noise=0.0)


def case(tracks, boxes, t=100.05, cfg=None, **pic_kw):
  trk = reference(ZCFG, cfg, ("left",))
  trk.t, trk.pose, trk.speed, trk.tracks = 100.0, (0.0, 0.0, 0.0), 10.0, tracks
  trk.next_id = max([k.id for k in tracks], default=0) + 1
  cam = ("left", "front")
  kw = dict(view=flat_view(cam), placer=placer)
  kw.update(pic_kw)
  pic = Picture(t, cam, (2.5, 1.0), (0.0, 0.0, 0.0), 10.0, boxes, **kw)
  return trk, pic


def both(trk, pic, **kw):
  nat = WS.NativeWorld(ZCFG, trk.cfg, trk.sides)
  w = run_mine(trk, nat, pic, **kw)
  return trk, w


def test_two_equal_tracks_one_box_the_lower_id_takes_it():
  trk, w = both(*case([one_track(4, 6.0, 4.0), one_track(9, 6.0, 4.0)], [exact_box(6.0, 4.0)]))
  assert [k.id for k, _ in w.pairs] == [4]


def test_one_track_two_boxes_of_equal_cost_the_lower_box_takes_it():
  cfg = WorldConfig(dup_across=0.0)                     # both stay boxes of their own
  a, b = exact_box(6.0, 4.0), exact_box(6.0, 4.0)
  trk, w = both(*case([one_track(1, 6.0, 4.0)], [a, b], cfg=cfg))
  assert [(k.id, x.i) for k, x in w.pairs] == [(1, 0)] and w.used_b == {0}


def test_equal_scores_keep_the_order_of_the_boxes_and_one_box_per_vehicle():
  boxes = [exact_box(6.0, 4.0, 0.5), exact_box(12.0, 4.0, 0.9), exact_box(-3.0, 4.0, 0.5), exact_box(6.0, 4.0, 0.5)]
  trk, w = both(*case([], boxes))
  assert [b.i for b in w.boxes] == [1, 0, 2]


def test_two_tracks_two_boxes_all_equal_pair_in_order():
  cfg = WorldConfig(dup_across=0.0)
  trk, w = both(*case([one_track(2, 6.0, 4.0), one_track(3, 6.0, 4.0)], [exact_box(6.0, 4.0), exact_box(6.0, 4.0)], cfg=cfg))
  assert [(k.id, x.i) for k, x in w.pairs] == [(2, 0), (3, 1)]


def test_reattach_tie_takes_the_first_box():
  cfg = WorldConfig(gate=1e-6, dup_across=0.0)          # nothing pairs: only the re-attach can take a box
  trk, w = both(*case([one_track(1, 6.0, 4.0)], [exact_box(6.2, 4.0), exact_box(6.2, 4.0)], cfg=cfg))
  assert [(k.id, x.i) for k, x in w.pairs] == [(1, 0)] and trk.stats["reattached"] == 1


def test_body_box_tie_goes_to_the_lower_id():
  trk, w = both(*case([one_track(5, 3.0, 1.9, t_clear=90.0), one_track(8, 3.0, 1.9, t_clear=90.0)], [exact_box(3.0, 1.9, own=T.PARTIAL)]))
  assert not w.pairs and w.body == {5} and trk.tracks[0].t_body == 100.05 and trk.tracks[1].t_body == -math.inf


@pytest.mark.parametrize("gone_first", [False, True])
def test_a_pair_merged_away_as_a_twin_is_still_counted_by_the_other(gone_first):
  trk, pic = case([one_track(1, 6.0, 4.0), one_track(2, 9.0, 4.0)], [])
  nat = WS.NativeWorld(ZCFG)
  w = WS.new_work()
  w.pairs = [(trk.tracks[0], None), (T.Track(7, 99.0), None)]           # track 7 is gone
  if gone_first:
    w.pairs.reverse()
  state = WS.work_state(WS.new_work())
  state["pairs"] = [dict(id=k.id, box=box_dict()) for k, _ in w.pairs]
  pic.boxes = [exact_box(6.0, 4.0)]
  nat.set(WS.state_of(trk))
  nat.picture(pic)
  nat.set_work(state)
  nat.stage("distinct")
  WS.py_stage(trk, "distinct", pic, w)
  assert trk.tracks[0].distinct == {7: 1} and not WS.differences(WS.state_of(trk), nat.get(), TOL)


def box_dict():
  return dict(i=0, cls=0, own=0, score=0.8, az=0.0, lr=1.0, R=2.7, sa=0.01, sr=0.1, sb=0.1, centre_ok=True, paz=[0.0] * 4, pR=[2.0] * 4,
              pok=[True] * 4, pcut=[False] * 4)


# ---------------------------------------------------------------- the body rule
def test_a_box_partly_on_our_body_renews_the_track_and_is_not_a_miss():
  # the track has not been seen clear for longer than soft_s: the partly hidden box may not move it
  trk, pic = case([one_track(1, 3.0, 2.0, t_clear=90.0)], [exact_box(3.0, 2.0, own=T.PARTIAL)])
  k = trk.tracks[0]
  l0, rate0, n0, x0 = k.l, k.rate, k.n_opp, k.xS.copy()
  trk, w = both(trk, pic)
  assert not w.pairs and w.body == {1} and k.t_body == pic.t
  assert (k.l, k.rate, k.n_opp) == (l0, rate0, n0) and np.allclose(k.xS, x0)     # no miss, no update
  # without that box the same picture is a miss
  trk2, pic2 = case([one_track(1, 3.0, 2.0, t_clear=90.0)], [])
  trk2, w2 = both(trk2, pic2)
  assert trk2.tracks[0].l < l0 and not w2.body


def test_a_partly_hidden_box_may_move_a_track_seen_clear_just_now():
  trk, pic = case([one_track(1, 3.0, 2.0)], [exact_box(3.0, 2.0, own=T.PARTIAL)])
  trk, w = both(trk, pic)
  assert [k.id for k, _ in w.pairs] == [1] and trk.tracks[0].t_body == pic.t and trk.tracks[0].t_clear == 99.95


# ---------------------------------------------------------------- empty sides, counts, both cameras, gaps
@pytest.mark.parametrize(("n_tracks", "n_boxes"), [(0, 0), (0, 5), (5, 0), (2, 7), (7, 2)])
def test_more_boxes_than_tracks_and_the_reverse(n_tracks, n_boxes):
  tracks = [one_track(i + 1, -8.0 + 6.0 * i, 4.0) for i in range(n_tracks)]
  boxes = [exact_box(-8.0 + 6.0 * i, 4.0, 0.9 - 0.05 * i) for i in range(n_boxes)]
  trk, w = both(*case(tracks, boxes))
  assert len(w.pairs) == min(n_tracks, len(w.boxes))


def test_one_vehicle_seen_by_both_cameras():
  trk, pic = case([one_track(1, 3.0, 5.0)], [exact_box(3.0, 5.0)])
  nat = WS.NativeWorld(ZCFG)
  t = pic.t
  for i in range(30):
    view = "front" if i % 2 == 0 else "rear"
    cam, origin = ("left", view), (2.5 if view == "front" else 2.0, 1.0)
    box = rand_box(np.random.default_rng([i, 9]), 3.0, 5.0, 0.0, origin, 0, score=0.8, own=0)
    gap = 1.2 if i == 15 else 0.025                     # a gap: the other camera takes over after more than cam_change_s
    t += gap
    run_mine(trk, nat, Picture(t, cam, origin, (0.0, 0.0, 0.0), 10.0, [box], flat_view(cam), placer=placer), step=i)
  assert trk.tracks[0].hits > 25 and len(trk.tracks[0].last_cam_t) == 2


# ---------------------------------------------------------------- the time guard
def guard_state(**kw):
  trk = reference(ZCFG)
  trk.tracks = [one_track(1, 3.0, 5.0)]
  trk.next_id = 2
  trk.t = 100.0
  for n, v in kw.items():
    setattr(trk, n, v)
  return trk


TIMES = [math.nan, math.inf, -math.inf, 0.0, 97.0, 99.4, 99.84999, 99.85, 99.850001, 99.9, 100.0, 100.1, 101.9999, 102.0, 102.0001, 103.0,
         104.0, 105.0, 105.00001, 150.0]
MARKS = [dict(), dict(_ahead=103.0), dict(_ahead=101.0), dict(_back=97.0), dict(_back=99.4), dict(_back=98.0), dict(t=None),
         dict(_ahead=103.0, _back=99.0)]


@pytest.mark.parametrize("mark", MARKS)
@pytest.mark.parametrize("now", [None, math.nan, 100.0, 103.0, 200.0])
def test_time_guard_every_branch(mark, now):
  nat = WS.NativeWorld(ZCFG)
  for t in TIMES:
    trk = guard_state(**mark)
    nat.set(WS.state_of(trk))
    nat.picture(Picture(t, ("left", "front"), (2.5, 1.0), (0.0, 0.0, 0.0), 0.0), now, None)
    got = nat.stage("time_guard")
    want = trk._time_guard(t, now)
    d = WS.differences(WS.state_of(trk), nat.get(), TOL)
    assert got == int(want) and not d, (t, now, mark, want, got, d)


def test_time_guard_restarts_only_on_a_real_jump():
  trk = guard_state()
  nat = WS.NativeWorld(ZCFG)
  seq = [100.1, 130.0, 100.2, 130.0, 131.0, 131.1, 90.0, 90.1, 90.3, 90.7, 90.8]
  answers = []
  for t in seq:
    nat.set(WS.state_of(trk))
    nat.picture(Picture(t, ("left", "front"), (2.5, 1.0), (0.0, 0.0, 0.0), 0.0))
    got = nat.stage("time_guard")
    want = trk._time_guard(t, None)
    assert got == int(want) and not WS.differences(WS.state_of(trk), nat.get(), TOL), t
    answers.append(want)
    if want:
      trk.t = t
  assert answers == [True, False, True, False, True, True, False, False, False, True, True]


# ---------------------------------------------------------------- the pose and the standing clock
@pytest.mark.parametrize("speed", [0.0, 0.4999, 0.5, -0.5, -0.4, 12.0, math.nan])
@pytest.mark.parametrize("since", [None, 95.0])
def test_begin_keeps_the_standing_clock(speed, since):
  for t in (99.9, 100.0, 100.05, 101.0):
    trk = guard_state(still_since=since, pose=(1.0, 2.0, 0.3), speed=3.0)
    pic = Picture(t, ("left", "rear"), (2.0, 1.0), (4.0, 5.0, 0.7), speed)
    run_mine(trk, WS.NativeWorld(ZCFG), pic, stages=("begin",))


def test_reason_of_a_side_without_a_pod_is_not_kept():
  trk = guard_state()
  nat = WS.NativeWorld(ZCFG)
  nat.set(WS.state_of(trk))
  nat.picture(Picture(100.1, ("left", "front"), (2.5, 1.0), (0.0, 0.0, 0.0), 0.0), None, {"left": "link", "right": "off"})
  nat.stage("begin")
  got = nat.get()["sides"]
  assert got[0]["reason"] == WS.reason_code("link") and got[1]["reason"] == 0


# ---------------------------------------------------------------- where the reference would raise
def break_covariance(trk, which):
  """a negative variance along the line of sight: the innovation's determinant is below zero."""
  k = trk.tracks[0]
  u = k.pos() - (2.5, 1.0)
  u = u / math.hypot(*u)
  v = np.array([-u[1], u[0]])
  getattr(k, which)[:2, :2] = -50.0 * np.outer(u, u) + 0.3 * np.outer(v, v)


def native_stage_on(trk, pic, stage):
  """reference stages up to `stage` (not included), then the native `stage` on that state -> (its return, the reference's Work)."""
  w = WS.new_work()
  for name in WS.FRAME_ORDER[:WS.FRAME_ORDER.index(stage)]:
    WS.py_stage(trk, name, pic, w)
  nat = WS.NativeWorld(ZCFG, trk.cfg, trk.sides)
  nat.set(WS.state_of(trk))
  nat.picture(pic)
  if stage != "begin":
    nat.set_work(WS.work_state(w))
  return nat.stage(stage), w


def raises_in(trk, pic, stage, error):
  got, w = native_stage_on(trk, pic, stage)
  with pytest.raises(error):
    WS.py_stage(trk, stage, pic, w)
  assert got == 2, got


@pytest.mark.parametrize("which", ["PS", "PM"])
def test_a_determinant_that_is_not_positive_fails_pairing(which):
  trk, pic = case([one_track(1, 6.0, 4.0)], [exact_box(6.0, 4.0)])
  break_covariance(trk, which)
  trk.t = pic.t                                         # no prediction in between
  raises_in(trk, pic, "pair", ValueError)


@pytest.mark.parametrize("which", ["PS", "PM"])
def test_a_determinant_that_is_not_positive_fails_the_update(which):
  trk, pic = case([one_track(1, 6.0, 4.0)], [exact_box(6.0, 4.0)])
  trk.t = pic.t
  w = WS.new_work()
  for name in ("begin", "boxes", "slow", "pair"):
    WS.py_stage(trk, name, pic, w)
  break_covariance(trk, which)
  nat = WS.NativeWorld(ZCFG)
  nat.set(WS.state_of(trk))
  nat.picture(pic)
  nat.set_work(WS.work_state(w))
  got = nat.stage("update")
  with pytest.raises(ValueError):
    WS.py_stage(trk, "update", pic, w)
  assert got == 2


@pytest.mark.parametrize(("p_stand", "error"), [(1.0, ZeroDivisionError), (0.0, ValueError), (1.5, ValueError)])
def test_a_mode_probability_outside_its_range_fails_the_update(p_stand, error):
  trk, pic = case([one_track(1, 6.0, 4.0)], [exact_box(6.0, 4.0)])
  trk.t = pic.t
  w = WS.new_work()
  for name in ("begin", "boxes", "slow", "pair"):
    WS.py_stage(trk, name, pic, w)
  assert w.pairs
  trk.tracks[0].p_stand = p_stand
  nat = WS.NativeWorld(ZCFG)
  nat.set(WS.state_of(trk))
  nat.picture(pic)
  nat.set_work(WS.work_state(w))
  got = nat.stage("update")
  with pytest.raises(error):
    WS.py_stage(trk, "update", pic, w)
  assert got == 2


def test_a_miss_certain_of_detection_fails():
  cfg = WorldConfig(miss_max=1.0)
  trk, pic = case([one_track(1, 6.0, 4.0, rate=1.0)], [], cfg=cfg)
  raises_in(trk, pic, "miss", ValueError)


def test_an_infinite_heading_of_ours_fails():
  trk, pic = case([], [])
  pic.pose = (0.0, 0.0, math.inf)
  raises_in(trk, pic, "begin", ValueError)


def test_a_range_beyond_a_float_fails():
  b = exact_box(6.0, 4.0)
  b.lr = 1000.0
  trk, pic = case([], [b])
  raises_in(trk, pic, "boxes", OverflowError)


# ---------------------------------------------------------------- the order of a whole picture
def frame_against_stages(state, pic, whole, parts, where):
  """native frame() = the native stages one after the other (the other half's included, whatever they do).  -> the picture was late."""
  whole.set_flat(state)
  whole.picture(pic)
  accepted = whole.stage("frame")
  parts.set_flat(state)
  parts.picture(pic)
  ok = parts.stage("time_guard")
  assert (accepted == 2) or accepted == ok, where
  lag = 0.0
  if ok:
    parts.stage("begin")
    lag = parts.work()["lag"]
    for s in WS.FRAME_ORDER[1:]:
      if not (lag and s in WS.NOT_ON_LATE):
        parts.stage(s)
  assert close(parts.get_flat(), whole.get_flat()), (where, WS.differences(parts.get(), whole.get(), TOL)[:5])
  return lag > 0


def test_frame_is_the_stages_in_order():
  """on every picture of two scenes, and on made-up states where each stage changes what the next one decides."""
  for name in ("clock", "on_body"):
    head, _ = S.scene(name)
    items, lenses = S.pictures(S.scene(name))
    sides = tuple(head["calibration"])
    trk = reference(S.zone_of(head), None, sides)
    whole, parts = (native_for(S.zone_of(head), sides, lenses) for _ in range(2))
    late = 0
    for n, item in enumerate(items):
      if item[0] != "picture":
        continue
      late += frame_against_stages(WS.flat(WS.state_of(trk)), item[1], whole, parts, (name, n))
      trk.frame(item[1])
    assert late > 0 or name != "clock"
  pairs = {s: [WS.NativeWorld(ZCFG, None, s) for _ in range(2)] for s in (("left",), ("left", "right"))}
  for seed in range(3000):
    trk, pic = rand_case(seed)
    frame_against_stages(WS.flat(WS.state_of(trk)), pic, *pairs[trk.sides], seed)


def whole_pictures(stream):
  """needs both halves of the tracker: native frame() against the reference's frame(), each picture from the reference's state."""
  if not life_is_native():
    pytest.skip("world_life.cpp is not written yet")
  head, cycles = stream
  items, lenses = S.pictures((head, list(cycles)))
  sides = tuple(head["calibration"])
  zone = S.zone_of(head)
  trk = WorldTracker(zone, None, sides)
  nat = native_for(zone, sides, lenses)
  for n, item in enumerate(items):
    if item[0] != "picture":
      getattr(trk, item[0])(*item[1:])
      if item[0] == "set_zone":
        nat = native_for(item[1], sides, lenses)
      continue
    nat.set_flat(WS.flat(WS.state_of(trk)))
    nat.picture(item[1])
    got = nat.stage("frame")
    assert got == int(trk.frame(item[1])), n
    want = WS.state_of(trk)
    if not close(WS.flat(want), nat.get_flat()):
      d = WS.differences(want, nat.get(), TOL)
      assert not d, (n, d[:5])


@pytest.mark.parametrize("name", list(S.SCENES))
def test_whole_pictures_equal_the_reference(name):
  whole_pictures(S.scene(name))


@pytest.mark.parametrize(("seed", "sides"), [(3, ("left",)), (4, ("left", "right"))])
def test_whole_pictures_equal_the_reference_on_long_mixed_traffic(seed, sides):
  whole_pictures(S.traffic(seed, 150, sides=sides))
