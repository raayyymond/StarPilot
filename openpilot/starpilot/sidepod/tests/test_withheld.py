"""Boxes the own-car filter withholds that reach into the zone speak against `free` (ownmask.evidence_against_free, podtrackd).  Invented scenes."""
import dataclasses
import functools

import numpy as np
import pytest

from openpilot.starpilot.sidepod import ownmask as OM, podtrackd
from openpilot.starpilot.sidepod.tests import test_podtrackd_util as U
from openpilot.starpilot.sidepod.track.world import wiring
from openpilot.starpilot.sidepod.tests.test_ownmask import CAR, LENS_Y, PERSON, W, box, own, pixel, side_daemon

SIDES = ["left", "right"]
CORES = ["python", "native"]
HALF = 0.86                      # half width of the car of `side_daemon` (checked below)


def scene_box(side, x, y, length, width, cam=1):
  return box(own(cam, side), x, y, length=length, width=width, sign=1.0 if side == "left" else -1.0)


def square(points, pad):
  us, vs = [p[0] for p in points], [p[1] for p in points]
  u0, u1, v0, v1 = min(us) - pad, max(us) + pad, min(vs) - pad, max(vs) + pad
  return [[u0, v0], [u1, v0], [u1, v1], [u0, v1]]


def outline(side, polygons, handle=None):
  o = {"side": side, "view": "rear", "width": 1920, "height": 1080, "polygons": [[[float(u), float(v)] for u, v in p] for p in polygons]}
  if handle is not None:
    o["handle"] = handle
  return OM.parse_outlines({"version": 1, "outlines": [o]})


def motorcycle(side):
  """a motorcycle the detector calls "car", 0.2 m beside us."""
  return scene_box(side, 0.5, HALF + 0.2 + 0.4, 2.1, 0.8)


def elsewhere(side):
  """an outline that has nothing to do with the scene (a patch in a picture corner)."""
  return outline(side, [square([(20 if side == "left" else W - 21, 20)], 10)])


def partly_covered(side):
  """a car beside us whose box centre lies on our body: (boxes, outline)."""
  kx, ky = scene_box(side, 0.5, HALF + 0.4 + 0.9, 4.5, 1.8)
  return (kx, ky), outline(side, [square([(kx[4], ky[4])], 30)])


def run(side, dets, outlines=None, core="python", per_frame=False, secs=3.0, tracker=None, **kw):
  """the whole daemon, the rear camera sees dets(t) = [(kx, ky), ...]. -> ([(t, state, reason) published per tick], daemon)"""
  if core == "native":
    pytest.importorskip("openpilot.starpilot.sidepod.track.native")
  d, clk = side_daemon(side, body_outlines=outlines, per_frame=per_frame,
                       core_factory=lambda cfg, cal, w=None: podtrackd.make_core(cfg, cal, core), **kw)
  if tracker is not None:      # the switch of track/world/wiring.py
    d.set_tracker_mode(tracker)
  seen = []

  def frame(c, mid):
    if c[1] != 1:
      return []
    return [("car", 0.9, kx, ky, [1.0] * 5) for kx, ky in dets((mid - U.T0) * 1e-9)]

  def tick(t):
    clk[0] = t
    z = getattr(d.build(t).podTracks, side)
    seen.append(((t - U.T0) * 1e-9, str(z.state), str(z.reason)))

  U.feed_stream(d, U.T0, U.T0 + int(secs * 1e9), cameras=((side, 0), (side, 1)), dets=frame, on_tick=tick,
                link_pods=[{"serial": "LSER"}, {"serial": "ZZZ"}] if side == "left" else [{"serial": "ZZZ"}, {"serial": "LSER"}])
  assert d.zone_wanted.ego_half_width == pytest.approx(HALF)
  if core == "native":
    assert d.core_name == "native"
  return seen, d


def after(seen, t0=1.5, t1=1e9):
  return {(s, r) for t, s, r in seen if t0 <= t < t1}


def ignored(d):
  return sum(d.counters.own_car_ignored)


@pytest.mark.parametrize("side", SIDES)
@pytest.mark.parametrize("core", CORES)
def test_empty_road_is_free(side, core):
  seen, _ = run(side, lambda t: [], elsewhere(side), core)
  assert after(seen) == {("free", "none")}


@pytest.mark.parametrize("side", SIDES)
@pytest.mark.parametrize("core", CORES)
def test_a_withheld_motorcycle_is_never_free(side, core, monkeypatch):
  """with this margin every box of it is withheld: the block is what keeps the side from `free`."""
  monkeypatch.setattr(OM, "Footprint", functools.partial(OM.Footprint, margin_side=0.67))
  moto = motorcycle(side)
  seen, d = run(side, lambda t: [moto], elsewhere(side), core)
  assert ignored(d) > 20 and after(seen) == {("unknown", "occluded")}


@pytest.mark.parametrize("side", SIDES)
@pytest.mark.parametrize("core", CORES)
@pytest.mark.parametrize("per_frame", [False, True])
def test_vehicle_partly_covered_from_its_first_picture_is_not_free(side, core, per_frame):
  car, outl = partly_covered(side)
  seen, d = run(side, lambda t: [car], outl, core, per_frame=per_frame)
  assert ignored(d) > 20 and not any(s == "free" for _, s, _ in seen)
  assert after(seen) == {("unknown", "occluded")}


@pytest.mark.parametrize("side", SIDES)
def test_the_new_trackers_free_is_stopped_too(side, monkeypatch):
  """tracker switch 'new': its zones replace the core's before the message is built, and the block is applied to that message.  Here the new
  tracker's answer is forced to 'free' on every cycle it takes part in."""
  car, outl = partly_covered(side)
  convert, cycles = wiring.Wiring._convert, []

  def free(self, *a):
    out = convert(self, *a)
    cycles.append(1)
    return dataclasses.replace(out, zones={s: dataclasses.replace(z, state="free", unknown_reason=None) for s, z in out.zones.items()})

  monkeypatch.setattr(wiring.Wiring, "_convert", free)
  # the new tracker runs only with an outline for every camera of the side: the front camera's is a patch away from the scene
  away = square([(20 if side == "left" else W - 21, 20)], 10)
  polygons = {"front": away, "rear": square([(car[0][4], car[1][4])], 30)}
  outl = OM.parse_outlines({"version": 1, "outlines": [{"side": side, "view": v, "width": 1920, "height": 1080,
                                                        "polygons": [[[float(a), float(b)] for a, b in p]]} for v, p in polygons.items()]})
  seen, _ = run(side, lambda t: [car], outl, "native", tracker="new")
  assert len(cycles) > 20 and after(seen) == {("unknown", "occluded")}
  off, _ = with_block_off(monkeypatch, lambda: run(side, lambda t: [car], outl, "native", tracker="new"))
  assert after(off) == {("free", "none")}       # not vacuous: it is the block that stops the 'free'


@pytest.mark.parametrize("side", SIDES)
def test_without_the_block_that_vehicle_reads_free(side, monkeypatch):
  """the control: the gap this rule closes."""
  monkeypatch.setattr(podtrackd.PodTrackDaemon, "_withheld_block", lambda self, s: False)
  car, outl = partly_covered(side)
  seen, _ = run(side, lambda t: [car], outl)
  assert after(seen) == {("free", "none")}


@pytest.mark.parametrize("side", SIDES)
@pytest.mark.parametrize("core", CORES)
def test_version_1_rule_a_withheld_box_reaching_into_the_zone(side, core):
  """no outline file: the box is centred 0.2 m outside our side, its near corners on the car side of the body plane."""
  kx, ky = scene_box(side, 0.5, LENS_Y + 0.2, 2.0, 1.2)
  seen, d = run(side, lambda t: [(kx, ky)], None, core)
  assert ignored(d) > 20 and after(seen) == {("unknown", "occluded")}


@pytest.mark.parametrize("side", SIDES)
def test_nothing_is_held_after_the_boxes_stop(side):
  car, outl = partly_covered(side)
  seen, _ = run(side, lambda t: [car] if t < 2.0 else [], outl, secs=4.0)
  assert after(seen, 1.5, 2.0) == {("unknown", "occluded")}
  assert after(seen, 2.0 + OM.WITHHELD_WINDOW_S + 0.15) == {("free", "none")}


def own_body_boxes(side):
  """a body panel wholly on our car, one hanging just over our side but short of the zone, and the door handle: -> (boxes, their outline)."""
  panel = scene_box(side, 0.3, LENS_Y - 0.35, 0.5, 0.4)
  edge = scene_box(side, 0.3, HALF + 0.05, 0.5, 0.5)
  handle = scene_box(side, -1.0, LENS_Y - 0.15, 0.3, 0.1)
  hu, hv = handle[0][4], handle[1][4]
  region = {"box": [hu - 30, hv - 20, hu + 30, hv + 20], "maxWidth": 200, "growPx": 27, "growRadius": 60}
  polygons = [square(list(zip(*b, strict=True)), 8) for b in (panel, edge)]
  return [panel, edge, handle], outline(side, polygons, region)


@pytest.mark.parametrize("side", SIDES)
@pytest.mark.parametrize("core", CORES)
@pytest.mark.parametrize("version", [1, 2])
def test_our_own_body_alone_never_stops_free(side, core, version):
  boxes, outl = own_body_boxes(side)
  if version == 1:
    o = own(1, side)
    boxes = [b for b in boxes if o.ignores(CAR, *b)]
    assert len(boxes) >= 2
  seen, d = run(side, lambda t: boxes, outl if version == 2 else None, core, secs=4.0)
  assert ignored(d) >= 2 * 60 and not d.withheld_ns[side]
  assert after(seen) == {("free", "none")}


@pytest.mark.parametrize("side", SIDES)
def test_which_withheld_boxes_count(side):
  zone = side_daemon(side)[0].snap.zone
  o, sign = own(1, side), 1.0 if side == "left" else -1.0

  def counts(b, reason, cls=CAR, score=0.3):
    return OM.evidence_against_free(o, cls, score, *b, reason, side, zone)

  beside = scene_box(side, 0.5, HALF + 0.2 + 0.4, 2.1, 0.8)
  assert counts(beside, "partial") and counts(beside, "inside") and counts(beside, None)
  assert not counts(beside, "body") and not counts(beside, "handle") and not counts(beside, "")
  assert not counts(beside, "partial", score=0.29) and not counts(beside, "partial", cls=PERSON)
  assert not OM.evidence_against_free(None, CAR, 0.9, *beside, None, side, zone)
  other = "right" if side == "left" else "left"
  assert not OM.evidence_against_free(o, CAR, 0.9, *beside, "partial", other, zone)
  on_us = scene_box(side, 0.5, HALF - 0.1, 2.0, 1.4)          # centred on our car, far corners in the zone
  assert counts(on_us, "partial") and not counts(on_us, "inside")
  short = scene_box(side, 0.5, HALF + 0.1, 2.0, 0.6)          # beside our side, short of the zone's inner edge
  assert not counts(short, "partial") and not counts(short, "inside")
  far = [pixel(o, x, sign * y) for x, y in ((-8, 5.5), (-8, 6.5), (-9, 6.5), (-9, 5.5), (-8.5, 6.0))]
  assert not counts(([float(p[0]) for p in far], [float(p[1]) for p in far]), "partial")


def test_three_boxes_within_half_a_second():
  d, _ = side_daemon("left")
  d.valid_ns = U.T0
  q = d.withheld_ns["left"]
  q.extend([U.T0 - 100 * U.MS] * 2)
  assert not d._withheld_block("left")
  q.append(U.T0 - 501 * U.MS)
  assert not d._withheld_block("left")
  q.append(U.T0 - 499 * U.MS)
  assert d._withheld_block("left") and not d._withheld_block("right")
  d._side_reset("l1")                              # a new mounting: the old places mean nothing
  assert not d._withheld_block("left")


# ---------------------------------------------------------------- the block may only turn `free` into `unknown`
def with_block_off(monkeypatch, f):
  with monkeypatch.context() as m:
    m.setattr(podtrackd.PodTrackDaemon, "_withheld_block", lambda self, s: False)
    return f()


@pytest.mark.parametrize("side", SIDES)
@pytest.mark.parametrize("core", CORES)
def test_occupied_stays_occupied_while_boxes_are_counted(side, core):
  clear = scene_box(side, -1.5, HALF + 1.9, 4.5, 1.8)
  hidden = scene_box(side, 0.5, LENS_Y + 0.2, 2.0, 1.2)      # withheld by the version 1 rule, reaches into the zone
  seen, d = run(side, lambda t: [clear, hidden], None, core, secs=4.0)
  assert ignored(d) > 20 and d._withheld_block(side)
  assert after(seen) == {("occupied", "none")}


def published(side, core, per_frame, scene, outlines):
  """the whole daemon on a made-up scene -> per tick everything podTracks says that the block could reach (not `sinceNs`, not health)."""
  d, clk = side_daemon(side, body_outlines=outlines, per_frame=per_frame,
                       core_factory=lambda cfg, cal, w=None: podtrackd.make_core(cfg, cal, core))
  out = []

  def zone(z):
    return (str(z.state), str(z.reason), float(z.probability), tuple(z.occupyingIds), int(z.verdictTimeNs), bool(z.calibrationMeasured),
            bool(z.rangeCoversZone))

  def tick(t):
    clk[0] = t
    m = d.build(t)
    p = m.podTracks
    other = "right" if side == "left" else "left"
    rest = (bool(m.valid), int(p.validTimeNs), zone(getattr(p, other)), str([x.to_dict() for x in p.tracks]),
            str(p.nearEdgeLeft.to_dict()), str(p.nearEdgeRight.to_dict()))
    out.append((zone(getattr(p, side)), rest, d._withheld_block(side)))

  def frame(c, mid):
    return [("car", score, *scene_box(side, x + v * (mid - U.T0) * 1e-9, y, ln, wd, cam=c[1]), [1.0] * 5)
            for x, v, y, ln, wd, score, t0, t1, cam in scene if cam == c[1] and t0 <= (mid - U.T0) * 1e-9 < t1]

  U.feed_stream(d, U.T0, U.T0 + int(3e9), cameras=((side, 0), (side, 1)), dets=frame, on_tick=tick,
                link_pods=[{"serial": "LSER"}, {"serial": "ZZZ"}] if side == "left" else [{"serial": "ZZZ"}, {"serial": "LSER"}])
  return out


def random_scene(rng):
  """up to 3 road users, each seen by the rear camera: (x, speed, y outward, length, width, score, from, to, camera)."""
  out = []
  for _ in range(rng.integers(1, 4)):
    ln, wd = [(4.5, 1.8), (2.1, 0.8), (2.0, 1.2), (0.6, 0.6)][rng.integers(4)]
    t0 = float(rng.uniform(0.0, 2.0))
    out.append((float(rng.uniform(-3.0, 1.0)), float(rng.choice([0.0, 0.0, 0.8, -0.8])), float(LENS_Y + rng.uniform(-0.4, 1.8)), ln, wd,
                float(rng.uniform(0.2, 0.95)), t0, t0 + float(rng.uniform(0.3, 3.0)), 1))
  return out


def test_the_block_only_turns_free_into_unknown(monkeypatch):
  """random made-up scenes, the rule on against the rule off: every published beat is equal, except free -> unknown / occluded.  The tracker's raw-box
  guard may already hold that `free` back (unknown / unconfirmed): the block may turn that one into occluded too; only beats from `free` are counted."""
  changed = occupied_while_counting = 0
  for seed in range(16):
    rng = np.random.default_rng(seed)
    side, core, per_frame, scene = SIDES[seed % 2], CORES[(seed // 2) % 2], seed % 8 >= 6, random_scene(rng)
    if core == "native":
      pytest.importorskip("openpilot.starpilot.sidepod.track.native")
    on = published(side, core, per_frame, scene, None)
    off = with_block_off(monkeypatch, functools.partial(published, side, core, per_frame, scene, None))
    assert len(on) == len(off)
    for (z, rest, counting), (z0, rest0, _) in zip(on, off, strict=True):
      assert rest == rest0, seed
      if z != z0:
        assert (z0[0] == "free" or z0[:2] == ("unknown", "unconfirmed")) and z[:5] == ("unknown", "occluded", 0.0, (), 0) and z[5:] == z0[5:], (seed, z0, z)
        changed += z0[0] == "free"
      else:
        occupied_while_counting += counting and z[0] == "occupied"
  assert changed > 20 and occupied_while_counting > 20, (changed, occupied_while_counting)      # not vacuous: both cases happen


# ---------------------------------------------------------------- the small ones
def both_free(inject):
  """two pods, empty road; `inject(daemon)` before each message -> {(left state, reason, right state, reason)} from 1.5 s."""
  clk = [U.T0]
  d = podtrackd.PodTrackDaemon(U.prefs(), U.loader, core="python", clock=lambda: clk[0])
  seen = set()

  def tick(t):
    clk[0] = t
    inject(d)
    p = d.build(t).podTracks
    if t - U.T0 >= 1.5e9:
      seen.add((str(p.left.state), str(p.left.reason), str(p.right.state), str(p.right.reason)))

  U.feed_stream(d, U.T0, U.T0 + int(2.5e9), on_tick=tick)
  return seen


def count_on(side):
  def inject(d):
    d.withheld_ns[side].clear()
    d.withheld_ns[side].extend([d.valid_ns] * 3)
  return inject


@pytest.mark.parametrize("side", SIDES)
def test_the_other_side_is_not_touched(side):
  blocked, free = ("unknown", "occluded"), ("free", "none")
  assert both_free(lambda d: None) == {free + free}
  assert both_free(count_on(side)) == {(blocked + free) if side == "left" else (free + blocked)}
  d = side_daemon(side)[0]
  d.applied = dict(d.snap.cams)
  kx, ky = scene_box(side, 0.5, LENS_Y + 0.2, 2.0, 1.2)
  feed_one(d, side, [(kx, ky)], U.T0, U.T0)
  assert len(d.withheld_ns[side]) == 1 and not d.withheld_ns["right" if side == "left" else "left"]


def feed_one(d, side, boxes, mid_ns, arrival_ns):
  """one rear-camera frame through `_measurements`."""
  d.on_link_state(U.link_msg([{"serial": "LSER"}] if side == "left" else [{"serial": "ZZZ"}, {"serial": "LSER"}]), U.T0)
  d.applied = dict(d.snap.cams)
  det = U.det_msg(side, 1, 1, mid_ns, [("car", 0.9, kx, ky, [1.0] * 5) for kx, ky in boxes])
  pf = podtrackd.Pending((int(side == "right"), 1, 1), side, 1, mid_ns, arrival_ns, det=det.podDetections)
  d._measurements(podtrackd.Cycle(0, 0, [pf]))


@pytest.mark.parametrize("side", SIDES)
def test_the_window_runs_in_picture_time(side):
  d = side_daemon(side)[0]
  feed_one(d, side, [scene_box(side, 0.5, LENS_Y + 0.2, 2.0, 1.2)], U.T0, U.T0 + 200 * U.MS)
  assert list(d.withheld_ns[side]) == [U.T0]


def test_the_memory_is_bounded():
  d = side_daemon("left")[0]
  for q in d.withheld_ns.values():
    assert OM.WITHHELD_BOXES <= q.maxlen <= 1024


@pytest.mark.parametrize("side", SIDES)
def test_the_trust_gates_reason_wins(side, monkeypatch):
  """a `free` the trust gate already refused (range, or just after an outage) keeps its reason: the block comes after it."""
  monkeypatch.setattr(podtrackd.PodTrackDaemon, "_trust_gate", lambda self, s, state, *a: "uncalibrated" if state == "free" else None)
  car, outl = partly_covered(side)
  seen, d = run(side, lambda t: [car], outl)
  assert d._withheld_block(side) and after(seen) == {("unknown", "uncalibrated")}


@pytest.mark.parametrize("side", SIDES)
def test_large_vehicles_count_and_the_zones_far_ends(side):
  zone = side_daemon(side)[0].snap.zone
  sign = 1.0 if side == "left" else -1.0
  x0, x1, _ = zone.bsz(1 if side == "left" else -1)
  y1 = zone.ego_half_width + zone.lat_max

  def counts(x, y, cam, cls=CAR, ln=1.0, wd=0.6):
    o = own(cam, side)
    return OM.evidence_against_free(o, cls, 0.9, *box(o, x, y, length=ln, width=wd, sign=sign), "partial", side, zone)

  large = podtrackd.CLASSES["largeVehicle"]
  assert counts(0.0, 2.0, 1, cls=large)
  assert counts(x0 + 0.6, 2.0, 1) and not counts(x0 - 0.6, 2.0, 1)          # the far rear end
  assert counts(x1 - 0.6, 2.0, 0) and not counts(x1 + 0.6, 2.0, 0)          # the front end
  assert counts(0.0, y1 - 0.4, 1) and not counts(0.0, y1 + 0.4, 1)          # the outer edge
