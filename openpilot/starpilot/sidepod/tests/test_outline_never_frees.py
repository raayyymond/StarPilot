"""A missing, old or refused own-car outline (outline id 0) and the zones: what is proven, and where it is not so.

A learned outline only removes lane and road-edge points that lie on our own car (bodylearn.cut.LineCut).  With id 0 nothing is removed, so our
own sill can reach a tracker as a lane line or a road edge beside us.  Wanted: no zone reads `free` because of such a line, or because of a cut
that removes it, where the same scene without any line does not read `free`.

  zone in use          track/zone.py takes no lane or edge input itself, but the cars it is given are changed by lane lines first:
                       `LaneConfig.c1` (on by default; track/pod_tracker.py) turns the heading of a car beside us towards the nearest known lane
                       line when the two differ by less than 10 degrees, and the zone is decided on the turned rectangle.
                       PROVEN here: a line PARALLEL to our car, 0.05 m inside to 0.6 m outside our side, with cars in the MIDDLE of the zone.
                       NOT SO: a sill read as a lane line slanted by 4 or 6 degrees makes the zone `free` with a car inside it (strict expected
                       failure below, both cores).  Road edges changed no track.  Only the cycle path is run, not the per-frame path.
  newer zone           track/world/zone.py (development only): an edge removes places from the question unless `free_all_cells`, which is the
                       default; with `no_lane` on, an edge that is not known is not "no edge".  Python and C++.  One strict expected failure.

Nothing in the product applies `LineCut` yet: these tests apply it themselves.  The slice that first does must keep them true for what it feeds
the trackers.

Everything is made here from round numbers; nothing comes from a car or a recording.
"""
from dataclasses import replace
import math

import numpy as np
import pytest

from openpilot.starpilot.sidepod.bodylearn.cut import LineCut
from openpilot.starpilot.sidepod.tests import bodylearn_scene as BS
from openpilot.starpilot.sidepod.tests import test_track_scene as S
from openpilot.starpilot.sidepod.tests import test_world_native_zone as WZ
from openpilot.starpilot.sidepod.track import PodTracker, TrackerConfig
from openpilot.starpilot.sidepod.track import native as N
from openpilot.starpilot.sidepod.track.native import world as NW
from openpilot.starpilot.sidepod.track.types import LaneLine
from openpilot.starpilot.sidepod.track.world.config import WorldConfig
from openpilot.starpilot.sidepod.track.world.edge import NearEdge
from openpilot.starpilot.sidepod.track.world.rules import ZoneRules
from openpilot.starpilot.sidepod.track.world.tracker import WorldTracker
from openpilot.starpilot.sidepod.track.zone import ZoneConfig

HW = 0.9                                              # half width of the made-up car
ZONE = ZoneConfig(ego_front=4.0, ego_rear=-1.0, ego_half_width=HW)
CALIBS = {n: replace(S.make_calib(n), group=int(n[0] == "R")) for n in S.CAM_NAMES}      # one group per pod
ROLE = {"L0": ("front", "left"), "L1": ("rear", "left"), "R0": ("front", "right"), "R1": ("rear", "right")}
OUTLINES = ("none", "right", "everything", "refused")   # none: id 0 (missing, old or refused by podcalibd); refused: LineCut refuses
RPY = (0.5, 0.5, 0.5)
N_CYCLES = 80
LINE, ROAD_EDGE = 0, 1


@pytest.fixture(scope="module")
def outline():
  """per camera: (lens and mounting of the cut, the right columns, columns that call everything body)."""
  out = {}
  for name, (role, side) in ROLE.items():
    scene = BS.Scene(role, side)
    everything = np.full(scene.h, 0 if (role == "front") == (side == "left") else 479)
    out[name] = scene.model, scene.true_columns(), everything
  return out


def own_body_points(name, off, model):
  """a line along our car, `off` m outward of its side, on the road: (sensor pixels of the cut's lens, pixels of the tracker's camera)."""
  side = 1.0 if ROLE[name][1] == "left" else -1.0
  cal = CALIBS[name]
  R, t = cal.T_cam_to_vehicle[:, :3], cal.T_cam_to_vehicle[:, 3]
  Rm, pm = np.asarray(model.rotation(), float), np.asarray(model.position, float)
  sensor, pinhole = [], []
  for x in np.arange(-6.0, 8.0, 0.1):
    p = np.array([x, side * (HW + off), 0.0])
    q = R.T @ (p - t)
    ray = Rm.T @ (p - pm)
    if q[2] <= 0.3 or ray[2] <= 0.0:
      continue
    u, v = (cal.K @ (q / q[2]))[:2]
    su, sv = model.ray_to_pixel(ray / np.linalg.norm(ray))
    if 0 <= u < cal.width and 0 <= v < cal.height and 0 <= su < model.width and 0 <= sv < model.height:
      sensor.append((su, sv))
      pinhole.append((u, v))
  return np.array(sensor, float).reshape(-1, 2), np.array(pinhole, float).reshape(-1, 2)


def lines_after_cut(outline, off, kind, which):
  """-> (camera -> the lines that reach the tracker, how many points the outline removed)."""
  lines, removed = {}, 0
  for name, (model, right, everything) in outline.items():
    sensor, pinhole = own_body_points(name, off, model)
    if which == "none":
      pieces = [np.arange(len(pinhole))]
    else:
      cut = LineCut(right if which == "right" else everything, model, ROLE[name][1], HW, BS.ENDS, RPY)
      got = cut.cut(sensor[:, 0], sensor[:, 1], (0.5, 1.5, 1.5) if which == "refused" else RPY)
      assert got.refused == (which == "refused")
      pieces = got.pieces
    removed += len(pinhole) - sum(len(i) for i in pieces)
    lines[name] = [LaneLine(kind, 0.9, pinhole[i]) for i in pieces if len(i) > 5]
  return lines, removed


def drive(core, lines, monkeypatch, cars=None, cycles=N_CYCLES):
  """a car passes on each side of us (or `cars`); `lines` go into every picture.  -> per cycle (left state, right state), per cycle the two
  lane_occupied, and the last output."""
  real = S.render

  def render(*a):
    frames = real(*a)
    for f in frames:
      f.lanes = [LaneLine(ln.kind, ln.score, ln.pts.copy()) for ln in lines.get(f.cam, [])]
    return frames

  def make(cfg, calibs):
    return PodTracker(cfg, calibs) if core == "python" else N.NativePodTracker(cfg, calibs)

  monkeypatch.setattr(S, "render", render)
  cfg = TrackerConfig()
  cfg.zone = ZONE
  cars = cars or [S.Car(0.0, 3.2, -3.0, 14.0), S.Car(0.0, -3.2, 3.0, -14.0)]
  outs = S.Drive(make, CALIBS, cars=cars, config=cfg).run(cycles)
  monkeypatch.setattr(S, "render", real)
  return ([(o.zones["left"].state, o.zones["right"].state) for o in outs],
          [(o.zones["left"].lane_occupied, o.zones["right"].lane_occupied) for o in outs], outs[-1])


def frees_where_not_free(got, base):
  return [(i, side) for i, (g, b) in enumerate(zip(got, base, strict=True)) for side in (0, 1) if g[side] == "free" and b[side] != "free"]


# ---------------------------------------------------------------- the zone in use
@pytest.mark.parametrize("core", ["python", "native"])
def test_a_parallel_own_body_line_and_its_cut_do_not_free_the_zone_in_use(core, outline, monkeypatch):
  base, base_lane, _ = drive(core, {}, monkeypatch)                                 # no line at all = every line cut
  for side in (0, 1):
    assert {"free", "occupied"} <= {s[side] for s in base}                          # not vacuous: the scene has both
  seen = {}
  for off in (-0.05, 0.3, 0.6):                                                     # -0.05: just inside our side, where the cut may remove
    for kind in (LINE, ROAD_EDGE):
      for which in OUTLINES:
        lines, removed = lines_after_cut(outline, off, kind, which)
        assert (removed > 0) == (off < 0 and which in ("right", "everything")), (off, which, removed)
        key = (off, kind, tuple(len(ln.pts) for name in sorted(lines) for ln in lines[name]))
        if key not in seen:
          assert all(lines[name] for name in lines) or which != "none", (off, lines)
          seen[key] = drive(core, lines, monkeypatch)
          if which == "none" and off > 0:                                           # the line did reach the tracker: it is in its lane state
            taken = {b.key: np.asarray(b.y)[np.asarray(b.known)] for b in [*seen[key][2].lanes, *seen[key][2].edges]}
            for name, y in zip(("EL", "ER") if kind == ROAD_EDGE else ("L1", "R1"), (HW + off, -HW - off), strict=True):
              assert len(taken[name]) and np.allclose(taken[name], y, atol=0.05), (off, name, taken[name])
        states, lane_occupied, _ = seen[key]
        assert frees_where_not_free(states, base) == [], (off, kind, which)
        assert not [(i, s) for i, (g, b) in enumerate(zip(lane_occupied, base_lane, strict=True)) for s in (0, 1) if b[s] and not g[s]], \
          (off, kind, which)                                                        # the lane answer (published by nobody today) too


# a sill that is read as a slanted lane line.  The cars drive with their near side 0.25 m inside the outer edge of the zone.
SIDE_CARS = (S.Car(0.0, 4.6, 2.0, -12.0), S.Car(0.0, -4.6, -2.0, 12.0))
SLANTED_CYCLES = 80


def slanted_sill(degrees):
  """-> camera -> one lane line 0.5 m outside our side at the rear axle, turned by `degrees` against our car."""
  out = {}
  for name in ROLE:
    cal, side = CALIBS[name], 1.0 if ROLE[name][1] == "left" else -1.0
    R, t, pts = cal.T_cam_to_vehicle[:, :3], cal.T_cam_to_vehicle[:, 3], []
    for x in np.arange(-6.0, 8.0, 0.1):
      q = R.T @ (np.array([x, side * (HW + 0.5 + x * math.tan(math.radians(degrees))), 0.0]) - t)
      if q[2] > 0.3:
        u, v = (cal.K @ (q / q[2]))[:2]
        if 0 <= u < cal.width and 0 <= v < cal.height:
          pts.append((u, v))
    out[name] = [LaneLine(LINE, 0.9, np.array(pts))] if len(pts) > 5 else []
  return out


def truly_inside(cycle, side):
  """the made-up car of `side` (0 left, 1 right) reaches at least 0.2 m into the zone."""
  car = SIDE_CARS[side]
  x, (y0, y1) = car.rel_x((cycle + 1) * S.DT), ZONE.bsz(1)[2]
  along = min(x + car.length / 2, ZONE.ego_front) - max(x - car.length / 2, ZONE.bsz(1)[0])
  across = min(abs(car.y) + car.width / 2, y1) - max(abs(car.y) - car.width / 2, y0)
  return along >= 0.2 and across >= 0.2


@pytest.mark.parametrize("core", ["python", "native"])
def test_the_cars_of_the_slanted_case_are_seen_in_the_zone_without_any_line(core, monkeypatch):
  states, _, _ = drive(core, {}, monkeypatch, cars=list(SIDE_CARS), cycles=SLANTED_CYCLES)
  for side in (0, 1):
    assert "occupied" in {s[side] for i, s in enumerate(states) if truly_inside(i, side)}
  for degrees in (4.0, 6.0):                                                        # and the slanted line does reach the lane state
    last = drive(core, slanted_sill(degrees), monkeypatch, cars=list(SIDE_CARS), cycles=SLANTED_CYCLES)[2]
    taken = {b.key: np.asarray(b.y)[np.asarray(b.known)] for b in last.lanes}
    assert all(len(taken[k]) > 1 and np.ptp(taken[k]) > 0.1 for k in ("L1", "R1")), (degrees, taken)


# FOUND by the review of slice C0, not fixed here, and older than it: `LaneConfig.c1` turns the heading of a car beside us towards a lane line, and
# a wrongly slanted one (our sill, or any other) moves its rectangle out of the zone.  Not known: whether a real sill is ever read that slanted.
# The product fix concerns the tracker in use and is decided separately; it belongs before `LineCut` is applied.
@pytest.mark.xfail(strict=True, raises=AssertionError, reason="the zone in use reads `free` with a car inside it: c1 turns it by a slanted sill line")
@pytest.mark.parametrize("degrees", [4.0, 6.0])
@pytest.mark.parametrize("core", ["python", "native"])
def test_a_slanted_own_body_line_does_not_free_the_zone_in_use(core, degrees, monkeypatch):
  base, _, _ = drive(core, {}, monkeypatch, cars=list(SIDE_CARS), cycles=SLANTED_CYCLES)
  got, _, _ = drive(core, slanted_sill(degrees), monkeypatch, cars=list(SIDE_CARS), cycles=SLANTED_CYCLES)
  assert [(i, side) for i, side in frees_where_not_free(got, base) if truly_inside(i, side)] == []


# ---------------------------------------------------------------- the newer zone (development only)
def own_body_edge(off, source="slot"):
  return NearEdge(True, off, 0.02, *BS.ENDS, 0.0, source=source)          # known along our body only


def see_only_ahead_and_behind(z, t):
  """rays to the places that are not beside our body only: those within the stretch of an edge along our car are not looked at."""
  origin = np.array([1.0, z.py.side * HW])
  far = [c for c in z.py.cells if not BS.ENDS[0] - 0.5 <= c[0] <= BS.ENDS[1] + 0.5]
  assert far and len(far) < len(z.py.cells)
  z.view(t, origin=tuple(origin), az=[math.atan2(*(c - origin)[::-1]) for c in far], rng=[math.dist(c, origin) + 2.0 for c in far])      # farther than the place by more than cell_behind


def zone_states(side, rules, cfg, edge, view, cycles=20):
  z = WZ.Pair(side, cfg=cfg, zone=ZONE, rules=rules)                                 # every step compares Python and C++
  out = []
  for k in range(cycles):
    view(z, 0.1 * k)
    out.append(z.step(0.1 * k, edge=edge).state)
  return out


def see_all(z, t):
  z.see_all(t)


@pytest.mark.parametrize("side", [1, -1])
@pytest.mark.parametrize("off", [0.3, 0.6])
def test_our_own_body_taken_for_a_road_edge_does_not_free_the_newer_zone(side, off):
  base = zone_states(side, ZoneRules(), WorldConfig(), None, see_only_ahead_and_behind)       # every line cut
  assert "free" not in base                                                          # the places beside us are not seen
  for source in ("slot", "map"):
    got = zone_states(side, ZoneRules(), WorldConfig(), own_body_edge(off, source), see_only_ahead_and_behind)
    assert "free" not in got, (off, source, got)
  assert zone_states(side, ZoneRules(), WorldConfig(), None, see_all)[-1] == "free"  # not vacuous: the same zone can read free


def test_the_scene_above_is_the_one_the_setting_protects():
  """with `free_all_cells` off and nothing else changed, our own sill frees a zone whose places beside us were never looked at."""
  off_rule = ZoneRules(free_all_cells=False)
  for off in (0.3, 0.6):
    assert zone_states(1, off_rule, WorldConfig(), own_body_edge(off), see_only_ahead_and_behind)[-1] == "free"


def test_free_all_cells_is_on_by_default():
  """one of the two defaults a release depends on (the other: `no_lane` off).  The release check `locked_switches` takes module-level constants and
  parameter defaults only, not a field of ZoneRules, so this test is what keeps it on."""
  assert NW.NativeWorldPipe().rules.free_all_cells                                   # the pipe the product builds when no rules are given
  assert ZoneRules().free_all_cells and ZoneRules.recommended().free_all_cells
  assert WorldTracker(ZONE, sides=("left", "right")).zones["left"].rules.free_all_cells
  lib = NW.load()                                                                    # the C++ has its own default list
  names = [lib.pw_rules_name(i).decode() for i in range(lib.pw_rules_count())]
  assert lib.pw_rules_default(names.index("free_all_cells")) == 1.0


@pytest.mark.parametrize("side", [1, -1])
def test_with_no_lane_on_a_cut_or_missing_edge_is_not_no_edge(side):
  cfg = WorldConfig(no_lane=True)
  for edge in (None, NearEdge()):                                                    # no line ever; a line cut away
    assert "free" not in zone_states(side, ZoneRules(), cfg, edge, see_all), edge
  assert zone_states(side, ZoneRules(), cfg, own_body_edge(6.0), see_all)[-1] == "free"      # not vacuous: a far edge that is known


def test_no_lane_is_off_by_default():
  """the switch under which the case below exists.  The release check `locked_switches` takes module-level constants and parameter defaults only,
  not a field of WorldConfig, so this test is what keeps it off."""
  assert WorldConfig().no_lane is False
  assert WorldTracker(ZONE, sides=("left",)).cfg.no_lane is False
  assert NW.NativeWorldPipe().cfg.no_lane is False
  lib = NW.load()
  names = [lib.pw_config_name(i).decode() for i in range(lib.pw_config_count())]
  assert lib.pw_config_default(names.index("no_lane")) == 0.0                         # the C++ has its own default list


# FOUND by slice C0, not fixed here.  The condition: the newer zone (track/world, development only) with `no_lane` on, and our own sill taken for a
# road edge.  The edge counts as known, so the zone reads `free` where the same scene without any line stays unknown, until `noLane` has been steady
# for 1 s.  It comes back: every time the edge is lost for more than 0.15 s the 1 s starts again.  And it is not limited to 1 s: a very uncertain edge
# (0.3 m away, standard deviation 0.9 m), or one from the line map (tests only; the product feeds the slot edge), never raises `noLane`.
# Not reachable with the defaults in any build: it needs the development-only tracker variable AND `no_lane` on, which only a code change sets.
# No vehicle is hidden in this scene: every place was seen empty, and with `no_lane` off it reads `free` anyway.  The fix belongs to the slice that
# first applies `LineCut`, or to whoever switches `no_lane` on.
# (That the scene without any line is never `free` is asserted by test_with_no_lane_on_a_cut_or_missing_edge_is_not_no_edge.)
@pytest.mark.xfail(strict=True, raises=AssertionError,
                   reason="FOUND by slice C0, not fixed: with no_lane on (off by default), our own sill taken for a road edge counts as a known edge")
@pytest.mark.parametrize("side", [1, -1])
def test_with_no_lane_on_our_own_sill_does_not_free_what_no_line_leaves_unknown(side):
  cfg = WorldConfig(no_lane=True)
  assert "free" not in zone_states(side, ZoneRules(), cfg, own_body_edge(0.3), see_all)
