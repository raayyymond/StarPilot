"""Whole runs through the pipes, C++ against the frozen Python reference (port-plan section 9, item 1): every named scene, each also mirrored to the
other pod, long mixed traffic with one and two pods, time gaps and clock restarts.  Zone answers, causes, ids and track numbers must be equal and
every number within 1e-6 (world_compare mode "exact").  PW_PARITY_SECONDS: length of the long drives (default 120 s each).  Owner: package 8."""
import dataclasses
import os

import numpy as np
import pytest

from openpilot.starpilot.sidepod import calibration, ownmask
from openpilot.starpilot.sidepod.tests import world_compare as WC, world_scenes as S, world_state as WS
from openpilot.starpilot.sidepod.track.native.world import NativeWorldPipe
from openpilot.starpilot.sidepod.track.world import wiring
from openpilot.starpilot.sidepod.track.world.adapter import PodFrontEnd
from openpilot.starpilot.sidepod.track.world.zone import SideZone

SECONDS = float(os.environ.get("PW_PARITY_SECONDS", "120"))


@pytest.fixture(autouse=True, params=list(WS.PRESETS))
def preset(request, monkeypatch):
  """every test of this file with every rule off and with the strict set."""
  return WS.use_rules(monkeypatch, request.param)


def check(make, what):
  """make() -> the stream.  It is made once and fed to both trackers (WC.run reads a cycle and never writes into it)."""
  head, cycles = make()
  stream = head, list(cycles)
  rep = WC.compare_stream(lambda: stream, wiring.WorldPipe(rules=WS.RULES), NativeWorldPipe(rules=WS.RULES), mode="exact")
  name = next(n for n, r in WS.PRESETS.items() if r == WS.RULES)
  print(f"PARITY {what} [{name}]: {rep.steps} steps, {rep.answered} answered, {rep.bad_steps} differ, worst {rep.worst:.3g} m, states {sorted(rep.states)}")
  assert rep.ok, str(rep)
  assert rep.answered > 0 and rep.worst <= WC.POS_TOL
  return rep


def faulted(stream, seed):
  """time gaps (cycles that never arrive), late and wild picture stamps, the clock stepping forward and back."""
  head, cycles = stream
  rng = np.random.default_rng([seed, 9])
  faults = [(k, str(rng.choice(["late", "late", "wild", "jump"])), float(rng.choice([0.05, 0.3, 1.0, 5.0, 100.0]))) for k in range(40, 3000, 97)]
  faults = [(k, kind, -v if kind == "jump" and k % 2 else v) for k, kind, v in faults]

  def gaps(cs):
    skip = 0
    for k, c in enumerate(cs):
      if k % 211 == 100:
        skip = int(rng.integers(1, 60))       # up to 6 s without input
      if skip:
        skip -= 1
        continue
      yield c

  return head, gaps(S.clock_faults(cycles, faults))


def own_body(stream):
  """boxes on our own body, handle and lamp glow in the pictures, beside the real traffic: the own-car rule must treat them alike."""
  head, cycles = stream

  def box(u, v, a, b):
    return [0, 0.9, [u + a, u + a, u - a, u - a, u], [v + b, v - b, v - b, v + b, v], [1.0] * 5]

  # (camera, box): door on the body, the handle and its glow (rear camera), the body in the front camera
  mine = [(1, box(200, 900, 60, 40)), (1, box(470, 260, 12, 5)), (1, box(480, 280, 110, 35)), (0, box(1600, 900, 80, 50)),
          (1, box(920, 575, 80, 30)), (0, box(975, 675, 90, 40))]       # the last two: the mirror, whose road points are farther out

  def add(cs):
    for k, c in enumerate(cs):
      frames = [[side, cam, t, dets + [d for i, (c_, d) in enumerate(mine) if c_ == cam and (k // 20) % len(mine) == i], lines]
                for side, cam, t, dets, lines in c["frames"]]
      yield dict(c, frames=frames)

  return head, add(cycles)


@pytest.mark.parametrize("name", ["pass", "on_body", "turns", "gap_hold", "cap_10s"])
def test_scene_with_boxes_on_our_body(name):
  check(lambda: own_body(S.scene(name)), f"{name} with boxes on our body")
  check(lambda: S.mirror(own_body(S.scene(name))), f"{name} with boxes on our body, mirrored")


def outliers(stream, seed):
  """grossly wrong boxes among the good ones: a keypoint set stretched, shifted or squeezed, as a real detector does now and then."""
  head, cycles = stream
  rng = np.random.default_rng([seed, 17])

  def bend(d):
    cls, score, kx, ky, vis = d
    kind, mx, my = rng.integers(3), float(np.mean(kx)), float(np.mean(ky))
    if kind == 0:
      f = float(rng.choice([0.4, 1.8, 2.5]))       # length / width far off
      kx = [mx + f * (u - mx) for u in kx]
    elif kind == 1:
      ky = [v + float(rng.choice([-60.0, 80.0])) for v in ky]       # range far off
    else:
      kx = [kx[i] for i in (3, 2, 1, 0, 4)]        # front and rear swapped
      ky = [ky[i] for i in (3, 2, 1, 0, 4)]
    return [cls, score, [round(u, 2) for u in kx], [round(v, 2) for v in ky], vis]

  def add(cs):
    for c in cs:
      yield dict(c, frames=[[side, cam, t, [bend(d) if rng.random() < 0.08 else d for d in dets], lines] for side, cam, t, dets, lines in c["frames"]])

  return head, add(cycles)


@pytest.mark.parametrize("name", ["pass", "parked_row", "stop_and_go", "side_by_side", "long_vehicle", "turns", "beside_long", "people"])
def test_scene_with_outlier_boxes(name):
  check(lambda: outliers(S.scene(name), 5), f"{name} with outlier boxes")


@pytest.mark.parametrize("seed", [31, 32])
def test_long_traffic_with_outlier_boxes(seed):
  check(lambda: outliers(S.traffic(seed, SECONDS), seed), f"traffic with outlier boxes seed {seed}")


def weak_scores(stream, seed):
  """detector scores as they come on the road: many weak ones (below the score that starts a track on its own)."""
  head, cycles = stream
  rng = np.random.default_rng([seed, 23])

  def add(cs):
    for c in cs:
      yield dict(c, frames=[[side, cam, t, [[d[0], round(float(rng.uniform(0.15, 0.75)), 3), *d[2:]] for d in dets], lines]
                            for side, cam, t, dets, lines in c["frames"]])

  return head, add(cycles)


@pytest.mark.parametrize("name", ["pass", "parked_row", "side_by_side", "turns", "oncoming", "people"])
def test_scene_with_weak_scores(name):
  check(lambda: weak_scores(S.scene(name), 5), f"{name} with weak scores")


def marginal_scores(stream, seed):
  """a track born just above the start score and fed weaker boxes afterwards: the slower confirmation of weak tracks away from the zone."""
  head, cycles = stream
  rng = np.random.default_rng([seed, 29])

  def add(cs):
    for c in cs:
      yield dict(c, frames=[[side, cam, t, [[d[0], 0.46 if rng.random() < 0.4 else 0.16, *d[2:]] for d in dets], lines]
                            for side, cam, t, dets, lines in c["frames"]])

  return head, add(cycles)


@pytest.mark.parametrize("seed", [41, 42])
def test_long_traffic_with_marginal_scores(seed):
  check(lambda: marginal_scores(S.traffic(seed, SECONDS), seed), f"traffic with marginal scores seed {seed}")


@pytest.mark.parametrize("name", list(S.SCENES))
def test_scene(name):
  check(lambda: S.scene(name), name)


@pytest.mark.parametrize("name", [n for n in S.SCENES if n != "both_pods"])
def test_scene_mirrored(name):
  check(lambda: S.mirror(S.scene(name)), f"{name} mirrored")


@pytest.mark.parametrize("sides,seed", [(("left",), 11), (("left",), 12), (("right",), 13), (("left", "right"), 14)],
                         ids=["left", "left2", "right", "both"])
def test_long_traffic(sides, seed):
  if sides == ("right",):
    make = lambda: S.mirror(S.traffic(seed, SECONDS))
  else:
    make = lambda: S.traffic(seed, SECONDS, sides=sides)
  rep = check(make, f"traffic {'+'.join(sides)} seed {seed}")
  assert rep.states >= {"free", "occupied"}


@pytest.mark.parametrize("preset", ["default"], indirect=True)
@pytest.mark.parametrize("sides,seed,kind", [(("left",), 11, "plain"), (("right",), 13, "plain"), (("left", "right"), 14, "plain"),
                                             (("left",), 31, "outliers"), (("left", "right"), 22, "faults")])
def test_long_traffic_with_long_hold(sides, seed, kind, monkeypatch):
  """rules.py long_hold on: random drives through the whole tracker, which also decides which tracks both cameras saw."""
  monkeypatch.setattr(WS, "RULES", dataclasses.replace(WS.PRESETS["default"], long_hold=True, long_hold_length=3.0))
  monkeypatch.setitem(WS.PRESETS, "long_hold", WS.RULES)
  asked, stays = [], SideZone.stays

  def counted(self, t, tk):
    r = stays(self, t, tk)
    asked.append((r, tk.both))
    return r

  monkeypatch.setattr(SideZone, "stays", counted)
  def make():
    if sides == ("right",):
      return S.mirror(S.traffic(seed, SECONDS))
    stream = S.traffic(seed, SECONDS, sides=sides)
    if kind == "faults":
      return faulted(stream, seed)
    return outliers(stream, seed) if kind == "outliers" else stream

  check(make, f"long_hold {'+'.join(sides)} {kind} seed {seed}")
  print(f"long_hold asked {len(asked)}, kept {sum(r for r, _ in asked)}, both cameras {sum(b for _, b in asked)}")
  assert asked, "no held vehicle's track ever went elsewhere: the run says nothing about the rule"


@pytest.mark.parametrize("preset", ["default"], indirect=True)
def test_long_hold_leaves_the_tracks_alone_and_only_adds_to_the_answer():
  """the C++ with the rule off and on over one random drive: no answer is nearer to free, and every track published without the rule is there, unchanged."""
  rank = {"free": 0, "unknown": 1, "occupied": 2}
  head, cycles = outliers(S.traffic(31, SECONDS), 31)          # boxes far off: tracks that jump out of the zone
  stream = head, list(cycles)
  on = dataclasses.replace(WS.PRESETS["default"], long_hold=True, long_hold_length=0.5, long_hold_share=1.0)     # every vehicle, at its hardest
  off_run = WC.run(stream, NativeWorldPipe(rules=WS.PRESETS["default"]))
  stricter = 0
  for a, b in zip(off_run, WC.run(stream, NativeWorldPipe(rules=on)), strict=True):
    mine = {k["id"]: k for k in b["tracks"]}
    assert all(mine.get(k["id"]) == k for k in a["tracks"]), a["t"]
    assert set(a["zones"]) == set(b["zones"])
    for side, z in a["zones"].items():
      assert rank[b["zones"][side]["state"]] >= rank[z["state"]], (a["t"], side, z, b["zones"][side])
      stricter += b["zones"][side] != z                       # a kept vehicle's id, or a stricter state
  assert stricter > 0, "the rule never acted: the run says nothing"


@pytest.mark.parametrize("sides,seed", [(("left",), 21), (("left", "right"), 22)], ids=["left", "both"])
def test_long_traffic_with_time_faults(sides, seed):
  check(lambda: faulted(S.traffic(seed, SECONDS, sides=sides), seed), f"traffic with time faults {'+'.join(sides)} seed {seed}")


# ---------------------------------------------------------------- a box the own-car filter withholds (rules.py 3c), found in the scene's own camera
def withheld_box(head, view):
  """-> (kx, ky): the centre keypoint on our own car but beside our side, one road corner in the zone, the other corners in the sky."""
  doc = calibration.parse(S.calibration_document("left"))
  zone = S.zone_of(head)
  fe = PodFrontEnd(tuple(doc.cameras[v] for v in (0, 1)), zone, ownmask.parse_outlines(S.outline_document(("left",))), "left")
  f = fe.filters[view]
  x0, x1, (y0, y1) = zone.bsz(1)

  def in_zone(g):
    return g is not None and x0 <= g[0] <= x1 and y0 <= g[1] <= y1

  grid = [(float(u), float(v)) for v in range(100, 1080, 20) for u in range(0, 1920, 20)]
  corner = next(p for p in grid if in_zone(f.road_point(*p)))
  for u, v in grid:
    kx, ky = [corner[0]] + [u] * 3 + [u], [corner[1]] + [-4000.0] * 3 + [v]
    why = f.box(0.0, 0, kx, ky, 0.0, 0.0).reason
    if fe.speaks_against_empty(view, 0, 1.0, kx, ky, why):
      return kx, ky
  raise AssertionError("no such box in this camera")


@pytest.mark.parametrize("side", ["left", "right"])
@pytest.mark.parametrize("score, counted", [(0.49, False), (0.5, True), (0.9, True)])
def test_withheld_boxes_through_the_pipe_count_from_the_rules_score(score, counted, side):
  """the score of rules.withheld_score reaches the C++ through pw_frame: the same answers, and "withheld" only from that score on.  On a right pod
  too (the left pod's drive, mirrored): the count must reach that pod's own zone."""
  if not WS.RULES.withheld_n:
    pytest.skip("the rule is off")
  rules = dataclasses.replace(WS.RULES, withheld_score=0.5, withheld_n=1, weak_n=0)          # weakBox comes first
  head, cycles = S.scene("pass")
  cycles = list(cycles)
  view = 1
  kx, ky = withheld_box(head, view)
  det = [0, score, kx, ky, [1.0] * 5]
  stream = head, [dict(c, frames=[[s, cam, t, dets + [det] if cam == view else dets, lines] for s, cam, t, dets, lines in c["frames"]]) for c in cycles]
  if side == "right":
    head, mirrored = S.mirror(stream)
    stream = head, list(mirrored)
  ref = list(WC.run(stream, wiring.WorldPipe(rules=rules)))
  rep = WC.compare(ref, WC.run(stream, NativeWorldPipe(rules=rules)), mode="exact")
  assert rep.ok, str(rep)
  assert any(z.get("block") == "withheld" for r in ref for z in r["zones"].values()) == counted
