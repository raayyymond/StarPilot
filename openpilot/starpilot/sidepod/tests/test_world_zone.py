"""Zone rules of the reference tracker (track/world/zone.py, hook.py), one row per rule."""
import math

import numpy as np
import pytest

from openpilot.starpilot.sidepod.track.world import NearEdge, WorldConfig, lane_change_rule
from openpilot.starpilot.sidepod.track.world.rules import ZoneRules
from openpilot.starpilot.sidepod.track.world.zone import SideZone, ZoneTrack, cells
from openpilot.starpilot.sidepod.tests.world_util import ZCFG

CFG = WorldConfig()
PORTED, DEFAULT = ZoneRules.as_ported(), ZoneRules()        # no safety rules; the default of both cores
BOTH = pytest.mark.parametrize("rules", [PORTED, DEFAULT], ids=["ported", "default"])
ON = WorldConfig(no_lane=True, edge_no_lane_steady_s=0.0)     # the noLane switch (off in the product)


def tk(tid=1, x=1.0, y=2.8, age=0.0, cls=0):
  return ZoneTrack(tid, cls, x, y, 0.0, 4.6, 1.85, np.diag([0.04, 0.04, 0.01]), age)


def clear_view(z, t, side=1):
  """a picture that sees through every cell."""
  az = np.arange(-math.pi, math.pi, 0.01)
  z.add_view(t, (2.5, side * 0.9), az, np.full(len(az), 50.0))


def edge(dist, sigma=0.0, source="slot"):
  return NearEdge(True, dist, sigma, -5.0, 5.0, 0.0, source=source)


def make(side=1, cfg=CFG, rules=None):
  z = SideZone(side, ZCFG, cfg, rules)
  z.t0 = -10.0
  return z


# (name, tracks, clear view?, edge distance or None, external reason) -> (state, cause, narrow)
TABLE = [
  ("nothing seen", [], False, None, None, ("unknown", "noEvidence", False)),
  ("seen empty, edge not known", [], True, None, None, ("unknown", "noEvidence", False)),      # noLane on: not known is not "no edge"
  ("seen empty, edge far", [], True, 6.0, None, ("free", "", False)),
  ("vehicle beside", [tk()], True, None, None, ("occupied", "vehicle", False)),
  ("vehicle one lane further", [tk(y=6.0)], True, 6.0, None, ("free", "", False)),
  ("edge 1.0 m", [], True, 1.0, None, ("occupied", "noLane", False)),
  ("edge 2.09 m", [], True, 2.09, None, ("occupied", "noLane", False)),
  ("edge 2.11 m is narrow, not blocked", [], True, 2.11, None, ("free", "", True)),
  ("edge 3.29 m narrow", [], True, 3.29, None, ("free", "", True)),
  ("edge 3.31 m", [], True, 3.31, None, ("free", "", False)),
  ("narrow without evidence stays unknown", [], False, 2.5, None, ("unknown", "noEvidence", True)),
  ("vehicle beats edge", [tk()], True, 1.0, None, ("occupied", "vehicle", False)),
  ("external reason beats all", [tk()], True, 1.0, "disconnected", ("unknown", "disconnected", False)),
]


@pytest.mark.parametrize("name,tracks,view,dist,reason,want", TABLE, ids=[r[0] for r in TABLE])
@pytest.mark.parametrize("side", [1, -1], ids=["left", "right"])
@BOTH
def test_decision_table(name, tracks, view, dist, reason, want, side, rules):
  z = make(side, ON, rules)
  tracks = [tk(t.id, t.x, side * t.y, t.age, t.cls) for t in tracks]
  for t in (0.0,) if rules == PORTED else (0.0, 0.1, 0.2):
    if view:
      clear_view(z, t, side)
    a = z.step(t, tracks, None if dist is None else edge(dist), reason)
    if want[0] == "free" and rules == DEFAULT and t < 0.15:        # the same answer, but free only at the third cycle in a row
      assert (a.state, a.cause, a.narrow) == ("unknown", "noEvidence", want[2])
  assert (a.state, a.cause, a.narrow) == want


HOOK = [("occupied", True, (True, True)), ("occupied", False, (True, True)), ("free", True, (False, False)),
        ("unknown", True, (False, True)), ("unknown", False, (False, False))]


@pytest.mark.parametrize("state,switch,want", HOOK)
def test_hook_table(state, switch, want):
  assert lane_change_rule(state, switch) == want


def test_warmup():
  z = SideZone(1, ZCFG, CFG)
  clear_view(z, 0.0)
  assert z.step(0.0, []).cause == "warmup"


def test_latch_holds_a_dropped_vehicle_up_to_the_cap():
  z = make()
  assert z.step(0.0, [tk()]).state == "occupied"
  for t in (0.5, 3.0, 9.9):
    a = z.step(t, [])
    assert (a.state, a.cause) == ("occupied", "hold")
  assert z.step(10.2, []).state == "unknown"


def states_with_a_clear_view(z, t0, n):
  """the zone is seen empty from t0 on, a picture every 0.1 s -> the states."""
  out = []
  for k in range(n):
    clear_view(z, t0 + 0.1 * k)
    out.append(z.step(t0 + 0.1 * k, []).state)
  return out


def test_latch_released_when_zone_seen_empty_after_the_last_box():
  z = make(rules=PORTED)
  clear_view(z, -0.05)                       # before the box: does not count against it
  z.step(0.0, [tk()])
  assert z.step(0.1, []).cause == "hold"
  clear_view(z, 0.2)
  assert z.step(0.2, []).state == "free"


def test_latch_released_under_the_default_rules_takes_more_than_one_picture():
  z = make()
  clear_view(z, -0.05)
  z.step(0.0, [tk()])
  assert z.step(0.1, []).cause == "hold"
  got = states_with_a_clear_view(z, 0.2, 8)
  assert got == ["occupied"] + ["unknown"] * 2 + ["free"] * 5       # let go at the second cycle in a row (0.3 s), free at the third one after that


def test_latch_released_when_tracked_elsewhere():
  z = make()
  z.step(0.0, [tk()])
  a = z.step(0.1, [tk(y=8.0)])
  assert (a.state, a.cause) == ("occupied", "hold")        # rel_s
  assert z.step(0.5, [tk(y=8.0)]).state == "unknown"
  assert not z.latch


def test_latch_not_released_by_an_old_prediction_outside():
  z = make()
  z.step(0.0, [tk()])
  assert z.step(1.0, [tk(y=8.0, age=1.0)]).cause == "hold"       # not SEEN elsewhere


def test_merged_track_keeps_the_latch():
  z = make()
  z.step(0.0, [tk(tid=1)])
  z.merged(1, 7)
  assert list(z.latch) == [7]


def test_pedestrian_does_not_latch():
  z = make()
  assert z.step(0.0, [tk(cls=3)]).state == "occupied"
  assert z.step(1.0, []).state == "unknown"


def test_cells_behind_a_valid_edge_are_left_out_of_seen_empty():
  z = make()
  c = z.cells
  near = c[c[:, 1] < 0.9 + 2.2]
  d = near - np.array([2.5, 0.9])
  az, r = np.arctan2(d[:, 1], d[:, 0]), np.hypot(d[:, 0], d[:, 1]) + 0.35      # rays that stop just behind the near rows
  z.add_view(0.0, (2.5, 0.9), az, r)
  assert z.seen_share(0.0, None) < CFG.clear_share
  assert z.seen_share(0.0, edge(2.2, 0.1)) >= CFG.clear_share


def test_cells_are_anchored_on_the_body_edges_and_mirror():
  a, b = cells(ZCFG, 1), cells(ZCFG, -1)
  assert np.allclose(a[:, 0], b[:, 0]) and np.allclose(a[:, 1], -b[:, 1])
  assert a[:, 1].min() > ZCFG.ego_half_width + 0.5 and a[:, 1].max() < ZCFG.ego_half_width + 3.0


def test_unknown_no_evidence_is_published_as_itself():
  from openpilot.cereal import messaging
  msg = messaging.new_message("podTracks")
  msg.podTracks.left.reason = "noEvidence"
  assert str(msg.podTracks.left.reason) == "noEvidence"


def test_no_evidence_holds_back_only_the_automatic_change_in_the_lane_change_hook():
  from openpilot.cereal import messaging
  from openpilot.starpilot.sidepod import blindspot
  msg = messaging.new_message("podTracks")
  z = msg.podTracks.left
  z.state, z.reason, z.calibrationMeasured = "unknown", "noEvidence", True
  assert blindspot.side_block(z, None) == blindspot.NO_VIEW


def test_a_partly_hidden_vehicle_is_not_released_within_the_window_of_its_last_box():
  """seen empty AFTER its last partial box is not enough: clear_window_s must also have passed since that box."""
  z = make(rules=PORTED)
  z.step(0.0, [tk()])
  hidden = ZoneTrack(1, 0, 1.0, 2.8, 0.0, 4.6, 1.85, np.diag([0.04, 0.04, 0.01]), 5.0, t_body=1.0)
  z.step(1.0, [hidden])
  clear_view(z, 1.1)
  assert z.step(1.2, []).state == "occupied"
  clear_view(z, 2.1)
  assert z.step(2.2, []).state == "free"


def test_a_partly_hidden_vehicle_under_the_default_rules():
  z = make()
  z.step(0.0, [tk()])
  z.step(1.0, [ZoneTrack(1, 0, 1.0, 2.8, 0.0, 4.6, 1.85, np.diag([0.04, 0.04, 0.01]), 5.0, t_body=1.0)])
  got = states_with_a_clear_view(z, 1.1, 15)
  assert got == ["occupied"] * 11 + ["unknown"] * 2 + ["free"] * 2   # clear_window_s after the partial box (2.1 s), then two and three cycles


def test_a_held_vehicle_is_not_released_by_seeing_only_the_cells_in_front_of_an_edge():
  """the release asks for every cell: an edge (maybe a false one) must not make the few cells before it enough."""
  z = make()
  z.step(0.0, [tk()])
  near = z.drivable(edge(1.4))
  assert 0 < near.sum() < CFG.clear_share * len(near)
  z.window.append((2.0, 0, near))
  assert z.step(2.1, [], edge=edge(1.4)).state == "occupied"
