"""`Pod.laneMount` in podtrackd: the lane lines of a pod mounted outside its lane model's range are not used.  Every pod, car and line is made up."""
# ruff: noqa: C408
import functools
import itertools
from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.cereal import messaging
from openpilot.starpilot.sidepod import sight, blindspot, calibration_display, calsnap, podtrackd
from openpilot.starpilot.sidepod.podlog import log as podlog_mod
from openpilot.starpilot.sidepod.tests import test_podtrackd_util as U

SIDES = ("left", "right")
SERIALS = {"left": "LSER", "right": "RSER"}
CAMERAS = tuple((s, c) for s in SIDES for c in (0, 1))
CAL = {s: U.example_calibration(SERIALS[s]) for s in SIDES}
OUT, IN, NOT = "outside", "inRange", "notJudged"


def cal_msg(lanes):
  """lanes: side -> laneMount name.  Both pods calibrated as the example rig is built."""
  m = messaging.new_message("podCalibration")
  m.valid = True
  pods = m.podCalibration.init("pods", 2)
  for slot, (o, side) in enumerate(zip(pods, SIDES, strict=True)):
    o.serial, o.slot, o.connected, o.status, o.progress = SERIALS[side], slot, True, "calibrated", 100
    o.side, o.sideSource, o.sideConfirmed, o.laneMount = side, "detected", True, lanes[side]
    o.position = [float(v) for v in CAL[side].cameras[0].position]
    cams = o.init("cameras", 2)
    for role, co in enumerate(cams):
      model = CAL[side].cameras[role]
      co.role, co.physical, co.trustedRangeM, co.mountBand = role, role, 12.0, 0
      co.vehicleFromCamera = [float(v) for v in model.rotation().ravel()]
      co.rpyStd = [0.01] * 3
  return m


def pixels(side, cam, points):
  """vehicle-frame points -> (xs, ys) of those the camera sees"""
  model = CAL[side].cameras[cam]
  xs, ys = [], []
  for p in points:
    d = model.rotation().T @ (np.array(p, float) - np.array(model.position))
    if d[2] <= 0.3 * np.linalg.norm(d):
      continue
    u, v = model.ray_to_pixel(d / np.linalg.norm(d))
    if 0 <= u < model.width and 0 <= v < model.height and model.to_virtual(u, v) is not None:
      xs.append(float(u))
      ys.append(float(v))
  return xs, ys


@functools.cache
def road(side, cam):
  sign = 1.0 if side == "left" else -1.0
  lines = []
  for kind, y in (("lane", 1.9), ("lane", 5.3), ("roadEdge", 8.0)):
    xs, ys = pixels(side, cam, [(x, sign * y, 0.0) for x in np.arange(-25.0, 25.1, 0.5)])
    if len(xs) >= 2:
      lines.append((kind, 0.9, xs, ys))
  return tuple(lines)


def car(side):
  """a car beside and behind our own, seen by the rear camera"""
  sign = 1.0 if side == "left" else -1.0
  corners = [(-2.0 + a * 2.3, sign * 3.3 + b * 0.92, 0.0) for a, b in ((1, 1), (1, -1), (-1, -1), (-1, 1))] + [(-2.0, sign * 3.3, 0.0)]
  xs, ys = pixels(side, 1, corners)
  return ("car", 0.9, xs, ys, [1.0] * 5) if len(xs) == 5 else None


REAL_LANE_MSG = U.lane_msg


def with_road(side, cam, frame_id, mid_ns, lines=(), sync="locked", bound=100_000):
  return REAL_LANE_MSG(side, cam, frame_id, mid_ns, list(road(side, cam)), sync, bound)


def plain(x):
  """for comparing two runs: not a number equals not a number"""
  if isinstance(x, dict):
    return {k: plain(v) for k, v in x.items()}
  if isinstance(x, list):
    return [plain(v) for v in x]
  return "nan" if isinstance(x, float) and x != x else x


def run(monkeypatch, lanes_of, core="python", send_lanes=True, T_ns=2_500 * U.MS, per_cycle=None):
  """-> (daemon, [(t, podTracks as a dict without `health`, message)]).  lanes_of(t_ns since start) -> {side: laneMount}"""
  monkeypatch.setattr(U, "lane_msg", with_road)
  d = U.new_daemon() if core is None else U.new_daemon(core_factory=lambda config, calibs, which=None: podtrackd.make_core(config, calibs, core))
  d.on_pod_calibration(cal_msg(lanes_of(0)), U.T0)
  out, next_cal = [], [U.T0]

  def tick(t):
    if t >= next_cal[0]:
      d.on_pod_calibration(cal_msg(lanes_of(t - U.T0)), t)
      next_cal[0] += 250 * U.MS
    if per_cycle:
      per_cycle(d, t)
    if t % (50 * U.MS) == 0:
      m = d.build(t)
      doc = m.podTracks.to_dict()
      doc.pop("health")
      out.append((t, plain(doc), m))
  U.feed_stream(d, U.T0, U.T0 + T_ns, dets=lambda c, mid: [car(c[0])] if c[1] == 1 and car(c[0]) else [], on_tick=tick, lanes=send_lanes)
  assert d.counters.core_errors == d.counters.worker_errors == d.counters.malformed == 0
  return d, out


def both(value):
  return lambda t: {"left": value, "right": value}


def docs(out):
  return [(t, doc) for t, doc, _ in out]


@pytest.fixture(params=["python", "native"])
def core(request):
  if request.param == "native":
    try:
      from openpilot.starpilot.sidepod.track.native import NativePodTracker
      NativePodTracker()
    except Exception:
      pytest.skip("the native core is not built here")
  return request.param


# ======================================================================================== the record
@pytest.mark.parametrize("value, ok", [(NOT, True), (IN, True), (OUT, False)])
def test_the_record_of_a_pod_says_whether_its_lanes_are_used(value, ok):
  p = cal_msg({"left": value, "right": IN}).podCalibration.pods[0]
  assert calsnap.parse_pod(p, U.T0, podtrackd.enum_name).lane_ok is ok


def test_a_value_of_a_newer_writer_reads_as_outside():
  p = cal_msg(both(IN)(0)).podCalibration.pods[0]
  rec = calsnap.parse_pod(p, U.T0, lambda v: None if str(v) == IN else str(v))      # what `enum_name` says of a number this schema does not know
  assert rec is not None and rec.lane_ok is False


def test_a_message_older_than_the_field_changes_nothing():
  m = cal_msg(both(IN)(0))
  old = messaging.new_message("podCalibration")
  o = old.podCalibration.init("pods", 1)[0]
  assert str(o.laneMount) == NOT and str(m.podCalibration.pods[0].laneMount) == IN


# ======================================================================================== the three entrances
@pytest.mark.parametrize("outside", SIDES)
def test_only_the_pod_that_is_outside_gives_no_lane_information(monkeypatch, outside):
  d, _ = run(monkeypatch, lambda t: {s: OUT if s == outside else IN for s in SIDES}, core=None)
  got = {(cam[0], none) for cam, none in d.core.lanes_none}
  assert got == {("l", outside == "left"), ("r", outside == "right")}              # None, never []
  assert d.counters.lanes_withheld == sum(1 for cam, _ in d.core.lanes_none if cam[0] == outside[0]) > 0


@pytest.mark.parametrize("value", [NOT, IN])
def test_inside_and_not_judged_pass_the_lanes_as_before(monkeypatch, value):
  d, _ = run(monkeypatch, both(value), core=None)
  assert d.core.lanes_none and not any(none for _, none in d.core.lanes_none) and d.counters.lanes_withheld == 0


class Late:
  def __init__(self):
    self.got = []

  def attach_lanes(self, cam, t, lanes):
    self.got.append((cam, len(lanes)))


@pytest.mark.parametrize("value, attached", [(IN, ["l1", "r1"]), (OUT, ["r1"])])
def test_a_lane_part_that_comes_after_its_detections_is_held_back_too(value, attached):
  d = U.new_daemon(per_frame=True)
  d.on_pod_calibration(cal_msg({"left": value, "right": IN}), U.T0)
  d.core = Late()
  for side in SIDES:
    d.done_frames[side] = (side, 1, U.T0)
    d.late_lanes.append((side, with_road(side, 1, 1, U.T0).podLanes))
  d._attach_late_lanes()
  assert [cam for cam, _ in d.core.got] == attached and all(n > 0 for _, n in d.core.got) and not d.late_lanes
  assert d.counters.lanes_withheld == (value == OUT) and d.counters.malformed == 0


@pytest.mark.parametrize("value", [IN, OUT])
def test_the_new_tracker_gets_no_lines_of_a_pod_outside(value):
  d = U.new_daemon()
  d.on_pod_calibration(cal_msg({"left": value, "right": IN}), U.T0)
  used = [NS(side=s, cam=1, mid_ns=U.T0, det=NS(detections=[]), lane=with_road(s, 1, 1, U.T0).podLanes) for s in SIDES]
  frames, _ = d._world_inputs(used, d.snap)
  left, right = (f[4] for f in frames)
  assert (left is None) == (value == OUT) and right and (value == OUT or left)


# ======================================================================================== what is published
def test_inside_the_range_the_output_is_the_output_without_the_condition(monkeypatch, core):
  a, b = run(monkeypatch, both(IN), core)[1], run(monkeypatch, both(NOT), core)[1]
  assert len(a) > 30 and docs(a) == docs(b)


def test_outside_equals_a_run_whose_pictures_have_no_lane_part(monkeypatch, core):
  inside = run(monkeypatch, both(IN), core)[1]
  outside = run(monkeypatch, both(OUT), core)[1]
  never = run(monkeypatch, both(IN), core, send_lanes=False)[1]
  assert docs(outside) == docs(never)
  assert docs(outside) != docs(inside)                       # the lines do change the output, so the line above says something


def zones(out):
  return [(t, {s: (z["state"], z["reason"], z["occupyingIds"], z["calibrationMeasured"]) for s, z in ((s, doc[s]) for s in SIDES)}) for t, doc, _ in out]


def test_zones_icons_and_the_lane_change_hook_do_not_change(monkeypatch, core):
  inside = run(monkeypatch, both(IN), core)[1]
  outside = run(monkeypatch, both(OUT), core)[1]
  assert zones(inside) == zones(outside) and {z[s][0] for _, z in zones(inside) for s in SIDES} >= {"occupied"}
  link = U.link_msg([dict(serial="LSER"), dict(serial="RSER")])
  for (t, _, a), (_, _, b) in zip(inside, outside, strict=True):
    seen = []
    for m, lanes in ((a, IN), (b, OUT)):
      observed = [calibration_display.Observed(x, t) for x in (link.podLinkState, cal_msg(both(lanes)(0)).podCalibration, m.podTracks)]
      seen.append((calibration_display.sides(True, *observed, t, t), blindspot.pod_zone_blocks(m.podTracks, t, t, t)))
    assert seen[0] == seen[1], t


# ======================================================================================== the sight of a pod outside the range
@pytest.mark.parametrize("outside", SIDES)
def test_a_pod_outside_the_range_is_at_most_assumed_and_holds_the_automatic_change(outside):
  """the pods say they see; only the side inside the range is believed `alive`.  The warning is the same on both sides."""
  d = U.new_daemon()
  d.sight = sight.Sight(False)
  d.on_pod_calibration(cal_msg({s: OUT if s == outside else IN for s in SIDES}), U.T0)
  for side in SIDES:
    for cam in (0, 1):
      assert d.sight.add(sight.Statement(side, cam, U.T0))
  zo = NS(vanished_t=None)
  for side in SIDES:
    sighted, state, _ = d._sight_gate(side, "free", None, zo, U.T0, U.T0)
    assert (sighted, state) == ("assumed" if side == outside else "alive", "free")
    held = blindspot.side_block(NS(state=state, reason="none", calibrationMeasured=True, verdictTimeNs=U.T0, sight=sighted), U.T0)
    assert held == (blindspot.NO_VIEW if side == outside else False)
    assert d._sight_gate(side, "occupied", None, zo, U.T0, U.T0)[1:] == ("occupied", None)
    assert blindspot.side_block(NS(state="occupied", reason="none", calibrationMeasured=True, verdictTimeNs=U.T0, sight=sighted), U.T0) is True


@pytest.mark.parametrize("outside", SIDES)
def test_in_a_strict_tree_a_pod_outside_the_range_reads_no_view(outside):
  """statements say it sees: a release still gives no `free` and no `assumed`.  `occupied` is not touched."""
  d = U.new_daemon()
  d.sight = sight.Sight(True)
  d.on_pod_calibration(cal_msg({s: OUT if s == outside else IN for s in SIDES}), U.T0)
  for side in SIDES:
    for cam in (0, 1):
      assert d.sight.add(sight.Statement(side, cam, U.T0))
  zo = NS(vanished_t=None)
  for side in SIDES:
    want = ("none", "unknown", "noView") if side == outside else ("alive", "free", None)
    assert d._sight_gate(side, "free", None, zo, U.T0, U.T0) == want
    assert d._sight_gate(side, "occupied", None, zo, U.T0, U.T0)[1:] == ("occupied", None)


@pytest.mark.parametrize("able", [(0, 1), (1,)], ids=["both cameras make statements", "one camera does"])
@pytest.mark.parametrize("outside", [False, True])
def test_a_vanished_road_user_needs_good_view_also_when_the_side_is_only_assumed(able, outside):
  """vanished at 11 s, the lens blind until 20 s: `free` at 23 s, not at once at 20 s."""
  sec = 1_000_000_000
  z = sight.Sight(False)
  for cam in able:
    z.declare("left", cam)

  def run(t, blind):
    for cam in able:
      z.add(sight.Statement("left", cam, t, parts=(sight.BLIND if blind else sight.OK,) * 3))
    return z.withholds_free("left", [0, 1], t, t, 11 * sec, outside)

  assert all(run(s * sec, True) == ("none", True) for s in range(11, 20))
  assert all(run(s * sec, False)[1] for s in range(20, 23))
  assert run(23 * sec, False)[1] is False


@pytest.mark.parametrize("value, capped", [(NOT, False), (IN, False), (OUT, True), ("a newer value", True)])
def test_the_published_sight_follows_the_lane_mount(value, capped):
  d = U.new_daemon()
  d.sight = sight.Sight(False)
  m = cal_msg(both(IN)(0))
  if value == "a newer value":                  # what `enum_name` says of a number this schema does not know is None
    rec = calsnap.parse_pod(m.podCalibration.pods[0], U.T0, lambda v: None if str(v) == IN else str(v))
    assert rec.lane_ok is False
    d.on_pod_calibration(m, U.T0)
    d.pcal[rec.serial] = rec
    d._rekey(U.T0)
  else:
    d.on_pod_calibration(cal_msg(both(value)(0)), U.T0)
  for cam in (0, 1):
    d.sight.add(sight.Statement("left", cam, U.T0))
  assert d._sight_gate("left", "free", None, NS(vanished_t=None), U.T0, U.T0)[0] == ("assumed" if capped else "alive")


def test_a_change_of_the_answer_re_seats_nothing_and_needs_no_warm_up(monkeypatch):
  ready = []

  def watch(d, t):
    ready.append((t, d.ready_since["left"], d.ready_since["right"], d.core, len(d.core.cal_calls) if d.core else 0))

  def lanes_of(t):
    return {"left": OUT if 1_000 * U.MS <= t < 1_750 * U.MS else IN, "right": IN}
  d, _ = run(monkeypatch, lanes_of, core=None, per_cycle=watch)
  late = [r for r in ready if r[0] >= U.T0 + 500 * U.MS]
  assert len({r[1:] for r in late}) == 1 and d.counters.reseat_count == d.counters.refine_count == 0
  left = [none for cam, none in d.core.lanes_none if cam[0] == "l"]
  assert [k for k, _ in itertools.groupby(left)] == [False, True, False]                        # used, held back, used again
  assert not any(none for cam, none in d.core.lanes_none if cam[0] == "r")


def test_a_change_of_the_answer_leaves_the_identity_of_the_cameras():
  d = U.new_daemon()
  d.on_pod_calibration(cal_msg(both(IN)(0)), U.T0)
  a = d.snap
  d.on_pod_calibration(cal_msg({"left": OUT, "right": IN}), U.T0 + 250 * U.MS)
  b = d.snap
  assert b is not a and [(n, a.cams[n].lane_ok, b.cams[n].lane_ok) for n in ("l1", "r1")] == [("l1", True, False), ("r1", True, True)]
  assert all(a.cams[n].same(b.cams[n]) for n in a.cams)          # the new tracker rebuilds a side's front end when this changes


def test_the_log_says_it_at_a_low_rate(monkeypatch):
  lines = []
  monkeypatch.setattr(podlog_mod.podlog, "info", lines.append)
  d, _ = run(monkeypatch, lambda t: {"left": OUT, "right": IN}, core=None)
  said = [x for x in lines if "lane lines are not used" in x]
  assert len(said) == 1 and "left" in said[0] and d.counters.lanes_withheld > 20
  d._withheld_log_ns["left"] -= podtrackd.LANES_WITHHELD_LOG_NS
  d._lanes_withheld("left")
  d._lanes_withheld("right")
  assert len([x for x in lines if "lane lines are not used" in x]) == 3
