"""`free` needs a view (sight.py): the reason `noView`, the sight state and the road user that vanished in the zone.  Invented scenes: a car
standing beside us, seen by the rear camera of a made-up pod, whose lens is covered 2.0 s into the run."""
# ruff: noqa: C408
import functools
import itertools
from types import SimpleNamespace as NS

import pytest

from openpilot.starpilot.sidepod import podtrackd, release, sight
from openpilot.starpilot.sidepod.tests import test_podtrackd_util as U
from openpilot.starpilot.sidepod.tests import test_withheld as W
from openpilot.starpilot.sidepod.tests.test_ownmask import side_daemon
from openpilot.starpilot.sidepod.track.types import SideZoneOut

SIDES, CORES = ["left", "right"], ["python", "native"]
S = 1_000_000_000
COVER_S = 2.0
HOLD_S = sight.VANISH_UNSEEN_NS * 1e-9       # the one constant: every time below that depends on it is derived
FREE_AGAIN_S = COVER_S + HOLD_S              # without statements: the car was last seen when the lens was covered
GOOD, BLIND, SUSPECT = "good", "blind", "suspect"
DRIFT_MPS = 2.0


def corners(side):
  """outlines that have nothing to do with the scene: the own-car filter withholds nothing"""
  from openpilot.starpilot.sidepod import ownmask as OM
  p = W.square([(20 if side == "left" else W.W - 21, 20)], 10)
  return OM.parse_outlines({"version": 1, "outlines": [{"side": side, "view": v, "width": 1920, "height": 1080,
                                                        "polygons": [[[float(a), float(b)] for a, b in p]]} for v in ("front", "rear")]})


def beside(side, x=0.0):
  return W.scene_box(side, x, W.HALF + 0.4 + 0.9, 4.5, 1.8)


@functools.cache
def scene(side, core="python", secs=FREE_AGAIN_S + 1.0, pod=None, strict=False, per_frame=False, leaves=False, uncover_s=None, fault_s=None,
          again_s=None, other=False, drift=0.0):
  """-> ((t, state, reason, sight) per tick, daemon).  `pod`: None = no statements, else the name of a schedule of `PODS` for both cameras."""
  if core == "native":
    pytest.importorskip("openpilot.starpilot.sidepod.track.native")
  d, clk = side_daemon(side, body_outlines=corners(side), per_frame=per_frame,
                       core_factory=lambda cfg, cal, w=None: podtrackd.make_core(cfg, cal, core))
  d.sight = sight.Sight(strict)
  seen, said, faults = [], {}, []

  def frame(c, mid):
    t = (mid - U.T0) * 1e-9
    if c[1] != 1:
      return []
    found = []
    if other:                                                        # a second car far behind, outside the zone, seen all along
      kx, ky = beside(side, -15.0)
      found.append(("car", 0.9, kx, ky, [1.0] * 5))
    if t >= COVER_S and not (again_s and t >= again_s):              # the covered lens: the detector finds the car beside us no more
      return found
    left_s = again_s + 0.5 if again_s else 1.0 if leaves else None   # when the car drives off
    x = 0.0 if left_s is None else -3.0 * max(0.0, t - left_s)
    if drift:
      x = -drift * max(0.0, t - 0.5)
    kx, ky = beside(side, x)
    return found + [("car", 0.9, kx, ky, [1.0] * 5)]

  def tick(t):
    clk[0] = t
    now = (t - U.T0) * 1e-9
    for cam in (0, 1):
      if pod and t - said.get(cam, 0) >= S // 2:
        said[cam] = t
        verdict = PODS[pod](now, cam, uncover_s)
        parts = (sight.BLIND,) * 3 if verdict == BLIND else (sight.OK,) * 3
        assert d.sight.add(sight.Statement(side, cam, t - 60 * U.MS, parts=parts, suspect=verdict == SUSPECT))
    if fault_s is not None and now >= fault_s and not faults:
      faults.append(now)
      d._fault()                                                     # the tracker core is dropped while the side reads occupied
    z = getattr(d.build(t).podTracks, side)
    seen.append((now, str(z.state), str(z.reason), str(z.sight)))

  U.feed_stream(d, U.T0, U.T0 + int(secs * S), cameras=((side, 0), (side, 1)), dets=frame, on_tick=tick,
                link_pods=[{"serial": "LSER"}, {"serial": "ZZZ"}] if side == "left" else [{"serial": "ZZZ"}, {"serial": "LSER"}])
  return tuple(seen), d


def rear_covered(now, cam, uncover_s):
  """the rear camera is covered at 2.0 s: its pictures are odd at once, and 2 s later the pod calls it covered."""
  if cam != 1 or now < COVER_S or (uncover_s and now >= uncover_s):
    return GOOD
  return SUSPECT if now < COVER_S + 2.0 else BLIND


PODS = {"true": rear_covered, "wrong": lambda now, cam, u: GOOD, "covered from the start": lambda now, cam, u: BLIND if cam == 1 else GOOD}


def states(seen, t0, t1=1e9):
  return {(s, r) for t, s, r, _ in seen if t0 <= t < t1}


def first_free(seen, t0=1.0):
  return next((t for t, s, _, _ in seen if t >= t0 and s == "free"), None)


@pytest.mark.parametrize("side", SIDES)
@pytest.mark.parametrize("core", CORES)
def test_covered_beside_a_car_and_the_pod_says_so_is_never_free_again(side, core):
  seen, d = scene(side, core, pod="true")
  assert states(seen, 1.0, 4.0) == {("occupied", "none")} and states(seen, 4.6) == {("unknown", "noView")}
  assert first_free(seen) is None and d.vanished_ns[side] == pytest.approx(U.T0 + 2.0 * S, abs=0.2 * S)
  assert {x for t, _, _, x in seen if 1.0 <= t < 3.9} == {"alive"} and {x for t, _, _, x in seen if t > 4.6} == {"none"}


@pytest.mark.parametrize("side", SIDES)
@pytest.mark.parametrize("core", CORES)
@pytest.mark.parametrize("per_frame", [False, True])
def test_without_statements_free_waits_the_hold_after_the_last_sighting(side, core, per_frame):
  """development trees today.  After the hold the side reads `free` with the car still there: the documented gap, marked `assumed`."""
  seen, _ = scene(side, core, per_frame=per_frame)
  assert states(seen, 4.6, FREE_AGAIN_S - 0.2) == {("occupied", "noView")}
  assert FREE_AGAIN_S - 0.2 <= first_free(seen) <= FREE_AGAIN_S + 0.3
  assert {x for t, _, _, x in seen if t > 1.0} == {"assumed"}


@pytest.mark.parametrize("core", CORES)
def test_a_pod_that_wrongly_reports_a_good_view_gets_three_seconds(core):
  seen, _ = scene("left", core, secs=7.0, pod="wrong")
  assert 4.8 <= first_free(seen) <= 5.3 and states(seen, 4.6, 4.8) == {("occupied", "noView")}


@pytest.mark.parametrize("core", CORES)
def test_covered_from_the_start_is_never_free(core):
  seen, _ = scene("right", core, secs=6.0, pod="covered from the start")
  assert first_free(seen, 0.0) is None and ("unknown", "noView") not in states(seen, 1.0, 1.9)      # `occupied` is not touched
  assert states(seen, 1.0, 3.9) == {("occupied", "none")}


@pytest.mark.parametrize("core", CORES)
def test_after_the_cover_comes_off_free_needs_three_seconds_of_good_view(core):
  seen, _ = scene("left", core, secs=12.5, pod="true", uncover_s=8.0)
  assert 10.9 <= first_free(seen) <= 11.6


@pytest.mark.parametrize("core", CORES)
def test_a_car_that_drives_away_leaves_no_memory(core):
  seen, d = scene("left", core, secs=6.0, leaves=True)
  assert ("occupied", "none") in states(seen, 0.6, 2.0) and first_free(seen, 2.0) < 5.0 and "left" not in d.vanished_ns


@pytest.mark.parametrize("side", SIDES)
@pytest.mark.parametrize("core", CORES)
def test_the_same_road_user_seen_again_cancels_the_wait(monkeypatch, side, core):
  """unseen for 2.6 s (so it counts as vanished), seen again, drives away: no wait left over.  The hold is made long to show it."""
  monkeypatch.setattr(sight, "VANISH_UNSEEN_NS", 30 * S)
  seen, d = scene.__wrapped__(side, core, secs=11.0, again_s=4.6)
  assert ("occupied", "noView") in states(seen, 4.3, 4.6) and ("occupied", "none") in states(seen, 4.7, 5.5)
  assert first_free(seen, 4.6) < 10.0 and side not in d.vanished_ns


@pytest.mark.parametrize("side", SIDES)
@pytest.mark.parametrize("core", CORES)
def test_another_road_user_does_not_cancel_the_wait(monkeypatch, side, core):
  """the hold is made long and the run goes past the end of the covered car's track: only its own return could end the wait."""
  monkeypatch.setattr(sight, "VANISH_UNSEEN_NS", 30 * S)
  seen, d = scene.__wrapped__(side, core, secs=9.0, other=True)
  assert [t for t in d.output.tracks if t.x < -8.0] and not [t for t in d.output.tracks if t.x >= -8.0], "only the second car is still tracked"
  assert states(seen, 4.6) == {("occupied", "noView")} and side in d.vanished_ns


@pytest.mark.parametrize("side", SIDES)
@pytest.mark.parametrize("core", CORES)
def test_a_track_that_drifts_out_unseen_does_not_cancel_the_wait(monkeypatch, side, core):
  """the car was last seen beside us, moving back: its prediction leaves the zone later, but nobody has seen it leave.  The hold is made long."""
  monkeypatch.setattr(sight, "VANISH_UNSEEN_NS", 30 * S)
  seen, d = scene.__wrapped__(side, core, secs=5.0, drift=DRIFT_MPS)
  assert any(t.x < -8.0 for t in d.output.tracks), "the prediction has left the zone (its front behind it), the track is still there"
  assert states(seen, 4.6) == {("occupied", "noView")} and side in d.vanished_ns


@pytest.mark.parametrize("core", CORES)
def test_strict_without_statements_is_never_free(core):
  seen, _ = scene("left", core, strict=True)
  assert first_free(seen, 0.0) is None and {x for _, _, _, x in seen} == {"none"}
  assert ("occupied", "none") in states(seen, 1.0, 3.9) and states(seen, 4.6) == {("unknown", "noView")}


def test_no_view_resets_nothing():
  """the same run with and without the gate: the tracks and every `occupied` are the same, and there is no warm-up after a `noView`."""
  a, da = scene("left", strict=True, secs=6.0)
  b, db = scene("left", pod="wrong", secs=6.0)
  assert [t for t, s, r, _ in a if (s, r) == ("occupied", "none")] == [t for t, s, r, _ in b if (s, r) == ("occupied", "none")]
  assert not any(r == "warmup" for t, _, r, _ in a if t > 1.0) and da.ready_since["left"] == db.ready_since["left"]


@pytest.mark.parametrize("side", SIDES)
@pytest.mark.parametrize("core", CORES)
@pytest.mark.parametrize("per_frame", [False, True])
def test_a_core_dropped_beside_a_car_does_not_forget_it(side, core, per_frame):
  """the core goes 1 s after the last sighting, while the zone still reads occupied: the wait is that of a vanished road user."""
  seen, d = scene(side, core, per_frame=per_frame, fault_s=3.0)
  assert d.counters.core_errors == 1 and ("unknown", "fault") in states(seen, 3.0, 3.2)
  assert FREE_AGAIN_S - 0.2 <= first_free(seen) <= FREE_AGAIN_S + 0.3


@pytest.mark.parametrize("state,reason,kept", [("occupied", None, True), ("unknown", "hidden", True), ("unknown", "warmup", False),
                                               ("free", None, False)])
def test_what_a_dropped_core_leaves_behind(state, reason, kept):
  d = U.new_daemon()
  d.output, d.valid_ns = NS(zones={"left": NS(state=state, unknown_reason=reason)}), 50 * S
  d._drop_core(clear_input=False)
  assert d.carried_ns == ({"left": 50 * S} if kept else {})


def test_the_wait_ends_once_it_is_waited_out():
  """after that a suspect picture is no reason to start it again, nor is a core that still reports the old sighting."""
  d = U.new_daemon()
  d.sight = sight.Sight(False)
  for cam in (0, 1):
    for k in range(12):
      said(d.sight, cam=cam, t=100 * S + k * S // 2)
  now = 100 * S + 11 * S // 2
  assert d._sight_gate("left", "free", None, NS(vanished_t=100.0), now, now)[1] == "free" and not d.vanished_ns
  for cam in (0, 1):
    said(d.sight, cam=cam, t=now + 1, suspect=True)
  assert d._sight_gate("left", "free", None, NS(vanished_t=100.0), now + 1, now + 1)[1] == "free"
  assert d._sight_gate("left", "free", None, NS(vanished_t=105.6), now + 1, now + 1)[1] == "unknown"      # a newer one still counts


# ======================================================================================== sight.py
def said(s, side="left", cam=0, t=100 * S, parts="ok", source=sight.BASIC, suspect=False):
  p = {"ok": (sight.OK,) * 3, "blind": (sight.OK, sight.BLIND, sight.OK), "unjudged": (sight.OK, sight.UNJUDGED, sight.OK)}[parts]
  return s.add(sight.Statement(side, cam, t, source, p, suspect=suspect))


def test_lenient_excuses_only_the_missing_ability():
  now = 100 * S
  assert sight.Sight(False).side("left", [0, 1], now) == "assumed" and sight.Sight(True).side("left", [0, 1], now) == "none"
  assert sight.Sight(False).side("left", [], now) == "none"
  s = sight.Sight(False)
  said(s, cam=0)
  assert s.side("left", [0, 1], now) == "assumed"                    # one camera can say, one cannot
  s.declare("left", 1)
  assert s.side("left", [0, 1], now) == "none"                       # able and silent
  said(s, cam=1)
  assert s.side("left", [0, 1], now) == "alive"
  assert s.side("left", [0, 1], now + sight.LIFE_NS) == "alive" and s.side("left", [0, 1], now + sight.LIFE_NS + 1) == "none"
  assert s.side("left", [0, 1], now - sight.FUTURE_NS - 1) == "none"


@pytest.mark.parametrize("cam", [0, 1])
def test_one_blind_camera_blinds_the_side_and_nobody_overrules_it(cam):
  s = sight.Sight(False)
  said(s, cam=0)
  said(s, cam=1)
  said(s, cam=cam, source=sight.ML, parts="blind", t=101 * S)
  assert s.side("left", [0, 1], 101 * S) == "none"
  said(s, cam=cam, t=101 * S)                                        # the required source says ok: that does not undo a `blind`
  assert s.side("left", [0, 1], 101 * S) == "none"


def test_what_is_not_a_statement_counts_as_none():
  s = sight.Sight(True)
  good = dict(side="left", cam=0, picture_ns=100 * S)
  for bad in (dict(side="up"), dict(cam="0"), dict(picture_ns=float("nan")), dict(picture_ns=0), dict(source="guess"), dict(parts=(sight.OK,) * 2),
              dict(parts=("fine",) * 3), dict(parts=None)):
    assert not s.add(sight.Statement(**{**good, **bad})), bad
  assert not s.add(None) and not s.able
  assert s.add(sight.Statement(**good)) and not s.add(sight.Statement(**good))      # not a newer picture
  assert said(s, parts="unjudged", t=101 * S) and s.side("left", [0], 101 * S) == "none"


def test_the_three_seconds_start_again_with_a_suspect_picture_and_after_a_gap():
  s = sight.Sight(False)
  gone = 100 * S
  for k in range(12):
    said(s, t=gone + k * S // 2)
  now = gone + 11 * S // 2
  assert s.withholds_free("left", [0], now, now, gone) == ("alive", False)
  assert s.withholds_free("left", [0], now, gone + 3 * S - 1, gone)[1] and not s.withholds_free("left", [0], now, gone + 3 * S, gone)[1]
  said(s, t=now + 1, suspect=True)
  assert s.withholds_free("left", [0], now + 1, now + 1, gone) == ("alive", True)
  said(s, t=now + 10 * S)
  assert s.good_since[("left", 0)] == now + 10 * S


def test_the_gate_only_ever_turns_free_into_unknown():
  d = U.new_daemon()
  reasons = [None, "stale", "warmup", "hidden", "occluded", "noEvidence", "uncalibrated"]
  for strict, vanished, state, reason in itertools.product((False, True), (None, 99.0), ("free", "occupied", "unknown"), reasons):
    if (state == "unknown") != (reason is not None):
      continue
    d.sight, d.vanished_ns = sight.Sight(strict), {}
    zo = SideZoneOut("left", state, 0.5, False, (), reason, "rect", False, vanished_t=vanished)
    _, out_state, out_reason = d._sight_gate("left", state, reason, zo, 100 * S, 100 * S)
    if out_state == "free":
      assert state == "free" and not strict and vanished is None
    if state == "occupied" or (state == "unknown" and reason not in ("noEvidence", "occluded")):
      assert (out_state, out_reason) == (state, reason)
    elif (out_state, out_reason) != (state, reason):
      assert (out_state, out_reason) == ("unknown", "noView")


def test_the_memory_of_the_daemon_outlives_the_core():
  d = U.new_daemon()
  d.sight = sight.Sight(False)
  zo = NS(vanished_t=99.0)
  assert d._sight_gate("left", "free", None, zo, 100 * S, 100 * S)[1] == "unknown"
  d.output = NS(zones={"left": NS(state="free", unknown_reason=None, vanished_t=99.0)})
  d._drop_core(clear_input=False)
  assert d._sight_gate("left", "free", None, NS(vanished_t=None), 101 * S, 101 * S)[1] == "unknown"      # a new core knows nothing of it
  later = 99 * S + sight.VANISH_UNSEEN_NS
  assert d._sight_gate("left", "free", None, None, later - 1, later - 1)[1] == "unknown"
  assert d._sight_gate("left", "free", None, None, later, later)[1] == "free"


def test_each_side_keeps_its_own_vanished_road_user():
  d = U.new_daemon()
  d.sight = sight.Sight(False)
  assert d._sight_gate("left", "free", None, NS(vanished_t=99.0), 100 * S, 100 * S)[1] == "unknown"
  assert d._sight_gate("right", "free", None, NS(vanished_t=None), 100 * S, 100 * S)[1] == "free"


def test_the_start_up_warning_says_what_the_hook_does():
  """an `assumed` free holds the automatic change, and only with blockLaneChange on: with it off the pods give no input at all."""
  from openpilot.starpilot.sidepod import blindspot
  assert "with blockLaneChange on" in podtrackd.SIGHT_WARNING and "releases no automatic lane change" in podtrackd.SIGHT_WARNING
  zone = NS(state="free", reason="none", calibrationMeasured=True, verdictTimeNs=100 * S, sight="assumed")
  sm = type("SM", (dict,), {"logMonoTime": {"podTracks": 100 * S}})(podTracks=NS(left=zone, right=zone))
  on, off = (blindspot.PodBlindspot(None, read=lambda _p, v=v: v, boot_clock=lambda: 100 * S).sample(sm, 100 * S) for v in (True, False))
  assert on == (blindspot.NO_VIEW,) * 2 and off is None


@pytest.mark.parametrize("core", CORES)
@pytest.mark.parametrize("hold_s", [7, 10])
def test_the_length_of_the_hold_is_one_edit(monkeypatch, core, hold_s):
  monkeypatch.setattr(sight, "VANISH_UNSEEN_NS", hold_s * S)
  seen, _ = scene.__wrapped__("left", core, secs=COVER_S + hold_s + 1.0)
  assert COVER_S + hold_s - 0.2 <= first_free(seen) <= COVER_S + hold_s + 0.3


@pytest.mark.parametrize("mode, warned", [("old", False), ("shadow", False), ("new", True)])
def test_the_new_tracker_mode_says_it_has_no_memory_of_vanished_road_users(monkeypatch, mode, warned):
  from openpilot.starpilot.sidepod.podlog.log import podlog
  from openpilot.starpilot.sidepod.track.world import wiring
  said = []
  monkeypatch.setattr(wiring, "make_wiring", lambda mode, **kw: None)
  monkeypatch.setattr(podlog, "warning", lambda text, *a: said.append(text))
  U.new_daemon().set_tracker_mode(mode)
  assert (podtrackd.WORLD_MEMORY_WARNING in said) is warned


def test_a_release_is_strict_and_a_development_tree_is_lenient(tmp_path):
  assert not sight.strict_mode(tmp_path, {}) and sight.strict_mode(tmp_path, {"PODTRACKD_SIGHT": "strict"})
  assert sight.strict_mode(tmp_path, {"PODTRACKD_SIGHT": "anything else"})
  (tmp_path / release.RELEASE_FILE).write_text("{}")
  assert sight.strict_mode(tmp_path, {}) and sight.strict_mode(tmp_path, {"PODTRACKD_SIGHT": "lenient"})


# ======================================================================================== the display
def shown(state, reason="none", sighted="none", screen=None):
  from openpilot.starpilot.sidepod import calibration_display as D
  from openpilot.starpilot.sidepod.tests import test_calibration_display as T
  tracks = T.tracks_message(left=state, left_reason=reason)
  tracks.left.sight = sighted
  status = T.one(T.run([T.link_pod()], [T.cal_pod()], tracks))
  return status, D.present(status, screen or D.SCREENS[-1])


def test_no_view_is_an_unavailable_tile_and_never_green():
  from openpilot.starpilot.sidepod import calibration_display as D, zone_display as ZD
  status, big = shown("unknown", "noView")
  assert (status.colour, status.row, status.text) == (D.GRAY, 22, D.NO_VIEW_TEXT) and big.zone == ZD.UNAVAILABLE and len(D.NO_VIEW_TEXT) <= 28
  assert shown("unknown", "noView", screen="compact")[1].line is None


def test_assumed_is_said_in_the_debug_line_only():
  from openpilot.starpilot.sidepod import calibration_display as D
  plain, _ = shown("free", sighted="alive")
  marked, _ = shown("free", sighted="assumed")
  assert (marked.colour, marked.row, marked.zone) == (plain.colour, plain.row, plain.zone) == (D.GREEN, 19, plain.zone)
  assert marked.text == D.SIGHT_TEXT and plain.text is None
  assert shown("free", sighted="assumed", screen="compact")[1].line is None


def test_the_published_zone_states_its_sight():
  a, _ = scene("left", secs=2.0)
  b, _ = scene("left", secs=2.0, pod="wrong")
  assert a[-1][3] == "assumed" and b[-1][3] == "alive" and a[-1][1:3] == b[-1][1:3] == ("occupied", "none")


def test_the_hook_holds_only_the_automatic_change_on_no_view():
  from openpilot.starpilot.sidepod import blindspot
  zone = NS(state="unknown", reason="noView", calibrationMeasured=True, verdictTimeNs=0)
  assert blindspot.side_block(zone, 100 * S) == blindspot.NO_VIEW
