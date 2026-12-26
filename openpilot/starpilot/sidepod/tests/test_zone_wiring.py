"""The zone tile's way from the messages to a screen: status, presentation and the live source's memory. All values made up."""
from dataclasses import replace
from types import SimpleNamespace as NS

import pytest

from openpilot.starpilot.sidepod import blindspot, preferences
from openpilot.starpilot.sidepod import calibration_display as D
from openpilot.starpilot.sidepod.tests.test_calibration_display import (NOW, ROWS, cal_message, cal_pod, left_case, link_message, link_pod, run,
                                                                        tracks_message)

MS = 1_000_000


def both(tracks=None, **kw):
  return run([link_pod(), link_pod("right", 1)], [cal_pod(), cal_pod("right", 1)], tracks, **kw)


def zones(pair):
  return [s.zone for s in pair]


def test_each_side_takes_its_own_zone():
  assert zones(both()) == ["free", "free"]
  assert zones(both(tracks_message(left="occupied"))) == ["occupied", "free"]
  assert zones(both(tracks_message(right="unknown", right_reason="warmup"))) == ["free", "unavailable"]


@pytest.mark.parametrize("tracks", [tracks_message(left="unknown", left_reason="hidden"), tracks_message(measured=False),
                                    tracks_message(range_covers=False), tracks_message(stale_mask=2), False])
def test_doubt_is_unavailable(tracks):
  assert both(tracks)[0].zone == "unavailable"


def test_a_warning_is_believed_with_a_camera_down_but_free_is_not():
  assert left_case({"faultBits": 1}, tracks=tracks_message(left="occupied"))[0].zone == "occupied"
  assert left_case({"faultBits": 1})[0].zone == "unavailable"


@pytest.mark.parametrize("age,expected", [(0, "free"), (500 * MS, "free"), (501 * MS, "unavailable")])
def test_a_tracker_message_older_than_half_a_second_is_not_believed(age, expected):
  pair = both(tracks_age=age)
  assert pair[0].zone == expected and pair[0].row == 19          # the icon keeps its own, longer limit


def test_gray_is_decided_by_the_pod_not_by_the_colour():
  unseen = both(tracks_message(left="unknown", left_reason="noEvidence"))[0]
  assert unseen.colour == D.GRAY and unseen.zone == "unavailable"
  nothing = run([], [])[0]
  assert nothing.colour == D.GRAY and nothing.zone == "none"
  assert [s.zone for s in run(None, None)] == ["none", "none"]


def test_calibrating_shows_no_tile_and_a_side_conflict_does():
  assert left_case(status="calibrating", progress=40)[0].zone == "none"
  pair = run([link_pod(), link_pod("left", 1)], [cal_pod(reasons=["sideConflict"]), cal_pod("left", 1, reasons=["sideConflict"])],
             tracks_message(left="occupied"))
  assert zones(pair) == ["unavailable", "unavailable"]


@pytest.mark.parametrize("name,build", [(row[0], row[1]) for row in ROWS])
def test_no_row_of_the_table_leaves_a_known_pod_blank_without_a_believed_free_or_a_number(name, build):
  for status in build():
    if not status.pod_known:
      assert status.zone == "none", (name, status)
    if status.pod_known and status.percent is None and status.zone in ("none", "free"):
      assert status.zone == "free" and status.row in (14, 15, 16, 17, 19), (name, status)


def test_presentation_carries_the_tile_and_the_words_only_for_an_advisory_on_the_larger_screens():
  free = both()[0]
  assert D.present(free, "large").zone == "none" and D.present(free, "large").notice == ()
  for side, status in zip(("Left", "Right"), both(tracks_message(left="unknown", right="unknown")), strict=True):
    advisory = replace(status, zone="advisory")
    for screen in ("large", "starport"):
      assert D.present(advisory, screen).notice == (f"{side} blind spot unavailable", "Check mirror")
    assert D.present(advisory, "compact").notice == ()
    assert D.present(status, "large").notice == () and D.present(status, "compact").zone == "unavailable"


# ---- the live source --------------------------------------------------------------------------------------------------------------

class SM:
  def __init__(self):
    self.seen, self.alive, self.valid, self.logMonoTime, self.data = {}, {}, {}, {}, {}

  def put(self, name, message, stamp, valid=True):
    self.seen[name], self.alive[name], self.valid[name], self.logMonoTime[name], self.data[name] = True, True, valid, stamp, message

  def __getitem__(self, name):
    return self.data[name]


@pytest.fixture
def live(monkeypatch):
  state = {"enabled": True}
  monkeypatch.setattr(preferences, "enabled", lambda params: state["enabled"])
  source, now = D.LiveSource(None), [NOW]

  def step(tracks=None, blinkers=(False, False), speed=20.0, car_age=0, car_valid=True, dt=100 * MS):
    now[0] += dt
    sm = SM()
    sm.put("podLinkState", link_message([link_pod(), link_pod("right", 1)]), now[0])
    sm.put("podCalibration", cal_message([cal_pod(), cal_pod("right", 1)]), now[0])
    sm.put("podTracks", tracks if tracks is not None else tracks_message(left="unknown", right="unknown"), now[0])
    if speed is not None:
      sm.put("carState", NS(leftBlinker=blinkers[0], rightBlinker=blinkers[1], vEgo=speed), now[0] - car_age, car_valid)
    return zones(source.sides(sm, now[0]))
  return NS(step=step, state=state)


def test_live_source_steadies_the_tile_and_never_hands_out_free(live):
  assert live.step(tracks_message()) == ["none", "none"]
  assert live.step() == ["unavailable", "unavailable"]
  assert [live.step(tracks_message()) for _ in range(10)] == [["unavailable", "unavailable"]] * 10
  assert live.step(tracks_message()) == ["none", "none"]


def test_live_source_reads_the_signal_and_the_speed(live):
  assert live.step(blinkers=(False, True)) == ["unavailable", "advisory"]


@pytest.mark.parametrize("kw", [{"speed": None}, {"car_age": 501 * MS}, {"car_valid": False}, {"speed": 8.0}])
def test_live_source_gives_no_advisory_without_a_current_car_state_or_speed(live, kw):
  assert live.step(blinkers=(True, False), **kw) == ["unavailable", "unavailable"]


def test_feature_off_forgets(live):
  assert live.step(blinkers=(True, False))[0] == "advisory"
  live.state["enabled"] = False
  assert live.step(dt=1_000 * MS) == []                                   # the preference is re-read after a second
  live.state["enabled"] = True
  assert live.step(tracks_message(), dt=1_000 * MS) == ["none", "none"]   # within the memory's gap limit: only the reset clears the hold


# ---- the zone's own verdict time (the boot clock), judged as the lane-change hook judges it ------------------------------------------

BOOT = 9_000 * 1_000_000_000


def stamped(age_ns, left="free", right="free"):
  tracks = tracks_message(left=left, right=right)
  tracks.left.verdictTimeNs = tracks.right.verdictTimeNs = BOOT - age_ns
  return tracks


def pair_of(tracks, boot=BOOT):
  return D.sides(True, D.Observed(link_message([link_pod(), link_pod("right", 1)]), NOW),
                 D.Observed(cal_message([cal_pod(), cal_pod("right", 1)]), NOW), D.Observed(tracks, NOW), NOW, boot)


@pytest.mark.parametrize("state,believed", [("free", "free"), ("occupied", "occupied")])
def test_a_fresh_message_with_an_old_verdict_is_not_believed(state, believed):
  assert zones(pair_of(stamped(0, state, state))) == [believed] * 2
  assert zones(pair_of(stamped(blindspot.VERDICT_MAX_NS, state, state))) == [believed] * 2
  assert zones(pair_of(stamped(blindspot.VERDICT_MAX_NS + 1, state, state))) == ["unavailable"] * 2
  assert zones(pair_of(stamped(-blindspot.STALE_NS - 1, state, state))) == ["unavailable"] * 2       # from the future


def test_without_the_boot_clock_a_stated_verdict_is_not_believed_and_an_unstated_one_goes_by_the_message():
  assert zones(pair_of(stamped(0), boot=None)) == ["unavailable"] * 2
  assert zones(pair_of(tracks_message(), boot=None)) == ["free"] * 2


@pytest.mark.parametrize("age,expected", [(0, "none"), (2 * 1_000_000_000, "unavailable")])
def test_live_source_judges_the_verdict_on_its_own_boot_clock(monkeypatch, age, expected):
  monkeypatch.setattr(preferences, "enabled", lambda params: True)
  source, sm = D.LiveSource(None, boot_clock=lambda: BOOT), SM()
  sm.put("podLinkState", link_message([link_pod(), link_pod("right", 1)]), NOW)
  sm.put("podCalibration", cal_message([cal_pod(), cal_pod("right", 1)]), NOW)
  sm.put("podTracks", stamped(age), NOW)
  assert zones(source.sides(sm, NOW)) == [expected] * 2
