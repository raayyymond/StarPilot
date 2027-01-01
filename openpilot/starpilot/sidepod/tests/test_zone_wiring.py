"""The zone tile's way from the messages to a screen: status, presentation and the live source's memory. All values made up."""
import inspect
from dataclasses import replace
from types import SimpleNamespace as NS

import pytest

from openpilot.starpilot.sidepod import blindspot, preferences, stock_api
from openpilot.starpilot.sidepod import calibration_display as D
from openpilot.starpilot.sidepod.tests.test_calibration_display import (BOOT, NOW, ROWS, cal_message, cal_pod, left_case, link_message, link_pod, run,
                                                                        tracks_message)

MS = 1_000_000


def both(tracks=None, **kw):
  return run([link_pod(), link_pod("right", 1)], [cal_pod(), cal_pod("right", 1)], tracks, **kw)


def zones(pair):
  return [s.zone for s in pair]


def live_source(**kw):
  """a live source on the boot clock the made-up verdict times are stamped on"""
  return D.LiveSource(None, boot_clock=lambda: BOOT, **kw)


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


@pytest.mark.parametrize("age,expected", [(0, "free"), (300 * MS, "free"), (301 * MS, "unavailable")])
def test_a_tracker_message_older_than_the_hook_believes_is_not_believed(age, expected):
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
  source, now = live_source(), [NOW]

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


@pytest.mark.parametrize("state", ["free", "occupied", "unknown"])
def test_screen_and_hook_never_disagree_over_the_ages(state):
  """a side reads free (blank) exactly while the hook does not hold it: every message age and verdict age around both limits, on the live path of each."""
  ages = [*range(0, 700, 20), 299, 300, 301, 399, 400, 401]
  good = stamped(0)
  for message_ms in ages:
    for verdict_ms in ages:
      tracks = stamped(verdict_ms * MS, state, state)
      for z in (tracks.left, tracks.right):
        z.sight = "alive"
      hook = blindspot.PodBlindspot(None, read=lambda _p: True, boot_clock=lambda: BOOT)
      for msg, stamp in ((good, NOW - message_ms * MS), (tracks, NOW - message_ms * MS)):     # a usable message first: the side is watched
        msg.left.sight = msg.right.sight = "alive"
        sm = type("SM", (dict,), {"logMonoTime": {"podTracks": stamp}})(podTracks=msg)
        blocks = hook.sample(sm, stamp if msg is good else NOW)
      screen = D.sides(True, D.Observed(link_message([link_pod(), link_pod("right", 1)]), NOW),
                       D.Observed(cal_message([cal_pod(), cal_pod("right", 1)]), NOW), D.Observed(tracks, NOW - message_ms * MS), NOW, BOOT)
      fresh = message_ms <= 300 and verdict_ms <= 400
      assert [s.zone == "free" for s in screen] == [b is False for b in blocks] == [fresh and state == "free"] * 2, (message_ms, verdict_ms)


def unstated(state):
  tracks = tracks_message(left=state, right=state)
  tracks.left.verdictTimeNs = tracks.right.verdictTimeNs = 0
  return tracks


@pytest.mark.parametrize("boot", [BOOT, None])
def test_a_free_that_cannot_be_judged_is_never_believed(boot):
  """no time stated, or no boot clock: the hook holds such a side, so the screen must not leave it blank"""
  for tracks in (unstated("free"), stamped(0)) if boot is None else (unstated("free"),):
    assert blindspot.side_block(tracks.left, boot) is not False
    assert zones(pair_of(tracks, boot=boot)) == ["unavailable"] * 2


@pytest.mark.parametrize("boot", [BOOT, None])
def test_an_occupied_that_states_no_time_still_shows_as_the_hook_still_blocks(boot):
  tracks = unstated("occupied")
  assert blindspot.side_block(tracks.left, boot) is True
  assert zones(pair_of(tracks, boot=boot)) == ["occupied"] * 2


@pytest.mark.parametrize("age,expected", [(0, "none"), (2 * 1_000_000_000, "unavailable")])
def test_live_source_judges_the_verdict_on_its_own_boot_clock(monkeypatch, age, expected):
  monkeypatch.setattr(preferences, "enabled", lambda params: True)
  source, sm = D.LiveSource(None, boot_clock=lambda: BOOT), SM()
  sm.put("podLinkState", link_message([link_pod(), link_pod("right", 1)]), NOW)
  sm.put("podCalibration", cal_message([cal_pod(), cal_pod("right", 1)]), NOW)
  sm.put("podTracks", stamped(age), NOW)
  assert zones(source.sides(sm, NOW)) == [expected] * 2


def test_live_source_by_default_reads_the_boot_clock(monkeypatch):
  default = inspect.signature(D.LiveSource).parameters["boot_clock"].default       # by name: test_podtrackd_publish_path reloads blindspot
  assert (default.__module__, default.__qualname__) == (blindspot.__name__, "boot_ns")
  monkeypatch.setattr(preferences, "enabled", lambda params: True)
  for age, expected in ((0, "none"), (2 * 1_000_000_000, "unavailable")):
    sm, now_boot = SM(), blindspot.boot_ns()
    tracks = tracks_message()
    tracks.left.verdictTimeNs = tracks.right.verdictTimeNs = now_boot - age
    sm.put("podLinkState", link_message([link_pod(), link_pod("right", 1)]), NOW)
    sm.put("podCalibration", cal_message([cal_pod(), cal_pod("right", 1)]), NOW)
    sm.put("podTracks", tracks, NOW)
    assert zones(D.LiveSource(None).sides(sm, NOW)) == [expected] * 2


@pytest.mark.parametrize("name", ["podLinkState", "podCalibration", "podTracks"])
def test_an_invalid_message_is_not_read(name):
  sm = SM()
  sm.put("podLinkState", link_message([link_pod(), link_pod("right", 1)]), NOW)
  sm.put("podCalibration", cal_message([cal_pod(), cal_pod("right", 1)]), NOW)
  sm.put("podTracks", tracks_message(), NOW)
  assert zones(D.sides_from_sm(True, sm, NOW, BOOT)) == ["free", "free"]
  sm.valid[name] = False
  assert D.read_sm(sm, NOW)[["podLinkState", "podCalibration", "podTracks"].index(name)] is None
  if name == "podLinkState":
    assert zones(D.sides_from_sm(True, sm, NOW, BOOT)) == ["none", "none"]
  if name == "podTracks":
    assert zones(D.sides_from_sm(True, sm, NOW, BOOT)) == ["unavailable", "unavailable"]


# ---- a pod known since the feature went on and lost ----------------------------------------------------------------------------------

LOST_AT = (100, 400, 500, 600, 1_000, 1_500, 2_900, 3_000, 3_100, 6_000, 60_000)          # ms after the pod or its messages went


@pytest.fixture
def drive(monkeypatch):
  """A live source fed like a car: `how` says what became of the left (or every) pod."""
  state = {"enabled": True}
  monkeypatch.setattr(preferences, "enabled", lambda params: state["enabled"])
  source, sm = live_source(), SM()

  def step(at_ms, how="ok", pods=("left", "right"), blinkers=(False, False)):
    now = NOW + at_ms * MS
    linked = [link_pod(side, i) for i, side in enumerate(("left", "right")) if side in pods and not (how == "unplugged" and side == "left")]
    calibrated = [cal_pod(side, i) for i, side in enumerate(("left", "right")) if side in pods and not (how == "unplugged" and side == "left")]
    if how != "everything dead":
      if how != "link daemon dead":
        sm.put("podLinkState", link_message(linked), now, valid=how != "invalid")
      sm.put("podCalibration", cal_message(calibrated), now, valid=how != "invalid")
      sm.put("podTracks", tracks_message(), now, valid=how != "invalid")
    sm.put("carState", NS(leftBlinker=blinkers[0], rightBlinker=blinkers[1], vEgo=20.0), now)
    return source.sides(sm, now)

  def healthy(until_ms=2_000, pods=("left", "right")):
    for at in range(0, until_ms + 1, 100):
      pair = step(at, pods=pods)
    return pair
  return NS(step=step, healthy=healthy, state=state, source=source)


@pytest.mark.parametrize("how", ["unplugged", "invalid", "link daemon dead", "everything dead"])
def test_a_lost_pod_reads_unavailable_and_never_blank_again(drive, how):
  assert zones(drive.healthy()) == ["none", "none"]
  # messages that stop keep their last content until they are too old: the zone for 0.5 s
  fresh_until = 500 if how in ("link daemon dead", "everything dead") else 0
  for after in LOST_AT:
    at = 2_000 + after
    for t in range(at - 100, at + 1, 100):
      pair = drive.step(t, how)
    if how == "link daemon dead" and after <= 3_000:
      continue                                    # the other two daemons still speak of a connected pod; the link is not yet stale
    if after > fresh_until:
      assert pair[0].zone == "unavailable", (how, after)
      assert D.present(pair[0], "compact").slot == "unavailable"
  left = pair[0]
  assert left.colour == D.GRAY and left.percent is None and not left.pod_known             # the icon is unchanged
  assert D.present(left, "large").zone == D.present(left, "starport").zone == "unavailable"


@pytest.mark.parametrize("how", ["unplugged", "invalid", "link daemon dead", "everything dead"])
def test_a_side_that_never_had_a_pod_stays_blank(drive, how):
  pair = drive.healthy(pods=("left",))
  assert pair[1].zone == "none"
  for after in LOST_AT:
    pair = drive.step(2_000 + after, how, pods=("left",))
    assert pair[1].zone == "none" and D.present(pair[1], "compact").slot == "none", (how, after)


def test_a_lost_side_gets_the_advisory_like_any_unavailable_one(drive):
  drive.healthy()
  assert zones(drive.step(2_100, "unplugged", blinkers=(True, False))) == ["advisory", "none"]


def test_a_pod_that_comes_back_is_believed_again(drive):
  drive.healthy()
  assert drive.step(2_100, "unplugged")[0].zone == "unavailable"
  for at in range(2_200, 4_000, 100):
    pair = drive.step(at)
  assert zones(pair) == ["none", "none"]


def test_switching_the_feature_off_forgets_the_lost_pod(drive):
  drive.healthy()
  assert drive.step(2_100, "unplugged")[0].zone == "unavailable"
  drive.state["enabled"] = False
  assert drive.step(3_200, "unplugged") == ()
  drive.state["enabled"] = True
  assert zones(drive.step(4_300, "unplugged")) == ["none", "none"]


def test_the_slot_of_each_status():
  free, occupied = both()[0], both(tracks_message(left="occupied"))[0]
  assert [D.present(s, "compact").slot for s in (free, occupied)] == ["none", "occupied"]
  calibrating = left_case(status="calibrating", progress=40, tracks=tracks_message(left="occupied"))[0]
  assert calibrating.zone == "none" and D.present(calibrating, "compact").slot == "unavailable"
  assert D.present(run([], [])[0], "compact").slot == "none"


# ---- pods saved from earlier (a pod already dead when the UI starts) ------------------------------------------------------------------

def feed(source, at_ms, pods=(), cal_sides=None, link_sides=None, reasons=()):
  """One step with the pods of the given slots; a side None / absent = not decided yet (the message says nothing)."""
  now, sm = NOW + at_ms * MS, SM()
  cal_sides, link_sides = cal_sides or {}, link_sides or {}
  sm.put("podLinkState", link_message([link_pod(link_sides.get(i, "unassigned"), i) for i in pods]), now)
  sm.put("podCalibration", cal_message([cal_pod(cal_sides.get(i, "unassigned"), i, reasons=list(reasons)) for i in pods]), now)
  sm.put("podTracks", tracks_message(), now)
  return source.sides(sm, now)


def slots(pair):
  return [D.present(status, "compact").slot for status in pair]


@pytest.fixture
def switch(monkeypatch):
  state = {"enabled": True}
  monkeypatch.setattr(preferences, "enabled", lambda params: state["enabled"])
  return state


@pytest.mark.parametrize("saved,expected", [
  ((("PODA", "left"),), ["unavailable", "none"]),
  ((("PODA", "right"),), ["none", "unavailable"]),
  ((("PODA", "left"), ("PODB", "right")), ["unavailable", "unavailable"]),
  ((("PODA", ""),), ["none", "none"]),                       # the saved side is not known: no side is claimed
  ((), ["none", "none"])])
def test_a_pod_already_dead_at_start_is_known_from_the_saved_list(switch, saved, expected):
  source = live_source(saved_pods=lambda: saved)
  for at in (0, 100, 5_000, 60_000):
    pair = feed(source, at)
    assert zones(pair) == expected and slots(pair) == expected, at
    assert [status.colour for status in pair] == [D.GRAY, D.GRAY]


def test_the_saved_list_is_read_once_until_the_feature_goes_off(switch):
  reads = []
  source = live_source(saved_pods=lambda: reads.append(1) or (("PODA", "left"),))
  for at in range(0, 3_000, 100):
    feed(source, at)
  assert len(reads) == 1
  switch["enabled"] = False
  assert feed(source, 4_100) == ()
  switch["enabled"] = True
  assert zones(feed(source, 5_200)) == ["unavailable", "none"] and len(reads) == 2


def test_a_saved_list_that_cannot_be_read_costs_only_the_seeding(switch):
  source = live_source(saved_pods=lambda: 1 / 0)
  assert zones(feed(source, 0)) == ["none", "none"]
  assert zones(feed(source, 100, pods=(0,), cal_sides={0: "left"}))[0] != "unavailable"
  assert zones(feed(source, 200))[0] == "unavailable"


def test_the_surfaces_source_is_given_the_saved_list(switch, monkeypatch):
  monkeypatch.setattr(stock_api, "ui_saved_pods", lambda params: (("PODA", "right"),))
  assert zones(feed(stock_api.ui_live_source(None), 0)) == ["none", "unavailable"]


# ---- the memory follows the pod's serial -------------------------------------------------------------------------------------------

@pytest.mark.parametrize("says", ["cal_sides", "link_sides"])
def test_a_single_right_pod_first_seen_in_slot_0_frees_the_left_side_once_decided(switch, says):
  source = live_source()
  first = feed(source, 0, pods=(0,))
  assert [status.pod_known for status in first] == [True, False]        # by its slot it is the left one so far
  pair = feed(source, 100, pods=(0,), **{says: {0: "right"}})
  assert pair[0].zone == "none" and slots(pair)[0] == "none"
  gone = feed(source, 200)
  assert zones(gone) == ["none", "unavailable"]


def test_a_single_pod_lost_before_its_side_is_decided_leaves_the_slot_side_amber(switch):
  source = live_source()
  feed(source, 0, pods=(0,))
  assert zones(feed(source, 100)) == ["unavailable", "none"]


def test_a_saved_side_is_not_moved_by_the_slot_the_pod_comes_back_in(switch):
  """a stored left pod reappears in the second slot, side not yet decided, and is lost: the saved side is a stated one"""
  source = live_source(saved_pods=lambda: (("POD1", "left"),))
  assert feed(source, 0, pods=(1,))[0].zone == "unavailable"
  assert zones(feed(source, 100)) == ["unavailable", "none"]


@pytest.mark.parametrize("says", ["cal_sides", "link_sides"])
def test_the_slot_guess_after_a_decided_side_moves_nothing(switch, says):
  """the side is decided again at every link-up: until then the slot's side shows, which must not blank the decided one"""
  source = live_source()
  feed(source, 0, pods=(0,), **{says: {0: "right"}})
  again = feed(source, 100, pods=(0,))                                   # slot 0 again, side not yet decided
  assert again[1].zone == "unavailable" and not again[1].pod_known
  assert zones(feed(source, 200)) == ["none", "unavailable"]


def test_a_pod_that_changes_sides_leaves_its_old_side_unless_another_pod_was_there(switch):
  source = live_source()
  feed(source, 0, pods=(0,), cal_sides={0: "left"})
  feed(source, 100, pods=(0,), cal_sides={0: "right"})
  assert zones(feed(source, 200)) == ["none", "unavailable"]
  source = live_source(saved_pods=lambda: (("OTHER", "left"),))
  feed(source, 0, pods=(0,), cal_sides={0: "left"})
  feed(source, 100, pods=(0,), cal_sides={0: "right"})
  assert zones(feed(source, 200)) == ["unavailable", "unavailable"]


def test_two_pods_are_unaffected_by_the_serials(switch):
  source = live_source()
  feed(source, 0, pods=(0, 1))
  feed(source, 100, pods=(0, 1), cal_sides={0: "left", 1: "right"})
  assert zones(feed(source, 200)) == ["unavailable", "unavailable"]
  source = live_source()                                             # fitted the other way round than their slots
  feed(source, 0, pods=(0, 1))
  feed(source, 100, pods=(0, 1), cal_sides={0: "right", 1: "left"})
  assert zones(feed(source, 200)) == ["unavailable", "unavailable"]


def test_a_side_conflict_still_errs_to_amber(switch):
  source = live_source()
  conflict = feed(source, 0, pods=(0,), cal_sides={0: "left"}, reasons=["sideConflict"])
  assert zones(conflict) == ["unavailable", "unavailable"]
  feed(source, 100, pods=(0,), cal_sides={0: "left"})
  assert zones(feed(source, 200)) == ["unavailable", "unavailable"]
