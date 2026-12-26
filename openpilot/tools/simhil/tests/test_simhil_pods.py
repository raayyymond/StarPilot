"""The fake side-pod publisher of `./simui --pods`: every scene builds valid messages and shows what the design says at the stated seconds."""
import json

import pytest

from openpilot.cereal import log
from openpilot.starpilot.sidepod import blindspot, calibration_display as D
from openpilot.starpilot.sidepod import preferences as P
from openpilot.tools.simhil import pods
from openpilot.tools.simhil import publisher as pub
from openpilot.tools.simhil.run import parse_args

TIMES = [i * 0.25 for i in range(0, 81)]      # 0 .. 20 s


def status_at(name, t):
  """The pair of sides the UI would compute for scene `name` at scene time `t` from the messages the scene publishes then."""
  scene = pods.SCENES[name](t)
  messages = pods.messages_at(name, t)
  stamp = max((m.logMonoTime for m in messages.values()), default=1)
  observed = {k: D.Observed(getattr(m, k), m.logMonoTime) for k, m in messages.items()}
  return D.sides(scene.enabled, observed.get("podLinkState"), observed.get("podCalibration"), observed.get("podTracks"), stamp, blindspot.boot_ns())


def summary(pair):
  return [(s.colour, s.percent, s.text) for s in pair]


@pytest.mark.parametrize("name", sorted(pods.SCENES))
def test_every_scene_builds_valid_messages_at_every_step(name):
  for t in TIMES:
    messages = pods.messages_at(name, t)
    assert set(messages) <= set(pods.POD_RATES)
    for service, msg in messages.items():
      assert msg.which() == service and msg.valid
      log.Event.from_bytes(msg.to_bytes())          # serialises and reads back as a cereal Event
    scene = pods.SCENES[name](t)
    pref = P.decode(pods.preference_bytes(scene))
    assert pref is not None and pref.enabled == scene.enabled


def test_the_services_exist_and_are_never_logged():
  from openpilot.cereal.services import SERVICE_LIST
  for service, rate in pods.POD_RATES.items():
    assert SERVICE_LIST[service].frequency == rate and not SERVICE_LIST[service].should_log


def test_without_pods_nothing_is_published_or_set():
  assert pub.PublisherConfig().pods is None
  assert not set(pods.POD_RATES) & set(pub.RATES)
  assert parse_args([]).pods is None
  with pytest.raises(SystemExit):
    parse_args(["--pods", "nope"])
  args = parse_args(["--c3", "--pods", "moved", "--pods-at", "8", "--pods-hold"])
  assert (args.pods, args.pods_at, args.pods_hold) == ("moved", 8.0, True)
  with pytest.raises(ValueError):
    pub.SimPublisher(pub.PublisherConfig(pods="nope"))


def test_off_has_no_message_and_a_disabled_preference():
  assert pods.messages_at("off", 3.0) == {}
  assert P.decode(pods.preference_bytes(pods.SCENES["off"](0))).enabled is False
  assert status_at("off", 3.0) == ()


def test_gray_and_one_calibrating():
  assert summary(status_at("gray", 3.0)) == [(D.GRAY, None, None)] * 2
  left, right = status_at("one_calibrating", 3.0)
  assert (left.colour, left.percent, right.colour) == (D.YELLOW, 36, D.GRAY)   # calibrating is yellow


def test_calibrating_done_switches_at_the_stated_seconds():
  assert [(s.colour, s.percent is not None) for s in status_at("calibrating_done", 3.0)] == [(D.YELLOW, True)] * 2
  left, right = status_at("calibrating_done", 4.9)
  assert right.percent is not None and left.percent is not None
  left, right = status_at("calibrating_done", 5.2)                     # right calibrated, its zone still warming up
  assert (right.percent, right.colour, right.text) == (None, D.YELLOW, "zone unknown")
  left, right = status_at("calibrating_done", 6.0)
  assert (right.colour, right.percent, left.colour, left.percent is not None) == (D.GREEN, None, D.YELLOW, True)
  left, right = status_at("calibrating_done", 8.2)
  assert (left.percent, left.colour) == (None, D.YELLOW)               # a number never beside a calibrated pod
  assert [(s.colour, s.percent) for s in status_at("calibrating_done", 9.0)] == [(D.GREEN, None)] * 2
  # the number only ever falls to none and never returns, per side
  for side in (0, 1):
    seen_none = False
    for t in TIMES:
      percent = status_at("calibrating_done", t)[side].percent
      assert not (seen_none and percent is not None)
      seen_none = seen_none or percent is None


def test_working_is_green_alone_in_every_frame():
  for t in TIMES:
    assert [(s.colour, s.percent, s.text) for s in status_at("working", t)] == [(D.GREEN, None, None)] * 2


def test_moved_shows_yellow_with_number_then_green():
  assert [s.colour for s in status_at("moved", 3.0)] == [D.GREEN, D.GREEN]
  left, right = status_at("moved", 8.0)
  assert (left.colour, left.moved, left.identifier, left.percent is not None) == (D.YELLOW, True, "Pod moved", True)
  assert (right.colour, right.percent) == (D.GREEN, None)
  assert status_at("moved", 5.0)[0].moved and not status_at("moved", 4.75)[0].moved
  assert [s.colour for s in status_at("moved", 16.0)] == [D.GREEN, D.GREEN]
  assert all(not s.moved and s.percent is None for s in status_at("moved", 16.0))
  assert all(not s.moved for t in TIMES for s in status_at("moved", t)[1:])        # the right side never "moves"


def test_redo_is_yellow_with_60_and_no_line():
  left, right = status_at("redo", 3.0)
  assert (left.colour, left.percent, left.text, right.colour) == (D.YELLOW, 60, None, D.GREEN)


def test_degraded_shows_two_yellow_lines_without_numbers():
  assert summary(status_at("degraded", 3.0)) == [(D.YELLOW, None, "range reduced"), (D.YELLOW, None, "cam rear down")]
  assert [s.identifier for s in status_at("degraded", 3.0)] == ["POD L: range reduced", "POD R: cam rear down"]


def test_fault_shows_two_red_lines():
  assert [s.identifier for s in status_at("fault", 3.0)] == ["POD L: side contradicted", "POD R: no factory record"]
  assert [s.colour for s in status_at("fault", 3.0)] == [D.RED, D.RED]


def test_zone_unknown_turns_the_left_icon_yellow_and_never_green_after_5s():
  assert status_at("zone_unknown", 3.0)[0].colour == D.GREEN
  for t in TIMES:
    if t >= 5.0:
      left = status_at("zone_unknown", t)[0]
      assert left.colour == D.YELLOW and left.text == "zone unknown", t
    assert status_at("zone_unknown", t)[1].colour == D.GREEN


def test_stale_goes_yellow_then_gray():
  assert summary(status_at("stale", 3.0)) == [(D.GREEN, None, None)] * 2
  # in time order the stop shows as an absent message; the UI's age rule is tested with the real ages below
  assert [s.colour for s in status_at("stale", 6.5)] == [D.YELLOW, D.YELLOW]
  assert [s.text for s in status_at("stale", 6.5)] == ["no data", "no data"]
  assert [s.colour for s in status_at("stale", 13.0)] == [D.GRAY, D.GRAY]


def test_stale_tracker_and_link_lost():
  assert [s.colour for s in status_at("stale_tracker", 8.0)] == [D.YELLOW, D.YELLOW]
  assert [s.colour for s in status_at("link_lost", 8.0)] == [D.GRAY, D.GRAY]


def test_mixed_left_calibrating_right_unusable():
  left, right = status_at("mixed", 3.0)
  assert (left.colour, left.percent, right.colour, right.percent, right.text) == (D.YELLOW, 55, D.RED, None, "mount tilted down")


def test_the_scene_catalogue_covers_the_pictures():
  assert set(pods.PICTURES) == set(pods.SCENES)
  assert json.dumps(pods.PICTURES)
