"""Side-pod widget of the comma four and the comma 3X on-road views: every sim scene, both profiles, by recorded draw calls."""
import copy
from dataclasses import replace
from types import SimpleNamespace as NS

import pytest

from openpilot.starpilot.sidepod import blindspot, calibration_display as D
from openpilot.starpilot.ui import onroad_pod_calibration as widget
from openpilot.starpilot.ui import pod_gateway, pod_icon
from openpilot.starpilot.ui.onroad_customization import (DEFAULT_WIDGET_ORDER, OPTIONAL_WIDGETS, PROFILES, default_document, placement,
                                                         validate_document)
from openpilot.starpilot.ui.onroad_state import AlertSize, OnroadAlert, OnroadState, SpeedLimitObservation
from openpilot.tools.simhil import pods

SCENES = sorted(pods.SCENES)
TIMES = {"calibrating_done": (3.0, 6.0, 9.0), "moved": (3.0, 8.0, 16.0), "zone_unknown": (3.0, 9.0), "stale": (3.0, 6.5, 13.0)}


def sides_of(name, t):
  scene = pods.SCENES[name](t)
  messages = pods.messages_at(name, t)
  stamp = max((m.logMonoTime for m in messages.values()), default=1)
  observed = {k: D.Observed(getattr(m, k), m.logMonoTime) for k, m in messages.items()}
  return D.sides(scene.enabled, observed.get("podLinkState"), observed.get("podCalibration"), observed.get("podTracks"), stamp, blindspot.boot_ns())


class Rl:
  """Records what the icon and the widget draw; stands in for raylib."""

  def __init__(self):
    self.calls = []

  Color = staticmethod(lambda r, g, b, a=255: (r, g, b, a))
  Vector2 = staticmethod(lambda x, y: (x, y))
  Rectangle = staticmethod(lambda x, y, w, h: (x, y, w, h))

  def __getattr__(self, name):
    if not name.startswith("draw_"):
      raise AttributeError(name)
    return lambda *args: self.calls.append((name, args))


class Fonts:
  def __init__(self):
    self.drawn = []

  def measure(self, text, role, size, **_):
    return NS(width=0.55 * size * len(text), height=size)

  def draw(self, text, role, size, x, y, color=None, **_):
    if color != widget.SHADOW_COLOR:               # the shadow is the same text drawn first; not a second string
      self.drawn.append((text, size, x, y, color))


def state_for(name, t, profile):
  document = default_document()
  return OnroadState(False, True, 0, None, SpeedLimitObservation(), customization=document, pod_sides=sides_of(name, t))


@pytest.fixture
def rl(monkeypatch):
  recorder = Rl()
  monkeypatch.setattr(widget, "rl", recorder)
  pod_gateway.forget_setting()           # pods not switched on in this process, whatever an earlier test file left there
  return recorder


def draw(rl, name, t, profile):
  fonts = Fonts()
  rl.calls.clear()
  widget.render_pod_calibration(fonts, state_for(name, t, profile), profile)
  return fonts


def words(fonts):
  return [text for text, *_ in fonts.drawn]


def icon_colours(rl):
  """The fill colour of each icon body (the first rounded rectangle drawn per icon), as names."""
  names = {pod_icon.color(Rl(), name, palette=palette): name for name in pod_icon.COLORS for palette in (None, pod_icon.ROAD_PALETTE)}
  return [names[args[3]] for call, args in rl.calls if call == "draw_rectangle_rounded"]


@pytest.mark.parametrize("name", SCENES)
def test_compact_draws_no_word_in_any_scene(rl, name):
  for t in TIMES.get(name, (3.0,)):
    fonts = draw(rl, name, t, "compact")
    for text in words(fonts):
      assert text.endswith("%") and text[:-1].isdigit(), (name, t, text)


@pytest.mark.parametrize("name", SCENES)
def test_feature_off_or_no_pods_draws_nothing_extra(rl, name):
  state = replace(state_for(name, 3.0, "large"), pod_sides=())
  fonts = Fonts()
  widget.render_pod_calibration(fonts, state, "large")
  assert rl.calls == [] and fonts.drawn == []
  assert (name == "off") == (sides_of(name, 3.0) == ())


def test_working_is_two_green_icons_alone_in_both_profiles(rl):
  for profile in ("large", "compact"):
    fonts = draw(rl, "working", 3.0, profile)
    assert icon_colours(rl) == ["green", "green"] and fonts.drawn == []


def test_calibrating_shows_numbers_and_they_go_when_calibrated(rl):
  fonts = draw(rl, "calibrating_done", 3.0, "large")
  assert words(fonts) == ["59%", "91%"]
  fonts = draw(rl, "calibrating_done", 9.0, "large")
  assert fonts.drawn == [] and icon_colours(rl) == ["green", "green"]
  fonts = draw(rl, "calibrating_done", 6.0, "compact")                 # right is calibrated and green alone, left still calibrates (yellow, number)
  assert len(fonts.drawn) == 1 and icon_colours(rl) == ["yellow", "green"]


def test_moved_draws_exactly_one_pod_moved_on_the_larger_view_and_none_on_the_comma_four(rl):
  fonts = draw(rl, "moved", 8.0, "large")
  assert words(fonts).count("Pod moved") == 1
  assert icon_colours(rl) == ["yellow", "green"]
  left = next(d for d in fonts.drawn if d[0] == "Pod moved")
  centre = placement(state_for("moved", 8.0, "large").customization, "large", widget.POD_WIDGET)["x"] + pod_icon.widget_size("large")[0] / 2
  assert left[2] < centre < left[2] + 0.6 * left[1] * len("Pod moved")                 # centred under the pair
  fonts = draw(rl, "moved", 8.0, "compact")
  assert all(w.endswith("%") for w in words(fonts)) and icon_colours(rl) == ["yellow", "green"]
  for t in (3.0, 16.0):
    assert "Pod moved" not in words(draw(rl, "moved", t, "large"))


def test_range_building_is_yellow_on_both_profiles_with_the_words_only_on_the_larger_view(rl, monkeypatch):
  """owner 2026-12-15: green only while the trusted range covers the zone; a calibrated side with a verdict but a short range stays yellow"""
  monkeypatch.setitem(pods.SCENES, "range_building", lambda t: replace(pods.working(t), range_covers=False))
  fonts = draw(rl, "range_building", 3.0, "large")
  assert icon_colours(rl) == ["yellow", "yellow"] and words(fonts) == ["POD L: range building", "POD R: range building"]
  fonts = draw(rl, "range_building", 3.0, "compact")
  assert icon_colours(rl) == ["yellow", "yellow"] and fonts.drawn == []
  fonts = draw(rl, "working", 3.0, "large")
  assert icon_colours(rl) == ["green", "green"] and fonts.drawn == []


def test_redo_and_faults_never_say_pod_moved(rl):
  for name in ("redo", "fault", "degraded", "mixed"):
    assert "Pod moved" not in words(draw(rl, name, 3.0, "large"))


def test_lines_on_the_large_view_and_their_places(rl):
  fonts = draw(rl, "degraded", 3.0, "large")
  assert words(fonts) == ["POD L: range reduced", "POD R: cam rear down"]
  assert icon_colours(rl) == ["yellow", "yellow"]
  (_, lsize, lx, ly, _), (_, rsize, rx, ry, _) = fonts.drawn
  position = placement(default_document(), "large", widget.POD_WIDGET)
  size = pod_icon.ICON_SIZES["large"]
  centre = position["x"] + pod_icon.widget_size("large")[0] / 2
  assert position["y"] + size < ly < ry                                  # under the pair, the left pod's line first
  assert lx + 0.55 * lsize * len("POD L: range reduced") / 2 == pytest.approx(centre, abs=lsize)
  assert rx + 0.55 * rsize * len("POD R: cam rear down") / 2 == pytest.approx(centre, abs=rsize)


def test_the_pair_is_one_glyph_at_the_top_centre_with_numbers_beside_it(rl):
  for profile in ("large", "compact"):
    fonts = draw(rl, "calibrating_done", 3.0, profile)
    position = placement(default_document(), profile, widget.POD_WIDGET)
    width, height = pod_icon.widget_size(profile)
    size = pod_icon.ICON_SIZES[profile]
    pair_x = position["x"] + (width - pod_icon.pair_width(size)) / 2
    bodies = sorted(args[0][0] for call, args in rl.calls if call == "draw_rectangle_rounded" and args[1] == 0.3)
    assert len(bodies) == 2 and bodies[1] - bodies[0] == pytest.approx(size * (1 + pod_icon.PAIR_GAP - 2 / 24))   # side by side, one glyph (the bodies are mirrored)
    assert position["y"] <= 30 and position["y"] + height <= 240 * (1 if profile == "compact" else 4.5)
    (_, nsize, lx, _, _), (_, _, rx, _, _) = fonts.drawn                                                  # left pod's number first
    assert lx < pair_x and rx > pair_x + pod_icon.pair_width(size)


def test_fault_lines_and_no_numbers(rl):
  fonts = draw(rl, "fault", 3.0, "large")
  assert words(fonts) == ["POD L: side contradicted", "POD R: no factory record"]
  assert icon_colours(rl) == ["red", "red"]
  assert all(not w.endswith("%") for w in words(fonts))


def test_gray_icons_carry_the_slash_and_no_text(rl):
  fonts = draw(rl, "gray", 3.0, "large")
  assert fonts.drawn == [] and icon_colours(rl) == ["gray", "gray"]
  slashes = [args for call, args in rl.calls if call == "draw_line_ex" and args[3] == (255, 255, 255, 255)]
  assert len(slashes) >= 2


def test_each_colour_has_its_own_mark():
  """Hue is not needed: gray, yellow and red icons differ in shape from green and from each other."""
  signatures = {}
  for colour, mark in (("gray", "slash"), ("green", ""), ("yellow", "!"), ("red", "x")):
    recorder = Rl()
    pod_icon.draw_icon(recorder, 0, 0, 64, "left", colour, mark)
    # shape only: the calls with every colour channel dropped
    signatures[colour] = [(call, tuple(a for a in args if not isinstance(a, tuple) or len(a) != 4)) for call, args in recorder.calls]
  assert len({repr(v) for v in signatures.values()}) == 4
  assert len(signatures["green"]) < min(len(signatures[c]) for c in ("gray", "yellow", "red"))


def test_left_and_right_icons_mirror(rl):
  left, right = Rl(), Rl()
  pod_icon.draw_icon(left, 0, 0, 24, "left", "green", "")
  pod_icon.draw_icon(right, 0, 0, 24, "right", "green", "")
  lines_l = [args[0][0] for call, args in left.calls if call == "draw_line_ex"]
  lines_r = [args[0][0] for call, args in right.calls if call == "draw_line_ex"]
  assert [round(24 - x, 6) for x in lines_l] == [round(x, 6) for x in lines_r]


def test_widget_is_movable_and_switchable(rl):
  state = state_for("working", 3.0, "compact")
  state.customization["layouts"]["compact"][widget.POD_WIDGET]["x"] += 20
  draw_state = lambda: (rl.calls.clear(), widget.render_pod_calibration(Fonts(), state, "compact"))   # noqa: E731
  draw_state()
  first = min(args[0][0] for call, args in rl.calls if call == "draw_rectangle_rounded")
  box = PROFILES["compact"]["widgets"][widget.POD_WIDGET]["default"]["x"] + 20
  assert box <= first <= box + pod_icon.widget_size("compact")[0]
  state.customization["layouts"]["compact"][widget.POD_WIDGET]["enabled"] = False
  draw_state()
  assert rl.calls == []


def test_older_saved_layouts_gain_the_widget_and_stay_valid():
  assert widget.POD_WIDGET in OPTIONAL_WIDGETS
  for profile in ("large", "compact"):
    assert widget.POD_WIDGET in DEFAULT_WIDGET_ORDER[profile] and widget.POD_WIDGET in PROFILES[profile]["widgets"]
  document = default_document()
  older = copy.deepcopy(document)
  for profile in older["layouts"]:
    del older["layouts"][profile][widget.POD_WIDGET]
  restored = validate_document(older)
  for profile in ("large", "compact"):
    assert restored["layouts"][profile][widget.POD_WIDGET]["enabled"] is True


def test_default_boxes_are_inside_the_road_area_and_clear_of_each_other():
  for profile, (rx, ry, rw, rh) in {"large": (30, 30, 1800, 1020), "compact": (0, 0, 476, 240)}.items():
    p = default_document()["layouts"][profile][widget.POD_WIDGET]
    w, h = pod_icon.widget_size(profile)
    assert rx <= p["x"] and p["x"] + w <= rx + rw and ry <= p["y"] and p["y"] + h <= ry + rh


def test_update_pod_sides_reads_the_preference_and_the_services(tmp_path):
  from openpilot.common.params import Params
  from openpilot.starpilot.ui.runtime_snapshot import RuntimeSnapshotAdapter
  from openpilot.starpilot.ui.shell import ShellMode
  from openpilot.starpilot.ui.tests.test_runtime_snapshot import NOW, ui_fake
  ui = ui_fake()
  ui.params = Params(str(tmp_path))
  adapter = RuntimeSnapshotAdapter(ui)
  session = NS(adapter=adapter)
  snapshot = adapter.build(ShellMode.ONROAD, now_ns=NOW)
  assert snapshot.onroad.pod_sides == ()
  # feature off (no saved preference): the snapshot is returned untouched even with live pod messages
  for name, message in pods.messages_at("working", 3.0).items():
    ui.sm.put(name, getattr(message, name))
  assert widget.update_pod_sides(session, snapshot, onroad=True, now_ns=NOW) is snapshot
  ui.params.put("SidePodPreferences", pods.preference_value(pods.SCENES["working"](0)), block=True)
  session = NS(adapter=adapter)                 # a new source: the saved preference is cached for a second
  result = widget.update_pod_sides(session, snapshot, onroad=True, now_ns=NOW)
  assert [s.colour for s in result.onroad.pod_sides] == ["green", "green"] and all(s.zone_valid for s in result.onroad.pod_sides)
  assert widget.update_pod_sides(session, snapshot, onroad=False, now_ns=NOW) is snapshot
  # the services go stale: yellow, never green
  ui.sm.logMonoTime["podTracks"] = NOW - 2_000_000_000
  stale = widget.update_pod_sides(session, snapshot, onroad=True, now_ns=NOW)
  assert [s.colour for s in stale.onroad.pod_sides] == ["yellow", "yellow"]


# ---- the zone tile beside each half of the pair (DESIGN_DISPLAY 3.5) ----------------------------------------------------------------

OPAQUE_RED = (201, 34, 49, 255)


@pytest.fixture
def tiles(monkeypatch):
  """Every draw_zone call of the widget with what it drew."""
  seen, real = [], pod_icon.draw_zone

  def spy(recorder, x, y, width, height, side, zone):
    before = len(recorder.calls)
    real(recorder, x, y, width, height, side, zone)
    seen.append(NS(x=x, y=y, w=width, h=height, side=side, zone=zone, calls=recorder.calls[before:]))
  monkeypatch.setattr(pod_icon, "draw_zone", spy)
  return seen


def tile(zone, side="right", w=64, h=72):
  recorder = Rl()
  pod_icon.draw_zone(recorder, 0, 0, w, h, side, zone)
  return recorder.calls


def shape(calls):
  """The calls with every colour dropped."""
  return [(call, args[:1] if call == "draw_rectangle_rec" else tuple(a for a in args if not (isinstance(a, tuple) and len(a) == 4)))
          for call, args in calls]


@pytest.mark.parametrize("zone", ["none", "free", "something else"])
def test_a_free_zone_makes_no_draw_call_at_all(zone):
  assert tile(zone) == []


def test_a_free_side_adds_nothing_to_the_icon_pair_and_nothing_green(rl, tiles):
  for profile in ("large", "compact"):
    tiles.clear()
    draw(rl, "working", 3.0, profile)
    assert [(one.zone, one.calls) for one in tiles] == [("none", []), ("none", [])]
    position = placement(default_document(), profile, widget.POD_WIDGET)
    width, height = pod_icon.widget_size(profile)
    size = pod_icon.ICON_SIZES[profile]
    pair = Rl()
    pod_icon.draw_pair(pair, position["x"] + (width - pod_icon.pair_width(size)) / 2,
                       position["y"] + (0 if profile == "large" else (height - size) / 2), size, ("green", ""), ("green", ""), pod_icon.ROAD_PALETTE)
    assert rl.calls == pair.calls


def test_the_pictures_are_told_apart_by_shape_alone():
  doubt, advisory, car = tile("unavailable"), tile("advisory"), tile("occupied")
  assert doubt and car and shape(doubt) != shape(car)
  assert [call for call, _ in doubt].count("draw_line_ex") > 30          # dashes, hatching and the struck ring
  assert doubt != advisory
  assert not any(OPAQUE_RED in args for _, args in doubt + advisory)
  assert not any(call == "draw_rectangle_rec" and args[1][3] == 255 for call, args in doubt + advisory)     # no solid fill
  assert car[0][0] == "draw_rectangle_rec" and car[0][1] == ((0, 0, 64, 72), OPAQUE_RED)
  assert not any(call in ("draw_rectangle_rounded", "draw_circle_v") for call, _ in doubt + advisory + car)


def test_left_and_right_tiles_mirror_the_hatching():
  def hatch(side):
    return sorted((args[0], args[1]) for call, args in tile("unavailable", side) if call == "draw_line_ex" and args[3] == (204, 150, 56, 110))
  right, left = hatch("right"), hatch("left")
  assert len(right) == 3 and sorted(((64 - a[0], a[1]), (64 - b[0], b[1])) for a, b in right) == left


@pytest.mark.parametrize("name,zones", [("occupied", ["occupied", "none"]), ("no_evidence", ["unavailable", "none"]),
                                        ("fault", ["unavailable", "unavailable"]), ("gray", ["none", "none"]), ("moved", ["none", "none"])])
def test_each_scene_draws_its_tiles(rl, tiles, name, zones):
  draw(rl, name, 8.0 if name == "moved" else 3.0, "large")
  assert [(one.side, one.zone) for one in tiles] == [("left", zones[0]), ("right", zones[1])]
  assert [bool(one.calls) for one in tiles] == [zone != "none" for zone in zones]


@pytest.mark.parametrize("profile", ["large", "compact"])
def test_tiles_sit_outward_of_the_pair_inside_the_widget_box(rl, tiles, profile):
  draw(rl, "fault", 3.0, profile)
  position = placement(default_document(), profile, widget.POD_WIDGET)
  width, height = pod_icon.widget_size(profile)
  size = pod_icon.ICON_SIZES[profile]
  pair_x = position["x"] + (width - pod_icon.pair_width(size)) / 2
  left, right = tiles
  assert (left.w, left.h) == pod_icon.ZONE_SIZES[profile] == ((64, 72) if profile == "large" else (30, 40))
  assert left.x + left.w < pair_x and right.x > pair_x + pod_icon.pair_width(size)
  for one in tiles:
    assert position["x"] <= one.x and one.x + one.w <= position["x"] + width
    assert position["y"] <= one.y and one.y + one.h <= position["y"] + height
    for call, args in one.calls:
      if call == "draw_line_ex":
        assert all(one.x <= px <= one.x + one.w and one.y <= py <= one.y + one.h for px, py in args[:2])


def test_comma_four_tiles_stay_clear_of_the_set_speed_and_the_speed_limit_sign(rl, tiles):
  draw(rl, "fault", 3.0, "compact")
  boxes = default_document()["layouts"]["compact"]
  left, right = tiles
  assert left.x >= boxes["max_speed"]["x"] + PROFILES["compact"]["widgets"]["max_speed"]["width"]
  assert right.x + right.w <= boxes["speed_limit"]["x"]


@pytest.mark.parametrize("zone", ["unavailable", "advisory", "occupied"])
def test_compact_draws_no_word_with_any_tile(rl, tiles, zone):
  sides = tuple(replace(s, zone=zone) for s in sides_of("working", 3.0))
  fonts = Fonts()
  widget.render_pod_calibration(fonts, replace(state_for("working", 3.0, "compact"), pod_sides=sides), "compact")
  assert fonts.drawn == [] and [one.zone for one in tiles] == [zone, zone]


# ---- the advisory's words (the large view) and the comma four's tile above a lane-change arrow ----------------------------------------

def zoned_sides(scene, left=None, right=None):
  return tuple(replace(s, zone=z or s.zone) for s, z in zip(sides_of(scene, 3.0), (left, right), strict=True))


@pytest.mark.parametrize("zones,first", [(("advisory", None), "Left blind spot unavailable"), ((None, "advisory"), "Right blind spot unavailable")])
def test_an_advisory_takes_the_place_of_the_debug_lines_under_the_pair(rl, monkeypatch, zones, first):
  state = replace(state_for("degraded", 3.0, "large"), pod_sides=zoned_sides("degraded", *zones))
  fonts = Fonts()
  widget.render_pod_calibration(fonts, state, "large")
  assert words(fonts) == [first, "Check mirror"]
  width, height = pod_icon.widget_size("large")
  position = placement(state.customization, "large", widget.POD_WIDGET)
  for text, size, x, y, _ in fonts.drawn:
    assert size == 32 and position["x"] <= x and x + 0.55 * size * len(text) <= position["x"] + width
    assert position["y"] + pod_icon.ICON_SIZES["large"] < y and y + size <= position["y"] + height
  monkeypatch.setattr(widget, "tr", lambda text: f"[{text}]")
  fonts = Fonts()
  widget.render_pod_calibration(fonts, state, "large")
  assert words(fonts) == [f"[{first}]", "[Check mirror]"]
  fonts = Fonts()
  widget.render_pod_calibration(fonts, state, "compact")
  assert fonts.drawn == []


def test_the_zone_words_are_registered_for_translation():
  from openpilot.starpilot.ui.translation_strings import MESSAGES
  assert {*D.ADVISORY_TEXTS.values(), D.ADVISORY_SECOND} <= set(MESSAGES)


NOTICE = OnroadAlert(AlertSize.SMALL, "Steer Left to Start Lane Change Once Safe", "", alert_type="preLaneChangeLeft/warning")


def updated(monkeypatch, alert, sides, profile="compact"):
  """update_pod_sides over `alert` with the pod code answering `sides`: (before, after)."""
  from openpilot.starpilot.ui.runtime_snapshot import RuntimeSnapshotAdapter
  from openpilot.starpilot.ui.shell import ShellMode
  from openpilot.starpilot.ui.tests.test_runtime_snapshot import NOW, ui_fake
  adapter = RuntimeSnapshotAdapter(ui_fake())
  snapshot = adapter.build(ShellMode.ONROAD, now_ns=NOW)
  snapshot = replace(snapshot, onroad=replace(snapshot.onroad, alert=alert))
  monkeypatch.setattr(widget.pod_gateway, "sides", lambda *a: sides)
  session = NS(adapter=adapter, pod_source=object(), profile=profile)
  return snapshot, widget.update_pod_sides(session, snapshot, onroad=True, now_ns=NOW)


LANE_ALERTS = ("preLaneChangeLeft", "preLaneChangeRight", "laneChange", "laneChangeBlocked")


@pytest.mark.parametrize("event", LANE_ALERTS)
@pytest.mark.parametrize("zone", ["none", "unavailable", "advisory", "occupied"])
def test_no_zone_changes_a_word_of_a_lane_change_alert(monkeypatch, event, zone):
  alert = replace(NOTICE, alert_type=f"{event}/warning")
  for profile in ("compact", "large"):
    before, after = updated(monkeypatch, alert, zoned_sides("working", zone, zone), profile)
    assert after.onroad.alert == alert == before.onroad.alert


def slot(rl, tiles, sides, side, event="preLaneChangeLeft"):
  state = replace(state_for("working", 3.0, "compact"), pod_sides=sides, alert=replace(NOTICE, alert_type=f"{event}/warning"))
  rl.calls.clear()
  tiles.clear()
  widget.render_lane_change_tile(state, side)
  return tiles


@pytest.mark.parametrize("event,side,centre,top", [
  ("preLaneChangeLeft", "left", 136, 8), ("preLaneChangeRight", "right", 411, 8), ("laneChange", "left", 136, 8),
  ("laneChange", "right", 411, 8), ("laneChangeBlocked", "left", 78, 160), ("laneChangeBlocked", "right", 398, 160)])
def test_the_lane_change_tile_is_the_signalled_side_at_its_slot(rl, tiles, event, side, centre, top):
  for zone, drawn in (("unavailable", "unavailable"), ("advisory", "unavailable"), ("occupied", "occupied")):
    zones = {"left": "none", "right": "none", side: zone}
    [one] = slot(rl, tiles, zoned_sides("working", zones["left"], zones["right"]), side, event)
    assert (one.side, one.zone, one.x, one.y, one.w, one.h) == (side, drawn, centre - 15, top, 30, 40) and one.calls
  other = {"left": "occupied" if side == "right" else "none", "right": "occupied" if side == "left" else "none"}
  assert [(one.zone, one.calls) for one in slot(rl, tiles, zoned_sides("working", other["left"], other["right"]), side, event)] == [("none", [])]
  assert rl.calls == []


def test_the_lane_change_tile_for_a_calibrating_side_is_amber_even_if_occupied_was_measured(rl, tiles):
  left, right = sides_of("working", 3.0)
  [one] = slot(rl, tiles, (replace(left, percent=40, zone="none"), right), "left")
  assert one.zone == "unavailable" and one.calls


def test_the_lane_change_tile_draws_nothing_without_pods_an_arrow_or_a_lane_change_alert(rl, tiles):
  sides = zoned_sides("working", "occupied", "occupied")
  assert slot(rl, tiles, (), "left") == [] and slot(rl, tiles, sides, None) == []
  for event in ("turnLeft", "steerSaturated", ""):
    assert slot(rl, tiles, sides, "left", event) == []
  assert rl.calls == []


def test_the_lane_change_tile_never_raises_and_with_pods_off_draws_nothing_when_the_pod_code_fails(rl, tiles, monkeypatch):
  monkeypatch.setattr(widget.pod_gateway, "present", lambda *a: None)
  assert slot(rl, tiles, zoned_sides("working", "occupied"), "left") == []
  monkeypatch.setattr(widget.pod_gateway, "present", lambda *a: 1 / 0)
  assert slot(rl, tiles, zoned_sides("working", "occupied"), "left") == [] and rl.calls == []
  monkeypatch.setattr(pod_gateway, "pods_enabled", lambda: True)          # pods on: never blank, the fixed unavailable tile
  assert slot(rl, tiles, zoned_sides("working", "occupied"), "left") and [one.zone for one in tiles] == ["unavailable"]


def test_parked_the_existing_source_is_still_asked_and_the_snapshot_kept(monkeypatch):
  asked = []
  monkeypatch.setattr(widget.pod_gateway, "sides", lambda source, sm, now_ns: asked.append(source) or ())
  ui = NS(sm=object(), params=object(), replay_clock=None)
  snapshot, source = object(), object()
  session = NS(adapter=NS(ui_state=ui), pod_source=source)
  assert widget.update_pod_sides(session, snapshot, onroad=False, now_ns=1) is snapshot and asked == [source]
  assert widget.update_pod_sides(NS(adapter=NS(ui_state=ui)), snapshot, onroad=False, now_ns=1) is snapshot and len(asked) == 1
  monkeypatch.setattr(widget.pod_gateway, "sides", lambda *a: 1 / 0)
  assert widget.update_pod_sides(session, snapshot, onroad=False, now_ns=1) is snapshot


def test_an_unconfirmed_zone_keeps_the_green_icon_and_is_unavailable_by_the_arrow(rl, tiles):
  from openpilot.starpilot.sidepod.tests import test_calibration_display as T
  sides = T.run([T.link_pod("left", 0), T.link_pod("right", 1)], [T.cal_pod("left", 0), T.cal_pod("right", 1)],
                T.tracks_message(left="unknown", left_reason="unconfirmed"))
  assert (sides[0].colour, sides[0].zone) == ("green", "unavailable")
  [one] = slot(rl, tiles, sides, "left")
  assert one.zone == "unavailable" and one.calls

