"""Side-pod status widget for the comma four and the comma 3X on-road views (design 2).

Per side: the status icon (always while the feature is enabled), the calibration percentage beside it (only while that pod
calibrates), the blind-spot zone tile on its outward side and, on the large view only, one debug line under the pair for a
yellow or red icon; an advisory's two rows take the place of those lines. Everything shown comes from the pod display code, reached
only through `ui/pod_gateway.py`; this module draws and keeps no state of its own. The comma four's widget draws no word: it is
hidden under any alert, so there the words go into the on-screen copy of the lane-change notice (`update_pod_sides`).
"""
from dataclasses import replace
import time

from openpilot.starpilot.ui import pod_gateway, pod_icon
from openpilot.starpilot.ui.onroad_customization import placement
from openpilot.starpilot.ui.presentation import FontRole
from openpilot.starpilot.ui.raylib import rl
from openpilot.system.ui.lib.multilang import tr_display as tr

POD_WIDGET = "pod_calibration"
SHADOW = (2, 2)
SHADOW_COLOR = (0, 0, 0, 170)
TEXT_COLOR = (255, 255, 255, 255)
ICON_GAP = 6                       # between an icon and its number, logical px at the large size (scaled for the small one)
LINE_GAP = 6
LANE_CHANGE_NOTICES = {"preLaneChangeLeft/warning": "left", "preLaneChangeRight/warning": "right"}


def _notice_with_zone(alert, sides):
  """The lane-change notice as the comma four shows it when that side's zone is not clear; None to leave the alert as it is.
  Only the screen's copy changes: no event, sound or message."""
  side = LANE_CHANGE_NOTICES.get(alert.alert_type)
  if side is None:
    return None
  zone = next((status.zone for status in sides if status.side == side), None)
  words = pod_gateway.texts()
  if zone in ("unavailable", "advisory") and words.get("notice_unavailable"):
    return replace(alert, text2=words["notice_unavailable"])
  if zone == "occupied" and words.get("notice_occupied"):
    return replace(alert, text1=words["notice_occupied"], text2="")
  return None


def update_pod_sides(session, snapshot, *, onroad, now_ns=None):
  """Fill `pod_sides` of the on-road state from the three pod services; nothing at all while the feature is off."""
  if not onroad:
    return snapshot
  ui = session.adapter.ui_state
  if getattr(ui, "replay_clock", None) is not None or getattr(ui, "params", None) is None or getattr(ui, "sm", None) is None:
    return snapshot
  try:
    source = getattr(session, "pod_source", None)
    if source is None:
      source = session.pod_source = pod_gateway.live_source(ui.params)
    sides = pod_gateway.sides(source, ui.sm, time.monotonic_ns() if now_ns is None else now_ns)
    changes = {}
    if str(getattr(session, "profile", "")) == "compact" and sides:
      if (alert := _notice_with_zone(snapshot.onroad.alert, sides)) is not None:
        changes["alert"] = alert
    if sides == snapshot.onroad.pod_sides and not changes:
      return snapshot
  except Exception as e:      # a pod fault never raises into the render loop: the snapshot stays as stock built it
    pod_gateway.fault("update_pod_sides", e)
    return snapshot
  return replace(snapshot, onroad=replace(snapshot.onroad, pod_sides=sides, **changes))


def _fit(fonts, text, role, size, room):
  while size > 14 and fonts.measure(text, role, size).width > room:
    size -= 2
  return size


def _text(fonts, text, role, size, x, y, color=TEXT_COLOR):
  fonts.draw(text, role, size, x + SHADOW[0], y + SHADOW[1], rl.Color(*SHADOW_COLOR))
  fonts.draw(text, role, size, x, y, rl.Color(*color))


def render_pod_calibration(fonts, state, profile) -> None:
  """The pod pair along the top edge: both icons as one glyph, each pod's number beside it (left pod's to the left, right pod's
  to the right) and, on the large view, the two debug lines under it, one row each, centred on the pair."""
  sides = state.pod_sides
  if not sides:
    return
  profile = "large" if str(profile) == "large" else "compact"
  position = placement(state.customization, profile, POD_WIDGET)
  if not position["enabled"]:
    return
  width, height = pod_icon.widget_size(profile)
  left, top = position["x"], position["y"]
  size = pod_icon.ICON_SIZES[profile]
  number_size = pod_icon.NUMBER_SIZES[profile]
  gap = ICON_GAP * size / 64
  screen = "large" if profile == "large" else "compact"
  try:       # everything that comes from the pod code is read here, before anything is drawn: a fault draws nothing and raises nothing
    shown = {status.side: one for status in sides if (one := pod_gateway.present(status, screen)) is not None}
    moved_text = pod_gateway.texts().get("moved_text")
  except Exception as e:
    pod_gateway.fault("render_pod_calibration", e)
    return
  if set(shown) != {"left", "right"}:
    return
  pair_x = left + (width - pod_icon.pair_width(size)) / 2
  icon_y = top if profile == "large" else top + (height - size) / 2
  pod_icon.draw_pair(rl, pair_x, icon_y, size, *((shown[side].colour, shown[side].mark) for side in ("left", "right")), pod_icon.ROAD_PALETTE)
  zone_width, zone_height = pod_icon.ZONE_SIZES[profile]
  for side in ("left", "right"):
    one = shown[side]
    zone_x = pair_x - gap - zone_width if side == "left" else pair_x + pod_icon.pair_width(size) + gap
    pod_icon.draw_zone(rl, zone_x, icon_y + (size - zone_height) / 2, zone_width, zone_height, side, one.zone)
    if one.number is not None:
      text = f"{one.number}%"
      measured = fonts.measure(text, FontRole.BOLD, number_size)
      x = pair_x - gap - measured.width if side == "left" else pair_x + pod_icon.pair_width(size) + gap
      _text(fonts, text, FontRole.BOLD, number_size, x, icon_y + (size - measured.height) / 2)
  y = icon_y + size + LINE_GAP
  notice = [tr(row) for side in ("left", "right") for row in shown[side].notice]
  lines = [tr(line) if line == moved_text else line for side in ("left", "right") if (line := shown[side].line) is not None]
  for line in notice or lines:
    line_size = _fit(fonts, line, FontRole.BOLD, pod_icon.LINE_SIZE["large"], width)
    measured = fonts.measure(line, FontRole.BOLD, line_size)
    _text(fonts, line, FontRole.BOLD, line_size, pair_x + pod_icon.pair_width(size) / 2 - measured.width / 2, y)
    y += measured.height + LINE_GAP
