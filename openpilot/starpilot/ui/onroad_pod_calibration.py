"""Side-pod status widget for the comma four and the comma 3X on-road views (design 2).

Per side: the status icon (always while the feature is enabled), the calibration percentage beside it (only while that pod
calibrates) and, on the large view only, one debug line above the box for a yellow or red icon. Everything shown comes from
`starpilot.sidepod.calibration_display`; this module draws and keeps no state of its own. The comma four draws no word.
"""
from dataclasses import replace
import time

from openpilot.starpilot.sidepod import calibration_display as display
from openpilot.starpilot.ui import pod_icon
from openpilot.starpilot.ui.onroad_customization import placement
from openpilot.starpilot.ui.presentation import FontRole
from openpilot.starpilot.ui.raylib import rl
from openpilot.system.ui.lib.multilang import tr_display as tr

POD_WIDGET = "pod_calibration"
SHADOW = (2, 2)
SHADOW_COLOR = (0, 0, 0, 170)
TEXT_COLOR = (255, 255, 255, 255)
ICON_GAP = 6                       # between an icon and its number, logical px at the large size (scaled for the small one)
LINE_LIFT = 52   # logical px the debug lines sit higher than the box top, clear of the torque bar
LINE_GAP = 6


def update_pod_sides(session, snapshot, *, onroad, now_ns=None):
  """Fill `pod_sides` of the on-road state from the three pod services; nothing at all while the feature is off."""
  if not onroad:
    return snapshot
  ui = session.adapter.ui_state
  if getattr(ui, "replay_clock", None) is not None or getattr(ui, "params", None) is None or getattr(ui, "sm", None) is None:
    return snapshot
  source = getattr(session, "pod_source", None)
  if source is None:
    source = session.pod_source = display.LiveSource(ui.params)
  sides = source.sides(ui.sm, time.monotonic_ns() if now_ns is None else now_ns)
  if sides == snapshot.onroad.pod_sides:
    return snapshot
  return replace(snapshot, onroad=replace(snapshot.onroad, pod_sides=sides))


def _fit(fonts, text, role, size, room):
  while size > 14 and fonts.measure(text, role, size).width > room:
    size -= 2
  return size


def _text(fonts, text, role, size, x, y, color=TEXT_COLOR):
  fonts.draw(text, role, size, x + SHADOW[0], y + SHADOW[1], rl.Color(*SHADOW_COLOR))
  fonts.draw(text, role, size, x, y, rl.Color(*color))


def render_pod_calibration(fonts, state, profile) -> None:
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
  for status in sides:
    shown = display.present(status, screen)
    right = shown.side == "right"
    icon_x = left + width - size if right else left
    icon_y = top + (height - size) / 2
    pod_icon.draw_icon(rl, icon_x, icon_y, size, shown.side, shown.colour, shown.mark)
    if shown.number is not None:
      text = f"{shown.number}%"
      measured = fonts.measure(text, FontRole.BOLD, number_size)
      x = icon_x - gap - measured.width if right else icon_x + size + gap
      _text(fonts, text, FontRole.BOLD, number_size, x, top + (height - measured.height) / 2)
    if shown.line is not None:
      line = tr(shown.line) if shown.line == display.MOVED_TEXT else shown.line
      line_size = _fit(fonts, line, FontRole.BOLD, pod_icon.LINE_SIZE["large"], width)
      measured = fonts.measure(line, FontRole.BOLD, line_size)
      y = top - LINE_LIFT - LINE_GAP - measured.height   # above the torque bar, which reaches into the box's top
      if right:
        y -= measured.height + LINE_GAP        # one row higher than the left side's line
      x = left + width - measured.width if right else left
      _text(fonts, line, FontRole.BOLD, line_size, x, y)
