"""The side-camera status icon: one vector drawing for the comma four, the comma 3X and StarPort (design 2.1).

A pod body with a lens and a view wedge on its outward side, drawn as round-capped line segments and filled shapes on a 24 x 24 grid,
so one drawing serves every size and colour. The colour carries the state and a mark carries it for colour-blind readers:
gray = a diagonal slash, green = no mark, yellow = "!", red = "x" (the marks are drawn as lines, not as text).
"""
from __future__ import annotations

GRID = 24
WIDGET_SIZES = {"large": (420, 84), "compact": (150, 28)}      # the widget box, logical px
ICON_SIZES = {"large": 64, "compact": 24, "starport": 48}
NUMBER_SIZES = {"large": 64, "compact": 24}
LINE_SIZE = {"large": 32}
COLORS = {"gray": (140, 140, 140), "green": (22, 127, 64), "yellow": (255, 184, 0), "red": (201, 34, 49)}
DARK = (20, 22, 26)
WHITE = (255, 255, 255)

# glyph on the grid for a pod whose wedge points RIGHT; the left side mirrors x
BODY = (5, 7, 12, 10)                           # x, y, width, height of the rounded body
LENS = (11, 12, 3)                              # centre and radius of the lens (drawn dark)
WEDGE = ((17, 10), (21, 7), (21, 17), (17, 14))  # outline of the view wedge
SLASH = ((3, 21), (21, 3))


def widget_size(profile: str) -> tuple[int, int]:
  return WIDGET_SIZES["large" if str(profile) == "large" else "compact"]


def color(rl, name: str, alpha: int = 255, palette: dict | None = None):
  return rl.Color(*(palette or COLORS).get(name, COLORS[name]), alpha)


def _point(rl, x, y, size, side, px, py):
  u = px if side == "right" else GRID - px
  return rl.Vector2(x + u * size / GRID, y + py * size / GRID)


def _line(rl, a, b, thickness, tint) -> None:
  rl.draw_line_ex(a, b, thickness, tint)
  rl.draw_circle_v(a, thickness / 2, tint)
  rl.draw_circle_v(b, thickness / 2, tint)


def draw_icon(rl, x: float, y: float, size: float, side: str, colour: str, mark: str, palette: dict | None = None) -> None:
  """Draw the icon with its top left at (x, y), `size` px square. `side` is "left" or "right" (where the wedge points)."""
  k = size / GRID
  tint = color(rl, colour, palette=palette)
  stroke = max(1.5, 1.6 * k)
  bx, by, bw, bh = BODY
  x0 = bx if side == "right" else GRID - bx - bw
  rl.draw_rectangle_rounded(rl.Rectangle(x + x0 * k, y + by * k, bw * k, bh * k), 0.3, 6, tint)
  lens = _point(rl, x, y, size, side, LENS[0], LENS[1])
  rl.draw_circle_v(lens, LENS[2] * k, rl.Color(*DARK, 255))
  points = [_point(rl, x, y, size, side, px, py) for px, py in WEDGE]
  for a, b in zip(points, points[1:], strict=False):
    _line(rl, a, b, stroke, tint)
  if colour == "gray" or mark == "slash":
    a, b = (_point(rl, x, y, size, side, px, py) for px, py in SLASH)
    _line(rl, a, b, stroke * 2.2, rl.Color(*DARK, 255))
    _line(rl, a, b, stroke * 1.3, rl.Color(*WHITE, 255))
  elif mark in ("!", "x"):
    _draw_mark(rl, x, y, size, side, mark)


def _draw_mark(rl, x, y, size, side, mark) -> None:
  """A dark disc of 45 % of the icon at its lower inner corner with a white "!" or "x" in it."""
  diameter = 0.45 * size
  cx = x + (size - diameter / 2 if side == "left" else diameter / 2)
  cy = y + size - diameter / 2
  centre = rl.Vector2(cx, cy)
  rl.draw_circle_v(centre, diameter / 2 + max(1.0, size / 24), rl.Color(*WHITE, 255))
  rl.draw_circle_v(centre, diameter / 2, rl.Color(*DARK, 255))
  r = diameter * 0.2
  stroke = max(1.5, diameter / 7)
  white = rl.Color(*WHITE, 255)
  if mark == "x":
    _line(rl, rl.Vector2(cx - r, cy - r), rl.Vector2(cx + r, cy + r), stroke, white)
    _line(rl, rl.Vector2(cx - r, cy + r), rl.Vector2(cx + r, cy - r), stroke, white)
  else:
    _line(rl, rl.Vector2(cx, cy - diameter * 0.3), rl.Vector2(cx, cy + diameter * 0.06), stroke, white)
    rl.draw_circle_v(rl.Vector2(cx, cy + diameter * 0.26), stroke * 0.62, white)
