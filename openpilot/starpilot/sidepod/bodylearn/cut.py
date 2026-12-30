"""What a learned outline may cut: LINE points only (vehicle, person and rider boxes keep their own rule; there is no method for them here).

A cell is cut when it lies on the learned region grown by the margin AND is allowed by the two limits below, which are computed from the
mounting angles in force, never from those the line was learned with: a real curb close beside us must not be absorbed.
"""
from dataclasses import dataclass
import math
from typing import NamedTuple

import numpy as np

from openpilot.starpilot.sidepod import ownmask
from openpilot.starpilot.sidepod.bodylearn.learner import geometry, grid, region
from openpilot.starpilot.sidepod.bodylearn.params import PARAMS, SCALE

POLYGON_CORNERS = 256
POLYGON_TOLERANCE_PX = 2.0


class Cut(NamedTuple):
  """what one line gives after the cut, always together.  `pieces`: index arrays, each a run of at least 2 points that are not cut.
  `near_edge_unknown`: True -> the near edge of that side must not be taken as known.  `outside`: indices of the cut points that may be
  outside our side.  (As a tuple the result is always true, so it cannot pass for "nothing cut".)"""
  pieces: list
  near_edge_unknown: bool
  outside: list


@dataclass(frozen=True)
class UnlimitedOutline:
  """the learned outline as one polygon, NOT limited by the mounting angles.  A type of its own on purpose: it is not a sequence, so the
  outline readers of `ownmask` (and with them the box / vehicle filters) refuse it as a polygon."""
  corners: tuple      # ((u, v), ...), sensor pixels


def checked_columns(columns, width, rows=None):
  """one integer in 0..width-1 per row -> int array, else ValueError."""
  c = np.asarray(columns)
  if c.ndim != 1 or len(c) < 2 or (rows is not None and len(c) != rows) or c.dtype.kind not in "iu" or c.min() < 0 or c.max() >= width:
    raise ValueError("columns: one integer per row, inside the picture, expected")
  return c.astype(int)


def rounded_error(error_deg, params=PARAMS):
  """the stated angle error as the cut takes it: rounded UP to `error_step_deg`.  ValueError when it is not finite, negative or above
  what the gate lets through."""
  if not (math.isfinite(error_deg) and 0.0 <= error_deg <= max(params.gate_roll_std_deg, params.gate_yaw_std_deg)):
    raise ValueError("error_deg")
  return math.ceil(error_deg / params.error_step_deg - 1e-9) * params.error_step_deg


def allowed_mask(model, side, half_width, error_deg, params=PARAMS):
  """-> bool (rows, columns): the cells an outline may cut at all.  `half_width`: our car's half width, m; `error_deg`: the stated angle
  error (the larger of yaw and roll, one standard deviation), rounded up.

  The metre limit holds for every cell below the horizon, on both sides of the body plane (the plane goes through the lens, not along our
  side): the road it shows lies at most `limit_m - range sin(error)`, not below 0, outside our side.  Outside the plane a cell must besides
  be farther than `horizon_deg` below the horizon and at most `limit_deg - error` out.

  The limits hold at CELL CENTRES, not at every pixel of a cell.  Measured over made-up mountings, a pixel of an allowed cell can lie up to
  about 0.3 degree beyond the degree limit (also outside the plane inside the horizon band), and at long range (towards 70 m) about 0.2 m
  beyond the metre limit."""
  error = rounded_error(error_deg, params)
  height, lens_y = float(model.position[2]), float(model.position[1])
  if not (math.isfinite(half_width) and half_width > 0 and math.isfinite(height) and height > 0 and math.isfinite(lens_y)):
    raise ValueError("car or mounting size")
  a, el, bad, _ = geometry(model, side)
  sign = 1.0 if side == "left" else -1.0
  down = np.maximum(-np.sin(np.radians(el)), 1e-6)
  r = height / down
  outside = sign * lens_y - half_width + r * np.sin(np.radians(a))
  close = outside <= np.maximum(0.0, params.limit_m - r * math.sin(math.radians(error)))
  car_side = (a <= 0) & ((el >= 0) | close)
  beyond = (el < -params.horizon_deg) & (a <= max(0.0, params.limit_deg - error)) & close
  return (car_side | beyond) & ~bad


def grow(mask, margin_px):
  """the mask grown by every cell shift that is at most `margin_px` long (no wrap around the picture)."""
  n = int(margin_px // SCALE)
  padded = np.pad(mask, n)
  out = np.zeros_like(mask)
  for i in range(-n, n + 1):
    for j in range(-n, n + 1):
      if SCALE * math.hypot(i, j) <= margin_px:
        out |= padded[n + i:n + i + mask.shape[0], n + j:n + j + mask.shape[1]]
  return out


def cut_mask(columns, model, side, half_width, error_deg, params=PARAMS):
  """-> bool (rows, columns): the learned region grown by the margin, inside the limits."""
  rows, width = grid(model)
  columns = checked_columns(columns, width, rows)
  allowed = allowed_mask(model, side, half_width, error_deg, params)
  front = bool(np.asarray(model.rotation(), float)[0, 2] > 0)
  return grow(region(columns, front == (side == "left"), width), params.margin_px) & allowed


class LineCut:
  """the cut of one camera applied to line points (sensor pixels)."""

  def __init__(self, mask, model, side, half_width, params=PARAMS):
    if not (isinstance(mask, np.ndarray) and mask.dtype == bool and mask.shape == grid(model)):
      raise ValueError("mask: bool, the grid of the camera model, expected")
    if side not in ("left", "right") or not (math.isfinite(half_width) and half_width > 0):
      raise ValueError("side or half width")
    self.mask, self.model, self.side, self.half_width, self.params = mask.copy(), model, side, half_width, params
    self.R, self.p = np.asarray(model.rotation(), float), np.asarray(model.position, float)

  def cut(self, us, vs, error_deg):
    """line points (sensor pixels, the decoder's order) -> `Cut`.  The only way to cut: the pieces never come without the near-edge flag.

    `outside` lists the cut points whose road point lies outside our car's side, counted from `range sin(error)` inside it (with an angle
    error a real curb outside can be computed as inside); any listed point makes the near edge unknown.  `error_deg`: the stated angle
    error, as for the mask.  When it is missing (None), not a number or above the gate, every cut point is listed and the near edge is
    unknown, also when no point was cut."""
    us, vs = list(us), list(vs)
    on = [self._on_body(u, v) for u, v in zip(us, vs, strict=True)]
    outside, unknown = self._outside(us, vs, [i for i, b in enumerate(on) if b], error_deg)
    return Cut(self._pieces(on), unknown, outside)

  def _on_body(self, u, v):
    c = ownmask.mask_cell(u, v, self.model.width, self.model.height, self.mask.shape)
    return c is not None and bool(self.mask[c])

  @staticmethod
  def _pieces(on):
    pieces, start = [], None
    for i, ok in enumerate([*(not b for b in on), False]):
      if ok and start is None:
        start = i
      elif not ok and start is not None:
        if i - start >= 2:
          pieces.append(np.arange(start, i))
        start = None
    return pieces

  def _outside(self, us, vs, cut, error_deg):
    """-> (indices, near edge unknown)."""
    try:
      slack = math.sin(math.radians(rounded_error(error_deg, self.params)))
    except (TypeError, ValueError):
      return cut, True
    sign = 1.0 if self.side == "left" else -1.0
    out = []
    for i in cut:
      g = ownmask.road_point(self.model, self.R, self.p, us[i], vs[i])
      if g is not None and sign * g[1] - self.half_width > -slack * math.hypot(g[0] - self.p[0], g[1] - self.p[1], self.p[2]):
        out.append(i)
    return out, bool(out)


def _simplify(points, tolerance):
  """Douglas-Peucker: the indices to keep."""
  keep = {0, len(points) - 1}
  todo = [(0, len(points) - 1)]
  while todo:
    i, j = todo.pop()
    if j - i < 2:
      continue
    a, d = points[i], points[j] - points[i]
    rel = points[i + 1:j] - a
    t = np.clip(rel @ d / max(float(d @ d), 1e-12), 0, 1)
    dist = np.linalg.norm(rel - t[:, None] * d, axis=1)
    k = int(dist.argmax())
    if dist[k] > tolerance:
      keep.add(i + 1 + k)
      todo += [(i, i + 1 + k), (i + 1 + k, j)]
  return sorted(keep)


def to_polygon(columns, car_right, width=1920):
  """-> `UnlimitedOutline`: the learned region as one polygon in sensor pixels, at most 256 corners (as the outline file of `ownmask` takes
  them).  `width`: of the sensor; the height follows from the number of rows.

  WARNING: the polygon is the learned outline as it is, NOT limited by the mounting angles.  Only `cut_mask` limits what may be cut.  Never
  give this polygon to a box / vehicle filter or to anything else that drops detections with it: a filter would cut all of it, and grow it
  by its own margin."""
  columns = checked_columns(columns, width // SCALE)
  height = len(columns) * SCALE
  # the line runs along the edge of the first covered cell, through the middle of every row
  u = (columns + (0 if car_right else 1)) * SCALE - 0.5
  v = (np.arange(len(columns)) + 0.5) * SCALE - 0.5
  line = np.c_[u, v]
  line = np.r_[[[u[0], -0.5]], line, [[u[-1], height - 0.5]]]
  edge = float(width) if car_right else -0.5
  tolerance = POLYGON_TOLERANCE_PX
  while True:
    kept = line[_simplify(line, tolerance)]
    if len(kept) + 2 <= POLYGON_CORNERS:
      break
    tolerance *= 2
  return UnlimitedOutline(tuple((float(x), float(y)) for x, y in [(edge, -0.5), *kept, (edge, height - 0.5)]))
