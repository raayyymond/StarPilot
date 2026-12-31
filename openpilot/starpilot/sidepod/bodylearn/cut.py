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
  `near_edge_unknown`: the conservative default over every kind of line, True when any point is listed (or the cut was refused).
  `outside`: indices of the cut points of THIS line that may be road outside our side.  Two parts of them, for the near-edge signal:
  `beside`, whose computed road point lies between our rear and front end, and `above`, computed above the horizon (no road point) but still
  possibly road within the error.  The other listed points are computed ahead of or behind our car.

  `refused`: True only when the cut was refused and nothing was removed (the lists are then empty): the edge is unknown, build a new
  `LineCut`, do not use the line.

  THE NEAR-EDGE CONSUMER MUST look at `refused` first, then count per line, `len(beside) + len(above)`, for the kinds of line it uses, and MUST NOT act on
  `near_edge_unknown` alone: any line with one listed point sets that, lines of a kind the consumer does not use too.
  (As a tuple the result is always true, so it cannot pass for "nothing cut".)"""
  pieces: list
  near_edge_unknown: bool
  outside: list
  beside: list
  above: list
  refused: bool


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


def stated_errors(rpy_std_deg, params=PARAMS):
  """-> the stated errors (roll, pitch, yaw), degrees, each rounded up as the cut takes it, else None.  A tuple or list of three plain int /
  float, each from 0 to its own gate."""
  gates = (params.gate_roll_std_deg, params.gate_pitch_std_deg, params.gate_yaw_std_deg)
  if type(rpy_std_deg) not in (tuple, list) or len(rpy_std_deg) != 3 or not all(type(x) in (int, float) for x in rpy_std_deg):
    return None
  if not all(0 <= x <= gate for x, gate in zip(rpy_std_deg, gates, strict=True)):          # False for NaN and infinities
    return None
  return tuple(math.ceil(x / params.error_step_deg - 1e-9) * params.error_step_deg for x in rpy_std_deg)


def ray_error_deg(errors, pitch_down_deg):
  """-> degrees: how far a ray can be from where the angles say, when roll, pitch and yaw are each wrong by at most `errors`.  The root
  sum of squares of the three, and a term for roll with yaw: their axes are not at right angles on a pod that looks down (the cosine of
  the angle between them is the sine of the pitch), so two errors add up to more than their squares."""
  roll, pitch, yaw = errors
  lean = math.sin(math.radians(min(90.0, abs(pitch_down_deg) + pitch)))
  return math.sqrt(roll * roll + pitch * pitch + yaw * yaw + 2.0 * roll * yaw * lean)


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
  """the cut of one camera applied to line points (sensor pixels).  It builds its own mask, so the error the mask was made with is known."""

  def __init__(self, columns, model, side, half_width, ends, rpy_std_deg, params=PARAMS):
    """`ends`: (rear, front) of our car along x, m in the vehicle frame, for `Cut.beside`.  `rpy_std_deg`: the stated angle errors (roll, pitch, yaw) in force, degrees.  The mask takes the larger of roll and yaw
    (`cut_mask`).  ValueError for what `cut_mask` refuses, for errors that are not three numbers inside the gates and for ends that are not
    two finite numbers, rear first."""
    if stated_errors(rpy_std_deg, params) is None:
      raise ValueError("rpy_std_deg")
    if not (type(ends) in (tuple, list) and len(ends) == 2 and all(type(x) in (int, float) and math.isfinite(x) for x in ends) and
            ends[0] < ends[1]):
      raise ValueError("ends")
    self.ends = tuple(ends)
    self.error_deg = max(rpy_std_deg[0], rpy_std_deg[2])
    self.mask = cut_mask(columns, model, side, half_width, self.error_deg, params)
    self.model, self.side, self.half_width, self.params = model, side, half_width, params
    self.R, self.p = np.asarray(model.rotation(), float), np.asarray(model.position, float)

  def cut(self, us, vs, rpy_std_deg):
    """the points of ONE line (sensor pixels, the decoder's order) -> `Cut`.  One call per line: the counts in the result are that line's.  The only way to cut: the pieces never come without the near-edge flag.

    `rpy_std_deg`: the stated angle errors (roll, pitch, yaw) in force now.  REFUSED, when they are not three numbers inside the gates or
    give another error than the mask was made with (the larger of roll and yaw, rounded up): then NOTHING is cut, `outside`, `beside` and
    `above` are empty, `refused` is True and the near edge is unknown, also for no points.  The caller then builds a new `LineCut`.  (Nothing was removed, so
    no curb is hidden; lines on our own body are then in what the caller gets.)

    `outside` lists the cut points that may be road outside our car's side: some error of the angles, each within the stated one, puts
    the point there.  Any listed point sets `near_edge_unknown` (see `Cut` for what a consumer counts).  `beside` uses the road point
    as computed with the angles told, so an angle error can move a point past our rear or front end: it is then in `outside` only.  This holds for points computed above the horizon too.  It covers
    angle errors only, not a wrong lens, lens position or half width, and only points on the road."""
    us, vs = list(us), list(vs)
    errors = stated_errors(rpy_std_deg, self.params)
    if errors is None or rounded_error(max(rpy_std_deg[0], rpy_std_deg[2]), self.params) != rounded_error(self.error_deg, self.params):
      return Cut(self._pieces([False for _ in zip(us, vs, strict=True)]), True, [], [], [], True)
    on = [self._on_body(u, v) for u, v in zip(us, vs, strict=True)]
    outside = self._outside(us, vs, [i for i, b in enumerate(on) if b], errors)
    unknown = bool(outside)
    beside, above = self._split(us, vs, outside)
    return Cut(self._pieces(on), unknown, outside, beside, above, False)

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

  def _outside(self, us, vs, cut, errors):
    """-> the cut points that may be road outside our side.  A road point is outside our side exactly when its ray from the lens is on the
    outer side of the plane through the lens and our side line on the road; a ray that is at most `off` wrong can only be there, and only
    be road, if the computed ray is less than `off` from that side of the plane and less than `off` above the horizon."""
    sign = 1.0 if self.side == "left" else -1.0
    normal = np.array([0.0, sign * self.p[2], -(sign * self.p[1] - self.half_width)])
    normal /= np.linalg.norm(normal)
    off = math.sin(math.radians(ray_error_deg(errors, math.degrees(math.asin(max(-1.0, min(1.0, -self.R[2, 2])))))))
    out = []
    for i in cut:
      d = self.R @ self.model.pixel_to_ray(float(us[i]), float(vs[i]))[0]
      if not d[2] >= off and not float(d @ normal) <= -off:                    # a ray that is not a number is listed
        out.append(i)
    return out

  def _split(self, us, vs, listed):
    """-> (beside, above) of the listed points; see `Cut`."""
    beside, above = [], []
    for i in listed:
      d = self.R @ self.model.pixel_to_ray(float(us[i]), float(vs[i]))[0]
      if not d[2] < -ownmask.ROAD_MIN_DOWN:                                    # no road point; a ray that is not a number too
        above.append(i)
      elif self.ends[0] <= self.p[0] + d[0] * self.p[2] / -d[2] <= self.ends[1]:
        beside.append(i)
    return beside, above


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
