"""The own-body outline learner: where our own car ends in one pod camera picture.  One `Learner` per camera; a pure library (no process
imports it).

An edge of our own car keeps its place and direction in every picture taken while we drive; road, traffic, shadows and moving reflections
average out.  Per cell the soft unit gradient is averaged as an orientation tensor; a dynamic program finds the cheapest path from the top row to the
bottom row through that map, near the body plane given by the mounting angles (the plane through the lens parallel to our car's side).
"""
from dataclasses import dataclass
import math

import numpy as np

from openpilot.starpilot.sidepod import ownmask
from openpilot.starpilot.sidepod.bodylearn.params import PARAMS, SCALE

SIDES = ("left", "right")
NO_GAP = 1e9


def grid(model):
  """-> (rows, columns) of the cell grid of a camera model."""
  w, h = model.width, model.height
  if not (type(w) is int and type(h) is int and 16 * SCALE <= w <= 8192 and 16 * SCALE <= h <= 8192 and w % SCALE == 0 and h % SCALE == 0):
    raise ValueError("picture size")
  return h // SCALE, w // SCALE


def geometry(model, side):
  """per cell of the lens `model` in force -> (a, el, bad, R): `a` the angle outside the body plane (degrees, positive away from our car),
  `el` the elevation of the ray (degrees), `bad` cells the lens model gives no ray for (a = el = 0 there), R the mounting rotation."""
  if side not in SIDES:
    raise ValueError("side")
  grid(model)
  lens = model.lens
  R = np.asarray(model.rotation(), float)
  if not np.isfinite(R).all():
    raise ValueError("mounting angles")
  rays = ownmask.lens_rays(model.width, model.height, lens.fx, lens.fy, lens.cx, lens.cy, tuple(lens.k)) @ R.T
  sign = 1.0 if side == "left" else -1.0
  with np.errstate(invalid="ignore"):
    a = np.degrees(np.arcsin(np.clip(sign * rays[..., 1], -1, 1)))
    el = np.degrees(np.arcsin(np.clip(rays[..., 2], -1, 1)))
  bad = ~(np.isfinite(a) & np.isfinite(el))
  a[bad] = 0
  el[bad] = 0
  return a, el, bad, R


class Prior:
  """what the mounting angles say about one camera, before anything is learned."""

  def __init__(self, model, side, params=PARAMS):
    self.side, self.road_row = side, params.road_row
    self.a, self.el, self.bad, R = geometry(model, side)
    self.front = bool(R[0, 2] > 0)                                  # from the rotation, never from the camera number
    self.car_right = self.front == (side == "left")                # our car is on the right of the picture
    self.height, self.width = grid(model)
    self.rows = np.arange(self.height)
    lens = model.lens
    z = ownmask.lens_rays(model.width, model.height, lens.fx, lens.fy, lens.cx, lens.cy, tuple(lens.k))[..., 2]        # cos off the axis
    with np.errstate(invalid="ignore"):
      self.rim = ~(z >= math.cos(math.radians(params.rim_deg)))
    self.plane = self._plane_columns()

  def _plane_columns(self):
    """column of the body plane per row (float), in "car on the right" columns."""
    a = np.where(self.bad, np.nan, self.a)
    s = a if self.car_right else a[:, ::-1]                        # falls from + (world) to - (car) toward the car side
    c = np.full(self.height, np.nan)
    for v in range(self.height):
      j = np.flatnonzero((s[v, :-1] >= 0) & (s[v, 1:] < 0))
      if len(j):
        c[v] = j[0] + s[v, j[0]] / (s[v, j[0]] - s[v, j[0] + 1])
    ok = np.isfinite(c)
    if ok.sum() < 2:
      raise ValueError("the body plane is not in this picture")
    return np.interp(self.rows, np.flatnonzero(ok), c[ok])

  def road_rows(self, columns):
    """rows where the line is below the horizon (and not at the very top of the picture)."""
    return (self.el[self.rows, columns] < 0) & (self.rows > self.road_row)


# ------------------------------------------------------------------------------------------------------------ evidence of one picture
def grad(g):
  g = np.pad(g.astype(np.float32), 1, mode="edge")
  return (g[1:-1, 2:] - g[1:-1, :-2]) * 0.5, (g[2:, 1:-1] - g[:-2, 1:-1]) * 0.5


def blur(g):
  p = np.pad(g.astype(np.float32), 1, mode="edge")
  p = (p[:-2] + 2 * p[1:-1] + p[2:]) * 0.25
  return (p[:, :-2] + 2 * p[:, 1:-1] + p[:, 2:]) * 0.25


def open_road(prior, params=PARAMS):
  return (prior.a > params.road_out_deg) & (prior.el < -params.road_below_deg) & ~prior.rim & ~prior.bad


def picture_evidence(grey, prior, params=PARAMS):
  """one picture -> the three maps (xx, yy, xy) of its soft unit gradient, in 0..1.  The only brightness number is the noise floor,
  and it comes from this picture's own open-road side, so the maps do not depend on the brightness scale."""
  gx, gy = grad(blur(grey))
  m2 = gx * gx + gy * gy
  m, road = np.sqrt(m2), open_road(prior, params)
  if prior.side == "right":                                        # the sample below is taken in the same order on a mirrored pod
    m, road = m[:, ::-1], road[:, ::-1]
  if not road.any():
    raise ValueError("no open road in this picture")
  floor = max(float(np.median(m[road][::7])), params.noise_min)
  c = params.noise * floor
  k = 1.0 / (m2 + c * c)
  return np.stack([gx * gx * k, gy * gy * k, gx * gy * k])


def edge_map(T, params=PARAMS):
  """averaged maps -> (strength 0..1, n_x >= 0, n_y signed).  Strength is multiplied by the coherence: how much of all edge energy of a
  cell points the same way, so strong edges that keep changing their direction count for nothing."""
  xx, yy, xy = T
  d = np.sqrt((xx - yy) ** 2 + 4 * xy ** 2)
  th = 0.5 * np.arctan2(2 * xy, xx - yy)
  strength = np.clip((d - params.edge_from) / (params.edge_full - params.edge_from), 0, 1)
  coherence = np.sqrt((xx - yy) ** 2 + 4 * xy ** 2) / (xx + yy + params.coherence_eps)
  gate = np.clip((coherence - params.coherence_from) / (params.coherence_full - params.coherence_from), 0, 1)
  return strength * gate, np.cos(th), np.sin(th)


# ---------------------------------------------------------------------------------------------------------------------- the search
def path(T, prior, params=PARAMS, limit_deg=None):
  """-> (boundary column per row, edge support per row 0..1).  Rows are shifted so that the body plane is straight: without evidence the
  path runs parallel to the plane.  Below the "above" region the line is never more than `limit_deg` outside the plane."""
  cap = params.search_deg if limit_deg is None else limit_deg
  E, nx, ny = edge_map(T, params)
  a, el, rim = prior.a, prior.el, prior.rim
  if not prior.car_right:
    E, nx, ny, a, el, rim = E[:, ::-1], nx[:, ::-1], -ny[:, ::-1], a[:, ::-1], el[:, ::-1], rim[:, ::-1]
  E = np.where(rim, 0, E)
  down_v, down_u = np.gradient(el)                                 # the direction across the horizon, in the picture
  along = np.abs(nx * down_u + ny * down_v) > params.horizon_parallel * np.hypot(down_u, down_v)
  E = np.where((np.abs(el) < params.horizon_band_deg) & along, 0, E)
  up = el > params.up_deg
  pc = prior.plane
  slope = np.gradient(pc)[:, None]
  al = np.abs(nx - slope * ny) / np.sqrt(1 + slope ** 2)           # how well the edge lies along the plane's own direction
  out, inn = np.maximum(a, 0), np.maximum(-a, 0)
  steep = np.clip((-el - params.steep_deg) / 20, 0, 1)             # steeply down is the flat side right under the pod: it follows the plane
  pen = np.minimum((params.prior_in + params.prior_steep * steep) * inn, params.prior_in_max + steep) + \
        np.where(up, params.prior_up * out, params.prior_out * out)
  pen = pen + np.where((~up & (a > cap)) | (up & (a > params.cap_up_deg)), 1e3, 0)
  # a strong still edge left on the world's side belongs to our car (window frame, mirror, trim), so the outermost line wins
  near = np.where(up, a < params.cap_up_deg, a < cap)
  up_edge = np.clip((E - params.left_edge_up) / (1 - params.left_edge_up), 0, 1)
  road_edge = np.clip((E * al ** 8 - params.left_edge_road) / (1 - params.left_edge_road), 0, 1)
  miss = np.cumsum(params.left_weight * np.where(near, np.where(up, up_edge, road_edge), 0), 1)
  cv = 1 - E * np.maximum(al, nx) + pen + np.pad(miss, ((0, 0), (3, 0)))[:, :-3]
  ch = params.horizontal_cost * (1 - E * np.abs(ny)) + 1e-3
  shift = np.round(pc).astype(int)
  D = cv[0].copy()
  height, width = prior.height, prior.width
  J = np.zeros((height, width), np.int32)
  idx = np.arange(width)
  for v in range(1, height):
    o = np.clip(idx - (shift[v] - shift[v - 1]), 0, width - 1)     # come straight down in plane coordinates
    D = D[o]
    C = np.cumsum(ch[v])
    a1 = D - C
    m = np.minimum.accumulate(a1)
    jl = np.maximum.accumulate(np.where(a1 <= m, idx, 0))
    a2 = (D + C)[::-1]
    m2 = np.minimum.accumulate(a2)
    jr = (width - 1 - np.maximum.accumulate(np.where(a2 <= m2, idx, 0)))[::-1]
    left, right = C + m, m2[::-1] - C
    J[v] = o[np.where(left <= right, jl, jr)]
    D = np.minimum(left, right) + cv[v]
  b = np.zeros(height, int)
  b[-1] = int(D.argmin())
  for v in range(height - 1, 0, -1):
    b[v - 1] = J[v, b[v]]
  beyond = ~up & (a > cap)                                         # hard limit on every covered cell, whatever the path did
  limit = np.where(beyond.any(1), width - np.argmax(beyond[:, ::-1], 1), 0)
  b = np.minimum(np.maximum(b, limit), width - 1)
  support = (E * np.maximum(np.maximum(al, nx), np.abs(ny)))[prior.rows, b]
  return (b if prior.car_right else width - 1 - b), support


def region(columns, car_right, width):
  """the cells a column-per-row line covers: from the line to the car side of the picture."""
  c = np.arange(width)[None]
  b = np.asarray(columns)[:, None]
  return c >= b if car_right else c <= b


def outward_bump(columns, prior, params=PARAMS):
  """-> degrees: how far the line rises outward, relative to the body plane, above the lower of its two sides within `bump_rows` rows each
  way; the largest over the road rows (0 when there is none)."""
  columns = np.asarray(columns, int)
  a = prior.a[prior.rows, columns]
  road = prior.road_rows(columns) & ~prior.rim[prior.rows, columns]
  w, best = params.bump_rows, 0.0
  for r in np.flatnonzero(road):
    best = max(best, float(a[r] - max(a[max(0, r - w):r + 1].min(), a[r:r + w + 1].min())))
  return best


def horizon_bulge(columns, prior, params=PARAMS):
  """-> degrees: how much farther outside the body plane the line lies in the road rows just below the horizon than anywhere in the rows
  under them.  0 when no row is that near the horizon; infinite when there are such rows and nothing to compare them with."""
  columns = np.asarray(columns, int)
  a, el = prior.a[prior.rows, columns], prior.el[prior.rows, columns]
  road = (el < 0) & ~prior.rim[prior.rows, columns]           # every row that shows road: the ones just below the horizon are the point
  near = road & (el >= -params.horizon_rows_deg)
  under = road & (el < -params.horizon_rows_deg) & (el >= -params.horizon_below_deg)
  if not near.any():
    return 0.0
  return max(0.0, float(a[near].max() - a[under].max())) if under.any() else math.inf


# -------------------------------------------------------------------------------------------------------------------- picture gate
class Gate:
  """which pictures count: moving, far enough apart in road and time -> the number of the stretch, else None."""

  def __init__(self, params=PARAMS):
    self.params = params
    self.t = None
    self.road = None
    self.d = 0.0                        # road driven, m
    self.last_d, self.last_t = -math.inf, -math.inf
    self.stretch, self.stretch_d = 0, 0.0
    self.stopped = True
    self.fast_until = params.fast_m

  def hurry(self):
    self.fast_until = self.d + self.params.fast_m

  def accept(self, t, speed, learned, road=None, stopped=False):
    """`road`: an odometer reading at `t`, m, when the caller has one (then the road is its difference, not speed x time).  `stopped`: the
    car stood since the picture before."""
    p = self.params
    if not (math.isfinite(t) and math.isfinite(speed) and speed >= 0):
      return None
    if self.t is not None:
      if t < self.t:                    # the clock went back: start timing again, count no road
        self.t, self.last_t = t, -math.inf
        return None
      if road is None:
        self.d += speed * min(t - self.t, p.max_step_s)
    if road is not None:
      if math.isfinite(road):
        self.d += max(0.0, road - self.road) if self.road is not None else 0.0
        self.road = road
    self.t = t
    if stopped or speed < p.stop_speed:
      self.stopped = True
    spacing = p.step_learned_m if learned and self.d > self.fast_until else p.step_m
    if speed <= p.speed_min or self.d - self.last_d < spacing or t - self.last_t < p.step_s:
      return None
    if self.stopped or self.d - self.stretch_d >= p.stretch_m:
      self.stretch += 1
      self.stretch_d = self.d
      self.stopped = False
    self.last_d, self.last_t = self.d, t
    return self.stretch


# ----------------------------------------------------------------------------------------------------------------- the learner
@dataclass(frozen=True)
class Evidence:
  pictures: int = 0
  metres: float = 0.0
  stretches: int = 0
  half90: float = NO_GAP        # 90 % of the difference of the two independent halves over the road rows, sensor px
  halfMax: float = NO_GAP
  support: float = 0.0
  share: float = 0.0


class Learner:
  """states: learning, learned, rejected (the line no longer fits; learning again at the next block), gaveUp."""

  def __init__(self, prior, params=PARAMS):
    self.prior, self.params = prior, params
    self.paused = False
    self.reset()

  def restore(self, columns, evidence):
    """a stored outline comes back after a restart: learned and in use, re-checked against every new block.  It is judged on the new
    evidence only once that evidence is enough in quantity (pictures, road, stretches): until then a shortage is not a bad judgement."""
    columns = np.asarray(columns)
    if columns.shape != (self.prior.height,) or columns.dtype.kind not in "iu" or columns.min() < 0 or columns.max() >= self.prior.width:
      raise ValueError("columns: one integer per row, inside the picture, expected")
    self.reset("restored")
    self.state, self.line, self.used, self.latest = "learned", columns.astype(int), evidence, evidence
    self.ever_learned, self.judged, self.restored = True, True, True

  def reset(self, reason=""):
    """forget everything (a redo, a new seat)."""
    self.gate = Gate(self.params)
    self.reason = reason
    self.ever_learned = False
    self.road, self.road_at = 0.0, 0.0       # road covered by delivered pictures, and `gate.d` at the newest of them
    self._clear()

  def _clear(self):
    self.halves = np.zeros((2, 3, self.prior.height, self.prior.width), np.float32)
    self.n = [0, 0]
    self.state = "learning"
    self.line = None                    # the line in use, or the last good one
    self.candidate = None
    self.good, self.bad = 0, 0
    self.off = []
    self.latest, self.used = Evidence(), Evidence()
    self.fit, self.bump = math.nan, 0.0
    self.judged = False
    self.restored = False
    self.blocks = 0
    self.stretches = set()
    self.metres = 0.0
    self._drop_block()

  def _drop_block(self):
    self.cur = np.zeros((3, self.prior.height, self.prior.width), np.float32)
    self.k = 0
    self.cur_stretches = set()
    self.block_from = self.road

  def pause(self, flag):
    if flag and not self.paused:
      self._drop_block()
    elif self.paused and not flag:
      self.block_from = self.road
    self.paused = bool(flag)

  def knock(self):
    self.gate.hurry()

  @property
  def spacing(self):
    """road wanted between two pictures now, m"""
    p = self.params
    return p.step_learned_m if self.state == "learned" and self.gate.d > self.gate.fast_until else p.step_m

  def picture(self, t, speed, grey, road=None, stopped=False):
    """-> None, "block", "dark", "learned", "learning" or "rejected".  `grey` may be a function that returns the picture: it is called
    only when the gate takes this picture (None from it: the picture is skipped).  `road`, `stopped`: see `Gate.accept`."""
    lazy = callable(grey)
    if not lazy:
      self._check_grey(grey)
    if self.paused or self.state == "gaveUp":
      return None
    stretch = self.gate.accept(t, speed, self.state == "learned", road, stopped)
    event = None
    if stretch is not None and lazy:
      grey = grey()
      if grey is None:
        stretch = None
      else:
        self._check_grey(grey)
    if stretch is not None:                        # road without pictures never counts: one covers at most this much
      self.road += min(self.gate.d - self.road_at, max(self.params.step_learned_m, speed * self.params.max_step_s))
      self.road_at = self.gate.d
    if stretch is not None:
      self.k += 1
      self.cur += (picture_evidence(grey, self.prior, self.params) - self.cur) / self.k
      self.cur_stretches.add(stretch)
      if self.k >= self.params.block:
        event = self._block()
    if not self.ever_learned and self.block_from >= self.params.give_up_m:       # road of judged blocks only: a dark one is taken back
      self.state = "gaveUp"
    return event

  def _check_grey(self, grey):
    shape = (self.prior.height, self.prior.width)
    if not (isinstance(grey, np.ndarray) and grey.dtype == np.uint8 and grey.shape == shape):
      raise ValueError(f"picture: uint8 {shape} expected")

  # ---- judging
  def _gap(self, a, b):
    """-> (90 % over the road rows, largest farther below the horizon) of the distance of two lines, sensor px."""
    road = self.prior.road_rows(a)
    d = np.abs(a - b) * SCALE
    low = road & (self.prior.el[self.prior.rows, a] < -self.params.half_max_below_deg)
    return (float(np.percentile(d[road], 90)), float(d[low].max())) if low.any() else (NO_GAP, NO_GAP)

  def _inner(self, *lines):
    """per row the line that covers least: where the halves disagree nothing is claimed."""
    return np.max(lines, 0) if self.prior.car_right else np.min(lines, 0)

  def _along(self, T, line):
    """mean edge strength of the maps T along a line (best of +-2 cells), road rows."""
    e = np.where(self.prior.rim, 0, edge_map(T, self.params)[0])
    q = np.max([e[self.prior.rows, np.clip(line + k, 0, self.prior.width - 1)] for k in range(-2, 3)], 0)
    road = self.prior.road_rows(line)
    return float(q[road].mean()) if road.any() else 0.0

  def _fold(self, T, n, stretches, metres):
    i = self.blocks % 2
    m = min(self.n[i], self.params.max_pictures // 2 - n)
    self.halves[i] = (m * self.halves[i] + n * T) / (m + n)
    self.n[i] = m + n
    self.blocks += 1
    self.stretches |= stretches
    self.metres += metres

  def _block(self):
    p = self.params
    T, n, stretches, metres = self.cur.copy(), self.k, self.cur_stretches, self.road - self.block_from
    self._drop_block()
    b, support = path(T, self.prior, p)
    road = self.prior.road_rows(b)
    seen = float(support[road].mean()) if road.any() else 0.0
    if seen < p.dark_support:
      self.road = self.block_from = self.road - metres             # nothing to see: neither for nor against, and its road counts for
      return "dark"                                                # nothing, not towards giving up either
    before = self.state
    if self.state == "rejected":
      self.state = "learning"
    if self.state == "learned":
      own = self._along(T, self.line)
      if seen >= p.off_support and self._gap(b, self.line)[0] > p.off_p90_px and own < p.off_ratio * seen:
        self.off.append((T, n, stretches))
        if len(self.off) < p.off_blocks:
          return "block"
        new = self.off
        self._clear()
        for x in new:
          self._fold(*x, 0.0)
        self._judge()
        self.state, self.line = "rejected", None
        return "rejected"
      self.off = []
    self._fold(T, n, stretches, metres)
    self._judge()
    return self.state if self.state != before else "block"

  def _judge(self):
    p = self.params
    n = sum(self.n)
    if self.restored:
      if n < p.need_pictures or self.metres < p.need_metres or len(self.stretches) < p.need_stretches:
        return                                                      # a restored line stands until the new evidence can be judged
      self.restored = False
    T = (self.n[0] * self.halves[0] + self.n[1] * self.halves[1]) / n
    b, support = path(T, self.prior, p)
    road = self.prior.road_rows(b)
    gap = (NO_GAP, NO_GAP)
    if min(self.n) > 0:
      first, second = (path(x, self.prior, p)[0] for x in self.halves)
      gap = self._gap(first, second)
      b = self._inner(first, second, b)
    seen = float(support[road].mean()) if road.any() else 0.0
    share = float(region(b, self.prior.car_right, self.prior.width).mean())
    fits = True
    if self.prior.front:
      wide = path(T, self.prior, p, p.wide_deg)[0]
      inside = self.prior.road_rows(wide) & ~self.prior.rim[self.prior.rows, wide]
      self.fit = float(np.median(self.prior.a[self.prior.rows, wide][inside])) if inside.any() else math.nan
      fits = p.front_fit_min_deg <= self.fit <= p.front_fit_max_deg            # no road rows: does not fit
    self.bump = outward_bump(b, self.prior, p)
    self.latest = Evidence(n, float(self.metres), len(self.stretches), gap[0], gap[1], seen, share)
    good = (n >= p.need_pictures and self.metres >= p.need_metres and len(self.stretches) >= p.need_stretches and
            gap[0] <= p.half_p90_px and gap[1] <= p.half_max_px and seen >= p.support and share <= p.max_share and fits and
            self.bump <= p.max_bump_deg and horizon_bulge(b, self.prior, p) <= p.horizon_bulge_deg)
    self.good = self.good + 1 if good else 0
    self.bad = 0 if good else self.bad + 1
    self.judged, self.candidate = True, b
    if self.state == "learned":
      if good:
        self.line, self.used = b, self.latest                      # follow only while the evidence is good
      elif self.bad >= p.bad_blocks:
        self.state = "learning"                                    # the line is kept for comparison, not used
    elif self.good >= p.hold:
      self.state, self.line, self.used = "learned", b, self.latest
      self.ever_learned = True

  # ---- the evidence of a learner that has no line yet, kept over a restart
  def dump(self):
    """-> dict of arrays, without the unfinished block"""
    g = self.gate
    return {"halves": self.halves.astype(np.float16), "n": np.array(self.n), "stretches": np.array(sorted(self.stretches), np.int64),
            "scalars": np.array([self.metres, self.blocks, self.good, self.bad, self.block_from, g.d, g.stretch, g.fast_until], np.float64)}

  def load(self, data):
    """take what `dump` gave, into a fresh learner of the same prior.  ValueError for anything else."""
    halves, n, stretches, x = data["halves"], data["n"], data["stretches"], data["scalars"]
    if halves.shape != self.halves.shape or halves.dtype != np.float16 or n.shape != (2,) or x.shape != (8,) or stretches.ndim != 1 \
       or not np.isfinite(x).all() or not np.isfinite(halves).all() or (x < 0).any() or (n < 0).any() or n.sum() > self.params.max_pictures:
      raise ValueError("not evidence of this learner")
    self.reset("continued")
    self.halves, self.n = halves.astype(np.float32), [int(v) for v in n]
    self.stretches = {int(v) for v in stretches}
    self.metres, self.blocks, self.good, self.bad, self.road = float(x[0]), int(x[1]), int(x[2]), int(x[3]), float(x[4])
    g = self.gate
    g.d, g.stretch, g.fast_until = float(x[5]), int(x[6]), float(x[7])
    self.road_at, self.block_from = g.d, self.road

  # ---- what comes out
  @property
  def columns(self):
    return tuple(int(x) for x in self.line) if self.state == "learned" else None

  @property
  def evidence(self):
    return self.used if self.state == "learned" else self.latest

  @property
  def progress(self):
    p, e = self.params, self.latest
    if self.state == "learned":
      return 100
    if not self.judged:
      return min(9, self.k // 2)
    share = min(e.pictures / p.need_pictures, e.metres / p.need_metres, e.stretches / p.need_stretches, p.half_p90_px / max(e.half90, 1),
                p.half_max_px / max(e.halfMax, 1), e.support / p.support)
    return int(max(0, min(99, 100 * share)))
