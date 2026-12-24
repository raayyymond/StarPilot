"""Nearest road edge / kerb beside us, per side, as its own published signal.

The shape is the one of line-design (e2e-review/line-design/DESIGN.md section 0, `linemap.near_edge`): valid, dist, sigma, x_from, x_to, age,
line_id.  valid False = NOT KNOWN: never "no edge" and never "free".  When the line map is merged its NearEdge is passed to the tracker as it
is (`Picture.edges[side]`).  Until then `EdgeFilter` makes the same thing out of today's tracked edge slot ('EL' / 'ER' at fixed stations),
with REVIEW 4.2's validity rules, which also reject the impossible positions (60 m ... 1,500 km) today's tracker can put out."""
from dataclasses import dataclass
import math

import numpy as np


@dataclass
class NearEdge:
  valid: bool = False
  dist: float = math.nan      # m from our BODY side to the edge at its nearest point along our body (>= 0)
  sigma: float = math.nan     # m, one standard deviation
  x_from: float = math.nan    # stretch along our body where the edge is known, vehicle frame (rear axle = 0)
  x_to: float = math.nan
  age: float = math.nan       # s since the edge was last seen
  line_id: int = -1
  source: str = "map"         # "slot": made from today's tracked edge slot; only that may ever raise noLane


class EdgeFilter:
  """adapter over today's edge stations -> NearEdge."""

  def __init__(self, side, half_width, cfg):
    """side: +1 left, -1 right."""
    self.side, self.half_width, self.cfg = side, half_width, cfg
    self.since = None       # time from which the conditions have held
    self.last = None        # (t, dist, sigma, x_from, x_to) of the last passing step

  def check(self, xs, ys, known, var=None):
    """-> (dist, sigma, x_from, x_to) when the stations beside us describe one plausible edge, else None."""
    c = self.cfg
    xs, ys = np.asarray(xs, float), np.asarray(ys, float)
    with np.errstate(invalid="ignore"):
      m = np.asarray(known, bool) & np.isfinite(ys) & (np.abs(ys) < c.edge_abs_max) & (xs >= c.edge_x0 - 1e-6) & (xs <= c.edge_x1 + 1e-6)
    if int(m.sum()) < c.edge_min_n:
      return None
    y = ys[m] * self.side
    if not float(y.max() - y.min()) < c.edge_spread:
      return None
    dist = float(y.min()) - self.half_width
    if not c.edge_gap_min <= dist <= c.edge_gap_max:
      return None
    sig = 0.0
    if var is not None:
      v = np.asarray(var, float)[m]
      v = v[np.isfinite(v) & (v >= 0)]
      sig = math.sqrt(float(np.median(v))) if len(v) else 0.0
    return dist, max(sig, c.edge_sigma_floor), float(xs[m].min()), float(xs[m].max())

  def update(self, t, xs=None, ys=None, known=None, var=None):
    got = None if xs is None else self.check(xs, ys, known, var)
    if got is not None:
      if self.last is None or t - self.last[0] > self.cfg.edge_drop_s + 1e-6:
        self.since = t
      self.last = (t, *got)
    if self.last is None:
      return NearEdge()
    age = t - self.last[0]
    if age > self.cfg.edge_drop_s + 1e-6 or self.last[0] - self.since < self.cfg.edge_hold_s - 1e-6:
      return NearEdge()
    _, dist, sig, x0, x1 = self.last
    return NearEdge(True, dist, sig, x0, x1, max(age, 0.0), source="slot")
