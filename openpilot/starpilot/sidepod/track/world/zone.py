"""Side-zone decision of one side (REVIEW 4, brief changes a-c, f).  side: +1 left, -1 right; every distance is measured from our BODY edges.

Order of the answer:
  1. external reason (pod link, calibration, ...)     unknown / <reason>
  2. first warmup_s after start                       unknown / warmup
  3. a confirmed vehicle overlaps the zone, seen now  occupied / vehicle
  4. one overlapped it and is not yet accounted for   occupied / hold     (until the zone is seen empty or it is tracked elsewhere, latch_s cap)
  5. switch no_lane ON and today's edge slot says
     dist + edge_sigma_k sigma < edge_no_lane, steady
     for edge_no_lane_steady_s                         occupied / noLane     (OFF by default; never from the line map)
  6. clear_share of the cells seen empty              free
  7. otherwise                                        unknown / noEvidence
A vehicle still detected only by a box partly on our body (its centre on the body) renews its hold and cannot be released as "seen empty".
The release of a held vehicle always asks for all sample cells, whatever an edge says.
`narrow` (edge_no_lane <= edge < edge_narrow) is a flag beside any answer; it never blocks."""
import collections
import copy
from dataclasses import dataclass
import math

import numpy as np

from ..zone import ZoneConfig, p_overlap
from .config import WorldConfig

VEHICLE_CLASSES = (0, 1, 2, 4)      # classes that latch (C: pedestrians count only while seen)


@dataclass
class ZoneAnswer:
  state: str                  # occupied | free | unknown
  cause: str = ""             # vehicle | hold | noLane | noEvidence | warmup | <external reason> | ""
  narrow: bool = False
  share: float = 0.0          # share of the drivable cells seen empty in the window
  ids: tuple = ()
  probability: float = 0.0    # 0 while unknown; at least p_on while occupied (a hold has no live track to compute it from)


@dataclass
class ZoneTrack:
  """what the zone needs of one track, in the vehicle frame."""
  id: int
  cls: int
  x: float
  y: float
  heading: float
  length: float
  width: float
  cov: np.ndarray             # 3x3 over (x, y, heading)
  age: float                  # s since the last box
  p_exist: float = 1.0
  t_body: float = -math.inf   # time of the last box of it that lies partly on our body (centre on the body)


def rect_zone(cfg_zone: ZoneConfig, side):
  x0, x1, (y0, y1) = cfg_zone.bsz(side)
  return x0, x1, y0, y1


def overlap_p(tk: ZoneTrack, cfg_zone, side):
  """probability that the track's footprint overlaps the zone, position uncertainty included (zone.p_overlap of the product)."""
  # the right side is asked as the mirrored left side: p_overlap's sample offsets are not symmetric, so a mirrored scene would else differ
  m = np.diag([1.0, side, side])
  o = dict(x=np.array([tk.x, side * tk.y]), rect=np.array([tk.x, side * tk.y, side * tk.heading, tk.length, tk.width]), rect_P=m @ tk.cov @ m)
  return p_overlap(o, rect_zone(cfg_zone, 1), 1.0)


def cells(cfg_zone: ZoneConfig, side, cfg=None):
  """the 33 sample points of the zone, anchored on our body edges."""
  cfg = cfg or WorldConfig()
  x0, x1 = cfg_zone.ego_rear - cfg_zone.bsz_behind, cfg_zone.ego_front
  xs = np.linspace(x0 + cfg.cell_inset_rear, x1 - cfg.cell_inset_front, cfg.cells_along)
  ys = side * (cfg_zone.ego_half_width + np.array(cfg.cell_gaps))
  return np.array([[x, y] for y in ys for x in xs])


def seen_through(points, origin, az, rng, cfg):
  """bool per point: a ray from `origin` (vehicle frame) with this bearing reached something farther than the point."""
  if len(az) == 0:
    return np.zeros(len(points), bool)
  d = points - np.asarray(origin, float)
  ca, cr = np.arctan2(d[:, 1], d[:, 0]), np.hypot(d[:, 0], d[:, 1])
  az, rng = np.asarray(az, float), np.asarray(rng, float)
  diff = np.abs((az[:, None] - ca + math.pi) % (2 * math.pi) - math.pi)
  with np.errstate(invalid="ignore"):
    return ((diff < cfg.cell_bearing) & (rng[:, None] > cr + cfg.cell_behind)).any(0)


class SideZone:
  def __init__(self, side, cfg_zone, cfg):
    self.side, self.cfg = side, cfg
    self.window = collections.deque()       # (t, camera, bool per cell)
    self.latch = {}                         # track id -> time it was last seen overlapping the zone
    self.body = {}                          # track id -> time of its last box partly on our body (while latched)
    self.released_t = None
    self.t0 = None
    self.nl_since = self.nl_last = None     # noLane condition: true since / last true
    self.set_zone(cfg_zone)

  def set_zone(self, cfg_zone):
    """another ego car: new sample points; what was seen empty is for the old points and is dropped, holds are kept."""
    self.zone = cfg_zone
    self.cells = cells(cfg_zone, self.side, self.cfg)
    self.window.clear()

  def add_view(self, t, origin, az, rng, cam=None):
    self.window.append((t, cam, seen_through(self.cells, origin, az, rng, self.cfg)))

  def drop_camera(self, cam):
    self.window = collections.deque(w for w in self.window if w[1] != cam)

  def restart(self, t):
    """the clock jumped: evidence and timers go, holds stay (counted from the new time), warm-up runs again."""
    self.window.clear()
    self.latch = dict.fromkeys(self.latch, t)
    self.body, self.released_t, self.t0 = {}, None, None
    self.nl_since = self.nl_last = None

  def copy(self):
    c = copy.copy(self)
    c.window, c.latch, c.body = collections.deque(self.window), dict(self.latch), dict(self.body)
    return c

  def merged(self, old_id, new_id):
    """the tracker merged `old_id` into `new_id`: what the old one holds, the new one holds."""
    for d in (self.latch, self.body):
      if old_id in d:
        d[new_id] = max(d.pop(old_id), d.get(new_id, -math.inf))

  def drivable(self, edge):
    """cells not behind a valid edge: only along the stretch the edge is known on, and only by more than edge_sigma_k sigma beyond it.
    Used for the answer `free`; the release of a held vehicle asks for every cell."""
    if edge is None or not edge.valid:
      return np.ones(len(self.cells), bool)
    c = self.cfg
    out = self.cells[:, 1] * self.side - self.zone.ego_half_width
    along = (self.cells[:, 0] >= edge.x_from - c.cell_edge_margin) & (self.cells[:, 0] <= edge.x_to + c.cell_edge_margin)
    return ~(along & (out > edge.dist + c.edge_sigma_k * edge.sigma))

  def seen_share(self, t, edge, after=None):
    c = self.cfg
    while self.window and t - self.window[0][0] > c.clear_window_s + 1e-6:
      self.window.popleft()
    got = np.zeros(len(self.cells), bool)
    for tw, _, m in self.window:
      if after is None or tw > after + 1e-6:
        got |= m
    d = self.drivable(edge)
    return float(got[d].mean()) if d.any() else 0.0

  def no_lane(self, t, edge):
    """switch on, today's edge slot (never the line map), near enough with its uncertainty, steady."""
    c = self.cfg
    if not (c.no_lane and edge is not None and edge.valid and getattr(edge, "source", "map") == "slot"
            and edge.dist + c.edge_sigma_k * edge.sigma < c.edge_no_lane):
      return False
    if self.nl_since is None or t - self.nl_last > c.edge_drop_s + 1e-6:
      self.nl_since = t
    self.nl_last = t
    return t - self.nl_since >= c.edge_no_lane_steady_s - 1e-6

  def step(self, t, tracks, edge=None, reason=None):
    """tracks: ZoneTrack of the confirmed tracks."""
    c = self.cfg
    if self.t0 is None:
      self.t0 = t
    narrow = bool(edge is not None and edge.valid and c.edge_no_lane <= edge.dist < c.edge_narrow)
    no_lane = self.no_lane(t, edge)
    seen, q = [], 1.0
    for tk in tracks:
      po = overlap_p(tk, self.zone, self.side)
      inside = po >= c.p_on
      if tk.cls in VEHICLE_CLASSES and t - tk.t_body <= c.zone_seen_s + 1e-6 and (inside or tk.id in self.latch):
        self.latch[tk.id] = max(tk.t_body, self.latch.get(tk.id, -math.inf))
        self.body[tk.id] = max(tk.t_body, self.body.get(tk.id, -math.inf))
      if po > 0:
        q *= 1.0 - min(1.0, tk.p_exist) * po
      if tk.age <= c.zone_seen_s + 1e-6:
        if inside:
          seen.append(tk.id)
          if tk.cls in VEHICLE_CLASSES:
            self.latch[tk.id] = max(t - tk.age, self.latch.get(tk.id, -math.inf))
          else:
            self.released_t = t       # a pedestrian: held rel_s only
        elif tk.id in self.latch:     # tracked elsewhere
          del self.latch[tk.id]
          self.released_t = t
    share = self.seen_share(t, edge)
    for i, t_in in list(self.latch.items()):
      tb = self.body.get(i, -math.inf)
      if t - t_in > c.latch_s + 1e-6:
        del self.latch[i]
      elif i not in seen and t - tb > c.clear_window_s + 1e-6 and self.seen_share(t, None, after=max(t_in, tb)) >= c.clear_share:
        del self.latch[i]             # the zone was seen empty (every cell) after that vehicle's last box
    self.body = {i: v for i, v in self.body.items() if i in self.latch}
    ids = tuple(sorted(set(seen) | set(self.latch)))

    def ans(state, cause):
      p = 0.0 if state == "unknown" else max(1.0 - q, c.p_on) if state == "occupied" else 1.0 - q
      return ZoneAnswer(state, cause, narrow, share, ids, p)

    if reason is not None:
      return ans("unknown", reason)
    if t - self.t0 < c.warmup_s:
      return ans("unknown", "warmup")
    if seen:
      return ans("occupied", "vehicle")
    if self.latch or (self.released_t is not None and t - self.released_t < c.rel_s):
      return ans("occupied", "hold")
    if no_lane:
      return ans("occupied", "noLane")
    if share >= c.clear_share:
      return ans("free", "")
    return ans("unknown", "noEvidence")
