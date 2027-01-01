"""Side-zone decision of one side (REVIEW 4, brief changes a-c, f).  side: +1 left, -1 right; every distance is measured from our BODY edges.

Order of the answer:
  1. external reason (pod link, calibration, ...)     unknown / <reason>
  2. first warmup_s after start                       unknown / warmup
  3. a confirmed vehicle overlaps the zone, seen now  occupied / vehicle
  4. one overlapped it and is not yet accounted for   occupied / hold     (until the zone is seen empty or it is tracked elsewhere, latch_s cap;
                                                                          rules.py long_hold: a long one only with most of the road seen empty)
  5. switch no_lane ON and today's edge slot says
     dist + edge_sigma_k sigma < edge_no_lane, steady
     for edge_no_lane_steady_s                         occupied / noLane     (OFF by default; never from the line map)
  6. clear_share of the cells seen empty              free               (rules.py: stricter numbers and what else must not be there;
                                                                          switch no_lane ON: only with a valid edge, unknown is not "no edge")
  7. otherwise                                        unknown / noEvidence
A vehicle still detected only by a box partly on our body (its centre on the body) renews its hold and cannot be released as "seen empty".
(Not one that long_hold keeps although its track is outside the zone.)
The release of a held vehicle always asks for all sample cells, whatever an edge says.
`narrow` (edge_no_lane <= edge < edge_narrow) is a flag beside any answer; it never blocks."""
import collections
import copy
from dataclasses import dataclass, replace
import math

import numpy as np

from ..zone import ZoneConfig, p_overlap
from .config import WorldConfig
from .rules import ZoneRules

LARGE = 1                           # largeVehicle
VEHICLE_CLASSES = (0, 1, 2, 4)      # classes that latch (C: pedestrians count only while seen)


@dataclass
class ZoneAnswer:
  state: str                  # occupied | free | unknown
  cause: str = ""             # vehicle | hold | noLane | noEvidence | warmup | <external reason> | ""
  narrow: bool = False
  share: float = 0.0          # share of the drivable cells seen empty in the window
  ids: tuple = ()
  probability: float = 0.0    # 0 while unknown; at least p_on while occupied (a hold has no live track to compute it from)
  block: str = ""             # which safety rule (rules.py) kept a zone that would read free at unknown: tentative | maybe | weakBox | withheld |
  #                             large | expired | dwell | stale ("" : none)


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
  both: bool = False          # seen by both cameras of one pod within ZoneRules.long_hold_both_s (filled only while long_hold is on)


def rect_zone(cfg_zone: ZoneConfig, side):
  x0, x1, (y0, y1) = cfg_zone.bsz(side)
  return x0, x1, y0, y1


def quad_in_rect(quad, rect, n=8):
  """does the outline of the quadrilateral (4 x 2, in order) come into the rectangle (x0, x1, y0, y1), or contain it?  n samples per side."""
  x0, x1, y0, y1 = rect
  q = np.asarray(quad, float)
  u = np.linspace(0.0, 1.0, n + 1)          # both ends included, so a mirrored box gives the mirrored samples
  p = (q[:, None] + u[:, None] * (np.roll(q, -1, 0) - q)[:, None]).reshape(-1, 2)
  if ((p[:, 0] >= x0) & (p[:, 0] <= x1) & (p[:, 1] >= y0) & (p[:, 1] <= y1)).any():
    return True
  c = np.array([(x0 + x1) / 2, (y0 + y1) / 2])
  e, d = np.roll(q, -1, 0) - q, c - q
  z = e[:, 0] * d[:, 1] - e[:, 1] * d[:, 0]
  return bool((z > 0).all() or (z < 0).all())


def overlap_p(tk: ZoneTrack, cfg_zone, side):
  """probability that the track's footprint overlaps the zone, position uncertainty included (zone.p_overlap of the product)."""
  # the right side is asked as the mirrored left side: p_overlap's sample offsets are not symmetric, so a mirrored scene would else differ
  # Element by element, as the C++ does: a matrix product would turn a covariance with an infinite entry into NaNs (0 x inf, a RuntimeWarning).
  # A covariance that is not finite is kept as it is and p_overlap's own guard answers it: overlapping when near, not when far.
  m = np.array([1.0, side, side])
  o = dict(x=np.array([tk.x, side * tk.y]), rect=np.array([tk.x, side * tk.y, side * tk.heading, tk.length, tk.width]), rect_P=tk.cov * np.outer(m, m))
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
  def __init__(self, side, cfg_zone, cfg, rules=None):
    self.side, self.cfg, self.rules = side, cfg, rules or ZoneRules()
    self.against = collections.deque()      # (t, camera, "weak" | "withheld", number of boxes that reach into the zone)
    self.ok_since = None                    # rule free_dwell_s: every condition of free has held since
    self.window = collections.deque()       # (t, camera, bool per cell)
    self.latch = {}                         # track id -> time it was last seen overlapping the zone
    self.body = {}                          # track id -> time of its last box partly on our body (while latched)
    self.kind = {}                          # track id -> its class (while latched)
    self.went = {}                          # rule long_hold: track id -> 1, a long vehicle held although its track went elsewhere (while latched)
    self.empty_since = {}                   # rule release_dwell_s: track id -> since when the release condition holds
    self.expired = None                     # rule expired_unknown: last sighting of a hold that ended by the time cap
    self.body_s = {}                        # rule body_cap: track id -> s of body-only renewal while we moved (while latched)
    self.capped = {}                        # rule body_cap: track id -> 1, the cap was reached: the hold no longer makes the zone `occupied`
    self.t_prev = None                      # rule body_cap: time of the step before
    self.clear_t = None                     # rule body_cap: last picture with a box clear of our body that reaches into the zone
    self.mis = {}                           # rule mismatch: track id -> its last sighting that was off and reached this side
    self.released_t = None
    self.t0 = None
    self.nl_since = self.nl_last = None     # noLane condition: true since / last true
    self.set_zone(cfg_zone)

  def set_zone(self, cfg_zone):
    """another ego car: new sample points; what was seen empty is for the old points and is dropped, holds are kept."""
    self.zone = cfg_zone
    self.cells = cells(cfg_zone, self.side, self.cfg)
    self.window.clear()
    self.against.clear()
    self.ok_since = None

  def add_against(self, t, kind, n, cam=None):
    """boxes of one picture that speak against an empty zone."""
    if n:
      self.against.append((t, cam, kind, n))

  def note_clear(self, t):
    """rule body_cap: a picture has a vehicle box, clear of our body, whose road outline reaches into the zone."""
    self.clear_t = t

  def add_view(self, t, origin, az, rng, cam=None):
    self.window.append((t, cam, seen_through(self.cells, origin, az, rng, self.cfg)))

  def drop_camera(self, cam):
    self.window = collections.deque(w for w in self.window if w[1] != cam)
    self.against = collections.deque(w for w in self.against if w[1] != cam)

  def restart(self, t):
    """the clock jumped: evidence and timers go, holds stay (counted from the new time), warm-up runs again."""
    self.window.clear()
    self.against.clear()
    self.ok_since = None
    self.latch = dict.fromkeys(self.latch, t)
    self.body, self.released_t, self.t0, self.empty_since = {}, None, None, {}
    self.expired = None if self.expired is None else t
    self.nl_since = self.nl_last = None
    self.t_prev = self.clear_t = None       # what body_cap has counted stays: it is an amount, not a clock reading
    self.mis = {}

  def copy(self):
    c = copy.copy(self)
    c.window, c.latch, c.body = collections.deque(self.window), dict(self.latch), dict(self.body)
    c.against, c.kind, c.empty_since = collections.deque(self.against), dict(self.kind), dict(self.empty_since)
    c.went = dict(self.went)
    c.body_s, c.capped = dict(self.body_s), dict(self.capped)
    c.mis = dict(self.mis)
    return c

  def merged(self, old_id, new_id):
    """the tracker merged `old_id` into `new_id`: what the old one holds, the new one holds."""
    held = [i for i in (old_id, new_id) if i in self.latch]
    went = bool(held) and all(i in self.went for i in held)    # one hold that asks for every point keeps the joint hold asking for it
    if any(i in self.went for i in held):
      self.empty_since.pop(new_id, None)
    self.went.pop(old_id, None)
    self.went.pop(new_id, None)
    if went:
      self.went[new_id] = 1
    # body_cap: the joint hold has counted as little as either of the two, and is capped only if every hold in it was
    counted = min((self.body_s.get(i, 0.0) for i in held), default=0.0)
    capped = bool(held) and all(i in self.capped for i in held)
    for i in (old_id, new_id):
      self.body_s.pop(i, None)
      self.capped.pop(i, None)
    if counted > 0:
      self.body_s[new_id] = counted
    if capped:
      self.capped[new_id] = 1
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

  def seen_share(self, t, edge, after=None, within=None):
    """within: only what was seen in the last so many s.  None: clear_window_s as ported to C++, where a late picture (out of time order) behind a newer
    one stays until that one is dropped, so it can count for longer."""
    c, r = self.cfg, self.rules
    base = max(c.clear_window_s, r.free_window_s or 0.0, r.release_window_s or 0.0)
    keep = max(base, r.long_hold_window_s if r.long_hold else 0.0)      # what is kept beyond `base` is for long_hold alone
    while self.window and t - self.window[0][0] > keep + 1e-6:
      self.window.popleft()
    got = np.zeros(len(self.cells), bool)
    older = within is None          # without an age test: from the front, leave out what would have been dropped without long_hold
    for tw, _, m in self.window:
      if older:
        if t - tw > base + 1e-6:
          continue
        older = False
      if (within is None or t - tw <= within + 1e-6) and (after is None or tw > after + 1e-6):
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

  def release_ok(self, key, t, t_in):
    """every sample point (whatever an edge says) seen empty after `t_in`, and that for release_dwell_s."""
    r = self.rules
    need = self.cfg.clear_share if r.release_share is None else r.release_share
    if self.seen_share(t, None, t_in, r.release_window_s) < need - 1e-9:
      self.empty_since.pop(key, None)
      return False
    return t - self.empty_since.setdefault(key, t) >= r.release_dwell_s - 1e-6

  def seen_enough_to_go(self, t, t_in):
    """rule long_hold: enough of the sample points seen empty, lately and after `t_in`."""
    r = self.rules
    return self.seen_share(t, None, t_in, r.long_hold_window_s) >= r.long_hold_share - 1e-9

  def ordinary_again(self, i):
    """a hold long_hold kept is an ordinary one again: nothing of its release dwell while kept counts for it."""
    if self.went.pop(i, None) is not None:
      self.empty_since.pop(i, None)

  def stays(self, t, tk):
    """rule long_hold, for a held vehicle whose track is now elsewhere: is it kept?"""
    r = self.rules
    if not (r.long_hold and (tk.id in self.went or tk.length >= r.long_hold_length or tk.both)):
      return False
    return not self.seen_enough_to_go(t, self.latch[tk.id])

  def why_not_free(self, t, tracks, tentative):
    """the safety rules that keep an apparently empty zone from reading free -> name of the first that applies, or ""."""
    r = self.rules
    while self.against and t - self.against[0][0] > max(r.weak_window_s, r.withheld_window_s) + 1e-6:
      self.against.popleft()

    def boxes(kind, window):
      return sum(n for tb, _, k, n in self.against if k == kind and t - tb <= window + 1e-6)

    if r.tentative_p is not None and any(k.age <= r.tentative_seen_s + 1e-6 and overlap_p(k, self.zone, self.side) >= r.tentative_p for k in tentative):
      return "tentative"
    if r.maybe_p is not None and any(overlap_p(k, self.zone, self.side) >= r.maybe_p for k in tracks):
      return "maybe"
    if r.weak_n and boxes("weak", r.weak_window_s) >= r.weak_n:
      return "weakBox"
    if r.withheld_n and boxes("withheld", r.withheld_window_s) >= r.withheld_n:
      return "withheld"
    if r.large_p is not None:
      for k in [*tracks, *tentative]:
        if k.cls == LARGE and k.age <= r.large_seen_s + 1e-6 and \
           overlap_p(replace(k, length=k.length + 2 * r.large_along, width=k.width + 2 * r.large_across), self.zone, self.side) >= r.large_p:
          return "large"
    if r.mismatch_m is not None:
      self.mis = {i: v for i, v in self.mis.items() if t - v <= r.mismatch_last_s + 1e-6}
      if self.mis:
        return "mismatch"
    return ""

  def body_cap(self, t, speed, evidence):
    """rule body_cap.  A hold whose last renewal was a box partly on our body collects the time in which we move; at body_cap_s it is marked.
    Its entry stays as it is (so `free` comes no sooner than without the rule); only the answer changes.  Real evidence in the zone clears every count.
    A hold long_hold keeps is not counted: body boxes do not renew it."""
    c, r = self.cfg, self.rules
    dt = 0.0 if self.t_prev is None else min(max(t - self.t_prev, 0.0), c.zone_seen_s)     # a longer gap counts as one step only
    self.t_prev = t
    if evidence or (self.clear_t is not None and t - self.clear_t <= c.zone_seen_s + 1e-6):
      self.body_s, self.capped = {}, {}
      return
    moving = abs(speed) > r.body_cap_speed
    for i, t_in in self.latch.items():
      if i in self.went:
        self.body_s.pop(i, None)
        self.capped.pop(i, None)
      elif moving and self.body.get(i, -math.inf) >= t_in - 1e-6:
        self.body_s[i] = self.body_s.get(i, 0.0) + dt
        if self.body_s[i] >= r.body_cap_s - 1e-6:
          self.capped[i] = 1

  def step(self, t, tracks, edge=None, reason=None, tentative=(), speed=0.0):
    """tracks: ZoneTrack of the confirmed tracks; tentative: of the unconfirmed ones (used by the safety rules only)."""
    c = self.cfg
    if self.t0 is None:
      self.t0 = t
    narrow = bool(edge is not None and edge.valid and c.edge_no_lane <= edge.dist < c.edge_narrow)
    no_lane = self.no_lane(t, edge)
    seen, q = [], 1.0
    for tk in tracks:
      po = overlap_p(tk, self.zone, self.side)
      inside = po >= c.p_on
      # a hold long_hold keeps is renewed only by a footprint in the zone: else boxes on our body would lift its time limit
      if tk.cls in VEHICLE_CLASSES and t - tk.t_body <= c.zone_seen_s + 1e-6 and (inside or (tk.id in self.latch and tk.id not in self.went)):
        self.ordinary_again(tk.id)     # in the zone again
        self.latch[tk.id] = max(tk.t_body, self.latch.get(tk.id, -math.inf))
        self.body[tk.id] = max(tk.t_body, self.body.get(tk.id, -math.inf))
      if po > 0:
        q *= 1.0 - min(1.0, tk.p_exist) * po
      if tk.age <= c.zone_seen_s + 1e-6:
        if inside:
          seen.append(tk.id)
          self.ordinary_again(tk.id)
          if tk.cls in VEHICLE_CLASSES:
            self.latch[tk.id] = max(t - tk.age, self.latch.get(tk.id, -math.inf))
          else:
            self.released_t = t       # a pedestrian: held rel_s only
        elif tk.id in self.latch:     # tracked elsewhere
          if tk.id not in self.went:
            self.released_t = t       # the short hold (rel_s) runs from when it went, whether long_hold keeps it or not
            self.empty_since.pop(tk.id, None)
          if self.stays(t, tk):
            self.went[tk.id] = 1      # held on: the road was not seen empty
          else:
            del self.latch[tk.id]
    r = self.rules
    share = self.seen_share(t, None if r.free_all_cells else edge, within=r.free_window_s)
    classes = {tk.id: tk.cls for tk in tracks}
    for i in self.latch:
      self.kind[i] = classes.get(i, self.kind.get(i, 0))
    self.kind = {i: v for i, v in self.kind.items() if i in self.latch}
    for i, t_in in list(self.latch.items()):
      tb = self.body.get(i, -math.inf)
      if i in self.went and self.seen_enough_to_go(t, t_in):
        del self.latch[i]             # kept by long_hold, and now enough road was seen empty (its track may have ended meanwhile)
      elif t - t_in > c.latch_s + 1e-6:
        del self.latch[i]
        if r.expired_unknown:         # never seen empty since: not free either, until it is
          self.expired = t_in if self.expired is None else max(t_in, self.expired)
          if r.long_hold:           # a kept hold may have started that dwell: without the rule there was no limit to start it
            self.empty_since.pop("expired", None)
      elif r.large_no_release and self.kind[i] == LARGE:
        continue                      # the road is seen under a high trailer: seen empty says nothing about it
      elif i not in seen and t - tb > c.clear_window_s + 1e-6 and self.release_ok(i, t, max(t_in, tb)):
        del self.latch[i]             # the zone was seen empty (every cell) after that vehicle's last box
    self.body = {i: v for i, v in self.body.items() if i in self.latch}
    self.went = {i: v for i, v in self.went.items() if i in self.latch}
    if self.expired is not None and self.release_ok("expired", t, self.expired):
      self.expired = None
    self.empty_since = {i: v for i, v in self.empty_since.items() if i in self.latch or (i == "expired" and self.expired is not None)}
    if r.body_cap:
      evidence = any(classes[i] in VEHICLE_CLASSES for i in seen) or any(
        k.cls in VEHICLE_CLASSES and k.age <= c.zone_seen_s + 1e-6 and overlap_p(k, self.zone, self.side) >= c.p_on for k in tentative)
      self.body_cap(t, speed, evidence)
    self.body_s = {i: v for i, v in self.body_s.items() if i in self.latch}
    self.capped = {i: v for i, v in self.capped.items() if i in self.latch}
    held = [i for i in self.latch if i not in self.capped]
    ids = tuple(sorted(set(seen) | set(held)))

    empty = share >= (c.clear_share if r.free_share is None else r.free_share) - 1e-9
    why = "expired" if self.expired is not None else self.why_not_free(t, tracks, tentative)
    if not empty or why or seen or self.latch:
      self.ok_since = None
    elif self.ok_since is None:
      self.ok_since = t
    if empty and not why and self.ok_since is not None and t - self.ok_since < r.free_dwell_s - 1e-6:
      why = "dwell"

    def ans(state, cause, block=""):
      p = 0.0 if state == "unknown" else max(1.0 - q, c.p_on) if state == "occupied" else 1.0 - q
      return ZoneAnswer(state, cause, narrow, share, ids, p, block)

    if reason is not None:
      return ans("unknown", reason)
    if t - self.t0 < c.warmup_s:
      return ans("unknown", "warmup")
    if seen:
      return ans("occupied", "vehicle")
    if held or (self.released_t is not None and t - self.released_t < c.rel_s):
      return ans("occupied", "hold")
    if no_lane:
      return ans("occupied", "noLane")
    if self.capped:                  # the cap: not `occupied` any more, and not `free` either while the entry is there
      return ans("unknown", "noEvidence", "bodyCap")
    # with noLane on, an edge that is not known could be the one that would block: no `free` without a valid edge
    if empty and not why and not (c.no_lane and not (edge is not None and edge.valid)):
      return ans("free", "")
    return ans("unknown", "noEvidence", why if empty else "")
