"""One road-fixed list of road users, fed by both cameras, one picture at a time (DESIGN 2-5 with REVIEW's changes).

Order per picture (the C++ port must keep it; every list is walked in track-id / box order, ties broken by those):
  1 predict to the picture time          (a picture up to late_s OLDER than the state is compared with the state moved back)
  2 boxes: place boxes whose centre is unusable by their corners and the class size; one box per vehicle per picture
  3 forget part of the slow range error with the change of view
  4 pair boxes and tracks, cheapest first  (cost, track id, box index)
  5 re-attach a missed box to a confirmed track
  6 update paired tracks (both guesses, mode, existence, shape)
  7 twins
  8 misses                                 (not for a late picture)
  9 new tracks
 10 two vehicles cannot share road         (a merge is told to the zones)
 11 end tracks                             (not while a zone holds them)
 12 zones: edge, seen-empty rays, answer"""
from dataclasses import dataclass, field, fields, replace
import math

import numpy as np

from .. import measure as ME
from . import filters as F
from . import shape as S
from ...ownmask import CLEAR, OWN, PARTIAL  # noqa: F401  (the own-car level of a box)
from .config import WorldConfig
from .edge import EdgeFilter, NearEdge
from .filters import wrap
from .rules import ZoneRules
from .zone import VEHICLE_CLASSES, SideZone, ZoneTrack, overlap_p, quad_in_rect, rect_zone

GROUP = {0: 0, 1: 0, 2: 1, 4: 1, 3: 2}              # vehicles / two-wheelers / persons
PERSON = 3
SIDE_SIGN = {"left": 1, "right": -1}


@dataclass
class Picture:
  """one camera picture, already through the own-car filter and the measurement model."""
  t: float
  cam: object                  # hashable, unique per physical camera (two pods: e.g. (side, view))
  origin: tuple                # lens position on the road, vehicle frame
  pose: tuple                  # our (X, Y, psi) in the road-fixed frame at t
  speed: float                 # our speed, m/s
  boxes: list = field(default_factory=list)      # BoxMeas of trk-impl-12 (or anything with its attributes)
  view: object = None          # view(az_vehicle, R) -> chance that this camera detects a clear car there (0 outside the picture)
  rays: tuple = ((), ())       # (az, R) of line points seen off our body, vehicle frame, from `origin`
  placer: object = None        # placer(box, heading_vehicle, L, W) -> box with az / lr / R filled, or None
  edges: dict = None           # side name -> NearEdge (line map), or (xs, ys, known, var) of today's edge slot, or None
  withheld: dict = None        # side name -> number of boxes the own-car filter withheld that reach into that zone (rules.py 3c)


class _Box:
  """a box in the road-fixed frame."""
  __slots__ = ("m", "i", "cls", "score", "own", "az", "lr", "R", "sa", "sr", "sb", "centre_ok", "paz", "pR", "pok", "pcut")


class Track:
  def __init__(self, tid, t):
    self.id, self.t0, self.t_seen, self.t_clear = tid, t, t, t
    self.cls_w, self.cls = {}, 0
    self.stand, self.cam, self.last_cam_t = True, None, {}
    self.hits, self.conf, self.rate, self.n_opp, self.score_mean = 1, False, 0.6, 4.0, 0.0
    self.t_body = -math.inf          # last box partly on our body that belongs to it
    self.in_view, self.occluded = True, False
    self.ov, self.twin, self.distinct = {}, {}, {}
    self.mis_since, self.mis_seen = math.inf, -math.inf     # rule mismatch: first sighting of the run that is off; last clear sighting

  def vote(self, cls, score, decay):
    self.cls_w = {c: w * decay for c, w in self.cls_w.items()}
    self.cls_w[cls] = self.cls_w.get(cls, 0.0) + score
    self.cls = max(sorted(self.cls_w), key=self.cls_w.get)

  def pos(self):
    return self.xS[:2] if self.stand else self.xM[:2]

  def vel(self):
    return np.zeros(2) if self.stand else self.xM[2:4]

  def cov(self):
    return self.PS[:2, :2] if self.stand else self.PM[:2, :2]

  def finite(self):
    return all(np.isfinite(a).all() for a in (self.xS, self.PS, self.xM, self.PM)) and \
      min(np.diag(self.PS).min(), np.diag(self.PM).min()) >= 0.0


@dataclass
class TrackView:
  """one published track, vehicle frame at the reference time."""
  id: int
  cls: int
  x: float
  y: float
  heading: float
  length: float
  width: float
  speed: float                 # ground speed along the heading (negative: backwards)
  p_exist: float
  state: str                   # confirmed | coasting
  seen_by: tuple
  cov: np.ndarray              # 3x3 (x, y, heading)
  vcov: np.ndarray = field(default_factory=lambda: np.zeros((2, 2)))     # velocity covariance, car axes (0: standing / held)


def gain(score, cfg):
  return cfg.gain_values[sum(score >= s for s in cfg.gain_scores)]


class WorldTracker:
  def __init__(self, cfg_zone, cfg=None, sides=("left",), meas_cfg=None, rules=None):
    """cfg_zone: our car's ZoneConfig (body edges); sides: the sides that have a pod; rules: ZoneRules (None: the default set)."""
    self.rules = rules or ZoneRules()
    self.cfg, self.zone_cfg = cfg or WorldConfig(), cfg_zone
    self.meas_cfg = meas_cfg or ME.MeasureConfig()
    self.sides = tuple(sides)
    self.zones = {s: SideZone(SIDE_SIGN[s], cfg_zone, self.cfg, self.rules) for s in self.sides}
    self.edge_filters = {s: EdgeFilter(SIDE_SIGN[s], cfg_zone.ego_half_width, self.cfg) for s in self.sides}
    self.edges = {s: NearEdge() for s in self.sides}
    self.answers = {}
    self.tracks, self.next_id, self.t = [], 1, None
    self.pose, self.speed, self.still_since = (0.0, 0.0, 0.0), 0.0, None
    self.stats = {}
    self.reason = {}                  # side -> external reason of the newest picture
    self.published = {}               # side -> ZoneAnswer at the reference time of the newest publish()
    self.held = {}                    # id held by a zone -> its last state, published even after the track is gone
    self._map_edge = {}               # side -> (time, NearEdge) of the line map's newest edge
    self._ahead = self._back = None   # time guard: a picture far ahead / first older picture with nothing accepted since

  def _count(self, key):
    self.stats[key] = self.stats.get(key, 0) + 1

  # ------------------------------------------------------------ reset and reconfiguration
  def reset(self):
    """forget everything (track ids are not used again)."""
    nid = self.next_id
    self.__init__(self.zone_cfg, self.cfg, self.sides, self.meas_cfg, self.rules)
    self.next_id = nid

  def set_zone(self, zone):
    """another ego car (body edges).  ValueError, nothing changed, for non-finite or impossible values."""
    vals = [getattr(zone, f.name) for f in fields(zone)]
    if not all(isinstance(v, (int, float)) and math.isfinite(v) for v in vals) or not (zone.ego_front > zone.ego_rear and zone.ego_half_width > 0):
      raise ValueError("set_zone: bad value")
    self.zone_cfg = zone
    for side, z in self.zones.items():
      z.set_zone(zone)
      self.edge_filters[side] = EdgeFilter(SIDE_SIGN[side], zone.ego_half_width, self.cfg)
      self.edges[side], self._map_edge[side] = NearEdge(), None

  def set_camera(self, cam, mode="refine"):
    """the calibration of camera `cam` changed ('refine': the pod did not move; 'reseat': it did)."""
    self.set_calibration(cam)
    if mode == "reseat":
      self.remove_camera(cam)

  def remove_camera(self, cam):
    """camera `cam` is gone: what it saw empty no longer counts; its tracks stay."""
    for z in self.zones.values():
      z.drop_camera(cam)
    for k in self.tracks:
      k.last_cam_t.pop(cam, None)
      if k.cam == cam:
        k.cam = None

  def _restart(self, t):
    """the clock jumped (either way): every track goes, holds stay (from the new time), evidence and warm-up start again."""
    self._count("restart")
    for h in self.held.values():
      if not h["car"]:
        x, y = self._car(h["pos"], self.pose)
        h.update(car=True, pos=np.array([x, y]), h=wrap(h["h"] - self.pose[2]))
    self.tracks, self.t, self.still_since = [], None, None
    for side, z in self.zones.items():
      z.restart(t)
      self.edge_filters[side] = EdgeFilter(SIDE_SIGN[side], self.zone_cfg.ego_half_width, self.cfg)
      self.edges[side], self._map_edge[side] = NearEdge(), None
    self.answers, self.published = {}, {}

  def _time_guard(self, t, now):
    """-> False for a picture that must be refused.  One wrong stamp does not move the clock; a real jump restarts the tracker."""
    cfg = self.cfg
    if not math.isfinite(t):
      self._count("refused_time")
      return False
    if now is not None and t > now + cfg.future_s:
      self._count("refused_future")
      return False
    if self.t is None:
      pass
    elif t - self.t > cfg.jump_ahead_s:
      if self._ahead is None or not 0.0 <= t - self._ahead <= cfg.jump_ahead_s:
        self._ahead = t
        self._count("refused_ahead")
        return False
      self._restart(t)
    elif self.t - t > cfg.late_s + 1e-9:
      if self._back is None or not self._back <= t <= self._back + cfg.jump_ahead_s:
        self._back = t
      if t - self._back < cfg.jump_back_s:
        self._count("refused_late")
        return False
      self._restart(t)
    self._ahead = self._back = None
    return True

  # ------------------------------------------------------------ one picture
  def frame(self, pic, reason=None, now=None):
    """-> False when the picture is refused (time).  reason: side -> why that side is unusable (link, calibration), or None.
    now: arrival time on the picture's clock (None: a replay, no future test)."""
    cfg = self.cfg
    lag = 0.0
    if not self._time_guard(pic.t, now):
      return False
    self.reason = dict(reason or {})
    if self.t is None:
      self.t = pic.t
    if pic.t < self.t:
      lag = self.t - pic.t
    else:
      dt = pic.t - self.t
      if dt > 0:
        for k in self.tracks:
          F.predict(k, dt, cfg)
      self.t = pic.t
      self.pose, self.speed = tuple(float(v) for v in pic.pose), float(pic.speed)
      if abs(self.speed) >= cfg.row_still_v:
        self.still_since = None
      elif self.still_since is None:
        self.still_since = self.t
    t = self.t
    X, Y, psi = (float(v) for v in pic.pose)
    c, s = math.cos(psi), math.sin(psi)
    O = np.array([X + c * pic.origin[0] - s * pic.origin[1], Y + s * pic.origin[0] + c * pic.origin[1]])

    boxes = self._boxes(pic, psi)
    for k in self.tracks:
      self._slow(k, pic, O)
    pairs, used_t, used_b = self._pair(pic, boxes, O, psi, lag)
    self._reattach(pic, boxes, O, psi, pairs, used_t, used_b)
    for k, b in pairs:
      self._update(k, b, pic, O, psi, lag)
    body = self._body_boxes(pic, boxes, O, psi, pairs, used_t, used_b, lag)
    self._twins(used_t, O)
    for i, (a, _) in enumerate(pairs):
      for b, _ in pairs[:i]:
        a.distinct[b.id] = a.distinct.get(b.id, 0) + 1
        b.distinct[a.id] = b.distinct.get(a.id, 0) + 1
    if not lag:
      for k in self.tracks:
        if k.id not in used_t and k.id not in body:
          self._miss(k, pic, O, psi)
    self._births(pic, boxes, used_b, O, psi)
    self._exclude()
    self._guard()
    self._prune()
    self._forget_dead()
    if not lag:
      self._zones(pic, boxes, self.reason)
    return True

  def _body_boxes(self, pic, boxes, O, psi, pairs, used_t, used_b, lag):
    """a box partly on our body (centre on the body) may no longer move a track (soft_s), but the vehicle is still detected: mark the
    confirmed track it belongs to, so that its hold is renewed.  -> ids of the tracks marked without a paired box."""
    for k, b in pairs:
      if b.own == PARTIAL:
        k.t_body = max(k.t_body, pic.t)
    got = set()
    for j, b0 in enumerate(boxes):
      if j in used_b or b0.own != PARTIAL:
        continue
      best = None
      for k in self.tracks:
        if not k.conf or k.id in used_t or k.id in got or GROUP[k.cls] != GROUP[b0.cls]:
          continue
        iS, iM = self._innov(k, self._for_track(pic, k, b0, psi), O, lag)
        g = min(iS.d2 if k.p_stand > self.cfg.pair_stand_min else math.inf, iM.d2)
        if g < self.cfg.gate and (best is None or (g, k.id) < best[:2]):
          best = (g, k.id, k)
      if best is not None:
        best[2].t_body = max(best[2].t_body, pic.t)
        got.add(best[1])
    return got

  def _forget_dead(self):
    """the per-pair maps hold live ids only."""
    live = {k.id for k in self.tracks}
    for k in self.tracks:
      for name in ("ov", "twin", "distinct"):
        d = getattr(k, name)
        if not live.issuperset(d):
          setattr(k, name, {i: v for i, v in d.items() if i in live})

  def _boxes(self, pic, psi):
    """-> world-frame boxes of this picture, one per vehicle, strongest first."""
    out = []
    for i, m in enumerate(pic.boxes):
      if m.own == OWN:
        continue
      placed = m
      if m.from_corners and m.cls in (0, 1) and pic.placer:
        pr = S.PRIOR[m.cls]
        placed = pic.placer(m, 0.0, pr[0], pr[2]) or m       # no usable corner: the centre guess with its inflated noise
      if placed.az is None:
        continue
      out.append(self._world(m, placed, i, psi))
    out.sort(key=lambda b: (-b.score, b.i))
    keep = []
    cfg = self.cfg
    for b in out:
      if any(GROUP[o.cls] == GROUP[b.cls] and abs(wrap(o.az - b.az)) * min(o.R, b.R) < cfg.dup_across and abs(o.lr - b.lr) < cfg.dup_log
             for o in keep):
        continue
      keep.append(b)
    return keep

  def _world(self, m, placed, i, psi):
    b = _Box()
    b.m, b.i, b.cls, b.score, b.own = m, i, int(m.cls), float(m.score), m.own
    b.az, b.lr, b.R = wrap(float(placed.az) + psi), float(placed.lr), float(placed.R)
    b.sa, b.sr = float(placed.sigma_az), float(placed.sigma_lr)
    b.sb = float(placed.sigma_bias) if placed.sigma_bias else ME.range_bias_sigma(b.R, self.meas_cfg)
    b.centre_ok = not m.from_corners
    pR = np.asarray(m.pt_R, float)[:4]
    fin = np.isfinite(pR)
    b.pR = np.where(fin, np.minimum(pR, 90.0), 90.0)
    b.paz = np.asarray(m.pt_az, float)[:4] + psi
    with np.errstate(invalid="ignore"):
      b.pok = np.asarray(m.pt_ok, bool)[:4] & fin & (np.asarray(m.pt_theta, float)[:4] < self.cfg.th_edge)
    b.pcut = np.asarray(m.pt_cut, bool)[:4]
    return b

  def _for_track(self, pic, k, b, psi):
    """the box as seen by track k: a corner-placed vehicle uses the track's own shape."""
    if b.centre_ok or k.cls not in (0, 1) or not pic.placer:
      return b
    placed = pic.placer(b.m, wrap(k.h - psi), k.L, k.W)
    return b if placed is None else self._world(b.m, placed, b.i, psi)

  def _slow(self, k, pic, O):
    cfg = self.cfg
    p = k.pos()
    az = math.atan2(p[1] - O[1], p[0] - O[0])
    taken_over = k.cam is not None and pic.cam != k.cam and k.last_cam_t.get(pic.cam, -math.inf) < self.t - cfg.cam_change_s
    a = ME.bias_keep(az - k.az_last, taken_over, self.meas_cfg)
    k.az_last = az
    F.forget_bias(k, a, ME.range_bias_sigma(math.hypot(p[0] - O[0], p[1] - O[1]), self.meas_cfg))

  def _innov(self, k, b, O, lag):
    return (F.innovation(k.xS, k.PS, 2, b.az, b.lr, b.sa, b.sr, O),
            F.innovation(k.xM, k.PM, 4, b.az, b.lr, b.sa, b.sr, O, lag))

  def _feeds(self, k, b):
    return b.own == CLEAR or (k.conf and self.t - k.t_clear <= self.cfg.soft_s)

  def _pair(self, pic, boxes, O, psi, lag):
    cfg = self.cfg
    cand = []
    for k in self.tracks:
      p = k.pos()
      dx, dy = p[0] - O[0], p[1] - O[1]
      r, az = math.hypot(dx, dy), math.atan2(dy, dx)
      for j, b0 in enumerate(boxes):
        if GROUP[k.cls] != GROUP[b0.cls] or not self._feeds(k, b0):
          continue
        if abs(wrap(b0.az - az)) * min(r, b0.R) > cfg.pair_across_max and b0.centre_ok:
          continue
        b = self._for_track(pic, k, b0, psi)
        iS, iM = self._innov(k, b, O, lag)
        cS = iS.d2 + math.log(iS.det) - 2 * math.log(max(k.p_stand, cfg.pair_p_floor))
        cM = iM.d2 + math.log(iM.det) - 2 * math.log(max(1 - k.p_stand, cfg.pair_p_floor))
        g = min(iS.d2 if k.p_stand > cfg.pair_stand_min else math.inf, iM.d2)
        if g < cfg.gate:
          cand.append((min(cS, cM) - (cfg.pair_conf_bonus if k.conf else 0.0) + (cfg.pair_weak_cost if b.score < cfg.start else 0.0), k.id, j, k, b))
    used_t, used_b, pairs = set(), set(), []
    for _, tid, j, k, b in sorted(cand, key=lambda c: c[:3]):
      if tid in used_t or j in used_b:
        continue
      used_t.add(tid)
      used_b.add(j)
      pairs.append((k, b))
    return pairs, used_t, used_b

  def _reattach(self, pic, boxes, O, psi, pairs, used_t, used_b):
    """a confirmed track without a box takes a free box near its direction before a second number is born."""
    cfg = self.cfg
    for k in self.tracks:
      if k.id in used_t or not k.conf:
        continue
      p = k.pos()
      dx, dy = p[0] - O[0], p[1] - O[1]
      r, az = math.hypot(dx, dy), math.atan2(dy, dx)
      best = None
      for j, b0 in enumerate(boxes):
        if j in used_b or b0.own != CLEAR or GROUP[k.cls] != GROUP[b0.cls]:
          continue
        b = self._for_track(pic, k, b0, psi)
        a = abs(wrap(b.az - az)) * min(r, b.R)
        q = abs(b.lr - math.log(max(r, 0.3)))
        if a < cfg.re_across and q < cfg.re_log and (best is None or a + q < best[0]):
          best = (a + q, j, b)
      if best is None:
        continue
      u = np.array([math.cos(az), math.sin(az)])
      V = (cfg.re_var_range * r) ** 2 * np.outer(u, u) + cfg.re_var_iso * np.eye(2)
      k.PS[:2, :2] += V
      k.PM[:2, :2] += V
      used_t.add(k.id)
      used_b.add(best[1])
      pairs.append((k, best[2]))
      self._count("reattached")

  def _length(self, k, b):
    """-> (ln(flat-road length / class length), its variance) of a car whose four corners are all seen, else None."""
    cfg = self.cfg
    if not cfg.len_on or k.cls != 0 or b.cls != 0 or b.R > cfg.len_max_r or not (b.pok & ~b.pcut).all():
      return None
    G = np.stack([b.pR * np.cos(b.paz), b.pR * np.sin(b.paz)], 1)
    v = (G[0] + G[1] - G[2] - G[3]) / 2
    L = math.hypot(v[0], v[1])
    if not cfg.len_l_min < L < cfg.len_l_max:
      return None
    asp = abs(math.sin(b.az - k.h))
    sig = cfg.len_factor * (cfg.len_sigma + cfg.len_sigma_per_m * b.R) * max(1.0, cfg.len_min_aspect / max(asp, cfg.len_asp_floor))
    return math.log(L / S.PRIOR[0][0]), sig * sig

  def _update(self, k, b, pic, O, psi, lag):
    cfg = self.cfg
    iS, iM = self._innov(k, b, O, lag)
    lS = -0.5 * min(iS.d2, cfg.d2_max) - 0.5 * math.log(iS.det)
    lM = -0.5 * min(iM.d2, cfg.d2_max) - 0.5 * math.log(iM.det)
    F.update(k.xS, k.PS, iS, cfg.gate)
    F.update(k.xM, k.PM, iM, cfg.gate)
    ln = self._length(k, b)
    if ln is not None:        # the length the box shows on the flat road is a second reading of the range error
      lS -= 0.5 * min(F.update_scalar(k.xS, k.PS, 2, ln[0] - k.xS[2], ln[1], cfg.len_outlier), cfg.d2_max)
      lM -= 0.5 * min(F.update_scalar(k.xM, k.PM, 4, ln[0] - k.xM[4], ln[1], cfg.len_outlier), cfg.d2_max)
    q = math.log(k.p_stand / (1 - k.p_stand)) + cfg.temper * (lS - lM)
    k.p_stand = 1 / (1 + math.exp(-min(cfg.mode_logit_max, max(-cfg.mode_logit_max, q))))
    if k.p_stand < cfg.mode_dead and iS.d2 > cfg.gate:       # standing is refuted: start it again at the moving guess, so that a stop is found later
      k.xS = k.xM[[0, 1, 4]].copy()
      k.PS = k.PM[np.ix_([0, 1, 4], [0, 1, 4])].copy()
    if k.stand and k.p_stand < cfg.moving_below:
      k.stand = False
    elif not k.stand and k.p_stand > cfg.standing_above:
      k.stand = True
    k.vote(b.cls, b.score, cfg.vote_decay)
    if b.own == CLEAR:
      k.t_clear = max(k.t_clear, pic.t)
    k.t_seen = max(k.t_seen, pic.t)
    k.hits += 1
    k.cam = pic.cam
    k.last_cam_t[pic.cam] = max(pic.t, k.last_cam_t.get(pic.cam, -math.inf))
    k.l = min(cfg.l_max, k.l + gain(b.score, cfg))
    k.rate += (1 - k.rate) / (k.n_opp + 1)
    k.n_opp = min(k.n_opp + 1, cfg.rate_n_max)
    k.score_mean += cfg.score_gain * (b.score - k.score_mean)
    self._shape(k, b, O, psi)
    self._confirm(k)
    self._mismatch(k, b, pic, O)

  def _mismatch(self, k, b, pic, O):
    """rule mismatch: does the place of this sighting agree with the place of the track?  A run of sightings that do not marks the sides whose
    zone either place comes near; one that does ends the run.  Only the zone reads the mark, and only to withhold `free`."""
    r = self.rules
    if r.mismatch_m is None or not k.conf or b.own != CLEAR:
      return
    if pic.t - k.mis_seen > r.mismatch_gap_s + 1e-6:
      k.mis_since = math.inf
    k.mis_seen = max(k.mis_seen, pic.t)
    seen = (O[0] + b.R * math.cos(b.az), O[1] + b.R * math.sin(b.az))
    p = k.pos()
    if math.hypot(seen[0] - p[0], seen[1] - p[1]) <= max(r.mismatch_m, r.mismatch_rel * b.R):
      k.mis_since = math.inf
      for z in self.zones.values():
        z.mis.pop(k.id, None)
      return
    k.mis_since = min(k.mis_since, pic.t)
    if pic.t - k.mis_since < r.mismatch_s - 1e-6:
      return
    places = [self._car(seen, pic.pose), self._car((p[0], p[1]), pic.pose)]
    for side, z in self.zones.items():
      x0, x1, y0, y1 = rect_zone(self.zone_cfg, SIDE_SIGN[side])
      m = r.mismatch_margin
      for x, y in places:         # an outline of 4.2 x 1.8 m along our car
        if quad_in_rect([(x + 2.1, y + 0.9), (x + 2.1, y - 0.9), (x - 2.1, y - 0.9), (x - 2.1, y + 0.9)], (x0 - m, x1 + m, y0 - m, y1 + m)):
          z.mis[k.id] = pic.t

  def _confirm(self, k):
    cfg = self.cfg
    if k.conf:
      return
    if k.cls == PERSON:
      need, lmin = cfg.n_conf_person, cfg.conf_l_person
    else:
      weak = k.score_mean < cfg.start and not self._near_zone(k)
      need, lmin = (cfg.n_conf_weak if weak else cfg.n_conf), cfg.conf_l
    if k.l > lmin and k.hits >= need:
      k.conf = True

  def _row(self, k):
    """while we stand still the direction cannot fix a range, and a row of parked cars tells the heading: the neighbours' axis."""
    cfg = self.cfg
    if not k.stand or self.still_since is None or self.t - self.still_since < cfg.row_still_s:
      return None
    cs = sn = 0.0
    n = 0
    p = k.pos()
    for o in self.tracks:
      if o is k or not o.conf or not o.stand or o.cls not in (0, 1) or o.n_shape < cfg.row_shape_min:
        continue
      d = o.pos() - p
      if d[0] * d[0] + d[1] * d[1] > cfg.row_dist ** 2:
        continue
      cs += math.cos(2 * o.h)
      sn += math.sin(2 * o.h)
      n += 1
    if n < cfg.row_min_n or math.hypot(cs, sn) < cfg.row_agree * n:
      return None
    return math.atan2(sn, cs) / 2

  def _shape(self, k, b, O, psi):
    S.update(k, b, O, psi, self.cfg, self._row(k) if k.cls in (0, 1) else None)

  def _miss(self, k, pic, O, psi):
    cfg = self.cfg
    p = k.pos()
    dx, dy = p[0] - O[0], p[1] - O[1]
    r, az = math.hypot(dx, dy), math.atan2(dy, dx)
    pd = pic.view(wrap(az - psi), r) if pic.view else 0.0
    k.occluded = False
    if pd > cfg.pd_min:                               # hidden behind a nearer vehicle?
      for o in self.tracks:
        if o is k or not o.conf:
          continue
        q = o.pos() - O
        ro = math.hypot(q[0], q[1])
        if ro < r - cfg.occl_nearer and abs(wrap(math.atan2(q[1], q[0]) - az)) < math.atan2(cfg.occl_half, ro):
          pd, k.occluded = cfg.pd_min, True
          break
    k.in_view = pd > cfg.pd_min
    if pd > cfg.pd_min:
      k.rate += (0 - k.rate) / (k.n_opp + 1) * min(1.0, pd / cfg.pd_rate_ref)
      k.n_opp = min(k.n_opp + 1, cfg.rate_n_max)
    x = min(cfg.miss_max, pd * k.rate / cfg.pd_rate_ref)
    if x > 0:
      k.l += cfg.pd_corr * math.log(1 - x)

  # ------------------------------------------------------------ car-frame helpers
  def _car(self, p, pose):
    c, s = math.cos(pose[2]), math.sin(pose[2])
    dx, dy = p[0] - pose[0], p[1] - pose[1]
    return c * dx + s * dy, -s * dx + c * dy

  def _zone_track(self, k, pose, age, ahead=0.0):
    """ahead: s of constant-velocity prediction (a publication at a later reference time)."""
    c, s = math.cos(pose[2]), math.sin(pose[2])
    R = np.array([[c, s], [-s, c]])
    x, y = self._car(k.pos() + k.vel() * ahead, pose)
    h = wrap(k.h - pose[2])
    y = S.keep_off_ego(x, y, h, k.L, k.W, self.zone_cfg)
    cov = np.zeros((3, 3))
    cov[:2, :2] = R @ k.cov() @ R.T
    cov[2, 2] = math.radians(self.cfg.head_sigma_deg) ** 2
    return ZoneTrack(k.id, k.cls, float(x), float(y), h, k.L, k.W, cov, age, 1 - math.exp(-max(k.l, self.cfg.pd_min)), k.t_body,
                     self.rules.long_hold and self._both_cameras(k))

  def _both_cameras(self, k):
    """seen by two cameras of one pod (a camera id is (side, view)) within ZoneRules.long_hold_both_s."""
    pods = [cam[0] if isinstance(cam, tuple) else None for cam, tc in k.last_cam_t.items() if tc > self.t - self.rules.long_hold_both_s]
    return len(pods) > len(set(pods))

  def _near_zone(self, k, pose=None):
    """the footprint is within zone_margin of a side's zone."""
    zt = self._zone_track(k, pose or self.pose, 0.0)
    return self._in_margin(zt.x, zt.y, k.L, k.W)

  def _in_margin(self, x, y, L, W):
    m = self.cfg.zone_margin
    for side in self.sides:
      x0, x1, (y0, y1) = self.zone_cfg.bsz(SIDE_SIGN[side])
      if x0 - m - L / 2 <= x <= x1 + m + L / 2 and y0 - m / 2 - W / 2 <= y <= y1 + m / 2 + W / 2:
        return True
    return False

  def _births(self, pic, boxes, used_b, O, psi):
    cfg, z = self.cfg, self.zone_cfg
    pose = pic.pose
    for j, b in enumerate(boxes):
      if j in used_b or b.own != CLEAR or b.score < cfg.low:
        continue
      x, y = self._car((O[0] + b.R * math.cos(b.az), O[1] + b.R * math.sin(b.az)), pose)
      pr = S.PRIOR[b.cls]
      if b.centre_ok and z.ego_rear - cfg.inside_rear_extra < x < z.ego_front and abs(y) < z.ego_half_width + cfg.inside_y_extra:
        self._count("start_inside_ego")          # a vehicle centred there would stand in our car
        continue
      if b.score < cfg.start and (b.score < cfg.start_zone or b.cls not in (0, 1) or not self._in_margin(x, y, pr[0], pr[2])):
        continue
      near = False
      for k in self.tracks:
        if GROUP[k.cls] != GROUP[b.cls]:
          continue
        d = k.pos() - O
        r = math.hypot(d[0], d[1])
        if abs(wrap(b.az - math.atan2(d[1], d[0]))) * min(r, b.R) < cfg.near_across and abs(b.lr - math.log(max(r, 0.3))) < cfg.near_log:
          near = True
          break
      if near:
        self._count("duplicate_start")
        continue
      self._birth(b, pic, O, psi)

  def _birth(self, b, pic, O, psi):
    cfg = self.cfg
    k = Track(self.next_id, pic.t)
    self.next_id += 1
    k.vote(b.cls, b.score, 1.0)
    k.score_mean = b.score
    k.xS, k.PS, k.xM, k.PM = F.start_states(O, b.az, b.R, b.sa, b.sr, b.sb, psi, cfg)
    k.p_stand = cfg.p_stand0 if b.cls in (0, 1, 4) else 0.5
    k.az_last = b.az
    k.l = cfg.l0 + gain(b.score, cfg)
    k.rate, k.n_opp = cfg.rate0, cfg.rate_n0
    k.cam, k.last_cam_t = pic.cam, {pic.cam: pic.t}
    S.init(k, psi)
    self._shape(k, b, O, psi)
    self.tracks.append(k)

  # ------------------------------------------------------------ duplicates
  def _twins(self, used_t, O):
    cfg = self.cfg
    V = []
    for k in self.tracks:
      if k.cls in (0, 1):
        d = k.pos() - O
        V.append((k, math.atan2(d[1], d[0]), math.hypot(d[0], d[1])))
    drop = set()
    for x in range(len(V)):
      a, aa, ra = V[x]
      for y in range(x):
        b, ab, rb = V[y]
        na, nb = a.id in used_t, b.id in used_t
        if not (na or nb):
          continue
        if abs(wrap(aa - ab)) * min(ra, rb) > cfg.twin_across or abs(math.log(max(ra, 0.3) / max(rb, 0.3))) > cfg.twin_log:
          a.twin.pop(b.id, None)
          continue
        n = a.twin.get(b.id, 0) + (1 if na != nb else -cfg.twin_apart)
        a.twin[b.id] = max(n, cfg.twin_floor)
        if n >= cfg.twin_n:
          k, o = (a, b) if (a.conf, a.hits, -a.id) >= (b.conf, b.hits, -b.id) else (b, a)
          if o.id in drop or k.id in drop:
            continue
          drop.add(o.id)
          self._merge(k, o)
    if drop:
      self.tracks = [k for k in self.tracks if k.id not in drop]

  def _merge(self, keep, gone):
    keep.l = max(keep.l, gone.l)
    keep.t_seen = max(keep.t_seen, gone.t_seen)
    keep.t_clear = max(keep.t_clear, gone.t_clear)
    keep.t_body = max(keep.t_body, gone.t_body)
    keep.conf = keep.conf or gone.conf
    for z in self.zones.values():
      z.merged(gone.id, keep.id)
    if gone.id in self.held:
      self.held.setdefault(keep.id, self.held.pop(gone.id))

  def _exclude(self):
    """two vehicles cannot share road."""
    cfg = self.cfg
    V = [k for k in self.tracks if k.cls in (0, 1)]
    V.sort(key=lambda k: (k.conf, min(k.hits, cfg.excl_hits_max), -k.t0, -k.id), reverse=True)
    drop = set()
    for i, a in enumerate(V):
      if a.id in drop:
        continue
      for b in V[i + 1:]:
        if b.id in drop:
          continue
        d = b.pos() - a.pos()
        if d @ d > cfg.excl_dist ** 2:      # no timer survives a pair that moved apart
          a.ov.pop(b.id, None)
          b.ov.pop(a.id, None)
          continue
        ov = S.overlap(a.pos(), a.h, a.L, a.W, b.pos(), b.h, b.L, b.W)
        if ov < cfg.excl_overlap:
          a.ov.pop(b.id, None)
          b.ov.pop(a.id, None)
          continue
        t1 = a.ov.setdefault(b.id, self.t)
        together = a.distinct.get(b.id, 0)
        hold = cfg.excl_new_s if not b.conf else cfg.excl_s if together < cfg.excl_together_n else cfg.excl_seen_both_s
        if ov > cfg.excl_full and together < cfg.excl_together_n:
          hold = min(hold, cfg.excl_full_s)
        if self.t - t1 >= hold:
          drop.add(b.id)
          self._merge(a, b)
    if drop:
      self.tracks = [k for k in self.tracks if k.id not in drop]

  # ------------------------------------------------------------ end
  def _guard(self):
    bad = [k for k in self.tracks if not k.finite()]
    for _ in bad:
      self._count("non_finite_dropped")       # a zone that held it keeps holding: the latch does not need the track
    if bad:
      self.tracks = [k for k in self.tracks if k.finite()]

  def _prune(self):
    cfg, t, pose = self.cfg, self.t, self.pose
    held = self._kept_alive()
    keep = []
    for k in self.tracks:
      p = k.pos()
      r = math.hypot(p[0] - pose[0], p[1] - pose[1])
      un = t - k.t_seen
      lost = math.sqrt(max(k.cov()[0, 0], k.cov()[1, 1], 0.0)) > max(cfg.lost_sigma, cfg.lost_range * r)
      if k.id in held:           # the zone holds it: missed boxes do not end it (the latch has its own cap)
        dead = r > cfg.max_range
      else:
        dead = r > cfg.max_range or k.l < (cfg.l_end if k.conf else cfg.l_end_new) or (not k.conf and (t - k.t0 > cfg.new_age_s or un > cfg.new_unseen_s))
        if not dead and un > cfg.lost_after_s:
          if not k.stand and un > cfg.unseen_move_s:
            dead = True
          elif k.stand and not k.in_view and un > cfg.unseen_stand_s:
            dead = True
          elif lost:
            dead = True
      if not dead:
        keep.append(k)
    if len(keep) > cfg.max_tracks:
      keep.sort(key=lambda k: (k.id not in held, not k.conf, -k.l, k.id))
      keep = sorted(keep[:cfg.max_tracks], key=lambda k: k.id)
      self._count("capacity")
    self.tracks = keep

  # ------------------------------------------------------------ zones and output
  def _zones(self, pic, boxes, reason):
    cfg, psi = self.cfg, pic.pose[2]
    az = list(pic.rays[0])
    rng = list(pic.rays[1])
    for b in boxes:          # a vehicle seen behind a point shows that the view to it is free
      if b.own != CLEAR or b.score < cfg.cell_box_score or not b.pok.all():
        continue
      if self.rules.box_clear_margin is not None and any(self._box_in_zone(b.m, s, self.rules.box_clear_margin) for s in self.sides):
        continue               # it may itself stand in the zone, placed a little too far out
      a = np.unwrap(b.paz - psi)
      lo, hi = a.min(), a.max()         # both ends included, so a mirrored box gives the mirrored samples
      for x in np.linspace(lo, hi, max(1, int(math.ceil((hi - lo) / cfg.ray_box_step - 1e-9))) + 1):
        az.append(x)
        rng.append(float(b.pR.min()))
    tracks, tentative = self._zone_tracks(self.pose), self._tentative(self.pose)
    for side in self.sides:
      self.edges[side] = self._edge(side, (pic.edges or {}).get(side))
      self.zones[side].add_view(self.t, pic.origin, az, rng, pic.cam)
      if self.rules.weak_n:
        self.zones[side].add_against(self.t, "weak", sum(m.own != OWN and m.cls in VEHICLE_CLASSES and m.score >= self.rules.weak_score and
                                                         self._box_in_zone(m, side) for m in pic.boxes), pic.cam)
      if self.rules.withheld_n:
        self.zones[side].add_against(self.t, "withheld", (pic.withheld or {}).get(side, 0), pic.cam)
      if self.rules.body_cap and any(m.own == CLEAR and m.cls in VEHICLE_CLASSES and m.score >= self.rules.weak_score and self._box_in_zone(m, side)
                                     for m in pic.boxes):
        self.zones[side].note_clear(self.t)
      self.answers[side] = self.zones[side].step(self.t, tracks, self.edges[side], reason.get(side), tentative, self.speed)
    self._remember_held()

  def _edge(self, side, e):
    """the edge of `side` after a picture that brought `e` for it: the line map's NearEdge, today's slot, or nothing (then the old one ages)."""
    if hasattr(e, "valid"):
      self._map_edge[side] = (self.t, e)
      return e
    if e is not None:
      self._map_edge[side] = None
      return self.edge_filters[side].update(self.t, *e)
    old = self._map_edge.get(side)
    if old is None:
      return self.edge_filters[side].update(self.t)
    age = self.t - old[0]
    if not old[1].valid or age > self.cfg.edge_drop_s + 1e-6:
      return NearEdge()
    return replace(old[1], age=old[1].age + age)

  def _latched(self):
    return {i for z in self.zones.values() for i in z.latch}

  def _kept_alive(self):
    """the ids whose hold also keeps their TRACK: not those long_hold keeps although the track went elsewhere.  The tracks are so the same
    with the rule on and off, and the rule only ever adds to the zone's answer."""
    return {i for z in self.zones.values() for i in z.latch if i not in z.went}

  def _zone_tracks(self, pose, ahead=0.0):
    held = self._kept_alive()
    return [self._zone_track(k, pose, self.t - k.t_seen, ahead) for k in self.tracks if k.conf and (k.l >= 0 or k.id in held)]

  def _tentative(self, pose, ahead=0.0):
    """what the zone needs of the tracks that are not confirmed (or confirmed with an existence under one half and not held)."""
    held = self._kept_alive()
    return [self._zone_track(k, pose, self.t - k.t_seen, ahead) for k in self.tracks if not (k.conf and (k.l >= 0 or k.id in held))]

  def _box_in_zone(self, m, side, margin=0.0):
    """does the road outline of a box (its four road corners, vehicle frame) reach into the zone of `side`, made larger by `margin`?"""
    R, az = np.asarray(m.pt_R, float)[:4], np.asarray(m.pt_az, float)[:4]
    if not (np.isfinite(R).all() and np.isfinite(az).all()):
      ok = np.isfinite(R) & np.isfinite(az)        # corners above the horizon: only the ones on the road can tell
      if not ok.any():
        return False
      R, az = R[ok], az[ok]
    x0, x1, y0, y1 = rect_zone(self.zone_cfg, SIDE_SIGN[side])
    quad = np.stack([m.origin[0] + R * np.cos(az), m.origin[1] + R * np.sin(az)], 1)
    return quad_in_rect(quad, (x0 - margin, x1 + margin, y0 - margin, y1 + margin))

  def _remember_held(self):
    held = self._latched()
    for k in self.tracks:
      if k.id in held:
        self.held[k.id] = dict(cls=k.cls, pos=k.pos().copy(), h=k.h, L=k.L, W=k.W, cov=k.cov().copy(), l=k.l, car=False)
    self.held = {i: v for i, v in self.held.items() if i in held}

  def set_calibration(self, cam):
    """the calibration of camera `cam` changed: tracks are road-fixed and stay; what the old one said about range is not trusted."""
    for z in self.zones.values():
      z.drop_camera(cam)
    for k in self.tracks:
      if cam not in k.last_cam_t:
        continue
      p = k.pos()
      R = math.hypot(p[0] - self.pose[0], p[1] - self.pose[1])
      for x, P, i in ((k.xS, k.PS, 2), (k.xM, k.PM, 4)):
        x[i] = 0.0
        P[i, :] = 0.0
        P[:, i] = 0.0
        P[i, i] = ME.range_bias_sigma(R, self.meas_cfg) ** 2
        P[0, 0] += (self.cfg.recal_range * R) ** 2
        P[1, 1] += (self.cfg.recal_range * R) ** 2

  def publish(self, t_ref=None, pose_ref=None, reason=None):
    """-> [TrackView] in our car's frame at the reference time (default: the time of the newest picture).  Also answers the zones for
    that time into `self.published` (side -> ZoneAnswer).  Every id of those answers is in the list.  The tracker's state is not changed."""
    if self.t is None:
      self.published = {}
      return []
    cfg = self.cfg
    old = self.rules.free_max_age_s is not None and t_ref is not None and t_ref - self.t > self.rules.free_max_age_s
    t_ref = self.t if t_ref is None else max(self.t, min(t_ref, self.t + cfg.lead_max_s))
    pose = pose_ref or self.pose
    ahead = t_ref - self.t
    z = self.zone_cfg
    reason = self.reason if reason is None else reason
    ztracks, tentative = self._zone_tracks(pose, ahead), self._tentative(pose, ahead)
    self.published = {s: self.zones[s].copy().step(self.t, ztracks, self.edges[s], reason.get(s), tentative) for s in self.sides if s in self.answers}
    if old:                            # no picture was accepted for too long: what was seen empty then says nothing now
      self.published = {s: replace(a, state="unknown", cause="noEvidence", probability=0.0, block="stale") if a.state == "free" else a
                        for s, a in self.published.items()}
    held = self._latched()
    named = held | {i for a in self.published.values() for i in a.ids}
    c, s = math.cos(pose[2]), math.sin(pose[2])
    R = np.array([[c, s], [-s, c]])
    out = []
    for k in self.tracks:
      if not (k.conf and k.l >= 0) and k.id not in named:
        continue
      v = k.vel()
      p = k.pos() + v * ahead
      x, y = self._car(p, pose)
      h = wrap(k.h - pose[2])
      if k.id not in named and z.ego_rear <= x <= z.ego_front and abs(y) < z.ego_half_width - cfg.inside_pub_y:
        continue                       # centred inside our own car: not a road user
      y = S.keep_off_ego(x, y, h, k.L, k.W, z)
      cov = np.zeros((3, 3))
      cov[:2, :2] = R @ k.cov() @ R.T
      cov[2, 2] = math.radians(cfg.head_sigma_deg) ** 2
      sp = math.hypot(v[0], v[1])
      if v[0] * math.cos(k.h) + v[1] * math.sin(k.h) < 0:
        sp = -sp
      seen = tuple(sorted((cam for cam, tc in k.last_cam_t.items() if tc > self.t - cfg.seen_by_s), key=repr))
      out.append(TrackView(k.id, k.cls, float(x), float(y), h, k.L, k.W, float(sp), 1 - math.exp(-max(k.l, cfg.pd_min)),
                           "confirmed" if seen else "coasting", seen, cov, np.zeros((2, 2)) if k.stand else R @ k.PM[2:4, 2:4] @ R.T))
    live = {k.id for k in self.tracks}
    for i in sorted(named - live):     # held, but the track itself is gone: its last place, marked as coasting
      h_ = self.held.get(i)
      if h_ is None:
        continue
      if h_["car"]:
        (x, y), hd, cov2 = h_["pos"], h_["h"], h_["cov"]
      else:
        x, y = self._car(h_["pos"], pose)
        hd, cov2 = wrap(h_["h"] - pose[2]), R @ h_["cov"] @ R.T
      y = S.keep_off_ego(x, y, hd, h_["L"], h_["W"], z)
      cov = np.zeros((3, 3))
      cov[:2, :2] = cov2
      cov[2, 2] = math.radians(cfg.head_sigma_deg) ** 2
      out.append(TrackView(i, h_["cls"], float(x), float(y), hd, h_["L"], h_["W"], 0.0, 1 - math.exp(-max(h_["l"], cfg.pd_min)),
                           "coasting", (), cov))
    return out
