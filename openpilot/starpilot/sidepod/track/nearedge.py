"""Nearest road edge beside our car, per side: its own published signal ("rule C" of the line-work review, 2026-12-24).

INFORMATION ONLY: nothing here feeds the zone verdict, a track or a lane state, and nothing may act on the value.

What a value is NOT:
  - it is the nearest place of the ONE edge we track, so a nearer edge can go unseen, and a far value never proves that there is room;
  - it can be paint or a slab joint and not an edge at all, above all under 0.8 m;
  - sigma is the distance's spread if it is that edge: it covers neither of the two errors above.

The value is today's tracked road-edge slot (`em`: EL / ER) read at the stations along our body, published only when all of these hold:
  1. at least MIN_STATIONS known stations beside us,
  2. their gap (metres from our BODY SIDE) spreads less than SPREAD_M,
  3. the nearest gap lies inside (GAP_MIN_M, GAP_MAX_M),
  4. 1-3 have held without a break for HOLD_S,
  5. the lane model itself reported road-edge points within TOL_M of that stretch in at least MIN_PICTURES pictures of the last WINDOW_S.
Otherwise the side is NOT KNOWN, with the first reason that failed.  Not known is never "no edge" and never "free", and it is a common state.
The thresholds are those of the reviewed rule (not tuned here).
The native core has the same rules (track/native/src/nearedge.cpp); tests/test_track_nearedge.py compares the two.
"""
import math
from dataclasses import dataclass, replace

import numpy as np

MIN_STATIONS = 3
SPREAD_M = 0.8
GAP_MIN_M, GAP_MAX_M = 0.2, 6.0        # outside (both exclusive) the value is not believed: also rejects runaway slot values
HOLD_S = 0.5
HOLD_SLACK_S = 0.01                    # frame times jitter by a few ms
STEP_GAP_S = 0.35                      # a longer hole between two evaluations starts the hold again
MIN_PICTURES = 8
MIN_POINTS = 2                         # road-edge points of one picture within TOL_M, for the picture to count
TOL_M = 0.25
END_M = 0.3                            # a point this far beyond the first / last station still supports the stretch
WINDOW_S = 3.0
NO_DATA_S = 0.5                        # no lane output of this side's cameras for this long: no data
ID_JUMP_M = 0.8                        # a value this far from the last one, or ...
ID_GAP_S = 1.0                         # ... one after this long without a value, is another edge (new id)
SIG_FLOOR_M = 0.12
LEAN_DEG = 0.3                         # calibration lean, one standard deviation
MAX_PICTURES = 192                     # bound of the picture memory (3 s of 40 pictures/s = 120)
MAX_POINTS = 384                       # road-edge points kept of one picture (the rest are dropped)
ID_MAX = 0x7FFFFFFF

SOURCES = ('none', 'trackedEdge', 'lineMap')
# the first one is the default of an empty record: a consumer of nothing reads "not known, no data"
# 'tooNear': at or under GAP_MIN_M from the body side, or inside the body (maybe a wrong line): never to be read as far.  'range' is kept for a
# gap that is neither (not a number).
REASONS = ('noData', 'none', 'noStations', 'spread', 'range', 'hold', 'support', 'badValue', 'tooNear', 'tooFar')
SIDES = (('left', 1, 'EL'), ('right', -1, 'ER'))


@dataclass
class NearEdgeOut:
  """valid False = NOT KNOWN (never "no edge", never "free"); dist / sigma / x_from / x_to / age / id are then 0."""
  valid: bool = False
  reason: str = 'noData'       # REASONS; 'none' exactly when valid
  source: str = 'none'         # SOURCES
  id: int = 0                  # the same id = the same edge as before; a change = another edge, not a jump of the same one
  pictures: int = 0            # pictures of the last 3 s that support the stretch (0 when the shape tests already failed)
  dist: float = 0.0            # m from our body side to the nearest place of the ONE tracked edge (a nearer one can go unseen); > 0
  sigma: float = 0.0           # m, one standard deviation IF it is that edge (not paint or a joint)
  x_from: float = 0.0          # stretch along our body the edge is known on (vehicle frame, x forward); nothing is claimed outside it
  x_to: float = 0.0
  age: float = 0.0             # s since a camera last saw the edge there


def sanitize(o, rear, front):
  """a value that is not a finite number, is negative or lies outside the signal's reach is never published: not known, `badValue`."""
  if not o.valid:
    return o
  vals = (o.dist, o.sigma, o.x_from, o.x_to, o.age)
  ok = (all(math.isfinite(v) for v in vals) and GAP_MIN_M < o.dist < GAP_MAX_M and 0.0 < o.sigma < 100.0
        and rear - 1e-6 <= o.x_from <= o.x_to <= front + 1e-6 and 0.0 <= o.age <= WINDOW_S + STEP_GAP_S)
  return o if ok else NearEdgeOut(reason='badValue', pictures=o.pictures)


def beside_stations(y, known, xs, rear, front):
  """indices of the known stations along our body that belong to a run of at least two known stations."""
  k = np.asarray(known, bool) & np.isfinite(y)
  run = np.zeros(len(k), bool)
  run[1:] |= k[1:] & k[:-1]
  run[:-1] |= k[:-1] & k[1:]
  return np.flatnonzero(run & (xs >= rear) & (xs <= front))


class NearEdges:
  """state of the signal: the road-edge points of the last pictures (world coordinates of the ego's dead reckoning), the running hold of the
  shape tests and the newest value of each side.  A tracker restart throws the object away."""

  def __init__(self):
    self.pics = []                                   # (t, side +-1, (n, 2) world points; never written after it is stored)
    self.ok_since = {sd: None for _, sd, _ in SIDES}
    self.t_last = None                               # time of the newest evaluation
    self.last = {sd: None for _, sd, _ in SIDES}     # (t, dist, id) of the newest valid value
    self.next_id = 1
    self.out = {name: NearEdgeOut() for name, _, _ in SIDES}

  def __deepcopy__(self, memo):                      # the per-frame replay copies the state before every frame: the point arrays are shared
    c = NearEdges.__new__(NearEdges)
    c.pics = list(self.pics)
    c.ok_since, c.last = dict(self.ok_since), dict(self.last)
    c.t_last, c.next_id = self.t_last, self.next_id
    c.out = {k: replace(v) for k, v in self.out.items()}
    return c

  def forget(self):
    """the camera set or a mounting changed: the stored points no longer mean what they did."""
    self.pics = []
    self.ok_since = dict.fromkeys(self.ok_since)

  def add_picture(self, t, side, pts):
    """one picture with a lane part: its road-edge points in world coordinates (may be empty: the camera looked and saw none)."""
    pts = np.asarray(pts, float).reshape(-1, 2)
    pts = pts[np.isfinite(pts).all(1)][:MAX_POINTS]
    self.pics.append((float(t), int(side), pts))
    if len(self.pics) > MAX_PICTURES:
      del self.pics[:len(self.pics) - MAX_PICTURES]

  def evaluate(self, t, Tend, em, zone, lens_h):
    """t: the time of the edge slot `em` (a lanes.MapR with keys EL, ER; None: no edges); Tend: ego pose 3x3 at t (None: no ego motion); zone:
    the ego car's body (ZoneConfig); lens_h: {side +-1: camera height m} of the sides that have a camera.  -> {'left': NearEdgeOut, 'right': ..}"""
    self.pics = [p for p in self.pics if p[0] > t - WINDOW_S]
    if self.t_last is not None and not (0.0 <= t - self.t_last <= STEP_GAP_S):
      self.ok_since = dict.fromkeys(self.ok_since)
    self.t_last = t
    out = {}
    for name, sd, key in SIDES:
      try:                                  # information only: a fault here must not stop the step (zones, tracks, lines)
        out[name] = self._side(t, Tend, em, zone, lens_h, sd, key)
      except Exception:
        self.ok_since[sd] = None
        out[name] = NearEdgeOut(reason='badValue')
    self.out = out
    return self.out

  def fail(self):
    """the signal could not be computed at all: both sides not known."""
    self.forget()
    self.out = {name: NearEdgeOut(reason='badValue') for name, _, _ in SIDES}

  def _side(self, t, Tend, em, zone, lens_h, sd, key):
    def unknown(reason, pictures=0, keep_hold=False):
      if not keep_hold:
        self.ok_since[sd] = None
      return NearEdgeOut(reason=reason, pictures=pictures)

    newest = max((p[0] for p in self.pics if p[1] == sd), default=None)
    if em is None or Tend is None or sd not in lens_h or newest is None or not t - newest <= NO_DATA_S:
      return unknown('noData')
    xs, y, var = em.XS, em.y[key], em.var[key]
    idx = beside_stations(y, var < 0.3 ** 2, xs, zone.ego_rear, zone.ego_front)
    if len(idx) < MIN_STATIONS:
      return unknown('noStations')
    gap = sd * y[idx] - zone.ego_half_width
    if not float(np.ptp(gap)) < SPREAD_M:
      return unknown('spread')
    j = int(np.argmin(gap))
    d = float(gap[j])
    if d <= GAP_MIN_M:
      return unknown('tooNear')
    if d >= GAP_MAX_M:
      return unknown('tooFar')
    if not GAP_MIN_M < d < GAP_MAX_M:
      return unknown('range')
    if self.ok_since[sd] is None:
      self.ok_since[sd] = t
    if t - self.ok_since[sd] < HOLD_S - HOLD_SLACK_S:
      return unknown('hold', keep_hold=True)
    # ---- support: pictures whose own road-edge points lie on this stretch
    X, Y = xs[idx], y[idx]
    c, s = float(Tend[0, 0]), float(Tend[1, 0])
    ox, oy = float(Tend[0, 2]), float(Tend[1, 2])
    n, seen = 0, None
    for tp, _, P in self.pics:
      if not tp <= t + 0.06 or not len(P):
        continue
      dx, dy = P[:, 0] - ox, P[:, 1] - oy
      px, py = c * dx + s * dy, -s * dx + c * dy
      m = (px > X[0] - END_M) & (px < X[-1] + END_M)
      if np.count_nonzero(m) < MIN_POINTS or np.count_nonzero(np.abs(py[m] - np.interp(px[m], X, Y)) < TOL_M) < MIN_POINTS:
        continue
      n += 1
      seen = tp if seen is None or tp > seen else seen
    if n < MIN_PICTURES:
      return unknown('support', n, keep_hold=True)
    h = lens_h[sd]
    drop = 0.0114 * max(d + zone.ego_half_width - 1.3, 0.0) ** 2            # fall of a two-way street beside us (measured, unknown per street)
    sig = max(math.sqrt(max(float(var[idx[j]]), 0.0)), SIG_FLOOR_M) ** 2
    sig += ((d * d + h * h) / h * math.radians(LEAN_DEG)) ** 2 + (0.5 * d * drop / (h + drop)) ** 2
    last = self.last[sd]
    if last is None or not (t - last[0] <= ID_GAP_S) or abs(d - last[1]) > ID_JUMP_M:
      eid = self.next_id
      self.next_id = self.next_id + 1 if self.next_id < ID_MAX else 1
    else:
      eid = last[2]
    o = sanitize(NearEdgeOut(True, 'none', 'trackedEdge', eid, n, d, math.sqrt(sig), float(X[0]), float(X[-1]), max(0.0, t - seen)),
                 zone.ego_rear, zone.ego_front)
    if o.valid:
      self.last[sd] = (t, d, eid)
    return o
