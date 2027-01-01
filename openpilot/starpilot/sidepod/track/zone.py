"""Per-side blind-spot zone state: the probability that a published road user overlaps the zone, the decision rule of
record ("P >= 0.3, held 0.3 s") and the explicit `unknown`.

Extracted from npu/track/zone.py (ZoneConfig geometry), npu/bevtrack/zone_prob.py (`p_overlap`, the probability of an
occupied side-frame, the hold) and the owner / design rules of RESEARCH_LOG E29 / E34 / D6 ("unknown for the first 0.5 s
after power-on", hold in SECONDS).

P(occupied) = 1 - prod over tracks (1 - existence x P(track footprint overlaps the zone)); P(overlap) by sampling the
track's (x, y, heading) from its covariance (K = 48 fixed standard-normal samples, std scale 1.0, plus a 0.1 m / 1 deg
floor); tracks without a rectangle state: (x, y) from the published point covariance and the class-size box.
Decision: ON when P >= 0.3; stays ON for `hold_s` seconds after the last cycle with P >= 0.3 (research: 3 frames at
10 Hz, E34 recommended rule `h3p1>=0.3`).  Zone geometry = ISO 17387:2008-era PLACEHOLDER (to be re-derived from
ISO 17387:2026 before any gate is frozen), as in the research.
"""
# ruff: noqa: C408  (dict(...) calls kept as in the research code)
import math
from dataclasses import dataclass

import numpy as np

from .geometry import overlap_axis_rect, rect_poly, rect_state

# default_rng(0).normal(size=(48, 3)) of the research (zone_prob.py), frozen here so that the result does not depend on
# the numpy version's generator stream.
Z_TABLE = np.array([
  (0.1257302210933933, -0.1321048632913019, 0.6404226504432821),
  (0.10490011715303971, -0.535669373161111, 0.36159505490948474),
  (1.3040000451301372, 0.9470809631292422, -0.7037352358069926),
  (-1.2654214710460525, -0.6232744625373522, 0.0413259793472436),
  (-2.3250307746388343, -0.21879166393254573, -1.2459109472530652),
  (-0.7322673547034516, -0.5442589828573099, -0.31630015636915454),
  (0.4116305363741328, 1.0425133694426776, -0.12853466294403426),
  (1.3664634705496859, -0.6651946734866135, 0.3515100700930197),
  (0.9034701816518086, 0.09401229776087457, -0.7434992493538084),
  (-0.9217253762584194, -0.45772582566733916, 0.2201951234700494),
  (-1.009618183538736, -0.20917557487171307, -0.15922500991447772),
  (0.5408455846858077, 0.2146591225063409, 0.3553727090399214),
  (-0.6538286094183394, -0.12961363369276946, 0.7839754700613295),
  (1.4934311452207607, -1.2590655321041202, 1.5139237747390626),
  (1.3458754237823045, 0.7813114007004275, 0.2644556303293035),
  (-0.3139228145364278, 1.4580206835369587, 1.9602583164499647),
  (1.801634869866125, 1.31510376473437, 0.357380410658956),
  (-1.2083186322821715, -0.004454133120083229, 0.6564749350763358),
  (-1.2883614637495544, 0.39512206018200824, 0.42986369482223),
  (0.6960427239628685, -1.184117966757189, -0.6617025720390349),
  (-0.43643524714322124, -1.169801907772864, 1.739367877130134),
  (-0.4959107284421519, 0.3289696294602021, -0.258572545473924),
  (1.5834728788021222, 1.3203609870818391, 0.6333526228249152),
  (-2.2035098806466507, 0.05202897425988651, 0.6836861907765345),
  (1.0039615758421696, -0.6179070447076008, 1.8220113633283233),
  (-1.3204309700132935, -0.6615280218152191, 0.9350499881140221),
  (0.049054613825311656, 2.002392583645255, 0.18851919251246557),
  (-0.6331940901922267, -0.37756350523280824, -1.0911461176191954),
  (-1.277680166386608, 0.6304114907682319, 0.5811658124128057),
  (1.294558819441117, -0.7546057912599311, 1.689107452443673),
  (-0.2873877078086663, 1.5744082788445868, -0.4327858471825968),
  (-0.735483292342275, 0.24978537155866684, 1.0314530848694723),
  (0.16100957671534466, -0.5855288241233366, -1.341219714076669),
  (-1.401520214917428, 0.5026828498748657, 0.989713033285805),
  (-0.1642945926252907, -1.0743648582284346, 0.8730421526217066),
  (-1.2803939447145731, -0.7130680950592722, 0.6210178535400985),
  (-2.2501411735745918, 0.38636959756630584, -0.5816408364095031),
  (0.10927969747781388, -0.07570152622082311, 0.20211439504395987),
  (0.6941719367070082, -0.7583697508984092, 1.4209820223119163),
  (0.726093788947765, 0.843732662303268, 1.1648639811110282),
  (0.7875882217058694, 0.844078680578592, 0.07559361074288512),
  (-1.4267738509897323, -0.13504510003701392, -0.7695146401767057),
  (-1.4227417685154136, 0.25845279091298756, -0.5685494541476426),
  (-1.0298044380114637, -1.0430010800715654, 0.26841707970891465),
  (0.35867194917034445, 1.3224574697668332, -0.013914668524093734),
  (1.0418397592128221, 1.4022648267725224, 1.1501656361496921),
  (-2.3653039062769743, 1.228683719203421, 0.33962000824864264),
  (0.42377135285334727, 0.37122741773625884, 0.3827571602707609),
])


Z_MAX_NORM = float(np.max(np.linalg.norm(Z_TABLE, axis=1)))   # the farthest any of the 48 samples is from the mean, in standard deviations (all three axes)


# How long a track that is no longer detected may keep the zone `occupied` (rv_review_experiments/track-hold/REPORT.md "Recommended rule",
# requirements TH-1, TH-2; derivation: longest detector gap on a real car in the zone 0.86 s, a passing car's 0.25 s).  Ages are measurement
# (capture) time since the last detection.  The only place these two numbers are set (the native core receives them in pt_zone_config).
UNSEEN_IN_S = 2.0      # TH-1: last seen overlapping the zone, held while the predicted footprint still overlaps it (then the zone hold hold_s on top)
UNSEEN_OUT_S = 0.3     # TH-2: last seen outside the zone, may raise or keep `occupied` this long and no longer
# Two reasons for `unknown` instead of `free`.  HIDDEN: a car last seen outside is predicted in the zone and not detected (at most unseen_in_s): the
# lane-change hook treats it like `occupied`.  OCCLUDED (TH-4): the hold of a car last seen inside expired and its place cannot be seen: like any
# other side without a view.
HIDDEN = 'hidden'
OCCLUDED = 'occluded'


# The open rear padding of the zone: how far behind the ego car's rear edge it reaches (Line B).  3.0 m is the value in force; the owner has
# NOT decided it (docs: 6.7 m vs 7.4 m of fore-aft reach behind the lens).  One name so that the decision is a one-line change.
BSZ_BEHIND_M = 3.0


@dataclass
class ZoneConfig:
  # ---- ISO 17387:2008-era PLACEHOLDER geometry (vehicle frame: x forward, y left; origin = vehicle reference point)
  ego_front: float = 2.6        # m, front edge of the ego vehicle from the origin
  ego_rear: float = -2.6        # m, rear edge
  ego_half_width: float = 1.0   # m
  lat_min: float = 0.5          # m from the ego side: zone starts here ...
  lat_max: float = 3.0          # ... and ends here (adjacent lane)
  bsz_behind: float = BSZ_BEHIND_M   # m behind the rear edge (Line B) .. the front edge
  # ---- decision rule of record (RESEARCH_LOG E34: P >= 0.3 held 0.3 s; D6: unknown for 0.5 s after power-on)
  p_on: float = 0.3
  hold_s: float = 0.3
  hold_tol_s: float = 0.05      # a hold of 3 frames at 10 Hz = 0.3 s; frame times jitter by a few ms
  warmup_s: float = 0.5
  unseen_in_s: float = UNSEEN_IN_S
  unseen_out_s: float = UNSEEN_OUT_S
  scale: float = 1.0            # covariance std scale of the sampled overlap probability (E34: x1)

  def bsz(self, side):
    y0 = self.ego_half_width + self.lat_min
    y1 = self.ego_half_width + self.lat_max
    return (self.ego_rear - self.bsz_behind, self.ego_front, (y0, y1) if side > 0 else (-y1, -y0))


POS_VAR_MAX = 200.0 ** 2     # m^2: a published position variance above this is not a position estimate (also podtrackd.valid_output)


def p_overlap(o, zone, scale, Z=Z_TABLE):
  """probability that the track `o` (a published-track dict of RectPodTracker: x, rect, rect_P, P2, cls) overlaps the zone (x0, x1, y0, y1).
  One published estimate, one footprint per track (K4 of docs/POD_TRACKER_LATENCY_ONE_STATE.md): the rectangle state when the track publishes one
  (publish-time gate P withholds a runaway rectangle), else the point state with the class-size box."""
  return _p_overlap_state(o, zone, scale, Z)


def state_finite(o):
  """docs/POD_TRACKER_TIMING.md F.1: the position of every state the zone looks at (point; rectangle with size) is a number."""
  if not np.isfinite(np.asarray(o['x'], float)[:2]).all():
    return False
  r = o.get('rect')
  return r is None or bool(np.isfinite(np.asarray(r, float)[:5]).all())


def _p_overlap_state(o, zone, scale, Z):
  x0, x1, y0, y1 = zone
  if not state_finite(o):
    return 1.0           # F.1: a track that does not know where it is is no evidence that the zone is empty (a NaN comparison reads `no overlap`)
  s, has = rect_state(o)
  if has and o.get('rect_P') is not None:
    P = np.array(o['rect_P'], float) * scale * scale
  else:
    P = np.zeros((3, 3))
    P[:2, :2] = np.array(o.get('P2', np.eye(2) * 0.25), float) * scale * scale
  # quick reject: the footprint cannot reach the zone.  A fixed reach of the track's CENTRE (8 m) rejected a long vehicle whose front was inside the
  # zone (a 16.5 m semi, centre 8.1 m away): the bound is the footprint's own half diagonal plus the farthest sampled offset of the centre.
  # A covariance with no bound (not finite, a negative variance, or above POS_VAR_MAX) counts as overlapping when near, below: the reach is then the old 8 m or the half diagonal.
  dx = max(x0 - s[0], 0.0, s[0] - x1)
  dy = max(y0 - s[1], 0.0, s[1] - y1)
  reach = 0.5 * math.hypot(s[3], s[4])
  # The covariance must be representable BEFORE it may bound anything: finite, symmetric, position variance within POS_VAR_MAX and a Cholesky
  # factor of the floored matrix.  A track whose uncertainty cannot be represented is no evidence that the zone is empty: it is never quick-rejected
  # nearer than max(8 m, half diagonal) and counts as overlapping (probability 1) within that reach (the daemon also refuses to publish such a track).
  Lc = None
  if np.isfinite(P).all() and max(P[0, 0], P[1, 1]) <= POS_VAR_MAX * scale * scale and \
      all(abs(P[i, j] - P[j, i]) <= 1e-6 * (1.0 + abs(P[i, j]) + abs(P[j, i])) for i in range(3) for j in range(i + 1, 3)):
    try:
      Lc = np.linalg.cholesky(P + np.diag([0.1 ** 2, 0.1 ** 2, math.radians(1.0) ** 2]))
    except np.linalg.LinAlgError:
      Lc = None
  if Lc is None:
    return 0.0 if math.hypot(dx, dy) > max(reach, 8.0) else 1.0
  reach += Z_MAX_NORM * math.sqrt(P[0, 0] + 0.1 ** 2 + P[1, 1] + 0.1 ** 2) + 1e-9
  if math.hypot(dx, dy) > reach:
    return 0.0
  hit = 0
  for z in Z:
    d = Lc @ z
    if overlap_axis_rect(rect_poly(s[:2] + d[:2], s[2] + d[2], s[4], s[3]), x0, x1, y0, y1):
      hit += 1
  return hit / len(Z)


def p_occupied(outs, zone, scale, Z=Z_TABLE):
  """P(occupied) of one side and the ids of the tracks that can overlap it: 1 - prod (1 - existence x P(overlap))."""
  q = 1.0
  ids = []
  for o in outs:
    po = p_overlap(o, zone, scale, Z)
    if po > 0:
      pe = float(o['p_exist'])
      q *= 1.0 - (min(1.0, pe) if math.isfinite(pe) else 1.0) * po      # F.1: a non-finite existence counts as certain
      ids.append(o['id'])
  return 1.0 - q, ids


VANISHED_MAX = 8      # vanished road users remembered per side (the native core: the same)


# The raw-box guard: what the pictures themselves showed in the zone keeps it from reading `free`, whatever the tracks say (a track that
# drifted away from its car, or never got confirmed).  The new tracker's rule `weakBox` (world/rules.py) in a strong form.  A box counts when a
# car-sized outline along our car, centred on its ground point, reaches BOX_GUARD_DEPTH_M into the zone in both directions.
BOX_GUARD_CLASSES = (0, 1, 2, 4)
BOX_GUARD_SCORE = 0.45
BOX_GUARD_WINDOW_S = 0.5
BOX_GUARD_DEPTH_M = 0.3
BOX_GUARD_HALF = (2.1, 0.9)     # half length, half width of the outline, m


def boxes_block(votes, t, cfg_zone, side, n):
  """True when at least `n` (> 0) of `votes` [(time, x, y)] of the last BOX_GUARD_WINDOW_S reach into the zone of `side` at time `t`."""
  if n <= 0:
    return False
  x0, x1, (y0, y1) = cfg_zone.bsz(side)
  hl, hw = BOX_GUARD_HALF
  d = BOX_GUARD_DEPTH_M
  k = 0
  for tv, x, y in votes:
    if tv <= t + 1e-6 and t - tv <= BOX_GUARD_WINDOW_S + 1e-6 and min(x + hl, x1) - max(x - hl, x0) >= d and min(y + hw, y1) - max(y - hw, y0) >= d:
      k += 1
  return k >= n


class SideZone:
  """one side's rule: P >= p_on, held hold_s, `unknown` while the start-up window runs or an external reason says so.

  A published record may state `t_seen` (the time of the track's last detection; absent: seen now) and `hidden` (its place is in no view of the
  cameras that delivered, or behind another track).  A track that is not detected any more (lost frames included) counts as follows:
  last seen overlapping the zone (existence x P >= p_on) and still overlapping it (P >= p_on): `occupied` without existence decay up to
  unseen_in_s; any other: its ordinary contribution up to unseen_out_s, then none.  No speed enters: a standing car counts like any other.

  `vanished_t`: the newest last detection of a road user that VANISHED in the zone: last seen overlapping it, not detected any more and still
  predicted in it when its hold ended (or when its track was deleted).  One predicted to have left does not count.  It outlives the track, and
  it is cancelled when that road user (the same track) is detected again.  The rule itself decides nothing with it: podtrackd withholds `free`
  after it (sight.py)."""

  def __init__(self, side, cfg=None):
    self.side = side
    self.cfg = cfg or ZoneConfig()
    self.last_on_t = None
    self.seen = {}           # track id -> (t_seen, was overlapping the zone at that detection)
    self.lost = {}           # track id -> t_seen of one last seen in the zone, not detected now and still predicted in it
    self.gone = {}           # track id -> t_seen of a road user that vanished (at most VANISHED_MAX, the newest ones)

  def update(self, t, t_start, outs, unknown_reason=None, t_hold=None):
    """-> dict(state, p, raw_on, ids, unknown_reason).  t: time of this cycle; t_start: time of the first cycle.  t_hold (delay compensation, 2.8): the
    time the hold timer runs in = the reference time the footprints refer to (None: `t`); the warm-up window stays in `t`."""
    c = self.cfg
    x0, x1, (y0, y1) = c.bsz(self.side)
    th = t if t_hold is None else t_hold
    q, ids, seen = 1.0, [], {}
    held = now = hidden = occluded = False
    newest = None            # newest detection time among the contributing tracks
    for o in outs:
      po = p_overlap(o, (x0, x1, y0, y1), c.scale)
      pe = float(o['p_exist'])
      pe = min(1.0, pe) if math.isfinite(pe) else 1.0      # F.1: a non-finite existence counts as certain
      t_seen = o.get('t_seen', t) if c.unseen_in_s >= 0 else t      # < 0: the unseen rule is off (the research-parity tests)
      age = t - t_seen
      rec = self.seen.get(o['id'])
      if rec is None or t_seen > rec[0]:
        rec = (t_seen, pe * po >= c.p_on)
      seen[o['id']] = rec
      if t_seen > self.gone.get(o['id'], math.inf):
        del self.gone[o['id']]               # the same road user, detected again: nothing has vanished
      still_in = rec[1] and po >= c.p_on
      if still_in and age > c.unseen_out_s + 1e-6:
        self.lost[o['id']] = rec[0]
      else:
        self.lost.pop(o['id'], None)       # seen again, or predicted to have left
      if still_in and age <= c.unseen_in_s + 1e-6:
        part = max(pe * po, c.p_on)
        held = True
      elif age <= c.unseen_out_s + 1e-6:
        part = pe * po
      else:
        part = 0.0
        occluded = occluded or (still_in and bool(o.get('hidden')))
        # last seen outside, predicted inside by now: too old to raise `occupied` (TH-2), too recent to call the side empty
        hidden = hidden or (not rec[1] and po >= c.p_on and age <= c.unseen_in_s + 1e-6)
      if part > 0:
        q *= 1.0 - part
        ids.append(o['id'])
        now = now or rec[1] or age <= c.hold_tol_s
        newest = t_seen if newest is None else max(newest, t_seen)
    self.seen = seen
    for i, t_lost in list(self.lost.items()):
      if i not in seen or t - t_lost > c.unseen_in_s + 1e-6:
        self.gone[i] = t_lost
        if i not in seen:
          del self.lost[i]
    while len(self.gone) > VANISHED_MAX:
      del self.gone[min(self.gone, key=self.gone.get)]
    p = 1.0 - q
    raw_on = held or p >= c.p_on
    if raw_on:
      # the hold timer starts now, except when only unseen tracks that were never in the zone raise it: then from their last detection (TH-2)
      start = th if held or now else min(th, newest + (th - t))
      self.last_on_t = start if self.last_on_t is None else max(self.last_on_t, start)
    on = raw_on or (self.last_on_t is not None and th - self.last_on_t <= c.hold_s + c.hold_tol_s)
    reason = unknown_reason
    if reason is None and t - t_start < c.warmup_s:
      reason = 'warmup'
    if reason is None and (hidden or occluded) and not on:
      reason = HIDDEN if hidden else OCCLUDED
    state = 'unknown' if reason is not None else ('occupied' if on else 'free')
    return dict(state=state, p=p, raw_on=raw_on, on_hold=on, ids=ids, unknown_reason=reason, vanished_t=max(self.gone.values(), default=None))
