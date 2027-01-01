"""Lane and road-edge state of the joint estimator, and its inputs.

Extracted from npu/bevtrack/joint.py (LaneMapState, resample, interp_state, comma_consume, lane_heading_update,
lane_strip, lane_zone, KEYS / SIDE / NOMINAL / KNOWN) and npu/bevtrack/lane_sys.py (MapR, project_lines, DetFrame,
lane_meas, edge_meas, make_vis, the REAL settings).  The truth readers, stand-in emulations (comma_report,
pod_report, edge_standin), the lane-to-plane coupling 2 and the cars-to-lanes coupling 3 of the research are not
carried over (they need lidar lane truth, or are off in the configuration of record).

A  `MapR` / `LaneMapState`: boundaries in the ego frame, each = lateral position y_j and variance var_j at fixed
   stations x = -20 .. +40 m (1 m stations for MapR in the configuration of record, 4 m for LaneMapState).
   Lane keys L2 L1 R1 R2 (first / second boundary left / right of the ego), road-edge keys EL ER.
B  `project_lines`, `DetFrame`, `lane_meas`, `edge_meas`: decoded line pieces (sensor pixels) -> ground points in the
   ego frame -> boundary candidates -> association to the states.
C  `comma_consume`: an openpilot modelV2-style lane report -> ego-frame points.
D  `lane_heading_update` (coupling 1: lane direction -> rectangle heading; off by default, LaneConfig.c1), `lane_zone` (coupling 4).
"""
# ruff: noqa: C408  (dict(...) calls kept as in the research code)
import math
from dataclasses import dataclass

import numpy as np

from .geometry import overlap_axis_rect, rect_poly, rect_state
from .kalman import REF_CYCLE_S

KEYS = ('L2', 'L1', 'R1', 'R2')
SIDE = {'L1': (1, 1), 'L2': (1, 2), 'R1': (-1, 1), 'R2': (-1, 2)}      # key -> (side, order)
NOMINAL = {'L1': 1.68, 'L2': 1.68 + 3.3, 'R1': -1.68, 'R2': -1.68 - 3.3}
KNOWN = 0.3 ** 2
EKEYS = ('EL', 'ER')
ESIDE = {'EL': 1, 'ER': -1}
E_NOM = {'EL': 6.0, 'ER': -6.0}
X_MEAS = np.arange(-20.0, 20.1, 2.0)           # stations at which the candidates are read (-20 .. +20 m every 2 m)
MERGE_M = 0.8                                  # candidates closer than this are one line (merge_candidates)
# resample(): where the local cubic is used instead of straight interpolation (the values of lanes.cpp).  A turn can bring two moved stations to
# within millimetres of each other in x; the cubic divides by those gaps and returned up to millions of metres.
CUBIC_MIN_GAP_M = 0.5                           # every x gap between the cubic's points (half the 1 m station spacing)
CUBIC_MAX_BEND_M = 0.5                          # the cubic's distance from straight interpolation (a curve of radius 1 m bends 0.125 m)
# A boundary with a lateral position beyond this (or not a number) is not a road line: MapR drops it.  Stations reach from 20 m behind to 40 m ahead and
# pod measurements 20 m from the camera, so even a station turned fully sideways stays within hypot(40, 20) = 45 m.
LINE_MAX_M = 60.0
COMMA_ORDER = ('L2', 'L1', 'R1', 'R2')         # outer-left, inner-left, inner-right, outer-right
W_NOM = 3.3                                     # nominal lane width (joint_proto.W_NOM)
ZONE_STATIONS = np.array([-8.0, -4.0, 0.0, 4.0])       # the stations: the strip is judged over the zone's own x extent (ZoneConfig.bsz)


@dataclass
class LaneConfig:
  """lane_sys.REAL + the state settings of the run of record (lane_sys_run.py `--pod real --comma --c1`, defaults
  confirm 3, q_miss 0.01, spacing 1.0, carry 'info'; RESEARCH_LOG E44 / E47), BAND_TOP / EGO_ROWS of lane_sys.py.  One difference from that run:
  `c1` is off here (the run of record had it on; the pinned-run tests switch it on)."""
  r_max: float = 20.0          # ground range limit of lane pixels from the camera, m
  sig0: float = 0.12           # node sigma = hypot(sig0, sig_r * ground range)
  sig_r: float = 0.03
  gate: float = 0.8
  edge_gate: float = 1.0
  edge_min: float = 1.0
  edge_max: float = 15.0
  min_score: float = 0.0
  band_top: float = 272.0      # source rows above this are not used (the band the lane model was trained on)
  spacing: float = 1.0
  carry: str = 'info'
  confirm: int = 3
  q_miss: float = 0.01
  lane_max_gap: float = 8.0
  lane_max_extrap: float = 2.0
  edge_max_gap: float = 8.0
  edge_max_extrap: float = 2.0
  edges: bool = True
  c1: bool = False             # coupling 1: lane state -> rectangle heading.  Off: a line not parallel to the road turned a car out of the zone
  c1_sig_deg: float = 4.0
  c1_gate_deg: float = 10.0
  c1_max_r: float = 25.0
  comma_pmin: float = 0.5
  comma_xmin: float = 3.0
  comma_cam_x: float = 0.5     # modelV2 frame origin (road camera) at ego x = +0.5 m, y = 0 (research assumption)
  comma_p1: float = 0.005      # the consumer assumes sigma(x) = std + 0.5 % of x


# ======================================================================== A. lane state
class LaneMapState:
  """joint.LaneMapState: four boundaries, 4 m stations (E39).  Not used in the run of record (MapR is)."""
  XS = np.arange(-20.0, 40.1, 4.0)          # 16 stations
  VAR0 = 25.0                               # unknown (5 m sigma around the nominal position)
  Q0 = 0.01 ** 2                            # process noise per predict ...
  Q_M = 0.01 ** 2                           # ... + per metre travelled
  GATE = 16.0                               # chi2(1) gate of an update (4 sigma) ...
  RESET_N = 3                               # ... after this many gated rejections in a row the station restarts

  def __init__(self):
    n = len(self.XS)
    self.y = {k: np.full(n, NOMINAL[k]) for k in KEYS}
    self.var = {k: np.full(n, self.VAR0) for k in KEYS}
    self.nrej = {k: np.zeros(n, int) for k in KEYS}
    self.stats = dict(updates=0, rejects=0, resets=0, shifts=0)

  def predict(self, dx, dy, dpsi):
    """the ego moved by (dx, dy) and turned by dpsi (new pose expressed in the old ego frame)."""
    c, s = math.cos(dpsi), math.sin(dpsi)
    q = self.Q0 + self.Q_M * math.hypot(dx, dy)
    for k in KEYS:
      # old station points -> new frame: p_new = R(-dpsi) (p_old - d)
      px, py = self.XS - dx, self.y[k] - dy
      xn, yn = c * px + s * py, -s * px + c * py
      o = np.argsort(xn)
      xn, yn, vn = xn[o], yn[o], self.var[k][o]
      inside = (self.XS >= xn[0] - 1e-9) & (self.XS <= xn[-1] + 1e-9)
      y_new = resample(xn, yn, vn, self.XS)
      v_new = np.interp(self.XS, xn, vn) + q
      y_new[~inside] = NOMINAL[k]
      v_new[~inside] = self.VAR0
      self.y[k], self.var[k] = y_new, np.minimum(v_new, self.VAR0)
      self.nrej[k] = np.where(inside, np.interp(self.XS, xn, self.nrej[k][o]).round().astype(int), 0)
    self._lane_change()

  def _lane_change(self):
    """the ego crossed a boundary: when L1 (R1) is known at x = 0 and lies on the other side, renumber."""
    yl, vl = self.get('L1', 0.0)
    yr, vr = self.get('R1', 0.0)
    if vl < KNOWN and yl < 0.0:            # moved left over L1: old L1 is now R1
      self._shift(['R2', 'R1', 'L1', 'L2'])
    elif vr < KNOWN and yr > 0.0:          # moved right over R1
      self._shift(['L2', 'L1', 'R1', 'R2'])

  def _shift(self, chain):
    """chain[0] <- chain[1] <- chain[2] <- chain[3] <- unknown."""
    for a, b in zip(chain[:-1], chain[1:], strict=False):
      self.y[a], self.var[a], self.nrej[a] = self.y[b].copy(), self.var[b].copy(), self.nrej[b].copy()
    k = chain[-1]
    self.y[k] = np.full(len(self.XS), NOMINAL[k])
    self.var[k] = np.full(len(self.XS), self.VAR0)
    self.nrej[k] = np.zeros(len(self.XS), int)
    self.stats['shifts'] += 1

  def update(self, key, xs, ys, sigmas):
    """measured points (ego frame) of boundary `key` -> scalar updates of the stations near them.  A station inside
    the measured x range (bracketing points <= 8 m apart) takes the linear interpolation of the points; a station
    within 2 m of a single / end point takes that point with sigma grown by 5 cm per metre of distance."""
    xs, ys, sg = (np.atleast_1d(np.asarray(a, float)) for a in (xs, ys, sigmas))
    ok = np.isfinite(xs) & np.isfinite(ys) & np.isfinite(sg)
    xs, ys, sg = xs[ok], ys[ok], sg[ok]
    if not len(xs):
      return 0
    o = np.argsort(xs)
    xs, ys, sg = xs[o], ys[o], sg[o]
    n_up = 0
    for j, x in enumerate(self.XS):
      i = int(np.searchsorted(xs, x))
      if 0 < i < len(xs) and xs[i] - xs[i - 1] <= 8.0:
        a = (x - xs[i - 1]) / max(1e-9, xs[i] - xs[i - 1])
        ym, sm = ys[i - 1] + a * (ys[i] - ys[i - 1]), sg[i - 1] + a * (sg[i] - sg[i - 1])
      else:
        kk = int(np.argmin(np.abs(xs - x)))
        d = abs(xs[kk] - x)
        if d > 2.0:
          continue
        ym, sm = ys[kk], math.hypot(sg[kk], 0.05 * d)
      n_up += self._scalar(key, j, ym, sm * sm)
    return n_up

  def _scalar(self, key, j, ym, R):
    v = self.var[key][j]
    inn = ym - self.y[key][j]
    S = v + R
    if inn * inn / S > self.GATE:
      self.nrej[key][j] += 1
      self.stats['rejects'] += 1
      if self.nrej[key][j] < self.RESET_N:
        return 0
      self.var[key][j] = self.VAR0          # persistent disagreement: start the station again
      self.stats['resets'] += 1
      v, S = self.VAR0, self.VAR0 + R
    self.nrej[key][j] = 0
    K = v / S
    self.y[key][j] += K * inn
    self.var[key][j] = (1 - K) * v
    self.stats['updates'] += 1
    return 1

  def get(self, key, x):
    return interp_state(self.y[key], self.var[key], x)

  def snapshot(self):
    return dict(y={k: self.y[k].astype(np.float32) for k in KEYS}, var={k: self.var[k].astype(np.float32) for k in KEYS})

  def end_frame(self, vis_fn=None):
    """the E39 state has no confirmation / miss ageing."""


def resample(xn, yn, vn, xt, vmax=1.0):
  """lateral positions at the targets xt from the moved station points (xn sorted).  Local cubic (Lagrange) through
  the 4 surrounding points where all are known (var < vmax), else 3, else linear: plain linear resampling every
  frame bends a curve inwards (R = 150 m: 0.18 m after 15 frames).  A cubic is taken only if its points are at least
  CUBIC_MIN_GAP_M apart in x and it stays within CUBIC_MAX_BEND_M of the straight value, so a result is never further
  than that outside the range of yn."""
  out = np.interp(xt, xn, yn)
  good = vn < vmax
  n = len(xn)
  for t, x in enumerate(xt):
    i = int(np.searchsorted(xn, x)) - 1
    if i < 0 or i >= n - 1:
      continue
    for idx in ((i - 1, i, i + 1, i + 2), (i, i + 1, i + 2), (i - 1, i, i + 1)):
      if idx[0] < 0 or idx[-1] >= n or not all(good[k] for k in idx):
        continue
      xs_, ys_ = xn[list(idx)], yn[list(idx)]
      if not (np.diff(xs_) >= CUBIC_MIN_GAP_M).all():
        continue
      val = 0.0
      for a in range(len(idx)):
        w = 1.0
        for b in range(len(idx)):
          if b != a:
            w *= (x - xs_[b]) / (xs_[a] - xs_[b])
        val += w * ys_[a]
      if not abs(val - out[t]) <= CUBIC_MAX_BEND_M:
        continue
      out[t] = val
      break
  return out


def interp_state(y, var, x, xs=LaneMapState.XS, var0=LaneMapState.VAR0):
  """(y, var) of one boundary at x: linear between the two neighbouring stations, unknown outside."""
  if not (xs[0] <= x <= xs[-1]):
    return float('nan'), var0
  return float(np.interp(x, xs, y)), float(np.interp(x, xs, var))


class MapR:
  """lane_sys.MapR: joint.LaneMapState made generic (any set of boundary keys) with what real detections need:
  confirmation (a station is not "known" before `confirm` frames with an accepted measurement), miss ageing (a
  confirmed station that a camera could see this frame and that got no measurement grows by q_miss m^2 per frame),
  finer stations and an information-weighted carry.  confirm=0, q_miss=0, spacing=4, carry='linear' is meant to
  reproduce LaneMapState (the research log says so; `test_track_lanes.py` checks it).  The snapshot is always given on
  the 4 m stations.

  carry 'linear' = LaneMapState.predict (variance interpolated linearly between the moved stations);
  carry 'info' = where exactly one of the two neighbouring moved stations is known, the target takes that station's
  value with its variance divided by its interpolation weight (information-weighted interpolation)."""
  VAR0, Q0, Q_M, GATE, RESET_N = LaneMapState.VAR0, LaneMapState.Q0, LaneMapState.Q_M, LaneMapState.GATE, LaneMapState.RESET_N
  CLAMP = 0.4 ** 2            # an unconfirmed station's variance stays above this (> KNOWN = 0.3^2)
  FORGET = 1.0                # a confirmed station whose variance grew beyond this has to be confirmed again

  def __init__(self, keys, nominal, confirm=3, q_miss=0.01, lane_change=False, x_meas=(-20.0, 20.0), spacing=4.0, carry='linear',
               max_gap=8.0, max_extrap=2.0):
    self.sub = int(round(4.0 / spacing))
    assert abs(self.sub * spacing - 4.0) < 1e-9, spacing
    self.XS = np.arange(-20.0, 40.0 + 1e-6, spacing)
    self.carry = carry
    # update(): interpolate between two measurements at most max_gap apart; otherwise use the nearest measurement
    # if it is within max_extrap.  Defaults (8 m, 2 m) = LaneMapState; the two are independent.
    self.max_gap, self.max_extrap = float(max_gap), float(max_extrap)
    n = len(self.XS)
    self.keys, self.nominal = tuple(keys), dict(nominal)
    self.confirm, self.q_miss, self.lane_change, self.x_meas = int(confirm), float(q_miss), lane_change, x_meas
    self.y = {k: np.full(n, self.nominal[k]) for k in self.keys}
    self.var = {k: np.full(n, self.VAR0) for k in self.keys}
    self.nrej = {k: np.zeros(n, int) for k in self.keys}
    self.nhit = {k: np.zeros(n) for k in self.keys}
    self.upd = {k: np.zeros(n, bool) for k in self.keys}
    self.stats = dict(updates=0, rejects=0, resets=0, shifts=0, expired=0, dropped_tentative=0)
    self.bad_lines = 0                      # boundaries dropped by _guard (not in `stats`: published only when it has happened)

  def predict(self, dx, dy, dpsi, dt=None):
    """dt: elapsed time of the step (s).  The process noise per step is Q0 per research cycle (REF_CYCLE_S), i.e. a rate: Q0 x dt / 0.1 s
    (dt None = one research cycle), plus Q_M per metre travelled."""
    self._guard()                           # before the move too: a NaN would poison the sort (and the cores would differ)
    c, s = math.cos(dpsi), math.sin(dpsi)
    q = self.Q0 * (1.0 if dt is None else dt / REF_CYCLE_S) + self.Q_M * math.hypot(dx, dy)
    n = len(self.XS)
    for k in self.keys:
      px, py = self.XS - dx, self.y[k] - dy
      xn, yn = c * px + s * py, -s * px + c * py
      o = np.argsort(xn)
      xn, yn, vn = xn[o], yn[o], self.var[k][o]
      hn, rn = self.nhit[k][o], self.nrej[k][o]
      inside = (self.XS >= xn[0] - 1e-9) & (self.XS <= xn[-1] + 1e-9)
      y_new = resample(xn, yn, vn, self.XS)
      v_new = np.interp(self.XS, xn, vn)
      h_new = np.interp(self.XS, xn, hn).round()
      if self.carry == 'info':
        i1 = np.clip(np.searchsorted(xn, self.XS), 1, n - 1)
        i0 = i1 - 1
        a = np.clip((self.XS - xn[i0]) / np.maximum(xn[i1] - xn[i0], 1e-9), 0.0, 1.0)
        k0, k1 = vn[i0] < self.FORGET, vn[i1] < self.FORGET
        mixed = inside & (k0 != k1)
        w0, w1 = (1.0 - a) / vn[i0], a / vn[i1]
        wsum = np.maximum(w0 + w1, 1e-12)
        y_new = np.where(mixed, (w0 * yn[i0] + w1 * yn[i1]) / wsum, y_new)
        v_new = np.where(mixed, 1.0 / wsum, v_new)
        h_new = np.where(mixed, np.where(k0, hn[i0], hn[i1]), h_new)
      v_new = v_new + q
      y_new[~inside] = self.nominal[k]
      v_new[~inside] = self.VAR0
      self.y[k], self.var[k] = y_new, np.minimum(v_new, self.VAR0)
      self.nrej[k] = np.where(inside, np.interp(self.XS, xn, rn).round().astype(int), 0)
      self.nhit[k] = np.where(inside, h_new, 0.0)
      self.upd[k] = np.zeros(n, bool)
    self._guard()
    if self.lane_change:
      yl, vl = self.get('L1', 0.0)
      yr, vr = self.get('R1', 0.0)
      if vl < KNOWN and yl < 0.0:
        self._shift(['R2', 'R1', 'L1', 'L2'])
      elif vr < KNOWN and yr > 0.0:
        self._shift(['L2', 'L1', 'R1', 'R2'])

  def _guard(self):
    """a boundary with a lateral position that is not a number or beyond LINE_MAX_M is dropped as a whole: unknown again, so
    neither published nor read by the zone, and the bad values do not feed the next step."""
    n = len(self.XS)
    for k in self.keys:
      if not (np.abs(self.y[k]) <= LINE_MAX_M).all():       # a NaN fails the comparison too
        self.y[k], self.var[k] = np.full(n, self.nominal[k]), np.full(n, self.VAR0)
        self.nrej[k], self.nhit[k] = np.zeros(n, int), np.zeros(n)
        self.bad_lines += 1

  def _shift(self, chain):
    for a, b in zip(chain[:-1], chain[1:], strict=False):
      self.y[a], self.var[a], self.nrej[a], self.nhit[a] = self.y[b].copy(), self.var[b].copy(), self.nrej[b].copy(), self.nhit[b].copy()
    k = chain[-1]
    n = len(self.XS)
    self.y[k], self.var[k], self.nrej[k], self.nhit[k] = np.full(n, self.nominal[k]), np.full(n, self.VAR0), np.zeros(n, int), np.zeros(n)
    self.stats['shifts'] += 1

  def update(self, key, xs, ys, sigmas):
    """as LaneMapState.update; the interpolation gap (max_gap) and the nearest-point reach (max_extrap) are
    parameters (defaults 8 m / 2 m = LaneMapState)."""
    xs, ys, sg = (np.atleast_1d(np.asarray(a, float)) for a in (xs, ys, sigmas))
    ok = np.isfinite(xs) & np.isfinite(ys) & np.isfinite(sg)
    xs, ys, sg = xs[ok], ys[ok], sg[ok]
    if not len(xs):
      return 0
    o = np.argsort(xs)
    xs, ys, sg = xs[o], ys[o], sg[o]
    n_up = 0
    for j, x in enumerate(self.XS):
      i = int(np.searchsorted(xs, x))
      if 0 < i < len(xs) and xs[i] - xs[i - 1] <= self.max_gap:
        a = (x - xs[i - 1]) / max(1e-9, xs[i] - xs[i - 1])
        ym, sm = ys[i - 1] + a * (ys[i] - ys[i - 1]), sg[i - 1] + a * (sg[i] - sg[i - 1])
      else:
        kk = int(np.argmin(np.abs(xs - x)))
        d = abs(xs[kk] - x)
        if d > self.max_extrap:
          continue
        ym, sm = ys[kk], math.hypot(sg[kk], 0.05 * d)
      n_up += self._scalar(key, j, ym, sm * sm)
    return n_up

  def _scalar(self, key, j, ym, R):
    v = self.var[key][j]
    inn = ym - self.y[key][j]
    S = v + R
    if inn * inn / S > self.GATE:
      self.nrej[key][j] += 1
      self.stats['rejects'] += 1
      if self.nrej[key][j] < self.RESET_N:
        return 0
      self.var[key][j] = self.VAR0
      self.nhit[key][j] = 0.0
      self.stats['resets'] += 1
      v, S = self.VAR0, self.VAR0 + R
    self.nrej[key][j] = 0
    K = v / S
    self.y[key][j] += K * inn
    self.var[key][j] = (1 - K) * v
    if not self.upd[key][j]:
      self.nhit[key][j] += 1.0
      self.upd[key][j] = True
    if self.nhit[key][j] < self.confirm:
      self.var[key][j] = max(self.var[key][j], self.CLAMP)
    self.stats['updates'] += 1
    return 1

  def end_frame(self, vis_fn=None, dt=None):
    """after all inputs of the frame: confirmation countdown and miss ageing of the stations that nothing measured
    although the pod could have: inside its measuring range and (vis_fn given) the station's ground point is in
    the image band of at least one camera within the ground range limit.  The ageing is q_miss per research cycle: a rate,
    q_miss x dt / 0.1 s for a cycle of dt seconds (dt None = one research cycle)."""
    self._guard()
    if self.confirm <= 0 and self.q_miss <= 0:
      return
    rng = (self.XS >= self.x_meas[0]) & (self.XS <= self.x_meas[1])
    for k in self.keys:
      m = rng & ~self.upd[k] & (self.var[k] < self.VAR0)
      if vis_fn is not None:
        for j in np.nonzero(m)[0]:
          m[j] = vis_fn((float(self.XS[j]), float(self.y[k][j])))
      unc = m & (self.nhit[k] < self.confirm)
      self.nhit[k][unc] = np.maximum(0.0, self.nhit[k][unc] - 1.0)
      drop = unc & (self.nhit[k] <= 0.0)
      self.stats['dropped_tentative'] += int(drop.sum())
      self.var[k][drop] = self.VAR0
      self.y[k][drop] = self.nominal[k]
      con = m & ~unc
      self.var[k][con] = np.minimum(self.var[k][con] + self.q_miss * (1.0 if dt is None else dt / REF_CYCLE_S), self.VAR0)
      exp = con & (self.var[k] > self.FORGET)
      self.stats['expired'] += int(exp.sum())
      self.nhit[k][exp] = 0.0

  def get(self, key, x):
    return interp_state(self.y[key], self.var[key], x, xs=self.XS)

  def snapshot(self):
    """on the 4 m stations of LaneMapState (every sub-th station), the format the consumers read."""
    s = self.sub
    return dict(y={k: self.y[k][::s].astype(np.float32) for k in self.keys}, var={k: self.var[k][::s].astype(np.float32) for k in self.keys})

  def coarse(self):
    """read-only view on the 4 m stations with the attributes lane_heading_update reads (XS, y, var)."""
    from types import SimpleNamespace
    s = self.sub
    return SimpleNamespace(XS=LaneMapState.XS, y={k: self.y[k][::s] for k in self.keys}, var={k: self.var[k][::s] for k in self.keys})


# ======================================================================== B. image -> ground, candidates, association
def _resample(run, step=0.5, max_jump=8.0):
  """list of (x, y, r) -> list of (N, 3) arrays with nodes every `step` m; split where two nodes are > max_jump apart."""
  out = []
  A = np.asarray(run, float)
  if len(A) < 2:
    return out
  seg = np.linalg.norm(np.diff(A[:, :2], axis=0), axis=1)
  cuts = [0] + [i + 1 for i in np.nonzero(seg > max_jump)[0]] + [len(A)]
  for a, b in zip(cuts[:-1], cuts[1:], strict=False):
    P = A[a:b]
    if len(P) < 2:
      continue
    L = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(P[:, :2], axis=0), axis=1))]
    if L[-1] < step:
      continue
    t = np.linspace(0.0, L[-1], int(L[-1] / step) + 1)
    out.append(np.stack([np.interp(t, L, P[:, k]) for k in range(3)], 1))
  return out


def project_lines(pred_img, g, D_, ego_row, cfg):
  """one image's decoded pieces -> {kind: [(N, 3) x, y (ego frame at the frame end), ground range from the camera]}.
  pred_img: {'lane': [(pts (N, 2) source px, score)], 'edge': [...]}, g = the camera's CamGeom (plane + camera ->
  vehicle mapping at the image time), D_ = V(image time) -> V(frame end), ego_row: source rows from here down show the
  ego body (1e9: none)."""
  out = {'lane': [], 'edge': []}
  A, b = D_[:2, :2] @ g.M, D_[:2, :2] @ g.b + D_[:2, 2]
  u_max = g.W - 1.0
  for kind in out:
    for pts, score in pred_img[kind]:
      if score < cfg.min_score:
        continue
      run = []
      for u, v in np.asarray(pts, float):
        P = None
        if v >= cfg.band_top and v < ego_row and 0.0 <= u <= u_max:
          p, P = g.ground_px((u, v))
          if P is not None and math.hypot(p[0], p[1]) > cfg.r_max:
            P = None
        if P is None:
          out[kind] += _resample(run)
          run = []
          continue
        z = A @ P + b
        run.append((z[0], z[1], math.hypot(p[0], p[1])))
      out[kind] += _resample(run)
  return out


class DetFrame:
  """the frame's pieces of all cameras, as boundary candidates."""

  def __init__(self, cfg):
    self.cfg = cfg
    self.lines = {'lane': [], 'edge': []}          # (N, 3) x, y, sigma

  def add(self, kind, X):
    """X (N, 3): x, y, ground range from the camera."""
    sg = np.hypot(self.cfg.sig0, self.cfg.sig_r * X[:, 2])
    self.lines[kind].append(np.c_[X[:, :2], sg])

  def boundaries(self, kind, x0):
    """[(lateral position, sigma)] of the pieces running along the road at x0, sorted, merged within 0.8 m (merge_candidates)."""
    ys = []
    for X in self.lines[kind]:
      m = np.abs(X[:, 0] - x0) < 1.5
      if m.sum() >= 2:
        d = X[m][-1, :2] - X[m][0, :2]
        if abs(d[0]) >= abs(d[1]):
          ys.append((float(X[m, 1].mean()), float(X[m, 2].mean())))
    ys.sort()
    return merge_candidates(ys)


def merge_candidates(ys, dist=MERGE_M):
  """[(lateral position, sigma)] sorted -> one candidate per line.  Each side of the car is merged OUTWARD from it: a piece less than `dist` from
  the running candidate is averaged into it (half and half, so the outer pieces weigh most: what a left pod always did), with the smaller sigma.
  The two candidates nearest the car are joined the same way when they are that close across the centre line.  Nothing depends on which side is
  which, so a mirrored input gives the mirrored output (a right pod behaves like a left one)."""
  sides = []
  for side in ([e for e in ys if e[0] > 0], [e for e in ys if e[0] <= 0][::-1]):     # each from the car outward
    out = []
    for y, s in side:
      if out and abs(y - out[-1][0]) < dist:
        out[-1] = (0.5 * (out[-1][0] + y), min(out[-1][1], s))
      else:
        out.append((y, s))
    sides.append(out)
  left, right = sides
  if left and right and left[0][0] - right[0][0] < dist:
    (a, sa), (b, sb) = left.pop(0), right.pop(0)
    mid = 0.5 * (a + b)
    (left if mid > 0 else right).insert(0, (mid, min(sa, sb)))
  return right[::-1] + left


def lane_meas(DF, lm, st, cfg):
  """the frame's lane candidates -> {key: (xs, ys, sigmas)} for the lane state lm (keys L2 L1 R1 R2)."""
  out = {k: ([], [], []) for k in KEYS}
  for x in X_MEAS:
    c = DF.boundaries('lane', float(x))
    st['lane_cands'] += len(c)
    used = [False] * len(c)
    for sd, k1, k2 in ((1, 'L1', 'L2'), (-1, 'R1', 'R2')):
      idx = sorted([i for i, (y, _) in enumerate(c) if y * sd > 0], key=lambda i: abs(c[i][0]))
      y1, v1 = lm.get(k1, float(x))
      y2, v2 = lm.get(k2, float(x))
      kn1, kn2 = v1 < KNOWN, v2 < KNOWN
      m = {k1: None, k2: None}
      for k, kn, ys in ((k1, kn1, y1), (k2, kn2, y2)):
        if kn:
          cand = [(abs(c[i][0] - ys), i) for i in idx if not used[i] and abs(c[i][0] - ys) <= cfg.gate]
          if cand:
            m[k] = min(cand)[1]
            used[m[k]] = True
      if not kn1:
        lim = 4.0 if not kn2 else min(4.0, abs(y2) - 2.0)
        j = next((i for i in idx if not used[i] and abs(c[i][0]) < lim), None)
        if j is not None:
          m[k1] = j
          used[j] = True
      ref = abs(c[m[k1]][0]) if m[k1] is not None else (abs(y1) if kn1 else None)
      if not kn2 and ref is not None:
        j = next((i for i in idx if not used[i] and 2.8 <= abs(c[i][0]) - ref <= 4.5), None)
        if j is not None:
          m[k2] = j
          used[j] = True
      for k in (k1, k2):
        if m[k] is not None:
          out[k][0].append(float(x))
          out[k][1].append(c[m[k]][0])
          out[k][2].append(c[m[k]][1])
          st['lane_assoc'] += 1
    st['lane_unassoc'] += used.count(False)
  return {k: tuple(np.array(a) for a in v) for k, v in out.items() if v[0]}


def edge_meas(DF, em, lm, st, cfg):
  """the frame's road-edge candidates -> {key: (xs, ys, sigmas)} for the edge state em (EL, ER = nearest edge on each
  side).  A candidate nearer than a known first lane boundary (minus 0.3 m) is not taken as the road edge."""
  out = {k: ([], [], []) for k in EKEYS}
  for x in X_MEAS:
    c = DF.boundaries('edge', float(x))
    st['edge_cands'] += len(c)
    used = 0
    for k, k1 in (('EL', 'L1'), ('ER', 'R1')):
      sd = ESIDE[k]
      idx = sorted([i for i, (y, _) in enumerate(c) if y * sd > 0], key=lambda i: abs(c[i][0]))
      ye, ve = em.get(k, float(x))
      j = None
      if ve < KNOWN:
        cand = [(abs(c[i][0] - ye), i) for i in idx if abs(c[i][0] - ye) <= cfg.edge_gate]
        if cand:
          j = min(cand)[1]
      else:
        lo = cfg.edge_min
        if lm is not None:
          y1, v1 = lm.get(k1, float(x))
          if v1 < KNOWN:
            lo = max(lo, abs(y1) - 0.3)
        j = next((i for i in idx if lo <= abs(c[i][0]) <= cfg.edge_max), None)
      if j is not None:
        out[k][0].append(float(x))
        out[k][1].append(c[j][0])
        out[k][2].append(c[j][1])
        used += 1
    st['edge_assoc'] += used
    st['edge_unassoc'] += len(c) - used
  return {k: tuple(np.array(a) for a in v) for k, v in out.items() if v[0]}


# ======================================================================== C. the comma's lane report
def comma_consume(msg, cfg):
  """modelV2-like message -> {key: (x, y, sigma)} in the ego frame (x forward, y LEFT).  msg: dict(laneLines=[dict(x, y)],
  laneLineProbs, laneLineStds) with the 4 lines outer-left, inner-left, inner-right, outer-right in the model frame
  (x forward, y to the RIGHT).  The consumer only knows one std per line; it assumes sigma(x) = std + 0.5 % of x."""
  out = {}
  for key, ln, p, sd in zip(COMMA_ORDER, msg['laneLines'], msg['laneLineProbs'], msg['laneLineStds'], strict=False):
    if p <= cfg.comma_pmin:
      continue
    x, y = np.asarray(ln['x'], float), np.asarray(ln['y'], float)
    m = (x >= cfg.comma_xmin) & np.isfinite(y)
    if m.sum() < 2:
      continue
    out[key] = (x[m] + cfg.comma_cam_x, -y[m], sd + cfg.comma_p1 * x[m])
  return out


# ======================================================================== D. couplings
def lane_heading_update(tr, lm, stats, sig_deg=4.0, gate_deg=10.0, max_r=25.0, dt=None):
  """coupling 1: for every vehicle track with a rectangle state within max_r, the slope of the nearest known boundary
  (both neighbouring stations var < 0.3^2, within 6 m laterally) at the track's x is an (undirected) heading
  pseudo-measurement, gated at gate_deg.  lm: an object with XS, y, var on the 4 m stations (MapR.coarse())."""
  if dt is not None and dt <= 0:      # no time passed: no new information
    return
  Rm = math.radians(sig_deg) ** 2 * (1.0 if dt is None else REF_CYCLE_S / dt)     # information proportional to elapsed time
  XS = lm.XS
  for t_ in tr.tracks:
    r = getattr(t_, 'rect', None)
    if r is None or t_.cls not in (0, 1) or math.hypot(r.x[0], r.x[1]) > max_r:
      continue
    x = float(r.x[0])
    if not (XS[0] <= x < XS[-1]):
      continue
    j = min(int((x - XS[0]) // (XS[1] - XS[0])), len(XS) - 2)
    best = None
    for k in KEYS:
      v = lm.var[k]
      if v[j] >= KNOWN or v[j + 1] >= KNOWN:
        continue
      yb = float(np.interp(x, XS[j:j + 2], lm.y[k][j:j + 2]))
      d = abs(yb - float(r.x[1]))
      if d < 6.0 and (best is None or d < best[0]):
        best = (d, math.atan2(lm.y[k][j + 1] - lm.y[k][j], XS[j + 1] - XS[j]))
    if best is None:
      stats['lane_hd_none'] += 1
      continue
    d = (best[1] - r.x[2] + math.pi / 2) % math.pi - math.pi / 2
    if abs(d) > math.radians(gate_deg):
      stats['lane_gate_reject'] += 1
      continue
    Kg = r.P[:, 2] / (r.P[2, 2] + Rm)
    r.x = r.x + Kg * d
    r.P = r.P - np.outer(Kg, r.P[2, :])
    stats['lane_heading_updates'] += 1


def in_strip(poly, sd, st, x_lo=-5.6, x_hi=2.6):
  """does the footprint polygon reach into the strip (sampled along its outline)?  (joint_proto.in_strip)"""
  P = []
  for i in range(4):
    a, b = poly[i], poly[(i + 1) % 4]
    for t in (0.0, 0.25, 0.5, 0.75):
      P.append(a + (b - a) * t)
  P.append(poly.mean(0))
  xs = np.array([s[0] for s in st])
  yi = np.array([s[1] for s in st])
  yo = np.array([s[2] for s in st])
  for p in P:
    if not (x_lo <= p[0] <= x_hi):
      continue
    y = p[1] * sd
    if np.interp(p[0], xs, yi) < y < np.interp(p[0], xs, yo):
      return True
  return False


def lane_strip(snap, sd, xs=LaneMapState.XS):
  """the adjacent-lane strip from a lane-state snapshot: list of (x, inner |y|, outer |y|) or None (unknown)."""
  k1, k2 = ('L1', 'L2') if sd > 0 else ('R1', 'R2')
  idx = [int(np.argmin(np.abs(xs - x))) for x in ZONE_STATIONS]
  y1, v1 = snap['y'][k1][idx], snap['var'][k1][idx]
  if np.any(v1 >= KNOWN) or np.any(y1 * sd <= 0.3):
    return None
  y2, v2 = snap['y'][k2][idx], snap['var'][k2][idx]
  st = []
  for j, x in enumerate(ZONE_STATIONS):
    a = abs(float(y1[j]))
    w = abs(float(y2[j])) - a
    b = abs(float(y2[j])) if (v2[j] < KNOWN and 2.8 <= w <= 4.5) else a + W_NOM
    st.append((float(x), a, b))
  return st


def lane_zone(snap, outs, sd, zone_cfg):
  """coupling 4: decision 'adjacent lane not available' on side sd: any published track footprint reaches into the lane
  strip from the lane state; where the lane state is unknown, the fixed zone rectangle (flagged mode 'rect')."""
  st = lane_strip(snap, sd)
  polys = []
  unknown_place = False                  # F.1: a track whose position is not a number is no evidence that the lane is free
  for o in outs:
    s, _ = rect_state(o)
    unknown_place = unknown_place or not np.isfinite(np.asarray(s, float)[:5]).all()
    polys.append(rect_poly(s[:2], s[2], s[4], s[3]))
  if st is None:
    x0, x1, (y0, y1) = zone_cfg.bsz(sd)
    return dict(mode='rect', occ=unknown_place or any(overlap_axis_rect(p, x0, x1, y0, y1) for p in polys), strip=None)
  return dict(mode='lane', occ=unknown_place or any(in_strip(p, sd, st, *zone_cfg.bsz(sd)[:2]) for p in polys), strip=st)
