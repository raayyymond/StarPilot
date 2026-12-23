"""The tracker of record: the point tracker (tracker.Tracker) + a rectangle filter per vehicle track, rectangle-space
association, track-owned size class and line-segment state for two-wheelers.

Extracted from npu/bevtrack/rect_track.py (class RTracker: only its `predict` is used) and npu/bevtrack/rtracker2.py
(class RTracker2: `update`, `_dedup_new`, `_kp_d2`, `_cost`, `_v0`).  The module-global dicts R2.CFG / RT.RECT_CFG /
XO.CFG and the runtime mutation of the class-prior table became `RectTrackerConfig` and an instance table.

CFG['v0']    'old': rectangle speed prior 0.5 x ego speed x cos(heading); 'abs': 0.5 x ego speed x |cos(heading)|
CFG['assoc'] 'point': association of the point tracker; 'rect': for a vehicle track that has a rectangle state and a
             vehicle detection the plane distance term of the association cost is replaced by the fit of the
             detection's KEYPOINTS to the track's predicted rectangle (RF.residuals at the predicted state, whitened,
             with the prediction uncertainty in x, y, heading), see _cost.
"""
import math
from collections import defaultdict
from dataclasses import dataclass, field

import numpy as np

from . import rect_fit as RF
from .kalman import ACC_LIMITS
from .rect_kf import RectKF, RectKFConfig
from .tracker import COASTING, TENTATIVE, Tracker, box_iou


@dataclass
class RectTrackerConfig:
  """R2.CFG as run in the research record (RESEARCH_LOG M4 'Runs of record': `--v0 abs --assoc rect --no_slave
  --no_fallback --line2 --longveh`, run `lv`; joint_run.TRK_CFG; lane_sys_run uses the same TRK_CFG).
    v0 'abs'            E22 (the "oncoming" start of the speed model)
    assoc 'rect'        E23 (association in rectangle space), kp_gate 9.0, kp_w 1.0 and pre_m 4.0 / pre_rel 0.3 as coded
    slave False         `--no_slave` (the point filter is NOT overwritten from the rectangle inside 30 m), E28 / M4
    kp_fallback False   `--no_fallback`
    line2 True          E26 (line-segment state for riders and parked two-wheelers)
    longveh True, long_share 0.25, long_extent 5.8, long_n 1   E28 (track-owned size class), E33 (tighter rule NOT adopted)
    dedup_guard False   E23 (optional guard, off)"""
  v0: str = 'abs'
  assoc: str = 'rect'
  kp_gate: float = 9.0
  kp_w: float = 1.0
  line2: bool = True
  pre_m: float = 4.0
  pre_rel: float = 0.3
  slave: bool = False
  kp_fallback: bool = False
  longveh: bool = True
  long_share: float = 0.25
  long_extent: float = 5.8
  long_n: int = 1
  dedup_guard: bool = False
  rect: RectKFConfig = field(default_factory=RectKFConfig)
  # ---- "standing" (rv_review_experiments/drift-debug/REPORT.md D, track-hold/REPORT.md rule 6): a vehicle track whose raw measured places move over
  # ground no faster than a standing car's do gets ground speed 0.  It changes the motion state only: the track, its existence and the zone test are
  # untouched.  Raw places of a standing car seem to move forward with us (the detector places cars short: v_apparent = (1 - k) x our speed), so the
  # limit is relative to our speed; a car it could wrongly hold is one we pass at more than (1 - st_ratio_in) x our speed less st_tol_in.
  standing: bool = True
  st_v_ego: float = 4.0         # m/s: entered only while we are at least this fast (below it, the measured velocity needs no help)
  st_window_s: float = 1.5      # entry: straight-line fit of the raw places of one camera over this long ...
  st_min_span_s: float = 0.6    # ... spanning at least this ...
  st_min_n: int = 8             # ... with at least this many places
  st_se_max: float = 0.7        # m/s: standard error of the fitted velocity above which nothing is concluded
  st_ratio_in: float = 0.25     # entry: -st_tol_in <= v_forward <= st_ratio_in x our speed + st_tol_in, |v_sideways| <= st_tol_in
  st_tol_in: float = 1.0        # m/s
  st_confirm_n: int = 3         # consecutive updates that pass before the track is standing
  st_exit_window_s: float = 0.8   # exit: the same fit over a shorter window (a car that starts moving is let go sooner)
  st_exit_min_n: int = 4
  st_tol_out: float = 1.5       # m/s: exit when v leaves what it was at entry (as a share of our speed) by more than this (hysteresis)
  st_lockout_s: float = 2.0     # after an exit the track is not standing again for this long


def rect_view(r):
  """the rectangle filter `r` as a point-filter-like estimate: (a (4,), A (4,4)) = (x, y, v cos psi, v sin psi) and its covariance.  The position block
  gets the 0.05 m model slack of the 'slave' option, the velocity block is the speed variance along the heading plus 0.25, and the heading variance
  times v^2 across it plus 0.25 (the same view the research code writes into the point filter when the rectangle is slaved)."""
  c, s = math.cos(r.x[2]), math.sin(r.x[2])
  a = np.array([r.x[0], r.x[1], r.x[6] * c, r.x[6] * s])
  A = np.zeros((4, 4))
  A[:2, :2] = r.P[:2, :2] + 0.05 ** 2 * np.eye(2)
  Rm = np.array([[c, -s], [s, c]])
  A[2:, 2:] = Rm @ np.diag([r.P[6, 6] + 0.25, r.x[6] ** 2 * r.P[2, 2] + 0.25]) @ Rm.T
  return a, A


TIE_COND_MAX = 1e12
ST_HIST_MAX = 48        # raw places a track remembers for the standing test (both cameras together; the native core's fixed array)


def stand_fit(places, t, window, min_n, min_span):
  """least-squares velocity of the places [(t, x, y)] of the last `window` seconds -> (vx, vy, se) or None (too few / too short)."""
  w = [p for p in places if t - p[0] <= window + 1e-6]
  if len(w) < min_n or w[-1][0] - w[0][0] < min_span - 1e-6:
    return None
  n = len(w)
  tm = sum(p[0] for p in w) / n
  xm = sum(p[1] for p in w) / n
  ym = sum(p[2] for p in w) / n
  stt = sum((p[0] - tm) * (p[0] - tm) for p in w)
  if not stt > 0:
    return None
  vx = sum((p[0] - tm) * (p[1] - xm) for p in w) / stt
  vy = sum((p[0] - tm) * (p[2] - ym) for p in w) / stt
  rx = sum((p[1] - xm - vx * (p[0] - tm)) ** 2 for p in w)
  ry = sum((p[2] - ym - vy * (p[0] - tm)) ** 2 for p in w)
  return vx, vy, math.sqrt(max(rx, ry) / (n - 2) / stt)


def set_standing(tr):
  """ground speed 0 in both filters of `tr`; positions, heading and size are not touched."""
  kf = tr.kf
  kf.x[2:4] = 0.0
  kf.P[2:4, :] = 0.0
  kf.P[:, 2:4] = 0.0
  kf.P[2, 2] = kf.P[3, 3] = 0.25
  r = getattr(tr, 'rect', None)
  if r is not None:
    r.x[6] = 0.0
    r.P[6, :] = 0.0
    r.P[:, 6] = 0.0
    r.P[6, 6] = 0.25


def let_go(tr, vx, vy):
  """a track that stops being "standing" starts from the fitted velocity, not from zero with the small variance of a standing one."""
  kf = tr.kf
  kf.x[2], kf.x[3] = vx, vy
  kf.P[2, 2] = kf.P[3, 3] = 4.0
  r = getattr(tr, 'rect', None)
  if r is not None:
    r.x[6] = vx * math.cos(r.x[2]) + vy * math.sin(r.x[2])
    r.P[6, 6] = 4.0


def _inv_tie(M):
  """np.linalg.inv, refused (LinAlgError) also when M is singular to working precision: condition number (infinity norm) above TIE_COND_MAX.  An
  exactly singular input does not reliably raise in inv: the rounding of the elimination differs by platform (on the comma, aarch64 OpenBLAS, a
  duplicated row left a pivot of ~1e-17 and an "inverse" of ~1e17).  Same rule as the native core (rect_tracker.cpp inv_tie)."""
  Mi = np.linalg.inv(M)
  c = np.abs(M).sum(axis=1).max() * np.abs(Mi).sum(axis=1).max()
  if not (np.isfinite(c) and c <= TIE_COND_MAX):
    raise np.linalg.LinAlgError("ill-conditioned")
  return Mi


def tie_fuse(pt_x, pt_P, r):
  """K2 (docs/POD_TRACKER_LATENCY_ONE_STATE.md 7): covariance-intersection fusion of the point filter's (x, y, vx, vy) with its 4x4 covariance and the
  rectangle's view of itself (`rect_view`).  Weight of the point view w = tr(B_pos) / (tr(A_pos) + tr(B_pos)) (A: point, B: rectangle; the more certain
  position gets the larger weight; 0.5 when both traces vanish); P = (w A^-1 + (1 - w) B^-1)^-1, x = P (w A^-1 a + (1 - w) B^-1 b).
  -> (x (4,), P (4,4)) or None when a matrix is singular or the result is not finite (nothing is changed then)."""
  a, A = np.asarray(pt_x, float)[:4].copy(), np.asarray(pt_P, float)[:4, :4].copy()
  b, B = rect_view(r)
  ta, tb = A[0, 0] + A[1, 1], B[0, 0] + B[1, 1]
  w = tb / (ta + tb) if ta + tb > 0 else 0.5
  try:
    Ai, Bi = _inv_tie(A), _inv_tie(B)
    Pc = _inv_tie(w * Ai + (1.0 - w) * Bi)
  except np.linalg.LinAlgError:
    return None
  xc = Pc @ (w * Ai @ a + (1.0 - w) * Bi @ b)
  if not (np.all(np.isfinite(xc)) and np.all(np.isfinite(Pc))):
    return None
  return xc, Pc


class RectTracker(Tracker):
  """track/tracker.py + a RectKF per vehicle track fed by the detection the tracker associated."""
  geom = None

  def __init__(self, params=None, cfg=None, fov_fn=None):
    super().__init__(params, fov_fn)
    self.cfg = cfg or RectTrackerConfig()
    self.prior = RF.prior_table(self.cfg.line2)
    self.stats = defaultdict(float)
    self._camd = None

  def predict(self, t, ego):
    if self.t is not None and ego.dt > 0:
      c_, s_ = math.cos(ego.dpsi), math.sin(ego.dpsi)
      for tr in self.tracks:
        if getattr(tr, 'standing', False):
          set_standing(tr)
        hist = getattr(tr, 'st_hist', None)
        if hist:       # the remembered places stay where they are on the road
          tr.st_hist = [(h[0], h[1], c_ * (h[2] - ego.dx) + s_ * (h[3] - ego.dy), -s_ * (h[2] - ego.dx) + c_ * (h[3] - ego.dy)) for h in hist]
        r = getattr(tr, 'rect', None)
        if r is not None:
          r.predict(ego.dt, np.array([ego.dx, ego.dy]), ego.dpsi)
    super().predict(t, ego)

  def end_frame(self, dt_frame, t_frame_start, bin=None):
    super().end_frame(dt_frame, t_frame_start, bin)
    for tr in self.tracks:
      if tr.state != COASTING:
        tr.tied = False
      elif not getattr(tr, 'tied', False):
        r = getattr(tr, 'rect', None)
        if r is not None:
          self._tie(tr, r)
          tr.tied = True

  def _tie(self, tr, r):
    """K2: at the first cycle in which a track with a rectangle is not detected, position and velocity of BOTH filters are set to their fused value
    (`tie_fuse`) and they coast as one; the next detection updates each in its own way.  The rectangle gets (x, y) and the speed s = u . v_fused
    along its heading u, with the fused position block and the speed variance u^T P_vv u (floor 1e-4); the point filter gets (x, y) and the velocity
    s u (NOT v_fused: the rectangle can only move along its heading, the component across it would pull the two apart again), with the fused 4x4
    block.  Covariances between (x, y, speed) and the heading / size / height of the rectangle, and between the point's (x, y, vx, vy) and its plane
    bias term, are set to zero.  Heading, size and height of the rectangle and the bias of the point are not touched."""
    kf = tr.kf
    f = tie_fuse(kf.x, kf.P, r)
    if f is None:
      return
    xc, Pc = f
    u = np.array([math.cos(r.x[2]), math.sin(r.x[2])])
    v = float(u @ xc[2:4])
    r.x[0], r.x[1], r.x[6] = xc[0], xc[1], v
    for i in (0, 1, 6):
      r.P[i, :] = 0.0
      r.P[:, i] = 0.0
    r.P[:2, :2] = Pc[:2, :2]
    r.P[6, 6] = max(float(u @ Pc[2:, 2:] @ u), 1e-4)
    kf.x[:2] = xc[:2]
    kf.x[2:4] = v * u
    kf.P[:4, :] = 0.0
    kf.P[:, :4] = 0.0
    kf.P[:4, :4] = Pc
    self.stats['rect_tie'] += 1

  def _stand(self, tr, m, cam):
    """one new raw place of the vehicle track `tr`: enter / leave "standing" (RectTrackerConfig)."""
    C = self.cfg
    t = self.t
    hist = getattr(tr, 'st_hist', [])
    hist = [h for h in hist if t - h[0] <= C.st_window_s + 1e-6]
    hist.append((t, cam, float(m['zv'][0]), float(m['zv'][1])))
    tr.st_hist = hist[-ST_HIST_MAX:]
    places = [(h[0], h[2], h[3]) for h in tr.st_hist if h[1] == cam]
    ve = float(self.ego_v[0])
    if getattr(tr, 'standing', False):
      f = stand_fit(places, t, C.st_exit_window_s, C.st_exit_min_n, 0.5 * C.st_min_span_s)
      if f is not None and f[2] <= C.st_se_max + C.st_tol_out:
        vx, vy, _ = f
        base = tr.st_ratio * max(ve, 0.0)
        if vx > base + C.st_tol_out or vx < -C.st_tol_out or abs(vy) > C.st_tol_out:
          tr.standing = False
          tr.st_passes = 0
          tr.st_locked = t + C.st_lockout_s
          let_go(tr, vx, vy)
          self.stats['stand_exit'] += 1
      return
    f = stand_fit(places, t, C.st_window_s, C.st_min_n, C.st_min_span_s)
    ok = False
    if f is not None and ve >= C.st_v_ego and t >= getattr(tr, 'st_locked', -math.inf):
      vx, vy, se = f
      ok = se <= C.st_se_max and -C.st_tol_in <= vx <= C.st_ratio_in * ve + C.st_tol_in and abs(vy) <= C.st_tol_in
    tr.st_passes = getattr(tr, 'st_passes', 0) + 1 if ok else 0
    if tr.st_passes >= C.st_confirm_n:
      tr.standing = True
      tr.st_ratio = min(max(f[0] / ve, 0.0), C.st_ratio_in)
      self.stats['stand_enter'] += 1

  def _merge(self, cam=None):
    n = len(self.tracks)
    super()._merge(cam)
    if len(self.tracks) != n:
      self.stats['merged'] += n - len(self.tracks)

  def _v0(self, psi):
    e = float(self.ego_v[0])
    return 0.5 * e * (abs(math.cos(psi)) if self.cfg.v0 == 'abs' else math.cos(psi))

  def _new_rect(self, s6, P6, v0):
    return RectKF(s6, P6, v0, self.cfg.rect, self.prior)

  def update(self, meas, cam):
    C = self.cfg
    sig_scale = C.rect.sig_scale
    g = self.geom
    camd = RF.cam_setup(g.K, g.n, g.h, g.M, g.b, g.W, g.H)
    self._camd = camd
    if C.assoc == 'rect':
      for m in meas:
        if m['cls'] in (0, 1) and 'cons' not in m:
          m['cons'] = RF.prep(m['kpts'], camd, m['box'], sig_scale=sig_scale)
    Tracker.update(self, meas, cam)
    if C.assoc == 'rect':
      self._dedup_new(meas, cam)
    for tr in self.tracks:
      b = tr.boxes.get(cam)
      if b is None or b[0] != self.t or tr.t_update != self.t:
        continue
      m = next((m for m in meas if list(m['box']) == b[1]), None)
      if m is None or m['cls'] not in ((0, 1, 2, 4) if C.line2 else (0, 1)):
        continue
      if C.standing and m['cls'] in (0, 1) and tr.cls in (0, 1):
        self._stand(tr, m, cam)
      r = getattr(tr, 'rect', None)
      if m['cls'] in (2, 4):
        # riders / parked two-wheelers: a LINE SEGMENT (front wheel contact kp0 = kp1, rear kp2 = kp3, centre
        # kp4) = the rectangle model with a narrow fixed width; heading from the front -> rear axis
        if r is None:
          kp = m['kpts']
          fr = next((kp[j] for j in (0, 1) if kp[j][2] >= 0.3), None)
          re = next((kp[j] for j in (2, 3) if kp[j][2] >= 0.3), None)
          if fr is None or re is None:
            continue
          pf, _ = RF.pix_to_plane(camd, fr[:2])
          pr, _ = RF.pix_to_plane(camd, re[:2])
          if pf is None or pr is None or float(np.hypot(*(pf - pr))) < 0.3:
            continue
          init = (0.5 * (pf[0] + pr[0]), 0.5 * (pf[1] + pr[1]), math.atan2(pf[1] - pr[1], pf[0] - pr[0]))
          f = RF.fit(kp, m['cls'], camd, m['box'], init=init, fixed_size=False, free_dh=False, sig_scale=sig_scale, prior=self.prior)
          if f is not None:
            try:
              P6 = np.linalg.inv(f['info'])
            except np.linalg.LinAlgError:
              continue
            if np.all(np.isfinite(P6)) and RF.cov_ok(P6, f['s']):      # else keep the point state, retry next detection
              tr.rect = self._new_rect(f['s'], P6, 0.0)
              self.stats['line_init'] += 1
          continue
      if r is not None and C.assoc == 'rect':
        kd = self._kp_d2(tr, m)
        if kd is not None:
          self.stats['matched_kd_lt1' if kd < 1 else ('matched_kd_1_3' if kd < 3 else ('matched_kd_3_9' if kd < 9 else 'matched_kd_ge9'))] += 1
          if kd > 2 * C.kp_gate and C.kp_fallback:
            tr.rect = r = None          # matched through the point fallback: start the rectangle again
            self.stats['rect_reinit_kd'] += 1
      slave = C.assoc == 'rect' and C.slave
      cls_sz = tr.cls if (slave and tr.cls in (0, 1)) else m['cls']      # size prior of the TRACK's class, not of one detection
      if C.longveh and m['cls'] in (0, 1):
        # TRACK-OWNED size class (milestone 4): a track becomes "long" for good when (a) its 'large vehicle'
        # votes reach LONG_SHARE of its vehicle votes, or (b) one view shows the body running farther along
        # the track's heading than a car is long.  Long tracks use the large-vehicle size prior (mean 6.9 m,
        # sigma 2.5 m: the length can grow to what the views show); the others the car prior.  The class of a
        # single detection no longer sets the size.
        vl, vc = tr.cls_votes.get(1, 0.0), tr.cls_votes.get(0, 0.0)
        lng = getattr(tr, 'long', False)
        if not lng and vl >= C.long_share * (vl + vc) and vl >= 0.45:
          lng = True
          self.stats['long_by_votes'] += 1
        if not lng and r is not None:
          cons = m.get('cons') or RF.prep(m['kpts'], camd, m['box'], sig_scale=sig_scale)
          f_ = np.array([math.cos(r.x[2]), math.sin(r.x[2])])
          s_ = [float((c_[2] - r.x[:2]) @ f_) for c_ in cons]
          if len(s_) >= 2 and max(s_) - min(s_) > C.long_extent:
            tr.long_ext_n = getattr(tr, 'long_ext_n', 0) + 1
            if tr.long_ext_n >= C.long_n:       # milestone 5: needs this many views
              lng = True
              self.stats['long_by_extent'] += 1
        if lng and not getattr(tr, 'long', False):
          tr.long = True
          if r is not None:           # re-open the size so the length can move to what is seen
            r.P[3, 3] = max(r.P[3, 3], 2.5 ** 2)
            r.P[4, 4] = max(r.P[4, 4], 0.25 ** 2)
        cls_sz = 1 if (getattr(tr, 'long', False) or tr.cls == 1) else 0
      if r is not None:
        r.update(m['kpts'], cls_sz, camd, m['box'])
        rg_ = float(np.hypot(*tr.kf.x[:2]))
        d = float(np.hypot(*(r.x[:2] - tr.kf.x[:2])))
        bad = not np.all(np.isfinite(r.x)) or abs(r.x[6]) > 70.0
        if not (slave and rg_ < 30.0):
          bad = bad or d > max(2.0, 0.15 * rg_)
        if bad:
          tr.rect = r = None
          self.stats['rect_reinit'] += 1
          self.stats['rect_reinit_lt15m' if rg_ < 15 else ('rect_reinit_15_30m' if rg_ < 30 else 'rect_reinit_ge30m')] += 1
      if r is not None:
        rg_ = float(np.hypot(*tr.kf.x[:2]))
        self.stats['rect_update_lt15m' if rg_ < 15 else ('rect_update_15_30m' if rg_ < 30 else 'rect_update_ge30m')] += 1
        if slave and rg_ < 30.0:
          # The rectangle IS the state inside 30 m: the point filter is overwritten from it (off in the record:
          # `--no_slave`).
          kf = tr.kf
          c_, s_ = math.cos(r.x[2]), math.sin(r.x[2])
          kf.x[0], kf.x[1] = r.x[0], r.x[1]
          kf.P[:2, :] = 0.0
          kf.P[:, :2] = 0.0
          kf.P[:2, :2] = r.P[:2, :2] + 0.05 ** 2 * np.eye(2)
          kf.x[2], kf.x[3] = r.x[6] * c_, r.x[6] * s_
          Rm = np.array([[c_, -s_], [s_, c_]])
          kf.P[2:4, :] = 0.0
          kf.P[:, 2:4] = 0.0
          kf.P[2:4, 2:4] = Rm @ np.diag([r.P[6, 6] + 0.25, r.x[6] ** 2 * r.P[2, 2] + 0.25]) @ Rm.T
          self.stats['slaved'] += 1
      if r is None:
        f = RF.fit(m['kpts'], cls_sz, camd, m['box'], fixed_size=False, free_dh=False, sig_scale=sig_scale, prior=self.prior)
        if f is not None:
          try:
            P6 = np.linalg.inv(f['info'])
          except np.linalg.LinAlgError:
            continue
          if np.all(np.isfinite(P6)) and RF.cov_ok(P6, f['s']):      # else keep the point state, retry next detection
            tr.rect = self._new_rect(f['s'], P6, self._v0(f['s'][2]))
            self.stats['rect_init'] += 1
    for tr in self.tracks:
      if getattr(tr, 'standing', False):
        set_standing(tr)

  # ---------------------------------------------------------------- rectangle-space association
  def _dedup_new(self, meas, cam):
    """A track just started from this image whose keypoints fit the rectangle of a track that ANOTHER camera
    updated within the last 0.35 s is a second view of that car (typically a car beside the pod, cut by both
    images): no new track; the second view updates the existing rectangle instead."""
    C = self.cfg
    drop = []
    for nt in self.tracks:
      if not (nt.state == TENTATIVE and nt.t_first == self.t and nt.n_meas == 1 and nt.kf.src == cam):
        continue
      b = nt.boxes.get(cam)
      m = next((m for m in meas if b is not None and list(m['box']) == b[1]), None)
      if m is None or m['cls'] not in (0, 1):
        continue
      rng = float(np.hypot(*m['zv']))
      best = None
      for tr in self.tracks:
        r = getattr(tr, 'rect', None)
        if tr is nt or r is None or self.t - tr.t_update > 0.35:
          continue
        bb = tr.boxes.get(cam)
        if bb is not None and bb[0] == self.t:
          continue                      # updated by this very image: a different object
        if float(np.hypot(*(m['zv'] - r.x[:2]))) > max(C.pre_m, C.pre_rel * rng):
          continue
        # OPTIONAL guard (off by default, E23): the detection's own plane point must lie on the track's rectangle
        # (inflated by 1 m) and the detection must have at least one corner inside the image
        c_, s_ = math.cos(r.x[2]), math.sin(r.x[2])
        dz = m['zv'] - r.x[:2]
        if C.dedup_guard and (abs(c_ * dz[0] + s_ * dz[1]) > r.x[3] / 2 + 1.0 or abs(-s_ * dz[0] + c_ * dz[1]) > r.x[4] / 2 + 1.0):
          continue
        if C.dedup_guard and not any(t_ == 'corner' for t_, *_ in m.get('cons', [])):
          continue
        kd = self._kp_d2(tr, m)
        if kd is not None and kd < C.kp_gate and (best is None or kd < best[0]):
          best = (kd, tr)
      if best is not None:
        best[1].rect.update(m['kpts'], m['cls'], self._camd, m['box'])
        best[1].t_merged = self.t
        drop.append(nt)
        self.stats['dup_new_merged'] += 1
    if drop:
      self.tracks = [t_ for t_ in self.tracks if all(t_ is not d for d in drop)]

  def _kp_d2(self, tr, m):
    """normalised squared distance of the detection's keypoints to the track's predicted rectangle (None: n/a)."""
    r = getattr(tr, 'rect', None)
    cons = m.get('cons')
    if r is None or not cons:
      return None
    camd = self._camd
    x6 = r.x[:6].copy()
    x6[5] = 0.0

    def res(x):
      return RF.residuals(x, cons, camd['b'], camd['h'], None)
    r0 = res(x6)
    n = len(r0)
    if n < 2:
      return None
    J = np.empty((n, 3))
    for k in range(3):
      dx = np.zeros(6)
      dx[k] = 1e-3
      J[:, k] = (res(x6 + dx) - r0) / 1e-3
    P3 = r.P[:3, :3]
    S = np.eye(n) + J @ P3 @ J.T
    try:
      d2 = float(r0 @ np.linalg.solve(S, r0))
    except np.linalg.LinAlgError:
      return None
    return d2 / n

  def _cost(self, tr, m, gate):
    C = self.cfg
    if C.assoc != 'rect' or m['cls'] not in (0, 1):
      return Tracker._cost(self, tr, m, gate)
    kd = self._kp_d2(tr, m)
    if kd is None:
      return Tracker._cost(self, tr, m, gate)
    kf = tr.kf
    # cheap pre-gate on the plane (wide): the rectangle centre against the detection's plane point
    y = m['zv'] - tr.rect.x[:2]
    rng = float(np.hypot(*m['zv']))
    if float(np.hypot(*y)) > max(C.pre_m, C.pre_rel * rng):
      self.stats['pregate_reject'] += 1
      return None
    iou = 0.0
    b = tr.boxes.get(m['cam'])
    if b is not None and self.t - b[0] < 0.5:
      pb = b[1] if b[2] is None else [b[1][k] + b[2][k] * (self.t - b[0]) for k in range(4)]
      iou = box_iou(pb, m['box'])
    kp_gate = C.kp_gate * (1.5 if tr.state == COASTING else 1.0)
    if kd > kp_gate and not (iou >= self.P.IOU_RESCUE and kd < 2 * kp_gate):
      self.stats['kp_reject'] += 1
      if not C.kp_fallback:
        return None
      # the keypoints do not fit the track's rectangle.  Do not lose the track over it: fall back to the
      # existing point gate, at a cost that only wins when no rectangle-consistent pair exists; the
      # rectangle is then re-started from this detection (update()).
      base = Tracker._cost(self, tr, m, gate)
      if base is None:
        return None
      self.stats['kp_fallback'] += 1
      return base + 20.0
    lim = ACC_LIMITS.get(tr.cls, (4.0, 3.0))[0]
    if tr.state != TENTATIVE and kf.implied_accel(m['zv'], m['Rtot'], np.zeros(2), self.t - tr.t_update) > 3.0 * self.P.ACC_GATE * lim:
      self.stats['acc_reject'] += 1
      return None
    sv = math.sqrt(kf.P[2, 2] + kf.P[3, 3])
    iou_w = self.P.IOU_W * (1.0 + min(2.0, sv / 2.0))
    self.stats['kp_cost_used'] += 1
    return C.kp_w * kd + iou_w * (1.0 - iou) - (2.0 if tr.state != TENTATIVE else 0.0)
