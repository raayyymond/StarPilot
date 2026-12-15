"""Pod height from driving (design POD_CALIBRATION_DESIGN.md section 16, revision 4.11, package HF1): the estimator's STRETCH solver, the
accumulable per-stretch normal equations, and the first observable, H (standing objects against the car's own motion).

Not wired into facade.py / podcalibd.py / podtrackd.py (HF2-HF4).  Pure Python + numpy, deterministic, no global state, never raises on bad
input.  Accumulation rules 1-3 of 16.5 (10 % cap, hold-back, information cap), persistence, publication, slew are HF4: this module only
EMITS per-stretch normal equations (`StretchEq`, serialisable) and sums them with the priors (`accumulate`).

Record (HRecords, columnar): per detection associated to a vehicle track: time, pod, camera (0 front role, 1 rear role), track id, the RAY of
the footprint point in the pod frame P (lens as measured; mounting rotation and height NOT applied), the car's speed (wheel speed x the
learned speed scale, supplied by the caller) and yaw rate.  The estimator re-projects the rays with its own candidate state.

One estimator = one pod (the pods share only the speed scale; HF4 combines).  Frames: the pod's left-equivalent car frame L (x forward,
y OUTWARD, z up; L = V for the left pod, V mirrored in y for the right pod with the yaw rate mirrored).  `PodGeom.R_pub` takes P to L.
  corrected ray  w = Rz(yaw) Ry(pitch) Rx(roll) R_pub [Rrear(rot) if rear camera] lens_correct_cam(ray);   ground offset X = w_xy h / (-w_z)
A standing point obeys p_{k+1} = Rot(-w dt)(p_k - (v (1 + sv) dt, 0)).  Per track two numbers by exact re-projection: the ratio s of the
re-projected displacement to that of a standing point (1 at the right state) and the sideways drift g per unit of standing displacement (0).

States: sv (speed scale, prior from outside), h, roll, pitch, yaw (priors = published rpyStd), the lens as angle-space parameters per
camera (scale and cubic term: theta -> theta (1 + lam0 + lam1 theta^2), angle from the camera axis; rear camera rotated against the front
by a rotation vector) with the record's covariance as prior; per stretch the own speed q of the set (eliminated; s_i = 1 - q / v_i).

Rules implemented: H uses |fore-aft| <= 10 m only (16.2); a stretch = 60 s of driving above 3 m/s and 40 tracks (16.5); tracks whose ray
moved while the car stood are removed (16.4); robust own-speed line per stretch from several starts (16.4); a stretch whose 1/v does not
spread (10-90 % under 0.03 s/m) or with fewer than 15 fitting tracks is not stored; data groups only for disagreement (check_disagreement).

OPEN (section 16 silent; listed, not decided; every number marked [P] below is mine):
  * noise of the drift g per track (not given); validity of the ACCUMULATED estimate (4.11 gives no gate any more: `HConfig.valid_*`);
  * the honesty factor 1.6 and load 0.02 m are HF4's; `published_sigma` is the formula of 16.5 only for the replay;
  * the record's "rotation and height in force" columns are HF2's.
"""
import math
import time
from dataclasses import dataclass, field, replace

import numpy as np

from . import rot

# ---- design constants (16.1-16.5)
H_NOMINAL_M = 0.90
H_NOISE = 0.047                  # robust sd of the per-track ratio (measured, 4.10 / 4.11 working)
G_NOISE = 0.05                   # [P] drift g per track: the design gives no figure
DROP_SIGMA = 2.5
GN_ITERATIONS = 3
TRACK_MIN_OBS = 8
TRACK_MIN_TRAVEL_M = 4.0
TRACK_MIN_SPEED = 3.0
H_MAX_FOREAFT_M = 10.0           # 16.2: H uses detections within 10 m fore-aft of the pod only
WINDOW_L = (0.3, 8.0)            # outward from the pod, m
STRETCH_DRIVE_S = 60.0           # [P] 60 s of driving above 3 m/s ...
STRETCH_MIN_TRACKS = 40          # [P] ... and 40 tracks, whichever is later
STRETCH_MIN_FIT = 15             # tracks that fit, else the stretch is not stored
STRETCH_MIN_SPREAD = 0.03        # [P] 10-90 % of 1 / v, s/m
STOP_SPEED = 0.3                 # m/s: "the car stands"
STOP_MOVE_M = 0.5                # [P] a ray that moves more than this while the car stands: a mover
SUSPECT_RANGE_M = (0.50, 1.30)
DISAGREE_SIGMA = 3.0
GAP_SPLIT_S = 1.0
LINE_STARTS = (0.0, 0.5, 1.0, 1.5)     # own speeds the robust line starts from (q411.py)
LINE_WINDOW = 0.12
MODE_KERNEL = 0.06
CONVERGE_SIGMA = 0.5             # [P] hdbg: stored only if the stretch's own equations + priors move h by under 0.5 of its sigma
Q_MAX = 3.0                      # [P] hdbg: own speed of the set above 3 m/s is no creeping queue: not stored


# ------------------------------------------------------------------ lens, geometry, configuration
def default_lens_axes():
  """camera axes in the pod frame (columns right, down, forward): front camera yaw 45, rear yaw 135, both 30 deg down"""
  out = []
  for yaw in (45.0, 135.0):
    y, pd = math.radians(yaw), math.radians(30.0)
    f = np.array([math.cos(pd) * math.cos(y), math.cos(pd) * math.sin(y), -math.sin(pd)])
    right = np.cross(f, [0, 0, 1.0])
    right /= np.linalg.norm(right)
    out.append(np.stack([right, np.cross(f, right), f], 1))
  return tuple(out)


THETA_REF = math.radians(50.0)
LENS_NAMES = ("lamF0", "lamF1", "lamR0", "lamR1", "rotR_x", "rotR_y", "rotR_z")


def lens_prior_cov(angle_deg):
  """7x7 prior covariance of (front scale, front cubic, rear scale, rear cubic, rear-camera rotation vector) for a ray-angle sigma of
  `angle_deg` at 50 deg off axis (scale and cubic term each explain that sigma alone: a/theta, a/theta^3; rotation vector a).  0.05 = the
  factory requirement, 0.3 = no record [P]."""
  a = math.radians(angle_deg)
  s = [a / THETA_REF, a / THETA_REF ** 3] * 2 + [a] * 3
  return np.diag(np.square(s))


@dataclass(frozen=True, eq=False)
class CameraLens:
  """per camera: angle-space correction theta -> theta (1 + lam0 + lam1 theta^2), theta from the camera axis (A: columns right, down, forward)"""
  A: np.ndarray

  def _map(self, v, fn):
    c = v @ self.A
    n = np.hypot(c[:, 0], c[:, 1])
    th = np.arctan2(n, c[:, 2])
    th2 = fn(th)
    k = np.where(n > 1e-9, np.sin(th2) / np.maximum(n, 1e-9), 0.0)
    return np.stack([c[:, 0] * k, c[:, 1] * k, np.cos(th2)], 1) @ self.A.T

  def correct(self, v, l0, l1):
    return self._map(v, lambda th: th * (1.0 + l0 + l1 * th * th))

  def distort(self, v, l0, l1):
    """inverse of correct: the measured ray of a true ray (simulations, replay)"""
    def inv(tt):
      th = tt.copy()
      for _ in range(10):
        th = th - (th * (1.0 + l0 + l1 * th * th) - tt) / (1.0 + l0 + 3.0 * l1 * th * th)
      return th
    return self._map(v, inv)


@dataclass(frozen=True, eq=False)
class PodGeom:
  side: int = 1                                   # +1 left pod, -1 right pod (car yaw rate mirrored into L)
  xy: tuple = (1.15, 1.0)                         # pod point in L (forward, OUTWARD), m
  R_pub: np.ndarray = field(default_factory=lambda: np.eye(3))
  h0: float = H_NOMINAL_M
  h_std: float = 0.10
  rpy_std: tuple = (math.radians(1.25), math.radians(0.7), math.radians(1.3))   # published rpyStd: roll, pitch, yaw
  lens_cov: np.ndarray = field(default_factory=lambda: lens_prior_cov(0.05))
  axes: tuple = field(default_factory=default_lens_axes)


@dataclass(frozen=True, eq=False)
class HConfig:
  pod: PodGeom = field(default_factory=PodGeom)
  pod_index: int = 0                              # which pod's records this estimator takes
  speed_std: float = 0.025                        # prior sigma of the speed scale (2.5 % raw wheel speed until the GNSS factor is learned, 16.3)
  rule: str = "line"                              # "line" (4.11: own-speed line per stretch) or "mode" (4.10 densest ratio; comparison only)
  extra_states: tuple = ()                        # later packages: ((name, mean, std), ...)
  q_std: float = 0.0                              # hdbg: prior sigma of the stretch's own speed q, m/s (0 = free, HF1); see hdbg findings
  valid_max_sigma_m: float = 0.10                 # OPEN: 4.11 states no validity gate for the accumulated estimate; placeholder = better than the prior


@dataclass(eq=False)
class HRecords:
  t: np.ndarray
  pod: np.ndarray
  cam: np.ndarray
  track: np.ndarray
  ray: np.ndarray            # (N, 3) unit rays in the pod frame, z up (rays at the ground have z < 0)
  speed: np.ndarray
  yaw: np.ndarray            # yaw rate in V (positive = left turn)

  def __post_init__(self):
    self.t = np.asarray(self.t, float)
    self.pod = np.asarray(self.pod, int)
    self.cam = np.asarray(self.cam, int)
    self.track = np.asarray(self.track, np.int64)
    self.ray = np.asarray(self.ray, float).reshape(-1, 3)
    self.speed = np.asarray(self.speed, float)
    self.yaw = np.asarray(self.yaw, float)
    n = len(self.t)
    if not (len(self.pod) == len(self.cam) == len(self.track) == len(self.speed) == len(self.yaw) == len(self.ray) == n):
      raise ValueError("HRecords: column lengths differ")

  def __len__(self):
    return len(self.t)

  def take(self, m):
    return HRecords(self.t[m], self.pod[m], self.cam[m], self.track[m], self.ray[m], self.speed[m], self.yaw[m])


# ------------------------------------------------------------------ results
@dataclass(frozen=True)
class StretchEq:
  """one stretch's data as a Gaussian likelihood in information form over the states: chi2(x) ~ x' Lam x - 2 eta' x (the own speed q is
  eliminated).  Sums (accumulate) across stretches and drives; serialisable for the mount record (HF4)."""
  names: tuple
  lam: np.ndarray
  eta: np.ndarray
  x_k: np.ndarray               # the stretch's own estimate (linearisation point)
  height: float                 # the stretch alone (prior included)
  height_sigma: float
  q: float
  q_sigma: float
  n_eligible: int
  n_fit: int
  accepted_share: float
  spread: float                 # 10-90 % of 1 / v, s/m
  t0: float
  t1: float
  stored: bool
  reason: str

  def to_dict(self):
    d = dict(self.__dict__)
    for k in ("lam", "eta", "x_k"):
      d[k] = np.asarray(d[k]).tolist()
    d["names"] = list(self.names)
    return d

  @staticmethod
  def from_dict(d):
    d = dict(d)
    d["names"] = tuple(d["names"])
    for k in ("lam", "eta", "x_k"):
      d[k] = np.asarray(d[k], float)
    return StretchEq(**d)


@dataclass(frozen=True)
class HeightResult:
  height: float                 # the estimate (the prior mean while no stretch is stored)
  sigma_stat: float             # statistical sigma: the speed scale held at its prior mean (16.5: the formula adds 0.9 sigma_sv itself)
  sigma_total: float            # everything free, the speed-scale prior included
  sigma_sv_part: float          # 0.9 m x the speed-scale prior sigma
  valid: bool
  reason: str
  suspect: bool                 # estimate with its 2 sigma outside 0.50-1.30 m
  n_stretches: int              # stored
  n_not_stored: int
  n_tracks: int                 # fitting tracks in the stored stretches
  accepted_share: float         # mean over the stored stretches: share of the eligible tracks the line fit holds
  names: tuple
  x: np.ndarray
  cov: np.ndarray
  stretches: tuple
  solve_ms: float = 0.0
  disagree: tuple = ()


def published_sigma(sigma_stat, sv_sigma, honesty=1.6, load=0.02, h=H_NOMINAL_M):
  """16.5: sqrt((honesty x statistical sigma)^2 + (0.9 x speed-scale sigma)^2 + load^2).  HF4 owns publication; used here by the replay."""
  return math.sqrt((honesty * sigma_stat) ** 2 + (h * sv_sigma) ** 2 + load ** 2)


def check_disagreement(alone, without, sigma_joint, k=DISAGREE_SIGMA):
  """leave-one-group-out over DATA groups only (the prior is no group).  alone[g]: estimate of g alone, without[g]: estimate without g.
  -> tuple of the flagged groups (needs two data groups, else nothing)."""
  if len(alone) < 2:
    return ()
  return tuple(sorted(g for g in alone if g in without and abs(alone[g] - without[g]) > k * sigma_joint))


class _Ctx:
  pass


# ------------------------------------------------------------------ estimator
class HeightEstimator:
  def __init__(self, cfg=None):
    self.cfg = cfg or HConfig()
    g = self.cfg.pod
    names = ["sv", "h", "roll", "pitch", "yaw"] + list(LENS_NAMES)
    mean = [0.0, g.h0] + [0.0] * (3 + len(LENS_NAMES))
    for nm, mu, _sd in self.cfg.extra_states:
      names.append(nm)
      mean.append(mu)
    self.names = tuple(names)
    self.mean = np.array(mean, float)
    m = len(names)
    prec = np.zeros((m, m))
    prec[0, 0] = 1.0 / self.cfg.speed_std ** 2
    prec[1, 1] = 1.0 / g.h_std ** 2
    for j in range(3):
      prec[2 + j, 2 + j] = 1.0 / g.rpy_std[j] ** 2
    prec[5:12, 5:12] = np.linalg.inv(g.lens_cov)
    for nm, _mu, sd in self.cfg.extra_states:
      j = self.ix(nm)
      prec[j, j] = 1.0 / sd ** 2
    self.prec = prec
    self.step = np.full(m, 1e-3)
    self.step[0] = 1e-4
    self.cams = tuple(CameraLens(A) for A in g.axes)

  def ix(self, name):
    return self.names.index(name)

  # ---------------- input
  def _prep(self, rec):
    """sort, drop unusable rows, split pieces, car-motion chain per piece (independent of the state)"""
    ok = (np.isfinite(rec.t) & np.isfinite(rec.speed) & np.isfinite(rec.yaw) & np.isfinite(rec.ray).all(1) & (rec.pod == self.cfg.pod_index)
          & (rec.cam >= 0) & (rec.cam <= 1) & (rec.speed >= 0) & (rec.ray[:, 2] < -1e-3))
    if ok.sum() == 0:
      return None
    t, cam, trk, ray, v, w = rec.t[ok], rec.cam[ok], rec.track[ok], rec.ray[ok], rec.speed[ok], rec.yaw[ok]
    ray = ray / np.maximum(np.linalg.norm(ray, axis=1), 1e-12)[:, None]
    o = np.lexsort((t, trk))
    t, cam, trk, ray, v, w = t[o], cam[o], trk[o], ray[o], v[o], w[o]
    n = len(t)
    newseg = np.ones(n, bool)
    if n > 1:
      dt = np.diff(t)
      newseg[1:] = (trk[1:] != trk[:-1]) | (dt <= 0) | (dt > GAP_SPLIT_S)
    seg = np.cumsum(newseg) - 1
    start = np.maximum.accumulate(np.where(newseg, np.arange(n), 0))
    dtt = np.zeros(n)
    dtt[1:] = t[1:] - t[:-1]
    dtt[newseg] = 0.0
    side = float(self.cfg.pod.side)
    vbar = np.zeros(n)
    wbar = np.zeros(n)
    vbar[1:] = 0.5 * (v[1:] + v[:-1])
    wbar[1:] = 0.5 * (w[1:] + w[:-1]) * side
    dth = -wbar * dtt
    th_all = np.cumsum(dth)
    th = th_all - th_all[start]
    term = np.exp(-1j * (th - dth)) * (vbar * dtt)
    c_all = np.cumsum(term)
    B = np.exp(1j * th) * (c_all - c_all[start])
    d = _Ctx()
    d.n, d.t, d.cam, d.ray, d.v, d.seg, d.th = n, t, cam, ray, v, seg, th
    d.B = np.stack([B.real, B.imag], 1)
    d.nseg = int(seg[-1]) + 1
    return d

  # ---------------- geometry
  def _positions(self, x, d, idx):
    """-> q (car frame L), rel (offset from the pod point), ok for the rows idx"""
    g = self.cfg.pod
    sv_, h, roll, pitch, yaw = x[:5]
    lam = x[5:12]
    cam = d.cam[idx]
    v = np.empty((len(idx), 3))
    for c in (0, 1):
      m = cam == c
      if m.any():
        vv = self.cams[c].correct(d.ray[idx[m]], lam[2 * c], lam[2 * c + 1])
        if c == 1:
          vv = vv @ rot.from_rotvec(lam[4:7]).T
        v[m] = vv
    M = rot.rot_z(yaw) @ rot.rot_y(pitch) @ rot.rot_x(roll) @ g.R_pub
    wv = v @ M.T
    good = (wv[:, 2] < -1e-3) & (h > 0.05)
    k = np.where(good, h / np.where(good, -wv[:, 2], 1.0), 0.0)
    X = wv[:, :2] * k[:, None]
    return X + np.array(g.xy), X, good

  def _pred(self, q_first, th_first, B_first, th, B, sv):
    dth = th - th_first
    c, s = np.cos(dth), np.sin(dth)
    a = q_first + (1.0 + sv) * B_first
    return np.stack([c * a[:, 0] - s * a[:, 1], s * a[:, 0] + c * a[:, 1]], 1) - (1.0 + sv) * B

  def _select(self, x, d, wide=1.0, exclude=None):
    """window and eligibility at state x (`wide` > 1 widens the window for the first look at the prior height); `exclude`: bool per global
    piece to drop.  Returns a frozen context."""
    q, rel, okk = self._positions(x, d, np.arange(d.n))
    m = (okk & (np.abs(rel[:, 0]) <= H_MAX_FOREAFT_M * wide) & (rel[:, 1] > WINDOW_L[0]) & (rel[:, 1] < WINDOW_L[1] * wide))
    out = _Ctx()
    out.ntr = 0
    out.sel = np.zeros(0, int)
    out.n_elig = 0
    im = np.flatnonzero(m)
    if len(im) == 0:
      return out
    sm = d.seg[im]
    fp = np.r_[True, sm[1:] != sm[:-1]]
    lp = np.r_[sm[1:] != sm[:-1], True]
    first_pos = np.maximum.accumulate(np.where(fp, np.arange(len(im)), 0))
    qm = q[im]
    pr = self._pred(qm[first_pos], d.th[im][first_pos], d.B[im][first_pos], d.th[im], d.B[im], x[0])
    dp = pr - qm[first_pos]
    cnt = np.bincount(sm, minlength=d.nseg)
    travel = np.zeros(d.nseg)
    travel[sm[lp]] = np.hypot(dp[lp, 0], dp[lp, 1])
    msp = np.bincount(sm, weights=d.v[im], minlength=d.nseg) / np.maximum(cnt, 1)
    elig = (cnt >= TRACK_MIN_OBS) & (travel >= TRACK_MIN_TRAVEL_M) & (msp >= TRACK_MIN_SPEED)
    # a ray that moves while the car stands: a mover (stillness proves nothing)
    st = d.v[im] < STOP_SPEED
    if st.any():
      ss = sm[st]
      qs = qm[st]
      f2 = np.r_[True, ss[1:] != ss[:-1]]
      l2 = np.r_[ss[1:] != ss[:-1], True]
      ns = np.bincount(ss, minlength=d.nseg)
      mv = np.zeros(d.nseg)
      mv[ss[l2]] = np.hypot(*(qs[l2] - qs[f2][np.cumsum(f2)[l2] - 1]).T)
      elig &= ~((ns >= 3) & (mv > STOP_MOVE_M))
    out.n_elig = int(elig.sum())
    if exclude is not None:
      elig = elig & ~exclude
    keep = elig[sm]
    sel = im[keep]
    out.sel = sel
    if len(sel) == 0:
      return out
    ss = d.seg[sel]
    fp2 = np.r_[True, ss[1:] != ss[:-1]]
    out.first = np.maximum.accumulate(np.where(fp2, np.arange(len(sel)), 0))
    out.tseg = ss[fp2]
    out.tid = np.cumsum(fp2) - 1
    out.ntr = len(out.tseg)
    out.th = d.th[sel]
    out.thf = out.th[out.first]
    out.B = d.B[sel]
    out.Bf = out.B[out.first]
    cn = np.bincount(out.tid)
    out.v = np.bincount(out.tid, weights=d.v[sel]) / cn
    lastp = np.r_[out.tid[1:] != out.tid[:-1], True]
    out.t0 = d.t[sel][fp2]
    out.t1 = d.t[sel][lastp]
    return out

  def _sg(self, x, d, c):
    """per track: ratio s and drift g by exact re-projection at state x"""
    q, _rel, _ok = self._positions(x, d, c.sel)
    qf = q[c.first]
    pr = self._pred(qf, c.thf, c.Bf, c.th, c.B, x[0])
    dq, dp = q - qf, pr - qf
    den = np.maximum(np.bincount(c.tid, weights=(dp * dp).sum(1), minlength=c.ntr), 1e-12)
    s = np.bincount(c.tid, weights=(dq * dp).sum(1), minlength=c.ntr) / den
    g = np.bincount(c.tid, weights=dp[:, 0] * dq[:, 1] - dp[:, 1] * dq[:, 0], minlength=c.ntr) / den
    return s, g

  # ---------------- robust own-speed line (16.4)
  @staticmethod
  def _mode(s):
    grid = np.arange(0.60, 1.80, 0.005)
    dens = [np.exp(-0.5 * ((s - c) / MODE_KERNEL) ** 2).sum() for c in grid]
    c = float(grid[int(np.argmax(dens))])
    for _ in range(3):
      m = np.abs(s - c) < 2 * MODE_KERNEL
      if m.sum() < 3:
        break
      c = float(np.median(s[m]))
    return c

  def _line(self, s, v):
    """s = c - q / v, robust, several starts (own speed 0 / 0.5 / 1 / 1.5 m/s), keep the one holding most tracks.  rule "mode": 4.10, q = 0."""
    if self.cfg.rule == "mode":
      c = self._mode(s)
      return c, 0.0, np.abs(s - c) < LINE_WINDOW
    c0 = self._mode(s)
    best = None
    for q0 in LINE_STARTS:
      c, q = (c0 if q0 == 0 else 1.0), q0
      for _ in range(8):
        m = np.abs(s - (c - q / v)) < LINE_WINDOW
        if m.sum() < 6:
          break
        X = np.stack([np.ones(m.sum()), -1.0 / v[m]], 1)
        (c, q), *_ = np.linalg.lstsq(X, s[m], rcond=None)
      m = np.abs(s - (c - q / v)) < LINE_WINDOW
      if best is None or m.sum() > best[3]:
        best = (c, q, m, int(m.sum()))
    return best[0], best[1], best[2]

  # ---------------- one stretch
  def _clip(self, x):
    x = x.copy()
    x[1] = min(max(x[1], 0.2), 2.5)
    x[2:5] = np.clip(x[2:5], -0.3, 0.3)
    return x

  def _chi2(self, x, r):
    dx = x - self.mean
    return float(r @ r + dx @ self.prec @ dx)

  def fit_stretch(self, rec):
    """one stretch of records -> StretchEq (never raises; `stored` False with a reason when it carries no usable information)"""
    try:
      return self._fit_stretch(rec)
    except Exception as e:                                         # a daemon never dies of a bad batch
      return self._empty("solver_error:%s" % type(e).__name__)

  def _empty(self, reason, t0=0.0, t1=0.0, n_elig=0):
    m = len(self.names)
    return StretchEq(self.names, np.zeros((m, m)), np.zeros(m), self.mean.copy(), float(self.mean[1]), self.cfg.pod.h_std, 0.0, 0.0,
                     n_elig, 0, 0.0, 0.0, float(t0), float(t1), False, reason)

  def _fit_stretch(self, rec):
    cfg = self.cfg
    d = self._prep(rec)
    if d is None:
      return self._empty("no_records")
    t0, t1 = float(d.t.min()), float(d.t.max())
    x = self.mean.copy()
    wide = self.mean[1] / SUSPECT_RANGE_M[0]                         # the prior height may be as wrong as the suspect range allows
    c = self._select(x, d, wide)
    if c.ntr < 6:
      return self._empty("few_eligible_tracks", t0, t1, c.n_elig)
    s, _g = self._sg(x, d, c)
    cc, q0, _m = self._line(s, c.v)
    x[1] = self.mean[1] / min(max(cc, 0.3), 3.0)
    x = self._clip(x)
    q = q0 / max(cc, 0.3)
    n = len(x)
    qprec = 1e12 if cfg.rule == "mode" else (1.0 / cfg.q_std ** 2 if cfg.q_std > 0 else 1e-6)
    for it in range(GN_ITERATIONS + 1):
      c = self._select(x, d)
      if c.ntr < 6:
        return self._empty("few_eligible_tracks", t0, t1, c.n_elig)
      s, g = self._sg(x, d, c)
      if cfg.rule == "mode" and it == 0:
        inl = np.abs(s - self._mode(s)) < LINE_WINDOW
      else:
        inl = np.abs(s - 1.0 + q / c.v) < DROP_SIGMA * H_NOISE
      if inl.sum() < 6:
        return self._empty("few_tracks", t0, t1, c.n_elig)
      rs = (s - 1.0 + q / c.v) / H_NOISE
      rg = g / G_NOISE
      r0 = np.r_[rs[inl], rg[inl]]
      ni = int(inl.sum())
      J = np.zeros((2 * ni, n + 1))
      for j in range(n):
        xx = x.copy()
        xx[j] += self.step[j]
        s1, g1 = self._sg(xx, d, c)
        J[:ni, j] = ((s1 - 1.0 + q / c.v) / H_NOISE)[inl] - rs[inl]
        J[ni:, j] = g1[inl] / G_NOISE - rg[inl]
      J[:, :n] /= np.array(self.step)[None, :]
      J[:ni, n] = (1.0 / c.v[inl]) / H_NOISE
      P = np.zeros((n + 1, n + 1))
      P[:n, :n] = self.prec
      P[n, n] = qprec
      z = np.r_[x, q]
      zmean = np.r_[self.mean, 0.0]
      A = J.T @ J + P
      gr = J.T @ r0 + P @ (z - zmean)
      if it == GN_ITERATIONS:
        break
      z = z + np.linalg.solve(A, -gr)
      x, q = self._clip(z[:n]), float(z[n])
    # information form of the data (q eliminated) at the final state
    D = J.T @ J
    Axx, Axq, Aqq = D[:n, :n], D[:n, n], D[n, n] + qprec
    lam = Axx - np.outer(Axq, Axq) / Aqq
    G = J.T @ r0
    gx = G[:n] - Axq * G[n] / Aqq
    eta = lam @ x - gx
    cov_full = np.linalg.inv(A)
    h_sig = float(math.sqrt(max(cov_full[1, 1], 0.0)))
    q_sig = float(math.sqrt(max(cov_full[n, n], 0.0)))
    inv_v = 1.0 / c.v[inl]
    spread = float(np.percentile(inv_v, 90) - np.percentile(inv_v, 10))
    share = ni / max(c.n_elig, 1)
    # convergence (hdbg): the linearised stretch alone must reproduce its own linearisation point, else its normal equations
    # extrapolate a Newton step that was never taken (seen on recorded data: 20 cm steps, own speed 6 m/s)
    try:
      xs = np.linalg.solve(self.prec + lam, self.prec @ self.mean + eta)
      conv_step = float(abs(xs[1] - x[1]))
    except np.linalg.LinAlgError:
      conv_step = float("inf")
    stored, reason = True, ""
    if ni < STRETCH_MIN_FIT:
      stored, reason = False, "few_tracks"
    elif cfg.rule == "line" and spread < STRETCH_MIN_SPREAD:
      stored, reason = False, "speed_not_spread"
    elif not conv_step <= CONVERGE_SIGMA * max(h_sig, 1e-3):
      stored, reason = False, "not_converged"
    elif cfg.rule == "line" and abs(q) > Q_MAX:
      stored, reason = False, "own_speed_implausible"
    return StretchEq(self.names, lam, eta, x.copy(), float(x[1]), h_sig, float(q), q_sig, int(c.n_elig), ni, float(share), spread,
                     float(c.t0.min()), float(c.t1.max()), stored, reason)

  # ---------------- stretches of a record stream
  def split_stretches(self, rec):
    """list of HRecords: a stretch ends at the first track end after 60 s of driving above 3 m/s AND 40 tracks (16.5)"""
    ok = ((rec.pod == self.cfg.pod_index) & np.isfinite(rec.t) & np.isfinite(rec.speed) & np.isfinite(rec.yaw) & np.isfinite(rec.ray).all(1))
    sub = rec.take(ok)
    if len(sub) == 0:
      return []
    _u, inv = np.unique(sub.track, return_inverse=True)
    nt = int(inv.max()) + 1
    tend = np.full(nt, -np.inf)
    np.maximum.at(tend, inv, sub.t)
    order = np.argsort(tend, kind="stable")
    tick = np.round(sub.t / 0.1).astype(np.int64)
    drive = sub.speed > TRACK_MIN_SPEED
    byt = np.argsort(inv, kind="stable")
    bounds = np.searchsorted(inv[byt], np.arange(nt + 1))
    groups, cur, ticks = [], [], set()
    for tid in order:
      rows = byt[bounds[tid]:bounds[tid + 1]]
      cur.append(tid)
      ticks.update(tick[rows][drive[rows]].tolist())
      if len(ticks) * 0.1 >= STRETCH_DRIVE_S and len(cur) >= STRETCH_MIN_TRACKS:
        groups.append(cur)
        cur, ticks = [], set()
    if cur:
      if groups and len(ticks) * 0.1 < STRETCH_DRIVE_S:
        groups[-1] += cur                                          # an incomplete tail joins the last stretch
      else:
        groups.append(cur)
    return [sub.take(np.isin(inv, np.array(g))) for g in groups]

  # ---------------- accumulate and solve
  def accumulate(self, eqs, prior_scale=None):
    """posterior from the priors plus the stored stretch equations (a plain sum: HF4 adds rules 1-3)"""
    stored = [e for e in eqs if e.stored]
    Lam = self.prec.copy()
    eta = self.prec @ self.mean
    for e in stored:
      Lam += e.lam
      eta += e.eta
    cov = np.linalg.inv(Lam)
    x = cov @ eta
    return x, cov, stored

  def result(self, eqs, solve_ms=0.0):
    x, cov, stored = self.accumulate(eqs)
    notst = [e for e in eqs if not e.stored]
    free = [j for j in range(len(self.names)) if j != 0]
    A = np.linalg.inv(cov)
    sst = float(math.sqrt(max(np.linalg.inv(A[np.ix_(free, free)])[0, 0], 0.0)))
    sh = float(math.sqrt(max(cov[1, 1], 0.0)))
    reason = ""
    if not stored:
      reasons = [e.reason for e in eqs] or ["no_records"]
      reason = max(set(reasons), key=reasons.count)
    h = float(x[1])
    suspect = bool(stored and not (SUSPECT_RANGE_M[0] <= h - 2 * sh and h + 2 * sh <= SUSPECT_RANGE_M[1]))
    valid = bool(stored and sh <= self.cfg.valid_max_sigma_m)
    if stored and not valid:
      reason = "sigma_high"
    return HeightResult(h if stored else float(self.mean[1]), sst, sh, H_NOMINAL_M * self.cfg.speed_std, valid, reason, suspect, len(stored), len(notst),
                        int(sum(e.n_fit for e in stored)), float(np.mean([e.accepted_share for e in stored])) if stored else 0.0,
                        self.names, x, cov, tuple(eqs), solve_ms)

  def solve(self, rec, split=True):
    """records -> HeightResult: split into stretches (or `split=False`: one stretch), fit each, accumulate.  Never raises."""
    t0 = time.perf_counter()
    try:
      parts = self.split_stretches(rec) if split else [rec]
      eqs = [self.fit_stretch(p) for p in parts] or [self._empty("no_records")]
      res = self.result(eqs)
    except Exception as e:
      res = self.result([self._empty("solver_error:%s" % type(e).__name__)])
    return replace(res, solve_ms=(time.perf_counter() - t0) * 1e3)
