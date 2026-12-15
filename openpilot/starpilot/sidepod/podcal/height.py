"""Pod height from driving (design POD_CALIBRATION_DESIGN.md section 16, revision 4.12, package HF1): the estimator's STRETCH solver, the
accumulable per-stretch equations, and the first observable, H (standing objects against the car's own motion).

Not wired into facade.py / podcalibd.py / podtrackd.py (HF2-HF4).  Pure Python + numpy, deterministic, no global state, never raises on bad
input.  Persistence, publication and the slew are HF4: this module EMITS per-stretch equations (`StretchEq`, serialisable) and accumulates them.

Record (HRecords, columnar): per detection associated to a vehicle track: time, pod, camera (0 front role, 1 rear role), track id, the RAY of
the footprint point in the pod frame P (lens as measured; mounting rotation and height NOT applied), the car's speed (wheel speed x the
learned speed scale, supplied by the caller) and yaw rate.  The estimator re-projects the rays with the rotation IN FORCE and its candidate height.

One estimator = one pod.  Frames: the pod's left-equivalent car frame L (x forward, y OUTWARD, z up; L = V for the left pod, V mirrored in y
for the right pod with the yaw rate mirrored).  `PodGeom.R_pub` takes P to L.
  corrected ray  w = Rz(yaw) Ry(pitch) Rx(roll) R_pub [Rrear(rot) if rear camera] lens_correct_cam(ray);   ground offset X = w_xy h / (-w_z)
A standing point obeys p_{k+1} = Rot(-w dt)(p_k - (v dt, 0)).  Per track two numbers by exact re-projection: the ratio s of the re-projected
displacement to that of a standing point (1 at the right state) and the sideways drift g per unit of standing displacement (0).

REVISION 4.12 (16.12; the document wins where this text and it differ)
  * The mounting rotation (published roll, pitch, yaw: `rpy`) and the lens (factory record: `HConfig.lens`) are FIXED INPUTS.  The fit has the
    height and, per stretch, the own speed q of the set (prior 0.3 m/s; eliminated).  What is returned is the EFFECTIVE height at the reference
    outward distance L_REF (3.5 m): the height that, with the published rotation, puts ground points there where they are; a roll error of 1 deg
    moves it by about 8 cm (by design).  Tracks are weighted so that their centroid lies at L_REF +- 0.5 m; tracks beyond 6 m outward are unused.
  * The speed scale is NOT in the fit: the caller supplies the speed; `HConfig.speed_std` (sigma of its scale) enters the published sigma only
    (0.9 m x sigma, 16.12 formula).  See OPEN.
  * Before `calibrated` nothing is fitted or stored.  A stored stretch records the rotation it was fitted with; `refit` redoes the stretches
    whose rotation in force has moved by more than 0.1 deg (the caller keeps each stretch's rays: HF4's ring of 3,000 tracks).
  * A stretch is stored only if: converged; >= 15 fitting tracks (>= 10 effective); 1/v spread >= 0.03 s/m; >= 60 % of its eligible tracks held;
    centroid within 0.5 m of L_REF; and a second FREE fit of q (a test, never the estimate) gives |q| < max(0.4 m/s, 2.5 sigma_q).
  * Accumulation: weighted mean of the stored stretch heights with per-stretch sigma from the stretch's OWN scatter (floored at 0.02 of the
    height); one-sided hold-back (a stretch more than 2 sigma ABOVE the estimate so far, or 3 sigma BELOW, is held back); Birge ratio
    R = sqrt(chi2 / (n - 1)) inflates the statistical sigma by max(1, R) from 5 stretches on.  Published sigma =
    sqrt(stat^2 + 0.04^2 systematic + 0.02^2 load + (0.9 sigma_speed)^2), floor 0.045 m; the prior (0.10 m) until 5 stretches are accumulated.
  * `HConfig.legacy_4_11`: the 4.11 estimator's mechanism (free roll / pitch / yaw with their priors, free own speed, unweighted tracks, plain
    information sum) kept ONLY so that the simulator test of ruling 4 can show it failing.

OPEN (16.12 silent or ambiguous; listed, not decided; every number marked [P] is mine):
  * the speed-scale state of 4.11: 16.12 says the fit has "the scale and q" and carries 0.9 x sigma_speed in the published sigma; read here as
    the HEIGHT scale, the speed scale an input whose sigma is added to the published sigma (no double counting).  To be confirmed.
  * "between-stretch floor of 0.02 (ratio) per stretch": read as a floor of 0.02 x height on every stretch's own sigma.
  * the published-sigma floor: ruling 1(c) says "not below 0.05 m" until 11.3 is amended, ruling 5 gives 0.045 m: 0.045 is used.
  * the sigma of the free-q test (gate): 0.05 per track as in q412.py, not the stretch's own scatter; noise of the drift g per track; thresholds [P].
"""
import math
import time
from dataclasses import dataclass, field, replace

import numpy as np

from . import rot

# ---- design constants (16.1-16.12)
H_NOMINAL_M = 0.90
H_NOISE = 0.047                  # robust sd of the per-track ratio used to START (drop rule, Gauss-Newton weights); the stretch sigma is its OWN scatter
G_NOISE = 0.05                   # [P] drift g per track: the design gives no figure
DROP_SIGMA = 2.5
GN_ITERATIONS = 3
TRACK_MIN_OBS = 8
TRACK_MIN_TRAVEL_M = 4.0
TRACK_MIN_SPEED = 3.0
H_MAX_FOREAFT_M = 10.0           # 16.2: H uses detections within 10 m fore-aft of the pod only
WINDOW_L = (0.3, 8.0)            # outward from the pod, m (rows)
L_REF_M = 3.5                    # 16.12 ruling 1: reference outward distance of the effective height
L_REF_TOL_M = 0.5                # [P] the weighted centroid of the tracks must lie within this of L_REF
L_TRACK_MAX_M = 6.0              # 16.12: tracks beyond 6 m outward are not used
KAPPA_MAX = 1.5                  # [P] limit of the tilt exp(kappa (l - L_REF)) per m that moves the centroid to L_REF
N_EFF_MIN = 4.0                  # [P] effective number of tracks after the tilt
STRETCH_DRIVE_S = 60.0           # [P] 60 s of driving above 3 m/s ...
STRETCH_MIN_TRACKS = 40          # [P] ... and 40 tracks, whichever is later
STRETCH_MIN_FIT = 15             # tracks that fit, else the stretch is not stored
STRETCH_MIN_SPREAD = 0.03        # [P] 10-90 % of 1 / v, s/m
STRETCH_MIN_SHARE = 0.60         # 16.12 ruling 2: at least 60 % of the eligible tracks held
Q_PRIOR_MS = 0.30                # 16.12 ruling 2: prior sigma of the stretch's own speed, m/s
Q_GATE_MIN_MS = 0.40             # 16.12 ruling 2: free-q test |q| < max(0.4 m/s, 2.5 sigma_q)
Q_GATE_SIGMAS = 2.5
Q_TEST_NOISE = 0.05              # [P] per-track ratio sd in the free-q test (q412.py)
CONVERGE_SIGMA = 0.5             # [P] hdbg: stored only if the remaining Newton step moves h by under 0.5 of the stretch sigma
STOP_SPEED = 0.3                 # m/s: "the car stands"
STOP_MOVE_M = 0.5                # [P] a ray that moves more than this while the car stands: a mover
SUSPECT_RANGE_M = (0.50, 1.30)
DISAGREE_SIGMA = 3.0
GAP_SPLIT_S = 1.0
LINE_STARTS = (0.0, 0.5, 1.0, 1.5)     # own speeds the robust line starts from (q411.py)
LINE_WINDOW = 0.12
MODE_KERNEL = 0.06
REFIT_DEG = 0.10                 # 16.12: a stored stretch is re-fitted when the rotation in force moves by more than this
MIN_STRETCHES = 5                # 16.12 ruling 3: no Birge evaluation / no published sigma below the prior before 5 stretches
SIGMA_FLOOR_RATIO = 0.02         # [P] 16.12 ruling 3: floor of a stretch's sigma, as a ratio of the height
HOLD_UP_SIGMA = 2.0              # 16.12 ruling 2: one-sided hold-back: above the estimate by more than 2 sigma ...
HOLD_DOWN_SIGMA = 3.0            # ... below by more than 3 sigma
SYSTEMATIC_M = 0.04              # [P] 16.12 ruling 3: 0.035 range structure + 0.02 queues, root-summed; does not shrink
LOAD_M = 0.02
PUBLISHED_FLOOR_M = 0.045
PRIOR_SIGMA_M = 0.10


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
  """7x7 covariance of the factory lens record's residual (front scale, front cubic, rear scale, rear cubic, rear-camera rotation vector) for a
  ray-angle sigma of `angle_deg` at 50 deg off axis.  The estimator no longer fits the lens (16.12); simulations draw the residual from it."""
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
  h_std: float = PRIOR_SIGMA_M
  rpy_std: tuple = (math.radians(1.25), math.radians(0.7), math.radians(1.3))   # published rpyStd: used by the LEGACY 4.11 mode only
  axes: tuple = field(default_factory=default_lens_axes)


@dataclass(frozen=True, eq=False)
class HConfig:
  pod: PodGeom = field(default_factory=PodGeom)
  pod_index: int = 0                              # which pod's records this estimator takes
  speed_std: float = 0.025                        # sigma of the speed scale (2.5 % raw wheel speed until the GNSS factor is learned, 16.3): published sigma only
  rpy: tuple = (0.0, 0.0, 0.0)                    # published mounting rotation in force (roll, pitch, yaw, rad): the default of `fit_stretch(..., rpy=)`
  lens: tuple = (0.0,) * 7                        # factory lens record in force (angle-space residual correction, see LENS_NAMES): fixed
  q_std: float = Q_PRIOR_MS                       # prior sigma of the stretch's own speed, m/s
  extra_states: tuple = ()                        # later packages: ((name, mean, std), ...); prior only here
  legacy_4_11: bool = False                       # the 4.11 mechanism (free rotation and own speed): the ruling-4 simulator test only
  valid_max_sigma_m: float = PRIOR_SIGMA_M        # the published sigma must be better than the prior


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
  eliminated).  `height` / `height_sigma`: the stretch's effective height and its sigma from its OWN scatter (no prior in either).
  Serialisable for the mount record (HF4); `rpy` is the rotation it was fitted with."""
  names: tuple
  lam: np.ndarray
  eta: np.ndarray
  x_k: np.ndarray               # the stretch's own estimate (linearisation point)
  height: float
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
  rpy: tuple = (0.0, 0.0, 0.0)  # rotation in force this stretch was fitted with (rad)
  q_free: float = 0.0           # the free fit of the own speed (gate test only)
  q_free_sigma: float = 0.0
  l_centroid: float = 0.0       # weighted centroid of the tracks, m outward
  n_eff: float = 0.0
  scatter: float = 0.0          # robust sd of the per-track ratio residual of this stretch

  def to_dict(self):
    d = dict(self.__dict__)
    for k in ("lam", "eta", "x_k"):
      d[k] = np.asarray(d[k]).tolist()
    d["names"] = list(self.names)
    d["rpy"] = list(self.rpy)
    return d

  @staticmethod
  def from_dict(d):
    d = dict(d)
    d["names"] = tuple(d["names"])
    for k in ("lam", "eta", "x_k"):
      d[k] = np.asarray(d[k], float)
    if "rpy" in d:
      d["rpy"] = tuple(d["rpy"])
    return StretchEq(**d)


@dataclass(frozen=True)
class HeightResult:
  height: float                 # the effective height at L_REF (the prior mean while nothing is accumulated)
  sigma_stat: float             # statistical sigma after the Birge inflation
  sigma_total: float            # sqrt(stat^2 + (0.9 sigma_speed)^2): the estimate's own uncertainty without systematic / load
  sigma_sv_part: float          # 0.9 m x the speed-scale sigma
  sigma_pub: float              # the published sigma (16.12 ruling 3); the prior while fewer than 5 stretches are accumulated or not calibrated
  birge: float                  # the Birge ratio R used (1 below 5 stretches)
  valid: bool
  reason: str
  suspect: bool                 # estimate with its 2 sigma_total outside 0.50-1.30 m
  n_stretches: int              # accumulated
  n_held_back: int              # stored but held back by the one-sided rule
  n_not_stored: int
  n_tracks: int                 # fitting tracks in the accumulated stretches
  accepted_share: float         # mean over the accumulated stretches: share of the eligible tracks held
  names: tuple
  x: np.ndarray
  cov: np.ndarray
  stretches: tuple
  solve_ms: float = 0.0
  disagree: tuple = ()
  calibrated: bool = True


def published_sigma(sigma_stat, sv_sigma, systematic=SYSTEMATIC_M, load=LOAD_M, h=H_NOMINAL_M, floor=PUBLISHED_FLOOR_M):
  """16.12 ruling 3: sqrt(statistical^2 + systematic^2 + load^2 + (0.9 x speed-scale sigma)^2), floor 0.045 m.  HF4 owns publication."""
  return max(floor, math.sqrt(sigma_stat ** 2 + systematic ** 2 + load ** 2 + (h * sv_sigma) ** 2))


def check_disagreement(alone, without, sigma_joint, k=DISAGREE_SIGMA):
  """leave-one-group-out over DATA groups only (the prior is no group).  alone[g]: estimate of g alone, without[g]: estimate without g.
  -> tuple of the flagged groups (needs two data groups, else nothing)."""
  if len(alone) < 2:
    return ()
  return tuple(sorted(g for g in alone if g in without and abs(alone[g] - without[g]) > k * sigma_joint))


def rpy_moved(a, b, deg=REFIT_DEG):
  """True when the two rotations (roll, pitch, yaw, rad) differ by more than `deg` in any component"""
  return bool(max(abs(float(x) - float(y)) for x, y in zip(a, b)) > math.radians(deg))


class _Ctx:
  pass


# ------------------------------------------------------------------ estimator
class HeightEstimator:
  def __init__(self, cfg=None):
    self.cfg = cfg or HConfig()
    g = self.cfg.pod
    legacy = self.cfg.legacy_4_11
    self.nf = 4 if legacy else 1                                    # fitted states per stretch: h (+ roll, pitch, yaw in the legacy mode)
    names = ["h"] + (["roll", "pitch", "yaw"] if legacy else [])
    mean = [g.h0] + ([0.0] * 3 if legacy else [])
    for nm, mu, _sd in self.cfg.extra_states:
      names.append(nm)
      mean.append(mu)
    self.names = tuple(names)
    self.mean = np.array(mean, float)
    m = len(names)
    prec = np.zeros((m, m))
    prec[0, 0] = 1.0 / g.h_std ** 2
    if legacy:
      for j in range(3):
        prec[1 + j, 1 + j] = 1.0 / g.rpy_std[j] ** 2
    for nm, _mu, sd in self.cfg.extra_states:
      j = self.ix(nm)
      prec[j, j] = 1.0 / sd ** 2
    self.prec = prec
    self.step = np.full(self.nf, 1e-3)
    self.cams = tuple(CameraLens(A) for A in g.axes)
    self._lam = np.asarray(self.cfg.lens, float).reshape(7)
    self._Rrear = rot.from_rotvec(self._lam[4:7])

  def ix(self, name):
    return self.names.index(name)

  # ---------------- input
  def _prep(self, rec, rpy):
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
    d.rpy = np.asarray(rpy, float).reshape(3)
    return d

  # ---------------- geometry
  def _rpy(self, x, d):
    return d.rpy + x[1:4] if self.cfg.legacy_4_11 else d.rpy

  def _positions(self, x, d, idx):
    """-> q (car frame L), rel (offset from the pod point), ok for the rows idx"""
    g = self.cfg.pod
    h = x[0]
    roll, pitch, yaw = self._rpy(x, d)
    lam = self._lam
    cam = d.cam[idx]
    v = np.empty((len(idx), 3))
    for c in (0, 1):
      m = cam == c
      if m.any():
        vv = self.cams[c].correct(d.ray[idx[m]], lam[2 * c], lam[2 * c + 1])
        if c == 1:
          vv = vv @ self._Rrear.T
        v[m] = vv
    M = rot.rot_z(yaw) @ rot.rot_y(pitch) @ rot.rot_x(roll) @ g.R_pub
    wv = v @ M.T
    good = (wv[:, 2] < -1e-3) & (h > 0.05)
    k = np.where(good, h / np.where(good, -wv[:, 2], 1.0), 0.0)
    X = wv[:, :2] * k[:, None]
    return X + np.array(g.xy), X, good

  def _pred(self, q_first, th_first, B_first, th, B):
    dth = th - th_first
    c, s = np.cos(dth), np.sin(dth)
    a = q_first + B_first
    return np.stack([c * a[:, 0] - s * a[:, 1], s * a[:, 0] + c * a[:, 1]], 1) - B

  def _select(self, x, d, wide=1.0):
    """window and eligibility at state x (`wide` > 1 widens the window for the first look at the prior height).  Returns a frozen context."""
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
    pr = self._pred(qm[first_pos], d.th[im][first_pos], d.B[im][first_pos], d.th[im], d.B[im])
    dp = pr - qm[first_pos]
    cnt = np.bincount(sm, minlength=d.nseg)
    travel = np.zeros(d.nseg)
    travel[sm[lp]] = np.hypot(dp[lp, 0], dp[lp, 1])
    msp = np.bincount(sm, weights=d.v[im], minlength=d.nseg) / np.maximum(cnt, 1)
    lmean = np.bincount(sm, weights=rel[im, 1], minlength=d.nseg) / np.maximum(cnt, 1)
    elig = (cnt >= TRACK_MIN_OBS) & (travel >= TRACK_MIN_TRAVEL_M) & (msp >= TRACK_MIN_SPEED)
    if not self.cfg.legacy_4_11:
      elig &= lmean <= L_TRACK_MAX_M * wide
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
    out.l = np.bincount(out.tid, weights=rel[sel, 1]) / cn
    lastp = np.r_[out.tid[1:] != out.tid[:-1], True]
    out.t0 = d.t[sel][fp2]
    out.t1 = d.t[sel][lastp]
    return out

  def _sg(self, x, d, c):
    """per track: ratio s and drift g by exact re-projection at state x"""
    q, _rel, _ok = self._positions(x, d, c.sel)
    qf = q[c.first]
    pr = self._pred(qf, c.thf, c.Bf, c.th, c.B)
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
    """s = c - q / v, robust, several starts (own speed 0 / 0.5 / 1 / 1.5 m/s), keep the one holding most tracks -> c, q, held mask"""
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

  def _free_q(self, s, v):
    """the gate's test: a FREE fit of the own speed on the final ratios -> q, sigma_q (never used as the estimate)"""
    _c, q, m = self._line(s, v)
    if m.sum() < 6:
      return float(q), float("inf")
    X = np.stack([np.ones(m.sum()), -1.0 / v[m]], 1)
    try:
      C = np.linalg.inv(X.T @ X) * Q_TEST_NOISE ** 2
    except np.linalg.LinAlgError:
      return float(q), float("inf")
    return float(q), float(math.sqrt(max(C[1, 1], 0.0)))

  @staticmethod
  def _tilt(l):
    """weights exp(kappa (l - L_REF)) that move the weighted centroid of the track distances `l` to L_REF (kappa limited), max weight 1
    -> w, centroid"""
    def cen(k):
      w = np.exp(k * (l - L_REF_M))
      return float((w * l).sum() / w.sum())
    if abs(cen(0.0) - L_REF_M) < 1e-3:
      k = 0.0
    elif cen(-KAPPA_MAX) >= L_REF_M:
      k = -KAPPA_MAX
    elif cen(KAPPA_MAX) <= L_REF_M:
      k = KAPPA_MAX
    else:
      lo, hi = -KAPPA_MAX, KAPPA_MAX
      for _ in range(50):
        mid = 0.5 * (lo + hi)
        if cen(mid) < L_REF_M:
          lo = mid
        else:
          hi = mid
      k = 0.5 * (lo + hi)
    w = np.exp(k * (l - L_REF_M))
    w = w / w.max()
    return w, float((w * l).sum() / w.sum())

  # ---------------- one stretch
  def _clip(self, x):
    x = x.copy()
    x[0] = min(max(x[0], 0.2), 2.5)
    if self.cfg.legacy_4_11:
      x[1:4] = np.clip(x[1:4], -0.3, 0.3)
    return x

  def fit_stretch(self, rec, rpy=None, calibrated=True):
    """one stretch of records -> StretchEq (never raises; `stored` False with a reason when it carries no usable information).  `rpy`: the
    published rotation in force (roll, pitch, yaw, rad; default `cfg.rpy`).  Not `calibrated`: nothing is fitted (16.12: rays are only logged)."""
    rpy = tuple(float(a) for a in (self.cfg.rpy if rpy is None else rpy))
    try:
      if not calibrated:
        return self._empty("not_calibrated", rpy=rpy)
      return self._fit_stretch(rec, rpy)
    except Exception as e:                                         # a daemon never dies of a bad batch
      return self._empty("solver_error:%s" % type(e).__name__, rpy=rpy)

  def _empty(self, reason, t0=0.0, t1=0.0, n_elig=0, rpy=(0.0, 0.0, 0.0)):
    m = len(self.names)
    return StretchEq(self.names, np.zeros((m, m)), np.zeros(m), self.mean.copy(), float(self.mean[0]), self.cfg.pod.h_std, 0.0, 0.0,
                     n_elig, 0, 0.0, 0.0, float(t0), float(t1), False, reason, tuple(rpy))

  def _fit_stretch(self, rec, rpy):
    cfg = self.cfg
    legacy = cfg.legacy_4_11
    nf = self.nf
    d = self._prep(rec, rpy)
    if d is None:
      return self._empty("no_records", rpy=rpy)
    t0, t1 = float(d.t.min()), float(d.t.max())
    x = self.mean[:nf].copy()
    x[1:] = 0.0
    wide = self.mean[0] / SUSPECT_RANGE_M[0]                         # the prior height may be as wrong as the suspect range allows
    c = self._select(x, d, wide)
    if c.ntr < 6:
      return self._empty("few_eligible_tracks", t0, t1, c.n_elig, rpy)
    s, _g = self._sg(x, d, c)
    cc, q0, _m = self._line(s, c.v)
    x[0] = self.mean[0] / min(max(cc, 0.3), 3.0)
    x = self._clip(x)
    q = q0 / max(cc, 0.3)
    qprec = 1e-6 if legacy else 1.0 / cfg.q_std ** 2
    P = np.zeros((nf + 1, nf + 1))
    P[nf, nf] = qprec
    if legacy:
      for j in range(3):
        P[1 + j, 1 + j] = 1.0 / cfg.pod.rpy_std[j] ** 2
    conv_step = float("inf")
    for it in range(GN_ITERATIONS + 1):
      c = self._select(x, d)
      if c.ntr < 6:
        return self._empty("few_eligible_tracks", t0, t1, c.n_elig, rpy)
      s, g = self._sg(x, d, c)
      inl = np.abs(s - 1.0 + q / c.v) < DROP_SIGMA * H_NOISE
      if inl.sum() < 6:
        return self._empty("few_tracks", t0, t1, c.n_elig, rpy)
      if legacy:
        w, cen = np.ones(int(inl.sum())), float(c.l[inl].mean())
      else:
        w, cen = self._tilt(c.l[inl])
      sw = np.sqrt(w)
      rs = (s - 1.0 + q / c.v) / H_NOISE
      rg = g / G_NOISE
      ni = int(inl.sum())
      r0 = np.r_[sw * rs[inl], sw * rg[inl]]
      J = np.zeros((2 * ni, nf + 1))
      for j in range(nf):
        xx = x.copy()
        xx[j] += self.step[j]
        s1, g1 = self._sg(xx, d, c)
        J[:ni, j] = (sw * ((s1 - 1.0 + q / c.v) / H_NOISE)[inl]) - sw * rs[inl]
        J[ni:, j] = (sw * g1[inl] / G_NOISE) - sw * rg[inl]
      J[:, :nf] /= self.step[None, :]
      if not legacy:
        # A track's ratio scales with the candidate height AND carries its own error, so the finite-difference column ds/dh = s / h would be
        # correlated with the noise and bias a least squares low by about the ratio variance (seen in the simulator: -1 cm).  The model column
        # (1 - q / v) / h is noise-free: the same estimating equation, instruments free of the noise.
        J[:ni, 0] = sw * ((1.0 - q / c.v[inl]) / x[0]) / H_NOISE
      J[:ni, nf] = sw * (1.0 / c.v[inl]) / H_NOISE
      z = np.r_[x, q]
      A = J.T @ J + P
      gr = J.T @ r0 + P @ z
      gr[0] -= P[0, 0] * z[0]                                         # the stretch carries no prior on h
      dz = np.linalg.solve(A, -gr)
      conv_step = float(abs(dz[0]))
      if it == GN_ITERATIONS:
        h_final = float(self._clip(z[:nf] + dz[:nf])[0])                # the stretch's own optimum: one more Newton step from the last state
        break
      z = z + dz
      x, q = self._clip(z[:nf]), float(z[nf])
    # the stretch's OWN scatter: robust sd of the per-track ratio residual over all its eligible tracks (never an assumed 0.047)
    res = s - 1.0 + q / c.v
    scatter = 1.4826 * float(np.median(np.abs(res - np.median(res))))
    kscale = max(scatter, 0.02) / H_NOISE
    # information form of the data (q eliminated), noise scaled to the stretch's own scatter
    D = (J.T @ J) / kscale ** 2
    Axx, Axq, Aqq = D[:nf, :nf], D[:nf, nf], D[nf, nf] + qprec
    lam_f = Axx - np.outer(Axq, Axq) / Aqq
    G = (J.T @ r0) / kscale ** 2
    Gq = G[nf] + qprec * q
    gx = G[:nf] - Axq * Gq / Aqq
    eta_f = lam_f @ x - gx
    h_sig = float(math.sqrt(max(np.linalg.inv(lam_f + np.diag(np.diag(P[:nf, :nf])))[0, 0], 0.0))) if legacy else float(1.0 / math.sqrt(max(lam_f[0, 0], 1e-12)))
    q_sig = float(1.0 / math.sqrt(Aqq))
    m = len(self.names)
    lam = np.zeros((m, m))
    eta = np.zeros(m)
    lam[:nf, :nf] = lam_f
    eta[:nf] = eta_f
    xk = self.mean.copy()
    xk[:nf] = x
    inv_v = 1.0 / c.v[inl]
    spread = float(np.percentile(inv_v, 90) - np.percentile(inv_v, 10))
    share = ni / max(c.n_elig, 1)
    n_eff = float(w.sum() ** 2 / (w * w).sum())
    qf, qfs = self._free_q(s, c.v)
    stored, reason = True, ""
    if ni < STRETCH_MIN_FIT:
      stored, reason = False, "few_tracks"
    elif spread < STRETCH_MIN_SPREAD:
      stored, reason = False, "speed_not_spread"
    elif not conv_step <= CONVERGE_SIGMA * max(h_sig, 1e-3):
      stored, reason = False, "not_converged"
    elif not legacy and n_eff < N_EFF_MIN:
      stored, reason = False, "few_tracks"
    elif not legacy and abs(cen - L_REF_M) > L_REF_TOL_M:
      stored, reason = False, "centroid_off"
    elif not legacy and share < STRETCH_MIN_SHARE:
      stored, reason = False, "share_low"
    elif not legacy and not abs(qf) < max(Q_GATE_MIN_MS, Q_GATE_SIGMAS * qfs):
      stored, reason = False, "queue_suspect"
    return StretchEq(self.names, lam, eta, xk, h_final, h_sig, float(q), q_sig, int(c.n_elig), ni, float(share), spread,
                     float(c.t0.min()), float(c.t1.max()), stored, reason, tuple(rpy), qf, qfs, float(cen), n_eff, scatter)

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

  # ---------------- re-fit when the published rotation moved (16.12 ruling 1)
  def needs_refit(self, eq, rpy):
    """True when a STORED stretch was fitted with a rotation that differs from the one in force by more than 0.1 deg"""
    return bool(eq.stored and rpy_moved(eq.rpy, rpy))

  def refit(self, pairs, rpy, calibrated=True):
    """pairs: [(HRecords of the stretch, StretchEq)] -> the same list with the stretches whose rotation moved re-fitted (others untouched)"""
    out = []
    for rec, eq in pairs:
      out.append((rec, self.fit_stretch(rec, rpy, calibrated) if self.needs_refit(eq, rpy) else eq))
    return out

  # ---------------- accumulate and solve
  def _stretch_sigma(self, e):
    return max(e.height_sigma, SIGMA_FLOOR_RATIO * max(e.height, 0.2))

  @staticmethod
  def _birge(h, s, h_all=None, s_all=None):
    """-> weighted mean and sigma of the weighted mean of (h, s), and the Birge ratio R = sqrt(chi2 / (n - 1)) of ALL the stored stretches
    (`h_all`, `s_all`; default the same ones) about that mean: 1 below MIN_STRETCHES.  The held-back stretches count in R (the scatter seen)"""
    w = 1.0 / np.square(s)
    mean = float((w * h).sum() / w.sum())
    sig = float(1.0 / math.sqrt(w.sum()))
    ha, sa = (h, s) if h_all is None else (h_all, s_all)
    n = len(ha)
    r = 1.0
    if n >= MIN_STRETCHES:
      r = math.sqrt(float((np.square(ha - mean) / np.square(sa)).sum()) / (n - 1))
    return mean, sig, r

  def hold_back(self, stored):
    """the one-sided rule (16.12 ruling 2), stretches in time order: -> accepted, held back"""
    acc, held = [], []
    for e in sorted(stored, key=lambda e: (e.t0, e.t1)):
      if acc:
        m, sg, r = self._birge(np.array([a.height for a in acc]), np.array([self._stretch_sigma(a) for a in acc]))
        sd = math.sqrt(self._stretch_sigma(e) ** 2 + (sg * max(1.0, r)) ** 2)
        dz = e.height - m
        if dz > HOLD_UP_SIGMA * sd or dz < -HOLD_DOWN_SIGMA * sd:
          held.append(e)
          continue
      acc.append(e)
    return acc, held

  def accumulate(self, eqs):
    """posterior from the priors plus the stored stretch equations -> x, cov, accepted, held back, Birge ratio.  Legacy 4.11: a plain sum."""
    stored = [e for e in eqs if e.stored]
    Lam = self.prec.copy()
    eta = self.prec @ self.mean
    if self.cfg.legacy_4_11:
      for e in stored:
        Lam += e.lam
        eta += e.eta
      cov = np.linalg.inv(Lam)
      return cov @ eta, cov, stored, [], 1.0
    acc, held = self.hold_back(stored)
    r = 1.0
    if acc:
      _m, _sg, r = self._birge(np.array([a.height for a in acc]), np.array([self._stretch_sigma(a) for a in acc]),
                               np.array([a.height for a in stored]), np.array([self._stretch_sigma(a) for a in stored]))
    for e in acc:
      wj = 1.0 / self._stretch_sigma(e) ** 2
      Lam[0, 0] += wj
      eta[0] += wj * e.height
    cov = np.linalg.inv(Lam)
    return cov @ eta, cov, acc, held, max(1.0, r)

  def result(self, eqs, solve_ms=0.0, calibrated=True):
    x, cov, acc, held, r = self.accumulate(eqs)
    notst = [e for e in eqs if not e.stored]
    sh = float(math.sqrt(max(cov[0, 0], 0.0)))
    sstat = sh * (1.0 if self.cfg.legacy_4_11 else r)
    sv_part = H_NOMINAL_M * self.cfg.speed_std
    reason = ""
    if not calibrated:
      reason = "not_calibrated"
    elif not acc:
      reasons = [e.reason for e in eqs] or ["no_records"]
      reason = max(set(reasons), key=reasons.count)
    elif len(acc) < MIN_STRETCHES and not self.cfg.legacy_4_11:
      reason = "few_stretches"
    h = float(x[0]) if acc else float(self.mean[0])
    if acc and len(acc) >= MIN_STRETCHES and calibrated:
      pub = published_sigma(sstat, self.cfg.speed_std)
    else:
      pub = float(self.cfg.pod.h_std)
    if self.cfg.legacy_4_11:
      pub = math.sqrt(sstat ** 2 + sv_part ** 2)
    st = math.sqrt(sstat ** 2 + sv_part ** 2)                  # the estimate's own uncertainty: the systematic term is no reason to doubt a mounting
    suspect = bool(acc and not (SUSPECT_RANGE_M[0] <= h - 2 * st and h + 2 * st <= SUSPECT_RANGE_M[1]))
    valid = bool(acc and calibrated and pub <= self.cfg.valid_max_sigma_m and (len(acc) >= MIN_STRETCHES or self.cfg.legacy_4_11))
    if acc and calibrated and not valid and not reason:
      reason = "sigma_high"
    return HeightResult(h, sstat, math.sqrt(sstat ** 2 + sv_part ** 2), sv_part, pub, r, valid, reason, suspect, len(acc), len(held), len(notst),
                        int(sum(e.n_fit for e in acc)), float(np.mean([e.accepted_share for e in acc])) if acc else 0.0,
                        self.names, x, cov, tuple(eqs), solve_ms, (), calibrated)

  def fit_all(self, rec, rpy=None, calibrated=True):
    """records -> [(HRecords of the stretch, StretchEq)] (the caller keeps the rays of the stored stretches for `refit`)"""
    if not calibrated:
      return [(rec, self.fit_stretch(rec, rpy, False))]
    try:
      parts = self.split_stretches(rec)
    except Exception:
      parts = []
    return [(p, self.fit_stretch(p, rpy)) for p in parts] or [(rec, self._empty("no_records"))]

  def solve(self, rec, rpy=None, calibrated=True, split=True):
    """records -> HeightResult: split into stretches (or `split=False`: one stretch), fit each with the rotation `rpy` in force, accumulate.
    Never raises.  Not `calibrated`: invalid, the prior, nothing fitted."""
    t0 = time.perf_counter()
    try:
      if not calibrated:
        res = self.result([self._empty("not_calibrated", rpy=self.cfg.rpy if rpy is None else rpy)], calibrated=False)
      else:
        pairs = self.fit_all(rec, rpy) if split else [(rec, self.fit_stretch(rec, rpy))]
        res = self.result([e for _r, e in pairs])
    except Exception as e:
      res = self.result([self._empty("solver_error:%s" % type(e).__name__)], calibrated=calibrated)
    return replace(res, solve_ms=(time.perf_counter() - t0) * 1e3)
