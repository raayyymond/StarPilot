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

REVISION 4.13 (16.13; the document wins where this text and it differ).  The estimator measures how far objects MOVE, not where they ARE.
  * Stage 0 (until a recorded pod drive): the height from driving is published as a VALUE; the published sigma is max(formula, 0.10 m).  Stage 1
    (a setting only a recorded pod-drive result may flip: `HConfig.stage`) lowers the floor to 0.05 m.  Never 0.045.
  * The mounting rotation (`rpy`) and the lens (factory record) are FIXED inputs.  The fit has the height and, per stretch, the own speed q of
    the set (prior 0.3 m/s; eliminated).  What is returned is the EFFECTIVE height: the height that, with the published rotation, makes the
    along-track ground DISTANCES right at the pod's reference outward distance L_REF (a roll error r moves it by L_REF x r: 6.1 cm per degree at
    3.5 m; not in the sigma).  There is no tilt weighting.  L_REF is per pod: the running centroid of the outward distance of the accepted
    tracks, limited to 2.5-5.5 m; a stretch whose own centroid is more than 1.0 m from it is not stored.  Tracks: mean outward distance up to
    6 m, within 10 m fore-aft.
  * A stretch CLOSES when its FREE fit's own-speed sigma (noise = the stretch's own ratio scatter, not below 0.05) has fallen to 0.16 m/s with
    >= 25 fitting tracks and >= 60 s; one that is not resolved after 10 minutes is dropped (`speed_not_resolved`).  It is stored only if
    |q free| < 0.4 m/s (FIXED), it converged, 60 % of its eligible tracks are held, and the ego-speed context is clean: the car stood (< 0.3 m/s)
    for at most 10 % of the stretch, stopped at most twice, and its mean moving speed is at least 5 m/s (stop-and-go is not stored).
  * Accumulation: the estimate is the WEIGHTED MEDIAN of all stored stretches of the mounting (order-free; stretch sigma = its own scatter /
    sqrt(n), no floor); the one-sided hold-back (2 sigma up, 3 sigma down) is recomputed against it at every update; Birge ratio over all stored
    stretches from 5 on; a between-stretch term 0.01 x h is added after the ratio.  `valid` only with >= 8 accepted stretches from >= 3 separate
    ten-minute windows spanning >= 30 minutes with mean speeds spanning >= 3 m/s.  The published value may RISE (above the value in force, the
    nominal height by default) only on >= 20 accepted stretches spanning >= 60 minutes; it may fall on 8.  The prior (0.10 m) leaves the
    accumulation once the estimate is valid.  The speed-scale term of the sigma is estimate x speed sigma.
  * Before `calibrated` nothing is fitted or stored.  A stored stretch records the rotation it was fitted with; `refit` redoes the stretches
    whose rotation in force has moved by more than 0.1 deg.
  * `HConfig.legacy_4_11`: the 4.11 estimator's mechanism (free roll / pitch / yaw, free own speed, plain information sum, 60 s / 40-track
    stretches) kept ONLY so that the simulator test of ruling 4 can show it failing.

OPEN (16.13 silent or ambiguous; listed, not decided; every number marked [P] is mine):
  * "published value may rise": the reference is the value in force (`HConfig.h_pub_ref`, default the nominal pod height); the estimator keeps
    no state between calls, the caller passes what is published.
  * "ten-minute windows": fixed bins floor(t / 600) over the stretch mid-times; "stretch mean speed": mean speed of the moving samples.
  * the prior's weight in the weighted median while not valid: its own sigma (0.10 m); "stopped" = a run of standing samples after moving,
    gaps under 1 s bridged; the running L_REF is the n_fit-weighted mean of the stored stretches' centroids.
  * what 16.13 says about a stretch that ENDS unresolved at the end of a record stream (not 10 minutes old): treated as not stored.
  * the stage-1 switch: a plain boolean in the config; what counts as "a recorded pod-drive result" is not defined here.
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
L_REF_M = 3.5                    # initial reference outward distance (per pod it becomes the running centroid of the accepted tracks)
L_REF_MIN_M, L_REF_MAX_M = 2.5, 5.5
L_CENTROID_TOL_M = 1.0           # 16.13 ruling 2: a stretch whose own centroid is farther than this from the pod's L_REF is not stored
L_TRACK_MAX_M = 6.0              # tracks beyond 6 m (mean outward) are not used
STRETCH_CLOSE_S = 60.0           # 16.13 ruling 3: a stretch closes when the free fit's own-speed sigma <= 0.16 m/s with >= 25 tracks and >= 60 s
STRETCH_CLOSE_TRACKS = 25
STRETCH_CLOSE_QSIGMA = 0.16
STRETCH_DROP_S = 600.0           # not resolved after 10 minutes: dropped
STRETCH_CHECK_S = 5.0            # [P] how often the closing criterion is evaluated
STRETCH_MIN_FIT = 15             # tracks that fit (legacy mode; the 4.13 stretch needs STRETCH_CLOSE_TRACKS)
STRETCH_MIN_SPREAD = 0.03        # [P] legacy mode only: 10-90 % of 1 / v, s/m
STRETCH_MIN_SHARE = 0.60         # at least 60 % of the eligible tracks held
LEGACY_DRIVE_S = 60.0
LEGACY_MIN_TRACKS = 40
Q_PRIOR_MS = 0.30                # prior sigma of the stretch's own speed, m/s
Q_GATE_MS = 0.40                 # 16.13 ruling 3: FIXED gate |q free| < 0.4 m/s
Q_TEST_NOISE = 0.05              # the free-q fit's per-track noise is the stretch's own scatter, not below this
CONVERGE_SIGMA = 0.5             # [P] hdbg: stored only if the remaining Newton step moves h by under 0.5 of the stretch sigma
STOP_SPEED = 0.3                 # m/s: "the car stands"
STOP_MOVE_M = 0.5                # [P] a ray that moves more than this while the car stands: a mover
STAND_FRAC_MAX = 0.10            # 16.13 ruling 3: not stored when the car stood for more than 10 % of the stretch ...
STOPS_MAX = 2                    # ... stopped more than twice ...
MOVING_MEAN_MIN = 5.0            # [P] ... or has a mean moving speed under 5 m/s (stop-and-go)
SUSPECT_RANGE_M = (0.50, 1.30)
DISAGREE_SIGMA = 3.0
GAP_SPLIT_S = 1.0
LINE_STARTS = (0.0, 0.5, 1.0, 1.5)     # own speeds the robust line starts from (q411.py)
LINE_WINDOW = 0.12
MODE_KERNEL = 0.06
REFIT_DEG = 0.10                 # a stored stretch is re-fitted when the rotation in force moves by more than this
MIN_STRETCHES = 5                # the Birge ratio is evaluated from 5 stretches on
SIGMA_FLOOR_M = 1e-3             # numeric guard only (a stretch sigma has no floor in the Birge ratio, 16.13 ruling 4)
BETWEEN_RATIO = 0.01             # 16.13 ruling 4: between-stretch term 0.01 x h, in quadrature after the Birge ratio
HOLD_UP_SIGMA = 2.0              # one-sided hold-back: above the estimate by more than 2 sigma ...
HOLD_DOWN_SIGMA = 3.0            # ... below by more than 3 sigma
VALID_MIN_STRETCHES = 8          # 16.13 ruling 4: valid only with >= 8 accepted stretches ...
VALID_MIN_WINDOWS = 3            # ... from >= 3 separate ten-minute windows ...
VALID_MIN_SPAN_S = 1800.0        # ... spanning >= 30 minutes ...
VALID_MIN_SPEED_SPAN = 3.0       # [P] ... with mean speeds spanning >= 3 m/s
WINDOW_S = 600.0
RISE_MIN_STRETCHES = 20          # the published value may rise only on 20 accepted stretches spanning >= 60 minutes
RISE_MIN_SPAN_S = 3600.0
SYSTEMATIC_M = 0.04              # [P] placeholder until a pod drive measures it; does not shrink
LOAD_M = 0.02
PUBLISHED_FLOOR_STAGE0_M = 0.10  # 16.13 ruling 6: stage 0 (no recorded pod drive yet)
PUBLISHED_FLOOR_STAGE1_M = 0.05  # stage 1: behind HConfig.stage, flipped only by a recorded pod-drive result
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
  valid_max_sigma_m: float = PRIOR_SIGMA_M        # the formula sigma (before the floor) must be better than the prior
  stage: int = 0                                  # 0: no recorded pod drive yet (floor 0.10 m); 1: only a recorded pod-drive result may set it (floor 0.05 m)
  l_ref: float = L_REF_M                          # the pod's reference outward distance until stretches are stored (then the running centroid)
  h_pub_ref: float = 0.0                          # the published height in force (rises need 20 stretches / 60 min); 0: the pod's nominal height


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
  n_eff: float = 0.0            # (kept for the stored format: the number of fitting tracks)
  scatter: float = 0.0          # robust sd of the per-track ratio residual of this stretch
  v_mean: float = 0.0           # mean speed of the moving samples (ego-speed context), m/s
  stand_frac: float = 0.0       # share of the stretch the car stood (< 0.3 m/s)
  n_stops: int = 0              # standing episodes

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
  height_pub: float = 0.0       # the value to publish: the prior until valid; a rise needs 20 stretches over 60 min (ruling 4)
  l_ref: float = L_REF_M        # the pod's running reference outward distance (stored with the mounting)
  n_off_centre: int = 0         # stored stretches whose centroid is > 1.0 m from l_ref (not used)
  n_windows: int = 0            # separate ten-minute windows of the accepted stretches
  span_s: float = 0.0           # time spanned by the accepted stretches
  speed_span: float = 0.0       # span of the accepted stretches' mean speeds, m/s
  rise_ok: bool = False
  floor_m: float = PUBLISHED_FLOOR_STAGE0_M


def published_sigma(sigma_stat, sv_sigma, h=H_NOMINAL_M, stage=0, systematic=SYSTEMATIC_M, load=LOAD_M):
  """16.13 ruling 6: sqrt(statistical^2 + systematic^2 + load^2 + (h x speed-scale sigma)^2), floored at 0.10 m in stage 0 and 0.05 m in stage 1
  (the stage-1 floor is only for a recorded pod-drive result; never 0.045).  HF4 owns publication."""
  floor = PUBLISHED_FLOOR_STAGE1_M if stage >= 1 else PUBLISHED_FLOOR_STAGE0_M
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
    """the gate's test: a FREE fit of the own speed on the ratios -> q, sigma_q, number of held tracks.  The noise is the stretch's own ratio
    scatter about the line, not below 0.05 (never used as the estimate)"""
    _c, q, m = self._line(s, v)
    if m.sum() < 6:
      return float(q), float("inf"), int(m.sum())
    x = 1.0 / v[m]
    sxx = float(((x - x.mean()) ** 2).sum())
    if sxx < 1e-8:                                                   # no spread of 1 / v: the own speed cannot be told from the scale
      return float(q), float("inf"), int(m.sum())
    X = np.stack([np.ones(m.sum()), -x], 1)
    (c, q), *_ = np.linalg.lstsq(X, s[m], rcond=None)
    res = s[m] - X @ np.array([c, q])
    noise = max(1.4826 * float(np.median(np.abs(res - np.median(res)))), Q_TEST_NOISE)
    return float(q), float(noise / math.sqrt(sxx)), int(m.sum())

  def _context(self, rec):
    """ego-speed context of a stretch from its records: mean moving speed, share of time standing (< 0.3 m/s), number of standing episodes"""
    ok = (rec.pod == self.cfg.pod_index) & np.isfinite(rec.t) & np.isfinite(rec.speed)
    if not ok.any():
      return 0.0, 0.0, 0
    tk = np.round(rec.t[ok] / 0.1).astype(np.int64)
    u, inv = np.unique(tk, return_inverse=True)
    sp = np.bincount(inv, weights=rec.speed[ok]) / np.maximum(np.bincount(inv), 1)
    stand = sp < STOP_SPEED
    moving = ~stand
    v_mean = float(sp[moving].mean()) if moving.any() else 0.0
    stand_frac = float(stand.mean())
    # standing episodes: runs of standing samples, a gap under 1 s between two standing samples does not split one
    n, last = 0, None
    for k in np.flatnonzero(stand):
      if last is None or u[k] - u[last] > 10:
        n += 1
      last = k
    return v_mean, stand_frac, n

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

  def _initial(self, d):
    """first look at the prior height (wide window) -> starting height, own speed, or None"""
    cfg = self.cfg
    x = self.mean[:self.nf].copy()
    x[1:] = 0.0
    wide = self.mean[0] / SUSPECT_RANGE_M[0]                         # the prior height may be as wrong as the suspect range allows
    c = self._select(x, d, wide)
    if c.ntr < 6:
      return None, c
    s, _g = self._sg(x, d, c)
    cc, q0, _m = self._line(s, c.v)
    x[0] = self.mean[0] / min(max(cc, 0.3), 3.0)
    return self._clip(x), q0 / max(cc, 0.3)

  def _resolved(self, rec):
    """the closing criterion (16.13 ruling 3) on a growing set of records: -> (resolved, sigma_q, number of held tracks).  The FREE fit of the
    own speed after one look at the prior height (as the stretch fit starts); noise = the set's own ratio scatter, not below 0.05"""
    d = self._prep(rec, self.cfg.rpy)
    if d is None:
      return False, float("inf"), 0
    x, _q = self._initial(d)
    if x is None:
      return False, float("inf"), 0
    c = self._select(x, d)
    if c.ntr < 6:
      return False, float("inf"), 0
    s, _g = self._sg(x, d, c)
    _qf, sg, nh = self._free_q(s, c.v)
    return bool(nh >= STRETCH_CLOSE_TRACKS and sg <= STRETCH_CLOSE_QSIGMA), float(sg), int(nh)

  def _fit_stretch(self, rec, rpy):
    cfg = self.cfg
    legacy = cfg.legacy_4_11
    nf = self.nf
    d = self._prep(rec, rpy)
    if d is None:
      return self._empty("no_records", rpy=rpy)
    t0, t1 = float(d.t.min()), float(d.t.max())
    x, q = self._initial(d)
    if x is None:
      return self._empty("few_eligible_tracks", t0, t1, 0, rpy)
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
      cen = float(c.l[inl].mean())
      rs = (s - 1.0 + q / c.v) / H_NOISE
      rg = g / G_NOISE
      ni = int(inl.sum())
      # Only the legacy 4.11 mode fits with the drift rows.  The drift g (a sideways drift of the re-projected track) measures where the
      # objects ARE (the direction of the track on the ground), which a structured range error bends; with the rotation fixed it carries almost
      # nothing about the height and in the simulator it pulled the height 12-22 cm low in one drive in forty (tail, 16.13 ruling 4).
      ng = ni if legacy else 0
      r0 = np.r_[rs[inl], rg[inl]] if legacy else rs[inl]
      J = np.zeros((ni + ng, nf + 1))
      for j in range(nf):
        xx = x.copy()
        xx[j] += self.step[j]
        s1, g1 = self._sg(xx, d, c)
        J[:ni, j] = ((s1 - 1.0 + q / c.v) / H_NOISE)[inl] - rs[inl]
        if legacy:
          J[ni:, j] = g1[inl] / G_NOISE - rg[inl]
      J[:, :nf] /= self.step[None, :]
      if not legacy:
        # A track's ratio scales with the candidate height AND carries its own error, so the finite-difference column ds/dh = s / h would be
        # correlated with the noise and bias a least squares low by about the ratio variance (seen in the simulator: -1 cm).  The model column
        # (1 - q / v) / h is noise-free: the same estimating equation, instruments free of the noise.
        J[:ni, 0] = ((1.0 - q / c.v[inl]) / x[0]) / H_NOISE
      J[:ni, nf] = (1.0 / c.v[inl]) / H_NOISE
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
    kscale = max(scatter, 0.005) / H_NOISE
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
    qf, qfs, _nh = self._free_q(s, c.v)
    v_mean, stand_frac, n_stops = self._context(rec)
    stored, reason = True, ""
    if legacy:
      if ni < STRETCH_MIN_FIT:
        stored, reason = False, "few_tracks"
      elif spread < STRETCH_MIN_SPREAD:
        stored, reason = False, "speed_not_spread"
      elif not conv_step <= CONVERGE_SIGMA * max(h_sig, 1e-3):
        stored, reason = False, "not_converged"
    else:
      if ni < STRETCH_CLOSE_TRACKS:
        stored, reason = False, "few_tracks"
      elif not qfs <= 1.15 * STRETCH_CLOSE_QSIGMA:                    # the closing criterion again, 15 % slack for the re-evaluation at the fitted height
        stored, reason = False, "speed_not_resolved"
      elif not conv_step <= CONVERGE_SIGMA * max(h_sig, 1e-3):
        stored, reason = False, "not_converged"
      elif share < STRETCH_MIN_SHARE:
        stored, reason = False, "share_low"
      elif not abs(qf) < Q_GATE_MS:                                   # FIXED: never widened by the fit's own uncertainty (hole A)
        stored, reason = False, "queue_suspect"
      elif stand_frac > STAND_FRAC_MAX:
        stored, reason = False, "stand_often"
      elif n_stops > STOPS_MAX:
        stored, reason = False, "stop_and_go"
      elif v_mean < MOVING_MEAN_MIN:
        stored, reason = False, "slow_moving"
    return StretchEq(self.names, lam, eta, xk, h_final, h_sig, float(q), q_sig, int(c.n_elig), ni, float(share), spread,
                     float(c.t0.min()), float(c.t1.max()), stored, reason, tuple(rpy), qf, qfs, cen, float(ni), scatter,
                     v_mean, stand_frac, int(n_stops))

  # ---------------- stretches of a record stream
  def split_stretches(self, rec):
    """records -> list of HRecords.  16.13 ruling 3: a stretch closes at the first track end where the FREE fit's own-speed sigma has fallen to
    0.16 m/s with >= 25 fitting tracks and >= 60 s; one not resolved after 10 minutes is cut there (and will be dropped by `fit_stretch`:
    `speed_not_resolved`); an unfinished tail is returned too (not stored the same way)."""
    ok = ((rec.pod == self.cfg.pod_index) & np.isfinite(rec.t) & np.isfinite(rec.speed) & np.isfinite(rec.yaw) & np.isfinite(rec.ray).all(1))
    sub = rec.take(ok)
    if len(sub) == 0:
      return []
    _u, inv = np.unique(sub.track, return_inverse=True)
    nt = int(inv.max()) + 1
    tend = np.full(nt, -np.inf)
    tbeg = np.full(nt, np.inf)
    np.maximum.at(tend, inv, sub.t)
    np.minimum.at(tbeg, inv, sub.t)
    order = np.argsort(tend, kind="stable")
    byt = np.argsort(inv, kind="stable")
    bounds = np.searchsorted(inv[byt], np.arange(nt + 1))
    legacy = self.cfg.legacy_4_11
    groups, cur, t_start, t_check = [], [], np.inf, -np.inf
    ticks = set()
    tick = np.round(sub.t / 0.1).astype(np.int64)
    drive = sub.speed > TRACK_MIN_SPEED
    for tid in order:
      rows = byt[bounds[tid]:bounds[tid + 1]]
      cur.append(tid)
      t_start = min(t_start, tbeg[tid])
      span = tend[tid] - t_start
      if legacy:                                                     # 4.11: 60 s of driving above 3 m/s and 40 tracks
        ticks.update(tick[rows][drive[rows]].tolist())
        if len(ticks) * 0.1 >= LEGACY_DRIVE_S and len(cur) >= LEGACY_MIN_TRACKS:
          groups.append(cur)
          cur, ticks, t_start = [], set(), np.inf
        continue
      if len(cur) >= STRETCH_CLOSE_TRACKS and span >= STRETCH_CLOSE_S and tend[tid] - t_check >= STRETCH_CHECK_S:
        t_check = tend[tid]
        idx = np.concatenate([byt[bounds[t]:bounds[t + 1]] for t in cur])
        if self._resolved(sub.take(idx))[0]:
          groups.append(cur)
          cur, t_start, t_check = [], np.inf, -np.inf
          continue
      if span >= STRETCH_DROP_S:
        groups.append(cur)                                           # not resolved after 10 minutes: cut, `fit_stretch` drops it
        cur, t_start, t_check = [], np.inf, -np.inf
    if cur:
      if legacy and groups and len(ticks) * 0.1 < LEGACY_DRIVE_S:
        groups[-1] += cur                                            # an incomplete tail joins the last stretch
      else:
        groups.append(cur)
    out = []
    for g in groups:
      idx = np.concatenate([byt[bounds[t]:bounds[t + 1]] for t in g])
      out.append(sub.take(np.sort(idx)))
    return out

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
  @staticmethod
  def _sigma_i(e):
    return max(e.height_sigma, SIGMA_FLOOR_M)

  @staticmethod
  def _wmedian(h, w):
    """weighted median (the first value whose cumulative weight reaches half)"""
    o = np.argsort(h, kind="stable")
    cw = np.cumsum(w[o])
    return float(h[o][int(np.searchsorted(cw, 0.5 * cw[-1]))])

  def _birge(self, h, s, mean):
    """Birge ratio R = sqrt(chi2 / (n - 1)) of the stored stretches (h, s) about `mean`; 1 below MIN_STRETCHES"""
    n = len(h)
    if n < MIN_STRETCHES:
      return 1.0
    return math.sqrt(float((np.square(h - mean) / np.square(s)).sum()) / (n - 1))

  def hold_back(self, stored, est=None):
    """the one-sided rule against the estimate (the weighted median of all stored stretches), recomputed at every update, order-free:
    a stretch more than 2 sigma ABOVE or 3 sigma BELOW is held back.  -> accepted, held back.  sigma_i^2 = own^2 + (0.01 h)^2 + (stat R)^2"""
    if not stored:
      return [], []
    h = np.array([e.height for e in stored])
    sg = np.array([self._sigma_i(e) for e in stored])
    est = self._wmedian(h, 1.0 / sg ** 2) if est is None else est
    r = max(1.0, self._birge(h, sg, est))
    stat = 1.0 / math.sqrt(float((1.0 / sg ** 2).sum()))
    sd = np.sqrt(sg ** 2 + (BETWEEN_RATIO * est) ** 2 + (stat * r) ** 2)
    dz = h - est
    held = (dz > HOLD_UP_SIGMA * sd) | (dz < -HOLD_DOWN_SIGMA * sd)
    return [e for e, k in zip(stored, held) if not k], [e for e, k in zip(stored, held) if k]

  def reference_distance(self, eqs):
    """the pod's L_REF: the n_fit-weighted running centroid of the stored stretches' track distances, limited to 2.5-5.5 m"""
    st = [e for e in eqs if e.stored]
    if not st:
      return float(min(max(self.cfg.l_ref, L_REF_MIN_M), L_REF_MAX_M))
    w = np.array([max(e.n_fit, 1) for e in st], float)
    c = float((w * np.array([e.l_centroid for e in st])).sum() / w.sum())
    return float(min(max(c, L_REF_MIN_M), L_REF_MAX_M))

  def accumulate(self, eqs):
    """stored stretch equations -> x, cov, accepted, held back, Birge ratio (non-legacy: `x[0]` the weighted median of all stored stretches of the
    pod whose centroid is within 1.0 m of its L_REF; the prior counts in the median until the estimate is valid; legacy 4.11: a plain sum)."""
    stored = [e for e in eqs if e.stored]
    Lam = self.prec.copy()
    eta = self.prec @ self.mean
    if self.cfg.legacy_4_11:
      for e in stored:
        Lam += e.lam
        eta += e.eta
      cov = np.linalg.inv(Lam)
      return cov @ eta, cov, stored, [], 1.0
    lref = self.reference_distance(eqs)
    on = [e for e in stored if abs(e.l_centroid - lref) <= L_CENTROID_TOL_M]
    x = self.mean.copy()
    cov = np.linalg.inv(self.prec)
    if not on:
      return x, cov, [], [], 1.0
    h = np.array([e.height for e in on])
    sg = np.array([self._sigma_i(e) for e in on])
    w = 1.0 / sg ** 2
    valid_now = self._valid_counts(self.hold_back(on)[0])[0]
    if not valid_now:                                                # the prior leaves the accumulation once the estimate is valid
      h = np.r_[h, self.mean[0]]
      w = np.r_[w, 1.0 / self.cfg.pod.h_std ** 2]
    est = self._wmedian(h, w)
    acc, held = self.hold_back(on, est)
    r = max(1.0, self._birge(np.array([e.height for e in on]), sg, est))
    stat = 1.0 / math.sqrt(float(sum(1.0 / self._sigma_i(e) ** 2 for e in acc))) if acc else self.cfg.pod.h_std
    x[0] = est
    cov = cov.copy()
    cov[0, 0] = (stat * r) ** 2 + (BETWEEN_RATIO * est) ** 2
    return x, cov, acc, held, r

  @staticmethod
  def _valid_counts(acc):
    """-> (valid by evidence, windows, span s, speed span m/s): >= 8 stretches, >= 3 separate ten-minute windows, >= 30 min, speeds spanning 3 m/s"""
    if not acc:
      return False, 0, 0.0, 0.0
    wins = len({int(0.5 * (e.t0 + e.t1) // WINDOW_S) for e in acc})
    span = float(max(e.t1 for e in acc) - min(e.t0 for e in acc))
    vs = [e.v_mean for e in acc]
    sp = float(max(vs) - min(vs))
    ok = len(acc) >= VALID_MIN_STRETCHES and wins >= VALID_MIN_WINDOWS and span >= VALID_MIN_SPAN_S and sp >= VALID_MIN_SPEED_SPAN
    return bool(ok), wins, span, sp

  def result(self, eqs, solve_ms=0.0, calibrated=True):
    legacy = self.cfg.legacy_4_11
    x, cov, acc, held, r = self.accumulate(eqs)
    notst = [e for e in eqs if not e.stored]
    sh = float(math.sqrt(max(cov[0, 0], 0.0)))
    sstat = sh * (1.0 if legacy else 1.0)                           # non-legacy: the Birge ratio and the between-stretch term are already in cov
    h = float(x[0]) if acc else float(self.mean[0])
    sv_part = (H_NOMINAL_M if legacy else (h if acc else H_NOMINAL_M)) * self.cfg.speed_std
    lref = self.reference_distance(eqs)
    n_off = sum(1 for e in eqs if e.stored) - len(acc) - len(held) if not legacy else 0
    ok_ev, nwin, span, spsp = self._valid_counts(acc) if not legacy else (len(acc) >= MIN_STRETCHES, 0, 0.0, 0.0)
    reason = ""
    if not calibrated:
      reason = "not_calibrated"
    elif not acc:
      reasons = [e.reason for e in eqs if not e.stored and e.reason] or ["no_records"]
      reason = max(set(reasons), key=reasons.count)
    elif not ok_ev:
      reason = "few_stretches"
    formula = math.sqrt(sstat ** 2 + SYSTEMATIC_M ** 2 + LOAD_M ** 2 + sv_part ** 2)
    floor = PUBLISHED_FLOOR_STAGE1_M if self.cfg.stage >= 1 else PUBLISHED_FLOOR_STAGE0_M
    if acc and calibrated and ok_ev:
      pub = published_sigma(sstat, self.cfg.speed_std, h if not legacy else H_NOMINAL_M, self.cfg.stage)
    else:
      pub = float(self.cfg.pod.h_std)
    if legacy:
      pub = math.sqrt(sstat ** 2 + sv_part ** 2)
    st = math.sqrt(sstat ** 2 + sv_part ** 2)                  # the estimate's own uncertainty: the systematic term is no reason to doubt a mounting
    suspect = bool(acc and not (SUSPECT_RANGE_M[0] <= h - 2 * st and h + 2 * st <= SUSPECT_RANGE_M[1]))
    valid = bool(acc and calibrated and ok_ev and (legacy or formula <= self.cfg.valid_max_sigma_m))
    if acc and calibrated and ok_ev and not valid and not reason:
      reason = "sigma_high"
    ref = self.cfg.h_pub_ref if self.cfg.h_pub_ref > 0 else float(self.mean[0])
    rise_ok = bool(len(acc) >= RISE_MIN_STRETCHES and span >= RISE_MIN_SPAN_S)
    h_pub = h if valid else ref
    if valid and h > ref and not rise_ok:
      h_pub = ref                                                    # a rise needs 20 stretches over 60 minutes; a fall needs only the 8
    return HeightResult(h, sstat, math.sqrt(sstat ** 2 + sv_part ** 2), sv_part, pub, r, valid, reason, suspect, len(acc), len(held), len(notst),
                        int(sum(e.n_fit for e in acc)), float(np.mean([e.accepted_share for e in acc])) if acc else 0.0,
                        self.names, x, cov, tuple(eqs), solve_ms, (), calibrated, float(h_pub), lref, int(n_off), int(nwin), float(span),
                        float(spsp), rise_ok, float(floor))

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
