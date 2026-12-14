"""Per-object Kalman filter in the ego (vehicle) frame, ego-motion compensated, with a ground-plane bias state.

Extracted unchanged (numerics) from npu/track/kalman.py of the research tree.

Vehicle frame: x forward, y left, origin fixed to the car; it moves with the car.
State x = [px, py, vx, vy, b]:
  p   position relative to the ego vehicle
  v   velocity OVER GROUND (absolute) in the current vehicle axes
  b   effective road-plane pitch error (rad) on the line of sight to this object (first-order Gauss-Markov,
      sigma B_SIGMA, time constant B_TAU); a measurement from a different camera has an independent bias, see
      reset_bias().
Measurement: z = p + hb * b + w, hb = u r^2 / h (u: unit ray from the camera, r: camera range, h: camera height),
hb = 0 for estimates that do not use the plane height (size-prior footprint fit); w white with R_white.

Ego motion between two filter times is an `EgoMotion(dt, dx, dy, dpsi)` = displacement and yaw change of the vehicle
frame, expressed in the OLD frame.
Prediction:  p' = R(dpsi)^T (p + v dt - d),  v' = R(dpsi)^T v,  b' = exp(-dt / B_TAU) b.
"""
import math

import numpy as np

# 2-sigma = physical limit (m/s^2): (longitudinal, lateral), class ids as the detector
ACC_LIMITS = {0: (4.0, 3.0), 1: (2.5, 2.0), 2: (4.0, 3.0), 3: (2.0, 2.0), 4: (4.0, 3.0)}
VMAX = {0: 60.0, 1: 40.0, 2: 40.0, 3: 4.0, 4: 40.0}   # m/s over ground: "no teleporting"
HIGHWAY = 20.0                                           # m/s: above this the lateral limit shrinks to LAT_HIGHWAY
LAT_HIGHWAY = 1.5
B_SIGMA = 0.009        # rad (0.5 deg)
B_TAU = 3.0            # s
NX = 5


SIG_YAW_RATE_DEFAULT = math.radians(0.3)

# Process noise is a RATE (variance per second of elapsed time), exactly discretised, so that the noise added over an interval does not depend on
# how many predict steps the interval is cut into (docs/POD_TRACKER_NOISE.md 3).  Every tuned noise constant of the research (acceleration limits,
# ego speed / yaw-rate sigmas, rectangle `sw`, `SIG_A`) was tuned with 5 cameras at ~50 predict steps per second, each adding `(s dt)^2`; the variance
# per second of that arrangement is s^2 x K0, K0 = sum(dt^2) / sum(dt) = 0.02007 s (measured on the research fixture).  Rate = s^2 x NOISE_REF_S.
NOISE_REF_S = 0.02007
REF_CYCLE_S = 0.1      # the research cycle (one PandaSet frame): rates tied to a cycle are scaled by dt_cycle / REF_CYCLE_S


class EgoMotion:
  def __init__(self, dt, dx, dy, dpsi, speed=None, yaw_rate=None, sig_speed=0.1, sig_yaw_rate=SIG_YAW_RATE_DEFAULT):
    self.dt, self.dx, self.dy, self.dpsi = float(dt), float(dx), float(dy), float(dpsi)
    self.speed = math.hypot(dx, dy) / dt if speed is None and dt > 0 else (speed or 0.0)
    self.yaw_rate = dpsi / dt if yaw_rate is None and dt > 0 else (yaw_rate or 0.0)
    self.q_d = max(sig_speed, 0.01 * self.speed) ** 2 * NOISE_REF_S   # CAN speed ~1 %: translation variance rate, m^2/s
    self.q_e = sig_yaw_rate ** 2 * NOISE_REF_S                         # yaw variance rate, rad^2/s

  @staticmethod
  def from_can_imu(speed, yaw_rate, dt, **kw):
    """Product interface: CAN speed (m/s) + IMU yaw rate (rad/s), constant-turn arc over dt."""
    dpsi = yaw_rate * dt
    s = speed * dt
    return EgoMotion(dt, s * math.cos(dpsi / 2), s * math.sin(dpsi / 2), dpsi, speed, yaw_rate, **kw)

  @staticmethod
  def from_poses(T0, T1, dt, **kw):
    """T0, T1: 3x3 2D homogeneous vehicle poses (vehicle -> world) at the two times."""
    D = np.linalg.inv(T0) @ T1
    return EgoMotion(dt, D[0, 2], D[1, 2], math.atan2(D[1, 0], D[0, 0]), **kw)

  def velocity(self):
    """ego velocity over ground (vx, vy) in the vehicle frame and yaw rate."""
    return np.array([self.speed, 0.0]), self.yaw_rate


def solve2(S, y):
  """S^-1 y for a 2x2 matrix (closed form, as in the C++ port)."""
  det = S[0, 0] * S[1, 1] - S[0, 1] * S[1, 0]
  return np.array([S[1, 1] * y[0] - S[0, 1] * y[1], -S[1, 0] * y[0] + S[0, 0] * y[1]]) / det


def inv2(S):
  det = S[0, 0] * S[1, 1] - S[0, 1] * S[1, 0]
  return np.array([[S[1, 1], -S[0, 1]], [-S[1, 0], S[0, 0]]]) / det


def rot(a):
  c, s = math.cos(a), math.sin(a)
  return np.array([[c, -s], [s, c]])


def bias_col(p, cam_v, h):
  """d z / d b for a plane-height measurement at p seen from the camera at cam_v (vehicle frame)."""
  d = np.asarray(p, float) - cam_v
  r = math.hypot(d[0], d[1])
  if r < 1e-3:
    return np.zeros(2)
  return d * (r / h)   # u * r^2 / h


class KF:
  def __init__(self, z, R, hb, cls, v0=None, sig_v0=(12.0, 3.0)):
    """z, R, hb: first measurement (vehicle frame, white covariance, bias column).  v0: prior absolute
    velocity; sig_v0: (along x, along y) prior std."""
    self.cls = int(cls)
    self.x = np.zeros(NX)
    self.x[:2] = z
    if v0 is not None:
      self.x[2:4] = v0
    self.P = np.zeros((NX, NX))
    sb2 = B_SIGMA ** 2
    self.P[:2, :2] = R + sb2 * np.outer(hb, hb)
    self.P[:2, 4] = self.P[4, :2] = -sb2 * hb   # p0 = z - hb b
    self.P[2, 2], self.P[3, 3] = sig_v0[0] ** 2, sig_v0[1] ** 2
    self.P[4, 4] = sb2
    self.src = None
    self.q_scale = 1.0

  def reset_bias(self):
    """a measurement source with an independent plane bias: marginalise b and start a fresh one."""
    self.x[4] = 0.0
    self.P[4, :] = 0.0
    self.P[:, 4] = 0.0
    self.P[4, 4] = B_SIGMA ** 2

  @property
  def pos(self):
    return self.x[:2]

  @property
  def vel(self):
    return self.x[2:4]

  def acc_sigma(self):
    lon, lat = ACC_LIMITS.get(self.cls, (4.0, 3.0))
    sp = math.hypot(self.x[2], self.x[3])
    if sp > HIGHWAY:
      lat = min(lat, LAT_HIGHWAY)
    return lon / 2, lat / 2, sp

  def Sa(self):
    """acceleration variance matrix (m^2/s^4, before the NOISE_REF_S factor) in the current vehicle axes."""
    slon, slat, _sp = self.acc_sigma()
    if _sp > 2.0 and self.P[2, 2] + self.P[3, 3] < 4.0:   # heading known: anisotropic
      h = math.atan2(self.x[3], self.x[2])
      Rh = rot(h)
      return Rh @ np.diag([slon ** 2, slat ** 2]) @ Rh.T
    return np.eye(2) * max(slon, slat) ** 2

  def predict(self, ego):
    dt = ego.dt
    if dt <= 0:
      return
    Rt = rot(-ego.dpsi)
    F = np.zeros((NX, NX))
    F[:2, :2] = Rt
    F[:2, 2:4] = Rt * dt
    F[2:4, 2:4] = Rt
    a = math.exp(-dt / B_TAU)
    F[4, 4] = a
    q = self.x[:2] + self.x[2:4] * dt - np.array([ego.dx, ego.dy])
    Sq = self.Sa() * (NOISE_REF_S * self.q_scale)       # white-acceleration spectral density, old axes
    Sq = Rt @ Sq @ Rt.T                                   # ... in the new axes (the ego rotation only)
    self.x = np.r_[Rt @ q, Rt @ self.x[2:4], a * self.x[4]]
    self.P = F @ self.P @ F.T
    # exact discretisation of white acceleration over dt: Q(a + b) = F(b) Q(a) F(b)^T + Q(b)
    self.P[:2, :2] += Sq * (dt ** 3 / 3.0)
    self.P[:2, 2:4] += Sq * (dt ** 2 / 2.0)
    self.P[2:4, :2] += Sq * (dt ** 2 / 2.0)
    self.P[2:4, 2:4] += Sq * dt
    self.P[4, 4] += B_SIGMA ** 2 * (1 - a * a)
    # ego-motion uncertainty as random walks: translation (q_d, m^2/s) and rotation (q_e, rad^2/s, grows with range)
    J = np.array([self.x[1], -self.x[0], self.x[3], -self.x[2]])
    self.P[:4, :4] += (ego.q_e * dt) * np.outer(J, J)
    self.P[0, 0] += ego.q_d * dt
    self.P[1, 1] += ego.q_d * dt
    self.clamp_speed()

  def unpredict(self, ego):
    """Out-of-sequence retrodiction (docs/POD_TRACKER_LATENCY_ONE_STATE.md 2.3): the state `ego.dt` BEFORE the present one, for the ego motion `ego` of that
    interval (so that `predict(ego)` of the result gives the present state back).  Mean: the exact inverse of the motion model.  Covariance:
    P_m = F^-1 (P - Q) F^-T with Q the process noise `predict` adds, evaluated at the retrodicted state; when P - Q is not positive definite
    (the track was updated in the interval, so less than Q has accumulated) P_m = F^-1 P F^-T, which is too large: the safe side.
    Not exact where the process noise depends on the state or the speed clamp acted; used only for tracks that cannot be restored from a snapshot."""
    dt = ego.dt
    if dt <= 0:
      return
    Rt = rot(-ego.dpsi)
    R = Rt.T
    a = math.exp(-dt / B_TAU)
    v = R @ self.x[2:4]
    p = R @ self.x[:2] + np.array([ego.dx, ego.dy]) - v * dt
    xm = np.r_[p, v, self.x[4] / a]
    F = np.zeros((NX, NX))
    F[:2, :2] = Rt
    F[:2, 2:4] = Rt * dt
    F[2:4, 2:4] = Rt
    F[4, 4] = a
    Fi = np.linalg.inv(F)
    Pf = Fi @ self.P @ Fi.T                     # too large by Q: the fallback
    tmp = KF.__new__(KF)
    tmp.__dict__.update(self.__dict__)
    tmp.x, tmp.P = xm.copy(), Pf.copy()
    tmp.predict(ego)
    Q = tmp.P - F @ Pf @ F.T                    # what predict adds at the retrodicted state
    Pm = Fi @ (self.P - Q) @ Fi.T
    Pm = 0.5 * (Pm + Pm.T)
    try:
      np.linalg.cholesky(Pm)
    except np.linalg.LinAlgError:
      Pm = Pf
    self.x, self.P = xm, Pm

  def clamp_speed(self):
    vm = VMAX.get(self.cls, 60.0)
    sp = math.hypot(self.x[2], self.x[3])
    if sp > vm:
      self.x[2:4] *= vm / sp

  def _H(self, hb):
    H = np.zeros((2, NX))
    H[0, 0] = H[1, 1] = 1.0
    H[:, 4] = hb
    return H

  def innovation(self, z, R, hb):
    H = self._H(hb)
    y = np.asarray(z) - H @ self.x
    S = H @ self.P @ H.T + R
    return y, S, H

  def mahalanobis(self, z, R, hb):
    y, S, _ = self.innovation(z, R, hb)
    return float(y @ solve2(S, y))

  def implied_accel(self, z, R, hb, dt_since_update):
    """Smallest acceleration (m/s^2) consistent with the measurement after removing a 3-sigma allowance of
    the innovation covariance; used to reject physically impossible associations."""
    y, S, _ = self.innovation(z, R, hb)
    d = math.hypot(*y)
    if d < 1e-6:
      return 0.0
    u = y / d
    excess = max(0.0, d - 3.0 * math.sqrt(u @ S @ u))
    t = max(dt_since_update, 0.05)
    return 2.0 * excess / (t * t)

  def update(self, z, R, hb, robust_d2=9.21, floor=0.0):
    """floor: the position covariance is kept >= floor^2 * R."""
    y, S, H = self.innovation(z, R, hb)
    d2 = float(y @ solve2(S, y))
    if d2 > robust_d2:              # heavy-tailed measurement error: inflate R (Student-t / Huber-like)
      R = R * (d2 / robust_d2)
      S = H @ self.P @ H.T + R
    K = self.P @ H.T @ inv2(S)
    self.x = self.x + K @ y
    I_KH = np.eye(NX) - K @ H
    self.P = I_KH @ self.P @ I_KH.T + K @ R @ K.T   # Joseph form
    if floor > 0:
      ev, V = np.linalg.eigh(R)
      for k in range(2):
        u = V[:, k]
        need = floor * floor * ev[k] - u @ self.P[:2, :2] @ u
        if need > 0:
          self.P[:2, :2] += need * np.outer(u, u)
    self.clamp_speed()
    return d2

  # ---------------------------------------------------------------- derived quantities
  def relative(self, ego_v, yaw_rate):
    """relative velocity of the target seen from the moving vehicle frame (what range rate measures)."""
    p, v = self.x[:2], self.x[2:4]
    vf = np.array([ego_v[0] - yaw_rate * p[1], ego_v[1] + yaw_rate * p[0]])
    return v - vf

  def range_rate(self, ego_v, yaw_rate, sig_ego_v=0.1, P4=None):
    """range r (m), range rate rdot (m/s, < 0 closing) with 1-sigma each, and time-to-contact (s) with 1-sigma
    (inf when not closing).  Range from the vehicle reference point to the footprint centre."""
    p = self.x[:2]
    r = max(1e-3, math.hypot(*p))
    u = p / r
    vr = self.relative(ego_v, yaw_rate)
    rd = float(u @ vr)
    P4 = self.P[:4, :4] if P4 is None else P4
    Jr = np.r_[u, 0.0, 0.0]
    dudp = (np.eye(2) - np.outer(u, u)) / r
    w = yaw_rate
    dvr_dp = np.array([[0.0, w], [-w, 0.0]])
    Jrd = np.r_[dudp @ vr + dvr_dp.T @ u, u]
    sr = math.sqrt(max(0.0, Jr @ P4 @ Jr))
    srd = math.sqrt(max(0.0, Jrd @ P4 @ Jrd + (u[0] * sig_ego_v) ** 2))
    if rd < -0.1:
      ttc = -r / rd
      sttc = ttc * math.sqrt((sr / r) ** 2 + (srd / rd) ** 2)
    else:
      ttc, sttc = math.inf, math.inf
    return r, sr, rd, srd, ttc, sttc
