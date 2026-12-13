"""Online per-camera road-plane orientation (pitch / roll) from the tracked scene + an IMU prior.
Extracted unchanged from npu/track/plane_state.py.

The fixed per-camera plane (n0, h) is wrong by a small, slowly varying rotation omega = a * rt + b * fw (a: pitch
about the camera's right axis, b: roll about its forward axis): body pitch / roll relative to the road (what an IMU
sees against its running mean) plus the road surface itself.

  omega = omega_imu (input, every batch) + w (state, 2-D first-order Gauss-Markov, sigma SIG, time constant TAU)

Optional third state dh (SIG_H): the road is a parallel offset from the fixed plane (dip / crest, ego suspension).
Observations: vehicles whose footprint corners are in the image are fitted with the class-size rectangle with FREE
height (measurement.fit_rect_img), i.e. their depth comes from the size prior, not from the plane.  The fitted centre
c should lie on the true road:  (n0 + omega x n0) . c = h  ->  y = n0 . c - h = -omega . (n0 x c)
All objects of one camera share the state.  numpy only, 2x2 algebra.
"""
import math

import numpy as np

SIG = (0.0073, 0.005)     # rad: prior pitch / roll error
SIG_H = 0.15              # m: prior plane-offset (camera height / road crown) error; 0 disables the height state

TAU = 3.0                 # s
SIG_Y = 0.20              # m
R_OBS = (6.0, 40.0)       # m: plane range of objects used as observations
GATE = 9.0                # chi2(1) gate on an observation


class CamPlaneEstimator:
  def __init__(self, n0, h, rt, fw):
    self.n0 = np.asarray(n0, float)
    self.h = float(h)
    self.rt, self.fw = np.asarray(rt, float), np.asarray(fw, float)
    self.w = np.zeros(3)                      # pitch, roll (rad), plane offset dh (m): n.p = h + dh
    self.Q0 = np.diag([SIG[0] ** 2, SIG[1] ** 2, max(SIG_H, 1e-6) ** 2])
    self.P = self.Q0.copy()
    self.t = None
    self.omega_imu = np.zeros(2)
    self.n_obs = 0

  def predict(self, t):
    if self.t is not None and t > self.t:
      a = math.exp(-(t - self.t) / TAU)
      self.w *= a
      self.P = a * a * self.P + (1 - a * a) * self.Q0
    self.t = t

  def set_imu(self, omega_imu):
    self.omega_imu = np.asarray(omega_imu, float)

  def observe(self, c):
    """c: fitted 3D footprint centre (camera frame) of one object, from the size prior."""
    c = np.asarray(c, float)
    r = math.hypot(c @ self.rt, c @ self.fw)
    if not (R_OBS[0] <= r <= R_OBS[1]):
      return False
    x = np.cross(self.n0, c)
    H = np.array([-(self.rt @ x), -(self.fw @ x), 1.0 if SIG_H > 0 else 0.0])
    y = (self.n0 @ c - self.h) - H[:2] @ self.omega_imu
    inn = y - H @ self.w
    S = H @ self.P @ H + SIG_Y ** 2
    if inn * inn / S > GATE:
      return False
    K = self.P @ H / S
    self.w = self.w + K * inn
    self.P = self.P - np.outer(K, H @ self.P)
    self.n_obs += 1
    return True

  def rebase(self, n0, h, rt, fw):
    """The pod did not move (REFINE): keep the estimated plane (`normal()`, `height()`) and express it against the new nominal
    plane n0, h and basis rt, fw (first order in the change; the basis turn inside P is ignored).  P, t, n_obs, omega_imu kept."""
    n0 = np.asarray(n0, float)
    rt, fw = np.asarray(rt, float), np.asarray(fw, float)
    if float(h) == self.h and np.array_equal(n0, self.n0) and np.array_equal(rt, self.rt) and np.array_equal(fw, self.fw):
      return                                       # the nominal plane did not change: nothing to re-express
    n, h_est = self.normal(), self.height()
    om = np.cross(n0, n - n0)
    self.w[0] = om @ rt - self.omega_imu[0]
    self.w[1] = om @ fw - self.omega_imu[1]
    self.w[2] = h_est - float(h)
    self.n0, self.h, self.rt, self.fw = n0, float(h), rt, fw

  def omega(self):
    return self.omega_imu + self.w[:2]

  def height(self):
    return self.h + self.w[2]

  def normal(self):
    o = self.omega()
    om = o[0] * self.rt + o[1] * self.fw
    n = self.n0 + np.cross(om, self.n0)
    return n / np.linalg.norm(n)

  def pitch_sigma(self):
    return math.sqrt(max(self.P[0, 0], 0.0))


def imu_omega(g_now, g_mean, rt, fw):
  """IMU prior: rotation of the gravity direction in the camera frame against its trailing mean = body attitude
  change relative to the (assumed constant over the window) road; projected on (pitch, roll)."""
  g0 = np.asarray(g_mean, float) / np.linalg.norm(g_mean)
  om = np.cross(g0, np.asarray(g_now, float))
  return np.array([om @ rt, om @ fw])
