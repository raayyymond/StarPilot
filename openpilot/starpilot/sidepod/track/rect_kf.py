"""Temporal BEV rectangle filter (one per vehicle track).  Extracted from npu/bevtrack/exp_track_oracle.py (class
RectKF); the module-global CFG dict became a `RectKFConfig`, the class-prior table a constructor argument.

State per car (vehicle BEV frame):  x = [x, y, psi, L, W, dh, v]   v = speed over ground along the heading
Prediction (ego motion d, dpsi between image times):  p' = R(-dpsi) (p + v dt (cos psi, sin psi) - d), psi' = psi - dpsi
Update: iterated EKF on the keypoint residuals of rect_fit.py (the prediction is the prior of the fit).
"""
import math
from dataclasses import dataclass

import numpy as np

from . import rect_fit as RF
from .kalman import NOISE_REF_S

SIG_A = 2.0          # m/s^2 white acceleration along the heading
SIG_V0 = 10.0        # m/s prior on the speed at track start
Q_POS = 0.05         # m / sqrt(s) model slack
Q_SIZE = 0.01        # m / sqrt(s)
TAU_DH = 3.0         # s


@dataclass
class RectKFConfig:
  """RECT_CFG of rect_track.py (research configuration of record, RESEARCH_LOG E9 / E23: sig_scale 3.0 = the keypoint
  noise inflated x3, size_anchor 0.3 = weak class-size anchor in every update, no road-height state)."""
  fixed_size: bool = False
  no_dh: bool = True
  sig_scale: float = 3.0
  size_anchor: float = 0.3


def wrap(a):
  return (a + math.pi) % (2 * math.pi) - math.pi


class RectKF:
  def __init__(self, s6, P6, v0, cfg=None, prior=None):
    self.cfg = cfg or RectKFConfig()
    self.prior = RF.PRIOR if prior is None else prior
    self.x = np.r_[s6, v0]
    self.P = np.zeros((7, 7))
    self.P[:6, :6] = P6
    self.P[6, 6] = SIG_V0 ** 2
    self.n = 1

  @staticmethod
  def f(x, dt, d, dpsi):
    c, s = math.cos(-dpsi), math.sin(-dpsi)
    q = x[:2] + x[6] * dt * np.array([math.cos(x[2]), math.sin(x[2])]) - d
    y = x.copy()
    y[0], y[1] = c * q[0] - s * q[1], s * q[0] + c * q[1]
    y[2] = x[2] - dpsi
    y[5] = x[5] * math.exp(-dt / TAU_DH)
    return y

  def predict(self, dt, d, dpsi, cam_xy=None):
    if dt <= 0:
      return
    x0 = self.x
    y0 = self.f(x0, dt, d, dpsi)
    F = np.empty((7, 7))
    for k in range(7):
      e = np.zeros(7)
      e[k] = 1e-5
      F[:, k] = (self.f(x0 + e, dt, d, dpsi) - y0) / 1e-5
    P = F @ self.P @ F.T
    v = abs(x0[6])
    sw = min(0.25, 0.02 + 0.02 * v)
    a = math.exp(-dt / TAU_DH)
    r = float(np.hypot(*y0[:2]))
    P[0, 0] += Q_POS ** 2 * dt
    P[1, 1] += Q_POS ** 2 * dt
    # heading and speed random walks, exactly discretised with their coupling into the position (the heading error turns the velocity
    # across the track, the speed error moves along it): Q(a + b) = F(b) Q(a) F(b)^T + Q(b)   (docs/POD_TRACKER_NOISE.md 3, S4 / S5)
    psi = y0[2]
    u = np.array([math.cos(psi), math.sin(psi)])
    n = np.array([-math.sin(psi), math.cos(psi)])
    vs = x0[6]
    q_psi = sw * sw * NOISE_REF_S
    P[2, 2] += q_psi * dt
    P[:2, 2] += n * (vs * q_psi * dt ** 2 / 2.0)
    P[2, :2] += n * (vs * q_psi * dt ** 2 / 2.0)
    P[:2, :2] += np.outer(n, n) * (vs * vs * q_psi * dt ** 3 / 3.0)
    if not self.cfg.fixed_size:
      P[3, 3] += Q_SIZE ** 2 * dt
      P[4, 4] += Q_SIZE ** 2 * dt
    if not self.cfg.no_dh:
      P[5, 5] += RF.sig_dh(r) ** 2 * (1 - a * a)
    q_v = SIG_A * SIG_A * NOISE_REF_S
    P[6, 6] += q_v * dt
    P[:2, 6] += u * (q_v * dt ** 2 / 2.0)
    P[6, :2] += u * (q_v * dt ** 2 / 2.0)
    P[:2, :2] += np.outer(u, u) * (q_v * dt ** 3 / 3.0)
    self.x, self.P = y0, P
    self.x[2] = wrap(self.x[2])

  def unpredict(self, dt, d, dpsi):
    """Out-of-sequence retrodiction: the state `dt` before the present one (ego motion d, dpsi over that interval): see KF.unpredict.  Mean by the
    exact inverse of `f`; covariance P_m = F^-1 (P - Q) F^-T, falling back to F^-1 P F^-T when P - Q is not positive definite."""
    if dt <= 0:
      return
    y = self.x
    c, s = math.cos(dpsi), math.sin(dpsi)
    q = np.array([c * y[0] - s * y[1], s * y[0] + c * y[1]])             # R(dpsi) y
    psi = y[2] + dpsi
    xm = y.copy()
    xm[:2] = q + d - y[6] * dt * np.array([math.cos(psi), math.sin(psi)])
    xm[2] = wrap(psi)
    xm[5] = y[5] / math.exp(-dt / TAU_DH)
    F = np.empty((7, 7))
    y0 = self.f(xm, dt, d, dpsi)
    for k in range(7):
      e = np.zeros(7)
      e[k] = 1e-5
      F[:, k] = (self.f(xm + e, dt, d, dpsi) - y0) / 1e-5
    Fi = np.linalg.inv(F)
    Pf = Fi @ self.P @ Fi.T
    tmp = RectKF.__new__(RectKF)
    tmp.__dict__.update(self.__dict__)
    tmp.x, tmp.P = xm.copy(), Pf.copy()
    tmp.predict(dt, d, dpsi)
    Q = tmp.P - F @ Pf @ F.T
    Pm = Fi @ (self.P - Q) @ Fi.T
    Pm = 0.5 * (Pm + Pm.T)
    try:
      np.linalg.cholesky(Pm)
    except np.linalg.LinAlgError:
      Pm = Pf
    self.x, self.P = xm, Pm

  def update(self, kpts, cls, cam, box):
    Pp = self.P[:6, :6].copy()
    xp = self.x[:6].copy()
    if self.cfg.size_anchor > 0:      # keep a weak class-size anchor in every update (keypoint errors are not white)
      (L0, W0), (sL, sW) = self.prior.get(int(cls), self.prior[0])
      for i, m0, s0 in ((3, L0, sL), (4, W0, sW)):
        r_ = (s0 / self.cfg.size_anchor) ** 2
        k_ = Pp[:, i] / (Pp[i, i] + r_)
        xp = xp + k_ * (m0 - xp[i])
        Pp = Pp - np.outer(k_, Pp[i, :])
      self.P[:6, :6] = Pp
      self.x[:6] = xp
    f = RF.fit(kpts, cls, cam, box, x_pred=xp, P_pred=Pp, sig_scale=self.cfg.sig_scale, prior=self.prior)
    if f is None:
      return False
    try:
      Pa = np.linalg.inv(f['info'])
    except np.linalg.LinAlgError:
      return False
    if not RF.cov_ok(Pa, f['s']):       # singular fit (border-only view): no update, the prediction stands
      return False
    a0, Paa = self.x[:6], self.P[:6, :6]
    Cg = np.linalg.solve(Paa, self.P[:6, 6])           # P_ba P_aa^-1  (row)
    da = f['s'] - a0
    da[2] = wrap(da[2])
    self.x[6] += float(Cg @ da)
    Pbb = self.P[6, 6] - float(Cg @ (Paa - Pa) @ Cg)
    Pba = Pa @ Cg
    self.x[:6] = f['s']
    self.P[:6, :6] = Pa
    self.P[:6, 6] = self.P[6, :6] = Pba
    self.P[6, 6] = max(Pbb, 1e-4)
    self.x[3], self.x[4] = max(self.x[3], 1.0), max(self.x[4], 0.5)
    self.n += 1
    return True
