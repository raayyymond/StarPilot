"""The two motion guesses of a track, both in a road-fixed frame and fed with the same measurements:
  standing  xS = (x, y, b)          moving  xM = (x, y, vx, vy, b)          b = slow error of log(range):  true ln R = flat-road ln R - b
Measurement of a box: z = (direction in the world, ln flat-road range), h(x) = (atan2(y - Oy, x - Ox), ln|x - O| + b), O = lens."""
import math

import numpy as np


def wrap(a):
  return (a + math.pi) % (2 * math.pi) - math.pi


def start_states(O, az, R, sa, sr, sb, psi, cfg):
  """-> xS, PS, xM, PM of a new track: on the ray at the flat-road range, uncertain along it by the slow error."""
  j = np.array([math.cos(az), math.sin(az)])
  q = np.array([-j[1], j[0]])
  A = R * R * (sr ** 2 + sb ** 2) * np.outer(j, j) + (R * sa) ** 2 * np.outer(q, q)
  p = np.array([O[0] + R * j[0], O[1] + R * j[1]])
  xS = np.array([p[0], p[1], 0.0])
  PS = np.zeros((3, 3))
  PS[:2, :2] = A
  PS[2, 2] = sb ** 2
  PS[:2, 2] = PS[2, :2] = -R * sb ** 2 * j
  xM = np.array([p[0], p[1], 0.0, 0.0, 0.0])
  PM = np.zeros((5, 5))
  PM[:2, :2] = A
  PM[4, 4] = sb ** 2
  PM[:2, 4] = PM[4, :2] = -R * sb ** 2 * j
  e = np.array([math.cos(psi), math.sin(psi)])
  f = np.array([-e[1], e[0]])
  PM[2:4, 2:4] = cfg.v0_along ** 2 * np.outer(e, e) + cfg.v0_across ** 2 * np.outer(f, f)
  return xS, PS, xM, PM


def predict(k, dt, cfg):
  """advance both states of track `k` by dt (> 0) and pull the mode probability to 0.5."""
  k.PS[0, 0] += cfg.q_stand ** 2 * dt
  k.PS[1, 1] += cfg.q_stand ** 2 * dt
  F = np.eye(5)
  F[0, 2] = F[1, 3] = dt
  k.xM = F @ k.xM
  q = cfg.acc ** 2 * dt
  P = F @ k.PM @ F.T
  for i in (0, 1):
    P[i, i] += q * dt * dt / 3
    P[i, i + 2] += q * dt / 2
    P[i + 2, i] += q * dt / 2
    P[i + 2, i + 2] += q
  k.PM = P
  k.p_stand = 0.5 + (k.p_stand - 0.5) * math.exp(-cfg.switch_rate * dt)


def forget_bias(k, keep, sb):
  """multiply the slow range error of both states by `keep` and give back the variance it loses."""
  if keep >= 0.9999:
    return
  for x, P, i in ((k.xS, k.PS, 2), (k.xM, k.PM, 4)):
    x[i] *= keep
    P[i, :] *= keep
    P[:, i] *= keep
    P[i, i] += (1 - keep * keep) * sb ** 2


class Innovation:
  __slots__ = ("y", "H", "Rn", "S", "Si", "d2", "det")


def innovation(x, P, ib, az, lr, sa, sr, O, lag=0.0):
  """ib: index of b in x.  lag > 0: the picture is `lag` older than the state (moving state only: position x - v lag)."""
  px, py = x[0], x[1]
  if lag and len(x) == 5:
    px, py = px - x[2] * lag, py - x[3] * lag
  dx, dy = px - O[0], py - O[1]
  r2 = max(dx * dx + dy * dy, 0.25)
  H = np.zeros((2, len(x)))
  H[0, 0], H[0, 1] = -dy / r2, dx / r2
  H[1, 0], H[1, 1] = dx / r2, dy / r2
  H[1, ib] = 1.0
  if lag and len(x) == 5:
    H[:, 2:4] = -lag * H[:, 0:2]
  n = Innovation()
  n.y = np.array([wrap(az - math.atan2(dy, dx)), lr - 0.5 * math.log(r2) - x[ib]])
  n.H = H
  n.Rn = np.diag([sa * sa, sr * sr])
  n.S = H @ P @ H.T + n.Rn
  n.det = float(n.S[0, 0] * n.S[1, 1] - n.S[0, 1] ** 2)
  n.Si = np.array([[n.S[1, 1], -n.S[0, 1]], [-n.S[1, 0], n.S[0, 0]]]) / n.det
  n.d2 = float(n.y @ n.Si @ n.y)
  return n


def update(x, P, n, gate):
  """in place.  An outlier (d2 > gate) is taken with its noise inflated, so the covariance says as little as the correction does."""
  H, Rn, Si = n.H, n.Rn, n.Si
  if n.d2 > gate:
    Rn = Rn * (n.d2 / gate)
    S = H @ P @ H.T + Rn
    Si = np.linalg.inv(S)
  K = P @ H.T @ Si
  x += K @ n.y
  A = np.eye(len(x)) - K @ H
  P[:] = A @ P @ A.T + K @ Rn @ K.T         # Joseph form
  P[:] = (P + P.T) / 2


def update_scalar(x, P, i, y, var, outlier):
  """one measurement y = z - x[i] with variance var of state entry i."""
  s = float(P[i, i]) + var
  d2 = y * y / s
  if d2 > outlier ** 2:
    var *= d2 / outlier ** 2
    s = float(P[i, i]) + var
  K = P[:, i] / s
  x += K * y
  P -= np.outer(K, P[i, :])
  P[:] = (P + P.T) / 2
  return d2 + math.log(s)          # -2 log likelihood (up to a constant)
