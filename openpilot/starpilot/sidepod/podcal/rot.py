"""Small rotation toolbox (numpy only).  `R_ab` always means: vector in frame b -> vector in frame a.

Euler convention (as openpilot and sidepod/calibration.py): R = Rz(yaw) Ry(pitch) Rx(roll), angles in rad.
"""
import math

import numpy as np

EPS = 1e-12


def rot_x(a):
  c, s = math.cos(a), math.sin(a)
  return np.array([[1.0, 0, 0], [0, c, -s], [0, s, c]])


def rot_y(a):
  c, s = math.cos(a), math.sin(a)
  return np.array([[c, 0, s], [0, 1.0, 0], [-s, 0, c]])


def rot_z(a):
  c, s = math.cos(a), math.sin(a)
  return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def from_euler(roll, pitch, yaw):
  return rot_z(yaw) @ rot_y(pitch) @ rot_x(roll)


def to_euler(r):
  """-> (roll, pitch, yaw)"""
  return (math.atan2(r[2, 1], r[2, 2]), -math.asin(max(-1.0, min(1.0, r[2, 0]))), math.atan2(r[1, 0], r[0, 0]))


def from_rotvec(v):
  v = np.asarray(v, float)
  a = float(np.linalg.norm(v))
  if a < EPS:
    return np.eye(3)
  k = v / a
  kx = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
  return np.eye(3) + math.sin(a) * kx + (1 - math.cos(a)) * (kx @ kx)


def to_rotvec(r):
  c = max(-1.0, min(1.0, (np.trace(r) - 1.0) / 2.0))
  a = math.acos(c)
  if a < 1e-9:
    return np.zeros(3)
  if math.pi - a < 1e-6:                     # near 180 deg: axis from the symmetric part
    w, v = np.linalg.eigh((r + r.T) / 2.0)
    return v[:, -1] * a
  return np.array([r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1]]) * (a / (2.0 * math.sin(a)))


def angle(r):
  """rotation angle of r (rad)"""
  return math.acos(max(-1.0, min(1.0, (np.trace(r) - 1.0) / 2.0)))


def project(m):
  """nearest rotation matrix (SVD)"""
  u, _, vt = np.linalg.svd(m)
  return u @ np.diag([1.0, 1.0, np.sign(np.linalg.det(u @ vt))]) @ vt


def unit(v):
  n = float(np.linalg.norm(v))
  return np.asarray(v, float) / n if n > EPS else np.asarray(v, float)


def min_rotation(a, b):
  """smallest rotation taking unit vector a to unit vector b"""
  a, b = unit(a), unit(b)
  c = float(a @ b)
  v = np.cross(a, b)
  s = float(np.linalg.norm(v))
  if s < EPS:
    return np.eye(3) if c > 0 else rot_x(math.pi)      # antiparallel: not a case this library produces
  return from_rotvec(v / s * math.atan2(s, c))


def kabsch(p, c):
  """Rotation R minimising sum |p_i - R c_i|^2 (rows are vectors).  -> (R, singular values of the covariance)"""
  u, s, vt = np.linalg.svd(p.T @ c)
  return u @ np.diag([1.0, 1.0, np.sign(np.linalg.det(u @ vt))]) @ vt, s


def chordal_mean(rs, weights=None):
  w = np.ones(len(rs)) if weights is None else np.asarray(weights, float)
  return project(np.tensordot(w, np.asarray(rs), axes=1))


def spread_rad(rs, mean):
  """rms rotation angle of the members about their mean (rad)"""
  if len(rs) == 0:
    return 0.0
  return float(np.sqrt(np.mean([angle(mean.T @ r) ** 2 for r in rs])))


def trimmed_mean(x, frac=0.2):
  """mean of x along axis 0 after dropping `frac` of the members from each end (per column)"""
  x = np.sort(np.asarray(x, float), axis=0)
  k = int(len(x) * frac)
  return x[k:len(x) - k].mean(0)
