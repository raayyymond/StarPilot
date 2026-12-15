"""Synthetic scenes for the height estimator (podcal/height.py), truth known.  Standing and moving objects beside a driving car, rays through
the TRUE pod height / rotation / lens (angle space, distorted here and undone by the estimator's re-projection); the speed scale is a wrong
speed given to the estimator.  One pod per scene (the estimator is per pod).

INDEPENDENT of the estimator (16.13 ruling 5): the projection here (rotation matrices, the lens distortion, the camera axes' use) is written
out in this file; nothing is imported from podcal/height.py or podcal/rot.py except the data classes (HRecords, HConfig, PodGeom) and the
constants L_REF_M.  A lens-model or rotation-convention error in the estimator therefore no longer cancels.  A second fixture, written by the
reviewer, is tests/podcal_height_gen.py.

`Struct` adds STRUCTURED range errors to the detections (16.12 ruling 4): the footprint point is moved along its ray on the ground by a factor
1 + b_l (l - L_REF) + b_x x + b_v (1 / v - 0.1) + b_r (ground range), with b per camera drawn once per drive (b_l, b_x ~ N(0, 1.5 %/m), b_v ~
N(0, 0.3 m/s)).  `effective_height` is the quantity the estimator returns (16.13 ruling 1: along-track ground DISTANCES right at L_REF).
Named cases the estimator is NOT expected to cover below the stage-0 floor (16.13 ruling 5): `Struct.draw(..., x_per_camera=True)` (an independent
per-camera fore-aft slope) and `Struct(b_r=...)` (a range-proportional error not centred at L_REF)."""
import math
from dataclasses import dataclass, field

import numpy as np

from openpilot.starpilot.sidepod.podcal.height import L_REF_M, HConfig, HRecords, PodGeom

DT = 0.1


def _rx(a):
  c, s = math.cos(a), math.sin(a)
  return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def _ry(a):
  c, s = math.cos(a), math.sin(a)
  return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def _rz(a):
  c, s = math.cos(a), math.sin(a)
  return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def _rvec(v):
  """Rodrigues, written here"""
  v = np.asarray(v, float)
  a = float(np.linalg.norm(v))
  if a < 1e-12:
    return np.eye(3)
  k = v / a
  K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
  return np.eye(3) + math.sin(a) * K + (1 - math.cos(a)) * (K @ K)


def _distort(A, v, l0, l1):
  """the measured ray of the true ray v (rows, unit): angle theta from the camera axis A[:, 2] (columns right, down, forward); the estimator's
  correction is theta_true = theta_meas (1 + l0 + l1 theta_meas^2); here the measured angle is found by bisection"""
  c = v @ A
  n = np.hypot(c[:, 0], c[:, 1])
  th = np.arctan2(n, c[:, 2])
  lo = np.zeros_like(th)
  hi = np.full_like(th, 2.5)
  for _ in range(60):
    mid = 0.5 * (lo + hi)
    f = mid * (1.0 + l0 + l1 * mid * mid) - th
    up = f > 0
    hi = np.where(up, mid, hi)
    lo = np.where(up, lo, mid)
  tm = 0.5 * (lo + hi)
  k = np.where(n > 1e-12, np.sin(tm) / np.maximum(n, 1e-12), 0.0)
  return np.stack([c[:, 0] * k, c[:, 1] * k, np.cos(tm)], 1) @ A.T


@dataclass
class Truth:
  h: float = 0.9
  roll: float = 0.0               # rad: the mounting's true rotation differs from the published by delta(roll, pitch, yaw)
  pitch: float = 0.0
  yaw: float = 0.0
  lam: tuple = (0.0,) * 7         # lens truth: front scale, front cubic, rear scale, rear cubic, rear-camera rotation vector (rad)
  sv: float = 0.0                 # the speed the estimator is given = true speed x (1 + sv)


def car_profile(rng, seconds, kind="town"):
  n = int(seconds / DT) + 2
  t = np.arange(n) * DT
  p1, p2, p3 = rng.uniform(0, 2 * math.pi, 3)
  if kind == "town":
    v = np.clip(7 + 5 * np.sin(2 * math.pi * t / 23 + p1) + 2 * np.sin(2 * math.pi * t / 9 + p2), 0, 14)
  elif kind == "town_var":                                         # the speed level drifts between roads (6-minute-scale mean 5.5-10.5 m/s) and the car stops at lights
    p4, p5 = rng.uniform(0, 2 * math.pi, 2)
    base = 8.0 + 2.5 * np.sin(2 * math.pi * t / 900 + p4)
    v = np.clip(base + 4 * np.sin(2 * math.pi * t / 23 + p1) + 1.5 * np.sin(2 * math.pi * t / 9 + p2), 0, 15)
  elif kind == "steady":
    v = np.full(n, 10.0)
  else:
    raise ValueError(kind)
  w = 0.06 * np.sin(2 * math.pi * t / 31 + p3) + 0.05 * np.sin(2 * math.pi * t / 13 + p1)
  return t, v, w


@dataclass
class Struct:
  """structured range errors, per camera (0 front role, 1 rear role): b_l, b_x per metre, b_v in m/s; held for the whole drive"""
  b_l: tuple = (0.0, 0.0)
  b_x: tuple = (0.0, 0.0)
  b_v: tuple = (0.0, 0.0)
  b_r: tuple = (0.0, 0.0)        # per metre of ground range from the pod (not centred at L_REF): a named 'not covered' case
  l_centre: float = 4.1          # where b_l is zero: the pod's own L_REF (the running centroid of its tracks, about 4.1 m on the default scenes)

  @staticmethod
  def draw(rng, sd=0.015, sd_v=0.3, x_per_camera=False):
    """b_l and b_v per camera.  b_x: ONE draw per pod by default (a fore-aft slope of the ratio shared by both cameras, as the recorded sequences
    show: -1.5 and -1.2 %/m on the two pods, antisymmetric in x so that it cancels between the cameras); `x_per_camera`: independent per camera,
    which no estimator can see (it moves the two cameras' tracks apart in opposite senses) and which is what the 0.04 m systematic must cover"""
    bx = tuple(rng.normal(0, sd, 2)) if x_per_camera else (float(rng.normal(0, sd)),) * 2
    return Struct(tuple(rng.normal(0, sd, 2)), bx, tuple(rng.normal(0, sd_v, 2)))


def make_cfg(h_std=0.10, side=1, speed_std=0.025, rpy_std=(math.radians(1.25), math.radians(0.7), math.radians(1.3)), **kw):
  pod = PodGeom(side=side, rpy_std=rpy_std, h_std=h_std)
  return HConfig(pod=pod, speed_std=speed_std, **kw)


def effective_height(truth, cfg, rpy=(0.0, 0.0, 0.0), l_ref=L_REF_M):
  """16.13 ruling 1: the height that, with the rotation in force `rpy` and the pod's rays, makes the along-track ground DISTANCES right at l_ref
  outward (mean over fore-aft +-3, +-6 m of fx (-w_z) / w_x): a roll error r moves it by about l_ref x r.  (The 4.12 definition, where ground points
  are placed right laterally, is withdrawn.)"""
  E = _rz(truth.yaw) @ _ry(truth.pitch) @ _rx(truth.roll)
  Rf = _rz(rpy[2]) @ _ry(rpy[1]) @ _rx(rpy[0])
  out = []
  for fx in (-6.0, -3.0, 3.0, 6.0):
    w = Rf @ E.T @ np.array([fx, l_ref, -truth.h])
    out.append(fx * (-w[2]) / w[0])
  return float(np.mean(out))


def make_scene(rng, cfg, truth, seconds=300.0, n_obj=300, mover_frac=0.0, mover_kind="mixed", noise_pos=0.10, noise_scale=0.047,
               car_kind="town", obj_range=(2.0, 7.5), car=None, struct=None, start_range=(6.0, 9.0)):
  """-> HRecords, info.  info['moving'][track] True for movers."""
  g = cfg.pod
  t, v, w = car if car is not None else car_profile(rng, seconds, car_kind)
  E = _rz(truth.yaw) @ _ry(truth.pitch) @ _rx(truth.roll)
  Rr = _rvec(truth.lam[4:7])
  rows, moving, tid = [], {}, 0
  for _ in range(n_obj):
    k0 = int(rng.integers(0, len(t) - 120))
    mv = rng.random() < mover_frac
    kk = 0.0
    u = 0.0
    if mv:
      if mover_kind == "creep":
        u = float(rng.uniform(0.7, 1.2))                         # a queue creeping at about 1 m/s
      elif mover_kind == "prop":
        kk = float(rng.uniform(0.07, 0.12))                      # proportional to the car's speed in every track
      else:
        u = float(rng.choice([-1, 1]) * rng.uniform(0.5, 12.0))
    pos = np.array([g.xy[0] + rng.uniform(*start_range), g.xy[1] + rng.uniform(*obj_range)])
    pts = []
    for k in range(k0, len(t) - 1):
      pts.append((k, pos.copy()))
      vb, wb = 0.5 * (v[k] + v[k + 1]), 0.5 * (w[k] + w[k + 1]) * g.side
      c, s = math.cos(-wb * DT), math.sin(-wb * DT)
      q = pos - np.array([(vb * (1 - kk) - u) * DT, 0.0])
      pos = np.array([c * q[0] - s * q[1], s * q[0] + c * q[1]])
      if abs(pos[0] - g.xy[0]) > 14.0 or pos[0] - g.xy[0] < -14.0:
        break
    if len(pts) < 10:
      continue
    P = np.array([q for _, q in pts])
    P = P + rng.normal(0, noise_pos, P.shape)
    eps = noise_scale * rng.standard_t(4) / 1.1
    P = P[0] + (1 + eps) * (P - P[0])
    rx, rl = P[:, 0] - g.xy[0], P[:, 1] - g.xy[1]
    if struct is not None:                                       # structured range error (ruling 4): along the ray on the ground, per camera
      kc = (rx < 0).astype(int)
      vk = np.array([v[k] for k, _ in pts])
      bl, bx, bv, br = (np.array(a)[kc] for a in (struct.b_l, struct.b_x, struct.b_v, struct.b_r))
      f = 1.0 + bl * (rl - struct.l_centre) + bx * rx + bv * (1.0 / np.maximum(vk, 1.0) - 0.1) + br * np.hypot(rx, rl)
      rx, rl = rx * f, rl * f
    d = np.stack([rx, rl, np.full(len(P), -truth.h)], 1)
    d /= np.linalg.norm(d, axis=1)[:, None]
    d = d @ E                                                    # row form of E^T d
    d = d @ g.R_pub                                              # R_pub^T E^T d
    cam = (d[:, 0] < 0).astype(int)
    ray = np.empty_like(d)
    for c_ in (0, 1):
      m = cam == c_
      if m.any():
        dd = d[m] @ Rr if c_ == 1 else d[m]                      # row form of Rr^T d for the rear camera
        ray[m] = _distort(g.axes[c_], dd, truth.lam[2 * c_], truth.lam[2 * c_ + 1])
    for (k, _), r, cm in zip(pts, ray, cam):
      rows.append((t[k], int(cm), tid, r, v[k] * (1 + truth.sv), w[k]))
    moving[tid] = mv
    tid += 1
  rows.sort(key=lambda a: (a[2], a[0]))
  z = np.zeros
  rec = HRecords(np.array([r[0] for r in rows]), np.full(len(rows), cfg.pod_index), np.array([r[1] for r in rows]), np.array([r[2] for r in rows]),
                 np.array([r[3] for r in rows]).reshape(-1, 3), np.array([r[4] for r in rows]), np.array([r[5] for r in rows]))
  return rec, dict(moving=moving, seconds=seconds)
