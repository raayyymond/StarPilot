"""Synthetic scenes for the height estimator (podcal/height.py), truth known.  Standing and moving objects beside a driving car, rays through
the TRUE pod height / rotation / lens (angle space, distorted here and undone by the estimator's re-projection); the speed scale is a wrong
speed given to the estimator.  One pod per scene (the estimator is per pod)."""
import math
from dataclasses import dataclass, field

import numpy as np

from openpilot.starpilot.sidepod.podcal import rot
from openpilot.starpilot.sidepod.podcal.height import CameraLens, HConfig, HRecords, PodGeom, lens_prior_cov

DT = 0.1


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
  elif kind == "steady":
    v = np.full(n, 10.0)
  else:
    raise ValueError(kind)
  w = 0.06 * np.sin(2 * math.pi * t / 31 + p3) + 0.05 * np.sin(2 * math.pi * t / 13 + p1)
  return t, v, w


def make_cfg(lens_deg=0.05, rpy_std=(math.radians(1.25), math.radians(0.7), math.radians(1.3)), h_std=0.10, side=1, speed_std=0.025, **kw):
  pod = PodGeom(side=side, lens_cov=lens_prior_cov(lens_deg), rpy_std=rpy_std, h_std=h_std)
  return HConfig(pod=pod, speed_std=speed_std, **kw)


def make_scene(rng, cfg, truth, seconds=300.0, n_obj=300, mover_frac=0.0, mover_kind="mixed", noise_pos=0.10, noise_scale=0.047,
               car_kind="town", obj_range=(2.0, 7.5), car=None):
  """-> HRecords, info.  info['moving'][track] True for movers."""
  g = cfg.pod
  t, v, w = car if car is not None else car_profile(rng, seconds, car_kind)
  E = rot.rot_z(truth.yaw) @ rot.rot_y(truth.pitch) @ rot.rot_x(truth.roll)
  cams = [CameraLens(A) for A in g.axes]
  Rr = rot.from_rotvec(np.array(truth.lam[4:7]))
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
    pos = np.array([g.xy[0] + rng.uniform(6.0, 9.0), g.xy[1] + rng.uniform(*obj_range)])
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
    d = np.stack([P[:, 0] - g.xy[0], P[:, 1] - g.xy[1], np.full(len(P), -truth.h)], 1)
    d /= np.linalg.norm(d, axis=1)[:, None]
    d = d @ E                                                    # row form of E^T d
    d = d @ g.R_pub                                              # R_pub^T E^T d
    cam = (d[:, 0] < 0).astype(int)
    ray = np.empty_like(d)
    for c_ in (0, 1):
      m = cam == c_
      if m.any():
        dd = d[m] @ Rr if c_ == 1 else d[m]                      # row form of Rr^T d for the rear camera
        ray[m] = cams[c_].distort(dd, truth.lam[2 * c_], truth.lam[2 * c_ + 1])
    for (k, _), r, cm in zip(pts, ray, cam):
      rows.append((t[k], int(cm), tid, r, v[k] * (1 + truth.sv), w[k]))
    moving[tid] = mv
    tid += 1
  rows.sort(key=lambda a: (a[2], a[0]))
  z = np.zeros
  rec = HRecords(np.array([r[0] for r in rows]), np.full(len(rows), cfg.pod_index), np.array([r[1] for r in rows]), np.array([r[2] for r in rows]),
                 np.array([r[3] for r in rows]).reshape(-1, 3), np.array([r[4] for r in rows]), np.array([r[5] for r in rows]))
  return rec, dict(moving=moving, seconds=seconds)
