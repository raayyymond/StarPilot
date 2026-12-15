"""SECOND FIXTURE (16.13 ruling 5): the reviewer's own generator, independent of tests/podcal_height_sim.py and of the estimator's helpers.  Straight
road, standing ground points at known world positions, the true pod height, an optional true roll about the travel axis (its own rotation
matrix), unit pinhole rays (lens record zero: CameraLens is identity), the car's motion integrated here by a plain cumulative sum; nothing from
the estimator is used to build the observations except the HRecords container.  Optional queue: a share of the objects creeping forward.
`stopgo`: the car's speed for the stop-and-go scenarios."""
import math

import numpy as np

from openpilot.starpilot.sidepod.podcal.height import HRecords

DT = 0.1
D = math.pi / 180


def rx(a):
  c, s = math.cos(a), math.sin(a)
  return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def drive(rng, h, roll=0.0, seconds=600.0, rate=1.6, b_range=0.0, b_lref=0.0, pos_sd=0.08, scale_sd=0.04, speed_fn=None, l_rng=(1.5, 6.0),
          queue=None):
  """queue: (t_start, t_end, share, u) -> during [t_start, t_end) a share of objects move forward at u m/s (same direction as the car)"""
  n = int(seconds / DT)
  t = np.arange(n) * DT
  ph = rng.uniform(0, 6.28, 2)
  v = np.clip(8 + 4 * np.sin(2 * math.pi * t / 40 + ph[0]) + 2.5 * np.sin(2 * math.pi * t / 11 + ph[1]), 2.0, 15.0) if speed_fn is None else speed_fn(t)
  xc = np.concatenate([[0.0], np.cumsum(0.5 * (v[1:] + v[:-1]) * DT)])
  R = rx(roll)
  rows = []
  tid = 0
  nobj = int(seconds * rate)
  for _ in range(nobj):
    # object first visible at a random time: put it 12 m ahead of the pod then
    k0 = int(rng.integers(0, n - 50))
    l = rng.uniform(*l_rng)
    u = 0.0
    if queue is not None and queue[0] <= t[k0] < queue[1] and rng.random() < queue[2]:
      u = queue[3] * rng.uniform(0.7, 1.2)
    X0 = xc[k0] + 12.0
    eps = scale_sd * rng.standard_normal()
    ks = np.arange(k0, n)
    relx = X0 + u * (t[ks] - t[k0]) - xc[ks]
    m = (relx > -12.0) & (relx <= 12.0)
    ks, relx = ks[m], relx[m]
    if len(ks) < 10:
      continue
    # stop at the first time it leaves behind
    rel = np.stack([relx, np.full(len(ks), l)], 1)
    rel = rel[0] + (1 + eps) * (rel - rel[0])
    r = np.hypot(rel[:, 0], rel[:, 1])
    f = 1.0 + b_range * r + b_lref * (rel[:, 1] - 3.5)
    rel = rel * f[:, None] + rng.normal(0, pos_sd, rel.shape)
    d = np.stack([rel[:, 0], rel[:, 1], np.full(len(ks), -h)], 1)
    d /= np.linalg.norm(d, axis=1)[:, None]
    ray = d @ R          # ray in the pod frame = R^T d (pod rotated by roll relative to the car)
    for kk, rr, xx in zip(ks, ray, relx):
      rows.append((t[kk], 0 if xx >= 0 else 1, tid, rr, v[kk]))
    tid += 1
  rows.sort(key=lambda a: (a[2], a[0]))
  rec = HRecords(np.array([a[0] for a in rows]), np.zeros(len(rows), int), np.array([a[1] for a in rows]), np.array([a[2] for a in rows]),
                   np.array([a[3] for a in rows]), np.array([a[4] for a in rows]), np.zeros(len(rows)))
  return rec


def eff_heights(h, roll, l=3.5):
  """lateral definition (puts the ground point at l where it is) and along-track (scale of fore-aft displacement), both at l"""
  R = rx(roll)
  d = np.array([0.0, l, -h])
  w = d @ R
  lat = l * (-w[2]) / w[1]
  d2 = np.array([3.0, l, -h])
  w2 = d2 @ R
  # with h_a the estimator's x of the point is w_x h_a / (-w_z); along-track scale right when that equals 3.0
  along = 3.0 * (-w2[2]) / w2[0]
  return lat, along


def stopgo(t):
  """stop-and-go: 0 .. 9 m/s with a full stop every 30 s"""
  return np.clip(9.0 * np.sin(2 * math.pi * t / 30.0) ** 2, 0.0, 15.0)


def varying(t):
  """a town drive whose speed level drifts between roads (mean 5.5-10.5 m/s over 15-minute swings) on top of the 40 s / 11 s swings of `drive`'s default"""
  return np.clip(8.0 + 2.5 * np.sin(2 * math.pi * t / 900.0) + 4.0 * np.sin(2 * math.pi * t / 40.0) + 2.5 * np.sin(2 * math.pi * t / 11.0 + 1.0), 2.0, 15.0)
