"""What one camera can see, on the road: the two things the tracker needs from the lens besides the boxes.
  view_fn(model)      -> view(az_vehicle, R): chance that this camera detects a clear car there (misses count only where it can)
  line_rays(model, u, v) -> (az, R) from the lens of line points (already cut at our own body), for "seen empty"
model: calibration.CameraModel.  Vehicle frame."""
from functools import lru_cache
import math

import numpy as np

from .config import WorldConfig


@lru_cache(maxsize=8)
def _inverse_table(k):
  th = np.linspace(0.0, 1.9, 8000)
  t2 = th * th
  td = th * (1 + t2 * (k[0] + t2 * (k[1] + t2 * (k[2] + t2 * k[3]))))
  stop = np.nonzero(np.diff(td) <= 0)[0]
  n = int(stop[0]) + 1 if len(stop) else len(th)
  return th[:n], td[:n]


def camera_height(model):
  return float(model.position[2])


def line_rays(model, u, v, cfg=None):
  """pixels -> (az, R) on the road from the lens; R = ray_far at or above the horizon; points far off the axis are dropped."""
  cfg = cfg or WorldConfig()
  lens = model.lens
  x = (np.asarray(u, float) - lens.cx) / lens.fx
  y = (np.asarray(v, float) - lens.cy) / lens.fy
  r = np.hypot(x, y)
  th_t, td_t = _inverse_table(tuple(lens.k))
  th = np.interp(r, td_t, th_t)
  k = np.sin(th) / np.maximum(r, 1e-9)
  ray = np.stack([k * x, k * y, np.cos(th)], -1) @ model.rotation().T
  down = -ray[..., 2]
  ok = down > cfg.ray_min_down
  t = np.where(ok, camera_height(model) / np.maximum(down, 1e-6), np.nan)
  rng = np.where(ok, np.hypot(ray[..., 0], ray[..., 1]) * t, cfg.ray_far)
  keep = th < cfg.ray_max_theta
  return np.arctan2(ray[..., 1], ray[..., 0])[keep], rng[keep]


def view_fn(model, cfg=None):
  cfg = cfg or WorldConfig()
  R = model.rotation()
  p = np.array(model.position, float)
  lens = model.lens
  k = tuple(lens.k)

  def view(az, rng):
    d = np.array([rng * math.cos(az), rng * math.sin(az), cfg.view_target_h - p[2]])     # the middle of a car side
    c = d @ R
    r = math.hypot(c[0], c[1])
    th = math.atan2(r, c[2])
    deg = math.degrees(th)
    if deg > cfg.view_max_deg:
      return 0.0
    t2 = th * th
    td = th * (1 + t2 * (k[0] + t2 * (k[1] + t2 * (k[2] + t2 * k[3]))))
    u = lens.fx * td * c[0] / max(r, 1e-9) + lens.cx
    v = lens.fy * td * c[1] / max(r, 1e-9) + lens.cy
    m = cfg.view_margin_px
    if not (-m < u < model.width + m and -m < v < model.height + m):
      return 0.0
    pd = cfg.view_pd1 if deg < cfg.view_deg1 else cfg.view_pd2 if deg < cfg.view_deg2 else cfg.view_pd3
    return pd * (1.0 if rng < cfg.view_near else max(cfg.view_far_floor, 1 - (rng - cfg.view_near) / cfg.view_near))
  return view
