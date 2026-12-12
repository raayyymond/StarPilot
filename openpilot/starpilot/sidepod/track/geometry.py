"""Small BEV geometry helpers shared by the zone logic and the output assembly.

Extracted from npu/bevtrack/common.py (wrap, rect_corners, rect_gap), npu/bevtrack/rect_track.py (rect_poly,
overlap_axis_rect, point_state, rect_state) and npu/bevtrack/baseline_eval.py (heading_of).  Frame: vehicle frame,
x forward, y left.
"""
import math

import numpy as np

from .measurement import PRIOR_WL


def wrap(a):
  return (a + math.pi) % (2 * math.pi) - math.pi


def rect_corners(p, yaw, w, l):
  """FL FR RR RL in V (x fwd, y left): front = +heading, left = +90 deg."""
  c, s = math.cos(yaw), math.sin(yaw)
  f, lft = np.array([c, s]), np.array([-s, c])
  return np.array([p + f * l / 2 + lft * w / 2, p + f * l / 2 - lft * w / 2,
                   p - f * l / 2 - lft * w / 2, p - f * l / 2 + lft * w / 2])


def rect_poly(p, yaw, w, l):
  return rect_corners(np.asarray(p, float), yaw, w, l)


def overlap_axis_rect(poly, x0, x1, y0, y1):
  """convex polygon (Nx2) vs axis-aligned rectangle: separating-axis test."""
  Z = np.array([[x0, y0], [x1, y0], [x1, y1], [x0, y1]])
  for A, B in ((poly, Z), (Z, poly)):
    for i in range(len(A)):
      e = A[(i + 1) % len(A)] - A[i]
      ax = np.array([-e[1], e[0]])
      a, b = A @ ax, B @ ax
      if a.max() < b.min() or b.max() < a.min():
        return False
  return True


def rect_gap(p, yaw, w, l):
  """distance from the vehicle-frame origin to the nearest point of the rectangle (0 if the origin is inside)
  and that nearest point."""
  c, sn = math.cos(yaw), math.sin(yaw)
  d = -np.asarray(p, float)                       # origin in the rectangle frame
  lx, ly = c * d[0] + sn * d[1], -sn * d[0] + c * d[1]
  qx, qy = min(max(lx, -l / 2), l / 2), min(max(ly, -w / 2), w / 2)
  q = np.asarray(p, float) + np.array([c * qx - sn * qy, sn * qx + c * qy])
  return float(np.hypot(*q)), q


def heading_of(o):
  v = o['x'][2:4]
  if math.hypot(*v) > 2.0:
    return math.atan2(v[1], v[0]), 'vel'
  return (o['yaw'], 'fit') if o['yaw'] is not None else (None, None)


def point_state(o):
  """(x, y, heading, L, W), has_heading of a published track without a rectangle state: the track point, the heading
  of its velocity (above 2 m/s) or of the last measurement, the class-median size."""
  hd, _ = heading_of(o)
  w0, l0 = PRIOR_WL.get(o['cls'], (1.93, 4.62))
  return np.array([o['x'][0], o['x'][1], hd if hd is not None else 0.0, l0, w0]), hd is not None


def rect_state(o):
  """(x, y, heading, L, W), has_rect: the rectangle filter state when the track has one, else point_state."""
  if o.get('rect') is None:
    s, _ = point_state(o)
    return s, False
  r = o['rect']
  return np.array([r[0], r[1], r[2], r[3], r[4]]), True
