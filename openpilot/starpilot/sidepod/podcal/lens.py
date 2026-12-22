"""Fisheye lens of one camera (Kannala-Brandt / OpenCV-fisheye equidistant model, the model of sidepod/calibration.py):
theta_d = theta (1 + k1 theta^2 + k2 theta^4 + k3 theta^6 + k4 theta^8);  pixel = c + f theta_d (x, y) / |(x, y)|.
Camera frame: x right, y down, z forward.  Vectorised, numpy only; the factory record supplies the numbers.
"""
from dataclasses import dataclass
import functools
import math

import numpy as np


@functools.lru_cache(maxsize=16)
def rising_end(k):
  """end of the rising branch of theta_d: the first theta > 0 at which its slope is zero, at most pi.  `k` is a tuple of 4."""
  z = np.roots([9 * k[3], 7 * k[2], 5 * k[1], 3 * k[0], 1.0])        # the slope as a polynomial in theta^2
  t2 = min((r.real for r in z if r.real > 0 and abs(r.imag) <= 1e-9 * r.real), default=math.inf)
  return min(math.pi, math.sqrt(t2))


def bisect_theta(theta_d, td, end):
  """theta in [0, end] (the rising branch of the function `theta_d`) with theta_d(theta) = td, for a float or an array; NaN where td is
  beyond the branch.  The fallback of the Newton inversions: it cannot cycle or land on another branch."""
  lo, hi = np.zeros_like(td, dtype=float), np.full_like(td, end, dtype=float)
  for _ in range(60):
    mid = 0.5 * (lo + hi)
    below = theta_d(mid) < td
    lo, hi = np.where(below, mid, lo), np.where(below, hi, mid)
  return np.where(td <= theta_d(end), 0.5 * (lo + hi), np.nan)


@dataclass(frozen=True)
class Lens:
  width: int = 1920
  height: int = 1280
  fx: float = 815.0
  fy: float = 815.0
  cx: float = 960.0
  cy: float = 640.0
  k: tuple = (0.0, 0.0, 0.0, 0.0)
  max_field_deg: float = 67.0      # design 3.3: the travel direction is 52 deg off axis, beyond the tracker adapter's 50 deg

  def _theta_d(self, t):
    t2 = t * t
    k = self.k
    return t * (1.0 + t2 * (k[0] + t2 * (k[1] + t2 * (k[2] + t2 * k[3]))))

  def _dtheta_d(self, t):
    t2 = t * t
    k = self.k
    return 1.0 + t2 * (3 * k[0] + t2 * (5 * k[1] + t2 * (7 * k[2] + t2 * 9 * k[3])))

  def rays(self, uv):
    """(N, 2) sensor pixels -> unit rays (N, 3), field angles (N,) and a mask of points with finite, in-field rays"""
    uv = np.asarray(uv, float).reshape(-1, 2)
    xd, yd = (uv[:, 0] - self.cx) / self.fx, (uv[:, 1] - self.cy) / self.fy
    rd = np.hypot(xd, yd)
    t = rd.copy()
    older = None
    with np.errstate(over="ignore", invalid="ignore"):       # it can diverge in the corners of a wide lens: bisected below
      for n in range(30):                                     # Newton: exact inverse of the polynomial
        slope = self._dtheta_d(t)
        nxt = t - (self._theta_d(t) - rd) / np.where(slope > 1e-6, slope, 1.0)
        if older is not None and np.array_equal(nxt, older):
          # converged to the last bit: from here every element repeats with period 1 or 2 (a 1-ulp flip), so the 30-iteration result is known
          # without running the rest: the same bits as the full loop (nxt = iteration n + 1; iteration n + 2 would give back t)
          t = nxt if (30 - (n + 1)) % 2 == 0 else t
          break
        older, t = t, nxt
      end = rising_end(tuple(self.k))
      good = (t >= 0) & (t <= end) & (np.abs(self._theta_d(t) - rd) < 1e-7)     # Newton found the root on the rising branch
    if not good.all():
      t = np.where(good, t, bisect_theta(self._theta_d, rd, end))
    ok = (t >= 0) & (t < math.radians(self.max_field_deg))                      # NaN (beyond the model): False
    t = np.where(ok, t, 0.0)
    s = np.where(rd > 1e-12, np.sin(t) / np.maximum(rd, 1e-12), 0.0)
    return np.stack([s * xd, s * yd, np.cos(t)], 1), t, ok

  def pixels(self, rays):
    """unit (or any length) rays (N, 3) -> sensor pixels (N, 2); rays behind the camera give NaN"""
    r = np.asarray(rays, float).reshape(-1, 3)
    rxy = np.hypot(r[:, 0], r[:, 1])
    t = np.arctan2(rxy, r[:, 2])
    rd = self._theta_d(t)
    sc = np.where(rxy > 1e-12, rd / np.maximum(rxy, 1e-12), 0.0)
    uv = np.stack([self.cx + self.fx * sc * r[:, 0], self.cy + self.fy * sc * r[:, 1]], 1)
    return np.where((t < math.radians(self.max_field_deg + 30.0))[:, None], uv, np.nan)

  def inside(self, uv):
    uv = np.asarray(uv, float).reshape(-1, 2)
    return (uv[:, 0] >= 0) & (uv[:, 0] <= self.width - 1) & (uv[:, 1] >= 0) & (uv[:, 1] <= self.height - 1)
