"""Ego motion from timestamped samples: the product path (CAN speed + yaw rate) and the research path (poses).

The research tracker consumes `EgoMotion(dt, dx, dy, dpsi)` between consecutive measurement times and the 2D
vehicle pose T(t) (vehicle -> world, 3x3) at any time (lane projection, view footprints, lane-state motion).
  - research / PandaSet: `EgoMotion.from_poses(T(t0), T(t1), dt)` with T interpolated from dataset poses
    (npu/track/pandaset_io.py VehiclePose.at / T); samples carry `pose`.
  - product (E32, `--ego can`): speed (m/s) and yaw rate (rad/s) at 100 Hz: the motion between two times is the
    constant-turn arc of the integrated speed and yaw angle (`EgoMotion.from_can_imu`); the pose T(t) is the dead
    reckoning of those samples.
`accel` and `gyro` are accepted and stored; the research tracker does not use them (no yaw-rate bias estimate).
"""
import math
from dataclasses import dataclass

import numpy as np

from .kalman import EgoMotion


@dataclass
class EgoSample:
  t: float                                  # seconds, the clock of the measurements
  speed: float = 0.0                        # m/s along the heading (signed)
  yaw_rate: float = 0.0                     # rad/s, left positive
  accel: float | None = None                # m/s^2 (stored, unused by the research tracker)
  gyro: tuple | None = None                 # rad/s, 3 axes (stored, unused)
  pose: tuple | None = None                 # (x, y, yaw) in any fixed frame: the research path; overrides dead reckoning


class EgoTrack:
  KEEP_S = 6.0

  def __init__(self):
    self.t = np.zeros(0)
    self.x = np.zeros(0)
    self.y = np.zeros(0)
    self.yaw = np.zeros(0)
    self.v = np.zeros(0)
    self.w = np.zeros(0)
    self.use_pose = False
    self.last_t = None

  def add(self, samples):
    """append samples (sorted by time; a sample not newer than the last one is dropped)."""
    new = []
    for s in sorted(samples, key=lambda s: s.t):
      if self.last_t is not None and s.t <= self.last_t:
        continue
      if len(self.t) == 0 and not new:
        x, y, yaw = s.pose if s.pose is not None else (0.0, 0.0, 0.0)
        self.use_pose = s.pose is not None
      else:
        px, py, pyaw, pt, pv, pw = (new[-1] if new else (self.x[-1], self.y[-1], self.yaw[-1], self.t[-1], self.v[-1], self.w[-1]))
        if s.pose is not None:
          x, y, yaw = float(s.pose[0]), float(s.pose[1]), float(s.pose[2])
          d = yaw - pyaw
          if abs(d) > math.pi:
            yaw -= 2.0 * math.pi * round(d / (2.0 * math.pi))
        else:
          dt = s.t - pt
          dpsi = 0.5 * (pw + s.yaw_rate) * dt
          ds = 0.5 * (pv + s.speed) * dt
          x, y, yaw = px + ds * math.cos(pyaw + 0.5 * dpsi), py + ds * math.sin(pyaw + 0.5 * dpsi), pyaw + dpsi
      new.append((x, y, yaw, s.t, s.speed, s.yaw_rate))
      self.last_t = s.t
    if new:
      a = np.array(new)
      self.x, self.y, self.yaw = np.r_[self.x, a[:, 0]], np.r_[self.y, a[:, 1]], np.r_[self.yaw, a[:, 2]]
      self.t, self.v, self.w = np.r_[self.t, a[:, 3]], np.r_[self.v, a[:, 4]], np.r_[self.w, a[:, 5]]
      keep = self.t >= self.t[-1] - self.KEEP_S
      if not keep.all():
        for k in ('x', 'y', 'yaw', 't', 'v', 'w'):
          setattr(self, k, getattr(self, k)[keep])

  def ready(self):
    return len(self.t) > 0

  def age(self, t):
    """seconds between t and the newest ego sample (>= 0), inf when there is none."""
    return float('inf') if self.last_t is None else max(0.0, t - self.last_t)

  def at(self, t):
    return np.array([np.interp(t, self.t, self.x), np.interp(t, self.t, self.y)]), float(np.interp(t, self.t, self.yaw))

  def T(self, t):
    """3x3 vehicle -> world pose at time t (linear interpolation of the samples; held outside their span)."""
    o, y = self.at(t)
    c, s = math.cos(y), math.sin(y)
    return np.array([[c, -s, o[0]], [s, c, o[1]], [0, 0, 1.0]])

  def _integral(self, arr, t0, t1):
    """trapezoid integral of the linearly interpolated samples `arr` over [t0, t1]."""
    ts = np.r_[t0, self.t[(self.t > t0) & (self.t < t1)], t1]
    return float(np.trapezoid(np.interp(ts, self.t, arr), ts))

  def motion(self, t0, t1):
    """EgoMotion between two times, expressed in the frame of t0."""
    dt = t1 - t0
    if self.use_pose:
      return EgoMotion.from_poses(self.T(t0), self.T(t1), dt)
    if dt <= 0:
      return EgoMotion(0, 0, 0, 0)
    s, dpsi = self._integral(self.v, t0, t1), self._integral(self.w, t0, t1)
    return EgoMotion.from_can_imu(s / dt, dpsi / dt, dt)
