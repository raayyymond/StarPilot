"""Synthetic drive for the live-reconfiguration tests (POD_TRACKER_HANDOVER.md 7): two pods (a forward and a backward camera each, mounted
0.9 m high on the front side panels, 30 deg down, yaw +-45 / +-135 deg), cars overtaking and being overtaken on both sides, detections
rendered with the TRUE mounting (footprint corners and centre projected through the true camera).  Works with any core that offers
`step`, `set_camera` and `remove_camera`: the Python `PodTracker` and `NativePodTracker`.  Deterministic: no random numbers.
"""
import math
from dataclasses import replace

import numpy as np

from openpilot.starpilot.sidepod.track import CameraCalib, CameraFrame, Detection, EgoSample, Measurements, TrackerConfig
from openpilot.starpilot.sidepod.track.geometry import rect_corners

DT = 0.1
EGO_V = 15.0
CAM_NAMES = ('L0', 'L1', 'R0', 'R1')
SIDE_OF = {'L0': 'left', 'L1': 'left', 'R0': 'right', 'R1': 'right'}
K_PINHOLE = np.array([[537.0, 0.0, 640.0], [0.0, 537.0, 360.0], [0.0, 0.0, 1.0]])
_MOUNT = {'L0': (+1, 45.0), 'L1': (+1, 135.0), 'R0': (-1, -45.0), 'R1': (-1, -135.0)}   # side sign, yaw (deg) of the optical axis


def rotvec(w):
  """rotation matrix of the rotation vector w (rad)."""
  w = np.asarray(w, float)
  a = float(np.linalg.norm(w))
  if a < 1e-15:
    return np.eye(3)
  k = w / a
  Kx = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
  return np.eye(3) + math.sin(a) * Kx + (1 - math.cos(a)) * (Kx @ Kx)


def true_extrinsics(name):
  sd, yaw = _MOUNT[name]
  y, p = math.radians(yaw), math.radians(30.0)
  z = np.array([math.cos(p) * math.cos(y), math.cos(p) * math.sin(y), -math.sin(p)])
  x = np.array([math.sin(y), -math.cos(y), 0.0])
  R = np.stack([x, np.cross(z, x), z], 1)
  return R, np.array([2.0, 0.95 * sd, 0.9])


def make_calib(name, dw=(0.0, 0.0, 0.0), dt=(0.0, 0.0, 0.0), trusted=None):
  """calibration of camera `name`: the true mounting turned by the camera-frame rotation vector dw (rad: about x = pitch, y = yaw, z = roll)
  and moved by dt (m, vehicle frame)."""
  R, t = true_extrinsics(name)
  R = R @ rotvec(dw)
  return CameraCalib(name, K_PINHOLE.copy(), np.hstack([R, (t + np.asarray(dt, float)).reshape(3, 1)]), 1280, 720, trusted_range_m=trusted)


AXES = {'pitch': (0.0, 1.0, 0.0), 'yaw': (0.0, 0.0, 1.0), 'roll': (1.0, 0.0, 0.0)}      # vehicle-frame axes of the rotation vector


def moved(calib, kind, amount):
  """`calib` turned by `amount` degrees about the vehicle axis `kind` (yaw: z, pitch: y, roll: x; the camera turns about its own position),
  or moved by `amount` metres along the vehicle y axis (kind 'pos'); the calibration road plane follows (derived from the extrinsics)."""
  R, t = calib.T_cam_to_vehicle[:, :3], calib.T_cam_to_vehicle[:, 3]
  if kind == 'pos':
    return replace(calib, T_cam_to_vehicle=np.hstack([R, (t + np.array([0.0, amount, 0.0])).reshape(3, 1)]), plane_n=calib.plane_n.copy())
  R2 = rotvec(np.radians(amount) * np.array(AXES[kind])) @ R
  return replace(calib, T_cam_to_vehicle=np.hstack([R2, t.reshape(3, 1)]), plane_n=R2.T @ np.array([0.0, 0.0, -1.0]))


def rot_angle(a, b):
  """angle (rad) between the mountings of two calibrations of one camera."""
  c = (np.trace(a.T_cam_to_vehicle[:, :3].T @ b.T_cam_to_vehicle[:, :3]) - 1.0) / 2.0
  return math.acos(max(-1.0, min(1.0, c)))


class Car:
  def __init__(self, ts, y, rel_v, x0, length=4.6, width=1.9):
    self.ts, self.y, self.rel_v, self.x0, self.length, self.width = ts, y, rel_v, x0, length, width

  def rel_x(self, t):
    return self.x0 + self.rel_v * (t - self.ts)

  def alive(self, t, x_lo=-16.0, x_hi=30.0):
    return t >= self.ts and x_lo <= self.rel_x(t) <= x_hi


def traffic(duration, gap_s=7.0):
  """cars overtaken by the ego on the left, cars overtaking it on the right (relative speed 3 m/s), one every `gap_s` seconds per side."""
  cars, k = [], 0
  while k * gap_s < duration + 10:
    cars.append(Car(k * gap_s, +3.2, -3.0, 14.0))
    cars.append(Car(k * gap_s + gap_s / 2, -3.2, +3.0, -14.0))
    k += 1
  return cars


def render(cars, calibs, t_frame, t_cycle):
  """CameraFrame list of the cycle ending at t_cycle: camera j is exposed at t_frame(j); calibs = the TRUE mounting."""
  frames = []
  for j, name in enumerate(CAM_NAMES):
    c = calibs[name]
    R, tc = c.T_cam_to_vehicle[:, :3], c.T_cam_to_vehicle[:, 3]
    tf = t_frame(j)
    dets = []
    for car in cars:
      if not car.alive(tf):
        continue
      corners = rect_corners(np.array([car.rel_x(tf), car.y]), 0.0, car.width, car.length)      # FL FR RR RL (vehicle frame)
      pts = np.vstack([corners, [car.rel_x(tf), car.y]])
      kp, ok = [], True
      for p in pts:
        pc = R.T @ (np.array([p[0], p[1], 0.0]) - tc)
        if pc[2] < 0.5:
          ok = False
          break
        u, v, w = c.K @ pc
        u, v = u / w, v / w
        if not (4.0 <= u <= 1275.0 and 4.0 <= v <= 715.0):
          ok = False
          break
        kp += [u, v, 1.0]
      if ok:
        dets.append(Detection(0, 0.9, np.array(kp).reshape(5, 3)))
    gc = c.T_cam_to_vehicle[:, :3].T @ np.array([0.0, 0.0, -1.0])
    frames.append(CameraFrame(name, tf, dets, None, gc))
  return frames


def ego_samples(k):
  """ego samples of cycle k (100 ms): every 50 ms up to the cycle end t = (k + 1) * DT, constant speed, straight."""
  idx = (0, 1, 2) if k == 0 else (1, 2)
  return [EgoSample(round(k * DT + 0.05 * i, 9), EGO_V, 0.0) for i in idx]


class Drive:
  """runs a core through the scene; `events` = {cycle index: callable(core)} applied BEFORE that cycle's step.  Frames of cameras in
  `blocked` (set of names, may be changed by events through `drive.blocked`) are not fed."""

  def __init__(self, make_core, true_calibs, initial_calibs=None, duration=30.0, cars=None, config=None, names=CAM_NAMES):
    self.true = true_calibs
    self.core = make_core(config or TrackerConfig(), [(initial_calibs or true_calibs)[n] for n in names])
    self.cars = cars if cars is not None else traffic(duration)
    self.k = 0
    self.blocked = set(CAM_NAMES) - set(names)       # cameras whose frames are not fed (not in the core, or an untrusted pod)
    self.rename = {}                 # scene camera name -> the name the frames carry (a pod that is known under other names)
    self.unknown = {}                # side -> reason: what the caller (the daemon) knows about an untrusted pod
    self.events = {}
    self.outs = []

  def run(self, n_cycles):
    for _ in range(n_cycles):
      k = self.k
      if k in self.events:
        self.events[k](self)
      t = (k + 1) * DT
      frames = [f for f in render(self.cars, self.true, lambda j: t - 0.01 * (3 - j), t) if f.cam not in self.blocked]
      for f in frames:
        f.cam = self.rename.get(f.cam, f.cam)
      self.outs.append(self.core.step(t, Measurements(frames, None, dict(self.unknown)), ego_samples(k)))
      self.k += 1
    return self.outs
