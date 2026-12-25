"""The frame chain of the pod calibration, written once (design POD_CALIBRATION_DESIGN.md 3.1; tested in test_podcal_frames.py).

Frames
  V   vehicle: x forward, y left, z up, origin rear-axle centre on the ground (track/types.py).
  S   sensord message: the three numbers `accelerometer.acceleration.v` / `gyroscope.gyroUncalibrated.v` as published.
  D   openpilot device frame: x forward (camera direction), y right, z down.
  K   calibrated frame: D turned by the road-camera calibration (`rpyCalib`); x forward, y right, z down.
  I   pod IMU frame.     B  pod body: x along the panel towards the camera that is forward on a left pod (body slot 0), y outward, z up.
  C   camera optical: x right, y down, z forward.

`R_ab` takes a vector given in b to the same vector given in a.  Every hop is one function; no sign is hidden inside another.

FINDING against the design (3.1 row 1, "sensord publishes [y, -x, z] = openpilot device frame"): the numbers `sensord` publishes are
NOT the device frame.  The consumer of record, selfdrive/locationd/locationd.py, uses `[-v[2], -v[1], -v[0]]` for both sensors to get
the device frame; recorded comma routes agree (at rest S = (+g, 0, 0) roughly, i.e. D z = -g, the specific force pointing up).
`DEVICE_FROM_SENSORD` is that map, and test_podcal_frames.py checks it on a real route when one is available.

Left and right pods are one unit: the left pod's B has the directions of V, the right pod's B is V turned 180 deg about z, so the
nominal R_VB is the identity (left) or Rz(180 deg) (right).  Body slot 0 / 1 are at yaw 45 / 135 deg in B, 30 deg down.
`physical` in this module means the BODY SLOT: which wire camera sits in which slot is the facade's `flip`.
Roles by side: left: slot 0 = forward role, slot 1 = rear; right: slot 0 = rear, slot 1 = forward.
"""
import math

import numpy as np

from . import rot

G = 9.80665
ROLE_FORWARD, ROLE_REAR = 0, 1
LEFT, RIGHT = "left", "right"
SIDES = (LEFT, RIGHT)
NOMINAL_CAMERA_YAW_DEG = {0: 45.0, 1: 135.0}      # physical camera, in B
NOMINAL_PITCH_DOWN_DEG = 30.0

# ---- comma chain: S -> D -> K -> V
DEVICE_FROM_SENSORD = np.array([[0.0, 0, -1], [0, -1.0, 0], [-1.0, 0, 0]])   # D = (-S2, -S1, -S0): locationd.py
VEHICLE_FROM_CALIBRATED = np.diag([1.0, -1.0, -1.0])                         # K (x fwd, y right, z down) -> V (x fwd, y left, z up)
# camera optical -> V when yaw = pitch = roll = 0 (the camera looks along +x of V; same matrix as sidepod/calibration.py)
VEHICLE_FROM_OPTICAL_LEVEL = np.array([[0.0, 0, 1], [-1.0, 0, 0], [0, -1.0, 0]])


def device_from_sensord(v):
  return DEVICE_FROM_SENSORD @ np.asarray(v, float)


def device_from_calibrated(rpy_calib):
  """R_DK = rot_from_euler(rpyCalib) (roll, pitch, yaw); the tracker uses its transpose for the other direction."""
  return rot.from_euler(*rpy_calib)


def calibrated_from_device(rpy_calib):
  return device_from_calibrated(rpy_calib).T


def vehicle_from_device(rpy_calib):
  """R_VD = R_VK R_KD"""
  return VEHICLE_FROM_CALIBRATED @ calibrated_from_device(rpy_calib)


def vehicle_from_sensord(rpy_calib):
  """R_VS = R_VD R_DS: comma message vector -> V"""
  return vehicle_from_device(rpy_calib) @ DEVICE_FROM_SENSORD


# ---- pod chain: I -> B -> V ; B -> C per physical camera
BODY_FROM_IMU_NOMINAL = np.eye(3)       # `bodyFromImu`: the fallback for a pod whose record does not state it (chip axes = body axes)


def vehicle_from_body_nominal(side):
  return np.eye(3) if side == LEFT else rot.rot_z(math.pi)


def body_from_camera(physical, yaw_deg=None, pitch_down_deg=NOMINAL_PITCH_DOWN_DEG, roll_deg=0.0):
  """R_BC of physical camera 0 / 1 of the unit (the same for the left and the right pod): the left pod's B equals V, so this is
  Rz(yaw) Ry(pitch down) Rx(roll) R0 with the yaw of the camera in B."""
  yaw = NOMINAL_CAMERA_YAW_DEG[physical] if yaw_deg is None else yaw_deg
  return rot.from_euler(math.radians(roll_deg), math.radians(pitch_down_deg), math.radians(yaw)) @ VEHICLE_FROM_OPTICAL_LEVEL


def role_of_physical(side, physical):
  """left: physical 0 = forward, 1 = rear; right: physical 0 = rear, 1 = forward"""
  return physical if side == LEFT else 1 - physical


def physical_of_role(side, role):
  return role_of_physical(side, role)       # the map is its own inverse


def nominal_vehicle_from_camera(side, physical):
  return vehicle_from_body_nominal(side) @ body_from_camera(physical)


def travel_sign(role):
  """+1: the direction of travel (+x of V) is in front of a forward-role camera; -1: -x of V is in front of a rear-role camera"""
  return 1.0 if role == ROLE_FORWARD else -1.0


def travel_direction_in_camera(r_vc, role):
  """unit direction of the straight road's lines in the camera frame, the one in front of the camera, for the attitude r_vc"""
  return r_vc.T @ np.array([travel_sign(role), 0.0, 0.0])
