"""Our own car in a pod camera picture, and the rule that ignores vehicle detections lying on it (design owncar-mask, version 1).

Outline: everything inboard of the body plane, the plane through the lens parallel to the side of our car (the pod sits on the body, so
what is on the car side of that plane is our car or lies behind it).  It needs only the lens and the pod mounting angles of the
calibration in force: no car dimensions, no learning; a right pod is the mirror image.  A camera whose calibration is not usable (none,
or "pod moved": status recalibrating) has no outline and nothing is ignored.

Rule: a vehicle box (car, largeVehicle) is ignored when its centre or at least 2 of its 4 corners are on our car; a person, rider or
two-wheeler only when the centre is.  The plane also covers our own lane ahead of and behind us, and a vehicle partly in that lane can
reach into the zone (which extends behind our rear edge): a box whose centre lies on the road ahead of our front bumper (forward camera)
or behind our rear edge (rear camera) is never ignored.

Pixels are SENSOR pixels, as the pod sends them.  The mask has 1 / SCALE of the sensor size; a point outside the picture is not on our car.
"""
from functools import lru_cache
import math

import numpy as np

from openpilot.starpilot.sidepod.podcal.lens import rising_end

SCALE = 4                        # sensor pixels per mask pixel
VEHICLES = (0, 1)                # car, largeVehicle (the CLASSES numbers of podtrackd)
CORNERS_ON_CAR = 2               # design: 2, not 1 (1 would ignore real cars close beside us)
CENTRE = 4                       # keypoints 0..3 are the corners, 4 is the centre


@lru_cache(maxsize=8)
def lens_rays(width, height, fx, fy, cx, cy, k):
  """unit rays (h, w, 3) in the camera frame of the mask pixel centres; NaN where the lens model has no angle.  Once per lens."""
  u = (np.arange(width // SCALE) + 0.5) * SCALE - 0.5
  v = (np.arange(height // SCALE) + 0.5) * SCALE - 0.5
  xd, yd = np.meshgrid((u - cx) / fx, (v - cy) / fy)
  rd = np.hypot(xd, yd)

  def poly(t):
    t2 = t * t
    return t * (1 + t2 * (k[0] + t2 * (k[1] + t2 * (k[2] + t2 * k[3]))))

  end = rising_end(k)
  th = np.minimum(rd, end)
  for _ in range(20):
    t2 = th * th
    slope = 1 + t2 * (3 * k[0] + t2 * (5 * k[1] + t2 * (7 * k[2] + t2 * 9 * k[3])))
    th = np.clip(th - (poly(th) - rd) / np.maximum(slope, 1e-3), 0.0, end)
  s = np.sin(th) / np.maximum(rd, 1e-12)
  rays = np.stack([s * xd, s * yd, np.cos(th)], axis=-1)
  rays[~(np.abs(poly(th) - rd) < 1e-6)] = np.nan
  return rays


class OwnCar:
  """our own car as one camera sees it: built once per calibration of that camera."""

  def __init__(self, model, T_cam_to_vehicle, side, front_bumper_x=None, rear_bumper_x=None):
    """model: the lens (`calibration.CameraModel`); T_cam_to_vehicle: the 3 x 4 mounting in force; side: "left" / "right";
    front_bumper_x (forward camera) / rear_bumper_x (rear camera): our front and rear edge, m in the vehicle frame (`build`)."""
    T = np.asarray(T_cam_to_vehicle, float)
    self.model, self.R, self.p = model, T[:, :3], T[:, 3]
    self.sign = 1.0 if side == "left" else -1.0
    self.front_bumper_x, self.rear_bumper_x = front_bumper_x, rear_bumper_x
    self.width, self.height = model.width, model.height
    lens = model.lens
    rays = lens_rays(model.width, model.height, lens.fx, lens.fy, lens.cx, lens.cy, tuple(lens.k))
    with np.errstate(invalid="ignore"):
      self.mask = self.sign * (rays @ self.R[1]) < 0.0       # the ray goes from the lens towards the car side; False for NaN

  def on_car(self, u, v):
    if not (0 <= u < self.width and 0 <= v < self.height):   # also False for NaN
      return False
    i, j = int(v) // SCALE, int(u) // SCALE
    return i < self.mask.shape[0] and j < self.mask.shape[1] and bool(self.mask[i, j])

  def _beyond_our_ends(self, u, v):
    """True when the road point of the pixel lies ahead of our front edge (forward camera) or behind our rear edge (rear camera)."""
    front = self.front_bumper_x is not None
    edge = self.front_bumper_x if front else self.rear_bumper_x
    if edge is None:
      return False
    ray, _ = self.model.pixel_to_ray(float(u), float(v))
    d = self.R @ ray
    way = 1.0 if front else -1.0
    if not d[2] < -1e-6:                                     # at or above the horizon: infinitely far that way
      return bool(way * d[0] > 0.0)
    return bool(way * (self.p[0] + d[0] * self.p[2] / -d[2] - edge) > 0.0)

  def ignores(self, cls, kx, ky):
    """True when this detection (class number, 5 keypoint x and y in sensor pixels) is to be ignored.  Malformed arrays: False."""
    if len(kx) != 5 or len(ky) != 5:
      return False
    hit = self.on_car(kx[CENTRE], ky[CENTRE])
    if not hit and cls in VEHICLES:
      hit = sum(self.on_car(kx[i], ky[i]) for i in range(CENTRE)) >= CORNERS_ON_CAR
    if hit and self._beyond_our_ends(kx[CENTRE], ky[CENTRE]):
      return False
    return hit

  # ---- for pictures (review tool)
  def _picture_lines(self, directions):
    """vehicle-frame directions from the lens -> polylines [[(u, v), ...]] of the parts that fall inside the picture."""
    limit = min(math.radians(100.0), rising_end(tuple(self.model.lens.k)))
    lines, cur = [], []
    for d in directions:
      c = self.R.T @ d
      u, v = self.model.ray_to_pixel(c)
      if math.atan2(math.hypot(c[0], c[1]), c[2]) <= limit and 0 <= u < self.width and 0 <= v < self.height:
        cur.append((float(u), float(v)))
      else:
        lines.append(cur)
        cur = []
    lines.append(cur)
    return [p for p in lines if len(p) >= 2]

  def outline(self):
    """the edge of the masked region in sensor pixels."""
    return self._picture_lines(np.array((math.cos(a), 0.0, math.sin(a))) for a in np.radians(np.arange(-180.0, 180.5, 0.5)))

  def bumper_line(self):
    """the road line level with our front (forward camera) or rear (rear camera) edge, on the car side of the plane; [] without one."""
    edge = self.front_bumper_x if self.front_bumper_x is not None else self.rear_bumper_x
    if edge is None:
      return []
    out = [np.array((edge - self.p[0], -self.sign * y, -self.p[2])) for y in np.arange(0.0, 8.0, 0.1)]
    return self._picture_lines(d / np.linalg.norm(d) for d in out)


def build(model, T_cam_to_vehicle, side, front_x, rear_x):
  """the ONE constructor with both ends of our car (service and review tool): a forward camera gets the front edge, a rear one the rear."""
  forward = bool(np.asarray(T_cam_to_vehicle, float)[0, 2] > 0.0)
  return OwnCar(model, T_cam_to_vehicle, side, front_x if forward else None, None if forward else rear_x)


def for_camera(spec, zone):
  """-> `OwnCar` of a `calsnap.CamSpec` (zone: the ego car `ZoneConfig` of the snapshot), or None: no valid calibration, nothing ignored."""
  if spec is None or not spec.usable:
    return None
  return build(spec.model, spec.calib.T_cam_to_vehicle, spec.side,
               None if zone is None else zone.ego_front, None if zone is None else zone.ego_rear)
