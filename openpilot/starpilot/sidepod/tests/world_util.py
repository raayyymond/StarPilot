"""Made-up scenes for the reference tracker (track/world): perfect boxes of rectangles on a flat road, two cameras per pod."""
import math
from types import SimpleNamespace

import numpy as np

from openpilot.starpilot.sidepod.track.world import Picture, WorldTracker
from openpilot.starpilot.sidepod.track.world.filters import wrap
from openpilot.starpilot.sidepod.track.world.shape import CORN
from openpilot.starpilot.sidepod.track.zone import ZoneConfig

ZCFG = ZoneConfig(ego_front=3.5, ego_rear=-1.0, ego_half_width=0.9)
LENS = {("left", "front"): (2.5, 0.9, 45.0), ("left", "rear"): (2.4, 0.9, 135.0),
        ("right", "front"): (2.5, -0.9, -45.0), ("right", "rear"): (2.4, -0.9, -135.0)}
AXIS_MAX = 1.15
EGO_V = 10.0


def box(cam, car, ego, score=0.8, own=0, cls=0, factor=1.0):
  """car = (x, y, heading) in the road-fixed frame; ego = (X, Y, psi).  factor: range error (flat-road range x factor).  None: not in view."""
  lx, ly, yaw = LENS[cam]
  c, s = math.cos(ego[2]), math.sin(ego[2])
  dx, dy = car[0] - ego[0], car[1] - ego[1]
  x, y, h = c * dx + s * dy, -s * dx + c * dy, wrap(car[2] - ego[2])
  L, W = (4.6, 1.85) if cls == 0 else (7.5, 2.5)
  ch, sh = math.cos(h), math.sin(h)
  pts = [(x + ch * a * L - sh * b * W, y + sh * a * L + ch * b * W) for a, b in CORN] + [(x, y)]
  az = np.array([math.atan2(py - ly, px - lx) for px, py in pts])
  R = np.array([math.hypot(px - lx, py - ly) for px, py in pts]) * factor
  th = np.array([abs(wrap(a - math.radians(yaw))) for a in az])
  if th[4] >= AXIS_MAX or R[4] > 30:
    return None
  return SimpleNamespace(cls=cls, score=score, own=own, origin=(lx, ly), az=float(az[4]), lr=math.log(R[4]), R=float(R[4]),
                         sigma_az=2 * max(0.13 / R[4], 0.006), sigma_lr=2 * math.hypot(0.06, 0.0045 * R[4] / 0.87),
                         sigma_bias=0.2, from_corners=False, pt_az=az, pt_R=R, pt_theta=th, pt_ok=th < 1.5, pt_cut=np.zeros(5, bool))


def view_fn(cam):
  yaw = math.radians(LENS[cam][2])

  def view(az, R):
    return 0.75 if abs(wrap(az - yaw)) < math.radians(60) and R < 30 else 0.0
  return view


def open_rays(cam):
  """line points far away in every direction of the camera: everything near is seen empty."""
  yaw = math.radians(LENS[cam][2])
  az = yaw + np.linspace(-1.4, 1.4, 141)          # symmetric about the axis: a mirrored scene sees mirrored rays
  return az, np.full(len(az), 40.0)


class World:
  """drive along +x at speed v; cars = {name: callable(t) -> (x, y, heading) or None}; per car options of `box` by name."""

  def __init__(self, side="left", v=EGO_V, sides=None, cfg=None, rules=None):
    self.side, self.v, self.t, self.k = side, v, 0.0, 0
    self.trk = WorldTracker(ZCFG, cfg, sides or (side,), rules=rules)

  def pose(self, t):
    return (self.v * t, 0.0, 0.0)

  def picture(self, t, view, cars, rays=False, edges=None, **opts):
    cam = (self.side, view)
    boxes = []
    for name, f in cars.items():
      p = f(t)
      if p is None:
        continue
      b = box(cam, p, self.pose(t), **opts.get(name, {}))
      if b is not None:
        boxes.append(b)
    lx, ly, _ = LENS[cam]
    r = open_rays(cam) if rays else (np.zeros(0), np.zeros(0))
    return Picture(t, cam, (lx, ly), self.pose(t), self.v, boxes, view_fn(cam), r, None, edges)

  def run(self, T, cars, **kw):
    """20 Hz per camera, alternating (one picture every 25 ms) -> [(t, answer of the side)]."""
    out = []
    end = self.t + T
    while self.t < end - 1e-9:
      self.trk.frame(self.picture(self.t, "front" if self.k % 2 == 0 else "rear", cars, **kw))
      out.append((self.t, self.trk.answers.get(self.side)))
      self.k += 1
      self.t += 0.025
    return out


def standing(x, y, h=0.0):
  return lambda t: (x, y, h)


def moving(x, y, vx, h=0.0):
  return lambda t: (x + vx * t, y, h)
