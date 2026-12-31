"""Synthetic scenes for the own-body outline learner: a made-up lens, mounting and car shape in round numbers.  Nothing here describes a
real car.  Per cell: body paint (a tone and one fixed seam), road (random texture looked up at the road point, shifted by the distance
driven) and sky."""
import numpy as np

from openpilot.starpilot.sidepod import calibration, ownmask

W = 480
HALF_WIDTH = 0.9
ENDS = (-1.0, 4.0)        # rear and front end of the made-up car along x, m


def model(role="front", side="left", yaw=None, pitch=30.0, roll=0.0, height=0.9, lateral=0.95, cam=None, lines=1080):
  """the lens and mounting told to the learner.  A right pod is the exact mirror of a left one."""
  s = 1.0 if side == "left" else -1.0
  if yaw is None:
    yaw = 45.0 if role == "front" else 135.0
  lens = calibration.Lens(560.0, 560.0, 959.5, (lines - 1) / 2, (0.0, 0.0, 0.0, 0.0), 80.0)
  cam = (0 if role == "front" else 1) if cam is None else cam
  return calibration.CameraModel(cam, 1920, lines, lens, 130.0, (2.0, s * lateral, height), s * yaw, pitch, s * roll)


class Scene:
  def __init__(self, role="front", side="left", seed=1, turn=0.0, mirrored=False, alternate=False, night=False, dirt=0, box=None, curb=None,
               bump=None, lines=1080, cover=0.0, noise=1.5, mounting=(0, 0, 0), off=(0, 0, 0)):
    """turn: the pod really stands this many degrees further out than told.  box: gap of a box-shaped object from our side, m.  curb: gap of
    a curb, m.  bump: (first row, last row, degrees): the body edge stands out there.  cover: this share of the rows, in bands, is hidden behind
    something flat that never changes.  noise: sensor noise, grey levels.  mounting: (yaw, pitch, roll) told, degrees from the nominal
    mounting.  off: (yaw, pitch, roll) the true mounting differs from the told one."""
    self.side, self.role, self.sign = side, role, 1.0 if side == "left" else -1.0
    base = (45.0 if role == "front" else 135.0) + mounting[0]
    self.model = model(role, side, yaw=base, pitch=30.0 + mounting[1], roll=mounting[2], lines=lines)
    self.h = lines // 4
    yaw = abs(self.model.yaw_deg) + (turn if role == "front" else -turn)            # outward: the front camera turns away from the car side
    true = model(role, side, yaw=yaw + off[0], pitch=30.0 + mounting[1] + off[1], roll=mounting[2] + off[2], lines=lines)
    lens = true.lens
    rays = ownmask.lens_rays(1920, lines, lens.fx, lens.fy, lens.cx, lens.cy, tuple(lens.k)) @ true.rotation().T
    self.rays, p = rays, np.array(true.position)
    a = np.degrees(np.arcsin(np.clip(self.sign * rays[..., 1], -1, 1)))
    el = np.degrees(np.arcsin(np.clip(rays[..., 2], -1, 1)))
    inset = 2.0 + 0.7 * np.sin(3.0 * np.radians(el))                                  # degrees inside the body plane
    if bump is not None:
      inset[bump[0]:bump[1]] -= bump[2]
    self.body = a <= -inset
    self.seam = self.body & (np.abs(a + inset + 8.0) < 0.3)
    self.road = rays[..., 2] < -0.012
    with np.errstate(divide="ignore", invalid="ignore"):
      r = np.where(self.road, p[2] / -rays[..., 2], 0.0)
    self.x = p[0] + r * rays[..., 0]
    self.lat = self.sign * (p[1] + r * rays[..., 1])                                  # towards the world on this side
    self.box = np.zeros((self.h, W), bool)
    if box is not None:
      ahead = (p[0] + 0.5, p[0] + 2.5) if role == "front" else (p[0] - 2.5, p[0] - 0.5)
      lo = np.array([ahead[0], HALF_WIDTH + box, 0.0])
      hi = np.array([ahead[1], HALF_WIDTH + box + 0.6, 1.0])
      d = rays * np.array([1.0, self.sign, 1.0])
      o = np.array([p[0], self.sign * p[1], p[2]])
      with np.errstate(divide="ignore", invalid="ignore"):
        t0, t1 = (lo - o) / d, (hi - o) / d
      near, far = np.max(np.minimum(t0, t1), -1), np.min(np.maximum(t0, t1), -1)
      self.box = (far >= near) & (far > 0) & ~self.body
    self.curb, self.noise = curb, noise
    self.covered = np.arange(self.h) % 40 < cover * 40
    rng = np.random.default_rng(seed)
    self.table = rng.uniform(40.0, 140.0, (1024, 1024)).astype(np.float32)
    self.seed, self.mirrored, self.alternate, self.night = seed, mirrored, alternate, night
    self.dirt = np.ones((self.h, W), np.float32)
    yy, xx = np.mgrid[:self.h, :W]
    q = np.random.default_rng(seed + 7)
    for _ in range(dirt):
      cx, cy, r0 = q.uniform(40, 440), q.uniform(70, 250), q.uniform(12, 25)
      self.dirt[np.hypot(xx - (cx if side == "left" else W - 1 - cx), yy - cy) < r0] = 0.3

  def true_columns(self):
    """the first body cell per row, seen from the world side."""
    car_right = (self.role == "front") == (self.side == "left")
    body = self.body if car_right else self.body[:, ::-1]
    c = np.where(body.any(1), body.argmax(1), W - 1)
    return c if car_right else W - 1 - c

  def picture(self, i, travel):
    rng = np.random.default_rng([self.seed, i])
    # the grain of the road has no direction that stays: it is turned and shifted anew for every picture
    turn = rng.uniform(0.0, np.pi)
    ahead, aside = self.x + travel, self.lat + rng.uniform(0.0, 3.0)
    u = ((np.cos(turn) * ahead - np.sin(turn) * aside) / 0.2).astype(int) % 1024
    v = ((np.sin(turn) * ahead + np.cos(turn) * aside) / 0.2).astype(int) % 1024
    road = self.table[u, v]
    g = np.where(self.road, road, 205.0).astype(np.float32)
    if self.curb is not None:
      g[self.road & (self.lat - HALF_WIDTH >= self.curb) & (self.lat - HALF_WIDTH < self.curb + 0.1)] = 230.0
    g[self.box] = 30.0
    tone = 20.0 if self.alternate and i % 2 else 180.0
    paint = np.full((self.h, W), tone, np.float32)
    if self.mirrored:
      paint += 0.5 * (np.roll(road, 37, axis=0) - 90.0)
    g = np.where(self.body, paint, g)
    g[self.seam] = tone * 0.6
    g *= self.dirt
    g[self.covered] = 120.0
    g += rng.normal(0.0, self.noise, g.shape).astype(np.float32)[:, ::1 if self.side == "left" else -1]
    if self.night:
      g = 30.0 + (g - 90.0) / 6.0 + rng.normal(0.0, 1.0, g.shape).astype(np.float32)[:, ::1 if self.side == "left" else -1]
    return np.clip(g, 0, 255).astype(np.uint8)


class Drive:
  """feeds a learner pictures of a scene, one a time step, the distance and the clock running on over calls."""

  def __init__(self, learner, speed=15.0):
    self.learner, self.speed, self.i, self.travel, self.events = learner, speed, 0, 0.0, []

  def run(self, scene, steps, speed=None, picture=None):
    v = self.speed if speed is None else speed
    out = []
    for _ in range(steps):
      g = scene.picture(self.i, self.travel) if picture is None else picture
      e = self.learner.picture(float(self.i), v, g)
      if e is not None:
        out.append(e)
      self.i += 1
      self.travel += v
    self.events += out
    return out


def error_px(columns, scene, prior):
  """90 % of the distance of a line from the true edge over the road rows, sensor px."""
  columns = np.asarray(columns)
  road = prior.road_rows(columns)
  return float(np.percentile(np.abs(columns - scene.true_columns())[road], 90)) * 4
