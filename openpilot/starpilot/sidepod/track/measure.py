"""What one detector box tells about where a vehicle is.

The detector's DIRECTION to a vehicle is good (about 0.13 m across the view at every distance).  Its flat-road DISTANCE is off by a
nearly constant factor per car that averaging does not remove; only a changed viewing direction does.  So a box is given as a
direction from the lens and the logarithm of the flat-road range, each with the noise of one picture, plus the size of a SLOW
per-car error b that the tracker carries as a state:

    az = atan2(y - origin_y, x - origin_x) + noise(sigma_az)
    lr = ln |(x, y) - origin| + b + noise(sigma_lr)

No point is dropped for its lens angle: beyond about 65 degrees it is only trusted less, and a box whose centre is too far out (or cut
by the picture edge) can be placed by its inner corners once the tracker knows heading and size (`centre_from_corners`).

Vehicle frame at the exposure (x forward, y left, rear-axle origin); add our heading to `az` for a road-fixed frame.  Pure functions
of one box and one camera model: no state, nothing about which side the pod is on.  The reference for the C++ port.
"""
from dataclasses import dataclass, replace
import math

import numpy as np

# corner offsets from the centre in (length, width) units, x forward / y left: FL FR RR RL, the detector's keypoint order
CORNERS = np.array([[0.5, 0.5], [0.5, -0.5], [-0.5, -0.5], [-0.5, 0.5]])
CENTRE = 4


@dataclass(frozen=True)
class MeasureConfig:
  """noise constants of the measurement model (tuning values; b_sig / b_far deliberately on the high side)."""
  across_m: float = 0.13          # direction noise: metres across the view ...
  az_min: float = 0.006           # ... with a floor in rad
  corr: float = 2.0               # errors repeat from picture to picture: sigma factor
  r_fast: float = 0.06            # log-range noise of one picture
  el: float = 0.0045              # elevation noise (rad): log range gets el * R / lens height
  b_sig: float = 0.30             # slow log-range error at 7 m
  b_near: float = 0.35            # share of b_sig at 3 m and nearer
  b_far: float = 0.40             # from 14 m on
  b_kappa: float = 0.7            # view change (rad) that forgets the slow error to 1 / e
  b_cam: float = 0.5              # and this much is kept when the other camera takes over
  edge_deg: tuple = (63.0, 68.5, 76.0)    # lens angle ...
  edge_factor: tuple = (1.0, 3.0, 5.5)    # ... -> direction sigma factor (0.37 m at 65-72 deg, 0.6-0.8 m beyond, against 0.13)
  trust_rad: float = 1.15         # a centre farther out (66 deg) is a guess: place by the corners
  corner_sigma_m: float = 0.4     # a centre rebuilt from corners: across and along
  corner_max_range: float = 25.0
  border_px: float = 12.0         # a keypoint this close to the picture edge is a cut, not the point itself
  min_vis: float = 0.3
  min_down: float = 0.012         # a ray must point this much down to meet the road
  max_range: float = 90.0


@dataclass
class BoxMeas:
  cls: int
  score: float
  own: int                        # ownmask.CLEAR or ownmask.PARTIAL, as given
  origin: np.ndarray              # lens position on the road (x, y)
  lens_height: float
  az: float | None                # direction of the centre from the lens (None: its ray meets no road)
  lr: float | None                # ln of the flat-road range
  sigma_az: float | None
  sigma_lr: float | None
  sigma_bias: float | None        # start sigma of the slow error at this range
  from_corners: bool              # the centre keypoint is not to be trusted: use centre_from_corners when a shape is known
  pt_az: np.ndarray               # per keypoint (5): direction, flat-road range (NaN: none), lens angle, usable, cut by the picture edge
  pt_R: np.ndarray
  pt_theta: np.ndarray
  pt_ok: np.ndarray
  pt_cut: np.ndarray

  @property
  def R(self):
    return None if self.lr is None else math.exp(self.lr)


def range_bias_sigma(R, cfg=MeasureConfig()):
  """sigma of the slow log-range error of a car at range R (small near by, where the footprint is seen well)."""
  if R < 7.0:
    return cfg.b_sig * (cfg.b_near + (1.0 - cfg.b_near) * max(0.0, R - 3.0) / 4.0)
  return cfg.b_sig + (cfg.b_far - cfg.b_sig) * min(1.0, (R - 7.0) / 7.0)


def bias_keep(view_change_rad, camera_changed, cfg=MeasureConfig()):
  """factor a by which the slow error survives a change of viewing direction (the tracker: b *= a, its covariance row and column
  *= a, its variance += (1 - a^2) sigma_bias^2)."""
  a = math.exp(-abs((view_change_rad + math.pi) % (2 * math.pi) - math.pi) / cfg.b_kappa)
  return a * cfg.b_cam if camera_changed else a


def edge_factor(theta, cfg=MeasureConfig()):
  return float(np.interp(math.degrees(theta), cfg.edge_deg, cfg.edge_factor))


def _sigmas(R, theta, lens_height, cfg):
  az = cfg.corr * max(cfg.across_m / max(R, 0.5), cfg.az_min) * edge_factor(theta, cfg)
  lr = cfg.corr * math.hypot(cfg.r_fast, cfg.el * R / lens_height)
  return az, lr


def measure(model, cls, score, kx, ky, vis, cfg=MeasureConfig(), own=0):
  """model: `calibration.CameraModel` (sensor pixels); kx, ky, vis: the 5 keypoints.  -> `BoxMeas`, or None for a malformed box or
  one with neither a centre on the road nor a usable corner."""
  if not (len(kx) == len(ky) == len(vis) == 5) or not all(math.isfinite(a) for a in (*kx, *ky, *vis, score)):
    return None
  R_mount, p = model.rotation(), np.array(model.position, float)
  h = float(p[2])
  if not h > 0.0:
    return None
  az, rng, th = np.full(5, np.nan), np.full(5, np.nan), np.full(5, np.nan)
  ok, cut = np.zeros(5, bool), np.zeros(5, bool)
  for i in range(5):
    u, v = float(kx[i]), float(ky[i])
    cut[i] = u < cfg.border_px or v < cfg.border_px or u > model.width - 1 - cfg.border_px or v > model.height - 1 - cfg.border_px
    ray, theta = model.pixel_to_ray(u, v)
    d = R_mount @ ray
    if not np.all(np.isfinite(d)):
      continue
    th[i] = theta
    az[i] = math.atan2(d[1], d[0])
    if d[2] < -cfg.min_down:
      rng[i] = max(0.5, min(cfg.max_range, h * math.hypot(d[0], d[1]) / -d[2]))
    ok[i] = not cut[i] and vis[i] >= cfg.min_vis and math.isfinite(rng[i])
  has_centre = bool(math.isfinite(rng[CENTRE]))
  good_centre = has_centre and bool(ok[CENTRE]) and th[CENTRE] <= cfg.trust_rad
  corners = bool(np.any(ok[:CENTRE] & (th[:CENTRE] <= cfg.trust_rad)))
  if not has_centre and not corners:
    return None
  c_az = c_lr = s_az = s_lr = s_b = None
  if has_centre:
    R = float(rng[CENTRE])
    c_az, c_lr = float(az[CENTRE]), math.log(R)
    s_az, s_lr = _sigmas(R, float(th[CENTRE]), h, cfg)
    s_b = range_bias_sigma(R, cfg)
    if not ok[CENTRE]:                             # cut or not visible: a guess at any lens angle
      s_az = max(s_az, cfg.corr * cfg.corner_sigma_m / max(R, 1.5))
  return BoxMeas(int(cls), float(score), int(own), p[:2].copy(), h, c_az, c_lr, s_az, s_lr, s_b, not good_centre,
                 az, rng, th, ok, cut)


def centre_from_corners(m, heading, length, width, cfg=MeasureConfig()):
  """a box whose centre keypoint is not usable, placed by its inner corners and a known shape (heading in the vehicle frame).  The front
  and the rear camera each hold their own end of a long vehicle this way.  -> a new `BoxMeas`, or None when no corner is usable."""
  use = [i for i in range(4) if m.pt_ok[i] and m.pt_theta[i] <= cfg.trust_rad and m.pt_R[i] < cfg.corner_max_range]
  if not use:
    return None
  c, s = math.cos(heading), math.sin(heading)
  centres = []
  for i in use:
    a, b = CORNERS[i] * (length, width)
    centres.append((m.pt_R[i] * math.cos(m.pt_az[i]) - (c * a - s * b), m.pt_R[i] * math.sin(m.pt_az[i]) - (s * a + c * b)))
  d = np.mean(centres, 0)
  R = max(0.5, float(math.hypot(*d)))
  s_az = cfg.corr * cfg.corner_sigma_m / max(R, 1.5)
  s_lr = cfg.corr * max(math.hypot(cfg.r_fast, cfg.el * R / m.lens_height), cfg.corner_sigma_m / max(R, 1.5))
  return replace(m, az=math.atan2(d[1], d[0]), lr=math.log(R), sigma_az=s_az, sigma_lr=s_lr, sigma_bias=range_bias_sigma(R, cfg))


def xy_cov(m):
  """the same measurement for a filter in metres: (point (2,), covariance of one picture (2, 2), slow-error vector (2,)).  The slow
  error adds bias_vec * z (z standard normal, shared by the pictures of one car): total covariance = white + outer(bias_vec, bias_vec).
  None when the box has no centre direction."""
  if m.az is None:
    return None
  R = m.R
  u = np.array([math.cos(m.az), math.sin(m.az)])
  v = np.array([-u[1], u[0]])
  white = (R * m.sigma_lr) ** 2 * np.outer(u, u) + (R * m.sigma_az) ** 2 * np.outer(v, v)
  return m.origin + R * u, white, -R * m.sigma_bias * u       # b > 0 = the shown range is too long
