"""Measurement model: one pose detection (box, score, class, 5 footprint keypoints) -> a point on the driving plane
with a range-dependent 2x2 covariance.  Extracted unchanged (numerics) from npu/track/measurement.py.

Frames
  camera plane frame: 2D (right, forward) on the fixed per-camera road plane n.p = h (camera frame, n points down,
  h = camera height).  The tracker works in the vehicle frame; the caller maps (point, covariance) with
  `CamGeom.to_vehicle` (a fixed 2D rigid transform in the product).

Estimators
  centre     centre keypoint (index 4) on the fixed plane                                  ('centre')
  rect       class-median rectangle fitted on the plane to the confident corner / border / centre keypoints
             (handles cut-off cars: a border keypoint only constrains an adjacent edge)       ('rect', 'rect_clip')
  rect_img   beyond RECT_IMG_MIN m: the same rectangle with the plane ORIENTATION but free height, fitted to the
             keypoint reprojections: range from the footprint size prior, not from the plane height ('rect_img')
Noise model: sigma along the camera ray (range) and across it, fitted to the single-frame error tables (NOISE_TABLE /
fit_sigma), then inflated for clipped footprints, few confident keypoints and low detection score.
"""
# ruff: noqa: C408  (dict(...) calls kept as in the research code)
import math

import numpy as np

KCONF = 0.3          # keypoint confidence threshold
DET_CONF = 0.2       # detection score floor of the measurement path
BORDER = 12.0        # px: keypoint this close to the image edge = "footprint continues outside"
RECT_IMG_MIN = 10.0  # m: from here the size-prior footprint fit replaces the fixed-plane range
VEH = (0, 1)
# class-aware selection of one image's measurements (select_meas).  None = off (research configuration of record).
DET_CONF_CLS = None
FAR_CONF = None
FAR_MIN = 30.0
VEH_ON_TWO_IOU = None
VEH_DEDUP_IOU = None
PRIOR_WL = {0: (1.93, 4.62), 1: (2.55, 6.9), 2: (0.7, 1.9), 3: (0.6, 0.6), 4: (0.6, 1.8)}
TEMPLATE_FL = np.array([[1, 1], [1, -1], [-1, -1], [-1, 1], [0, 0]], float)  # FL FR RR RL C in (front, left) half units

# ---------------------------------------------------------------- noise model
NOISE_TABLE = {
  'plane': [(6.0, 0.55), (15.0, 1.09), (29.0, 2.95), (55.0, 8.7)],
  'rect_img': [(29.0, 1.95), (55.0, 4.15)],
}
MED_TO_SIGMA = 1.40   # range-dominated error: median |e| ~ 0.674 sigma_r (x1.06 for the cross-range part)
CROSS_RATIO = 0.5     # cross-range / range sigma of the white part
CROSS_FLOOR = 0.20    # m, near-field cross-range sigma
H_NOM = 1.95          # m, mean PandaSet camera height


def fit_sigma(table):
  """sigma_r(r)^2 = a0 + a2 r^2 + a4 r^4, non-negative least squares on relative error. Returns (a0, a2, a4)."""
  r = np.array([t[0] for t in table])
  s2 = (MED_TO_SIGMA * np.array([t[1] for t in table])) ** 2
  A = np.stack([np.ones_like(r), r ** 2, r ** 4], 1) / s2[:, None]
  keep = [0, 1, 2]
  while True:
    c = np.zeros(3)
    c[keep] = np.linalg.lstsq(A[:, keep], np.ones(len(r)), rcond=None)[0]
    if (c >= 0).all():
      return tuple(float(v) for v in c)
    keep.remove(int(np.argmin(np.where(np.isin(np.arange(3), keep), c, np.inf))))


SIGMA_COEF = {k: fit_sigma(v) for k, v in NOISE_TABLE.items()}
# a0 + a2 r^2 = per-frame (white) part, a4 r^4 = (r^2 b / h)^2 = slowly varying plane bias (kalman bias state)
B_SIGMA = math.sqrt(SIGMA_COEF['plane'][2]) * H_NOM


def sigma_range(r, kind, white=False):
  """1-sigma range error (m) at range r.  white=True: per-frame part only (the bias is in the filter state)."""
  a0, a2, a4 = SIGMA_COEF['rect_img' if kind == 'rect_img' else 'plane']
  if white and kind != 'rect_img':
    a4 = 0.0
  return math.sqrt(a0 + a2 * r * r + a4 * r ** 4)


def covariance(p, kind, score, n_conf, clipped, white=True):
  """2x2 covariance in the camera plane frame for an estimate at plane point p (camera at the origin)."""
  r = max(1.0, float(np.hypot(p[0], p[1])))
  sr = sigma_range(r, kind, white)
  sw = sigma_range(r, kind, True) ** 2 - sigma_range(0.0, kind, True) ** 2
  st = math.hypot(CROSS_FLOOR, CROSS_RATIO * math.sqrt(max(0.0, sw)))
  f = 1.0
  if clipped:                 # 0-1 corners in view: nearest point 0.5-0.6 m median, the centre is less certain
    sr, st = max(sr, 0.9), max(st, 0.6)
  if n_conf <= 1:             # a single confident keypoint
    f *= 1.5
  f *= 1.0 + 2.0 * max(0.0, 0.5 - score) / 0.4   # x1 at score >= 0.5, x3 at 0.1 (variance)
  u = np.array([p[0], p[1]]) / r                  # along the ray
  v = np.array([-u[1], u[0]])
  return f * (sr * sr * np.outer(u, u) + st * st * np.outer(v, v))


# ---------------------------------------------------------------- geometry
def plane_basis(n):
  """(right, forward) unit vectors of the plane frame."""
  n = np.asarray(n, float)
  f = np.array([0, 0, 1.0]) - n * n[2]
  f /= np.linalg.norm(f)
  rt = np.cross(n, f)
  if rt[0] < 0:
    rt = -rt
  return rt, f


def ground(uv, Kinv, n, h, rt, fw):
  """pixel -> ((right, forward), 3D camera point) on the plane, None above the horizon."""
  r = Kinv @ np.array([uv[0], uv[1], 1.0])
  d = n @ r
  if d <= 1e-6:
    return None, None
  P = r * (h / d)
  return np.array([P @ rt, P @ fw]), P


def rect_pts(x, w, l):
  """(x, y, theta) -> FL FR RR RL in (right, forward)."""
  c, s = math.cos(x[2]), math.sin(x[2])
  T = np.array([[-w / 2, l / 2], [w / 2, l / 2], [w / 2, -l / 2], [-w / 2, -l / 2]])
  return T @ np.array([[c, s], [-s, c]]) + x[:2]


def seg_dist(p, a, b):
  ab = b - a
  t = min(1.0, max(0.0, float((p - a) @ ab) / max(1e-12, float(ab @ ab))))
  q = p - a - t * ab
  return math.hypot(q[0], q[1])


def _rect_res(x, corner, border, centre, w, l):
  R = rect_pts(x, w, l)
  r = []
  for i, p in corner:
    r += [p[0] - R[i, 0], p[1] - R[i, 1]]
  for i, p in border:
    r.append(min(seg_dist(p, R[i], R[(i + 1) % 4]), seg_dist(p, R[i], R[(i - 1) % 4])))
  if centre is not None:
    r += [0.5 * (centre[0] - x[0]), 0.5 * (centre[1] - x[1])]
  return np.array(r)


def gauss_newton(fun, x0, iters=12, f_scale=0.5, eps=1e-4, lm=1e-3):
  """Levenberg-Marquardt with numeric Jacobian and soft-L1 IRLS weights (scipy soft_l1 equivalent)."""
  x = np.array(x0, float)
  r = fun(x)
  for _ in range(iters):
    J = np.empty((len(r), len(x)))
    for k in range(len(x)):
      dx = np.zeros(len(x))
      dx[k] = eps
      J[:, k] = (fun(x + dx) - r) / eps
    wgt = 1.0 / np.sqrt(1.0 + (r / f_scale) ** 2)  # soft_l1: rho' = 1/sqrt(1+z)
    A = J.T @ (J * wgt[:, None])
    g = J.T @ (wgt * r)
    step = np.linalg.solve(A + lm * np.diag(np.diag(A) + 1e-9), -g)
    xn = x + step
    rn = fun(xn)
    if rn @ rn < r @ r:
      x, r = xn, rn
      lm *= 0.3
      if np.abs(step).max() < 1e-4:
        break
    else:
      lm *= 10
  return x, r


def fit_rect(corner, border, centre, w, l):
  """corner/border: lists of (index, plane pt); centre: plane pt or None -> (x, y, theta, rms) or None."""
  nc = len(corner) + len(border)
  if nc < 2 and not (nc == 1 and centre is not None):
    return None
  pts = [p for _, p in corner] + [p for _, p in border] + ([centre] if centre is not None else [])
  m = np.mean(pts, 0)
  T = rect_pts(np.zeros(3), w, l)
  starts = []
  if len(corner) >= 2:  # closed-form heading from a labelled corner pair
    (i, a), (j, b) = corner[0], corner[1]
    d, dt = b - a, T[j] - T[i]
    starts.append(math.atan2(dt[0], dt[1]) - math.atan2(d[0], d[1]))
  else:
    starts = [0.0, math.pi / 2, math.pi, -math.pi / 2]
  best = None
  for th in starts:
    x, r = gauss_newton(lambda x: _rect_res(x, corner, border, centre, w, l), [m[0], m[1], th])
    c = float(r @ r)
    if best is None or c < best[1]:
      best = (x, c, len(r))
  x = best[0]
  return np.array([x[0], x[1], x[2], math.sqrt(best[1] / best[2])])


def fit_rect_img(uv, idx, K, n, rt, fw, w, l, c0, psi0):
  """rectangle (class prior size) with the plane orientation, free 3D centre and yaw, fitted to the pixel positions
  uv[idx] (in-image keypoints, index 0..4). Returns (3D centre, rms px) or None."""
  up = -np.asarray(n, float)
  K = np.asarray(K, float)
  cf, cr = np.cross(up, fw), np.cross(up, rt)
  a = TEMPLATE_FL[:, 0:1] * l / 2
  b = TEMPLATE_FL[:, 1:2] * w / 2

  def pts(x):
    c, s = math.cos(x[3]), math.sin(x[3])
    return x[:3][None] + a * (c * fw + s * rt)[None] + b * (c * cf + s * cr)[None]

  def res(x):
    P = pts(x)[idx]
    q = P @ K.T
    z = np.maximum(q[:, 2:3], 0.1)
    return (q[:, :2] / z - uv[idx]).ravel()
  x, r = gauss_newton(res, np.r_[c0, psi0], iters=15, f_scale=4.0)
  if x[2] < 0.5:
    return None
  return x[:3], float(np.sqrt(np.mean(r ** 2)))


# ---------------------------------------------------------------- camera
class CamGeom:
  """Per-camera intrinsics + road plane + (per image) the camera-to-vehicle 2D mapping."""

  def __init__(self, K, n, h, W=1280, H=720):
    self.K = np.asarray(K, float)
    self.Kinv = np.linalg.inv(self.K)
    self.n = np.asarray(n, float)
    self.h = float(h)
    self.rt, self.fw = plane_basis(self.n)
    self.W, self.H = W, H
    self.M = None  # 2x3: camera 3D -> vehicle 2D (linear part)
    self.b = None

  def set_vehicle(self, M, b):
    self.M, self.b = np.asarray(M, float), np.asarray(b, float)

  def plane_to_3d(self, p):
    return p[0] * self.rt + p[1] * self.fw + self.h * self.n

  def to_vehicle(self, P3, R2):
    """3D camera point + plane-frame covariance -> vehicle 2D point + covariance."""
    J = self.M @ np.stack([self.rt, self.fw], 1)
    return self.M @ P3 + self.b, J @ R2 @ J.T

  def ground_px(self, uv):
    return ground(uv, self.Kinv, self.n, self.h, self.rt, self.fw)


def _box_iou(a, b):
  x1, y1 = max(a[0], b[0]), max(a[1], b[1])
  x2, y2 = min(a[2], b[2]), min(a[3], b[3])
  i = max(0.0, x2 - x1) * max(0.0, y2 - y1)
  u = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - i
  return i / u if u > 0 else 0.0


def select_meas(meas):
  """Class-aware selection over the measurements of ONE image, after measure().  Every rule is off while its
  constant is None (all are None in the configuration of record)."""
  if DET_CONF_CLS is None and FAR_CONF is None and VEH_ON_TWO_IOU is None and VEH_DEDUP_IOU is None:
    return meas
  out = []
  for m in sorted(meas, key=lambda m: -m['score']):
    c, s = int(m['cls']), m['score']
    if DET_CONF_CLS is not None and s < DET_CONF_CLS.get(c, DET_CONF):
      continue
    if FAR_CONF is not None and c in VEH and s < FAR_CONF and float(np.hypot(*m['z_cam'])) > FAR_MIN:
      continue
    if c in VEH and VEH_ON_TWO_IOU is not None and any(o['cls'] not in VEH and _box_iou(m['box'], o['box']) >= VEH_ON_TWO_IOU for o in out):
      continue
    if c in VEH and VEH_DEDUP_IOU is not None and any(o['cls'] in VEH and _box_iou(m['box'], o['box']) >= VEH_DEDUP_IOU for o in out):
      continue
    out.append(m)
  return out


def measure(det, cam, kconf=KCONF, use_rect_img=True, want_size=False):
  """det: dict(box (4,), score, cls, kpts (5,3) source px). Returns dict or None:
     z (2,) / R (2,2) in the camera plane frame, P3 (3D camera point of the estimate), kind, yaw (plane frame theta
     or None), n_conf, clipped.  want_size: also return 'c_size', the free-height size-prior footprint centre (3D,
     camera frame) when >= 2 corners + 1 more keypoint are in the image (plane_state observations)."""
  score = float(det['score'])
  if score < DET_CONF:
    return None
  k = np.asarray(det['kpts'], float)
  cls = int(det['cls'])
  W, H = cam.W, cam.H
  corner, border, centre = [], [], None
  inimg = []
  for j in range(5):
    if k[j, 2] < kconf:
      continue
    u, v = k[j, 0], k[j, 1]
    onb = u < BORDER or v < BORDER or u > W - 1 - BORDER or v > H - 1 - BORDER
    p, P = cam.ground_px((min(max(u, 0.0), W - 1.0), min(max(v, 0.0), H - 1.0)))
    if p is None:
      continue
    if j == 4:
      if not onb:
        centre = p
        inimg.append(4)
    elif onb:
      border.append((j, p))
    else:
      corner.append((j, p))
      inimg.append(j)
  n_conf = len(corner) + len(border) + (centre is not None)
  if n_conf == 0:
    # no usable keypoint: fall back to the box bottom centre (pedestrian-style), heavily inflated
    bx = det['box']
    p, P = cam.ground_px(((bx[0] + bx[2]) / 2, min(bx[3], H - 1.0)))
    if p is None:
      return None
    R = covariance(p, 'centre', score, 1, True) * 4.0
    return dict(z=p, R=R, P3=P, kind='box', yaw=None, n_conf=0, clipped=True, plane=True)
  yaw = None
  clipped = len(corner) < 2
  if cls in VEH:
    w, l = PRIOR_WL[cls]
    fr = fit_rect(corner, border, centre, w, l)
    if fr is not None:
      z, yaw = fr[:2], float(fr[2])
      kind = 'rect_clip' if clipped else 'rect'
    elif centre is not None:
      z, kind = centre, 'centre'
    else:
      pts = [p for _, p in corner + border]
      z, kind = np.mean(pts, 0), 'centre'
    P3 = cam.plane_to_3d(z)
    rng = float(np.hypot(*z))
    c_size = None
    if (use_rect_img and rng > RECT_IMG_MIN or want_size and rng > 5.0) and len(inimg) >= 3 and len(corner) >= 2:
      uv = k[:, :2]
      out = fit_rect_img(uv, np.array(inimg), cam.K, cam.n, cam.rt, cam.fw, w, l, P3, -(yaw if yaw is not None else 0.0))
      if out is not None and out[1] < 8.0:
        c3 = out[0]
        z2 = np.array([c3 @ cam.rt, c3 @ cam.fw])
        if abs(np.hypot(*z2) - rng) < 0.6 * rng:
          c_size = c3
          if use_rect_img and rng > RECT_IMG_MIN:
            z, P3, kind = z2, cam.plane_to_3d(z2), 'rect_img'
  else:
    if centre is not None:
      z = centre
    else:
      z = np.mean([p for _, p in corner + border], 0)
    P3, kind = cam.plane_to_3d(z), 'centre'
  R = covariance(z, kind, score, n_conf, clipped and cls in VEH)
  # R = per-frame (white) covariance; plane=True: the estimate carries the plane bias (kalman.bias_col)
  return dict(z=np.asarray(z, float), R=R, P3=P3, kind=kind, yaw=yaw, n_conf=n_conf, clipped=clipped,
              plane=kind != 'rect_img', c_size=c_size if cls in VEH else None)
