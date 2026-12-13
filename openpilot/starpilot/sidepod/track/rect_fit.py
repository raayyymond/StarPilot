"""BEV-native rectangle estimation from one pose detection (5 footprint keypoints).
Extracted from npu/bevtrack/rect_fit.py (numerics unchanged; the module-global class prior table became a parameter).

State (vehicle BEV frame, x forward, y left):
    s = [x, y, psi, L, W, dh]     footprint centre, heading, length, width, and the height of the road under this
                                  car relative to the camera's road plane (m, + = road lower than the plane)
Measurement model = keypoint pixels with the detector's measured pixel noise (kpt_sigma), linearised once per
keypoint onto the road plane.  Residuals (whitened by S^-1/2): in-image corner, border keypoint (distance to the two
adjacent rectangle edges), centre keypoint, size prior, road prior, temporal prior (iterated EKF update).
numpy only; 6x6 normal equations.
"""
# ruff: noqa: C408  (dict(...) calls kept as in the research code)
import math

import numpy as np

SIGNS = np.array([[1, 1], [1, -1], [-1, -1], [-1, 1]], float)   # FL FR RR RL in (front, left) half-size units
# class priors (length, width) mean and sigma, metres.  Classes 2 / 4 (line-segment state of riders and parked
# two-wheelers, rtracker2 CFG['line2']) are added by `prior_table(line2=True)`.
PRIOR = {0: ((4.62, 1.93), (0.45, 0.12)), 1: ((6.9, 2.55), (2.5, 0.25))}
PRIOR_LINE2 = {2: ((1.9, 0.5), (0.3, 0.05)), 4: ((1.8, 0.5), (0.3, 0.05))}
SIG_DH0 = 0.10        # m: road height vs the (online) plane near the camera
SIG_DH_R = 0.005      # rad: + this x range (residual pitch / road curvature)
BORDER = 12.0
KCONF = 0.3
NS = 6


def prior_table(line2=True):
  """the class-prior table of one tracker: the vehicle priors, plus the two-wheeler line priors when line2."""
  t = dict(PRIOR)
  if line2:
    t.update(PRIOR_LINE2)
  return t


def cam_setup(K, n, h, M, b, W=1280, H=720):
  K = np.asarray(K, float)
  return dict(K=K, Kinv=np.linalg.inv(K), n=np.asarray(n, float), h=float(h), M=np.asarray(M, float),
              b=np.asarray(b, float), W=W, H=H)


def pix_to_plane(cam, q):
  """pixel -> (vehicle xy, 2x2 Jacobian d xy / d pixel) or (None, None) at / above the horizon."""
  Kinv, n, h, M = cam['Kinv'], cam['n'], cam['h'], cam['M']
  d = Kinv @ np.array([q[0], q[1], 1.0])
  s = float(n @ d)
  if s <= 1e-4:
    return None, None
  P = d * (h / s)
  J = np.empty((2, 2))
  for k in range(2):
    dd = Kinv[:, k]
    dP = h * (dd / s - d * float(n @ dd) / (s * s))
    J[:, k] = M @ dP
  return M @ P + cam['b'], J


def corners(s):
  c, sn = math.cos(s[2]), math.sin(s[2])
  f, lft = np.array([c, sn]), np.array([-sn, c])
  return s[:2] + SIGNS[:, 0:1] * f * (s[3] / 2) + SIGNS[:, 1:2] * lft * (s[4] / 2)


def kpt_sigma(box, conf):
  """detector keypoint noise (px, 1280x720 image) along u and v: grows with the box diagonal, larger along u than v,
  x2 for unsure keypoints."""
  diag = math.hypot(box[2] - box[0], box[3] - box[1])
  su = math.sqrt(3.0 ** 2 + (0.022 * diag) ** 2)
  sv = math.sqrt(1.5 ** 2 + (0.012 * diag) ** 2)
  k = 2.0 if conf < 0.97 else 1.0
  return su * k, sv * k


def prep(kpts, cam, box, W=None, H=None, kconf=KCONF, floor=0.03, sig_scale=1.0, iso=None):
  """keypoints -> list of constraints (type, corner index, plane point, whitening 2x2, covariance)."""
  W = cam.get('W', 1280) if W is None else W
  H = cam.get('H', 720) if H is None else H
  cons = []
  for j in range(5):
    u, v, c = kpts[j]
    if c < kconf:
      continue
    onb = u < BORDER or v < BORDER or u > W - 1 - BORDER or v > H - 1 - BORDER
    g, J = pix_to_plane(cam, (min(max(u, 0.0), W - 1.0), min(max(v, 0.0), H - 1.0)))
    if g is None:
      continue
    if j == 4 and onb:
      continue
    su, sv = (iso, iso) if iso else kpt_sigma(box, c)
    S = (J * np.array([su * su, sv * sv]) * sig_scale ** 2) @ J.T + floor * floor * np.eye(2)
    ev, V = np.linalg.eigh(S)
    Wm = (V / np.sqrt(ev)).T          # Wm S Wm^T = I
    cons.append(('centre' if j == 4 else ('border' if onb else 'corner'), j, g, Wm, S))
  return cons


def _seg_vec(p, a, b):
  ab = b - a
  t = min(1.0, max(0.0, float((p - a) @ ab) / max(1e-12, float(ab @ ab))))
  return p - a - t * ab


def residuals(s, cons, cam_xy, h, priors, x_pred=None, Linv_pred=None):
  """priors: (L0, W0, sL, sW, dh0, s_dh) or None."""
  C4 = corners(s)
  k = 1.0 + s[5] / h
  r = []
  for typ, j, g0, Wm, _ in cons:
    g = cam_xy + (g0 - cam_xy) * k
    if typ == 'corner':
      r += list(Wm @ (g - C4[j]))
    elif typ == 'centre':
      r += list(Wm @ (g - s[:2]))
    else:
      gw = Wm @ g
      a = Wm @ C4[j]
      d1 = _seg_vec(gw, a, Wm @ C4[(j + 1) % 4])
      d2 = _seg_vec(gw, a, Wm @ C4[(j - 1) % 4])
      r.append(min(math.hypot(*d1), math.hypot(*d2)))
  if priors is not None:
    L0, W0, sL, sW, dh0, sdh = priors
    r += [(s[3] - L0) / sL, (s[4] - W0) / sW, (s[5] - dh0) / sdh]
  if x_pred is not None:
    d = s - x_pred
    d[2] = (d[2] + math.pi) % (2 * math.pi) - math.pi
    r += list(Linv_pred @ d)
  return np.array(r)


def solve(fun, x0, iters=15, f_scale=2.5, eps=1e-4, lm=1e-3, n_robust=None):
  """Levenberg-Marquardt, numeric Jacobian, soft-L1 weights on the first n_robust residuals (keypoint terms).
  -> (x, information matrix J^T W J at x, cost)."""
  x = np.array(x0, float)
  r = fun(x)
  nr = len(r) if n_robust is None else n_robust

  def wts(r):
    w = np.ones(len(r))
    w[:nr] = 1.0 / np.sqrt(1.0 + (r[:nr] / f_scale) ** 2)
    return w

  def cost(r):
    z = (r[:nr] / f_scale) ** 2
    return float(2 * f_scale ** 2 * (np.sqrt(1 + z) - 1).sum() + (r[nr:] ** 2).sum())

  def jac(x, r):
    J = np.empty((len(r), len(x)))
    for k in range(len(x)):
      dx = np.zeros(len(x))
      dx[k] = eps
      J[:, k] = (fun(x + dx) - r) / eps
    return J
  c = cost(r)
  for _ in range(iters):
    J = jac(x, r)
    w = wts(r)
    A = J.T @ (J * w[:, None])
    g = J.T @ (w * r)
    try:
      step = np.linalg.solve(A + lm * np.diag(np.diag(A) + 1e-9), -g)
    except np.linalg.LinAlgError:
      break
    xn = x + step
    rn = fun(xn)
    cn = cost(rn)
    if cn < c:
      x, r, c = xn, rn, cn
      lm *= 0.3
      if np.abs(step).max() < 1e-4:
        break
    else:
      lm *= 10
      if lm > 1e6:
        break
  J = jac(x, r)
  w = wts(r)
  return x, J.T @ (J * w[:, None]), c


def sig_dh(rng, scale=1.0):
  return scale * math.sqrt(SIG_DH0 ** 2 + (SIG_DH_R * rng) ** 2)


COV_MIN_BOUND = 100.0      # m^2: the position bound never goes below this (a start at 0 m)


def cov_ok(P, s):
  """Is the 6x6 rectangle covariance `P` (the inverse of a fit information matrix) fit to START or UPDATE a rectangle
  filter at the fitted state `s`?  Both conditions, in this order, identical in the native core (rf_cov_ok):
    1. P is positive definite: a plain Cholesky of its LOWER triangle (the same loop in both cores, no library routine);
       a singular information matrix (a border-only view: the position along the border is unobservable) inverts to an
       indefinite matrix of order 1e18, which fails here.
    2. trace(P[:3, :3]) <= max(100, r^2), r = |s[:2]| the range in m.  For a positive definite block the trace is
       >= the largest eigenvalue, so this is a (slightly stricter) bound on it without an eigen-solver; normal starts
       reach about 2e4 at 200 m, the singular ones 1e18.
  A NaN fails (every comparison is written so that it does)."""
  L = [[0.0] * 6 for _ in range(6)]
  for j in range(6):
    d = float(P[j, j])
    for k in range(j):
      d -= L[j][k] * L[j][k]
    if not d > 0.0:
      return False
    L[j][j] = math.sqrt(d)
    for i in range(j + 1, 6):
      t = float(P[i, j])
      for k in range(j):
        t -= L[i][k] * L[j][k]
      L[i][j] = t / L[j][j]
  r2 = float(s[0]) * float(s[0]) + float(s[1]) * float(s[1])
  tr = float(P[0, 0]) + float(P[1, 1]) + float(P[2, 2])
  return bool(tr <= max(COV_MIN_BOUND, r2))


def fit(kpts, cls, cam, box, init=None, fixed_size=False, free_dh=True, x_pred=None, P_pred=None,
        iso=None, sig_scale=1.0, unweighted=False, dh_scale=1.0, dh_fixed=None, W=None, H=None, prior=None):
  """single detection -> dict(s (6,), info (6x6), cost, n_corner, n_border, centre) or None.
  init: (x, y, psi) start.  x_pred / P_pred (6, 6x6): temporal prior on s (iterated EKF update; the class size prior
  and the road prior are then NOT applied again).  unweighted: plain plane-space least squares with 0.3 m sigma.
  prior: the class-prior table (default PRIOR)."""
  prior = PRIOR if prior is None else prior
  cons = prep(kpts, cam, box, W, H, sig_scale=sig_scale, iso=iso)
  if unweighted:
    cons = [(t, j, g, np.eye(2) / 0.3, S) for t, j, g, _, S in cons]
  nc = sum(t == 'corner' for t, *_ in cons)
  nb = sum(t == 'border' for t, *_ in cons)
  has_c = any(t == 'centre' for t, *_ in cons)
  if not cons:
    return None
  cam_xy, h = cam['b'], cam['h']
  (L0, W0), (sL, sW) = prior.get(int(cls), prior[0])
  if fixed_size:
    sL, sW = 0.01, 0.01
  m = np.mean([g for _, _, g, _, _ in cons], 0)
  sdh = sig_dh(float(np.hypot(*(m - cam_xy))), dh_scale) if free_dh else 1e-3
  dh0 = 0.0
  if dh_fixed is not None:
    dh0, sdh = float(dh_fixed), 1e-3
  Linv, priors = None, (L0, W0, sL, sW, dh0, sdh)
  if x_pred is not None:
    ev, V = np.linalg.eigh(P_pred)
    Linv = (V / np.sqrt(np.maximum(ev, 1e-10))).T
    priors = None
  elif nc + nb < 2 and not (nc + nb == 1 and has_c):
    return None                       # single frame: heading not observable
  n_rob = sum(2 if t != 'border' else 1 for t, *_ in cons)

  def fun(s):
    return residuals(s, cons, cam_xy, h, priors, x_pred, Linv)
  starts = []
  if x_pred is not None:
    starts.append(np.array(x_pred, float))
  elif init is not None and init[2] is not None:
    starts.append(np.array([init[0], init[1], init[2], L0, W0, dh0]))
  else:
    cs = [(j, g) for t, j, g, _, _ in cons if t == 'corner']
    if len(cs) >= 2:
      (i, a), (j, b_) = cs[0], cs[1]
      T = SIGNS * np.array([L0 / 2, W0 / 2])
      dt, d = T[j] - T[i], b_ - a
      starts.append(np.array([m[0], m[1], math.atan2(d[1], d[0]) - math.atan2(dt[1], dt[0]), L0, W0, dh0]))
    else:
      for th in (0.0, math.pi / 2, math.pi, -math.pi / 2):
        starts.append(np.array([m[0], m[1], th, L0, W0, dh0]))
  best = None
  for s0 in starts:
    s, A, c = solve(fun, s0, n_robust=n_rob)
    if best is None or c < best[2]:
      best = (s, A, c)
  s, A, c = best
  s[2] = (s[2] + math.pi) % (2 * math.pi) - math.pi
  s[3], s[4] = max(s[3], 1.0), max(s[4], 0.5)
  return dict(s=s, info=A, cost=c, n_corner=nc, n_border=nb, centre=has_c)
