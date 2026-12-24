"""Heading (72 bins of 5 deg), length and width of a track."""
import math

import numpy as np

from .filters import wrap

NB = 72
BINS = np.arange(NB) * 2 * math.pi / NB
CB, SB = np.cos(BINS), np.sin(BINS)
CORN = np.array([[0.5, 0.5], [0.5, -0.5], [-0.5, -0.5], [-0.5, 0.5]])     # FL FR RR RL in (forward, left) units of (length, width)
# class -> (length, sigma, width, sigma)                                       source: DESIGN section 5 (cars, large), measurement.PRIOR_WL
PRIOR = {0: (4.6, 0.35, 1.85, 0.10), 1: (7.5, 2.0, 2.5, 0.12), 2: (1.9, 0.2, 0.7, 0.1), 3: (0.6, 0.05, 0.6, 0.05), 4: (1.8, 0.2, 0.6, 0.1)}


def init(k, psi):
  pr = PRIOR[k.cls]
  k.hist = np.zeros(NB)
  k.L, k.vL, k.W, k.vW = pr[0], pr[1] ** 2, pr[2], pr[3] ** 2
  k.h = psi
  k.n_shape = 0


def update(k, box, O, psi, cfg, row_heading=None):
  """box: world-frame data of one sighting (az, R, theta_ok of the centre; paz, pR, pok of the four corners).
  psi: our heading.  row_heading: heading of the standing neighbours (only while we stand), or None."""
  p = k.pos()
  d = p - O
  r = max(cfg.sh_r_min, math.hypot(d[0], d[1]))
  pr = PRIOR[k.cls]
  v = k.vel()
  speed = math.hypot(v[0], v[1])
  if k.cls not in (0, 1):
    k.h = math.atan2(v[1], v[0]) if speed > cfg.sh_move_min else psi
    k.L, k.W = pr[0], pr[2]
    return
  # the centre tells this picture's common elevation error; the corners are moved by it, then read as (across, along) of their ray
  shift = (1.0 / r - 1.0 / box.R) if box.centre_ok else 0.0
  with np.errstate(invalid="ignore", divide="ignore"):
    gR = 1.0 / np.maximum(1.0 / box.pR + shift, 1.0 / (r + cfg.sh_corner_far))
  ok = np.isfinite(gR) & box.pok
  if ok.any():
    gRf = np.where(ok, gR, 0.0)
    Lc, Wc = CORN[:, 0] * k.L, CORN[:, 1] * k.W
    X = p[0] + CB[:, None] * Lc - SB[:, None] * Wc - O[0]
    Y = p[1] + SB[:, None] * Lc + CB[:, None] * Wc - O[1]                      # 72 x 4
    ca, sa = np.cos(box.paz), np.sin(box.paz)
    across = -X * sa + Y * ca
    along = X * ca + Y * sa - gRf
    sl = cfg.sh_along0 + cfg.sh_along_r * r
    e = np.minimum((across / cfg.sh_across) ** 2, cfg.sh_clip_across) + np.minimum((along / sl) ** 2, cfg.sh_clip_along)
    ll = -0.5 * (np.where(ok, e, 0.0)).sum(1)
    k.hist = k.hist * cfg.heading_keep + cfg.heading_gain * (ll - ll.max())
    k.hist -= k.hist.max()
    k.n_shape += 1
  H = k.hist.copy()
  if not k.stand and speed > cfg.sh_vel_min:
    a = math.atan2(v[1], v[0])
    sg = max(cfg.sh_vel_floor, cfg.sh_vel_k / speed + math.sqrt(max(k.PM[2, 2], k.PM[3, 3], 0.0)) / speed)
    H += np.maximum(-0.5 * (((BINS - a + math.pi) % (2 * math.pi) - math.pi) / sg) ** 2, -cfg.sh_vel_clip)
  H += cfg.sh_prior_axis * np.maximum(np.cos(2 * (BINS - psi)), 0) ** 4 + cfg.sh_prior_quad * np.cos(4 * (BINS - psi))     # our own direction / square to it
  if row_heading is not None:
    H += cfg.row_weight * np.cos(2 * (BINS - row_heading))
  best = np.flatnonzero(H >= H.max() - 1e-9)          # tie (a mirrored run must pick the mirrored bin): the one nearest the shown heading
  i = int(min(best, key=lambda j: (abs(wrap(BINS[j] - k.h)), abs(wrap(BINS[j] - psi)))))
  a, b, c = H[i - 1], H[i], H[(i + 1) % NB]
  f = 0.5 * (a - c) / min(a - 2 * b + c, -1e-6)
  h = BINS[i] + max(-0.5, min(0.5, f)) * 2 * math.pi / NB
  if row_heading is not None and math.cos(h - k.h) < 0:       # a row says the axis, not which end is the front
    h += math.pi
  k.h = wrap(k.h + wrap(h - k.h) * (1.0 if k.n_shape < cfg.sh_quick_n or abs(wrap(h - k.h)) > cfg.sh_quick_rad else cfg.sh_slow))
  if ok.all():          # size: read in the corrected footprint along / across the shown heading; slow, the class value is a permanent pull
    G = np.stack([O[0] + gR * np.cos(box.paz), O[1] + gR * np.sin(box.paz)], 1)
    u = np.array([math.cos(k.h), math.sin(k.h)])
    w = np.array([-u[1], u[0]])
    q = G - p
    asp = abs(math.sin(box.az - k.h))
    sL = (cfg.sh_len0 + cfg.sh_size_r * r) / max(asp, cfg.sh_asp) * cfg.sh_size_k
    sW = (cfg.sh_wid0 + cfg.sh_size_r * r) / max(math.sqrt(max(1 - asp * asp, 0.0)), cfg.sh_asp) * cfg.sh_size_k
    for A, z, sg, mu, s0 in (("L", np.ptp(q @ u), sL, pr[0], pr[1]), ("W", np.ptp(q @ w), sW, pr[2], pr[3])):
      x0, V = getattr(k, A), getattr(k, "v" + A)
      V = min(V + (s0 * cfg.sh_size_q) ** 2, s0 ** 2)
      x0 += cfg.size_pull * (mu - x0)
      K = V / (V + sg * sg)
      setattr(k, A, float(x0 + K * max(-cfg.sh_size_step, min(cfg.sh_size_step, z - x0))))
      setattr(k, "v" + A, V * (1 - K))


# 8 x 4 sample points of a footprint, symmetric left / right (source: DESIGN section 5; a resolution, not a tuned number)
GRID = (np.stack(np.meshgrid(np.linspace(-0.45, 0.45, 8), np.linspace(-0.42, 0.42, 4)), -1)).reshape(-1, 2)


def overlap(pa, ha, La, Wa, pb, hb, Lb, Wb):
  """share of the smaller rectangle that lies on the other (32 sample points)."""
  if La * Wa < Lb * Wb:
    pa, ha, La, Wa, pb, hb, Lb, Wb = pb, hb, Lb, Wb, pa, ha, La, Wa
  c, s = math.cos(hb), math.sin(hb)
  q = GRID * (Lb, Wb)
  d = pb - pa
  X = d[0] + c * q[:, 0] - s * q[:, 1]
  Y = d[1] + s * q[:, 0] + c * q[:, 1]
  c, s = math.cos(ha), math.sin(ha)
  return float(((np.abs(c * X + s * Y) < La / 2) & (np.abs(-s * X + c * Y) < Wa / 2)).mean())


def keep_off_ego(x, y, h, L, W, cfg_zone, side_hint=None):
  """two rectangles cannot overlap, ours included: -> y moved sideways so the footprint only touches our body.  x, h, size unchanged."""
  c, s = abs(math.cos(h)), abs(math.sin(h))
  ex, ey = (c * L + s * W) / 2, (s * L + c * W) / 2
  if x + ex <= cfg_zone.ego_rear or x - ex >= cfg_zone.ego_front:
    return y
  side = 1.0 if (y >= 0 if side_hint is None else side_hint > 0) else -1.0
  # half extent across our car of the part of the footprint that is level with our body
  cn, sn = math.cos(h), math.sin(h)
  corners = [np.array([x + cn * a * L - sn * b * W, y + sn * a * L + cn * b * W]) for a, b in CORN]
  pts = []
  for i in range(4):
    p, q = corners[i], corners[(i + 1) % 4]
    for u in np.linspace(0, 1, 9):      # 9 points per edge: sampling resolution
      r = p + (q - p) * u
      if cfg_zone.ego_rear <= r[0] <= cfg_zone.ego_front:
        pts.append(r[1])
  if not pts:
    return y
  inner = min(side * v for v in pts)
  push = cfg_zone.ego_half_width - inner
  if push <= 0 or abs(y) > cfg_zone.ego_half_width + ey + ex:
    return y
  return y + side * push
