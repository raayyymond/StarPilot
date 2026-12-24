"""Calibration self-check of one recording with one calibration: does the calibration agree with what the drive itself shows?

(a) Road texture.  A patch of road seen in one picture must show up in the next one exactly where our own travel (comma speed and gyro)
    moves it.  The check tracks road points between consecutive pictures and fits the small turn of each camera that would explain them:
    "the lean change it asks for" (lean = turn about the car's forward axis).  A right calibration asks for about 0, except that a
    crowned street (two-way streets fall away from us) looks like a lean of about a degree: the check finds gross errors only, and never
    certifies a calibration.
(b) Lane width.  A left pod sees our lane's left line and the next line further left (never our right line: our car is in the way).  On
    straight road their spacing, laid on the ground with this calibration, is compared with the width of our own lane in the comma's model
    (stock log).  Lanes of one road are usually equally wide; the figure is a median over many pictures.  An alarm only: it scatters by
    drive, so a good figure never counts towards a pass.

Nothing here changes a calibration or a tracker run.  numpy only.
"""
import bisect
import hashlib
import json
import math
import os

import numpy as np

VERSION = 2
# Limits on what the road picture asks for, on all usable pieces of road (REVIEW_TOOL.md, "Calibration self-check", has the reasoning).
# lean: road crown alone reads about a degree, so only clearly more than that fails.  pitch, heading: about twice the combined uncertainty
# of a good calibration and of the check itself.
LIMITS_DEG = dict(lean=1.5, pitch=0.4, heading=0.6)
# fewer usable pieces than MIN_PIECES cannot clear a calibration, but MIN_FAIL_PIECES of them can fail it when the median is over its
# limit by more than FAIL_DEVIATIONS of its own standard deviations (a wrong calibration itself makes pieces unusable)
MIN_FAIL_PIECES, FAIL_DEVIATIONS = 4, 3.0
WIDTH_RATIO_LIMIT = (0.90, 1.10)
# a piece of road is 2 s of straight, steady driving: PAIRS_PER_PIECE picture pairs
PIECES_PER_CAMERA, PAIRS_PER_PIECE, PIECE_GAP_S = 40, 4, 3.0
PIECE_POINTS, PIECE_ERROR_PX = 100, 2.0      # a piece with fewer points, or one the fit cannot explain, says nothing
# "flat" pieces are reported for information only and decide nothing: too few are found, and crowned streets get through
PLANE_BEND_M, PLANE_HEIGHT_M = 0.01, 0.01    # flat: the road bends by less, and the lens height fitted freely agrees with the calibration's
BEND_FROM_M, BEND_AT_M = 1.5, 4.0            # the road is taken flat up to the first, "bend" is its rise (+) or fall at the second
MIN_PIECES, MIN_WIDTHS = 8, 100
LINE_FAR_M, TRACK_FAR_M = 60.0, 200.0      # sideways distance of a line, place of a track: beyond these the output is broken
ROW_S = 33.333e-6                  # rolling shutter: one picture row later than the one above
WIN = 10                           # half window of the point tracker, pixels


class Lens:
  """vectorised fisheye: sensor pixel <-> unit ray in the camera, and the camera's place on the car."""

  def __init__(self, model):
    self.m = model
    self.R, self.p = model.rotation(), np.array(model.position, float)
    th = np.linspace(0, math.radians(100), 4000)
    td = np.array([model._theta_d(t) for t in th])
    falls = np.flatnonzero(np.diff(td) <= 0)
    k = int(falls[0]) if len(falls) else len(th)
    self.th, self.td = th[:k], td[:k]

  def rays(self, u, v):
    """-> rays in camera axes and their angle off the lens axis."""
    l = self.m.lens
    x, y = (np.asarray(u, float) - l.cx) / l.fx, (np.asarray(v, float) - l.cy) / l.fy
    r = np.hypot(x, y)
    th = np.interp(r, self.td, self.th)
    k = np.sin(th) / np.maximum(r, 1e-9)
    return np.stack([k * x, k * y, np.cos(th)], -1), th

  def pixels(self, ray):
    l = self.m.lens
    rxy = np.maximum(np.hypot(ray[..., 0], ray[..., 1]), 1e-12)
    k = np.interp(np.arctan2(rxy, ray[..., 2]), self.th, self.td) / rxy
    return np.stack([l.fx * k * ray[..., 0] + l.cx, l.fy * k * ray[..., 1] + l.cy], -1)

  def ground(self, u, v, R=None, height=None, bend=0.0):
    """-> x, y on the road in the car frame (nan at and above the horizon), angle off the lens axis."""
    ray, th = self.rays(u, v)
    d = ray @ (self.R if R is None else R).T
    h = self.p[2] if height is None else height
    with np.errstate(invalid="ignore", divide="ignore"):
      down = np.where(d[..., 2] < -0.02, -d[..., 2], np.nan)
      t = h / down
      for _ in range(3 if bend else 0):
        t = (h - self.road_z(self.p[1] + t * d[..., 1], bend)) / down
    return self.p[0] + t * d[..., 0], self.p[1] + t * d[..., 1], th

  def road_z(self, y, bend):
    """height of the road at sideways place y: flat near the car, then `bend` m higher at BEND_AT_M to the pod's side."""
    out = np.clip(y * math.copysign(1.0, self.p[1]) - BEND_FROM_M, 0.0, 4.0) / (BEND_AT_M - BEND_FROM_M)
    return bend * out * out


def turn(lean, pitch, heading):
  """small turn in car axes, degrees."""
  l, p, h = np.radians([lean, pitch, heading])
  c, s = math.cos, math.sin
  return (np.array([[c(h), -s(h), 0], [s(h), c(h), 0], [0, 0, 1]]) @ np.array([[c(p), 0, s(p)], [0, 1, 0], [-s(p), 0, c(p)]])
          @ np.array([[1, 0, 0], [0, c(l), -s(l)], [0, s(l), c(l)]]))


def predict(lens, D, q):
  """D rows: dt, speed, turn rate, u1, v1, u2, v2.  q: lean, pitch, heading (deg), lens height[, road bend] -> predicted minus seen, pixels."""
  dt, v, w, u1, v1, u2, v2 = D.T
  R = turn(*q[:3]) @ lens.R
  bend = q[4] if len(q) > 4 else 0.0
  x, y, _ = lens.ground(u1, v1, R, q[3], bend)
  z = lens.road_z(y, bend) - q[3]                        # below the lens
  T = dt + (v2 - v1) * ROW_S
  x, a = x - v * T, -w * T
  x, y = x * np.cos(a) - y * np.sin(a), x * np.sin(a) + y * np.cos(a)
  d = np.stack([x - lens.p[0], y - lens.p[1], z], -1) @ R
  out = lens.pixels(d) - np.stack([u2, v2], -1)
  return np.where(np.isfinite(out), out, 100.0)          # a point the trial angle throws above the horizon: far off


def fit_turn(lens, D, free, iterations=15):
  """robust Gauss-Newton over the free entries of (lean, pitch, heading, height, bend) -> q, median pixel error."""
  q = np.array([0.0, 0.0, 0.0, lens.p[2], 0.0])
  for _ in range(iterations):
    r = predict(lens, D, q)
    n = np.repeat(np.hypot(*r.T), 2)
    weight = 1.0 / (1.0 + n ** 2)
    r = r.ravel()
    J = np.stack([(predict(lens, D, q + e).ravel() - r) / 1e-3 for e in np.eye(5)[free] * 1e-3], 1)
    step = np.linalg.lstsq((J * weight[:, None]).T @ J + 1e-9 * np.eye(len(free)), -(J * weight[:, None]).T @ r, rcond=None)[0]
    q[free] += np.clip(step, -3, 3)
    q[3:] = np.clip(q[3:], (0.5 * lens.p[2], -0.5), (1.5 * lens.p[2], 0.5))       # a piece with little to see must not run away
  return q, float(np.median(np.hypot(*predict(lens, D, q).T)))


def piece_fit(lens, D):
  """one piece of road -> the turn it asks for (flat road, calibrated height) and whether it may be believed."""
  flat, error = fit_turn(lens, D, [0, 1, 2])
  full, _ = fit_turn(lens, D, [0, 1, 2, 3, 4])
  return dict(points=len(D), lean=float(flat[0]), pitch=float(flat[1]), heading=float(flat[2]), error_px=error,
              height_m=float(full[3]), bend_m=float(full[4]),
              usable=len(D) >= PIECE_POINTS and error < PIECE_ERROR_PX,
              plane=bool(abs(full[4]) < PLANE_BEND_M and abs(full[3] - lens.p[2]) < PLANE_HEIGHT_M))


def pieces_result(pieces, seed=1):
  """the fits of one camera's pieces -> median turn over the usable pieces of road that are a plane ("_all": over all usable ones)."""
  usable = [p for p in pieces if p["usable"]]
  good = [p for p in usable if p["plane"]]
  out = dict(pieces=len(good), usable=len(usable), seen=len(pieces), points=sum(p["points"] for p in good), enough=len(good) >= MIN_PIECES,
             enough_all=len(usable) >= MIN_PIECES)
  rng = np.random.default_rng(seed)
  for suffix, chosen in (("_all", usable), ("", good)):
    for name in ("lean", "pitch", "heading") if chosen else ():
      v = np.array([p[name] for p in chosen])
      out[name + suffix + "_deg"] = round(float(np.median(v)), 2)
      out[name + suffix + "_sd_deg"] = round(float(np.std(np.median(rng.choice(v, (200, len(v))), 1))), 2)
  return out


def texture_result(lens, rows):
  """rows: (piece number, dt, speed, turn rate, u1, v1, u2, v2) of one camera."""
  rows = np.asarray(rows, float).reshape(-1, 8)
  return pieces_result([piece_fit(lens, rows[rows[:, 0] == n][:, 1:]) for n in np.unique(rows[:, 0]) if (rows[:, 0] == n).sum() >= 20])


# ---- picture tools (numpy) -------------------------------------------------------------------------------------

def box_mean(a, r):
  """mean over a (2r+1)^2 window."""
  p = np.pad(a, ((r + 1, r), (r + 1, r)), mode="edge").astype(np.float64)
  c = p.cumsum(0).cumsum(1)
  n = 2 * r + 1
  return ((c[n:, n:] - c[:-n, n:] - c[n:, :-n] + c[:-n, :-n]) / (n * n)).astype(np.float32)


def flatten(img):
  """take out the lighting: local mean removed, local contrast evened."""
  a = img.astype(np.float32)
  a = a - box_mean(a, 12)
  return a / np.sqrt(box_mean(a * a, 12) + 25.0) * 40.0


def half(a):
  h, w = a.shape[0] // 2 * 2, a.shape[1] // 2 * 2
  a = a[:h, :w]
  return (a[::2, ::2] + a[1::2, ::2] + a[::2, 1::2] + a[1::2, 1::2]) * 0.25


def sample(a, x, y):
  """bilinear values of picture a at (x, y)."""
  h, w = a.shape
  x = np.clip(x, 0, w - 1.001).astype(np.float32)
  y = np.clip(y, 0, h - 1.001).astype(np.float32)
  i, j = x.astype(np.int32), y.astype(np.int32)
  fx, fy = x - i, y - j
  k = j * w + i
  f = a.ravel()
  return ((f[k] * (1 - fx) + f[k + 1] * fx) * (1 - fy) + (f[k + w] * (1 - fx) + f[k + w + 1] * fx) * fy)


def corners(img, mask, count=200, cell=14):
  """the strongest corner of every cell inside the mask, best first -> (n, 2) u, v."""
  gy, gx = np.gradient(img)
  xx, yy, xy = box_mean(gx * gx, 3), box_mean(gy * gy, 3), box_mean(gx * gy, 3)
  score = (xx + yy - np.sqrt((xx - yy) ** 2 + 4 * xy * xy)) * mask
  h, w = score.shape[0] // cell * cell, score.shape[1] // cell * cell
  blocks = score[:h, :w].reshape(h // cell, cell, w // cell, cell).transpose(0, 2, 1, 3).reshape(h // cell, w // cell, cell * cell)
  best, val = blocks.argmax(2), blocks.max(2)
  j, i = np.nonzero(val > 4.0)
  order = np.argsort(-val[j, i])[:count]
  j, i = j[order], i[order]
  return np.stack([i * cell + best[j, i] % cell, j * cell + best[j, i] // cell], 1).astype(np.float32)


def track(a, b, p, guess, levels=3, iterations=8):
  """pyramidal Lucas-Kanade: where points p of picture a are in picture b, starting at guess -> q, ok."""
  A, B = [a], [b]
  for _ in range(levels - 1):
    A.append(half(A[-1]))
    B.append(half(B[-1]))
  off = np.arange(-WIN, WIN + 1, dtype=np.float32)
  ox, oy = (v.ravel()[None, :] for v in np.meshgrid(off, off))
  flow = (guess - p) / 2 ** (levels - 1)
  for lv in range(levels - 1, -1, -1):
    pl = p / 2 ** lv
    x, y = pl[:, 0:1] + ox, pl[:, 1:2] + oy
    T = sample(A[lv], x, y)
    Tx = (sample(A[lv], x + 1, y) - sample(A[lv], x - 1, y)) * 0.5
    Ty = (sample(A[lv], x, y + 1) - sample(A[lv], x, y - 1)) * 0.5
    gxx, gyy, gxy = (Tx * Tx).sum(1), (Ty * Ty).sum(1), (Tx * Ty).sum(1)
    det = np.maximum(gxx * gyy - gxy * gxy, 1e-3)
    for _ in range(iterations):
      e = sample(B[lv], x + flow[:, 0:1], y + flow[:, 1:2]) - T
      bx, by = (e * Tx).sum(1), (e * Ty).sum(1)
      step = np.stack([(gyy * bx - gxy * by) / det, (gxx * by - gxy * bx) / det], 1)
      flow = flow - np.clip(step, -3, 3)
    if lv:
      flow = flow * 2
  q = p + flow
  inside = (q[:, 0] > WIN) & (q[:, 0] < a.shape[1] - WIN) & (q[:, 1] > WIN) & (q[:, 1] < a.shape[0] - WIN)
  left = sample(b, q[:, 0:1] + ox, q[:, 1:2] + oy) - sample(a, p[:, 0:1] + ox, p[:, 1:2] + oy)
  return q, inside & (np.abs(left).mean(1) < 30)


def road_mask(lens, side, shape):
  """pixels that show road beside us: 1.4 .. 4.6 m to the pod's side, within 9 m along the road of the lens, inside 75 deg of the axis."""
  V, U = np.mgrid[0:shape[0]:4, 0:shape[1]:4]
  x, y, th = lens.ground(U, V)
  y = y * (1 if side == "left" else -1)
  with np.errstate(invalid="ignore"):
    good = (y > 1.4) & (y < 4.6) & (np.abs(x - lens.p[0]) < 9) & (th < math.radians(75)) & (V > 0.25 * shape[0])
  return np.kron(good, np.ones((4, 4), bool))[:shape[0], :shape[1]]


def travel_map(lens, shape, motion, step=8, origin=(0, 0)):
  """for every pixel of the first picture (a cut-out starting at `origin`), where its road point is in the second one -> (map u, map v)."""
  h, w = shape
  V, U = np.mgrid[0:h + step:step, 0:w + step:step].astype(float)
  p = np.stack([U.ravel(), V.ravel()], 1) + origin
  D = np.c_[np.tile(motion, (len(p), 1)), p, p]
  d = predict(lens, D, np.array([0, 0, 0, lens.p[2]]))
  x, y, _ = lens.ground(p[:, 0], p[:, 1])
  d[~(np.isfinite(x) & (np.abs(d).max(1) < 400))] = 0.0           # no road there: left where it is
  du, dv = (d[:, k].reshape(U.shape).astype(np.float32) for k in (0, 1))
  V, U = np.mgrid[0:h, 0:w].astype(np.float32)
  return U + sample(du, U / step, V / step), V + sample(dv, U / step, V / step)


def pair_points(lens, a, b, mask, motion):
  """road points followed from picture a to b -> rows (u1, v1, u2, v2).  motion = (dt, speed, turn rate).
  b is first redrawn as if the road had not moved (using the calibration), so only what the calibration gets wrong is left to find.
  Only the part of the pictures around the mask is worked on (four times faster to skip the sky and our car)."""
  ys, xs = np.flatnonzero(mask.any(1)), np.flatnonzero(mask.any(0))
  if not len(ys):
    return np.empty((0, 4))
  lo = np.array([max(xs[0] - 160, 0) // 4 * 4, max(ys[0] - 160, 0) // 4 * 4])
  hi = np.array([min(xs[-1] + 160, mask.shape[1]), min(ys[-1] + 160, mask.shape[0])])
  a, b, mask = (m[lo[1]:hi[1], lo[0]:hi[0]] for m in (a, b, mask))
  a, b = flatten(a), flatten(b)
  p = corners(a, mask)
  if not len(p):
    return np.empty((0, 4))
  mu, mv = travel_map(lens, a.shape, motion, origin=lo)
  warped = sample(b, mu, mv)
  r, ok = track(a, warped, p, p.copy())
  back, ok2 = track(warped, a, r, r.copy())
  ok &= ok2 & (np.hypot(*(back - p).T) < 0.5)
  q = np.stack([sample(mu, r[:, 0], r[:, 1]), sample(mv, r[:, 0], r[:, 1])], 1)
  # a point that stays put although the road under it should move is our own car, a reflection or the sensor's fixed noise
  i, j = p[:, 1].astype(int), p[:, 0].astype(int)
  expected = np.hypot(mu[i, j] - p[:, 0], mv[i, j] - p[:, 1])
  ok &= (expected < 6) | (np.hypot(*(q - p).T) > 0.4 * expected)
  return np.c_[p[ok] + lo, q[ok] + lo]


# ---- the drive --------------------------------------------------------------------------------------------------

def straight_times(rec, lo, hi, turn_limit, window=0.5, step=0.5):
  """seconds since time zero at which we move at lo .. hi m/s, straight and at a steady speed."""
  if not len(rec.car) or not len(rec.gyro):
    return []
  car, gyro = rec.car, rec.gyro
  out = []
  for t in np.arange(car[0, 0] - rec.t0 + 2, car[-1, 0] - rec.t0 - 2, step):
    at = t + rec.t0
    v = np.interp([at - 0.4, at, at + 0.4], car[:, 0], car[:, 1])
    i, j = np.searchsorted(gyro[:, 0], [at - window, at + window])
    if lo < v[1] < hi and abs(v[2] - v[0]) < 0.8 and j - i > 5 and np.abs(gyro[i:j, 1]).max() < turn_limit:
      out.append(float(t))
  return out


def piece_times(rec):
  """middles of the 2 s pieces of road to use: straight, steady, apart from each other, spread over the whole drive."""
  out = []
  for t in straight_times(rec, 4.0, 20.0, 0.03, window=1.0):
    if not out or t - out[-1] >= PIECE_GAP_S:
      out.append(t)
  if len(out) > PIECES_PER_CAMERA:
    out = [out[int(k)] for k in np.linspace(0, len(out) - 1, PIECES_PER_CAMERA).round()]
  return out


def texture(rec, lenses, progress=None, cancel=None):
  out = {}
  times = piece_times(rec)
  for n, (view, lens) in enumerate(lenses.items()):
    cam = rec.core["cameras"].get(view)
    pieces, masks = [], {}
    pt = [p[0] for p in cam["pictures"]] if cam else []
    for k, middle in enumerate(times):
      if cancel and cancel():
        break
      if progress:
        progress((n + k / len(times)) / len(lenses), f"calibration self-check, {view} camera")
      rows = []
      for j in range(PAIRS_PER_PIECE):
        t = middle + 1.6 * (j / (PAIRS_PER_PIECE - 1) - 0.5)
        i = bisect.bisect_left(pt, t)
        if i + 1 >= len(pt) or not 0.03 < pt[i + 1] - pt[i] < 0.07:
          continue
        a = rec.frame(view, i)
        a = None if a is None else a.to_ndarray(format="gray")
        b = rec.frame(view, i + 1)
        b = None if b is None else b.to_ndarray(format="gray")
        if a is None or b is None:
          continue
        if view not in masks:
          masks[view] = road_mask(lens, rec.side, a.shape)
        mask = masks[view].copy()
        for _, score, kx, ky in rec.outputs(view, i)[0] or []:      # not on other road users: they move by themselves
          if score > 0.2:
            x0, y0, x1, y1 = min(kx) - 40, min(ky) - 250, max(kx) + 20, max(ky) + 20
            mask[int(max(0, y0)):int(max(0, y1)), int(max(0, x0)):int(max(0, x1))] = False
        motion = (pt[i + 1] - pt[i], *rec.ego(t + rec.t0))
        rows += [(*motion, *r) for r in pair_points(lens, a, b, mask, motion)]
      if len(rows) >= 20:
        pieces.append(piece_fit(lens, np.array(rows, float)))
    out[view] = pieces_result(pieces)
    out[view]["fits"] = [{k: round(v, 3) if isinstance(v, float) else v for k, v in p.items()} for p in pieces]
  return out


def line_offsets(lens, lines, side_sign):
  """lane lines of one picture -> their sideways place abreast of the lens (m, towards the pod's side), sorted."""
  out = []
  for kind, score, xs, ys in lines:
    if kind != "lane" or score < 0.5 or len(xs) < 4:
      continue
    x, y, th = lens.ground(np.array(xs), np.array(ys))
    y = y * side_sign
    with np.errstate(invalid="ignore"):
      ok = np.isfinite(x) & (np.hypot(x - lens.p[0], y - lens.p[1] * side_sign) < 12) & (th < math.radians(68))
    if ok.sum() < 4 or np.ptp(x[ok]) < 2:
      continue
    slope, at0 = np.polyfit(x[ok] - lens.p[0], y[ok], 1)
    if abs(slope) < 0.12 and np.ptp(x[ok]) > 0 and np.min(np.abs(x[ok] - lens.p[0])) < 6:
      out.append(float(at0))
  return sorted(out)


def width_result(samples):
  """samples: (pod spacing, comma's own lane width, comma's next lane width or nan, pod left line, comma left line)."""
  s = np.array(samples, float).reshape(-1, 5)
  if len(s) < MIN_WIDTHS:
    return dict(pictures=len(s), enough=False)
  nxt = s[np.isfinite(s[:, 2])]
  return dict(pictures=len(s), enough=True, pod_spacing_m=round(float(np.median(s[:, 0])), 2),
              comma_lane_width_m=round(float(np.median(s[:, 1])), 2), ratio=round(float(np.median(s[:, 0] / s[:, 1])), 3),
              comma_next_lane_m=round(float(np.median(nxt[:, 2])), 2) if len(nxt) >= MIN_WIDTHS else None,
              left_line_pod_minus_comma_m=round(float(np.median(s[:, 3] - s[:, 4])), 2))


def lane_widths(rec, lenses):
  sign = 1 if rec.side == "left" else -1
  samples = []
  times = straight_times(rec, 4.0, 45.0, 0.02, window=1.0, step=0.25)
  for view, lens in lenses.items():
    cam = rec.core["cameras"].get(view)
    if not cam:
      continue
    pt = [p[0] for p in cam["pictures"]]
    for t in times:
      i = bisect.bisect_left(pt, t)
      if i >= len(pt) or pt[i] - t > 0.1:
        continue
      msg = rec.message("mdl", pt[i] + rec.t0)
      if msg is None:
        continue
      _, x, lines, probs = msg[:4]
      mine, other = (1, 0) if sign > 0 else (2, 3)              # comma lines: far left, left, right, far right
      if probs[1] < 0.5 or probs[2] < 0.5:
        continue
      at = max(float(lens.p[0]) - rec.comma_x, 0.0)
      comma = [-float(np.interp(at, x, y)) * sign for y in lines]   # model y is to the right
      width = abs(comma[1] - comma[2])
      if not 2.6 < width < 4.6 or abs(np.interp(at + 15, x, lines[1]) - np.interp(at, x, lines[1])) > 0.6:
        continue
      pod = line_offsets(lens, rec.outputs(view, i)[1] or [], sign)
      ours = [k for k, y in enumerate(pod) if abs(y - comma[mine]) < 0.8]
      if not ours:
        continue
      first = min(ours, key=lambda k: abs(pod[k] - comma[mine]))
      beyond = [y - pod[first] for y in pod[first + 1:] if y - pod[first] > 2.0]
      if not beyond or beyond[0] > 5.5:
        continue
      nxt = abs(comma[other] - comma[mine]) if probs[other] > 0.3 else math.nan
      samples.append((beyond[0], width, nxt, pod[first], comma[mine]))
  return width_result(samples)


def judge(tex, lanes):
  """-> warnings, one line each."""
  out = []
  for view, r in tex.items():
    n = r.get("usable", 0)
    if n < MIN_FAIL_PIECES or "lean_all_deg" not in r:
      continue
    bad = []
    for name, limit in LIMITS_DEG.items():
      over = abs(r[name + "_all_deg"]) - limit
      if over > 0 and (n >= MIN_PIECES or over > FAIL_DEVIATIONS * r[name + "_all_sd_deg"]):
        bad.append(f"{name} {r[name + '_all_deg']:+.1f} deg (limit {limit})")
    if bad:
      out.append(f"the road picture says the {view} camera is off by " + ", ".join(bad) + f"; {n} pieces of road")
  if lanes.get("enough") and not WIDTH_RATIO_LIMIT[0] <= lanes["ratio"] <= WIDTH_RATIO_LIMIT[1]:
    out.append(f"the next lane to the side measures {lanes['pod_spacing_m']} m, the comma's own lane {lanes['comma_lane_width_m']} m "
               f"(ratio {lanes['ratio']}, allowed {WIDTH_RATIO_LIMIT[0]}-{WIDTH_RATIO_LIMIT[1]})")
  return out


# what the exported video says, line by line; the run's name says the first two.  There is no "passed": the check cannot certify.
HEADLINE = {"failed": ("CALIBRATION CHECK FAILED",), "not checked": ("CALIBRATION NOT CHECKED",),
            "not enough data": ("CALIBRATION: NOT ENOUGH DATA",), "earlier version": ("CALIBRATION NOT CHECKED", "BY THIS VERSION"),
            "no gross error": ("NO GROSS CALIBRATION ERROR", "FOUND (NOT CERTIFIED)")}


def outdated(result):
  """True for no result, a crashed check and a result of the first version (it did not keep the pieces of road it judged)."""
  return not result or bool(result.get("error")) or "texture" not in result or any("usable" not in r for r in result["texture"].values())


def warnings_of(result):
  """judged now, from the kept measurements; a result of the first version keeps the warnings it was stored with."""
  return list(result.get("warnings", ())) if outdated(result) else judge(result.get("texture") or {}, result.get("lanes") or {})


def verdict(result):
  """the state of a run's check: "failed", "not checked" (it crashed), "earlier version" (no check, or one of the first version: never a
  clean bill), "not enough data", or "no gross error" (the best there is; it does not certify the calibration)."""
  if result and result.get("error"):
    return "not checked"
  if result and warnings_of(result):
    return "failed"
  if outdated(result):
    return "earlier version"
  tex = result.get("texture") or {}
  return "no gross error" if tex and all(r["usable"] >= MIN_PIECES for r in tex.values()) else "not enough data"


def measured(view, r):
  """one camera's reading, or why there is none."""
  n = r.get("usable", 0)
  if n >= MIN_PIECES:
    return (f"{view} camera: lean {r['lean_all_deg']:+.2f}, pitch {r['pitch_all_deg']:+.2f}, heading {r['heading_all_deg']:+.2f} deg "
            f"({n} pieces of road)")
  if n and "lean_all_deg" in r:
    return (f"{view} camera: only {n} usable pieces of road, {MIN_PIECES} needed (they read lean {r['lean_all_deg']:+.2f}, pitch "
            f"{r['pitch_all_deg']:+.2f}, heading {r['heading_all_deg']:+.2f} deg)")
  return f"{view} camera: no usable road, {MIN_PIECES} pieces needed"


def summary(result):
  """what the page's bar says after its headline."""
  v = verdict(result)
  if v == "not checked":
    return "the self-check stopped with an error, so nothing is known about this calibration: " + result["error"]
  if v == "earlier version":
    return ("this run has no check, or one by an earlier version of it. Press Compute with the same settings to check it again "
            "(the tracker is not run again).")
  tex = (result.get("texture") or {}) if not outdated(result) else {}
  if v == "failed":
    unchecked = [f"the {view} camera could not be checked (only {r['usable']} usable pieces of road)" for view, r in tex.items()
                 if r["usable"] < MIN_PIECES and not any(f"the {view} camera" in w for w in warnings_of(result))]
    return "; ".join(warnings_of(result) + unchecked)
  parts = "; ".join(measured(view, r) for view, r in tex.items()) or "no camera could be checked"
  if v == "no gross error":
    return f"Lean is within {LIMITS_DEG['lean']} deg. {parts}"
  return parts


def step_fault(step):
  """"" or what in this tracker step cannot be true: a line or track far outside anything a camera can see, or not a number."""
  for key in ("lanes", "edges"):
    for y, known in step[key]:
      y = np.asarray(y)[np.asarray(known, bool)]
      if len(y) and not (np.abs(y) <= LINE_FAR_M).all():
        worst = y[np.argmax(np.where(np.isfinite(y), np.abs(y), np.inf))]
        return f"tracked {key[:-1]} at {float(worst):.3g} m sideways"
  for q in step["tr"]:
    if not (abs(q[1]) <= TRACK_FAR_M and abs(q[2]) <= TRACK_FAR_M and q[4] <= 30 and q[5] <= 10 and abs(q[6]) <= 90):
      return f"track #{q[0]} with impossible values (x {q[1]:.3g}, y {q[2]:.3g}, {q[4]:.3g} x {q[5]:.3g} m, {q[6]:.3g} m/s)"
  return ""


def output_faults(steps):
  """-> warnings about a tracker run's own output, with where it first happens (seconds after the run's first step)."""
  bad = [(s["t"] - steps[0]["t"], f) for s in steps if (f := step_fault(s))]
  if not bad:
    return []
  return [f"the tracker's output has impossible values in {len(bad)} steps, first about {bad[0][0]:.0f} s into the run: {bad[0][1]}"]


def lines(result):
  """the result as text."""
  if result.get("error"):
    return ["calibration self-check did not run: " + result["error"]]
  if outdated(result):
    return [f"calibration self-check: {summary(result)}"] + ["WARNING: " + x for x in warnings_of(result)]
  out = []
  for view, r in result["texture"].items():
    head = f"road texture, {view}: {r['usable']} usable pieces of road"
    if "lean_all_deg" in r:
      head += (f"; they ask for lean {r['lean_all_deg']:+.2f} +- {r['lean_all_sd_deg']} deg, pitch {r['pitch_all_deg']:+.2f} +- "
               f"{r['pitch_all_sd_deg']}, heading {r['heading_all_deg']:+.2f} +- {r['heading_all_sd_deg']}")
    out.append(head)
    if "lean_deg" in r:
      out.append(f"  for information only, {view}: the {r['pieces']} pieces that look flat ask for lean {r['lean_deg']:+.2f} deg")
  w = result["lanes"]
  out.append(f"lane width: not enough straight road with two lines ({w.get('pictures', 0)} pictures)" if not w.get("enough") else
             f"lane width: next lane {w['pod_spacing_m']} m, comma's own lane {w['comma_lane_width_m']} m, ratio {w['ratio']} "
             f"({w['pictures']} pictures); our left line pod - comma {w['left_line_pod_minus_comma_m']:+.2f} m")
  v = verdict(result)
  if v == "failed":
    return out + ["WARNING: " + x for x in warnings_of(result)] + ["calibration self-check FAILED: " + summary(result)]
  if v == "no gross error":
    return out + [f"calibration self-check: no gross error found (lean within {LIMITS_DEG['lean']} deg); this does not certify the calibration"]
  return out + ["calibration self-check: NOT ENOUGH DATA, this is not a pass (" + summary(result) + ")"]


def check(recording, settings, cache, progress=None, cancel=None):
  """the self-check of this recording with settings["calibration"]; kept in the cache by the calibration's content."""
  import record
  import replay
  rec_ = replay.as_recording(recording)
  cal, cal_hash = replay.load_calibration(settings["calibration"])
  profile = settings.get("profile") or replay.default_profile()
  key = hashlib.sha256(json.dumps([VERSION, cal_hash, replay.input_signature(rec_), profile["side"], profile["cameras"]],
                                  sort_keys=True).encode()).hexdigest()[:16]
  path = os.path.join(str(cache), f"selfcheck_{key}.json")
  try:
    with open(path) as f:
      result = json.load(f)
  except (OSError, ValueError):
    rec = record.open_recording(rec_.folder, rec_.route, cache, cancel=cancel)
    views = {c["looks"]: int(c["cal"]) for name, c in profile["cameras"].items() if name[0] == profile["side"][0]}
    lenses = {view: Lens(cal.cameras[views[view]]) for view in ("front", "rear") if view in views}
    result = dict(texture=texture(rec, lenses, progress=progress, cancel=cancel), lanes=lane_widths(rec, lenses))
    if cancel and cancel():
      raise record.Cancelled()
    os.makedirs(str(cache), exist_ok=True)
    with open(path, "w") as f:
      json.dump(result, f, indent=1)
  result["warnings"] = judge(result["texture"], result["lanes"])       # judged on reading: the limits can change
  return result
