"""Automatic left / right (design 6): the decision from the heading of A, the confirmation that is NOT modulo 180 deg, the conflicts.

`SideDecider`   heading of B's x axis in V over 360 deg: within 35 deg of 0 = left, of 180 deg = right; hysteresis by the 35 / 145 deg
                dead zone, two consecutive qualifying evaluations, a flip only when A1 and A2 both say so over a full heading block.
`SideCheck`     form 1: the sign of the correlation between 1.5 s CHANGES (one every 0.5 s) of the pod's near-line lateral offset and of the comma's
                same-side lane line (lane wander and lane changes are the signal; needs no height, only the sign).  A change of more
                than 1 m in 1.5 s is a lane-change relabel (the line labels jump) and is dropped; the excursion condition is on the
                differences, not on the levels.  Tracked objects neither confirm nor contradict (design 6.4).
`confirmation`  the rule (a) + (b) + (c) of design 6.4 as one pure function.
"""
from collections import deque
import math

import numpy as np

from . import frames
from .imu_align import A2_DECIDE, wrap
from .msg import Reason

SECTOR_DEG = 35.0
SIGMA_MAX = math.radians(15.0)
TILT_NOT_MOUNTED_DEG, TILT_UPSIDE_DOWN_DEG = 25.0, 90.0
DEAD_BLOCKS_NOT_MOUNTED = 3
CHECK_BIN_S = 0.5
# A change is taken over this many bins (1.5 s): over 0.5 s the true wander is about as large as the noise of the two lines.  Chosen on
# four drives of one car.
CHECK_STEP_BINS = 3
CHECK_NEED = 40                       # changes, one per bin = 20 s
CHECK_MIN_DIFF_RMS_M = 0.03           # rms of the comma's changes (a 0.15 m rms wander at 0.1 Hz gives about 0.1 m over 1.5 s; comma noise 0.009 m)
CHECK_RELABEL_JUMP_M = 1.0            # a change above this in either series is a lane-change relabel: dropped
CHECK_MIN_CORR = 0.6


def sector(psi):
  """'left' / 'right' / None for a heading (rad)"""
  lim = math.radians(SECTOR_DEG)
  if abs(wrap(psi)) < lim:
    return frames.LEFT
  if abs(wrap(psi - math.pi)) < lim:
    return frames.RIGHT
  return None


class SideDecider:
  def __init__(self):
    self.reset()

  def reset(self):
    self.side, self.candidate, self.streak, self.dead_blocks = None, None, 0, 0

  def update(self, fit):
    """a HeadingFit of the open heading block.  Sets `side` after two consecutive qualifying evaluations in the same sector."""
    if fit is None or fit.excitation < A2_DECIDE or not fit.sigma < SIGMA_MAX:
      self.streak = 0
      return
    s = sector(fit.psi)
    if s is None:
      self.streak = 0
      return
    self.streak = self.streak + 1 if s == self.candidate else 1
    self.candidate = s
    if self.streak >= 2 and self.side is None:
      self.side = s

  def on_block(self, psi_a2, psi_a1=None, sigma=0.0):
    """a closed heading block (and A1's heading when it has one).  -> 'flip' when both put the heading in the other sector,
    'dead' after three blocks in neither sector (notMounted), else None."""
    if not sigma < SIGMA_MAX:                    # DP4: an ill-conditioned block says nothing about the sector
      return None
    s2 = sector(psi_a2)
    if s2 is None:
      self.dead_blocks += 1
      return "dead" if self.dead_blocks >= DEAD_BLOCKS_NOT_MOUNTED else None
    self.dead_blocks = 0
    if self.side is not None and s2 != self.side and psi_a1 is not None and sector(psi_a1) == s2:
      return "flip"
    return None


def mount_reason(tilt_deg):
  """upside down / lying on a seat, from the pod's gravity against B z"""
  if tilt_deg > TILT_UPSIDE_DOWN_DEG:
    return Reason.upsideDown
  if tilt_deg > TILT_NOT_MOUNTED_DEG:
    return Reason.notMounted
  return None


def conflict_reason(side, peer_side, preference):
  if side is not None and peer_side is not None and side == peer_side:
    return Reason.sideConflict
  if side is not None and preference in frames.SIDES and preference != side:
    return Reason.sideMismatch
  return None


def confirmation(detected, a_agree, form1, form2, fresh_blocks, lines_seen, vision_disagrees, contradicted, bad):
  """`sideConfirmed` (design 6.4): ALL of (a) A1 and A2 agree on the heading; (b) B's travel direction agrees with the role's expected
  pixel on at least one lane block made SINCE THIS LINK-UP (waived only when (c) is met by form 2 and no lane line has been seen:
  a later block that disagrees still gives `visionDisagrees`); (c) a check that is not modulo 180 deg: form 1 (lane correlation) or
  form 2 (lever-arm sign).  Never with a contradiction, a vision disagreement or a mount problem."""
  if detected is None or not a_agree or contradicted or vision_disagrees or bad is not None:
    return False
  if not (form1 or form2):
    return False
  return fresh_blocks >= 1 or (form2 and not lines_seen)


class SideCheck:
  """see the module docstring.  `feed(t, pod_offset, comma_offset)`: the pod's near-line offset and the comma's same-side line offset
  (m, V frame, left positive) at time t, or None when either is not available / not qualifying (probability < 0.5, speed, gear...)."""

  def __init__(self):
    self.reset()

  def reset(self):
    self.bin = None                  # (index, sum_p, sum_c, n_p, n_c)
    self.bins = deque(maxlen=CHECK_STEP_BINS + 1)      # (p, c) of the last consecutive complete bins, None where one side was missing
    self.samples = deque(maxlen=CHECK_NEED)       # (dp, dc): changes over CHECK_STEP_BINS bins
    self.corr = None
    self.excursion = 0.0             # rms of the comma's changes
    self.relabels = 0
    self.passed = self.contradicted = False             # both latch until reset
    self.against = False             # the comma's and the pod's line move AGAINST each other now (an episode; ends at correlation 0)
    self.contradictions = 0          # episodes begun since reset

  def feed(self, t, pod_offset, comma_offset):
    if not isinstance(t, (int, float)) or not math.isfinite(t):
      return
    idx = math.floor(t / CHECK_BIN_S)
    if self.bin is not None and idx < self.bin[0]:
      return
    if self.bin is not None and idx > self.bin[0]:
      self._close_bin(idx - self.bin[0] > 1)
    if self.bin is None:
      self.bin = [idx, 0.0, 0.0, 0, 0]
    if pod_offset is not None and math.isfinite(pod_offset):
      self.bin[1] += pod_offset
      self.bin[3] += 1
    if comma_offset is not None and math.isfinite(comma_offset):
      self.bin[2] += comma_offset
      self.bin[4] += 1

  def _close_bin(self, gap):
    _, sp, sc, npod, ncom = self.bin
    self.bin = None
    cur = (sp / npod, sc / ncom) if npod and ncom else None
    self.bins.append(cur)
    if len(self.bins) == self.bins.maxlen and all(v is not None for v in self.bins):
      dp, dc = cur[0] - self.bins[0][0], cur[1] - self.bins[0][1]
      if abs(dp) > CHECK_RELABEL_JUMP_M or abs(dc) > CHECK_RELABEL_JUMP_M:
        self.relabels += 1                                         # lane-change relabel: not a wander
      else:
        self.samples.append((dp, dc))
        self._evaluate()
    if gap:
      self.bins.clear()                                            # bins were skipped: no change is taken across them

  def _evaluate(self):
    if len(self.samples) < CHECK_NEED:
      return
    s = np.array(self.samples)
    self.excursion = float(np.sqrt(np.mean(s[:, 1] ** 2)))
    if np.std(s[:, 0]) < 1e-6 or np.std(s[:, 1]) < 1e-6:
      self.corr = 0.0
      return
    self.corr = float(np.corrcoef(s[:, 0], s[:, 1])[0, 1])
    if self.corr >= 0.0:
      self.against = False
    if self.excursion >= CHECK_MIN_DIFF_RMS_M:
      if self.corr >= CHECK_MIN_CORR:
        self.passed = True
      elif self.corr <= -CHECK_MIN_CORR:
        self.contradicted = True
        if not self.against:
          self.against = True
          self.contradictions += 1

  # ---- results
  @property
  def confirmed(self):
    return self.passed and not self.contradicted

  @property
  def contradicted_any(self):
    return self.contradicted

  def progress(self):
    """(have, need)"""
    return len(self.samples), CHECK_NEED

  @property
  def wants_wander(self):
    """enough samples but too little lateral movement of the comma's line"""
    return len(self.samples) >= CHECK_NEED and self.excursion < CHECK_MIN_DIFF_RMS_M and not self.confirmed


LEVER_MIN_BINS = 60
LEVER_MIN_M = 0.3
LEVER_MIN_Z = 6.0
LEVER_RING = 480                      # 0.5 s bins: a horizon of 4 minutes
LEVER_MAX_RESIDUAL = 6.0              # m/s^2: a bin whose specific-force difference is beyond this is a handling shock, not a lever arm
LEVER_UNLATCH_Z = 3.0
# DP4 fix: 0.1 s bins (bumps at 0.5-3 Hz survive; 0.5 s means attenuate them ~3x), raw samples kept and turned with the CURRENT rotation at
# solve time (so the gravity leak of a rotation error is constant and absorbed by the offset), collected from the link-up on
LEVER_RING_FAST = 2400                # 0.1 s bins: 4 minutes
LEVER_MIN_BINS_FAST = 200             # 20 s of moving 0.1 s bins
LEVER_EVAL_S = 0.5


def _skew(v):
  return np.array([[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]])


class LeverFitFast:
  """form 2 on 0.1 s bins (DP4).  add_bin(t, g_w, a_b, a_w): the Aligner's bins (W / B frames); dw by central difference (one bin delay).
  evaluate(side, r_wb, r_vw, t): solve in W with the current rotation, report in V."""

  def __init__(self):
    self.reset()

  def reset(self):
    n = LEVER_RING_FAST
    self.dw, self.w, self.ab, self.aw = (np.zeros((n, 3)) for _ in range(4))
    self.head, self.fill, self.bins = 0, 0, 0
    self.prev = self.cur = None
    self.passed = self.contradicted = False
    self.z = (0.0, 0.0)
    self.last_eval = -1e9
    self.r = None

  def add_bin(self, t, g_w, a_b, a_w):
    args = [np.asarray(a, float) for a in (g_w, a_b, a_w)]
    if any(a.shape != (3,) or not np.isfinite(a).all() for a in args):
      self.prev = self.cur = None
      return
    cur = (float(t), *args)
    if self.prev is not None and self.cur is not None and 0.0 < cur[0] - self.prev[0] <= 0.25:
      _, gc, abc, awc = self.cur
      if abs(float(np.linalg.norm(abc)) - float(np.linalg.norm(awc))) <= LEVER_MAX_RESIDUAL:
        k = self.head
        self.dw[k] = (cur[1] - self.prev[1]) / (cur[0] - self.prev[0])
        self.w[k], self.ab[k], self.aw[k] = gc, abc, awc
        self.head = (k + 1) % LEVER_RING_FAST
        self.fill = min(self.fill + 1, LEVER_RING_FAST)
        self.bins += 1
    elif self.cur is not None and cur[0] - self.cur[0] > 0.25:
      self.prev = None
    self.prev, self.cur = self.cur, cur

  def solve(self, r_wb):
    n = self.fill
    if n < LEVER_MIN_BINS_FAST:
      return None
    dw, w = self.dw[:n], self.w[:n]
    y = self.ab[:n] @ np.asarray(r_wb, float).T - self.aw[:n]
    a = np.zeros((n, 3, 6))
    a[:, 0, 1], a[:, 0, 2] = -dw[:, 2], dw[:, 1]
    a[:, 1, 0], a[:, 1, 2] = dw[:, 2], -dw[:, 0]
    a[:, 2, 0], a[:, 2, 1] = -dw[:, 1], dw[:, 0]
    a[:, :, :3] += w[:, :, None] * w[:, None, :] - (w * w).sum(1)[:, None, None] * np.eye(3)[None]
    a[:, :, 3:] = np.eye(3)[None]
    a = a.reshape(-1, 6)
    y = y.reshape(-1)
    wt = np.ones(len(y))
    for _ in range(4):
      nm = a.T @ (a * wt[:, None]) + 1e-9 * np.eye(6)
      try:
        x = np.linalg.solve(nm, a.T @ (wt * y))
      except np.linalg.LinAlgError:
        return None
      res = y - a @ x
      scale = max(1.48 * float(np.median(np.abs(res - np.median(res)))), 0.02)
      wt = np.minimum(1.0, 1.5 * scale / np.maximum(np.abs(res), 1e-9))
    nm = a.T @ (a * wt[:, None]) + 1e-9 * np.eye(6)
    try:
      cov = np.linalg.inv(nm)
    except np.linalg.LinAlgError:
      return None
    var = max(float(np.sum(wt * res * res)) / max(float(wt.sum()) - 6.0, 1.0), 1e-6)
    return x[:3], cov[:3, :3] * var

  def evaluate(self, side, r_wb, r_vw, t):
    if t - self.last_eval < LEVER_EVAL_S or side not in frames.SIDES or r_wb is None:
      return self.z
    self.last_eval = t
    s = self.solve(r_wb)
    if s is None:
      self.z = (0.0, 0.0)
      return self.z
    r_w, cov_w = s
    r = r_vw @ r_w
    cov = r_vw @ cov_w @ r_vw.T
    sx, sy = math.sqrt(max(cov[0, 0], 1e-12)), math.sqrt(max(cov[1, 1], 1e-12))
    rx, ry = float(r[0]), float(r[1])
    self.r = (rx, ry, sx, sy)
    sgn = 1.0 if side == frames.LEFT else -1.0
    zx, zy = rx / sx, sgn * ry / sy
    self.z = (zx, zy)
    if (rx <= -LEVER_MIN_M and zx <= -LEVER_MIN_Z) or (sgn * ry <= -LEVER_MIN_M and zy <= -LEVER_MIN_Z):
      self.contradicted = True
    ok = rx >= LEVER_MIN_M and zx >= LEVER_MIN_Z and sgn * ry >= LEVER_MIN_M and zy >= LEVER_MIN_Z
    if ok:
      self.passed = True
    elif self.passed and (zx <= -LEVER_UNLATCH_Z or zy <= -LEVER_UNLATCH_Z):
      self.passed = False
    return self.z

  def result(self):
    if self.r is None:
      return 0.0, 0.0, math.inf, math.inf, self.bins
    return (*self.r, self.bins)

  @property
  def progress(self):
    return int(max(0.0, min(LEVER_MIN_Z, min(self.z)))), int(LEVER_MIN_Z)


class LeverFit:
  """Form 2 of the side check (design 6.4): the SIGN of the IMU lever arm.  Pod minus comma specific force, both in V, is
  dw x r + w x (w x r) + offset, linear in r = pod position minus comma position in V; the 6 unknowns (r, offset) are fitted over 0.5 s
  bins with running normal equations (decayed, bounded).  A pod on the front side panel is AHEAD of the windshield (r_x about +1.3 m)
  and on its own side (r_y about +-0.9 m): a half turn in the comma chain turns r_x negative, a half turn in the pod chain gives r_y the
  wrong sign, so one of the two always shows.  Only the sign is used; the size is biased low (noisy angular acceleration)."""

  def __init__(self):
    self.reset()

  def reset(self):
    self.ring = deque(maxlen=LEVER_RING)          # (A (3x6), y (3)) of the last 4 minutes: bounded
    self.bins = 0
    self.passed = self.contradicted = False
    self.z = (0.0, 0.0)

  def add(self, dw_v, w_v, f_pod_v, f_comma_v):
    """one 0.5 s bin: angular acceleration and rate (V, rad/s^2, rad/s), specific forces of the pod and of the comma in V (m/s^2)"""
    args = [np.asarray(a, float) for a in (dw_v, w_v, f_pod_v, f_comma_v)]
    if any(a.shape != (3,) or not np.isfinite(a).all() for a in args):
      return False
    dw, w, fp, fc = args
    y = fp - fc
    if float(np.linalg.norm(y)) > LEVER_MAX_RESIDUAL:
      return False
    m = _skew(dw) + _skew(w) @ _skew(w)
    self.ring.append((np.hstack([m, np.eye(3)]), y))
    self.bins += 1
    return True

  def solve(self):
    """-> (r (3,), sigma_r (3,)) or None.  Huber IRLS over the ring (scale 1.48 MAD of the residuals, k = 1.5 scale): the spikes of
    a single bin (a kerb, a door) must not set the formal sigma"""
    if self.bins < LEVER_MIN_BINS or len(self.ring) < LEVER_MIN_BINS:
      return None
    a = np.concatenate([r[0] for r in self.ring])
    y = np.concatenate([r[1] for r in self.ring])
    w = np.ones(len(y))
    for _ in range(4):
      n = a.T @ (a * w[:, None]) + 1e-9 * np.eye(6)
      try:
        x = np.linalg.solve(n, a.T @ (w * y))
      except np.linalg.LinAlgError:
        return None
      res = y - a @ x
      scale = max(1.48 * float(np.median(np.abs(res - np.median(res)))), 0.02)
      w = np.minimum(1.0, 1.5 * scale / np.maximum(np.abs(res), 1e-9))
    n = a.T @ (a * w[:, None]) + 1e-9 * np.eye(6)
    try:
      cov = np.linalg.inv(n)
    except np.linalg.LinAlgError:
      return None
    var = max(float(np.sum(w * res * res)) / max(float(w.sum()) - 6.0, 1.0), 1e-6)
    return x[:3], np.sqrt(np.maximum(np.diag(cov)[:3] * var, 1e-12))

  def result(self):
    """(r_x, r_y, sigma_x, sigma_y, bins) for inspection; zeros without a solution"""
    s = self.solve()
    if s is None:
      return 0.0, 0.0, math.inf, math.inf, self.bins
    return float(s[0][0]), float(s[0][1]), float(s[1][0]), float(s[1][1]), self.bins

  def evaluate(self, side):
    """updates `passed` / `contradicted` for the decided side ('left' / 'right'); -> (z_forward, z_lateral) in formal sigmas, the
    lateral one signed positive when r_y is on the decided side"""
    s = self.solve()
    if s is None or side not in frames.SIDES:
      self.z = (0.0, 0.0)
      return self.z
    (rx, ry, _), (sx, sy, _) = s
    sgn = 1.0 if side == frames.LEFT else -1.0
    zx, zy = rx / sx, sgn * ry / sy
    self.z = (zx, zy)
    if (rx <= -LEVER_MIN_M and zx <= -LEVER_MIN_Z) or (sgn * ry <= -LEVER_MIN_M and zy <= -LEVER_MIN_Z):
      self.contradicted = True
    ok = rx >= LEVER_MIN_M and zx >= LEVER_MIN_Z and sgn * ry >= LEVER_MIN_M and zy >= LEVER_MIN_Z
    if ok:
      self.passed = True
    elif self.passed and (zx <= -LEVER_UNLATCH_Z or zy <= -LEVER_UNLATCH_Z):
      self.passed = False
    return zx, zy

  @property
  def progress(self):
    """(have, need) in formal sigmas of the weaker of the two components, right sign only (design 7.2: of 6)"""
    return int(max(0.0, min(LEVER_MIN_Z, min(self.z)))), int(LEVER_MIN_Z)
