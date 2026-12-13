"""Automatic left / right (design 6): the decision from the heading of A, the confirmation that is NOT modulo 180 deg, the conflicts.

`SideDecider`   heading of B's x axis in V over 360 deg: within 35 deg of 0 = left, of 180 deg = right; hysteresis by the 35 / 145 deg
                dead zone, two consecutive qualifying evaluations, a flip only when A1 and A2 both say so over a full heading block.
`SideCheck`     form 1: the sign of the correlation between 0.5 s CHANGES of the pod's near-line lateral offset and of the comma's
                same-side lane line (lane wander and lane changes are the signal; needs no height, only the sign).  A change of more
                than 1 m in 0.5 s is a lane-change relabel (the line labels jump) and is dropped; the excursion condition is on the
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
CHECK_NEED = 40                       # samples of 0.5 s differences = 20 s
CHECK_MIN_DIFF_RMS_M = 0.03           # rms of the comma's 0.5 s changes (a 0.15 m rms wander at 0.1 Hz gives 0.047 m; comma noise 0.009 m)
CHECK_RELABEL_JUMP_M = 1.0            # a 0.5 s change above this in either series is a lane-change relabel: dropped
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

  def on_block(self, psi_a2, psi_a1=None):
    """a closed heading block (and A1's heading when it has one).  -> 'flip' when both put the heading in the other sector,
    'dead' after three blocks in neither sector (notMounted), else None."""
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
    self.prev = None                 # (p, c) of the previous complete bin or None
    self.samples = deque(maxlen=CHECK_NEED)       # (dp, dc): changes over 0.5 s
    self.corr = None
    self.excursion = 0.0             # rms of the comma's 0.5 s changes
    self.relabels = 0
    self.passed = self.contradicted = False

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
    if cur is not None and self.prev is not None and not gap:
      dp, dc = cur[0] - self.prev[0], cur[1] - self.prev[1]
      if abs(dp) > CHECK_RELABEL_JUMP_M or abs(dc) > CHECK_RELABEL_JUMP_M:
        self.relabels += 1                                       # lane-change relabel: not a wander
      else:
        self.samples.append((dp, dc))
        self._evaluate()
    self.prev = cur

  def _evaluate(self):
    if len(self.samples) < CHECK_NEED:
      return
    s = np.array(self.samples)
    self.excursion = float(np.sqrt(np.mean(s[:, 1] ** 2)))
    if np.std(s[:, 0]) < 1e-6 or np.std(s[:, 1]) < 1e-6:
      self.corr = 0.0
      return
    self.corr = float(np.corrcoef(s[:, 0], s[:, 1])[0, 1])
    if self.excursion >= CHECK_MIN_DIFF_RMS_M:
      if self.corr >= CHECK_MIN_CORR:
        self.passed = True
      elif self.corr <= -CHECK_MIN_CORR:
        self.contradicted = True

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
