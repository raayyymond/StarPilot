"""Observable A: the pod IMU against the comma IMU (design 3.2).  Both IMUs are rigid on one car body: their gyro vectors and their
accelerometer vectors are the same physical vectors seen in two frames.  Everything here works in the comma DEVICE frame W (= D of
frames.py) so that the comma's own calibration (`rpyCalib`) can change without invalidating stored blocks; the conversion to the
vehicle frame is R_VW = frames.vehicle_from_device(rpyCalib) at the moment of use.  R_WB takes pod body B to W.

  A1  gyro vectors, centred, Kabsch over a MINI-BLOCK of 0.1 s bins (20 s, or 10 s at a rotation energy of 0.1 (rad/s)^2 s): the full
      rotation.  A block whose fit residual exceeds 3x the running median is dropped (`A1Gate`); design 7.1.
  G   the pod's own gravity in steady straight driving: roll against gravity (`GravityRoll`, design 3.4).
  A2  accelerometer vectors, centred, 0.5 s bins: the heading about the vertical over 360 deg.  The lever arm term with the PRIOR
      position is subtracted; bins with an angular acceleration above 1 rad/s^2 are dropped.
  A3  accelerometer means: the CHANGE of the pod's tilt against the comma's (never an absolute tilt).

Garbage (NaN, wrong shape, time going backwards) is rejected and counted in `counters`.
"""
from collections import deque
from dataclasses import dataclass
import math

import numpy as np

from . import frames, rot

BIN_S = 0.1
MIN_SAMPLES_PER_BIN = 3
A1_MINI_S = 20.0                   # s: a mini-block
A1_EARLY_ENERGY = 0.1              # (rad/s)^2 s: closes early (after 10 s) at this rotation energy
A1_FIRST_RESIDUAL = math.radians(0.5)    # rad/s: residual limit of the first three blocks
A1_RESIDUAL_FACTOR = 3.0
A1_RESIDUAL_FLOOR = math.radians(0.12)   # rad/s: the limit never goes below this (a very quiet median would reject normal blocks)
A1_MIN_BINS = 100
A1_MIN_OFFAXIS_RATE = math.radians(0.25)     # rad/s rms: the second singular value must carry this much (observability of the heading)
A1_MAX_BINS = 3600
A1_REL_RATE = math.radians(10.0)   # DP4: above this rms rate the residual is judged relative to the rate
A1_MIN_SPEED = 1.0                 # m/s: bins while the car is standing do not enter A1
HEADING_BIN_S = 0.5
A2_CLOSE = 30.0                    # (m/s^2)^2: heading block
A2_DECIDE = 24.0                   # (m/s^2)^2: enough excitation to decide a side
A2_MAX_BINS = 600
MAX_ANG_ACC = 1.0                  # rad/s^2
CLOCK_RESET_S = 5.0                # a stream that jumps back by more than this restarts
COMMA_POS_V = (1.4, 0.0, 1.2)      # [A] windshield position in V (design 8.3: the road camera is 1.3-1.5 m ahead of the rear axle)
QUIET_RATE = math.radians(3.0)     # rad/s: gravity bins for A3
QUIET_ACC = 0.5                    # m/s^2 horizontal comma acceleration
QUIET_GRAV_TOL = 1.5               # m/s^2: |a| within this of g
TILT_NORM_DEV = 0.3                # m/s^2: A3 bin only if |a_pod| - |a_comma| is within this of its running median (R4c-patch P1a)


def wrap(a):
  return (a + math.pi) % (2 * math.pi) - math.pi


class Counters(dict):
  def __missing__(self, key):
    return 0

  def add(self, key):
    self[key] = self[key] + 1


class _Stream:
  def __init__(self, counters):
    self.counters, self.last_t, self.sums = counters, None, {}

  def add(self, t, v):
    v = np.asarray(v, float)
    if not isinstance(t, (int, float)) or not math.isfinite(t) or v.shape != (3,) or not np.isfinite(v).all():
      self.counters.add("garbage")
      return
    if self.last_t is not None and t <= self.last_t:
      if t < self.last_t - CLOCK_RESET_S:
        self.sums.clear()
        self.counters.add("clockReset")
      else:
        self.counters.add("timeBackwards")
        return
    self.last_t = t
    i = math.floor(t / BIN_S)
    s = self.sums.get(i)
    if s is None:
      self.sums[i] = [v.copy(), 1]
    else:
      s[0] += v
      s[1] += 1

  @property
  def newest(self):
    return math.floor(self.last_t / BIN_S) if self.last_t is not None else None


@dataclass
class Bin:
  t: float
  a_b: np.ndarray          # pod accelerometer in B
  g_b: np.ndarray          # pod gyro in B
  a_w: np.ndarray          # comma accelerometer in W
  g_w: np.ndarray


class Aligner:
  """binning of the four streams into 0.1 s bins; `pop()` returns the complete ones in time order"""

  def __init__(self, body_from_imu=None):
    self.counters = Counters()
    self.body_from_imu = frames.BODY_FROM_IMU_NOMINAL if body_from_imu is None else np.asarray(body_from_imu, float)
    self.s = {k: _Stream(self.counters) for k in ("pa", "pg", "ca", "cg")}
    self.done = -1                       # newest bin index already handed out or discarded

  def reset_clock(self):
    """the library's clock was re-anchored: forget every partial bin and stream time"""
    for st in self.s.values():
      st.sums.clear()
      st.last_t = None
    self.done = -1

  def reset(self):
    for st in self.s.values():
      st.sums.clear()
    self.done = max([st.newest for st in self.s.values() if st.newest is not None] + [self.done])

  def feed_pod(self, t, accel_imu, gyro_imu):
    self._feed("pa", t, accel_imu, self.body_from_imu)
    self._feed("pg", t, gyro_imu, self.body_from_imu)

  def feed_comma(self, t, accel_sensord, gyro_sensord):
    self._feed("ca", t, accel_sensord, frames.DEVICE_FROM_SENSORD)
    self._feed("cg", t, gyro_sensord, frames.DEVICE_FROM_SENSORD)

  def _feed(self, key, t, v, m):
    try:
      v = np.asarray(v, float)
    except (TypeError, ValueError):
      v = np.full(1, np.nan)
    self.s[key].add(t, m @ v if v.shape == (3,) and np.isfinite(v).all() else v)

  def pop(self):
    newest = [st.newest for st in self.s.values()]
    if None in newest:
      return []
    limit = min(newest) - 1               # a bin is final once every stream is beyond it
    out = []
    keys = sorted(set.intersection(*(set(st.sums) for st in self.s.values())))
    for i in keys:
      if i > limit:
        break
      if i > self.done and all(st.sums[i][1] >= MIN_SAMPLES_PER_BIN for st in self.s.values()):
        m = {k: st.sums[i][0] / st.sums[i][1] for k, st in self.s.items()}
        out.append(Bin((i + 0.5) * BIN_S, m["pa"], m["pg"], m["ca"], m["cg"]))
    self.done = max(self.done, limit)
    for st in self.s.values():
      for i in [j for j in st.sums if j <= limit]:
        del st.sums[i]
      if len(st.sums) > 100:               # bounded: one stream running far ahead of another
        for i in sorted(st.sums)[:-100]:
          del st.sums[i]
    return out


# ---------------------------------------------------------------------------------------------------- A1
class GyroBlock:
  """A1 MINI-BLOCK (design 7.1): 0.1 s bins of any driving above 1 m/s, centred, Kabsch fit.  Closes after 20 s of bins, or earlier once
  its rotation energy reaches 0.1 (rad/s)^2 s after 10 s.  Energy is NOT the quality measure (short episodes carry most of it): the
  fit residual is, see `A1Gate`."""

  def __init__(self):
    self.b, self.w, self.energy = [], [], 0.0

  def add(self, g_b, g_w):
    self.b.append(g_b)
    self.w.append(g_w)
    self.energy += float(g_w @ g_w) * BIN_S
    if len(self.b) > A1_MAX_BINS:
      self.b, self.w, self.energy = [], [], 0.0      # never closed (a stuck clock): start over, counted by the caller
      return False
    return True

  @property
  def ready(self):
    n = len(self.b)
    return n >= A1_MIN_BINS and (n * BIN_S >= A1_MINI_S or self.energy >= A1_EARLY_ENERGY)

  def solve(self):
    """-> (R_WB, observed, residual rad/s) ; observed False when the off-axis rates do not carry the heading; residual = rms of the
    centred pod-against-comma gyro mismatch after the fit"""
    b, w = np.array(self.b), np.array(self.w)
    bc, wc = b - b.mean(0), w - w.mean(0)
    r, s = rot.kabsch(wc, bc)
    e = np.linalg.norm(wc - bc @ r.T, axis=1)
    # DP4: a few single bins (a jerk at a stop, a shock) must not condemn 20 s of good bins: drop bins beyond 5x the median and refit once;
    # an episode that lasts (the design's 8-60x residual over seconds) still fails the gate because it moves the median / survives the cut
    keep = e <= max(5.0 * float(np.median(e)), A1_FIRST_RESIDUAL)
    if keep.sum() >= A1_MIN_BINS and not keep.all():
      bk, wk = b[keep], w[keep]
      bc, wc = bk - bk.mean(0), wk - wk.mean(0)
      r, s = rot.kabsch(wc, bc)
      e = np.linalg.norm(wc - bc @ r.T, axis=1)
    resid = float(np.sqrt(np.mean(e ** 2)))
    return r, s[1] / len(bc) >= A1_MIN_OFFAXIS_RATE ** 2, resid


class A1Gate:
  """the residual gate of design 7.1: a mini-block is dropped when its fit residual exceeds 3x the running median residual of the blocks
  accepted so far; the first three blocks are held to 0.5 deg/s.  (Episodes whose residual is 8-60x the normal 0.11-0.18 deg/s carry
  most of the energy and the worst geometry: every one of them is rejected here.)"""

  def __init__(self):
    self.res = deque(maxlen=20)

  def accept(self, residual):
    if not math.isfinite(residual):
      return False
    limit = A1_FIRST_RESIDUAL if len(self.res) < 3 else A1_RESIDUAL_FACTOR * float(np.median(self.res))
    if residual > max(limit, A1_RESIDUAL_FLOOR):
      return False
    self.res.append(residual)
    return True


class GravityRoll:
  """G (design 3.4): the pod's own gravity in steady straight driving (the caller applies A3's gates and vEgo > 6.7 m/s, never at a
  standstill).  Blocks of 30 s (60 bins of 0.5 s), each the component-wise median of the unit vectors; `vector()` is the median of the
  blocks once there are 10 spread over at least 2 km of driving.  The vector is in B: the facade turns it into a roll about V x with
  the CURRENT rotation, so a later change of A1 changes the roll it implies, not the data."""
  BLOCK_BINS, NEED, MIN_M, KEEP = 60, 10, 2000.0, 40

  def __init__(self):
    self.cur, self.blocks = [], deque(maxlen=self.KEEP)
    self.odo, self.odo_first = 0.0, None

  def reset(self):
    self.__init__()

  def add_bin(self, a_b, metres):
    """a_b: the pod's mean specific force in B of a qualifying 0.5 s bin; metres: distance driven during it"""
    a = np.asarray(a_b, float)
    n = float(np.linalg.norm(a))
    if not (np.isfinite(a).all() and 5.0 < n < 15.0):
      return
    if self.odo_first is None:
      self.odo_first = self.odo
    self.odo += metres
    self.cur.append(a / n)
    if len(self.cur) >= self.BLOCK_BINS:
      self.blocks.append((np.median(np.array(self.cur), axis=0), self.odo))
      self.cur = []

  def rotate(self, m):
    """[4.2] an applied tilt turned the pod: its gravity vectors in B turn with it (m = R0^T Q^T R0, as the lane ring of B does), so the
    blocks from before a knock do not pull the roll back (design 7.3 L5 iii, T-D4)"""
    m = np.asarray(m, float)
    self.blocks = deque(((m @ v, odo) for v, odo in self.blocks), maxlen=self.KEEP)
    self.cur = [m @ v for v in self.cur]

  @property
  def count(self):
    return len(self.blocks)

  def vector(self):
    if len(self.blocks) < self.NEED or self.odo - self.odo_first < self.MIN_M:
      return None
    return rot.unit(np.median(np.array([b[0] for b in self.blocks]), axis=0))


# ---------------------------------------------------------------------------------------------------- A2
@dataclass
class HeadingBin:
  a_b: np.ndarray
  a_w: np.ndarray
  w_w: np.ndarray           # mean angular rate (W)
  dw_w: np.ndarray          # angular acceleration over the bin (W), rad/s^2
  v: float


class HeadingBinner:
  """0.1 s bins -> 0.5 s heading bins"""

  def __init__(self):
    self.cur, self.idx = [], None

  def add(self, b, v):
    """-> a finished HeadingBin or None"""
    idx = math.floor(b.t / HEADING_BIN_S)
    out = None
    if self.idx is not None and idx != self.idx:
      out = self._finish()
    self.idx = idx
    self.cur.append((b, v))
    return out

  def _finish(self):
    cur, self.cur = self.cur, []
    if len(cur) < 4:
      return None
    bins = [c[0] for c in cur]
    dt = (bins[-1].t - bins[0].t)
    return HeadingBin(np.mean([x.a_b for x in bins], 0), np.mean([x.a_w for x in bins], 0), np.mean([x.g_w for x in bins], 0),
                      (bins[-1].g_w - bins[0].g_w) / dt if dt > 0 else np.zeros(3), float(np.mean([c[1] for c in cur])))


@dataclass
class HeadingFit:
  psi: float                # heading of B's x axis in V, rad (Euler yaw of R_VB)
  sigma: float              # rad, from the residual of the fit (not the published sigma)
  excitation: float         # (m/s^2)^2
  n: int
  r_wb: np.ndarray
  tilt_deg: float           # angle between B's z axis and the vertical
  grav_ok: bool = True      # DP4: the tilt comes from quiet gravity (rest / Gravity), not from a block mean polluted by acceleration


class Gravity:
  """long-run direction of gravity in B (pod) and in V (comma) from quiet 0.5 s bins (slow, decaying mean): the tilt that the heading
  fit rotates the pod's vectors by.  A block mean would be polluted by one-sided accelerations.  Offsets of the accelerometers stay in it:
  that is why it only serves the heading about the vertical (centred fit), never a published tilt."""
  DECAY = 0.99
  MIN_BINS = 8

  def __init__(self):
    self.sb, self.sv, self.n = np.zeros(3), np.zeros(3), 0.0

  def add_bin(self, hb, r_vw, steady=False):
    a_v = r_vw @ hb.a_w
    # DP4: a grade or the comma's 40 mg offset alone exceed 0.5 m/s^2 horizontally; a steady speed (from carState) is the quiet test
    if np.linalg.norm(hb.w_w) < QUIET_RATE and (steady or np.linalg.norm(a_v[:2]) < QUIET_ACC) and abs(np.linalg.norm(a_v) - frames.G) < QUIET_GRAV_TOL:
      self.sb = self.DECAY * self.sb + hb.a_b
      self.sv = self.DECAY * self.sv + a_v
      self.n = self.DECAY * self.n + 1.0

  def vectors(self):
    """(unit gravity in B, unit gravity in V) or None before enough quiet bins"""
    return (rot.unit(self.sb), rot.unit(self.sv)) if self.n >= self.MIN_BINS else None


class HeadingBlock:
  def __init__(self):
    self.bins = []
    self.excitation = 0.0       # of the centred horizontal comma accelerations: updated by fit()

  def add(self, hb):
    """False when the bin is dropped (angular acceleration above 1 rad/s^2, or the block is full and restarted)"""
    if float(np.linalg.norm(hb.dw_w)) > MAX_ANG_ACC:
      return False
    if len(self.bins) >= A2_MAX_BINS:
      self.bins = []
    self.bins.append(hb)
    return True

  def fit(self, r_vw, lever_dr=None, gravity=None, centre=None):
    """Heading fit of the bins so far.  lever_dr = position of the pod minus position of the comma in V (m) or None.
    centre = (pod a_b, comma a_w) at rest just before the block (DP4): the vectors are referenced to rest instead of centred on the block
    mean, so a pull-away keeps its full size (3 s at 2 m/s^2 = 24 (m/s^2)^2) and the rest vectors are the gravity.
    -> HeadingFit or None (fewer than 6 bins or no vertical)"""
    if len(self.bins) < (2 if centre is not None else 6):
      return None
    a_b = np.array([b.a_b for b in self.bins])
    a_v = (r_vw @ np.array([b.a_w for b in self.bins]).T).T
    if lever_dr is not None:                      # specific force at the pod's point: f + dw x r + w x (w x r)
      w = (r_vw @ np.array([b.w_w for b in self.bins]).T).T
      dw = (r_vw @ np.array([b.dw_w for b in self.bins]).T).T
      a_v = a_v + np.cross(dw, lever_dr) + np.cross(w, np.cross(w, lever_dr))
    if centre is not None:
      mb, mv = np.asarray(centre[0], float), r_vw @ np.asarray(centre[1], float)
      gravity = (mb, mv)
    else:
      mb, mv = a_b.mean(0), a_v.mean(0)
    if np.linalg.norm(mb) < 1.0 or np.linalg.norm(mv) < 1.0:
      return None
    grav_ok = gravity is not None
    gb, gv = gravity if gravity is not None else (mb, mv)
    rt = rot.min_rotation(gb, gv)                  # gravity of the pod onto the comma's vertical
    cb = (rt @ (a_b - mb).T).T[:, :2]
    ca = (a_v - mv)[:, :2]
    excitation = float((ca ** 2).sum())
    sc = float((cb[:, 0] * ca[:, 1] - cb[:, 1] * ca[:, 0]).sum())
    sd = float((cb * ca).sum())
    pb = float((cb ** 2).sum())
    if pb < 1e-6 or math.hypot(sc, sd) < 1e-9:
      return None
    psi = math.atan2(sc, sd)
    c, s = math.cos(psi), math.sin(psi)
    res = ca - cb @ np.array([[c, s], [-s, c]])    # ca - Rz(psi) cb
    sigma = math.sqrt(float((res ** 2).sum()) / max(1, 2 * len(cb) - 1) / pb)
    r_vb = rot.rot_z(psi) @ rt
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(rot.unit(gb)[2])))))     # B's z axis against the vertical
    return HeadingFit(rot.to_euler(r_vb)[2], sigma, excitation, len(cb), r_vw.T @ r_vb, tilt, grav_ok)


# ---------------------------------------------------------------------------------------------------- A3
class TiltTracker:
  """Change of the pod's tilt against the comma's, from gravity means of quiet 0.5 s bins (a window of 2 s).

  Reference: (R_ref, g_b_ref, c_ref) = the rotation estimate, the pod's gravity direction in B and the comma's in W at one moment.
  Later, with the same frozen R_ref, `change()` gives the rotation Q (in W) that restores R_ref g_b = c - e_ref where e_ref is the
  reference residual (the accelerometer offsets and the error of R_ref cancel): Q is applied to the CURRENT R_WB."""

  WINDOW = 4

  def __init__(self):
    self.ref = None
    self.win = []
    self.dn = []                                # R4c-patch P1a: recent |a_pod| - |a_comma| of quiet bins (constant offsets make it nonzero)

  def reset(self):
    self.__init__()

  def add_bin(self, hb, speed_ok=True):
    """feed 0.5 s heading bins (the caller passes every one): keeps the quiet ones"""
    a, c = hb.a_b, hb.a_w
    quiet = (speed_ok and np.linalg.norm(hb.w_w) < QUIET_RATE and np.linalg.norm(hb.dw_w) < MAX_ANG_ACC and abs(np.linalg.norm(a) - frames.G) < QUIET_GRAV_TOL
             and abs(np.linalg.norm(c) - frames.G) < QUIET_GRAV_TOL)
    if quiet:                                   # R4c-patch P1a: a tilt never changes the norm difference of the two accelerometers; a bin whose
      dn = float(np.linalg.norm(a) - np.linalg.norm(c))       # difference departs from the running median carries a lever-arm / vibration transient
      ok = len(self.dn) < 8 or abs(dn - float(np.median(self.dn))) < TILT_NORM_DEV
      self.dn.append(dn)
      del self.dn[:-60]
      quiet = ok
    if not quiet:
      self.win = []
      return
    self.win.append((a, c))
    del self.win[:-self.WINDOW]

  @property
  def have_window(self):
    return len(self.win) == self.WINDOW

  def means(self):
    a = np.mean([w[0] for w in self.win], 0)
    c = np.mean([w[1] for w in self.win], 0)
    return rot.unit(a), rot.unit(c)

  def set_reference(self, r_wb):
    if self.have_window:
      g, c = self.means()
      self.ref = (r_wb.copy(), g, c, c - r_wb @ g)
      return True
    return False

  def load_reference(self, r_wb, g_b, e_ref):
    """the reference stored with a calibration (store.PodRecord); the comma's gravity at that time is not needed, only e_ref"""
    self.ref = (np.asarray(r_wb, float), np.asarray(g_b, float), None, np.asarray(e_ref, float))

  def change(self):
    """-> Q (3x3 in W) or None without a reference / window.  Angle of Q is the tilt change."""
    if self.ref is None or not self.have_window:
      return None
    r_ref, _, _, e_ref = self.ref
    g, c = self.means()
    return rot.min_rotation(r_ref @ g, rot.unit(c - e_ref))

  def change_newest(self):
    """[4.2] the change read from the NEWEST 0.5 s bin alone (noise 0.2 deg): while a fresh change is seen the 2 s mean still holds old bins,
    the newest bin shows nearly the whole step.  -> Q (3x3 in W) or None"""
    if self.ref is None or not self.have_window:
      return None
    r_ref, _, _, e_ref = self.ref
    g, c = rot.unit(self.win[-1][0]), rot.unit(self.win[-1][1])
    return rot.min_rotation(r_ref @ g, rot.unit(c - e_ref))

  def rebase(self, r_wb):
    """after a change was applied or the estimate was reset: the new state is the reference"""
    self.ref = None
    self.set_reference(r_wb)
