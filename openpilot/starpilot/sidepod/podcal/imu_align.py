"""Observable A: the pod IMU against the comma IMU (design 3.2).  Both IMUs are rigid on one car body: their gyro vectors and their
accelerometer vectors are the same physical vectors seen in two frames.  Everything here works in the comma DEVICE frame W (= D of
frames.py) so that the comma's own calibration (`rpyCalib`) can change without invalidating stored blocks; the conversion to the
vehicle frame is R_VW = frames.vehicle_from_device(rpyCalib) at the moment of use.  R_WB takes pod body B to W.

  A1  gyro vectors, centred, Kabsch over a block of 0.1 s bins: the full rotation.  Closes at 2 (rad/s)^2 s of rotation energy
      (design 7.1); on a road without turns the block would never close, so it also closes after 120 s of driving with at least
      0.02 (rad/s)^2 s of energy (the design's "or 2 minutes of bumps"), provided the off-axis rates observe the heading.
  A2  accelerometer vectors, centred, 0.5 s bins: the heading about the vertical over 360 deg.  The lever arm term with the PRIOR
      position is subtracted; bins with an angular acceleration above 1 rad/s^2 are dropped.
  A3  accelerometer means: the CHANGE of the pod's tilt against the comma's (never an absolute tilt).

Garbage (NaN, wrong shape, time going backwards) is rejected and counted in `counters`.
"""
from dataclasses import dataclass
import math

import numpy as np

from . import frames, rot

BIN_S = 0.1
MIN_SAMPLES_PER_BIN = 3
A1_ENERGY = 2.0                    # (rad/s)^2 s
A1_MAX_AGE_S, A1_MIN_ENERGY = 120.0, 0.02
A1_MIN_BINS = 100
A1_MIN_OFFAXIS_RATE = math.radians(0.25)     # rad/s rms: the second singular value must carry this much (observability of the heading)
A1_MAX_BINS = 3600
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
  def __init__(self):
    self.b, self.w, self.energy = [], [], 0.0

  def add(self, g_b, g_w):
    self.b.append(g_b)
    self.w.append(g_w)
    self.energy += float(g_w @ g_w) * BIN_S
    if len(self.b) > A1_MAX_BINS:
      self.b, self.w, self.energy = [], [], 0.0      # never closed in 6 minutes of driving: start over (counted by the caller)
      return False
    return True

  @property
  def ready(self):
    n = len(self.b)
    return n >= A1_MIN_BINS and (self.energy >= A1_ENERGY or (n * BIN_S >= A1_MAX_AGE_S and self.energy >= A1_MIN_ENERGY))

  def solve(self):
    """-> (R_WB, observed) ; observed False when the off-axis rates do not carry the heading"""
    b, w = np.array(self.b), np.array(self.w)
    r, s = rot.kabsch(w - w.mean(0), b - b.mean(0))
    return r, s[1] / len(b) >= A1_MIN_OFFAXIS_RATE ** 2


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


class Gravity:
  """long-run direction of gravity in B (pod) and in V (comma) from quiet 0.5 s bins (slow, decaying mean): the tilt that the heading
  fit rotates the pod's vectors by.  A block mean would be polluted by one-sided accelerations.  Offsets of the accelerometers stay in it:
  that is why it only serves the heading about the vertical (centred fit), never a published tilt."""
  DECAY = 0.99
  MIN_BINS = 8

  def __init__(self):
    self.sb, self.sv, self.n = np.zeros(3), np.zeros(3), 0.0

  def add_bin(self, hb, r_vw):
    a_v = r_vw @ hb.a_w
    if np.linalg.norm(hb.w_w) < QUIET_RATE and np.linalg.norm(a_v[:2]) < QUIET_ACC and abs(np.linalg.norm(a_v) - frames.G) < QUIET_GRAV_TOL:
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

  def fit(self, r_vw, lever_dr=None, gravity=None):
    """Heading fit of the bins so far.  lever_dr = position of the pod minus position of the comma in V (m) or None.
    -> HeadingFit or None (fewer than 6 bins or no vertical)"""
    if len(self.bins) < 6:
      return None
    a_b = np.array([b.a_b for b in self.bins])
    a_v = (r_vw @ np.array([b.a_w for b in self.bins]).T).T
    if lever_dr is not None:                      # specific force at the pod's point: f + dw x r + w x (w x r)
      w = (r_vw @ np.array([b.w_w for b in self.bins]).T).T
      dw = (r_vw @ np.array([b.dw_w for b in self.bins]).T).T
      a_v = a_v + np.cross(dw, lever_dr) + np.cross(w, np.cross(w, lever_dr))
    mb, mv = a_b.mean(0), a_v.mean(0)
    if np.linalg.norm(mb) < 1.0 or np.linalg.norm(mv) < 1.0:
      return None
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
    return HeadingFit(rot.to_euler(r_vb)[2], sigma, excitation, len(cb), r_vw.T @ r_vb, tilt)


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

  def reset(self):
    self.__init__()

  def add_bin(self, hb, speed_ok=True):
    """feed 0.5 s heading bins (the caller passes every one): keeps the quiet ones"""
    a, c = hb.a_b, hb.a_w
    quiet = (speed_ok and np.linalg.norm(hb.w_w) < QUIET_RATE and np.linalg.norm(hb.dw_w) < 0.3 and abs(np.linalg.norm(a) - frames.G) < QUIET_GRAV_TOL
             and abs(np.linalg.norm(c) - frames.G) < QUIET_GRAV_TOL)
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

  def rebase(self, r_wb):
    """after a change was applied or the estimate was reset: the new state is the reference"""
    self.ref = None
    self.set_reference(r_wb)
