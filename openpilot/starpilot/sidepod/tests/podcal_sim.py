"""Adversarial simulator for the pod calibration (design 10.1 / C3).  Importable by the tests; also a CLI:

    python3 podcal_sim.py [profile] [minutes] [seed]      (profiles: town motorway straight unmarked stopgo reverse_first)

It generates time-consistent inputs for one car and one or two pods (any side, any true mounting) and feeds them to
`podcal.facade.PodCalibrator` objects in time order.  It must NOT share the library's assumptions, so it contains its OWN rotation
maths (Rodrigues), its own camera basis (built from vectors, not from Euler products), its own fisheye projection (written from the
lens formula theta_d = theta (1 + k1 theta^2 + ...)) and its own sensor axis map (the inverse of what locationd does, from the recorded
facts: at rest the sensord numbers read (+g, 0, 0)).  Only the data classes `LaneLine` (the library's input type) are imported.

Noise models are the reviewers' (/tmp/rv/mcA.py `profile`, `sensor`, `lever`; /tmp/rv/mcB.py lane geometry; /tmp/rv2/e3_gyro.py bump
rates): cross-axis and scale 1 %, accelerometer offsets 40 mg (comma) / 12 mg (pod), gyro biases, vibration that differs between the
panel and the windshield, 5 ms pod time offset, a 1 deg comma roll that the comma's calibration does not know, lane points with noise and
a slowly drifting bias, tapers / merges, vertical curvature, a road crown, grade, wrong position priors, a lens that differs from the
factory record, knocks, a yaw-only re-mount at link-up, and the SHARED SIGN ERROR (a half turn about the vertical in the comma's
chain: gyro and accelerometer agree with each other and with the pod, only the world is turned round).

Everything is seeded: the same Scenario gives byte-identical inputs.
"""
from dataclasses import dataclass, field
import math
import sys

import numpy as np

from openpilot.starpilot.sidepod.podcal.lane_direction import LaneLine

G = 9.80665
DEG = math.pi / 180.0
BASE_HZ = 208                          # physics rate; the IMUs sample every 2nd step (104 Hz)
LANE_WIDTH = 3.6
PROFILES = ("town", "motorway", "straight", "unmarked", "stopgo", "reverse_first")


# ======================================================================================== own geometry
def _rot(axis, ang):
  a = np.asarray(axis, float)
  a = a / np.linalg.norm(a)
  k = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
  return np.eye(3) + math.sin(ang) * k + (1 - math.cos(ang)) * (k @ k)


def _zyx(roll, pitch, yaw):
  return _rot([0, 0, 1], yaw) @ _rot([0, 1, 0], pitch) @ _rot([1, 0, 0], roll)


def camera_axes(yaw, pitch_down):
  """columns (right, down, forward) of a camera looking at azimuth `yaw` (left positive) and `pitch_down` below the horizon,
  built from vectors: forward f, right = f x up, down = f x right"""
  f = np.array([math.cos(pitch_down) * math.cos(yaw), math.cos(pitch_down) * math.sin(yaw), -math.sin(pitch_down)])
  right = np.cross(f, [0, 0, 1.0])
  right /= np.linalg.norm(right)
  return np.stack([right, np.cross(f, right), f], 1)


def sensord_from_device(d):
  """inverse of locationd's map D = (-S2, -S1, -S0)"""
  return np.array([-d[2], -d[1], -d[0]])


def project(lens, cam_pts):
  """camera-frame points (N, 3) -> (u, v, theta); equidistant fisheye with polynomial: rho = f theta (1 + k1 theta^2 + k2 theta^4)"""
  x, y, z = cam_pts.T
  theta = np.arctan2(np.hypot(x, y), z)
  rho = lens["f"] * theta * (1 + lens["k1"] * theta ** 2 + lens["k2"] * theta ** 4)
  n = np.maximum(np.hypot(x, y), 1e-9)
  return lens["cx"] + rho * x / n, lens["cy"] + rho * y / n, theta


FACTORY_LENS = dict(f=815.0, cx=960.0, cy=640.0, k1=0.0, k2=0.0, w=1920, h=1280)


# ======================================================================================== scenario
@dataclass
class PodSpec:
  serial: str
  side: str                                  # "left" | "right"
  dev_deg: tuple = (0.0, 0.0, 0.0)           # true mounting deviation about V x, y, z (roll, pitch, yaw) from the nominal side mount
  swapped_roles: bool = False


@dataclass
class Inject:
  cross_axis: float = 0.01
  scale: float = 0.01
  comma_acc_off_mg: float = 40.0
  pod_acc_off_mg: float = 12.0
  gyro_bias_dps: float = 0.3
  comma_roll_deg: float = 1.0                # the comma's real roll against the body; its calibration assumes 0
  comma_cal_err_deg: float = 0.2             # error of the comma's pitch / yaw calibration
  lens_mismatch: bool = True
  lane_noise_px: float = 1.5
  lane_bias_px: float = 1.0
  lane_bias_tau_s: float = 5.0
  lane_slope_bias: float = 0.004             # per camera, N(0, this): lane model range bias
  taper_share: float = 0.12                  # share of the time the far line merges at 1:50
  vert_curv: float = 1e-4                    # 1/m
  crown_deg: float = 1.1
  grade_pct: float = 4.0
  time_offset_s: float = 0.005
  comma_vib: float = 0.12                    # m/s^2 per sample, windshield
  pod_vib: float = 0.25                      # panel
  pod_gyro_vib_dps: float = 0.3
  pos_height_err: float = 0.10               # wrong position priors: the truth differs from the priors by this
  pos_x_err: float = 0.30
  pos_y_err: float = 0.03
  knocks: tuple = ()                         # ((t_s, (droll, dpitch, dyaw) deg), ...) of serial 0: the pod is knocked mid-drive
  remounts: tuple = ()                       # ((t_s, yaw_deg), ...): yaw-only re-mounts of pod 0 (dark pod: its yaw changes, then link-up)
  shared_sign_error: bool = False            # the comma's x and y axes (V frame) negated for gyro and accelerometer


@dataclass
class Scenario:
  profile: str = "town"
  duration_s: float = 300.0
  seed: int = 1
  pods: tuple = (PodSpec("P0", "left"),)
  inject: Inject = field(default_factory=Inject)
  wheelbase: float = 2.7
  marked: bool = None                        # None: from the profile


# ======================================================================================== world
def _smooth(x, n):
  return np.convolve(x, np.ones(n) / n, "same")


def _noise(rng, n, fs, f_lo, f_hi):
  """band-limited unit-rms noise"""
  w = rng.normal(0, 1, n)
  f = np.fft.rfftfreq(n, 1 / fs)
  w = np.fft.irfft(np.fft.rfft(w) * ((f >= f_lo) & (f <= f_hi)), n)
  return w / max(w.std(), 1e-12)


def _ar(rng, n, fs, tau, sigma):
  a = math.exp(-1 / (fs * tau))
  e = rng.normal(0, sigma * math.sqrt(1 - a * a), n)
  x = np.empty(n)
  x[0] = rng.normal(0, sigma)
  for i in range(1, n):
    x[i] = a * x[i - 1] + e[i]
  return x


class World:
  """one drive: the car's motion and the road; sensors and cameras are derived from it per pod"""

  def __init__(self, scn):
    self.scn = scn
    rng = self.rng = np.random.default_rng(scn.seed)
    inj = scn.inject
    n = self.n = int(scn.duration_s * BASE_HZ)
    dt = self.dt = 1.0 / BASE_HZ
    self.t = np.arange(n) * dt
    prof = scn.profile
    self.marked = prof != "unmarked" if scn.marked is None else scn.marked
    # ---------------- longitudinal
    target = np.zeros(n)
    amax_up, amax_dn = 2.2, 3.0
    reverse_s = 8.0 if prof == "reverse_first" else 0.0
    i = int(reverse_s * BASE_HZ)
    speeds = {"town": (8, 14), "motorway": (27, 30), "straight": (15, 25), "unmarked": (15, 25), "stopgo": (3, 8), "reverse_first": (12, 20)}[prof]
    cur = 0.0 if prof in ("town", "stopgo", "reverse_first", "straight", "unmarked") else 28.0
    while i < n:
      if prof in ("town", "stopgo"):
        stop = int(rng.uniform(3, 7) * BASE_HZ)
        target[i:i + stop] = 0.0
        i += stop
        go = int(rng.uniform(12, 25) * BASE_HZ) if prof == "town" else int(rng.uniform(5, 10) * BASE_HZ)
        target[i:i + go] = rng.uniform(*speeds)
        i += go
      elif prof == "motorway":
        seg = int(rng.uniform(60, 120) * BASE_HZ)
        cur = float(np.clip(cur + rng.normal(0, 1.0), *speeds))
        target[i:i + seg] = cur
        i += seg
      else:
        seg = int(rng.uniform(25, 50) * BASE_HZ)
        stop = prof in ("straight", "unmarked", "reverse_first") and rng.random() < 0.3
        target[i:i + seg] = 0.0 if stop else rng.uniform(*speeds)
        i += seg
    if prof == "motorway":
      amax_up, amax_dn = 0.5, 0.8
    v = np.empty(n)
    v[0] = cur if prof == "motorway" else 0.0
    for k in range(1, n):
      v[k] = v[k - 1] + float(np.clip((target[k] - v[k - 1]) * 0.8, -amax_dn, amax_up)) * dt
    v = _smooth(v, int(0.8 * BASE_HZ))
    nrev = int(reverse_s * BASE_HZ)
    if nrev:                                     # reversing out: backwards with a start and a stop, a pause, then the profile
      t_r = self.t[:nrev]
      v[:nrev] = -2.2 * np.sin(np.pi * t_r / reverse_s) ** 2
    self.v = v
    self.a = np.gradient(v, dt)
    # ---------------- road yaw rate
    om = np.zeros(n)
    kap = np.zeros(n)
    i = 0
    while i < n:
      L = int(rng.uniform(3, 8) * BASE_HZ)
      gap = int(rng.uniform(10, 40) * BASE_HZ)
      if prof != "motorway":
        L = int(rng.uniform(4, 8) * BASE_HZ)
        turn = rng.choice([-1, 1]) * (math.pi / 2 if rng.random() < 0.7 else math.pi / 4)      # corners: mostly right angles
        w = 2 * turn / (L / BASE_HZ) if (prof == "town" or rng.random() < 0.35) else 0.0       # sin^2 window: angle = peak * duration / 2
        om[i:i + L] = (w * np.sin(np.linspace(0, np.pi, L)) ** 2)[:n - i]
      elif prof == "motorway":
        c = rng.normal(0, 0.0007)
        L = int(rng.uniform(15, 40) * BASE_HZ)
        kap[i:i + L] = (c * np.sin(np.linspace(0, np.pi, L)) ** 2)[:n - i]
      i += L + gap
    om += self.v * kap
    # ---------------- lateral: lane index, lane changes, wander
    y_abs = np.zeros(n)
    wander = _noise(rng, n, BASE_HZ, 0.04, 0.14) * (0.12 if prof != "motorway" else 0.18)     # heading in lane about 0.15 deg rms at 25 m/s
    lane_change = np.zeros(n)
    if prof in ("motorway", "straight", "unmarked", "town"):
      i = int(rng.uniform(15, 30) * BASE_HZ)
      dirn = 1
      while i < n - 6 * BASE_HZ:
        if v[i] > 8:
          m = int(4 * BASE_HZ)
          shape = 0.5 - 0.5 * np.cos(np.linspace(0, np.pi, m))
          lane_change[i:i + m] += shape * LANE_WIDTH * dirn
          lane_change[i + m:] += LANE_WIDTH * dirn
          dirn = -dirn
          self._lc = getattr(self, "_lc", []) + [(i * dt, (i + m) * dt)]
        i += int(rng.uniform(35, 60) * BASE_HZ)
    y_abs = wander + lane_change
    chi = np.gradient(y_abs, dt) / np.maximum(np.abs(v), 3.0) * (np.abs(v) > 1.0)
    self.chi = np.clip(chi, -0.1, 0.1)
    self.y_abs = y_abs
    om += np.gradient(self.chi, dt)
    self.om = om
    self.kap = kap
    self.lane_c = np.round(y_abs / LANE_WIDTH) * LANE_WIDTH
    self.lc_spans = getattr(self, "_lc", [])
    # ---------------- body attitude: suspension, bumps, grade, cross slope
    a_lat = v * om
    grade = _smooth(0.5 * (inj.grade_pct / 100) * np.sin(2 * np.pi * self.t / rng.uniform(60, 200) + rng.uniform(0, 6)) +
                    0.5 * (inj.grade_pct / 100) * np.sin(2 * np.pi * self.t / rng.uniform(300, 900) + rng.uniform(0, 6)), 5)
    cross = (inj.crown_deg * DEG) * (1.0 + 0.3 * np.sin(2 * np.pi * self.t / rng.uniform(100, 400) + rng.uniform(0, 6)))
    bump_amp = (1.5 if prof in ("town", "stopgo") else 0.8) * DEG                # rate rms, rad/s
    bump_rate = 1.5
    phi_b = _noise(rng, n, BASE_HZ, 0.5, 3.0) * bump_amp / (2 * np.pi * bump_rate)
    th_b = _noise(rng, n, BASE_HZ, 0.5, 3.0) * bump_amp / (2 * np.pi * bump_rate)
    self.theta_susp = -0.5 * DEG * self.a + th_b           # pitch down positive (about +y), relative to the road
    self.phi_susp = 0.5 * DEG * a_lat + phi_b              # roll positive = right side down
    theta = self.theta_susp - grade                         # nose up on a climb: grade > 0
    phi = self.phi_susp + cross
    az = _noise(rng, n, BASE_HZ, 0.5, 6.0) * 0.3
    # body angular rates (V axes) and specific force at the reference point
    self.w = np.stack([np.gradient(phi, dt), np.gradient(theta, dt), om], 1)
    self.wd = np.gradient(self.w, dt, axis=0)
    gb = G * np.stack([-np.sin(theta), np.cos(theta) * np.sin(phi), np.cos(theta) * np.cos(phi)], 1)
    self.f0 = gb + np.stack([self.a, a_lat, az], 1)
    self.r0 = np.array([1.0, 0.0, 0.5])
    # ---------------- comma
    self.comma_pos = np.array([1.8, 0.05, 1.25])
    roll_c = inj.comma_roll_deg * DEG
    self.comma_rpy = np.array([roll_c, rng.normal(2.0, 1.0) * DEG, rng.normal(0.0, 1.5) * DEG])
    self.comma_cal = np.array([0.0, self.comma_rpy[1] + rng.normal(0, inj.comma_cal_err_deg) * DEG,
                               self.comma_rpy[2] + rng.normal(0, inj.comma_cal_err_deg) * DEG])
    # ---------------- lens, taper, vertical curvature
    self.lens = dict(FACTORY_LENS)
    if inj.lens_mismatch:
      self.lens.update(f=815.0 * 1.005, cx=964.0, cy=637.0, k1=-0.01)
    self.taper = np.zeros(n)
    i = 0
    while i < n:
      i += int(rng.uniform(20, 60) * BASE_HZ)
      L = int(rng.uniform(15, 40) * BASE_HZ)
      if rng.random() < inj.taper_share * 2.5 and i < n:
        self.taper[i:i + L] = 0.02 * rng.choice([-1, 1])
      i += L
    self.vcurv = inj.vert_curv * np.sin(2 * np.pi * self.t / 40.0 + rng.uniform(0, 6))
    self.steer_deg = np.degrees(np.arctan(scn.wheelbase * om / np.maximum(np.abs(v), 1.0))) * 15.0
    self.blinker = np.zeros(n, bool)
    for a, b in self.lc_spans:
      self.blinker[int((a - 2) * BASE_HZ):int((b + 1) * BASE_HZ)] = True
    self.blinker[:] = self.blinker | (np.abs(om) > 0.15) * (v > 1)

  # ------------------------------------------------------------------ sensors
  def lever(self, r):
    d = r - self.r0
    return self.f0 + np.cross(self.wd, d) + np.cross(self.w, np.cross(self.w, d))

  def _sensor(self, rng, f, w, acc_off_mg, vib, gyro_vib_dps):
    inj = self.scn.inject
    n = len(f)
    mf = np.eye(3) + np.diag(rng.normal(0, inj.scale, 3)) + np.where(np.eye(3) > 0, 0, rng.normal(0, inj.cross_axis, (3, 3)))
    mg = np.eye(3) + np.diag(rng.normal(0, inj.scale, 3)) + np.where(np.eye(3) > 0, 0, rng.normal(0, inj.cross_axis, (3, 3)))
    acc = f @ mf.T + rng.uniform(-1, 1, 3) * acc_off_mg * 1e-3 * G + rng.normal(0, vib, (n, 3)) + rng.normal(0, 0.006, (n, 3))
    gyro = w @ mg.T + rng.uniform(-1, 1, 3) * inj.gyro_bias_dps * DEG + rng.normal(0, gyro_vib_dps * DEG, (n, 3)) + rng.normal(0, 0.0009, (n, 3))
    return acc, gyro

  def comma_stream(self):
    """-> (t, accel S, gyro S) at 104 Hz: sensord message numbers"""
    inj = self.scn.inject
    rng = np.random.default_rng(self.scn.seed + 101)
    idx = np.arange(0, self.n, 2)
    f = self.lever(self.comma_pos)[idx]
    w = self.w[idx]
    # V -> calibrated (x fwd, y right, z down) -> device by the true comma attitude (calibrated->device) -> sensord numbers
    k = np.diag([1.0, -1.0, -1.0])
    if inj.shared_sign_error:
      flip = np.diag([-1.0, -1.0, 1.0])                      # a half turn about the vertical in the comma's chain
      k = k @ flip
    d_from_v = _zyx(*self.comma_rpy) @ k
    fs = np.array([sensord_from_device(d_from_v @ x) for x in f])
    ws = np.array([sensord_from_device(d_from_v @ x) for x in w])
    acc, gyro = self._sensor(rng, fs, ws, inj.comma_acc_off_mg, inj.comma_vib, 0.1)
    return self.t[idx], acc, gyro

  # ------------------------------------------------------------------ pods
  def r_vb(self, spec, t, k_idx=0):
    """true pod rotation at time t: nominal side mount, mounting deviation, knocks and re-mount (about V axes)"""
    nominal = np.eye(3) if spec.side == "left" else _rot([0, 0, 1], math.pi)
    dev = np.array(spec.dev_deg, float)
    if spec is self.scn.pods[0]:
      for (tk, d) in self.scn.inject.knocks:
        if t >= tk:
          dev = dev + np.array(d, float)
      for (tr, yaw) in self.scn.inject.remounts:
        if t >= tr:
          dev = dev + np.array([0.0, 0.0, yaw])
    return _zyx(dev[0] * DEG, dev[1] * DEG, dev[2] * DEG) @ nominal

  def pod_position(self, spec):
    inj = self.scn.inject
    s = 1.0 if spec.side == "left" else -1.0
    return np.array([self.scn.wheelbase + inj.pos_x_err, s * (0.92 + inj.pos_y_err), 0.90 + inj.pos_height_err])

  def pod_stream(self, spec):
    """-> (t stamped, accel I, gyro I) at 104 Hz with the 5 ms time offset"""
    inj = self.scn.inject
    rng = np.random.default_rng(self.scn.seed + 202 + len(spec.serial) + sum(map(ord, spec.serial)))
    idx = np.arange(1, self.n, 2)
    f = self.lever(self.pod_position(spec))[idx]
    w = self.w[idx]
    seg = [self.r_vb(spec, tt) for tt in (self.t[idx[0]],)]
    # rotation changes only at knocks / re-mount: build per sample cheaply
    times = self.t[idx]
    change = sorted({0.0} | {k[0] for k in inj.knocks} | {r[0] for r in inj.remounts})
    fb = np.empty_like(f)
    wb = np.empty_like(w)
    for j, t0 in enumerate(change):
      t1 = change[j + 1] if j + 1 < len(change) else math.inf
      m = (times >= t0) & (times < t1)
      r = self.r_vb(spec, t0)
      fb[m] = f[m] @ r
      wb[m] = w[m] @ r
    acc, gyro = self._sensor(rng, fb, wb, inj.pod_acc_off_mg, inj.pod_vib, inj.pod_gyro_vib_dps)
    return times + inj.time_offset_s, acc, gyro


# ======================================================================================== lane model output
def _sgn(side):
  return (1.0 if side == "left" else -1.0)


def lane_frame(world, spec, role, k, state):
  """lines of one camera at base index k: [LaneLine] (sensor pixels of the TRUE lens, with noise and a drifting bias)"""
  scn, inj = world.scn, world.scn.inject
  if not world.marked:
    return []
  rng = state["rng"]
  s = _sgn(spec.side)
  t = world.t[k]
  r_vb = world.r_vb(spec, t)
  phys = (0 if role == 0 else 1) if spec.side == "left" else (1 if role == 0 else 0)
  yaw_c = (45.0 if phys == 0 else 135.0) * DEG
  r_vc = r_vb @ camera_axes(yaw_c, 30 * DEG)
  cam = world.pod_position(spec)
  chi, y = world.chi[k], world.y_abs[k]
  c = world.lane_c[k]
  # ground relative to the car frame: suspension pitch / roll, vertical curvature
  th, ph = world.theta_susp[k], world.phi_susp[k]
  lines = []
  for j, n0 in enumerate((c + s * LANE_WIDTH / 2, c + s * 1.5 * LANE_WIDTH)):
    sg = cam[0] + np.linspace(2.0, 45.0, 40) * (1 if role == 0 else -1)
    shift = n0 - y + 0.5 * world.kap[k] * sg ** 2 - state["slope"][role] * sg
    if j == 1:
      shift = shift - s * world.taper[k] * abs(sg)
    lat = shift
    xs = math.cos(-chi) * sg - math.sin(-chi) * lat
    ys = math.sin(-chi) * sg + math.cos(-chi) * lat
    zs = xs * math.tan(th) - ys * math.tan(ph) + 0.5 * world.vcurv[k] * xs ** 2
    if j == 1:                                                   # crown: the far lane slopes the other way
      zs = zs - np.tan(inj.crown_deg * DEG) * (np.abs(ys) - LANE_WIDTH) * (np.abs(ys) > LANE_WIDTH)
    rel = np.stack([xs, ys, zs], 1) - cam                       # from the camera; the ground is z = 0 of the car frame (under the wheels)
    camp = rel @ r_vc
    u, v, theta = project(world.lens, camp)
    ok = (camp[:, 2] > 0.05) & (theta < 67 * DEG) & (u >= 0) & (u <= 1919) & (v >= 0) & (v <= 1279)
    if ok.sum() < 6:
      continue
    bias = state["bias"][role][j]
    uv = np.stack([u[ok], v[ok]], 1) + bias + rng.normal(0, inj.lane_noise_px, (int(ok.sum()), 2))
    lines.append(LaneLine(0, 0.9, uv))
  # drift the biases (AR(1), per frame at 20 Hz)
  a = math.exp(-0.05 / inj.lane_bias_tau_s)
  for jj in range(2):
    state["bias"][role][jj] = a * state["bias"][role][jj] + rng.normal(0, inj.lane_bias_px * math.sqrt(1 - a * a), 2)
  return lines


# ======================================================================================== driving the library
@dataclass
class Result:
  steps: list = field(default_factory=list)          # [(t, {serial: Pod})] at 4 Hz
  world: World = None
  specs: tuple = ()


def _events(world, specs):
  """all input events as (time, order, kind, payload) sorted by time"""
  inj = world.scn.inject
  ev = []
  t, a, g = world.comma_stream()
  for i in range(len(t)):
    ev.append((t[i], 1, "comma_imu", i))
  pod_streams = {}
  for sp in specs:
    pt, pa, pg = world.pod_stream(sp)
    pod_streams[sp.serial] = (pa, pg)
    for i in range(len(pt)):
      ev.append((pt[i], 2, ("pod_imu", sp.serial), i))
  fr = np.arange(0, world.n, BASE_HZ // 20)
  for j, k in enumerate(fr):
    ev.append((world.t[k], 0, "car", k))
    ev.append((world.t[k] + 0.001, 0, "comma_lane", k))
    for sp in specs:
      for role in (0, 1):
        ev.append((world.t[k] + 0.002, 3, ("lane", sp.serial, role), k))
  for j in range(int(world.scn.duration_s * 4)):
    ev.append((j * 0.25 + 0.003, 0, "calib", None))
    ev.append((j * 0.25 + 0.2, 4, "step", None))
  for tr, _ in inj.remounts:
    ev.append((tr + 0.01, 0, "link_up", None))
  ev.sort(key=lambda e: (e[0], e[1]))
  return ev, (t, a, g), pod_streams


def drive(scn, calibrators, step_hook=None, peers=True, limit_s=None):
  """Feed one drive to the calibrators ({serial: PodCalibrator}).  -> Result with the 4 Hz outputs.  step_hook(t, outputs) may inspect."""
  world = World(scn)
  specs = scn.pods
  ev, (ct, ca, cg), pods = _events(world, specs)
  rng = np.random.default_rng(scn.seed + 303)
  states = {sp.serial: dict(rng=np.random.default_rng(scn.seed + 404 + i), bias={0: [np.zeros(2), np.zeros(2)], 1: [np.zeros(2), np.zeros(2)]},
                            slope={0: rng.normal(0, scn.inject.lane_slope_bias), 1: rng.normal(0, scn.inject.lane_slope_bias)})
            for i, sp in enumerate(specs)}
  by_serial = {sp.serial: sp for sp in specs}
  res = Result(world=world, specs=specs)
  cal_noise = np.random.default_rng(scn.seed + 505)
  for t, _, kind, payload in ev:
    if limit_s is not None and t > limit_s:
      break
    if kind == "comma_imu":
      for c in calibrators.values():
        c.feed_comma_imu(t, ca[payload], cg[payload])
    elif kind == "car":
      k = payload
      for c in calibrators.values():
        c.feed_car(t, abs(world.v[k]), abs(world.v[k]) < 0.05, bool(world.v[k] > -0.05), float(world.steer_deg[k]), bool(world.blinker[k]))
    elif kind == "comma_lane":
      k = payload
      lc, y = world.lane_c[k], world.y_abs[k]
      noise = cal_noise.normal(0, 0.02, 2)
      p = 0.9 if world.marked else 0.15
      for c in calibrators.values():
        c.feed_comma_lanes(t, lc + LANE_WIDTH / 2 - y + noise[0], p, lc - LANE_WIDTH / 2 - y + noise[1], p,
                           float(world.chi[k] + cal_noise.normal(0, 0.1 * DEG)))
    elif kind == "calib":
      for c in calibrators.values():
        c.feed_comma_calibration(tuple(world.comma_cal), True)
    elif kind == "link_up":
      calibrators[specs[0].serial].connect(t)
    elif kind == "step":
      out = {s: c.step(t) for s, c in calibrators.items()}
      if peers and len(out) == 2:
        (sa, a_), (sb, b_) = out.items()
        calibrators[sa].set_peer(b_.side if b_.side != "unknown" else None, calibrators[sb].tilt_change_deg)
        calibrators[sb].set_peer(a_.side if a_.side != "unknown" else None, calibrators[sa].tilt_change_deg)
      res.steps.append((t, out))
      if step_hook:
        step_hook(t, out)
    elif kind[0] == "pod_imu":
      pa, pg = pods[kind[1]]
      calibrators[kind[1]].feed_pod_imu(t, pa[payload], pg[payload])
    elif kind[0] == "lane":
      sp = by_serial[kind[1]]
      lines = lane_frame(world, sp, kind[2], payload, states[kind[1]])
      phys = (kind[2] if sp.side == "left" else 1 - kind[2])
      calibrators[kind[1]].feed_pod_lanes(t, kind[2], phys, lines)
  return res


def true_rvb(res, serial, t):
  sp = next(s for s in res.specs if s.serial == serial)
  return res.world.r_vb(sp, t)


# ======================================================================================== scoring (own maths)
def _log(r):
  """rotation vector of a rotation matrix"""
  c = max(-1.0, min(1.0, (np.trace(r) - 1) / 2))
  a = math.acos(c)
  if a < 1e-9:
    return np.zeros(3)
  v = np.array([r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1]])
  a = min(a, math.pi - 1e-6)                                  # the tests never compare near a half turn
  return v / (2 * math.sin(a)) * a


def attitude_error_deg(rpy_est, r_true):
  """(roll, pitch, yaw) error in degrees of an estimate given as the pod's published rpy (V <- B), per axis of V"""
  return _log(_zyx(*rpy_est) @ r_true.T) / DEG


def unproject(lens, u, v):
  """own inverse of the fisheye: pixel -> unit ray in the camera frame (bisection on theta of rho(theta))"""
  du, dv = u - lens["cx"], v - lens["cy"]
  rho = math.hypot(du, dv)
  lo, hi = 0.0, 1.6
  for _ in range(60):
    mid = 0.5 * (lo + hi)
    r = lens["f"] * mid * (1 + lens["k1"] * mid ** 2 + lens["k2"] * mid ** 4)
    lo, hi = (mid, hi) if r < rho else (lo, mid)
  th = 0.5 * (lo + hi)
  n = max(rho, 1e-12)
  return np.array([math.sin(th) * du / n, math.sin(th) * dv / n, math.cos(th)])


def position_error(world, spec, role, r_vb_true, r_vb_est, pos_used, d, lateral=1.7):
  """(fore-aft, sideways) error in metres at a ground point d m ahead (forward role) / behind (rear role) of the pod and `lateral` m
  outside the pod: the point is projected with the TRUTH (true rotation, true lens, true position) and ray-cast with the ESTIMATE
  (estimated rotation, FACTORY lens, the position in use), then intersected with the ground plane under the position in use."""
  s = _sgn(spec.side)
  phys = (0 if role == 0 else 1) if spec.side == "left" else (1 if role == 0 else 0)
  axes = camera_axes((45.0 if phys == 0 else 135.0) * DEG, 30 * DEG)
  cam = world.pod_position(spec)
  pt = np.array([cam[0] + (1.0 if role == 0 else -1.0) * d, cam[1] + s * lateral, 0.0])
  u, v, _ = project(world.lens, ((pt - cam) @ (r_vb_true @ axes))[None])
  ray = r_vb_est @ axes @ unproject(FACTORY_LENS, float(u[0]), float(v[0]))
  if ray[2] >= -1e-3:
    return float("inf"), float("inf")
  pos = np.asarray(pos_used, float)
  hit = pos + ray * (-pos[2] / ray[2])
  return float(abs(hit[0] - pt[0])), float(abs(hit[1] - pt[1]))


def first_time(res, serial, pred):
  """first output time from which `pred(pod)` holds to the end of the run (None if never)"""
  t_first = None
  for t, out in res.steps:
    if pred(out[serial]):
      t_first = t if t_first is None else t_first
    else:
      t_first = None
  return t_first


def trace(res, serial, stride=4):
  """[(t, pod, attitude error deg (3), [(fore-aft, sideways) true error at each camera's published range])] every `stride` steps (4 Hz)"""
  sp = next(s for s in res.specs if s.serial == serial)
  rows = []
  for t, out in res.steps[::stride]:
    p = out[serial]
    r_true = res.world.r_vb(sp, t)
    err = attitude_error_deg(p.rpy, r_true)
    at = [position_error(res.world, sp, c.role, r_true, _zyx(*p.rpy), p.position, c.trustedRangeM) if c.trustedRangeM > 0 else (0.0, 0.0)
          for c in p.cameras]
    rows.append((t, p, err, at))
  return rows


def summary(res, serial):
  """scores of the final state of one pod: attitude error (deg, own maths), published sigma, ranges, and the true error at the range"""
  sp = next(s for s in res.specs if s.serial == serial)
  t, out = res.steps[-1]
  p = out[serial]
  r_true = res.world.r_vb(sp, t)
  err = attitude_error_deg(p.rpy, r_true)
  sig = np.degrees(np.array(p.rpyStd))
  rng_true = []
  for cam in p.cameras:
    rr = cam.trustedRangeM
    if rr > 0:
      rng_true.append(position_error(res.world, sp, cam.role, r_true, _zyx(*p.rpy), p.position, rr))
    else:
      rng_true.append((0.0, 0.0))
  return dict(t_end=t, status=p.status.name, side=p.side, confirmed=p.sideConfirmed, progress=p.progress, err=err, sigma=sig,
              ranges=[c.trustedRangeM for c in p.cameras], err_at_range=rng_true, events=p.mountEvents,
              t_side=first_time(res, serial, lambda q: q.sideConfirmed), t_full=first_time(res, serial, lambda q: q.progress >= 100),
              t_cal=first_time(res, serial, lambda q: q.status.name == "calibrated"), reasons=[r.name for r in p.reasons],
              waiting=[w.name for w in p.waitingFor])


if __name__ == "__main__":
  from openpilot.starpilot.sidepod.podcal.facade import PodCalibrator
  prof = sys.argv[1] if len(sys.argv) > 1 else "town"
  mins = float(sys.argv[2]) if len(sys.argv) > 2 else 5.0
  seed = int(sys.argv[3]) if len(sys.argv) > 3 else 1
  scn = Scenario(profile=prof, duration_s=mins * 60, seed=seed)
  cal = {"P0": PodCalibrator("P0")}
  out = drive(scn, cal)
  for t, o in out.steps[::40]:
    p = o["P0"]
    print(f"{t:6.1f} {p.status.name:13s} {p.side:7s} conf={p.sideConfirmed} prog={p.progress:3d} range={p.cameras[0].trustedRangeM:4.1f} "
          f"rpy={np.degrees(p.rpy).round(1)} waiting={[w.name for w in p.waitingFor]}")
