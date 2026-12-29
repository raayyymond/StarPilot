"""Adversarial simulator for the pod calibration (design 10.1 / C3, revision 4).  Importable by the tests; also a CLI:

    python3 podcal_sim.py [profile] [minutes] [seed]
    profiles: town motorway straight unmarked stopgo reverse_first slowlane town_nolines rough

It generates time-consistent inputs for one car and one or two pods (any side, any true mounting) and feeds them to
`podcal.facade.PodCalibrator` objects in time order.  It must NOT share the library's assumptions, so it contains its OWN rotation
maths (Rodrigues), its own camera basis (built from vectors, not from Euler products), its own fisheye projection (written from the
lens formula theta_d = theta (1 + k1 theta^2 + ...)) and its own sensor axis map (the inverse of what locationd does, from the recorded
facts: at rest the sensord numbers read (+g, 0, 0)).  Only the data class `LaneLine` (the library's input type) is imported.

THE DEFAULTS OF `Inject` ARE THE ACCEPTANCE CONDITIONS of design 10.1 item 2 and may not be weakened per test: tapers 1:50 for 12 % of
the time, vertical curvature 3e-4 1/m, grade +-8 %, a one-sided cross slope of 1.1 deg +- 30 % that is reversed for 20 % of the time,
1 % cross-axis and scale on all four sensors, 40 / 12 mg offsets, comma roll 1 deg, a lens that differs from the record, wrong position
priors (10 cm, 30 cm), a drifting 1 px lane bias, future / backward timestamps.  Options that are NOT defaults (shared sign error, pod
chain sign error, knocks, removals, ...) are scenario features.

What the pod says and what it is told: the pod's declared camera role follows the side it was last TOLD (the side the library
published, delayed by 0.5 s), never the truth; before it is told it runs no lane model (no lane frames, no objects).  Lane and object
events carry the PHYSICAL camera index; `declared_role_mode` = "told" (default) | "truth" (the pod labels by the true side: the
condition under which the review's library silently dropped frames) | "inverted".

Everything is seeded: the same Scenario gives byte-identical inputs.
"""
from dataclasses import dataclass, field
import inspect
import math
import sys

import numpy as np

from openpilot.starpilot.sidepod.podcal.lane_direction import LaneLine

G = 9.80665
DEG = math.pi / 180.0
BASE_HZ = 208                          # physics rate; the IMUs sample every 2nd step (104 Hz)
LANE_WIDTH = 3.6
PROFILES = ("town", "motorway", "straight", "unmarked", "stopgo", "reverse_first", "slowlane", "town_nolines", "rough")
_BASE = {"town_nolines": "town", "slowlane": "motorway", "rough": "straight"}       # movement model of the profile
TOLD_DELAY_S = 0.5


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


def role_true(side, phys):
  """the simulator's own map: the left pod's camera in body slot 0 looks forward, the right pod's camera in body slot 0 looks rearward.
  Body slot 0 is at yaw 45 deg of the pod body, slot 1 at 135 deg.  The camera that is wired as `phys` sits in slot `phys ^ spec.flip`;
  the callers apply that."""
  return phys if side == "left" else 1 - phys


def mismatched(lens):
  """the lens as it really is, when the stated one is a little off (the same offsets as the default pod's)"""
  return dict(lens, f=lens["f"] * 1.005, cx=lens["cx"] + 4.0, cy=lens["cy"] - 3.0, k1=lens["k1"] - 0.01)


# ======================================================================================== scenario
@dataclass
class PodSpec:
  serial: str
  side: str                                  # "left" | "right"
  dev_deg: tuple = (0.0, 0.0, 0.0)           # true mounting deviation about V x, y, z (roll, pitch, yaw) from the nominal side mount
  swapped_roles: bool = False
  # ---- what may differ from the library's built-in assumptions (defaults: nothing differs)
  imu_axes: tuple = None                     # 9 numbers, row-major: turns a motion-sensor chip vector into the pod body frame.  None: equal
  flip: int = 0                              # 1: the camera wired as 0 sits in body slot 1
  lenses: tuple = None                       # what the pod's record states, by WIRE camera: two dicts like FACTORY_LENS.  None: the default


@dataclass
class Removal:
  """pod 0 is taken off the car and put back: kind "unplug" (link down for `dur_s`, new mount `dev_deg` added when re-plugged), "slide"
  (the same with a yaw-only change), "cable_in" (the cable stays in; the pod is handled for 3 s and left with `dev_deg` added).  The
  car is held at a standstill from `Inject.removal_stop_lead_s` before to `stand_after_s` after the whole action (a negative
  `stand_after_s` lets the car move off before the link returns).  `lift_deg`: the hand lifts a handled pod this far out and back
  (0 = a gentle re-seat); `reseat_s`: the duration of the handling of a "cable_in" re-seat (20 = slow)."""
  t: float
  kind: str = "unplug"
  dur_s: float = 20.0
  dev_deg: tuple = (0.0, 0.0, 0.0)
  lift_deg: float = 25.0
  reseat_s: float = 3.0
  stand_after_s: float = 6.0


@dataclass
class Creep:
  """R4d D0: the pod turns smoothly by `dev_deg` (droll, dpitch, dyaw) between t and t + dur_s, whatever the car does (a slow re-seat while
  driving; with the car standing it is a slow turn at rest)"""
  t: float
  dur_s: float = 20.0
  dev_deg: tuple = (0.0, 0.0, 0.0)


@dataclass
class Wash:
  """R4d D0: a car wash.  The car stands (creep_mps = 0) or creeps on the conveyor (speed `creep_mps`, no yaw) from `t` to `t + dur_s`; the pod is
  pushed about the vertical every 1.2-2 s by up to `push_deg` (a bounded random walk of the yaw offset) and ends `end_dev_deg` (droll, dpitch,
  dyaw) off where it was; the body rocks `rock_deg`.  The car stands `lead_s` before."""
  t: float
  dur_s: float = 60.0
  push_deg: float = 2.5
  end_dev_deg: tuple = (0.0, 0.0, 0.0)
  creep_mps: float = 0.25
  rock_deg: float = 0.4
  lead_s: float = 25.0


@dataclass
class People:
  """R4d D0: at a stop of `stop_s` from `t`, `n` people get in, `first_s` after the stop begins and every `gap_s`: the whole body rolls
  `roll_deg` and pitches `pitch_deg` (a step of at most `rate_dps` deg/s); the pod is rigid on the body"""
  t: float
  stop_s: float = 75.0
  n: int = 3
  roll_deg: float = 0.8
  pitch_deg: float = 0.3
  rate_dps: float = 6.0
  first_s: float = 12.0
  gap_s: float = 15.0


@dataclass
class Inject:
  cross_axis: float = 0.01
  scale: float = 0.01
  comma_acc_off_mg: float = 40.0
  pod_acc_off_mg: float = 12.0
  gyro_bias_dps: float = 0.3
  comma_roll_deg: float = None               # the comma's real roll against the body; its calibration assumes 0.  None = drawn N(0, 1.0) per seed
  #                                            (the CI drives pass 1.0, the old fixed value)
  comma_cal_err_deg: float = 0.2             # error of the comma's pitch / yaw calibration
  lens_mismatch: bool = True
  lane_noise_px: float = 1.5
  lane_bias_px: float = 1.0
  lane_bias_tau_s: float = 5.0
  lane_slope_bias: float = 0.004             # per camera, N(0, this): lane model range bias
  n_lines: int = 3                           # lines the lane model returns per camera: the next lanes' lines at 0.5, 1.5, 2.5 lane widths
  taper_share: float = 0.12                  # share of the time the far line merges at 1:50
  vert_curv: float = 3e-4                    # 1/m
  crown_deg: float = 1.1                     # one-sided cross slope 1.1 deg +- 30 %
  cross_reverse_share: float = 0.2           # ... reversed for 20 % of the time
  grade_pct: float = 8.0                     # grade +-8 %
  time_offset_s: float = 0.005
  comma_vib: float = 0.12                    # m/s^2 per sample, windshield
  pod_vib: float = 0.25                      # panel
  pod_gyro_vib_dps: float = 0.3
  pos_height_err: float = None               # wrong position priors: the truth differs from the priors by this.  None = drawn per seed from the
  pos_x_err: float = None                    # prior sigmas of design 3.6: N(0, 0.10 m), N(0, 0.30 m), N(0, 0.06 m).  The CI drives pass the old
  pos_y_err: float = None                    # fixed +1 sigma values 0.10 / 0.30 / 0.03
  device_motion: bool = True                 # the comma's `deviceMotion` rate (bias-free, valid from 10 s); False: never valid (the `nodm` subset)
  device_motion_bias_dps: float = 0.02       # constant residual bias per axis, N(0, this)
  device_motion_noise_dps: float = 0.05      # at 20 Hz
  device_motion_valid_after_s: float = 10.0
  removal_stop_lead_s: float = 25.0          # the car stands this long before a removal begins (a speed TARGET of 0 from 6 s only was not a stop)
  clock_glitches_per_min: float = 1.0        # future / backward timestamps on carState, comma lane, object feeds
  # ---- not defaults: scenario features
  knocks: tuple = ()                         # ((t_s, (droll, dpitch, dyaw) deg), ...) of serial 0: the pod is knocked mid-drive
  knock_pulse_s: float = 0.0                 # 0: a knock is a step with no turn rate.  > 0: the pod turns over this time and its gyro carries the turn
  remounts: tuple = ()                       # ((t_s, yaw_deg), ...): yaw-only re-mounts of pod 0 (its yaw changes, then link-up, no outage)
  removals: tuple = ()                       # (Removal, ...) of pod 0
  creeps: tuple = ()                         # (Creep, ...) of pod 0: smooth shifts of the pod while the car drives on (R4d D0)
  washes: tuple = ()                         # (Wash, ...): car washes (R4d D0)
  people: tuple = ()                         # (People, ...): people getting in at a stop (R4d D0)
  link_outages: tuple = ()                   # ((t_s, duration_s), ...) of pod 0 (a data gap; the mount does not change)
  slams: tuple = ()                          # (t_s, ...) door slams (a shock on both IMUs); give times inside a stop
  hard_brakes: tuple = ()                    # (t_s, ...) braking to a stop at 0.8 g
  kerbs_per_min: float = 0.0                 # kerb strikes / potholes: 1 deg pitch + roll bumps of 0.3 s
  bump_scale: float = 1.0                    # 3.0 = rough road
  stops: tuple = ()                          # ((t_s, duration_s), ...) forced standstills
  shared_sign_error: bool = False            # the comma's x and y axes (V frame) negated for gyro and accelerometer
  pod_sign_error: bool = False               # the pod chain: its IMU frame is a half turn about z from what the library assumes
  declared_role_mode: str = "told"           # "told" | "truth" | "inverted"
  object_rate_hz: float = 1.0                # tracked-object events per camera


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


def _removal_window(r):
  """(t_start, t_end) of the pod's absence / handling"""
  span = r.reseat_s if r.kind == "cable_in" else r.dur_s
  return r.t, r.t + span


def _wash_window(w):
  return w.t, w.t + w.dur_s


def _smoothstep(u):
  u = min(1.0, max(0.0, u))
  return 3 * u * u - 2 * u ** 3


def _dynamic_windows(inj):
  """(t0, t1) of every stretch in which the pod's mounting rotation changes continuously (its gyro then carries the relative rate)"""
  out = [_removal_window(r) for r in inj.removals if r.kind == "cable_in"]
  out += [(c.t, c.t + c.dur_s) for c in inj.creeps]
  out += [_wash_window(w) for w in inj.washes]
  if inj.knock_pulse_s > 0:
    out += [(tk, tk + inj.knock_pulse_s) for tk, _ in inj.knocks]
  return out


def _stand_window(r, lead):
  """(t_start, t_end) of the car's standstill around a removal"""
  a0, a1 = _removal_window(r)
  return max(0.0, a0 - lead), a1 + r.stand_after_s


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
    base = _BASE.get(prof, prof)
    self.base = base
    hw = base == "motorway"
    self.marked = prof not in ("unmarked", "town_nolines") if scn.marked is None else scn.marked
    # ---------------- longitudinal
    target = np.zeros(n)
    amax_up, amax_dn = 2.2, 3.0
    reverse_s = 8.0 if base == "reverse_first" else 0.0
    i = int(reverse_s * BASE_HZ)
    if base in ("straight", "unmarked"):                     # a drive starts at rest: the pull-away that decides the side comes after it
      i = max(i, int(rng.uniform(5.0, 9.0) * BASE_HZ))
    speeds ={"town": (8, 14), "motorway": (27, 30), "straight": (15, 25), "unmarked": (15, 25), "stopgo": (3, 8), "reverse_first": (12, 20)}[base]
    if prof == "slowlane":
      speeds = (20, 24)
    if prof == "rough":
      speeds = (12, 22)
    cur = 0.0 if base in ("town", "stopgo", "reverse_first", "straight", "unmarked") else float(np.mean(speeds)) + 1.0
    while i < n:
      if base in ("town", "stopgo"):
        stop = int(rng.uniform(3, 7) * BASE_HZ)
        target[i:i + stop] = 0.0
        i += stop
        go = int(rng.uniform(12, 25) * BASE_HZ) if base == "town" else int(rng.uniform(5, 10) * BASE_HZ)
        target[i:i + go] = rng.uniform(*speeds)
        i += go
      elif hw:
        seg = int(rng.uniform(60, 120) * BASE_HZ)
        cur = float(np.clip(cur + rng.normal(0, 1.0), *speeds))
        target[i:i + seg] = cur
        i += seg
      else:
        seg = int(rng.uniform(25, 50) * BASE_HZ)
        stop = base in ("straight", "unmarked", "reverse_first") and rng.random() < 0.3
        target[i:i + seg] = 0.0 if stop else rng.uniform(*speeds)
        i += seg
    if hw:
      amax_up, amax_dn = 0.5, 0.8
    a_dn = np.full(n, amax_dn)
    for (ts, dur) in inj.stops:
      target[int(ts * BASE_HZ):int((ts + dur) * BASE_HZ)] = 0.0
    for r in inj.removals:                                   # the car stands still around a removal
      b0, b1 = _stand_window(r, inj.removal_stop_lead_s)
      target[int(b0 * BASE_HZ):int(b1 * BASE_HZ)] = 0.0
    for w in inj.washes:                                     # the car stands, or creeps on the conveyor, in the wash
      target[int(max(0.0, w.t - w.lead_s) * BASE_HZ):int((w.t + w.dur_s + 6.0) * BASE_HZ)] = 0.0
      target[int(w.t * BASE_HZ):int((w.t + w.dur_s) * BASE_HZ)] = w.creep_mps
    for pp in inj.people:                                    # the stop the people get in at
      target[int(pp.t * BASE_HZ):int((pp.t + pp.stop_s) * BASE_HZ)] = 0.0
    for tb in inj.hard_brakes:                               # braking at 0.8 g to a stop, held 5 s
      ib = int(tb * BASE_HZ)
      target[ib:ib + int(14 * BASE_HZ)] = 0.0
      a_dn[ib:ib + int(14 * BASE_HZ)] = 7.8
    v = np.empty(n)
    v[0] = cur if hw else 0.0
    for k in range(1, n):
      v[k] = v[k - 1] + float(np.clip((target[k] - v[k - 1]) * (8.0 if a_dn[k] > 5 else 0.8), -a_dn[k], amax_up)) * dt
    v = _smooth(v, int(0.8 * BASE_HZ) if inj.hard_brakes == () else int(0.25 * BASE_HZ))      # R4c-patch H1: was 5 samples (24 ms): pitch jumped 3.9 deg at every stop
    nrev = int(reverse_s * BASE_HZ)
    if nrev:                                     # reversing out: backwards with a start and a stop, a pause, then the profile
      t_r = self.t[:nrev]
      v[:nrev] = -2.2 * np.sin(np.pi * t_r / reverse_s) ** 2
    self.v = v
    for r in inj.removals:                                   # the car really stands around a handling: the world refuses a rolling car
      a0, a1 = _removal_window(r)
      end = a1 if r.kind == "cable_in" else a0 + 1.0
      k0, k1 = int(max(0.0, a0 - 3.0) * BASE_HZ), min(n, int(end * BASE_HZ))
      if k1 > k0 and float(np.max(np.abs(v[k0:k1]))) > 0.05:
        raise ValueError(f"the car moves ({float(np.max(np.abs(v[k0:k1]))):.2f} m/s) around the removal at {r.t} s: raise Inject.removal_stop_lead_s")
    self.a = np.gradient(v, dt)
    # ---------------- road yaw rate
    om = np.zeros(n)
    kap = np.zeros(n)
    i = 0
    while i < n:
      L = int(rng.uniform(3, 8) * BASE_HZ)
      gap = int(rng.uniform(10, 40) * BASE_HZ)
      if not hw:
        L = int(rng.uniform(4, 8) * BASE_HZ)
        turn = rng.choice([-1, 1]) * (math.pi / 2 if rng.random() < 0.7 else math.pi / 4)      # corners: mostly right angles
        w = 2 * turn / (L / BASE_HZ) if (base == "town" or rng.random() < 0.35) else 0.0       # sin^2 window: angle = peak * duration / 2
        om[i:i + L] = (w * np.sin(np.linspace(0, np.pi, L)) ** 2)[:n - i]
      else:
        c = rng.normal(0, 0.0007)
        L = int(rng.uniform(15, 40) * BASE_HZ)
        kap[i:i + L] = (c * np.sin(np.linspace(0, np.pi, L)) ** 2)[:n - i]
      i += L + gap
    om += self.v * kap
    om *= np.clip(np.abs(self.v) / 1.0, 0.0, 1.0)            # a car cannot yaw while standing (the corners above ran at 0 m/s too)
    # the car does not turn while standing still around a removal (the corners above were drawn first: keep the random stream identical)
    for (ts, dur) in inj.stops:
      om[int(ts * BASE_HZ):int((ts + dur) * BASE_HZ)] = 0.0
    for r in inj.removals:
      b0, b1 = _stand_window(r, inj.removal_stop_lead_s)
      om[int(b0 * BASE_HZ):int(b1 * BASE_HZ)] = 0.0
    for w in inj.washes:                                     # no yaw in the wash (the conveyor is straight)
      om[int(max(0.0, w.t - w.lead_s) * BASE_HZ):int((w.t + w.dur_s + 6.0) * BASE_HZ)] = 0.0
    for pp in inj.people:
      om[int(pp.t * BASE_HZ):int((pp.t + pp.stop_s) * BASE_HZ)] = 0.0
    # ---------------- lateral: lane index, lane changes, wander
    wander = _noise(rng, n, BASE_HZ, 0.04, 0.14) * (0.12 if not hw else 0.18)     # heading in lane about 0.15 deg rms at 25 m/s
    lane_change = np.zeros(n)
    self._lc = []
    if base in ("motorway", "straight", "unmarked", "town"):
      i = int(rng.uniform(15, 30) * BASE_HZ)
      dirn = 1
      while i < n - 6 * BASE_HZ:
        if v[i] > 8:
          m = int(4 * BASE_HZ)
          shape = 0.5 - 0.5 * np.cos(np.linspace(0, np.pi, m))
          lane_change[i:i + m] += shape * LANE_WIDTH * dirn
          lane_change[i + m:] += LANE_WIDTH * dirn
          dirn = -dirn
          self._lc.append((i * dt, (i + m) * dt))
        i += int(rng.uniform(35, 60) * BASE_HZ)
    y_abs = wander + lane_change
    chi = np.gradient(y_abs, dt) / np.maximum(np.abs(v), 3.0) * np.clip(np.abs(v) - 1.0, 0.0, 1.0)      # [4.4] H3: the heading in lane fades between 2 and 1 m/s (it stepped at 1.0 m/s)
    self.chi = np.clip(chi, -0.1, 0.1)
    self.y_abs = y_abs
    om += np.gradient(self.chi, dt)
    self.om = om
    self.kap = kap
    self.lane_c = np.round(y_abs / LANE_WIDTH) * LANE_WIDTH
    self.lc_spans = self._lc
    # ---------------- body attitude: suspension, bumps, grade, cross slope
    a_lat = v * om
    t_road = np.cumsum(np.minimum(1.0, np.abs(v) / 3.0)) * dt          # R4c-patch H2: the road does not change under a standing car
    grade = _smooth(0.5 * (inj.grade_pct / 100) * np.sin(2 * np.pi * t_road / rng.uniform(60, 200) + rng.uniform(0, 6)) +
                    0.5 * (inj.grade_pct / 100) * np.sin(2 * np.pi * t_road / rng.uniform(300, 900) + rng.uniform(0, 6)), 5)
    cross = (inj.crown_deg * DEG) * (1.0 + 0.3 * np.sin(2 * np.pi * t_road / rng.uniform(100, 400) + rng.uniform(0, 6)))
    sign = np.ones(n)                                                       # the slope is reversed for 20 % of the time, in 20-60 s stretches
    i = 0
    while i < n:
      L = int(rng.uniform(20, 60) * BASE_HZ)
      if rng.random() < inj.cross_reverse_share:
        sign[i:i + L] = -1.0
      i += L
    cross = cross * _smooth(sign, int(2 * BASE_HZ))[np.minimum((t_road * BASE_HZ).astype(int), n - 1)]      # R4c-patch H2
    self.cross = cross
    bump_amp = (1.5 if base in ("town", "stopgo") else 0.8) * DEG * inj.bump_scale      # rate rms, rad/s
    bump_rate = 1.5
    phi_b = _noise(rng, n, BASE_HZ, 0.5, 3.0) * bump_amp / (2 * np.pi * bump_rate)
    th_b = _noise(rng, n, BASE_HZ, 0.5, 3.0) * bump_amp / (2 * np.pi * bump_rate)
    moving = np.minimum(1.0, np.abs(v) / 3.0)                 # a standing car does not bounce (the stream above is kept identical)
    phi_b, th_b = phi_b * moving, th_b * moving
    # kerb strikes / potholes (1 deg pitch + roll over 0.3 s), only while moving
    if inj.kerbs_per_min > 0:
      kr = np.random.default_rng(scn.seed + 9)
      for tk in np.sort(kr.uniform(0, scn.duration_s - 1, int(inj.kerbs_per_min * scn.duration_s / 60))):
        k0 = int(tk * BASE_HZ)
        if abs(v[k0]) > 2.0:
          m = int(0.3 * BASE_HZ)
          bump = np.sin(np.linspace(0, np.pi, m)) ** 2
          sg = kr.choice([-1, 1], 2)
          th_b[k0:k0 + m] += sg[0] * 1.0 * DEG * bump[:len(th_b[k0:k0 + m])]
          phi_b[k0:k0 + m] += sg[1] * 1.0 * DEG * bump[:len(phi_b[k0:k0 + m])]
    if inj.washes or inj.people:                              # R4d D0: own random streams; nothing is drawn when the features are off
      th_b, phi_b = th_b.copy(), phi_b.copy()
      for j, w in enumerate(inj.washes):
        k0, k1 = int(w.t * BASE_HZ), min(n, int((w.t + w.dur_s) * BASE_HZ))
        wr = np.random.default_rng(scn.seed + 1717 + j)
        env = np.sin(np.linspace(0, np.pi, k1 - k0)) ** 0.5
        th_b[k0:k1] += _noise(wr, k1 - k0, BASE_HZ, 0.3, 1.5) * w.rock_deg * DEG * env
        phi_b[k0:k1] += _noise(wr, k1 - k0, BASE_HZ, 0.3, 1.5) * w.rock_deg * DEG * env
      for j, pp in enumerate(inj.people):
        pr = np.random.default_rng(scn.seed + 1919 + j)
        for q in range(pp.n):
          tq = pp.t + pp.first_s + q * pp.gap_s
          sr, sp_ = float(pr.choice([-1.0, 1.0])), float(pr.choice([-1.0, 1.0]))
          for amp, arr in ((pp.roll_deg * sr, phi_b), (pp.pitch_deg * sp_, th_b)):
            dur = max(1.5 * abs(amp) / pp.rate_dps, 2.0 / BASE_HZ)      # the peak rate of a smoothstep is 1.5 amp / dur
            k0 = int(tq * BASE_HZ)
            if k0 < n:
              u = np.clip((np.arange(n - k0) / BASE_HZ) / dur, 0.0, 1.0)
              arr[k0:] += amp * DEG * (3 * u * u - 2 * u ** 3)
    self.theta_susp = -0.5 * DEG * self.a + th_b           # pitch down positive (about +y), relative to the road
    self.phi_susp = 0.5 * DEG * a_lat + phi_b              # roll positive = right side down
    theta = self.theta_susp - grade                         # nose up on a climb: grade > 0
    phi = self.phi_susp + cross
    az = _noise(rng, n, BASE_HZ, 0.5, 6.0) * 0.3 * inj.bump_scale
    # body angular rates (V axes) and specific force at the reference point
    self.w = np.stack([np.gradient(phi, dt), np.gradient(theta, dt), om], 1)
    self.wd = np.gradient(self.w, dt, axis=0)
    gb = G * np.stack([-np.sin(theta), np.cos(theta) * np.sin(phi), np.cos(theta) * np.cos(phi)], 1)
    self.f0 = gb + np.stack([self.a, a_lat, az], 1)
    self.r0 = np.array([1.0, 0.0, 0.5])
    # door slams at standstill: a damped shock on the whole body (0.3 deg of jolt at the peak, 3 m/s^2)
    for ts in inj.slams:
      k0 = int(ts * BASE_HZ)
      m = int(0.4 * BASE_HZ)
      tt = np.arange(m) * dt
      ring = np.exp(-tt / 0.06) * np.sin(2 * np.pi * 12.0 * tt)
      sl = slice(k0, k0 + m)
      mm = len(self.f0[sl])
      self.f0[sl, 1] += 3.0 * ring[:mm]
      self.f0[sl, 2] += 2.0 * ring[:mm]
      self.w[sl, 0] += 0.3 * DEG * 2 * np.pi * 12.0 * ring[:mm] * 0.3
      self.wd[sl, 0] += 0.0
    # ---------------- drawn per run (a separate stream: the rest of the world is unchanged): position errors and the comma's roll
    drng = np.random.default_rng(scn.seed + 909)
    d_h, d_x, d_y, d_roll = drng.normal(0, 0.10), drng.normal(0, 0.30), drng.normal(0, 0.06), drng.normal(0, 1.0)
    self.pos_err = (d_x if inj.pos_x_err is None else inj.pos_x_err, d_y if inj.pos_y_err is None else inj.pos_y_err,
                    d_h if inj.pos_height_err is None else inj.pos_height_err)
    self.comma_roll_true = d_roll if inj.comma_roll_deg is None else inj.comma_roll_deg
    # ---------------- comma
    self.comma_pos = np.array([1.8, 0.05, 1.25])
    roll_c = self.comma_roll_true * DEG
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

  def true_lens(self, spec, phys):
    """the real lens of the camera wired as `phys`"""
    if spec.lenses is None:
      return self.lens
    lens = spec.lenses[phys]
    return mismatched(lens) if self.scn.inject.lens_mismatch else dict(lens)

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

  def device_motion_stream(self):
    """-> (t, w_device (n, 3), valid) at 20 Hz: the comma's `deviceMotion.angularVelocityDevice`: the body rate in the device frame, a
    constant residual bias N(0, 0.02 deg/s) per axis and 0.05 deg/s of noise; valid from 10 s after the start, never when device_motion is off"""
    inj = self.scn.inject
    rng = np.random.default_rng(self.scn.seed + 1010)
    idx = np.arange(0, self.n, BASE_HZ // 20)
    k = np.diag([1.0, -1.0, -1.0])
    if inj.shared_sign_error:
      k = k @ np.diag([-1.0, -1.0, 1.0])
    d_from_v = _zyx(*self.comma_rpy) @ k
    bias = rng.normal(0, inj.device_motion_bias_dps * DEG, 3)
    w = (self.w[idx] @ d_from_v.T) + bias + rng.normal(0, inj.device_motion_noise_dps * DEG, (len(idx), 3))
    valid = (self.t[idx] >= inj.device_motion_valid_after_s) & bool(inj.device_motion)
    return self.t[idx], w, valid

  # ------------------------------------------------------------------ pods
  def _mount_dev(self, spec, t):
    dev = np.array(spec.dev_deg, float)
    if spec is not self.scn.pods[0]:
      return dev, None
    inj = self.scn.inject
    for (tk, d) in inj.knocks:
      if t >= tk:
        dev = dev + np.array(d, float) * (_smoothstep((t - tk) / inj.knock_pulse_s) if inj.knock_pulse_s > 0 else 1.0)
    for (tr, yaw) in inj.remounts:
      if t >= tr:
        dev = dev + np.array([0.0, 0.0, yaw])
    handling = None
    for c in inj.creeps:
      dev = dev + np.array(c.dev_deg, float) * _smoothstep((t - c.t) / c.dur_s)
    for j, w in enumerate(inj.washes):
      dev = dev + self._wash_dev(j, w, t)
    for r in inj.removals:
      a0, a1 = _removal_window(r)
      d = np.array(r.dev_deg, float)
      if t >= a1:
        dev = dev + d
      elif r.kind == "cable_in" and t >= a0:
        u = (t - a0) / (a1 - a0)
        dev = dev + d * (3 * u * u - 2 * u ** 3)
        handling = (u, r.lift_deg)
    return dev, handling

  def _wash_plan(self, j, w):
    """[(t_k, (roll, pitch, yaw) deg)]: the pod's offset after each push; the last push (3 s before the wash ends) lands on `end_dev_deg`"""
    if not hasattr(self, "_wplans"):
      self._wplans = {}
    if j not in self._wplans:
      pr = np.random.default_rng(self.scn.seed + 1515 + j)
      plan, tk, x = [(w.t, np.zeros(3))], w.t + 1.0, 0.0
      while tk < w.t + w.dur_s - 4.0:
        sg = -math.copysign(1.0, x) if abs(x) > 0.4 * w.push_deg else float(pr.choice([-1.0, 1.0]))     # brushes push back and forth: big jumps
        x = float(np.clip(x + sg * pr.uniform(0.6, 1.0) * w.push_deg, -w.push_deg, w.push_deg))
        plan.append((tk, np.array([0.0, 0.0, x])))
        tk += float(pr.uniform(1.2, 2.0))
      plan.append((w.t + w.dur_s - 3.0, np.array(w.end_dev_deg, float)))
      self._wplans[j] = plan
    return self._wplans[j]

  def _wash_dev(self, j, w, t):
    if t < w.t:
      return np.zeros(3)
    if t >= w.t + w.dur_s:
      return np.array(w.end_dev_deg, float)
    plan = self._wash_plan(j, w)
    k = max(i for i, (tk, _) in enumerate(plan) if tk <= t)
    if k == 0:
      return np.zeros(3)
    prev = plan[k - 1][1]
    return prev + (plan[k][1] - prev) * _smoothstep((t - plan[k][0]) / (0.3 if k < len(plan) - 1 else 3.0))

  def r_vb(self, spec, t, k_idx=0):
    """true pod rotation at time t: nominal side mount, mounting deviation, knocks, re-mounts, removals (the lift of a handled pod included)"""
    nominal = np.eye(3) if spec.side == "left" else _rot([0, 0, 1], math.pi)
    dev, handling = self._mount_dev(spec, t)
    r = _zyx(dev[0] * DEG, dev[1] * DEG, dev[2] * DEG) @ nominal
    if handling is not None:                                 # the pod is lifted and turned by hand: 25 deg out and back
      r = _rot([0.6, 0.5, 0.6], handling[1] * DEG * math.sin(math.pi * handling[0]) ** 2) @ r
    return r

  def pod_position(self, spec):
    inj = self.scn.inject
    s = 1.0 if spec.side == "left" else -1.0
    return np.array([self.scn.wheelbase + self.pos_err[0], s * (0.92 + self.pos_err[1]), 0.90 + self.pos_err[2]])

  def pod_stream(self, spec):
    """-> (t stamped, accel I, gyro I) at 104 Hz with the 5 ms time offset"""
    inj = self.scn.inject
    rng = np.random.default_rng(self.scn.seed + 202 + len(spec.serial) + sum(map(ord, spec.serial)))
    idx = np.arange(1, self.n, 2)
    f = self.lever(self.pod_position(spec))[idx]
    w = self.w[idx]
    times = self.t[idx]
    change = {0.0} | {k[0] for k in inj.knocks} | {r[0] for r in inj.remounts}
    for r in inj.removals:
      change |= set(_removal_window(r))
    for a0, a1 in _dynamic_windows(inj):
      change |= {a0, a1}
    change = sorted(change)
    fb = np.empty_like(f)
    wb = np.empty_like(w)
    for j, t0 in enumerate(change):
      t1 = change[j + 1] if j + 1 < len(change) else math.inf
      m = (times >= t0) & (times < t1)
      r = self.r_vb(spec, t0)
      fb[m] = f[m] @ r
      wb[m] = w[m] @ r
    if spec is self.scn.pods[0]:                              # handled pods: rotation changes continuously
      for a0, a1 in _dynamic_windows(inj):
        for i in np.nonzero((times >= a0) & (times < a1))[0]:
          t_i = times[i]
          r0 = self.r_vb(spec, t_i)
          r1 = self.r_vb(spec, t_i + 0.005)
          omega_v = _log_rot(r1 @ r0.T) / 0.005
          fb[i] = f[i] @ r0
          wb[i] = (w[i] + omega_v) @ r0
    if spec.imu_axes is not None:                             # body vectors (rows) -> chip vectors: chip = axes^T body
      axes = np.array(spec.imu_axes, float).reshape(3, 3)
      fb, wb = fb @ axes, wb @ axes
    if inj.pod_sign_error:                                    # the IMU frame is a half turn about z from `bodyFromImu`
      half = np.diag([-1.0, -1.0, 1.0])
      fb, wb = fb @ half, wb @ half
    acc, gyro = self._sensor(rng, fb, wb, inj.pod_acc_off_mg, inj.pod_vib, inj.pod_gyro_vib_dps)
    return times + inj.time_offset_s, acc, gyro


def _log_rot(r):
  c = max(-1.0, min(1.0, (np.trace(r) - 1) / 2))
  a = math.acos(c)
  if a < 1e-9:
    return np.zeros(3)
  v = np.array([r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1]])
  return v / (2 * math.sin(a)) * a


# ======================================================================================== lane model output
def _sgn(side):
  return (1.0 if side == "left" else -1.0)


def lane_frame(world, spec, phys, k, state):
  """lines of one PHYSICAL camera at base index k: [LaneLine] (sensor pixels of the TRUE lens, with noise and a drifting bias)"""
  scn, inj = world.scn, world.scn.inject
  if not world.marked:
    return []
  rng = state["rng"]
  s = _sgn(spec.side)
  slot = phys ^ spec.flip
  role = role_true(spec.side, slot)                        # forward / rear in the TRUE sense
  lens = world.true_lens(spec, phys)
  t = world.t[k]
  r_vb = world.r_vb(spec, t)
  yaw_c = (45.0 if slot == 0 else 135.0) * DEG
  r_vc = r_vb @ camera_axes(yaw_c, 30 * DEG)
  cam = world.pod_position(spec)
  chi, y = world.chi[k], world.y_abs[k]
  c = world.lane_c[k]
  # ground relative to the car frame: suspension pitch / roll, vertical curvature
  th, ph = world.theta_susp[k], world.phi_susp[k]
  lines = []
  for j, n0 in enumerate([c + s * LANE_WIDTH * (0.5 + i) for i in range(inj.n_lines)]):
    sg = cam[0] + np.linspace(2.0, 45.0, 40) * (1 if role == 0 else -1)
    shift = n0 - y + 0.5 * world.kap[k] * sg ** 2 - state["slope"][role] * sg
    if j == 1:
      shift = shift - s * world.taper[k] * abs(sg)
    lat = shift
    xs = math.cos(-chi) * sg - math.sin(-chi) * lat
    ys = math.sin(-chi) * sg + math.cos(-chi) * lat
    zs = xs * math.tan(th) - ys * math.tan(ph) + 0.5 * world.vcurv[k] * xs ** 2
    if j >= 1:                                                   # crown: the far lane slopes the other way
      zs = zs - np.tan(inj.crown_deg * DEG) * (np.abs(ys) - LANE_WIDTH) * (np.abs(ys) > LANE_WIDTH)
    rel = np.stack([xs, ys, zs], 1) - cam                       # from the camera; the ground is z = 0 of the car frame (under the wheels)
    camp = rel @ r_vc
    u, v, theta = project(lens, camp)
    ok = (camp[:, 2] > 0.05) & (theta < 67 * DEG) & (u >= 0) & (u <= lens["w"] - 1) & (v >= 0) & (v <= lens["h"] - 1)
    if ok.sum() < 6:
      continue
    bias = state["bias"][role][j]
    uv = np.stack([u[ok], v[ok]], 1) + bias + rng.normal(0, inj.lane_noise_px, (int(ok.sum()), 2))
    lines.append(LaneLine(0, 0.9, uv))
  # drift the biases (AR(1), per frame at 20 Hz)
  a = math.exp(-0.05 / inj.lane_bias_tau_s)
  for jj in range(len(state["bias"][role])):
    state["bias"][role][jj] = a * state["bias"][role][jj] + rng.normal(0, inj.lane_bias_px * math.sqrt(1 - a * a), 2)
  return lines


# object traffic: parked / oncoming / overtaking / being overtaken, seen by a physical camera.  `expanding` is what the camera SEES
OBJECT_MIX = {"town": (0.55, 0.25, 0.10, 0.10), "motorway": (0.0, 0.40, 0.35, 0.25), "slowlane": (0.0, 0.25, 0.65, 0.10),
              "straight": (0.30, 0.40, 0.15, 0.15), "stopgo": (0.60, 0.10, 0.10, 0.20)}     # parked, oncoming, overtaking us, we overtake


def object_event(rng, base, true_role):
  mix = OBJECT_MIX.get(base, OBJECT_MIX["town"])
  cat = rng.choice(4, p=np.array(mix) / sum(mix))
  fwd = true_role == 0
  # parked / oncoming approach the forward camera and recede in the rear one; an overtaker expands in the REAR camera (before it
  # passes) and contracts in the forward one; a car we overtake expands in the forward camera
  expanding = {0: fwd, 1: fwd, 2: not fwd, 3: fwd}[int(cat)]
  return bool(expanding) if rng.random() > 0.05 else (not expanding)


# ======================================================================================== driving the library
@dataclass
class Result:
  steps: list = field(default_factory=list)          # [(t, {serial: Pod})] at 4 Hz
  world: World = None
  specs: tuple = ()
  removal_log: list = field(default_factory=list)    # [(kind, t_down, t_up)]


# Lane lines are stamped with the time their PICTURE was taken and ARRIVE later, as on a car: the comma publishes its lines some tens of
# ms after its picture, a pod's lines reach the comma about 65 ms after its picture, both with jitter.  So the newest comma line at hand
# when a pod's picture arrives has always been published AFTER that picture was taken.
COMMA_DELAY_S, POD_DELAY_S, DELAY_JITTER_S = 0.055, 0.065, 0.004


def pod_phase(seed, index):
  """a pod's cameras run on their own clock: its pictures are this many physics steps after the comma's (less than one comma period)"""
  return int(np.random.default_rng([seed, 910, index]).integers(0, BASE_HZ // 20))


def _events(world, specs, lanes=True):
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
  dt_, dw_, dv_ = world.device_motion_stream()
  for i in range(len(dt_)):
    ev.append((float(dt_[i]) + 0.0005, 0, "comma_rate", i))
  fr = np.arange(0, world.n, BASE_HZ // 20)
  delay = np.random.default_rng(world.scn.seed + 909)
  def late(mean):
    return mean + float(delay.uniform(-DELAY_JITTER_S, DELAY_JITTER_S))
  for j, k in enumerate(fr):
    ev.append((world.t[k], 0, "car", k))
    ev.append((world.t[k] + 0.001 + late(COMMA_DELAY_S), 0, "comma_lane", k))
    if lanes:
      for i, sp in enumerate(specs):
        kp = k + pod_phase(world.scn.seed, i)
        for phys in (0, 1):
          if kp < world.n:
            ev.append((world.t[kp] + 0.002 + late(POD_DELAY_S), 3, ("lane", sp.serial, phys), kp))
  orng = np.random.default_rng(world.scn.seed + 606)
  if inj.object_rate_hz > 0:
    for sp in specs:
      for phys in (0, 1):
        n_obj = int(world.scn.duration_s * inj.object_rate_hz)
        for tt in np.sort(orng.uniform(0, world.scn.duration_s, n_obj)):
          ev.append((float(tt) + 0.0025, 3, ("object", sp.serial, phys), int(tt * BASE_HZ)))
  grng = np.random.default_rng(world.scn.seed + 707)
  for tt in np.sort(grng.uniform(0, world.scn.duration_s, int(inj.clock_glitches_per_min * world.scn.duration_s / 60))):
    ev.append((float(tt) + 0.0035, 0, "glitch", int(grng.integers(3))))
  for j in range(int(world.scn.duration_s * 4)):
    ev.append((j * 0.25 + 0.003, 0, "calib", None))
    ev.append((j * 0.25 + 0.2, 4, "step", None))
  for tr, _ in inj.remounts:
    ev.append((tr + 0.01, 0, "link_up", None))
  for r in inj.removals:
    a0, a1 = _removal_window(r)
    if r.kind != "cable_in":
      ev.append((a0, 0, "link_down", ("removal", r.kind)))
      ev.append((a1 + 0.01, 0, "link_up", None))
  for (to, dur) in inj.link_outages:
    ev.append((to, 0, "link_down", ("outage", "outage")))
    ev.append((to + dur, 0, "link_up", None))
  ev.sort(key=lambda e: (e[0], e[1]))
  return ev, (t, a, g), pod_streams


def _api(cal):
  """the facade's signatures: the simulator runs against the review's library (feed_pod_lanes(t, role, physical, lines)) and against
  revision 4 (feed_pod_lanes(t, physical, lines, declared_role=None)) alike"""
  p = inspect.signature(cal.feed_pod_lanes).parameters
  new = "declared_role" in p
  return dict(new=new, disconnect_t=len(inspect.signature(cal.disconnect).parameters) > 0,
              applied=hasattr(cal, "set_applied_side"), objects=hasattr(cal, "feed_object"))


def drive(scn, calibrators, step_hook=None, peers=True, limit_s=None, lanes=True):
  """Feed one drive to the calibrators ({serial: PodCalibrator}).  -> Result with the 4 Hz outputs.  step_hook(t, outputs) may inspect.
  lanes=False: IMU, link and car signals only (the 50-hour run)."""
  world = World(scn)
  specs = scn.pods
  inj = scn.inject
  ev, (ct, ca, cg), pods = _events(world, specs, lanes)
  dm_t, dm_w, dm_valid = world.device_motion_stream()
  rng = np.random.default_rng(scn.seed + 303)
  states = {sp.serial: dict(rng=np.random.default_rng(scn.seed + 404 + i),
                            bias={0: [np.zeros(2) for _ in range(inj.n_lines)], 1: [np.zeros(2) for _ in range(inj.n_lines)]},
                            slope={0: rng.normal(0, scn.inject.lane_slope_bias), 1: rng.normal(0, scn.inject.lane_slope_bias)})
            for i, sp in enumerate(specs)}
  by_serial = {sp.serial: sp for sp in specs}
  res = Result(world=world, specs=specs)
  cal_noise = np.random.default_rng(scn.seed + 505)
  api = {s: _api(c) for s, c in calibrators.items()}
  pub = {sp.serial: [(-1e9, None)] for sp in specs}            # published side history of each pod: what the pod will be told
  linked = {sp.serial: True for sp in specs}
  last_down = {}
  orng = np.random.default_rng(scn.seed + 808)

  def told_side(serial, t):
    side = None
    for (ts, s) in reversed(pub[serial]):
      if ts <= t - TOLD_DELAY_S:
        side = s
        break
    return side

  def declared_role(sp, phys, told):
    mode = inj.declared_role_mode
    if mode == "truth":
      return role_true(sp.side, phys ^ sp.flip)
    if told is None:
      return None
    return role_true(told, phys ^ sp.flip) if mode == "told" else 1 - role_true(told, phys ^ sp.flip)

  for t, _, kind, payload in ev:
    if limit_s is not None and t > limit_s:
      break
    if kind == "comma_imu":
      for c in calibrators.values():
        c.feed_comma_imu(t, ca[payload], cg[payload])
    elif kind == "comma_rate":
      for c in calibrators.values():
        if hasattr(c, "feed_comma_rate"):
          c.feed_comma_rate(t, dm_w[payload], bool(dm_valid[payload]))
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
        c.feed_comma_lanes(world.t[k] + 0.001, lc + LANE_WIDTH / 2 - y + noise[0], p, lc - LANE_WIDTH / 2 - y + noise[1], p,
                           float(world.chi[k] + cal_noise.normal(0, 0.1 * DEG)))
    elif kind == "glitch":                                       # a stamp 10 s ahead / 30 s behind on one feed: the library must ignore it
      for c in calibrators.values():
        if payload == 0:
          c.feed_car(t + 10.0, 15.0, False, True, 0.0, False)
        elif payload == 1:
          c.feed_comma_lanes(t + 3.0, 1.8, 0.9, -1.8, 0.9, 0.0)
        elif payload == 2:
          c.feed_car(t - 30.0, 0.0, True, True, 0.0, False)
    elif kind == "calib":
      for c in calibrators.values():
        c.feed_comma_calibration(tuple(world.comma_cal), True)
    elif kind == "link_down":
      s0 = specs[0].serial
      linked[s0] = False
      last_down[s0] = t
      cal0 = calibrators[s0]
      cal0.disconnect(t) if api[s0]["disconnect_t"] else cal0.disconnect()
    elif kind == "link_up":
      s0 = specs[0].serial
      linked[s0] = True
      if last_down.get(s0) is not None:
        res.removal_log.append((last_down[s0], t))
      calibrators[s0].connect(t)
    elif kind == "step":
      out = {s: c.step(t) for s, c in calibrators.items()}
      if peers and len(out) == 2:
        (sa, a_), (sb, b_) = out.items()
        calibrators[sa].set_peer(b_.side if b_.side != "unknown" else None, calibrators[sb].tilt_change_deg)
        calibrators[sb].set_peer(a_.side if a_.side != "unknown" else None, calibrators[sa].tilt_change_deg)
      for s, p in out.items():
        pub[s].append((t, p.side if p.side in ("left", "right") else None))
        del pub[s][:-6]
        if api[s]["applied"]:
          calibrators[s].set_applied_side(t, told_side(s, t))
      res.steps.append((t, out))
      if step_hook:
        step_hook(t, out)
    elif kind[0] == "pod_imu":
      if linked[kind[1]]:
        pa, pg = pods[kind[1]]
        calibrators[kind[1]].feed_pod_imu(t, pa[payload], pg[payload])
    elif kind[0] == "lane":
      sp = by_serial[kind[1]]
      told = told_side(kind[1], t)
      if not linked[kind[1]] or told is None and inj.declared_role_mode != "truth":
        continue                                               # no side told: the pod runs no lane model
      lines = lane_frame(world, sp, kind[2], payload, states[kind[1]])
      dr = declared_role(sp, kind[2], told)
      cal = calibrators[kind[1]]
      taken = world.t[payload] + 0.002                           # the picture's time, not the arrival
      if api[kind[1]]["new"]:
        cal.feed_pod_lanes(taken, kind[2], lines, dr)
      elif dr is not None:
        cal.feed_pod_lanes(taken, dr, kind[2], lines)
    elif kind[0] == "object":
      sp = by_serial[kind[1]]
      told = told_side(kind[1], t)
      if not linked[kind[1]] or told is None or abs(world.v[payload]) < 3.0:
        continue
      expanding = object_event(orng, world.base, role_true(sp.side, kind[2] ^ sp.flip))
      cal = calibrators[kind[1]]
      if api[kind[1]]["new"]:
        cal.feed_object(t, kind[2], expanding)
      elif api[kind[1]]["objects"] and declared_role(sp, kind[2], told) is not None:
        cal.feed_object(t, declared_role(sp, kind[2], told), expanding)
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
  """(fore-aft, sideways) error in metres at a ground point d m ahead (role 0) / behind (role 1) of the pod and `lateral` m outside the
  pod: the point is projected with the TRUTH (true rotation, true lens, true position) and ray-cast with the ESTIMATE (estimated
  rotation, FACTORY lens, the position in use), then intersected with the ground plane under the position in use.  `role` is the role
  in the TRUE sense; the camera is the one of the TRUE side that looks that way."""
  s = _sgn(spec.side)
  slot = role_true(spec.side, role)                        # the map is its own inverse
  phys = slot ^ spec.flip
  axes = camera_axes((45.0 if slot == 0 else 135.0) * DEG, 30 * DEG)
  cam = world.pod_position(spec)
  pt = np.array([cam[0] + (1.0 if role == 0 else -1.0) * d, cam[1] + s * lateral, 0.0])
  u, v, _ = project(world.true_lens(spec, phys), ((pt - cam) @ (r_vb_true @ axes))[None])
  stated = FACTORY_LENS if spec.lenses is None else spec.lenses[phys]
  ray = r_vb_est @ axes @ unproject(stated, float(u[0]), float(v[0]))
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


def true_roles_of_cameras(spec, pod):
  """[(published camera, role in the TRUE sense)]: the library's cameras are listed by its role; the truth is by the physical index"""
  return [(c, role_true(spec.side, c.physical ^ spec.flip)) for c in pod.cameras]


def steady_moments(scn, start=200.0, end=None, min_v=8.0, before_s=3.0, after_s=8.0, dv=0.2, max_yaw_rate=0.01):
  """times in a drive at which the car has been steady (speed within dv, no turning) for before_s before and after_s after: where a
  tilt change of the pod can be measured by A3 (design 7.3: steady driving or at rest).  -> [t, ...] spaced apart"""
  w = World(scn)
  end = scn.duration_s - after_s - 1.0 if end is None else end
  out, last = [], -1e9
  step = int(0.5 * BASE_HZ)
  for i in range(int(start * BASE_HZ), int(end * BASE_HZ), step):
    a, b = i - int(before_s * BASE_HZ), i + int(after_s * BASE_HZ)
    seg = w.v[a:b]
    if seg.min() >= min_v and np.ptp(seg) <= dv and np.abs(w.w[a:b, 2]).max() <= max_yaw_rate and w.t[i] - last >= after_s + before_s:
      out.append(float(w.t[i]))
      last = w.t[i]
  return out


def trace(res, serial, stride=4):
  """[(t, pod, attitude error deg (3), [(fore-aft, sideways) true error at each camera's published range])] every `stride` steps (4 Hz)"""
  sp = next(s for s in res.specs if s.serial == serial)
  rows = []
  for t, out in res.steps[::stride]:
    p = out[serial]
    r_true = res.world.r_vb(sp, t)
    err = attitude_error_deg(p.rpy, r_true)
    at = [position_error(res.world, sp, rt, r_true, _zyx(*p.rpy), p.position, c.trustedRangeM) if c.trustedRangeM > 0 else (0.0, 0.0)
          for c, rt in true_roles_of_cameras(sp, p)]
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
  for cam, rt in true_roles_of_cameras(sp, p):
    rr = cam.trustedRangeM
    if rr > 0:
      rng_true.append(position_error(res.world, sp, rt, r_true, _zyx(*p.rpy), p.position, rr))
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
