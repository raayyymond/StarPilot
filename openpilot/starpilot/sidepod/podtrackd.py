"""podtrackd: feeds the side-pod measurements through the tracker core and publishes `podTracks` (design 7.4).

Data path
  podDetections / podLanes (drained, never latest-only) -> per-frame join (pod, cam, frameId) -> refusal rules -> pending frames
  by window of measurement time (`midExposureNs`) -> cycles -> core worker thread -> last output;
  the 20 Hz publisher (main thread) turns the last output plus the per-side health into `podTracks`.

Cycle window and late frames (docs POD_TRACKER_TIMING.md A.3)
  window(m) = m // CYCLE; end(w) = (w + 1) * CYCLE; close(w) = end(w) + D, all on the comma boot clock, D = the fixed latency budget
  (LATENCY_BUDGET_S, env PODTRACKD_LATENCY_BUDGET_MS read once at start, clamped to 60..250 ms; published as health.reorderDelayMs).
  Every window is closed at close(w) and stepped, with or without frames: no watermark, no per-stream estimate, nobody waits for a
  slow camera.  A frame part that arrives after its window closed is refused and counted (`refusedLate`, detection parts also per
  camera, `refusedLateByCamera`; `lateCameraMask` flags a camera with >= 10 % of its frames of the last 2 s refused late).  The grid
  starts with the first accepted frame and restarts when nothing is calibrated and nothing is pending.
  Publisher: phase-locked to the grid, instants k * PUBLISH_PERIOD + (D + PROC_BUDGET) % PUBLISH_PERIOD, so a window's state is
  first published a fixed D + PROC_BUDGET (120 ms at D = 100 ms) after its end.

Cycle definition (PROVISIONAL, a tracker-design decision for the owner)
  The research stepped the tracker once per synchronised PandaSet frame: 10 Hz, five cameras, `end_frame(0.1)` once per step.
  Here one cycle = one CYCLE_S (0.100 s) window on the measurement-time grid; every camera frame whose mid-exposure falls in the
  window (about 8: two pods x two cameras x two frames, unsynchronised) goes into ONE `PodTracker.step`, which predicts and
  updates per frame in time order (as the research did inside a frame) and runs `end_frame` once.  This keeps the units the
  parameters were tuned in (N_CONFIRM = 3 cycles = 0.3 s, TENT_MAX_MISS, the 0.1 s existence step, the lane-state confirm of 3
  cycles) but strains: (a) a camera contributes two frames per cycle where the research gave one, so a track can collect two
  updates from one camera inside a cycle (counted as one hit); (b) the state is published CYCLE_S + D + PROC_BUDGET_S after
  the start of its window (120 ms after its end at D = 100 ms); (c) the
  research had five cameras with overlapping views, here four.  CYCLE_S = 0.050 would halve the latency but halve the
  confirmation time (150 ms) and the tentative-miss budget; not chosen because it retunes in effect.
Time base: ONE clock inside podtrackd, the comma boot clock (CLOCK_BOOTTIME): pod measurement times (`midExposureNs`), the arrival
  times given to the handlers, every EgoSample, the model age and the core's `t`.  Inputs stamped on another clock are converted
  exactly once, at arrival, by `_boot()`: cereal Python publishers (carState, modelV2, sensord's gyroscope) stamp `logMonoTime`
  with time.monotonic() (CLOCK_MONOTONIC), so boot = mono + offset with offset = (boot - mono) sampled in-process in the main loop
  (`refresh_clock_offset`, every pass).  For ego samples the time of the measurement counts, not the arrival: the gyroscope uses the
  sensor event's own `timestamp` (sensord stamps it from the IMU interrupt, converted to CLOCK_MONOTONIC) when it is plausible
  (not older than 0.5 s and not later than 20 ms after the message), else `logMonoTime`; carState has no sensor time, so its
  `logMonoTime` (stamped when card published it).  A sample whose converted time is more than STALE_NS old or FUTURE_NS ahead of the
  arrival is refused and counted (`egoRefused`): a wrong offset then makes the ego input unavailable (`ego`), never silently late.
Overload: cycles wait in a queue of at most MAX_BACKLOG; when the core is behind the OLDEST waiting cycles are dropped whole and
  counted (`droppedCycles`, their frames in `droppedFrames`).  The publisher keeps its 20 Hz.
validTimeNs = the time the published tracks, lane boundaries and zone states are predicted to = the end of the last stepped
  window (it advances by one window per cycle also when no frame came).  Evidence freshness is health.leftAgeMs / rightAgeMs.
Freshness (TIMING A.5), two separate rules: a side is `stale` when one of its calibrated cameras has no frame within STALE_GAP_NS of
  MEASUREMENT time before validTimeNs (deterministic, independent of D and of scheduling), or when the daemon itself is behind
  (now - validTimeNs > VALID_AGE_MAX = CYCLE + D + 2 * PUBLISH_PERIOD, wall clock), or before the first output.
Delay compensation (2.8, constructor option `compensate`, on in main() unless env PODTRACKD_COMP=0): the core is given the reference time of each
  cycle = the newest arrival stamp of its frames + T_PROC (10 ms; an empty cycle repeats the last lead; never before the previous reference) and
  publishes tracks and zone verdicts predicted to it.  Then validTimeNs = that reference time, measTimeNs = the end of the stepped window (the
  freshness rules above stay in MEASUREMENT time: valid_ns), each track's `comp` = what the prediction added, each zone's verdictTimeNs = validTimeNs
  (0 while unknown).  Off: validTimeNs = valid_ns, measTimeNs 0, no comp, as before.  For the upstream fusion (10a): fuse a pod track as the
  state at validTimeNs; if the fuser keeps its own motion model, take x - comp (the filter's position at measTimeNs) and let it predict.  A fuser
  that ignores the new fields reads a state that is correct at validTimeNs, which is what it already assumed validTimeNs to mean.
  health: photonToRxMsP50 / P99 per camera (mid-exposure -> arrival here) with latencyOverMask above the 100 ms budget, procRxMsP99 (arrival of the
  newest frame, or the window close if later, -> output ready) against T_PROC with procOver, compClamped.
"""
# ruff: noqa: C408
from collections import deque
import dataclasses
from dataclasses import dataclass, field
from bisect import bisect_right
import gc
import math
import os
import signal
import threading
import time

import numpy as np

from openpilot.common.transformations.orientation import rot_from_euler
from openpilot.starpilot.sidepod import calibration as calibration_module
from openpilot.starpilot.sidepod import calsnap
from openpilot.starpilot.sidepod import ownmask, sight
from openpilot.starpilot.sidepod import preferences as preferences_module
from openpilot.starpilot.sidepod.podcal import car as car_mod
from openpilot.starpilot.sidepod.podcal.frames import device_from_sensord
from openpilot.starpilot.sidepod.release import dev_env, dev_environ
from openpilot.starpilot.sidepod.limits import (CYCLE_NS, LATENCY_BUDGET_ENV, LATENCY_BUDGET_MAX_MS, LATENCY_BUDGET_MIN_MS, LATENCY_BUDGET_S, PUBLISH_PERIOD_NS,  # noqa: F401
                                                latency_budget_ns, valid_age_max_ns)
from openpilot.starpilot.sidepod.track import CameraFrame, CommaLanes, EgoSample, Measurements, PodTracker, TrackerConfig
from openpilot.starpilot.sidepod.track import compensate as comp_module
from openpilot.starpilot.sidepod.track import nearedge

# ---- constants (provisional ones are marked)
CYCLE_S = 0.100            # PROVISIONAL: one tracker step per window of this length (see module docstring)
# SUPERSEDED (owner, 2026-12-13): the target is 100 ms photon-to-action in total; this fixed wait after each window (measurements 120-220 ms old when
# published) is replaced by a per-frame, event-driven design that is being written.  Kept as the single named parameter until then.
COMP_ENV = "PODTRACKD_COMP"                            # delay compensation of the output (2.8): on unless this is "0" (main() only; the constructor default is off)
OWNCAR_ENV = "PODTRACKD_OWNCAR"                          # boxes on our own car are ignored (ownmask.py) unless this is "0" (development trees only)
NO_VIEW_REASON = "noView"                                # `_sight_gate`
WORLD_MEMORY_WARNING = "podtrackd: tracker mode new: no memory of vanished road users (its zones do not report one)"      # development only
SIGHT_WARNING = ("podtrackd: sight not checked (development tree): `free` is published as `assumed`; with blockLaneChange on, an assumed `free` "
                 "releases no automatic lane change")      # blindspot.side_block
WITHHELD_REASON = "occluded"                              # the nearest schema reason ("its place cannot be seen") for `_withheld_block`
DOUBT_REASONS = ("hidden", "occluded", "noEvidence", "unconfirmed")   # the pod works and cannot call the zone empty (`outward`)
T_PROC_NS = int(round(comp_module.T_PROC_S * 1e9))     # processing allowance added to the receive stamp to form the reference time
PHOTON_BUDGET_MS = 100.0                               # owner: photon to the USB packet at the comma
PHOTON_RING = 200                                      # frames per camera behind photonToRxMs
PROC_BUDGET_S = 0.020      # core step + loop granularity between a window's close and its first publication (processMsP99 <= 15 ms)
SNAP_MIN_GAP_NS = 20_000_000   # per-frame path: NOT APPROVED BY THE OWNER: no snapshot more often than this (arrival clock) unless a verdict changed: the 20 Hz publication needs no more
SNAP_MAX_GAP_NS = 50_000_000   # per-frame path: with frames always waiting the worker still snapshots at least this often
MAX_BACKLOG = 2            # cycles waiting for the core; more -> the oldest are dropped whole
SYNC_BOUND_NS = 5_000_000
EXPECTED_PERIOD_NS = 50_000_000                         # one camera: 20 Hz
STALE_NS = max(300_000_000, 3 * EXPECTED_PERIOD_NS)     # wall-clock freshness of the ego inputs (carState, gyroscope, model) and plausibility
STALE_GAP_NS = 300_000_000                              # pod evidence gap, in MEASUREMENT time: camera's last frame -> validTimeNs
# No detections from a camera for this long ON ARRIVAL makes its side `stale`, and that is published at once (checked in the tick: no message arrives
# to trigger it).  A camera that reports only every n-th picture gets SILENT_PERIODS of its own periods.  SILENT_JITTER_NS is the arrival jitter, so
# that four lost messages in a row do not count.
SILENT_NS = 250_000_000
SILENT_JITTER_NS = 10_000_000
SILENT_PERIODS = 3.5
LATE_RING_WINDOWS = 20                                  # lateCameraMask: the last 2 s, counted per window of measurement time
LATE_FRACTION = 0.10                                    # ... flag when at least this share of a camera's frames was refused late
BAD_LINE_LOG_NS = 60_000_000_000           # dropped-boundary guard of the tracker: at most one pod-log line per this
LANES_WITHHELD_LOG_NS = 60 * 10**9      # 'lane lines not used' in the pod log: at most one line per side in this time
LINK_STALE_NS = 1_500_000_000                           # podLinkState is 2 Hz
FUTURE_NS = 50_000_000
CLOCK_BOUND_NS = 10_000_000                             # per-frame path: a frame stamped later than its arrival + this is refused (clockFault)
FRAME_AGE_MAX_NS = 150_000_000                          # per-frame path: older than this on arrival = refused (the out-of-sequence bound)
GC_PERIOD_NS = 1_000_000_000                            # per-frame path: one young-generation collection per second, in the idle part
GC1_PERIOD_NS = 10_000_000_000                          # ... and one collection of generation 1 every 10 s (also in the idle part: never inside frame handling)
HEALTH_PERIOD_NS = 1_000_000_000                        # the percentiles of the health block are recomputed this often (a published value is at most this old)
WARMUP_S = 0.5
CAL_STALE_NS = 1_500_000_000                            # podCalibration is 4 Hz: silent this long = the pod's calibration evidence is stale
LINK_HOLD_S = 6.0                                       # an outage up to this long resumes without a warm-up (TAU_BESIDE: what the tracks remember)
FREE_CONFIRM_S = 0.3                                    # after an outage longer than the stale gap `free` waits this long (N_CONFIRM cycles) for fresh frames
LINK_REASONS = ("stale", "disconnected", "unsynced")    # unknown reasons that are an outage of the data, not a loss of the calibration
MODE_NAMES = {"add": 1, "refine": 2, "reseat": 3, "remove": 4}
DETECTOR_FAULT_MASK = 0x17                              # fault bits 0 cam0, 1 cam1, 2 ISP, 4 NPU / model
CLASSES = {"car": 0, "largeVehicle": 1, "rider": 2, "pedestrian": 3, "parkedTwoWheeler": 4}
SIDES = ("left", "right")


def outward(state, reason, sighted):
  """-> the published state.  `unknown` = the pod is not functional for this side, `occupied` = not clear, `free` = clear; there is no fourth
  reading (owner).  A doubt of a working pod is not clear, and `reason` stays beside it for the log.  `noView` is such a doubt only while the
  view is not `none`: it is then the wait after a road user vanished in the zone.  The only place that decides this."""
  if state == "unknown" and (reason in DOUBT_REASONS or (reason == NO_VIEW_REASON and sighted != sight.NONE)):
    return "occupied"
  return state
VALID_SYNC = ("locked", "holdover")
STATE_FAULT, STATE_UPDATE, STATE_ACTIVE = "fault", "update", "active"
STATION_COUNT = 61
PREFERENCES_PERIOD_S = 1.0
GYRO_STALE_NS = 200_000_000                             # gyroscope is ~104 Hz
BIAS_ALPHA = 0.0005                                     # per gyro sample at standstill: time constant ~19 s at 104 Hz
BIAS_GATE = 0.05                                        # rad/s: a standstill sample farther than this from the bias is not bias
BIAS_N = 200                                            # standstill samples (about 2 s) whose median starts / restarts the estimate
BIAS_MAX = 0.02                                         # rad/s (1.15 deg/s): MEMS gyros of the LSM6DS class (comma IMU, pod LSM6DSV16X) have
                                                        # a factory-trimmed zero-rate offset of about +-1 deg/s; a standstill median beyond
                                                        # this is a sensor problem, not a bias: the gyroscope is then not trusted
BIAS_SPREAD = 0.05                                      # rad/s: 10-90 percentile width of a standstill window; wider = not at rest
CAR_YAW_ZERO_NS = 2_000_000_000                         # carState.yawRate exactly 0.0 this long while driving = the port has no yaw rate
CAR_YAW_MIN_SPEED = 2.0                                 # m/s
IMU_STALE_NS = 200_000_000                              # podImu gravity older than this at the frame time -> no IMU prior
IMU_TAU_S = 0.05                                        # accel low-pass (the core itself subtracts a window mean, see pod_tracker)
# The road plane of the pod cameras (TrackerConfig.plane_mode).  "calib" = the mounting calibration plane, constant.  Not the research
# default "imu+scene": the pod accelerometer also reads braking and turning (1 m/s2 = 5.8 deg of false tilt: road points metres off at
# 10-15 m), and the cars-of-standard-size correction made the front and rear camera disagree more on the first drive ("scene").
POD_PLANE_MODE = "calib"
YAW_NONE, YAW_GYRO, YAW_CAR = 0, 1, 2
# Ego input bounds (anything outside is refused at arrival and counted in egoRefused; the side then reads unknown / ego once stale)
EGO_MAX_SPEED = 100.0                                   # m/s |carState.vEgo|
EGO_MAX_YAW = 10.0                                      # rad/s |carState.yawRate|
GYRO_MAX = 35.0                                         # rad/s per axis: the +-2000 dps full scale of the LSM6DS class
# Gyro trust (design: the gyroscope replaces carState's yaw rate only with a bias that is known and consistent)
#   no bias estimate yet (e.g. restart while driving): untrusted, carState yaw rate is used.
#   Standstill samples count only while carState.yawRate is within CAR_YAW_STILL of 0 (the car itself says it is not turning).
#   The running bias may move at most BIAS_DRIFT_BASE + BIAS_DRIFT_RATE * (time since the last accepted window) away from that
#   window's median; a sample that would take it farther is not absorbed and the gyro is untrusted (slow rotation at rest: ferry,
#   turntable).  The gyro is untrusted too when the running bias reaches the BIAS_MAX clamp.  Trust returns only through a full
#   standstill window (BIAS_N samples, spread <= BIAS_SPREAD, car yaw ~0) whose median is within BIAS_MAX of zero AND within the
#   drift envelope of the last accepted window (the first window after start has no envelope).
CAR_YAW_STILL = 0.01                                    # rad/s
BIAS_DRIFT_BASE = 0.003                                 # rad/s
BIAS_DRIFT_RATE = 0.0015 / 60.0                         # rad/s per second (0.0015 rad/s per minute, MEMS zero-rate temperature drift)
MODEL_MAX_POINTS = 256                                  # modelV2 lane line points (the model reports 33)
MODEL_MAX_M = 1000.0                                    # |x|, |y| of a modelV2 lane point and its std
INGEST_ERROR_NS =2 * PUBLISH_PERIOD_NS                 # sides read unknown / fault this long after a handler failed


def boot_ns():
  try:
    return time.clock_gettime_ns(time.CLOCK_BOOTTIME)
  except AttributeError:  # not Linux
    return time.monotonic_ns()


def next_publish_ns(now_ns, phase_ns, period_ns=PUBLISH_PERIOD_NS):
  """the first publish instant strictly after `now_ns` on the grid k * period + phase (TIMING A.4)."""
  return ((now_ns - phase_ns) // period_ns + 1) * period_ns + phase_ns


def enum_name(value):
  """the name of a capnp enum value, or None when the wire carries a value this schema does not know (str() raises there)."""
  try:
    return str(value)
  except Exception:
    return None


def _finite(*values):
  return all(math.isfinite(v) for v in values)


POS_VAR_MAX = 200.0 ** 2     # m^2: a published position variance above this is not a position estimate (same bound as track/zone.py)
COV_TOL = 1e-6               # relative tolerance of the symmetry / positive semi-definiteness check of a published covariance


def valid_covariance(cov):
  """a published covariance matrix that a consumer may trust: square, symmetric and positive semi-definite within COV_TOL
  (relative to its largest entry, plus an absolute COV_TOL), and a position variance (the first two diagonal entries) of at most
  POS_VAR_MAX.  A rectangle filter started from a singular fit published ~1e18 and indefinite: finite, so the finiteness check missed
  it, and the zone code then read a car in the zone as absent."""
  C = np.asarray(cov, float)
  if C.ndim != 2 or C.shape[0] != C.shape[1] or C.shape[0] < 2 or not np.isfinite(C).all():
    return False
  tol = COV_TOL * (1.0 + float(np.abs(C).max()))
  if float(np.abs(C - C.T).max()) > tol or float(np.linalg.eigvalsh(0.5 * (C + C.T))[0]) < -tol:
    return False
  return bool(C[0, 0] <= POS_VAR_MAX and C[1, 1] <= POS_VAR_MAX)


def valid_output(out, partial_zones=False):
  """a core output that may be published: every track value and covariance finite, probabilities in [0, 1], zone states known; known
  lane stations finite; every track covariance symmetric positive semi-definite with a position variance within (200 m)^2.  A core
  that produced anything else is faulty (NaN inputs it did not refuse, memory damage, a degenerate filter): the caller publishes this
  cycle as unknown (fault).  `partial_zones`: the per-frame path's stored verdicts may lack a side before its first frame (that side reads warmup)."""
  try:
    for t in out.tracks:
      vals = [t.x, t.y, t.heading, t.length, t.width, t.speed, t.p_exist, *t.nearest, *np.ravel(t.cov), *np.ravel(t.point), *np.ravel(t.point_cov)]
      if not _finite(*vals) or not 0.0 <= t.p_exist <= 1.0 or not all(_finite(v) and 0.0 <= v <= 1.0 for v in t.class_probs.values()):
        return False
      if not valid_covariance(t.cov) or not valid_covariance(t.point_cov):
        return False
    for s in SIDES:
      if partial_zones and s not in out.zones:
        continue
      z = out.zones[s]
      if z.state not in ("occupied", "free", "unknown") or not (0.0 <= z.p_occupied <= 1.0):         # False for NaN
        return False
    for b in [*out.lanes, *out.edges]:
      known = np.asarray(b.known, bool)
      if not np.all(np.isfinite(np.asarray(b.y)[known])) or np.any(np.isnan(np.asarray(b.var)[known])):
        return False
    return True
  except Exception:
    return False


# ---------------------------------------------------------------- core factory
def make_core(config, calibs, which=None):
  """-> (core, name).  `which`: 'python', 'native' or 'auto' (default; env PODTRACKD_CORE overrides when `which` is None).
  The native core (track/native, ctypes) is used when its library is present and importable, else the Python reference."""
  which = which or dev_env("PODTRACKD_CORE", "auto")
  if which in ("auto", "native"):
    try:
      from openpilot.starpilot.sidepod.track.native import NativePodTracker
      return NativePodTracker(config, calibs), "native"
    except Exception:
      pass
  return PodTracker(config, calibs), "python"


# ---------------------------------------------------------------- bookkeeping types
@dataclass
class Pending:
  key: tuple
  side: str
  cam: int
  mid_ns: int
  first_ns: int
  det: object = None
  lane: object = None


@dataclass
class Cycle:
  window: int
  t_end_ns: int
  frames: list            # Pending
  comma: object = None
  t_rx_ns: int = 0        # the newest arrival stamp (boot clock) of its frames: the reference time of the output is this + T_PROC; 0 = no frame
  cal: object = None      # the calibration snapshot in force when the cycle was formed (its frames are converted and stepped under it)


@dataclass
class Counters:
  used: int = 0
  refused_sync_bound: int = 0
  refused_age: int = 0
  refused_unsynced: int = 0
  refused_late: int = 0        # frame parts (detections or lanes) that arrived after their window had closed
  refused_late_by_cam: list = field(default_factory=lambda: [0] * 4)   # detection parts refused late, index side * 2 + cam
  refused_uncalibrated: int = 0
  dropped_cycles: int = 0
  dropped_frames: int = 0      # frames inside the cycles dropped for overload
  core_errors: int = 0
  cycles: int = 0
  worker_errors: int = 0       # exceptions that reached the worker loop
  malformed: int = 0           # detections / lines / frames dropped for their shape
  incomplete_frames: int = 0   # frames whose detection part never arrived: no occupancy evidence, not given to the core
  ego_refused: int = 0         # carState / gyroscope samples whose converted time is implausible against the arrival
  calib_seq: int = 0           # calibration changes applied to the core (add, refine, reseat, remove)
  calib_time_ns: int = 0       # arrival of the calibration message (or file read) in force
  reseat_count: int = 0
  refine_count: int = 0
  calib_rejected: int = 0      # calibrations the core refused (it is unchanged), and malformed podCalibration pods
  calib_jump_unannounced: int = 0
  calib_mode: int = 0          # the last change: 0 none, 1 add, 2 refine, 3 reseat, 4 remove
  refused_calibration: int = 0 # per-frame path: frames older than the last calibration change (the replay log does not cross it)
  own_car_ignored: list = field(default_factory=lambda: [0] * 4)     # boxes on our own car, not given to the core, index side * 2 + cam
  lanes_withheld: int = 0      # lane parts not given to the trackers: the pod is mounted outside its lane model's range (not published)


class PodTrackDaemon:
  def __init__(self, prefs=None, load_calibration=None, core=None, core_factory=None, config=None, clock=boot_ns, directory=None,
               mono_clock=time.monotonic_ns, latency_budget_ms=None, body_outlines=None,
               own_car_mask=True, per_frame=False, compensate=False):
    self.prefs = prefs or preferences_module.Preferences()
    self.compensate = bool(compensate)   # delay compensation of the output (docs/POD_TRACKER_LATENCY_ONE_STATE.md 2.8): off = the output is at the measurement time, as before
    self.own_car_mask = bool(own_car_mask)
    self.body_outlines = body_outlines    # ownmask.Outlines (calibration data) or None: the version 1 rule of ownmask.py
    self.core_takes_partial = False       # True for a core that handles Detection.own (feeds a confirmed track only); else such boxes are dropped
    self.last_ego = None                  # newest EgoSample (speed, turn rate) for the own-car filter
    self.world = None     # track/world/wiring.Wiring when the tracker switch is shadow / new (set_tracker_mode); None: the old tracker alone
    self.withheld_ns = {s: deque(maxlen=64) for s in SIDES}   # picture times of withheld boxes that reach into the zone (`_withheld_block`)
    self.own_cars = {}    # camera name -> (CamSpec, ZoneConfig, ownmask.OwnCar or None): rebuilt when the calibration or the car changes
    # per-frame path (docs/POD_TRACKER_LATENCY_ONE_STATE.md): every detection part is processed on arrival through core.frame, the slow path
    # (core.tick) runs when the queue is empty; a side's verdict change sets `publish_now` (the main loop publishes at once), the 20 Hz grid stays
    # the heartbeat.  Needs a core with frame / tick / snapshot.  With `compensate` the published snapshot is predicted to the newest frame's
    # arrival stamp + T_PROC (output only: the core's state, its replays and its stored verdicts are untouched).
    self.per_frame = per_frame
    self.frame_q = deque()
    self.publish_now = False
    self.now_ns = 0                   # newest arrival / tick time seen (the core's `now`)
    self.latency_ms = deque(maxlen=2000)   # arrival -> verdict of every processed frame (ms)
    self.refused_core = {}            # reason -> count of the core's own refusals
    self.last_gc_ns = 0
    self.last_gc1_ns = 0
    self.done_frames = {}             # key -> (side, cam, mid_ns) of the frames given to the core (their late lane parts are attached)
    self._withheld_log_ns = {}        # side -> when the withheld lane lines were last logged
    self.late_lanes = []              # (key, podLanes body) that arrived after their detections were processed
    self.rx_last_ns = 0               # per-frame path: the newest arrival stamp of a frame the core accepted (the reference time is this + T_PROC)
    self.snap_dirty = False           # per-frame path: the core moved since the worker's last snapshot
    self.changed_pending = False      # per-frame path: a verdict changed since the last snapshot (publish_now is raised when its snapshot is stored)
    self.snap_mono_ns = 0
    # timing (TIMING A.2-A.5): the budget is fixed for the life of the process
    self.budget_ns = latency_budget_ns() if latency_budget_ms is None else \
      latency_budget_ns({LATENCY_BUDGET_ENV: str(latency_budget_ms)})
    self.valid_age_max_ns = valid_age_max_ns(self.budget_ns)
    self.publish_phase_ns = (self.budget_ns + int(round(PROC_BUDGET_S * 1e9))) % PUBLISH_PERIOD_NS
    # frame_dt None: elapsed time from the cycle ends, not a fixed 0.1 s per step (POD_TRACKER_NOISE.md)
    self.config = config or TrackerConfig(frame_dt=None, plane_mode=POD_PLANE_MODE)
    # the ego car's zone (design 8.3): the generic car until the first carParams; `zone_base` keeps what is not a car dimension (hold times, margins)
    self.car_table = car_mod.load()
    self.car_key = None
    self.persisted_car_unreadable = 0
    self.zone_base = self.config.zone
    if config is None:
      self.config.zone = car_mod.zone_config(car_mod.priors(self.car_table, "", float("nan")), self.zone_base)      # no wheelbase yet: padded long
    self.zone_wanted = self.config.zone     # what the snapshot is built with; the core gets it in `_sync_core`
    self.zone_source = "genericPadded"      # live (this drive's carParams, usable wheelbase) | persisted (the stored car, widened) | genericPadded (no car known, or a live wheelbase that is unusable)
    self.live_seen = False                  # a live carParams has arrived (whatever it made of the zone_source): the stored car is history from then on
    self._log_zone("", float("nan"), self.zone_wanted, self.zone_source)
    self.applied_zone = None                # the zone the core holds
    self.core_choice = core
    self.make_core = core_factory or make_core
    self.clock = clock                # the boot clock (the time base of everything inside, see the module docstring)
    self.mono_clock = mono_clock      # the clock cereal Python publishers stamp logMonoTime with
    self.mono_offset_ns = 0           # boot - mono; the main loop refreshes it every pass, tests set it
    self.gen = 0                      # bumped whenever the core is dropped: a result computed for an older one is discarded
    self.file_cals = {}               # side of the preferences -> (serial, PodCalibration of the file): lens and stored mounting
    self.pcal = {}                    # serial -> calsnap.PodRec: the newest valid podCalibration pod
    self.snap = calsnap.CalSnap(0, {}, {}, frozenset(), 0)   # the calibration the core should hold (immutable; replaced on a real change)
    self.applied = {}                 # camera name -> CamSpec in the core
    self.cal_floor_ns = 0             # per-frame path: frames at or before this time are refused (the replay log does not cross a calibration change)
    self.last_measured = dict.fromkeys(SIDES, False)   # side -> calibrationMeasured of the last message built (build_safe keeps it)
    self.hold_since = dict.fromkeys(SIDES)   # side -> when it became unknown by an outage of the data (None: it did not)
    self.free_from = dict.fromkeys(SIDES, 0) # side -> `free` is withheld before this time (resume after an outage)
    self.cal_reject = {}              # side -> why a loaded calibration was refused
    self.faulted = False              # the last cycle raised: unknown / fault until a cycle succeeds
    self.worker = None                # the worker thread, when the main loop watches it
    self.directory = directory or preferences_module.calibration_dir()      # None: the product folder, or POD_CALIBRATION_DIR in a development tree
    self.load_calibration = load_calibration or (lambda name, serial: calibration_module.load(name, serial, self.directory))
    self.lock = threading.RLock()
    self.cals = {}                   # side -> PodCalibration | None
    self.core = None
    self.core_name = "python"
    self.pending = {}                # (pod, cam, frameId) -> Pending, until its window closes
    self.cycles = deque()
    self.last_window = None          # newest closed window; None until the first accepted frame starts the grid
    self.late_ring = [{} for _ in range(4)]   # per camera (side * 2 + cam): window -> [refused late, detection parts]
    self.counters = Counters()
    self.link = {}                   # serial -> dict(connected, state, fault, sync_state, bound)
    self.link_ns = None
    self.ego = []                    # EgoSample not yet given to the core
    self.model = None                # (logMonoTime, CommaLanes)
    self.output = None
    self.valid_ns = 0                # the measurement time of the newest output (end of its window)
    self.valid_ref_ns = 0            # the time the newest output is predicted to (reference time); == valid_ns without compensation
    self.last_lead_ns = 0            # the lead of the newest compensated output (an empty cycle repeats it)
    self.photon_ms = [deque(maxlen=PHOTON_RING) for _ in range(4)]   # per camera (side * 2 + cam): mid-exposure -> arrival at this daemon, ms
    self.rx_proc_ms = deque(maxlen=100)    # newest frame arrival (or window close, if later) -> output ready, ms; per-frame path: see rx_unsnapped_ns
    self.rx_unsnapped_ns = None       # per-frame path: arrival of the OLDEST accepted frame not yet in a stored snapshot (None: every one is)
    self.clamped_total, self._clamped_prev = 0, 0
    self._bad_prev, self._bad_unlogged, self._bad_log_ns = 0, 0, None
    self.near_errors, self._near_log_ns = 0, None      # near-edge sides withheld (information only)
    self.last_proc_ns = dict.fromkeys(SIDES)
    self.last_sync_refusal_ns = dict.fromkeys(SIDES)
    self.last_ok_ns = dict.fromkeys(SIDES)
    self.ready_since = dict.fromkeys(SIDES)
    self.zone_since = dict.fromkeys(SIDES, (None, 0))
    self.proc_ms = deque(maxlen=100)
    self.sight = sight.Sight(sight.strict_mode())      # what is known about the cameras' view: `free` needs it (sight.py)
    self.vanished_ns = {}             # side -> the vanished road user in force: last sighting (the core's, or one carried from a dropped core)
    self.carried_ns = {}              # side -> that of dropped cores (the running core holds its own, and cancels it itself)
    self.spent_ns = {}                # side -> the newest such sighting whose wait is over: it withholds nothing again
    self.sighted_ns = {}              # side -> newest result with an occupant of the zone detected, while the zone reads occupied or hidden
    self.det_arrival = {}             # (side, cam) -> (arrival, mid-exposure) of the newest accepted detection message
    self.det_periods = {}             # (side, cam) -> the last periods between their mid-exposures, ns
    self.last_seen = {}
    self.last_cam_ns = {}            # (side, cam) -> measurement time of the newest processed frame of that camera
    self.car_ns = None               # measurement time (boot clock) of the newest carState
    self.standstill = False
    self.gyro_ns, self.gyro_yaw = None, 0.0   # time and value of the newest gyro yaw rate (left positive, vehicle frame, bias NOT removed)
    self.bias = None                 # gyro yaw bias, rad/s, estimated at standstill; None until a full standstill window
    self.bias_buf, self.bias_reject = [], []   # standstill samples of the window that starts the estimate / restarts it after rejections
    self.gyro_untrusted = False      # drift / clamp / out-of-range window: see the gyro trust rules at the constants
    self.bias_anchor, self.bias_anchor_ns = None, None   # median and time of the last accepted standstill window
    self.car_yaw = 0.0               # newest carState.yawRate (finite)
    self.ingest_error_ns = None      # arrival time of the last handler failure
    self.slots = {}                  # pod slot (the `pod` field of the pod messages) -> serial, from podLinkState
    self.car_zero_since = None       # since when carState.yawRate has been exactly 0.0 while driving
    self.car_yaw_dead = False
    self.calib_from_device = np.eye(3)
    self.mount_valid = False
    self.yaw_source = YAW_NONE
    self.imu = {s: ([], []) for s in SIDES}   # side -> (times ns, unit gravity vectors in the IMU frame)
    self.imu_filt = dict.fromkeys(SIDES)
    self.gravity_cams = {}           # camera name -> True when the last frame of it had gravity
    self.set_preferences(self.prefs)

  # ---------------------------------------------------------------- configuration
  def set_tracker_mode(self, mode, **kw):
    """SidepodTracker = old (default, also for anything unknown) / shadow / new; see track/world/wiring.py.  Cycle path only."""
    if self.world is not None:
      self.world.close()
      self.world = None
    if mode in ("shadow", "new") and not self.per_frame:
      from openpilot.starpilot.sidepod.podlog.log import podlog
      from openpilot.starpilot.sidepod.track.world.wiring import make_wiring
      self.world = make_wiring(mode, log=podlog.info, **kw)
      if mode == "new":
        podlog.warning(WORLD_MEMORY_WARNING)

  def stop_tracker(self):
    """the process is stopping: end the new tracker (shadow: its child process), quickly and without ever raising."""
    if self.world is None:
      return
    try:
      from openpilot.starpilot.sidepod.track.world.shadow_proc import STOP_CLOSE_S
      self.world.close(STOP_CLOSE_S)
    except Exception:
      pass

  def _world_inputs(self, used, snap):
    """plain data of the cycle's used frames for the new tracker (read in the worker thread, before the frames are let go)."""
    frames, specs = [], {(sp.side, sp.cam): sp for sp in snap.cams.values() if sp.usable}
    for pf in used:
      dets = [(CLASSES[enum_name(d.cls)], float(d.score), list(d.kpX), list(d.kpY), list(d.kpVisibility)) for d in pf.det.detections]
      spec = specs.get((pf.side, pf.cam))
      lane = None if spec is not None and not spec.lane_ok else pf.lane
      lines = None if lane is None else [(list(ln.xs), list(ln.ys)) for ln in lane.lines if len(ln.xs) == len(ln.ys)]
      frames.append((pf.side, pf.cam, pf.mid_ns * 1e-9, [d for d in dets if len(d[2]) == len(d[3]) == 5 and all(map(math.isfinite, d[2] + d[3]))],
                     lines))
    return frames, specs

  def _apply_world(self, out, used, snap, cyc, ego):
    """'new': -> the output with the new tracker's tracks and zones.  'shadow': -> `out` unchanged."""
    try:
      frames, specs = self._world_inputs(used, snap)
      return self.world.apply(out, frames, specs, snap.zone, self.body_outlines, ego, cyc.t_end_ns * 1e-9)
    except Exception:
      if self.world.mode == "new":
        raise
      self.world.errors += 1
      return out

  def set_preferences(self, prefs):
    self._reload(prefs)

  def reload_calibrations(self):
    """re-read the calibration files of the current preferences (the preference poll calls this): a file edited in place has a new
    digest and rebuilds the core like a changed preference does."""
    self._reload(self.prefs)

  def _reload(self, prefs):
    loaded, rejected = {}, {}
    try:
      pods = list(prefs.pods)
    except Exception:                        # unreadable preferences: no pod is configured, every side reads unknown
      pods = []
    for item in pods:                        # file reads outside the lock
      try:
        serial, entry = item
        if entry.side not in SIDES:
          continue
        cal = self.load_calibration(entry.calibration, serial) if entry.calibration else None
        if cal is not None:
          why = cal.side_mismatch(entry.side)
          if why:                            # a geometry of the other side must never put tracks on this one
            rejected[entry.side], cal = why, None
      except Exception:                      # a bad file or entry is 'no calibration for that pod', never a crash
        if not (isinstance(item, tuple) and len(item) == 2 and getattr(item[1], "side", None) in SIDES):
          continue
        serial, entry = item
        cal = None
      loaded[entry.side] = (serial, cal)
    with self.lock:       # a changed file is a calibration update like a podCalibration message: the one core is told the difference (POD_TRACKER_HANDOVER.md 2)
      self.prefs, self.file_cals, self.cal_reject = prefs, loaded, rejected
      self._rekey(self.clock())

  def _rekey(self, now_ns):
    """the effective side of each pod (a confirmed side of podcalibd wins over the preferences) and the calibration snapshot for it."""
    cals = {}
    for side, (serial, cal) in self.file_cals.items():
      rec = self.pcal.get(serial)
      cals[rec.side if rec is not None and rec.side_confirmed and rec.side in SIDES else side] = (serial, cal)
    self.cals = cals if len(cals) == len(self.file_cals) else dict(self.file_cals)       # two pods claiming one side: the preferences decide
    snap = calsnap.build(self.snap, self.cals, self.pcal, self.zone_wanted, now_ns)
    if snap is not self.snap:
      self.snap = snap
      self.counters.calib_time_ns = int(now_ns)
      for name, cur in list(self.applied.items()):      # what the worker is about to re-seat or remove must not publish a verdict from the old seat meanwhile
        new = snap.cams.get(name)
        if new is None or (new.usable and not cur.same(new) and calsnap.classify(cur, new)[0] == "reseat"):
          self._side_reset(name)

  def on_car_params(self, msg, now_ns=None):
    """carParams (0.02 Hz): the ego car's body edges give the zone (design 8.3).  Until the first one the generic car is used.  Only the snapshot
    changes here (reaches, coverage, the zone): the core is told by the worker between two steps, like a calibration."""
    cp = msg.carParams
    self._set_car(str(cp.carFingerprint), float(cp.wheelbase), now_ns, "live")

  def load_persisted_car(self, params, now_ns=None):
    """start-up: the car the stock system persisted (`CarParamsPersistent`, READ ONLY: this never writes a stock key), so that the zone is the car's
    own from the first frame and not the padded generic one for the up to 50 s until the next carParams message.  Anything unreadable keeps the
    generic zone (counted)."""
    try:
      from opendbc.car.structs import car as car_structs
      from openpilot.starpilot.schema_cache import inspect_cache
      stored = params.get("CarParamsPersistent")              # a read of params.get only
      if stored is None:
        return False                                          # nothing stored (a new install): not an error
      raw = inspect_cache("CarParamsPersistent", stored).payload      # the stock cache envelope, verified
      if not raw:
        raise ValueError("stored car parameters do not verify")
      with car_structs.CarParams.from_bytes(raw) as cp:
        fp, wb = str(cp.carFingerprint), float(cp.wheelbase)
    except Exception:
      self.persisted_car_unreadable += 1
      return False
    self._set_car(fp, wb, now_ns, "persisted")
    return True

  def _set_car(self, fp, wb, now_ns, source):
    """the zone of the car (`source`: 'live' = this drive's carParams, 'persisted' = the stored car).  A persisted car may be the car of an earlier
    drive (a device moved to another car starts with the old one until the first live message), so until a live message arrives the zone is the OUTER
    ENVELOPE of the persisted car's and the padded generic zone, per edge; the live car alone replaces it."""
    key = (fp, round(wb, 3) if math.isfinite(wb) else None)
    with self.lock:
      if source == "live":
        if key == self.car_key and self.live_seen:
          return
        self.car_key = key
        self.live_seen = True
        if not car_mod.priors(self.car_table, fp, wb).wheelbase_known:
          source = "genericPadded"                    # a live message with an unusable wheelbase: the padded generic dimensions are in use, so it is not "live"
      elif self.live_seen:
        return                                        # a live car is already known: the stored one is history
      zone = car_mod.zone_config(car_mod.priors(self.car_table, fp, wb), self.zone_base)
      if source == "persisted":
        zone = car_mod.zone_envelope(zone, car_mod.zone_config(car_mod.priors(self.car_table, "", float("nan")), self.zone_base))
      self.zone_wanted, self.zone_source = zone, source
      self._log_zone(fp, wb, zone, source)
      self._rekey(self.clock() if now_ns is None else now_ns)

  def _log_zone(self, fp, wb, zone, source):
    """one pod-log line (the pod log only, never a stock log) at start-up and on every change: which car the zone is for and whether it is padded, so a
    wrong zone is never silent"""
    from openpilot.starpilot.sidepod.podlog.log import podlog
    known = math.isfinite(wb) and 1.5 <= wb <= 4.5
    padded = source != "live" or not known
    wheelbase = f"{wb:g}" if known else "unknown"
    podlog.info(f"zone: car={fp or 'unknown'}, wheelbase={wheelbase}, front edge {zone.ego_front:.2f} m, padded {'yes' if padded else 'no'}, source={source}")

  def on_pod_calibration(self, msg, now_ns):
    """podCalibration (4 Hz): each pod's record is validated alone; a malformed one is counted and ignored (the previous record, and with it the
    cameras, stay).  Only the snapshot changes here: the core is touched by the worker, between two steps."""
    pods = list(msg.podCalibration.pods)[:8]
    with self.lock:
      for p in pods:
        rec = calsnap.parse_pod(p, now_ns, enum_name)
        if rec is None:
          self.counters.calib_rejected += 1
          self.counters.malformed += 1
          continue
        self.pcal[rec.serial] = rec
      self._rekey(now_ns)

  def _drop_core(self, clear_input):
    """forget the core and everything that depended on it (a fault only: a calibration never does this); the next cycle builds a new one with
    every camera added again and the sides warm up again.
    clear_input: also drop frames and cycles that were accepted under the old configuration."""
    for s in SIDES:       # a road user in (or coming into) the zone: the new core knows nothing of it, so the daemon remembers it as vanished
      zo = self.output.zones.get(s) if self.output is not None else None
      if zo is None:
        continue
      gone = getattr(zo, "vanished_t", None)
      if gone is not None:
        self.carried_ns[s] = max(self.carried_ns.get(s, 0), int(gone * 1e9))
      if zo.state == "occupied" or zo.unknown_reason == "hidden" or getattr(zo, "guarded", False):      # guarded: its pictures showed one
        self.carried_ns[s] = max(self.carried_ns.get(s, 0), self.sighted_ns.get(s, self.valid_ns))
    self.sighted_ns = {}
    self.gen += 1
    self.core, self.output, self.applied = None, None, {}
    if self.world is not None:
      self.world.reset()
    self.hold_since = dict.fromkeys(SIDES)
    self.ready_since = dict.fromkeys(SIDES)
    self.last_proc_ns = dict.fromkeys(SIDES)
    self.last_ok_ns = dict.fromkeys(SIDES)
    self.last_cam_ns = {}
    self.last_seen = {}
    if clear_input:
      self.pending = {}
      self.cycles.clear()

  def _fault(self):
    self.counters.core_errors += 1
    self.faulted = True
    self._drop_core(clear_input=False)

  def worker_error(self):
    """an exception reached the worker loop: count it, fail both sides to unknown, keep going."""
    with self.lock:
      self.counters.worker_errors += 1
      self._fault()

  def worker_dead(self):
    return self.worker is not None and not self.worker.is_alive()

  def refresh_clock_offset(self):
    """boot - monotonic, sampled now; called by the main loop before every drain so that conversions are at most one pass old."""
    self.mono_offset_ns = self.clock() - self.mono_clock()

  def _boot(self, mono_ns):
    """a CLOCK_MONOTONIC stamp (cereal Python publishers) on the boot clock; the only conversion in the daemon."""
    return int(mono_ns) + self.mono_offset_ns

  def _pod_of(self, side):
    serial, cal = self.cals.get(side, (None, None))
    return serial, cal

  # ---------------------------------------------------------------- ingest
  def ingest(self, handler, msg, now_ns):
    """run one message handler; whatever it raises (a value of the wire the schema does not know, a bad field) is counted as malformed
    and makes both sides unknown / fault for INGEST_ERROR_NS: the loop goes on, nothing is guessed."""
    try:
      handler(msg, now_ns)
    except Exception:
      with self.lock:
        self.counters.malformed += 1
        self.ingest_error_ns = now_ns

  def on_link_state(self, msg, now_ns):
    link, slots = {}, {}
    for p in msg.podLinkState.pods:
      serial = str(p.serial)
      state, sync = enum_name(p.state), enum_name(p.sync.state)
      if state is None or sync is None:      # a value this daemon does not know: that pod is reported as faulted and unsynced
        with self.lock:
          self.counters.malformed += 1
      link[serial] = dict(connected=bool(p.connected), state=state or STATE_FAULT, fault=int(p.faultBits), sync_state=sync or "unknown",
                          bound=int(p.sync.boundNs))
      slots[int(p.slot)] = serial
    with self.lock:
      self.link_ns, self.link, self.slots = now_ns, link, slots

  def on_extrinsics(self, msg, now_ns=None):
    """device -> calibrated (x forward, y right, z down) frame from the comma's calibration; identity until valid (flagged)."""
    e = msg.extrinsicsCalibration
    with self.lock:
      if enum_name(e.calStatus) == "calibrated" and len(e.rpyCalib) == 3 and np.all(np.isfinite(list(e.rpyCalib))) and \
         np.all(np.abs(list(e.rpyCalib)) <= math.pi):
        self.calib_from_device = rot_from_euler(np.array(list(e.rpyCalib), np.float64)).T
        self.mount_valid = True
      else:
        self.calib_from_device, self.mount_valid = np.eye(3), False

  def _plausible(self, t_boot, now_ns):
    """a converted sample time must be near the arrival, else the conversion (or the sender's clock) is wrong: refuse and count."""
    if now_ns is not None and (now_ns - t_boot > STALE_NS or t_boot - now_ns > FUTURE_NS):
      self.counters.ego_refused += 1
      return False
    return True

  def on_gyro(self, msg, now_ns=None):
    """raw gyroscope (gyroUncalibrated, sensord frame) -> yaw rate about the vehicle's up axis, left positive; bias learned only at standstill.
    Any other kind of message is refused (carState's yaw rate is then used).
    Time: the sensor event's own timestamp (CLOCK_MONOTONIC, from the IMU interrupt) when plausible, else logMonoTime."""
    ev = msg.gyroscope
    v = [float(x) for x in ev.gyroUncalibrated.v] if enum_name(ev.which()) == "gyroUncalibrated" else []
    if len(v) != 3 or not _finite(*v) or max(abs(x) for x in v) > GYRO_MAX:
      with self.lock:
        self.counters.ego_refused += 1
      return
    stamp, event = int(msg.logMonoTime), int(msg.gyroscope.timestamp)
    t = self._boot(event if stamp - 500_000_000 <= event <= stamp + 20_000_000 else stamp)
    with self.lock:
      if not self._plausible(t, now_ns):
        return
      yaw = -float((self.calib_from_device @ device_from_sensord(v))[2])    # calibrated frame has z down: left-positive = -z
      self.gyro_ns, self.gyro_yaw = t, yaw
      if self.standstill and self.car_ns is not None and abs(t - self.car_ns) <= STALE_NS and abs(self.car_yaw) <= CAR_YAW_STILL:
        self._bias_sample(yaw, t)
      else:
        self.bias_buf, self.bias_reject = [], []

  @property
  def gyro_trusted(self):
    return self.bias is not None and not self.gyro_untrusted

  def _bias_sample(self, yaw, t):
    """Robust bias estimate under the gyro trust rules (see the constants).  Start (and restart after a run of rejected samples) from
    the MEDIAN of BIAS_N standstill samples, so a first outlier cannot become the bias; the running average follows only samples near
    it and only inside the drift envelope of the last accepted window."""
    if self.bias is not None and self.bias_anchor is not None and not self.gyro_untrusted and abs(yaw - self.bias) < BIAS_GATE:
      new = self.bias + BIAS_ALPHA * (yaw - self.bias)
      envelope = BIAS_DRIFT_BASE + BIAS_DRIFT_RATE * max(0.0, (t - self.bias_anchor_ns) * 1e-9)
      if abs(new - self.bias_anchor) <= envelope and abs(new) <= BIAS_MAX + 1e-6:
        self.bias = new
        self.bias_reject = []
        return
      self.gyro_untrusted = True                # drifting away from the last window, or at the clamp: the gyro is doubtful
      self.bias_reject = []
    buf = self.bias_buf if self.bias is None else self.bias_reject
    buf.append(yaw)
    if len(buf) < BIAS_N:
      return
    med = float(np.median(buf))
    lo, hi = np.percentile(buf, [10, 90])
    buf.clear()
    if hi - lo > BIAS_SPREAD:                  # not at rest after all (the car rolls with standstill set, vibration)
      return
    envelope = BIAS_DRIFT_BASE + BIAS_DRIFT_RATE * max(0.0, (t - (self.bias_anchor_ns or t)) * 1e-9)
    if abs(med) <= BIAS_MAX and (self.bias_anchor is None or abs(med - self.bias_anchor) <= envelope):
      self.bias, self.gyro_untrusted = med, False
      self.bias_anchor, self.bias_anchor_ns = med, t
    else:
      self.gyro_untrusted = True

  def on_car_state(self, msg, now_ns=None):
    """carState has no sensor time: logMonoTime (monotonic) converted once.  `now_ns`: arrival on the boot clock (plausibility only).
    A non-finite or absurd speed / yaw rate (|vEgo| > EGO_MAX_SPEED, |yawRate| > EGO_MAX_YAW) is refused and counted in egoRefused."""
    cs = msg.carState
    v_ego, yaw_car = float(cs.vEgo), float(cs.yawRate)
    t = self._boot(msg.logMonoTime)
    with self.lock:
      if not _finite(v_ego, yaw_car) or abs(v_ego) > EGO_MAX_SPEED or abs(yaw_car) > EGO_MAX_YAW:
        self.counters.ego_refused += 1
        return
      if not self._plausible(t, now_ns):
        return
      self.car_ns = t
      self.car_yaw = yaw_car
      self.standstill = bool(cs.standstill)
      if self.gyro_ns is not None and abs(t - self.gyro_ns) <= GYRO_STALE_NS and self.gyro_trusted:
        yaw, self.yaw_source = self.gyro_yaw - self.bias, YAW_GYRO
      else:
        yaw, self.yaw_source = yaw_car, YAW_CAR          # only when the gyroscope is absent or not trusted
      if yaw_car == 0.0 and not self.standstill and v_ego > CAR_YAW_MIN_SPEED:
        self.car_zero_since = t if self.car_zero_since is None else self.car_zero_since
        self.car_yaw_dead = t - self.car_zero_since >= CAR_YAW_ZERO_NS
      else:
        self.car_zero_since, self.car_yaw_dead = None, False
      self.ego.append(EgoSample(t * 1e-9, speed=v_ego, yaw_rate=yaw))
      self.last_ego = self.ego[-1]
      del self.ego[:-2000]

  def on_imu(self, msg, now_ns):
    """podImu -> low-passed unit gravity ('down') in the IMU frame: the accelerometer reads +g upward at rest, so down = -accel."""
    b = msg.podImu
    side, sync = enum_name(b.side), enum_name(b.syncState)
    if side is None or sync is None:           # a wire value this schema does not know
      raise ValueError("unknown enum value")
    if side not in SIDES or not b.timesConverted or sync not in VALID_SYNC or int(b.syncBoundNs) > SYNC_BOUND_NS:
      return
    ts, acc = list(b.sampleNs), list(b.accel)
    if len(acc) != 3 * len(ts):
      return
    with self.lock:
      times, gs = self.imu[side]
      filt = self.imu_filt[side]
      for i, t in enumerate(ts):
        a = np.array(acc[3 * i:3 * i + 3], np.float64)
        n = float(np.linalg.norm(a))
        if not (1.0 < n < 40.0) or (times and t <= times[-1]):      # also False for NaN / inf
          continue
        dt = (t - times[-1]) * 1e-9 if times else None
        filt = a if filt is None or dt is None or dt > 0.1 else filt + dt / (IMU_TAU_S + dt) * (a - filt)
        nf = float(np.linalg.norm(filt))
        if not nf > 1e-3:                        # opposed samples can cancel in the low-pass: no direction, restart from this sample
          filt, nf = a, n
        times.append(int(t))
        gs.append(-filt / nf)
      del times[:-400], gs[:-400]
      self.imu_filt[side] = filt

  def _gravity(self, side, cam, mid_ns, model):
    """unit gravity in the camera frame at the frame time, or None (no / stale pod IMU -> the core runs without its IMU prior)."""
    times, gs = self.imu[side]
    i = bisect_right(times, mid_ns) - 1
    if i < 0 or mid_ns - times[i] > IMU_STALE_NS:
      return None
    g = model.imu_to_camera @ gs[i]
    return g if np.all(np.isfinite(g)) else None

  def on_model(self, msg, now_ns=None):
    """modelV2 lane lines -> the comma's lane report.  Anything unreadable, non-finite or out of range (probability outside [0, 1], std
    negative, more than MODEL_MAX_POINTS points, |x| or |y| beyond MODEL_MAX_M) drops the report: counted as malformed, and the
    previous report is discarded too (it is no longer 'the newest'), so the core gets no comma lanes until a good one arrives."""
    m = msg.modelV2
    comma = None
    try:
      if len(m.laneLines) == 4 and len(m.laneLineProbs) == 4 and len(m.laneLineStds) == 4:
        lines = [dict(x=np.array(ln.x, np.float64), y=np.array(ln.y, np.float64)) for ln in m.laneLines]
        probs, stds = [float(p) for p in m.laneLineProbs], [float(s) for s in m.laneLineStds]
        ok = all(len(ln["x"]) == len(ln["y"]) <= MODEL_MAX_POINTS and np.all(np.abs(ln["x"]) <= MODEL_MAX_M) and
                 np.all(np.abs(ln["y"]) <= MODEL_MAX_M) for ln in lines)                     # False for NaN
        ok = ok and all(0.0 <= p <= 1.0 for p in probs) and all(0.0 <= s <= MODEL_MAX_M for s in stds)
        comma = CommaLanes(lines, probs, stds) if ok else None
        if not ok:
          with self.lock:
            self.counters.malformed += 1
    except Exception:
      with self.lock:
        self.counters.malformed += 1
    with self.lock:
      self.model = None if comma is None else (self._boot(msg.logMonoTime), comma)

  def _accept(self, body, now_ns, kind="det"):
    """refusal rules of 7.4 and the window rule of TIMING A.3 -> (side, key, mid) or None."""
    c = self.counters
    side, sync = enum_name(body.side), enum_name(body.syncState)
    if side is None or sync is None:           # a wire value this schema does not know: malformed, never guessed
      c.malformed += 1
      return None
    if side not in SIDES or sync not in VALID_SYNC or not body.timesConverted or not body.midExposureValid or \
       int(body.midExposureNs) <= 0:
      c.refused_unsynced += 1
      if side in SIDES:
        self.last_sync_refusal_ns[side] = now_ns
      return None
    if int(body.syncBoundNs) > SYNC_BOUND_NS:
      c.refused_sync_bound += 1
      self.last_sync_refusal_ns[side] = now_ns
      return None
    mid = int(body.midExposureNs)
    if mid - now_ns > FUTURE_NS:
      c.refused_unsynced += 1
      self.last_sync_refusal_ns[side] = now_ns
      return None
    serial, cal = self._pod_of(side)
    if cal is None or int(body.cam) not in cal.cameras:
      c.refused_uncalibrated += 1
      return None
    spec = self.snap.cams.get(calibration_module.camera_name(side, int(body.cam)))
    if spec is not None and not spec.usable:        # the pod's calibration is not trusted (status, side, mount band): its frames are not fed
      c.refused_uncalibrated += 1
      return None
    # the frame must come from the pod this side's calibration belongs to: the slot of the message maps to a serial through
    # podLinkState; polled preferences of podlinkd and of this daemon can differ for a moment, and an unmapped slot proves nothing
    if self.slots.get(int(body.pod)) != serial or cal.serial != serial:
      c.refused_uncalibrated += 1
      return None
    key = (int(body.pod), int(body.cam), int(body.frameId))
    # the window rule: "its window is still open" is the only age test.  A part arriving exactly at close(w) is still used (the main
    # loop drains before it closes windows), so a frame is used iff mid + latency <= end(w) + D (TIMING A.1, T-A2)
    w = mid // CYCLE_NS
    if self.per_frame:      # per-frame path: the only age test is the frame's age on arrival (the core refuses a closed bin itself)
      if mid <= self.cal_floor_ns:      # the replay log does not cross a calibration change: an older frame is refused and counted
        c.refused_calibration += 1
        return None
      if mid - now_ns > CLOCK_BOUND_NS:
        c.refused_unsynced += 1
        self.last_sync_refusal_ns[side] = now_ns
        return None
      late = now_ns - mid > FRAME_AGE_MAX_NS
    else:
      late = now_ns > (w + 1) * CYCLE_NS + self.budget_ns or (self.last_window is not None and w <= self.last_window)
    cam_i = SIDES.index(side) * 2 + int(body.cam)
    if kind == "det" and 0 <= cam_i < 4:
      self._count_late(cam_i, w, now_ns, late)
    if late:
      c.refused_late += 1
      if kind == "det" and 0 <= cam_i < 4:
        c.refused_late_by_cam[cam_i] += 1
      return None
    return side, key, mid

  def _count_late(self, cam_i, w, now_ns, late):
    """lateCameraMask bookkeeping: per camera and window of measurement time, detection parts seen and refused late."""
    ring = self.late_ring[cam_i]
    oldest = now_ns // CYCLE_NS - LATE_RING_WINDOWS
    for k in [k for k in ring if k <= oldest]:
      del ring[k]
    if w > oldest:
      cnt = ring.setdefault(w, [0, 0])
      cnt[0] += 1 if late else 0
      cnt[1] += 1

  def late_camera_mask(self, now_ns):
    """bit side * 2 + cam: at least LATE_FRACTION of that camera's detection parts of the last LATE_RING_WINDOWS windows were
    refused late.  A report (inspector, logs), not a zone state (TIMING A.6)."""
    oldest = now_ns // CYCLE_NS - LATE_RING_WINDOWS
    mask = 0
    for i, ring in enumerate(self.late_ring):
      late = sum(v[0] for k, v in ring.items() if k > oldest)
      total = sum(v[1] for k, v in ring.items() if k > oldest)
      if late > 0 and late >= LATE_FRACTION * total - 1e-9:
        mask |= 1 << i
    return mask

  def _on_part(self, body, kind, now_ns):
    with self.lock:
      got = self._accept(body, now_ns, kind)
      if got is None:
        return
      side, key, mid = got
      if self.per_frame and kind == "lane" and key in self.done_frames:     # its detections were processed already: the lane part follows them
        self.late_lanes.append((key, body))
        return
      pf = self.pending.get(key)
      if pf is None:
        pf = self.pending[key] = Pending(key, side, int(body.cam), mid, now_ns)
        cam_i = SIDES.index(side) * 2 + int(body.cam)
        if 0 <= cam_i < 4:
          self.photon_ms[cam_i].append((now_ns - mid) * 1e-6)
      setattr(pf, kind, body)
      if kind == "det":
        self._note_arrival((side, int(body.cam)), now_ns, mid)
      if self.per_frame and kind == "det":     # processed on arrival; its lane part, when it came first, goes with it, else the frame has none
        del self.pending[key]
        self.frame_q.append(pf)
        for k in [k for k, p in self.pending.items() if now_ns - p.first_ns > STALE_NS]:
          del self.pending[k]                    # a lane part whose detections never came

  def _note_arrival(self, camera, now_ns, mid_ns):
    old = self.det_arrival.get(camera)
    if old is not None and mid_ns > old[1]:
      self.det_periods.setdefault(camera, deque(maxlen=8)).append(mid_ns - old[1])
    self.det_arrival[camera] = (now_ns, mid_ns if old is None else max(mid_ns, old[1]))

  def silent_cameras(self, side, now_ns):
    """calibrated cameras of `side` whose detection messages stopped arriving.  A camera never heard from is `stale_cameras`' case."""
    _, cal = self._pod_of(side)
    out = []
    for cam in sorted(cal.cameras) if cal is not None else ():
      got = self.det_arrival.get((side, cam))
      if got is None:
        continue
      periods = sorted(self.det_periods.get((side, cam), ()))
      period = periods[len(periods) // 2] if periods else 0        # the median: a lost message does not move it
      if now_ns - got[0] > max(SILENT_NS, int(SILENT_PERIODS * period)) + SILENT_JITTER_NS:
        out.append(cam)
    return out

  def on_detections(self, msg, now_ns):
    self._on_part(msg.podDetections, "det", now_ns)

  def on_lanes(self, msg, now_ns):
    self._on_part(msg.podLanes, "lane", now_ns)

  # ---------------------------------------------------------------- windows and cycles (TIMING A.3)
  def tick(self, now_ns):
    """close every window whose end lies D in the past (with or without frames) and form its cycle."""
    with self.lock:
      if self.per_frame:
        self.now_ns = max(self.now_ns, now_ns)
      else:
        self._form_cycles(now_ns)
      self._update_sides(now_ns)
      for s in SIDES:       # a camera went silent under a side that last read `free` or `occupied`: say so now, not at the next publication
        if self.zone_since[s][0] not in (None, "unknown") and self.silent_cameras(s, now_ns):
          self.publish_now = True

  def _calibrated_cameras(self):
    return tuple(sorted(f"{side[0]}{c}" for side, (_, cal) in self.cals.items() if cal is not None for c in cal.cameras))

  def _drop_oldest(self, frames):
    """count a cycle (or window) dropped for overload."""
    if frames:                         # an empty cycle carries nothing but elapsed time: the core covers it in the next step (E.3)
      self.counters.dropped_cycles += 1
      self.counters.dropped_frames += len(frames)

  def _form_cycles(self, now_ns):
    W, D = CYCLE_NS, self.budget_ns
    if self.last_window is None:                      # the grid starts with the first accepted frame
      if not self.pending:
        return
      self.last_window = min(pf.mid_ns // W for pf in self.pending.values()) - 1
    w_last = (now_ns - D) // W - 1                    # newest window with close(w) = (w + 1) W + D <= now
    if w_last > self.last_window:
      comma = None
      if self.model is not None and now_ns - self.model[0] <= STALE_NS:
        comma = self.model[1]
      skip_to = w_last - MAX_BACKLOG                  # a stalled loop: these windows would be dropped as the oldest anyway
      if skip_to > self.last_window:                  # (bounded work after any stall; counts identical to forming and dropping)
        while self.cycles:
          self._drop_oldest(self.cycles.popleft().frames)
        by_w = {}
        for k in [k for k, pf in self.pending.items() if pf.mid_ns // W <= skip_to]:
          pf = self.pending.pop(k)
          by_w.setdefault(pf.mid_ns // W, []).append(pf)
        for w in sorted(by_w):
          self._drop_oldest(by_w[w])
        self.last_window = skip_to
      for w in range(self.last_window + 1, w_last + 1):
        keys = [k for k, pf in self.pending.items() if pf.mid_ns // W == w]
        frames = sorted((self.pending.pop(k) for k in keys), key=lambda p: (p.mid_ns, SIDES.index(p.side), p.cam))
        self.cycles.append(Cycle(w, (w + 1) * W, frames, comma, max((p.first_ns for p in frames), default=0), self.snap))       # the cycle ends where its window ends
      self.last_window = w_last
    while len(self.cycles) > MAX_BACKLOG:             # overload: the oldest cycle is dropped whole
      self._drop_oldest(self.cycles.popleft().frames)
    if not self._calibrated_cameras() and not self.pending:
      self.last_window = None                         # nothing to age: the grid restarts with the next frame

  # ---------------------------------------------------------------- the core
  def _ensure_core(self):
    """the ONE core of the process: created at the first need with no camera at all; its cameras come from `_sync_core` (POD_TRACKER_HANDOVER.md 2)."""
    if self.core is not None:
      return True
    if not self._calibrated_cameras():
      return False
    self.config.zone = dataclasses.replace(self.zone_wanted)
    self.core, self.core_name = self.make_core(self.config, [], self._core_choice())
    self.applied = {}
    self.applied_zone = self.config.zone
    return True

  def _side_reset(self, name):
    """the data of this camera's side must arrive again under the new seat (hand-over 5.4): its warm-up restarts, nothing of the other side."""
    side = "left" if name[0] == "l" else "right"
    self.ready_since[side] = self.last_proc_ns[side] = self.last_ok_ns[side] = self.hold_since[side] = None
    self.last_cam_ns.pop((side, int(name[1])), None)
    self.withheld_ns[side].clear()     # the road places of the old mounting

  def _sync_core(self, core, snap):
    """worker thread, under the lock, between two steps: bring the core's cameras to `snap` with set_camera / remove_camera.  A camera whose pod
    is not usable keeps what it has (its tracks coast, nothing is fed).  A refusal leaves the core unchanged and is counted; the
    camera then is not fed (it is in no `applied` entry)."""
    c, changed = self.counters, False
    if snap.zone is not None and snap.zone != self.applied_zone and hasattr(core, "set_zone"):
      core.set_zone(snap.zone)           # the verdicts after this step use the new zone; tracks, hold timers and the warm-up are kept
      self.applied_zone = dataclasses.replace(snap.zone)
      changed = True
    for name in [n for n in self.applied if n not in snap.cams]:       # the pod left, or its side changed: its names are gone
      try:
        core.remove_camera(name)
      except ValueError:
        c.calib_rejected += 1
      del self.applied[name]
      self._side_reset(name)
      c.calib_mode, changed = MODE_NAMES["remove"], True
      c.calib_seq += 1
    for name, spec in snap.cams.items():
      cur = self.applied.get(name)
      if not spec.usable or (cur is not None and cur.same(spec)):
        continue
      if cur is not None and cur.seat == spec.seat and cur.lens == spec.lens and np.array_equal(cur.calib.T_cam_to_vehicle, spec.calib.T_cam_to_vehicle):
        self.applied[name] = spec                                      # only the trusted range moved: the core stores it, nothing uses it there
        continue
      mode, unannounced = calsnap.classify(cur, spec)
      if mode == "refine" and not self.config.plane_mode:         # a refinement needs the plane filter (design 3.2): else it is a re-seat
        mode = "reseat"
      try:
        try:
          core.set_camera(spec.calib, "refine" if mode == "refine" else "reseat")
        except ValueError:
          if mode != "refine":
            raise
          mode = "reseat"                                              # the core refuses a refinement of this kind (K, size): re-seat it
          core.set_camera(spec.calib, "reseat")
      except Exception:
        c.calib_rejected += 1
        continue
      self.applied[name] = spec
      c.calib_seq += 1
      c.calib_mode, changed = MODE_NAMES[mode], True
      if mode == "refine":
        c.refine_count += 1
      else:
        if mode == "reseat":
          c.reseat_count += 1
          c.calib_jump_unannounced += 1 if unannounced else 0
        self._side_reset(name)
    if changed:
      t_prev = getattr(core, "t_prev", None)
      if self.per_frame and t_prev is not None:                         # the replay log must not cross a calibration change (flush, counted)
        self.cal_floor_ns = max(self.cal_floor_ns, int(round(t_prev * 1e9)))
      if self.per_frame:                                                # the worker takes a new snapshot AFTER this change (the publisher reads only that one)
        self.snap_dirty = True
        self.changed_pending = True

  def _core_choice(self):
    """per-frame mode: the native core when its library has the per-frame entry points, else the Python reference (core_choice overrides)."""
    if not self.per_frame or self.core_choice:
      return self.core_choice
    try:
      from openpilot.starpilot.sidepod.track.native import NativePodTracker
      return "native" if NativePodTracker.has_timing() else "python"
    except Exception:
      return "python"

  def _own_car(self, spec, zone):
    entry = self.own_cars.get(spec.name)
    if entry is None or entry[0] is not spec or entry[1] is not zone:
      own = ownmask.filter_for_camera(spec, zone, self.body_outlines, "left" if spec.name.startswith("l") else "right")
      entry = self.own_cars[spec.name] = (spec, zone, own if own is not None else ownmask.for_camera(spec, zone))
    return entry[2]

  def _measurements(self, cyc, snap=None):
    """-> (Measurements, [Pending that went in]).  A frame is skipped (and counted) when its camera has no calibration, its
    detection part never arrived (no evidence about occupancy: it must not look like 'saw nothing'), or it cannot be converted.
    The lane part, when missing, is passed as None = 'no lane information from this camera' (the core reads [] as 'saw no lines')."""
    frames, used = [], []
    c = self.counters
    snap = snap or self.snap
    cams = snap.cams
    for pf in cyc.frames:
      _, cal = self._pod_of(pf.side)
      model = None if cal is None else cal.cameras.get(pf.cam)
      spec = cams.get(f"{pf.side[0]}{pf.cam}")
      if model is None or spec is None or not spec.usable or f"{pf.side[0]}{pf.cam}" not in self.applied:     # not trusted / not in the core: not fed
        c.refused_uncalibrated += 1
        continue
      if pf.det is None:
        c.incomplete_frames += 1
        continue
      bad0 = model.stats.malformed
      lane = pf.lane
      if lane is not None and not spec.lane_ok:        # None = 'no lane information', never [] = 'looked, saw no lines'
        lane = None
        self._lanes_withheld(pf.side)
      try:
        dets, lines = [], (None if lane is None else [])
        own, ignored = self._own_car(spec, snap.zone) if self.own_car_mask else None, 0
        body = own if isinstance(own, ownmask.OwnCarFilter) else None     # outline of this camera (else the version 1 rule, or nothing)
        ego, t_pic = self.last_ego, pf.mid_ns * 1e-9
        zone, against_free = snap.zone or self.zone_wanted, 0
        if len(pf.det.detections) > calibration_module.MAX_DETECTIONS or (lane is not None and len(lane.lines) > calibration_module.MAX_LINES):
          raise ValueError("more items than the protocol allows")
        for d in pf.det.detections:
          cls = CLASSES.get(enum_name(d.cls))
          if cls is None:                      # a class this daemon does not know is not a car
            raise ValueError("unknown class")
          kx, ky = list(d.kpX), list(d.kpY)
          det = model.convert_detection(cls, d.score, kx, ky, list(d.kpVisibility))
          if det is None:
            continue
          if body is not None:
            v = body.box(t_pic, cls, kx, ky, 0.0 if ego is None else ego.speed, 0.0 if ego is None else ego.yaw_rate)
            level = v.level        # a PARTIAL box a core takes still cannot start a track: it counts against `free` either way
            against_free += ownmask.evidence_against_free(body, cls, d.score, kx, ky, v.reason, pf.side, zone)
            if level == ownmask.OWN or (level == ownmask.PARTIAL and not self.core_takes_partial):
              ignored += 1
              continue
            det.own = level
          elif own is not None and own.ignores(cls, kx, ky):
            against_free += ownmask.evidence_against_free(own, cls, d.score, kx, ky, None, pf.side, zone)
            ignored += 1       # on our own car: it feeds no track
            continue
          dets.append(det)
        if model.stats.malformed > bad0:      # a detection that cannot be read is not 'nothing seen': the whole frame is no evidence
          c.malformed += model.stats.malformed - bad0
          continue
        if lane is not None:
          for ln in lane.lines:
            kind = {"lane": 0, "roadEdge": 1}.get(enum_name(ln.kind))
            if kind is None:
              raise ValueError("unknown line kind")
            xs, ys = list(ln.xs), list(ln.ys)
            if body is None or len(xs) != len(ys) or not all(map(math.isfinite, xs + ys)):    # the converter counts a malformed line
              lines += model.convert_line(kind, ln.score, xs, ys)
              continue
            for piece in body.line(xs, ys):      # cut where it enters our body
              lines += model.convert_line(kind, ln.score, [xs[i] for i in piece], [ys[i] for i in piece])
          if model.stats.malformed > bad0:    # likewise for the lines: no lane information instead of 'no lines'
            lines = None
        g = self._gravity(pf.side, pf.cam, pf.mid_ns, model)
      except Exception:      # one unreadable frame is dropped and counted; the camera then goes stale if it keeps happening
        c.malformed += 1
        continue
      c.malformed += model.stats.malformed - bad0
      if ignored:
        c.own_car_ignored[SIDES.index(pf.side) * 2 + pf.cam] += ignored
      self.withheld_ns[pf.side].extend([pf.mid_ns] * against_free)
      self.gravity_cams[f"{pf.side[0]}{pf.cam}"] = g is not None
      frames.append(CameraFrame(f"{pf.side[0]}{pf.cam}", pf.mid_ns * 1e-9, dets, lines, gravity_cam=g))
      used.append(pf)
    return Measurements(frames, cyc.comma), used

  def process_one(self):
    """run the oldest waiting cycle through the core (worker thread).  -> True if a cycle was taken.
    Any exception on the way (core factory, measurement building, the step) is counted, drops the core and makes both sides
    `unknown` (fault) until a later cycle succeeds and the sides have warmed up again.
    Per-frame path: one waiting frame through `core.frame`; with none waiting, the slow path (`core.tick`) and the idle housekeeping."""
    if self.per_frame:
      taken = self._process_frame()
      self._snapshot_if_due()
      return taken
    with self.lock:
      if not self.cycles:
        return False
      cyc = self.cycles.popleft()
      gen = self.gen
      try:
        if not self._ensure_core():
          if cyc.frames:
            self.counters.dropped_cycles += 1        # nothing is calibrated: the cycle is lost, say so
          return True
        core = self.core
        snap = cyc.cal or self.snap
        self._sync_core(core, snap)
        meas, used = self._measurements(cyc, snap)
      except Exception:
        self._fault()
        return True
      if not used and cyc.frames:
        self.counters.dropped_cycles += 1
        return True
      ego = self.ego
      self.ego = []
    t0 = time.perf_counter()
    try:
      if self.compensate and hasattr(core, "set_out_ref"):
        try:
          core.set_out_ref(self._reference_ns(cyc) * 1e-9)
        except RuntimeError:       # a native library without podtrack_comp.h: no compensation (the output stays at the measurement time), not a fault
          self.compensate = False
      out = core.step(cyc.t_end_ns * 1e-9, meas, ego)
    except Exception:
      with self.lock:
        self._fault()
      return True
    ms = (time.perf_counter() - t0) * 1e3
    if self.world is not None and valid_output(out):
      try:
        out = self._apply_world(out, used, snap, cyc, ego)
      except Exception:
        with self.lock:
          self._fault()
        return True
    with self.lock:
      if gen != self.gen:        # the configuration changed while the core ran: the result belongs to a geometry that is gone
        return True
      if not valid_output(out):  # NaN / out-of-range from the core: never published; this cycle reads unknown (fault), the core is reset
        self._fault()
        return True
      self.faulted = False
      self.proc_ms.append(ms)
      self.counters.cycles += 1
      self.counters.used += len(used)
      self.output = out
      self.valid_ns = max(self.valid_ns, cyc.t_end_ns)
      self._note_sighting(out)
      self._after_output(out, cyc)
      for pf in used:
        self.last_ok_ns[pf.side] = pf.mid_ns
        prev = self.last_proc_ns[pf.side]
        self.last_proc_ns[pf.side] = pf.mid_ns if prev is None else max(prev, pf.mid_ns)
        k = (pf.side, pf.cam)
        self.last_cam_ns[k] = max(pf.mid_ns, self.last_cam_ns.get(k, 0))
      for t in out.tracks:
        if t.seen_by:
          self.last_seen[t.id] = cyc.t_end_ns
      alive = {t.id for t in out.tracks}
      for k in [k for k in self.last_seen if k not in alive]:
        del self.last_seen[k]
    return True

  def _reference_ns(self, cyc):
    """the reference time of the cycle's output (2.8): the newest frame's arrival stamp + T_PROC; an empty cycle repeats the last lead.  Never
    before the previous reference (the valid time is monotone); a lead outside 0..160 ms is clamped and counted by the core."""
    ref = cyc.t_rx_ns + T_PROC_NS if cyc.t_rx_ns else cyc.t_end_ns + self.last_lead_ns
    return max(ref, self.valid_ref_ns)

  def _after_output(self, out, cyc):
    """bookkeeping of a stored output: the reference time it is predicted to, the receive-to-ready time, the clamp counter."""
    t_ref = getattr(out, "t_ref", None)
    if self.compensate and t_ref is not None:
      self.valid_ref_ns = max(self.valid_ref_ns, int(round(t_ref * 1e9)))
      self.last_lead_ns = int(round(float(getattr(out, "lead_s", 0.0)) * 1e9))
    else:
      self.valid_ref_ns = max(self.valid_ref_ns, self.valid_ns)
    if cyc.t_rx_ns:
      ready = self.clock()
      self.rx_proc_ms.append(max(0.0, (ready - max(cyc.t_rx_ns, cyc.t_end_ns + self.budget_ns)) * 1e-6))
    try:
      cur = int(out.health.stats.get("comp_clamped", 0))
    except Exception:
      cur = self._clamped_prev
    self.clamped_total += cur - self._clamped_prev if cur >= self._clamped_prev else cur      # the core's counter restarts with a rebuilt core
    self._clamped_prev = cur
    self._note_bad_lines(out)

  def _note_bad_lines(self, out):
    """the core dropped an impossible lane / edge boundary (health stats lane_bad_lines / edge_bad_lines): one pod-log line, rate-limited; what
    happens inside the interval is added to the next line."""
    try:
      cur = sum(int(out.health.stats.get(k, 0)) for k in ("lane_bad_lines", "edge_bad_lines"))
    except Exception:
      return
    self._bad_unlogged += cur - self._bad_prev if cur >= self._bad_prev else cur      # as above: restarts with a rebuilt core
    self._bad_prev = cur
    if not self._bad_unlogged:
      return
    now = self.clock()
    if self._bad_log_ns is not None and now - self._bad_log_ns < BAD_LINE_LOG_NS:
      return
    from openpilot.starpilot.sidepod.podlog.log import podlog
    podlog.warning(f"tracker dropped {self._bad_unlogged} impossible lane / road-edge line(s)")
    self._bad_log_ns, self._bad_unlogged = now, 0

  # ---------------------------------------------------------------- the per-frame path
  def _drop_overload(self):
    """two frames of one camera waiting: the older one is dropped and counted (the newer one carries the position; the order of the camera's
    own frames is kept)."""
    seen = {}
    for pf in list(self.frame_q):
      k = (pf.side, pf.cam)
      old = seen.get(k)
      if old is not None:
        self.frame_q.remove(old if old.mid_ns <= pf.mid_ns else pf)
        self.counters.dropped_frames += 1
        seen[k] = pf if old.mid_ns <= pf.mid_ns else old
      else:
        seen[k] = pf

  def _process_frame(self):
    with self.lock:
      self._attach_late_lanes()
      if not self.frame_q:
        self._idle()
        return False
      self._drop_overload()
      pf = self.frame_q.popleft()
      gen = self.gen
      try:
        if not self._ensure_core():
          self.counters.dropped_frames += 1
          return True
        core = self.core
        self._sync_core(core, self.snap)
        if pf.mid_ns <= self.cal_floor_ns:        # queued before a calibration change that came before it was processed: not replayable across it
          self.counters.refused_calibration += 1
          return True
        meas, used = self._measurements(Cycle(0, 0, [pf], None))
      except Exception:
        self._fault()
        return True
      ego = self.ego
      self.ego = []
      now_s = max(self.now_ns, pf.first_ns) * 1e-9
    t0 = time.perf_counter()
    try:
      core.add_ego(ego)
      res = [core.frame(f, now_s) for f in meas.frames]
    except Exception:
      with self.lock:
        self._fault()
      return True
    ms = (time.perf_counter() - t0) * 1e3
    with self.lock:
      if gen != self.gen:
        return True
      self.faulted = False
      self.proc_ms.append(ms)
      self.latency_ms.append((self.clock() - pf.first_ns) * 1e-6)
      for r in res:
        if r is None:
          continue
        if not r.accepted:
          self.refused_core[r.reason] = self.refused_core.get(r.reason, 0) + 1
          if r.reason == "future":
            self.last_sync_refusal_ns[pf.side] = pf.first_ns          # clockFault: the side reads unsynced until a good frame follows
          continue
        self.counters.used += 1
        self.done_frames[pf.key] = (pf.side, pf.cam, pf.mid_ns)
        if len(self.done_frames) > 64:
          del self.done_frames[next(iter(self.done_frames))]
        self.last_ok_ns[pf.side] = pf.mid_ns
        prev = self.last_proc_ns[pf.side]
        self.last_proc_ns[pf.side] = pf.mid_ns if prev is None else max(prev, pf.mid_ns)
        k = (pf.side, pf.cam)
        self.last_cam_ns[k] = max(pf.mid_ns, self.last_cam_ns.get(k, 0))
        self.changed_pending = self.changed_pending or bool(r.changed)
        self.rx_last_ns = max(self.rx_last_ns, pf.first_ns)
        self.rx_unsnapped_ns = pf.first_ns if self.rx_unsnapped_ns is None else min(self.rx_unsnapped_ns, pf.first_ns)
      self._after_core(core)
    return True

  def _lanes_withheld(self, side):
    """count a lane part that the trackers do not get, and say so in the pod log at a low rate"""
    self.counters.lanes_withheld += 1
    now = self.clock()
    last = self._withheld_log_ns.get(side)
    if last is not None and now - last < LANES_WITHHELD_LOG_NS:
      return
    self._withheld_log_ns[side] = now
    from openpilot.starpilot.sidepod.podlog.log import podlog
    podlog.info(f"podtrackd: {side} pod is mounted outside its lane model's range: its lane lines are not used ({self.counters.lanes_withheld} so far)")

  def _attach_late_lanes(self):
    """the lane parts that came after their detections: attached to the frame while its bin is open (the slow path uses them; a verdict never
    waits for them)."""
    late, self.late_lanes = self.late_lanes, []
    for key, body in late:
      info = self.done_frames.get(key)
      core = self.core
      if info is None or core is None or not hasattr(core, "attach_lanes"):
        continue
      side, cam, mid = info
      _, cal = self._pod_of(side)
      model = None if cal is None else cal.cameras.get(cam)
      if model is None:
        continue
      spec = self.snap.cams.get(f"{side[0]}{cam}")
      if spec is not None and not spec.lane_ok:
        self._lanes_withheld(side)
        continue
      try:
        lines = []
        for ln in body.lines:
          kind = {"lane": 0, "roadEdge": 1}.get(enum_name(ln.kind))
          if kind is None:
            raise ValueError("unknown line kind")
          lines += model.convert_line(kind, ln.score, list(ln.xs), list(ln.ys))
        core.attach_lanes(f"{side[0]}{cam}", mid * 1e-9, lines)
      except Exception:
        self.counters.malformed += 1

  def _note_sighting(self, out):
    """per side, the time of the newest result in which an occupant of the zone was detected: what `_drop_core` remembers it by."""
    if out is None:       # refused as corrupt: the fault dropped the core and kept what the output before it showed (`_drop_core`)
      return
    for s in SIDES:
      zo = out.zones.get(s)
      if zo is None or not (zo.state == "occupied" or zo.unknown_reason == "hidden"):
        self.sighted_ns.pop(s, None)
      elif any(t.id in zo.occupying_ids and t.seen_by for t in out.tracks):
        self.sighted_ns[s] = self.valid_ns

  def _after_core(self, core):
    """the core's clock moved: the published time and the counters that depend on it."""
    t = getattr(core, "t_prev", None)
    if t is not None:
      self.valid_ns = max(self.valid_ns, int(round(t * 1e9)))
    self.snap_dirty = True                    # the worker takes the snapshot of the core's current state (`_snapshot_if_due`); build() never touches the core
    self.counters.cycles = getattr(core, "cycle", 0)

  def _idle(self):
    """no frame waiting: the slow path up to `now`, the heartbeat housekeeping, the young-generation collection."""
    core = self.core
    if core is not None and self.now_ns:
      try:
        self._sync_core(core, self.snap)          # a calibration change that arrives while no frame is waiting (pod removed, side swapped)
        res = core.tick(self.now_ns * 1e-9)
      except Exception:
        self._fault()
        return
      for _side, _zo, changed in res:
        self.changed_pending = self.changed_pending or bool(changed)
      self._after_core(core)
    if self.now_ns - self.last_gc_ns >= GC_PERIOD_NS and gc.isenabled() is False:
      self.last_gc_ns = self.now_ns
      gc.collect(0)
    if self.now_ns - self.last_gc1_ns >= GC1_PERIOD_NS and gc.isenabled() is False:
      self.last_gc1_ns = self.now_ns
      gc.collect(1)

  def _snapshot_if_due(self):
    """per-frame path, WORKER THREAD ONLY (the only thread that calls the core, so the core needs no lock of its own): after its frames the worker takes
    the (compensated) snapshot itself and stores it as the immutable `output` the publishing thread reads.  A burst of waiting frames is covered by
    one snapshot (at most SNAP_MAX_GAP_NS without one).  A verdict change seen since the last snapshot raises `publish_now` when this snapshot is stored."""
    with self.lock:
      if not self.snap_dirty or self.core is None:
        return
      now = self.now_ns
      gap = now - self.snap_mono_ns
      if not self.changed_pending and (gap < SNAP_MIN_GAP_NS or (self.frame_q and gap < SNAP_MAX_GAP_NS)):
        return
      self.snap_mono_ns = now
      self.snap_dirty = False
      try:
        out = self.per_frame_output()
      except Exception:
        self._fault()
        return
      self.output = out
      self._note_sighting(out)
      if self.changed_pending:
        self.changed_pending = False
        self.publish_now = True

  def per_frame_output(self):
    """the published state of the per-frame core: its snapshot with the newest verdict of each side (None before the first frame)."""
    core = self.core
    if core is None:
      return None
    if self.compensate and self.rx_last_ns and hasattr(core, "set_out_ref"):
      try:
        core.set_out_ref(max(self.rx_last_ns + T_PROC_NS, self.valid_ref_ns) * 1e-9)       # output only: the core predicts copies (docs 2.8)
      except RuntimeError:       # a native library without podtrack_comp.h: no compensation, not a fault
        self.compensate = False
    out = core.snapshot(debug=False)         # no debug structures on the publish path (tests and tools read them)
    if out is None:
      return None
    t_ref = getattr(out, "t_ref", None)
    comp = self.compensate and t_ref is not None
    if not comp:
      out.zones = dict(core.zone_last)      # the stored verdicts, at the core's time (a compensated snapshot carries its own, evaluated on the predicted footprints)
    if not valid_output(out, partial_zones=True):      # NaN / indefinite covariance / out-of-range from the core: never published, same rule as the cycle path
      self._fault()
      return None
    if comp:
      self.valid_ref_ns = max(self.valid_ref_ns, int(round(t_ref * 1e9)))
      self.last_lead_ns = int(round(float(getattr(out, "lead_s", 0.0)) * 1e9))
      # receive -> output ready, once per snapshot that holds new frames, from the arrival of the OLDEST of them (the frame that waited longest).
      # Measured from the newest arrival before, and on every snapshot: the idle-tick snapshots (no new frame) appended the age of the last
      # frame, growing in 20 ms steps while no frame came (the device run's p99 318 / max 338 ms after the replay ended), and a snapshot
      # covering several frames hid the wait of all but the newest.
      if self.rx_unsnapped_ns is not None:
        self.rx_proc_ms.append(max(0.0, (self.clock() - self.rx_unsnapped_ns) * 1e-6))
        self.rx_unsnapped_ns = None
      try:
        cur = int(out.health.stats.get("comp_clamped", 0))
      except Exception:
        cur = self._clamped_prev
      self.clamped_total += cur - self._clamped_prev if cur >= self._clamped_prev else cur
      self._clamped_prev = cur
    else:
      self.valid_ref_ns = max(self.valid_ref_ns, self.valid_ns)
    self._note_bad_lines(out)
    return out

  # ---------------------------------------------------------------- per-side state
  def side_reason(self, side, now_ns):
    """why `side` is unknown now, or None."""
    if self.worker_dead():       # nothing is being computed any more: every side is unknown
      return "fault"
    serial, cal = self._pod_of(side)
    if serial is None:
      return "disconnected"
    pod = self.link.get(serial)
    if self.link_ns is None or now_ns - self.link_ns > LINK_STALE_NS or pod is None or not pod["connected"]:
      return "disconnected"
    if cal is None:
      return "uncalibrated"
    if self.snap.side.get(side) is not None:          # the pod's calibration is not usable (status, confirmed side, mount band, field coverage of the zone)
      return self.snap.side[side]
    rec = self.pcal.get(serial)
    if rec is not None and now_ns - rec.rx_ns > CAL_STALE_NS:     # podcalibd is silent: its statement of trust is stale (frames and cameras stay)
      return "stale"
    if pod["state"] in (STATE_FAULT, STATE_UPDATE) or pod["fault"] & DETECTOR_FAULT_MASK:
      return "fault"
    if pod["sync_state"] not in VALID_SYNC or pod["bound"] > SYNC_BOUND_NS:
      return "unsynced"
    refused = self.last_sync_refusal_ns[side]
    if refused is not None and now_ns - refused <= STALE_NS and (self.last_ok_ns[side] is None or self.last_ok_ns[side] < refused):
      return "unsynced"
    if self.faulted or (self.ingest_error_ns is not None and 0 <= now_ns - self.ingest_error_ns <= INGEST_ERROR_NS):
      return "fault"
    if self.last_proc_ns[side] is None or (self.output is None and not self.per_frame) or (self.per_frame and not self.valid_ns):
      return "stale"
    if self.stale_cameras(side, now_ns) or self.silent_cameras(side, now_ns):      # every calibrated camera of the pod must be fresh: one dead
      return "stale"                                                              # camera leaves a blind sector
    if now_ns - self.valid_ns > self.valid_age_max_ns:                # the daemon itself is behind (liveness, wall clock)
      return "stale"
    if self.car_ns is None or now_ns - self.car_ns > STALE_NS:      # no speed, and with it no usable yaw-rate source
      return "ego"
    if self.yaw_source == YAW_CAR and self.car_yaw_dead:             # a yaw rate that is exactly 0 for seconds while driving is missing
      return "ego"
    return None

  def stale_cameras(self, side, now_ns=None):
    """cameras of `side` that must deliver (every camera of its calibration: a pod calibrated with one camera is expected to run
    only that one, and the zone logic of the core decides what one camera can cover) and whose newest processed frame lies more than
    STALE_GAP_NS of measurement time before the end of the last stepped window (TIMING A.5; `now_ns` is not used: the rule does not
    depend on the wall clock, the daemon's own liveness is the separate VALID_AGE_MAX test in side_reason)."""
    _, cal = self._pod_of(side)
    if cal is None:
      return []
    return [c for c in sorted(cal.cameras) if (side, c) not in self.last_cam_ns or self.valid_ns - self.last_cam_ns[(side, c)] > STALE_GAP_NS]

  # ---------------------------------------------------------------- publish
  def build(self, now_ns, msg=None):
    """-> a `podTracks` message (capnp builder from messaging.new_message) describing the state at `now_ns`."""
    from openpilot.cereal import messaging
    msg = msg or messaging.new_message("podTracks")
    with self.lock:
      self.publish_now = False          # this publication answers it (per frame: the worker raises it after storing a snapshot; the tick on silence)
      out = self.output
      reasons = self._update_sides(now_ns)
      # Event.valid: the message itself is trustworthy as a message = the daemon is healthy (worker alive, last cycle not faulted, no
      # handler failed just now).  It does NOT say the zones are known: that is each zone's `state` (unknown / free / occupied).
      msg.valid = bool(not self.worker_dead() and not self.faulted and
                       not (self.ingest_error_ns is not None and 0 <= now_ns - self.ingest_error_ns <= INGEST_ERROR_NS))
      p = msg.podTracks
      p.version = 1
      comp_on = self.compensate and out is not None and getattr(out, "t_ref", None) is not None
      p.validTimeNs = int(self.valid_ref_ns if comp_on else self.valid_ns)
      p.measTimeNs = int(self.valid_ns) if comp_on else 0
      fresh = [s for s in SIDES if reasons[s] is None]
      zone_out = {}
      for s in SIDES:
        reason = reasons[s]
        if reason is None and now_ns - self.ready_since[s] < WARMUP_S * 1e9:
          reason = "warmup"
        zo = out.zones.get(s) if out is not None else None
        guarded = bool(getattr(zo, "guarded", False))      # the core held back a `free`: every reason of ours comes first, its own last
        if reason is None and (zo is None or (zo.state == "unknown" and not guarded)):
          reason = zo.unknown_reason if zo is not None and zo.unknown_reason in ("hidden", "occluded", "noEvidence", "fault") else "warmup"
        state = "unknown" if reason is not None else "free" if guarded else zo.state
        if reason is None and state != "unknown":      # trust of the calibration (range) and of the data after an outage
          reason = self._trust_gate(s, state, zo, out, now_ns)
          state = "unknown" if reason is not None else state
        if state == "free" and self._withheld_block(s):
          state, reason = "unknown", WITHHELD_REASON
        sighted, state, reason = self._sight_gate(s, state, reason, zo, now_ns, int(p.validTimeNs))      # after the verdict: only `free` changes
        if guarded and state == "free":
          state, reason = "unknown", "unconfirmed"
        state = outward(state, reason, sighted)
        zone_out[s] = (state, reason, zo)
        (p.left if s == "left" else p.right).sight = sighted
      for s in SIDES:
        state, reason, zo = zone_out[s]
        zone = p.left if s == "left" else p.right
        zone.state = state
        zone.reason = reason or "none"
        zone.probability = float(zo.p_occupied) if state != "unknown" and zo is not None else 0.0
        zone.occupyingIds = [int(i) for i in zo.occupying_ids] if state != "unknown" and zo is not None else []
        prev = self.zone_since[s]
        if prev[0] != state:
          self.zone_since[s] = (state, now_ns)
        zone.sinceNs = int(self.zone_since[s][1])
        zone.verdictTimeNs = int(p.validTimeNs) if state != "unknown" else 0     # the time this verdict refers to
        cal = self._pod_of(s)[1]
        zone.calibrationMeasured = bool(cal is not None and cal.measured and self.snap.side.get(s) is None)     # unmeasured, or not : for inspection only
        self.last_measured[s] = bool(zone.calibrationMeasured)
      for s in SIDES:
        (p.left if s == "left" else p.right).rangeCoversZone = bool(self.snap.side.get(s) is None and self._range_covers(s))
      for s in SIDES:
        o = p.nearEdgeLeft if s == "left" else p.nearEdgeRight
        try:                                    # information only: its failure must not reach the zones (build_safe would fault both sides)
          self._fill_near(o, out, s, reasons[s], now_ns, (int(p.validTimeNs) - int(p.measTimeNs)) * 1e-9 if comp_on else 0.0)
        except Exception:
          self._withhold_near(o)
        if o.reason == "badValue":
          self._note_near(s)
      fill = out if fresh else None            # filled after the lock is released (they read `out` only: immutable, the worker stores a new one)
      last_seen = dict(self.last_seen)
      h = p.health
      c = self.counters
      h.measurementsUsed, h.refusedSyncBound, h.refusedAge = c.used, c.refused_sync_bound, c.refused_age
      h.refusedUnsynced, h.refusedLate, h.droppedCycles = c.refused_unsynced, c.refused_late, c.dropped_cycles
      h.refusedUncalibrated, h.coreErrors, h.workerErrors = c.refused_uncalibrated, c.core_errors, c.worker_errors
      h.malformedItems, h.incompleteFrames, h.egoRefused = c.malformed, c.incomplete_frames, c.ego_refused
      cals = [self._pod_of(s)[1] for s in SIDES]
      h.staleCameraMask = sum(1 << (i * 2 + cam) for i, s in enumerate(SIDES)
                              for cam in set(self.stale_cameras(s, now_ns)) | set(self.silent_cameras(s, now_ns)))
      h.nonMeasuredMask = sum(1 << i for i, cal in enumerate(cals) if cal is not None and not cal.measured)
      h.rejectedCalibrationMask = sum(1 << i for i, s in enumerate(SIDES) if s in self.cal_reject)
      h.reorderDelayMs = self.budget_ns * 1e-6                          # the latency budget in use (TIMING A.6)
      h.refusedLateByCamera = [int(v) for v in c.refused_late_by_cam]
      h.lateCameraMask = self.late_camera_mask(now_ns)
      h.droppedFrames = c.dropped_frames
      hp = self._health_percentiles(now_ns)
      h.photonToRxMsP50, h.photonToRxMsP99, h.latencyOverMask = list(hp[0]), list(hp[1]), hp[2]
      rp = hp[3]
      h.procRxMsP99 = rp
      h.procOver = bool(rp > comp_module.T_PROC_S * 1e3)
      h.compClamped = int(self.clamped_total)
      st = out.health.stats if out is not None else {}
      nb = [float(st.get(f"xpod_n_{b}", 0.0)) for b in range(5)]
      h.crossPodN = [int(v) for v in nb]
      h.crossPodMeanM = [float(st.get(f"xpod_r_{b}", 0.0)) / v if v > 0 else 0.0 for b, v in enumerate(nb)]
      h.calibrationSeq, h.calibrationTimeNs, h.reseatCount = c.calib_seq, max(0, c.calib_time_ns), c.reseat_count
      h.refineCount, h.calibRejected, h.calibJumpUnannounced = c.refine_count, c.calib_rejected, c.calib_jump_unannounced
      h.lastCalibMode, h.refusedCalibration = c.calib_mode, c.refused_calibration
      h.coverageFailMask = sum(1 << i for i, s in enumerate(SIDES) if s in self.snap.cov_fail)
      h.zoneSource = self.zone_source
      h.persistedCarUnreadable = int(self.persisted_car_unreadable)
      h.ownCarIgnoredByCamera = [int(v) for v in c.own_car_ignored]
      h.cycleMs = float(self.proc_ms[-1]) if self.proc_ms else 0.0
      h.processMsP50, h.processMsP99 = hp[4], hp[5]
      h.podsUsed = sum(1 << i for i, s in enumerate(SIDES) if reasons[s] is None)
      h.leftAgeMs = -1.0 if self.last_proc_ns["left"] is None else (now_ns - self.last_proc_ns["left"]) * 1e-6
      h.rightAgeMs = -1.0 if self.last_proc_ns["right"] is None else (now_ns - self.last_proc_ns["right"]) * 1e-6
      h.backlogCycles = len(self.cycles)
      h.core = 1 if self.core_name == "native" else 0
      gyro_fresh = self.gyro_ns is not None and now_ns - self.gyro_ns <= GYRO_STALE_NS and self.gyro_trusted
      car_fresh = self.car_ns is not None and now_ns - self.car_ns <= STALE_NS
      h.yawSource = YAW_GYRO if gyro_fresh else (YAW_CAR if car_fresh else YAW_NONE)
      h.yawBiasRadS = float(self.bias or 0.0)
      h.mountIdentity = bool(h.yawSource == YAW_GYRO and not self.mount_valid)
      names = [f"{s[0]}{c}" for s in SIDES for c in (0, 1)]
      h.gravityMask = sum(1 << i for i, n in enumerate(names) if self.gravity_cams.get(n))
    if fill is not None:
      self._fill_tracks(p, fill, last_seen)
    else:
      p.init("tracks", 0)
    self._fill_lanes(p, fill)
    return msg

  def _health_percentiles(self, now_ns):
    """-> (photon P50 per camera, photon P99 per camera, over-budget mask, rx-to-ready P99, process P50, process P99), recomputed at most once per
    HEALTH_PERIOD_NS (`now_ns`: the publication's clock) and reused in between; the photon P99 is computed once per camera.  Lock held."""
    c = getattr(self, "_hp", None)
    if c is not None and 0 <= now_ns - c[0] < HEALTH_PERIOD_NS:
      return c[1]
    p50, p99, mask = [], [], 0
    for i, r in enumerate(self.photon_ms):
      if r:
        a, b = np.percentile(r, [50, 99])
        p50.append(float(a))
        p99.append(float(b))
        if b > PHOTON_BUDGET_MS:
          mask |= 1 << i
      else:
        p50.append(-1.0)
        p99.append(-1.0)
    rp = float(np.percentile(self.rx_proc_ms, 99)) if self.rx_proc_ms else 0.0
    pm = list(self.proc_ms)
    a50, a99 = (float(v) for v in np.percentile(pm, [50, 99])) if pm else (0.0, 0.0)
    res = (p50, p99, mask, rp, a50, a99)
    self._hp = (now_ns, res)
    return res

  def _update_sides(self, now_ns):
    """per-side reasons; the warm-up clock starts when a side becomes usable and restarts every time it stops being usable.
    Called from tick() as well as build(), so the warm-up does not depend on how often podTracks is published."""
    reasons = {s: self.side_reason(s, now_ns) for s in SIDES}
    for s in SIDES:
      r = reasons[s]
      if r is not None:
        if self.ready_since[s] is not None and r in LINK_REASONS:      # usable until now, the data stopped: an outage, the core and its tracks stay
          self.hold_since[s] = now_ns
        elif r not in LINK_REASONS:
          self.hold_since[s] = None
        self.ready_since[s] = None
      elif self.ready_since[s] is None:
        h = self.hold_since[s]
        if h is not None and now_ns - h <= LINK_HOLD_S * 1e9:          # back within the hold: no warm-up; `free` waits for FREE_CONFIRM_S of fresh frames
          self.ready_since[s] = now_ns - int(WARMUP_S * 1e9)
          self.free_from[s] = now_ns + int(FREE_CONFIRM_S * 1e9)
        else:
          self.ready_since[s] = now_ns
        self.hold_since[s] = None
    return reasons

  def _withheld_block(self, side):
    """True while the own-car filter has withheld enough boxes that reach into the zone of `side` (`ownmask.evidence_against_free`) in the
    last WITHHELD_WINDOW_S of measurement time.  The side then may not read `free`.  It is no proof of a vehicle, so never `occupied`, and
    nothing is held: it ends with the boxes."""
    since = self.valid_ns - int(ownmask.WITHHELD_WINDOW_S * 1e9)
    return sum(t > since for t in self.withheld_ns[side]) >= ownmask.WITHHELD_BOXES

  def _sight_gate(self, side, state, reason, zo, now_ns, ref_ns):
    """-> (sight, state, reason).  `free` without a view (or too soon after a road user vanished in the zone) reads unknown/noView; so does a
    `noEvidence` or `occluded` when a camera is not shown to see.  `occupied` and every other reason pass untouched."""
    core = getattr(zo, "vanished_t", None)
    known = (None if core is None else int(core * 1e9), self.carried_ns.get(side))
    gone = max((t for t in known if t is not None and t > self.spent_ns.get(side, -1)), default=None)
    _, cal = self._pod_of(side)
    cams = sorted(cal.cameras) if cal is not None else []
    outside = any(sp.side == side and not sp.lane_ok for sp in self.snap.cams.values())       # `laneMount`: anything but inRange / notJudged
    sighted, withheld = self.sight.withholds_free(side, cams, now_ns, ref_ns, gone, outside)
    if gone is not None and not withheld:       # waited out: one odd picture later must not start the wait again
      self.spent_ns[side], gone = gone, None
    if gone is None:
      self.vanished_ns.pop(side, None)
    else:
      self.vanished_ns[side] = gone
    if (state == "free" and withheld) or (state == "unknown" and reason in ("noEvidence", "occluded") and sighted == sight.NONE):
      return sighted, "unknown", NO_VIEW_REASON
    return sighted, state, reason

  def _trust_gate(self, side, state, zo, out, now_ns):
    """-> a reason when a verdict of a usable side may not be published: `free` right after an outage (not yet confirmed by fresh frames), `free`
    when a camera's trusted range does not reach the whole part of the zone it covers, `occupied` when every occupying track lies beyond the range
    of the camera that covers it.  Else None."""
    if state == "free" and now_ns < self.free_from[side]:
      return "warmup"
    specs = [sp for sp in self.snap.cams.values() if sp.side == side and sp.usable]
    if not any(sp.trusted is not None for sp in specs):
      return None
    if state == "free":
      return None if self._range_covers(side) else "uncalibrated"
    ids = set(zo.occupying_ids) if zo is not None else set()
    near = [t for t in (out.tracks if out is not None else ()) if t.id in ids]
    if near and all(self._beyond_range(t.x, t.y, specs) for t in near):
      return "uncalibrated"
    return None

  def _range_covers(self, side):
    """the ONE range condition of a side: every usable camera has no range limit or a trusted range that reaches the whole part of the zone it
    covers.  `free` needs it (`_trust_gate`) and it is published as `zone.rangeCoversZone` (the pod icon is green only while it holds)."""
    specs = [sp for sp in self.snap.cams.values() if sp.side == side and sp.usable]
    return bool(specs) and not any(sp.trusted is not None and sp.reach_m > sp.trusted for sp in specs)

  @staticmethod
  def _beyond_range(x, y, specs):
    """a ground point farther from the camera that covers it (forward-role: ahead of it, else rear-role) than that camera's trusted range."""
    for sp in specs:
      if sp.forward == (x >= sp.xy[0]) and (sp.trusted is None or math.hypot(x - sp.xy[0], y - sp.xy[1]) <= sp.trusted):
        return False
    return True

  def _fill_tracks(self, p, out, last_seen=None):
    last_seen = self.last_seen if last_seen is None else last_seen
    tr = p.init("tracks", len(out.tracks))
    for t, o in zip(out.tracks, tr, strict=True):
      o.id = int(t.id)
      probs = [0.0] * 5
      for k, v in t.class_probs.items():
        if 0 <= int(k) < 5:
          probs[int(k)] = float(v)
      o.classProbs = probs
      o.existence, o.x, o.y, o.heading = float(t.p_exist), float(t.x), float(t.y), float(t.heading)
      o.length, o.width, o.speed = float(t.length), float(t.width), float(t.speed)
      cov = np.zeros((4, 4))
      cov[:3, :3] = np.asarray(t.cov)[:3, :3]
      pc = np.asarray(t.point_cov)
      v = np.asarray(t.point)[2:4]
      sp = math.hypot(*v)
      cov[3, 3] = float(v @ pc[2:4, 2:4] @ v / sp ** 2) if sp > 0.5 else float(np.trace(pc[2:4, 2:4]) / 2)   # variance of the speed
      o.covariance = [float(x) for x in cov.ravel()]
      o.nearestX, o.nearestY = float(t.nearest[0]), float(t.nearest[1])
      px, py = float(t.point[0]), float(t.point[1])
      inconsistent = math.hypot(float(t.x) - px, float(t.y) - py) > max(2.0, 0.15 * math.hypot(px, py))     # point and rectangle states disagree
      withheld = bool(getattr(t, "rect_withheld", False))     # publish-time gate P: the track is published from its point state only
      o.flags = ((1 if t.state == "coasting" else 0) | (2 if t.cls == 4 else 0) | (4 if t.age <= 3 and t.state == "confirmed" else 0)
                 | (8 if inconsistent or withheld else 0) | (16 if self._track_beyond(float(t.x), float(t.y)) else 0))
      mask = 0
      for name in t.seen_by:
        mask |= 1 << ((0 if name[0] == "l" else 1) * 2 + int(name[1]))
      o.seenByMask = mask
      o.lastMeasurementNs = int(last_seen.get(t.id, 0))
      comp = getattr(t, "comp", None)
      o.comp = [float(v) for v in comp] if comp is not None else []

  def _withhold_near(self, o):
    """not known, whatever a failed filling had already written."""
    o.valid = False
    o.reason, o.source = "badValue", "none"
    o.dist = o.sigma = o.xFrom = o.xTo = o.age = 0.0
    o.id = o.pictures = 0

  def _note_near(self, side):
    """a near-edge value was withheld as unusable: one pod-log line per interval, with the count."""
    self.near_errors += 1
    try:
      now = self.clock()
      if self._near_log_ns is not None and now - self._near_log_ns < BAD_LINE_LOG_NS:
        return
      from openpilot.starpilot.sidepod.podlog.log import podlog
      podlog.warning(f"near-edge value withheld ({side} side, {self.near_errors} so far); the zones are not affected")
      self._near_log_ns = now
    except Exception:
      pass

  def _fill_near(self, o, out, side, reason, now_ns, lead_s):
    """the near-edge signal of one side (information only, track/nearedge.py).  Not known / noData while the side's data cannot be used (the same
    health reasons and warm-up as the zone; the zone's vehicle reasons do not apply); a value that cannot be true is withheld."""
    e = None
    if reason is None and now_ns - self.ready_since[side] >= WARMUP_S * 1e9 and out is not None:
      e = (getattr(out, "near", None) or {}).get(side)
    if e is None:
      e = nearedge.NearEdgeOut()
    zone = self.applied_zone or self.zone_wanted
    e = nearedge.sanitize(e, zone.ego_rear, zone.ego_front)
    o.valid = bool(e.valid)
    o.reason = e.reason
    o.source = e.source
    o.pictures = int(e.pictures)
    if e.valid:
      o.dist, o.sigma, o.xFrom, o.xTo = float(e.dist), float(e.sigma), float(e.x_from), float(e.x_to)
      o.age, o.id = float(e.age + max(0.0, lead_s)), int(e.id)

  def _track_beyond(self, x, y):
    """flag bit 4: the track lies beyond the trusted range of the camera that covers it (published, and not counted by the zone)."""
    specs = [sp for sp in self.snap.cams.values() if sp.side == ("left" if y >= 0 else "right") and sp.usable]
    return any(sp.trusted is not None for sp in specs) and self._beyond_range(x, y, specs)

  def _fill_lanes(self, p, out):
    xs = np.arange(-20.0, 40.0 + 1e-6, 1.0)
    p.laneStationsM = [float(x) for x in xs]
    items = [] if out is None else [(b, 0) for b in out.lanes] + [(b, 1) for b in out.edges]
    lb = p.init("laneBoundaries", len(items))
    for i, ((b, kind), o) in enumerate(zip(items, lb, strict=True)):
      o.id = i
      o.kind = "lane" if kind == 0 else "roadEdge"
      known = np.asarray(b.known, bool)
      o.existence = float(known.mean())
      o.y = [float(y) if k else float("nan") for y, k in zip(b.y, known, strict=True)]
      o.variance = [float(v) for v in b.var]

  # ---------------------------------------------------------------- main-loop pieces (each one never raises)
  def dispatch(self, name, msg, now_ns):
    self.ingest(getattr(self, HANDLERS[name]), msg, now_ns)

  def safe_tick(self, now_ns):
    try:
      self.tick(now_ns)
    except Exception:
      self.worker_error()

  def poll_preferences(self, read):
    """the 1 s preference poll: a new document swaps the configuration, an unchanged one re-reads the calibration files; a failure
    keeps the running configuration (counted as malformed) and the next poll tries again."""
    try:
      prefs = read()
      if prefs != self.prefs:
        self.set_preferences(prefs)
      else:
        self.reload_calibrations()
    except Exception:
      with self.lock:
        self.counters.malformed += 1

  def build_safe(self, now_ns):
    """`build`, but never raising: a failure publishes both sides unknown / fault (the loop keeps its 20 Hz)."""
    try:
      return self.build(now_ns)
    except Exception:
      with self.lock:
        self.counters.worker_errors += 1
      from openpilot.cereal import messaging
      msg = messaging.new_message("podTracks")
      msg.valid = False
      msg.podTracks.version = 1
      for side, z in (("left", msg.podTracks.left), ("right", msg.podTracks.right)):
        z.state, z.reason = "unknown", "fault"
        z.calibrationMeasured = self.last_measured[side]       # a fault must not read as "this side never had a pod": the block stays
      return msg


# ---------------------------------------------------------------- process entry
HANDLERS = {"podDetections": "on_detections", "podLanes": "on_lanes", "podLinkState": "on_link_state", "podImu": "on_imu",
            "carState": "on_car_state", "carParams": "on_car_params", "gyroscope": "on_gyro", "extrinsicsCalibration": "on_extrinsics", "modelV2": "on_model",
            "podCalibration": "on_pod_calibration"}


def _worker(daemon, stop):
  while not stop.is_set():
    try:
      busy = daemon.process_one()
    except Exception:        # never let the thread die silently: count it, both sides go unknown, keep going
      daemon.worker_error()
      busy = False
    if not busy:
      time.sleep(0.002)


PER_FRAME_DEFAULT = False      # OFF until the native core has the per-frame path (the Python core is too slow on the comma)


def per_frame_enabled(env):
  """the process's per-frame switch: PODTRACKD_PER_FRAME=1 / 0 overrides PER_FRAME_DEFAULT."""
  v = (dev_environ() if env is os.environ else env).get("PODTRACKD_PER_FRAME")      # a release ignores the process environment
  return PER_FRAME_DEFAULT if v is None else v == "1"


def load_body_outlines(directory):
  """-> `ownmask.Outlines` from the calibration folder, or None (the version 1 rule).  Never raises; logs one line saying which outline is
  active.  The file is optional calibration data: whatever it holds, it must not stop the daemon."""
  from openpilot.starpilot.sidepod.podlog.log import podlog
  try:
    outlines = ownmask.load_outlines(os.path.join(directory, ownmask.OUTLINE_FILE))
  except FileNotFoundError:
    podlog.info("podtrackd: own-car outline: none (no file)")
    return None
  except Exception as e:
    podlog.warning("podtrackd: own-car outline: none (file refused: %.160s)", f"{type(e).__name__}: {e}")
    return None
  views = ", ".join(sorted(f"{o.side} {o.view}" for o in outlines.views.values()))
  podlog.info("podtrackd: own-car outline: %s", f"active for {views}" if views else "none (file lists no view)")
  return outlines


def main():  # pragma: no cover - needs sockets
  from openpilot.cereal import messaging
  from openpilot.common.params import Params
  params = Params()
  try:
    prefs = preferences_module.effective(params)
  except Exception:
    prefs = preferences_module.Preferences()
  per_frame = per_frame_enabled(dev_environ())
  daemon = PodTrackDaemon(prefs, per_frame=per_frame, compensate=dev_env(COMP_ENV, "1") != "0")
  daemon.own_car_mask = dev_env(OWNCAR_ENV, "1") != "0"
  if not daemon.sight.strict:
    from openpilot.starpilot.sidepod.podlog.log import podlog
    podlog.warning(SIGHT_WARNING)
  daemon.set_tracker_mode(dev_env("PODTRACKD_TRACKER", "old"))
  daemon.body_outlines = load_body_outlines(daemon.directory)
  daemon.load_persisted_car(params)
  stopped = []      # the signal only sets this: an exception raised inside a failing capnp read crashes pycapnp 2.1.0
  for sig in (signal.SIGINT, signal.SIGTERM):
    signal.signal(sig, lambda signum, frame: stopped.append(signum))
  if per_frame:        # no cyclic garbage collection in the frame path: everything built so far is frozen, the idle part collects the young generation
    gc.collect()
    gc.freeze()
    gc.disable()
  socks = {n: messaging.sub_sock(n, conflate=False) for n in HANDLERS}
  pm = messaging.PubMaster(["podTracks"])
  stop = threading.Event()
  daemon.worker = threading.Thread(target=_worker, args=(daemon, stop), daemon=True)
  daemon.worker.start()
  next_pub = next_publish_ns(daemon.clock(), daemon.publish_phase_ns)     # phase-locked to the window grid (TIMING A.4)
  next_pref = time.monotonic()
  try:
    _serve(daemon, stopped, socks, pm, params, next_pub, next_pref, per_frame)
  finally:                 # every way out, an exception too: the shadow tracker's process is ended (and killed when it does not answer)
    daemon.stop_tracker()
  stop.set()
  daemon.worker.join(1.0)
  from openpilot.starpilot.sidepod.podlog.log import podlog
  podlog.info(f"podtrackd stopped by signal {stopped[0]}")


def _serve(daemon, stopped, socks, pm, params, next_pub, next_pref, per_frame):  # pragma: no cover - needs sockets
  """the main loop: until a stop signal."""
  from openpilot.cereal import messaging
  while not stopped:
    daemon.refresh_clock_offset()
    now = daemon.clock()
    for n, s in socks.items():
      for m in messaging.drain_sock(s):
        daemon.dispatch(n, m, now)
    daemon.safe_tick(now)
    if daemon.worker_dead():
      # a worker that died anyway (not an Exception: those are counted and survived): publish unknown once, then exit and let
      # the manager restart a clean process (state, warm-up); restarting only the thread would hide whatever killed it
      pm.send("podTracks", daemon.build_safe(now))
      raise SystemExit("podtrackd: worker thread died")
    if now >= next_pub or daemon.publish_now:       # the grid is the heartbeat; a changed verdict is published at once
      next_pub = next_publish_ns(now, daemon.publish_phase_ns)          # an overrun pass skips to the next instant of the grid
      pm.send("podTracks", daemon.build_safe(now))
    if time.monotonic() >= next_pref:
      next_pref = time.monotonic() + PREFERENCES_PERIOD_S
      daemon.poll_preferences(lambda: preferences_module.effective(params))
    time.sleep(0.001 if per_frame else 0.003)


if __name__ == "__main__":
  main()
