"""podtrackd: feeds the side-pod measurements through the tracker core and publishes `podTracks` (design 7.4).

Data path
  podDetections / podLanes (drained, never latest-only) -> per-frame join (pod, cam, frameId) -> refusal rules -> reorder buffer
  in measurement time (`midExposureNs`) -> cycles -> core worker thread -> last output;
  the 20 Hz publisher (main thread) turns the last output plus the per-side health into `podTracks`.

Cycle definition (PROVISIONAL, a tracker-design decision for the owner)
  The research stepped the tracker once per synchronised PandaSet frame: 10 Hz, five cameras, `end_frame(0.1)` once per step.
  Here one cycle = one CYCLE_S (0.100 s) window on the measurement-time grid; every camera frame whose mid-exposure falls in the
  window (about 8: two pods x two cameras x two frames, unsynchronised) goes into ONE `PodTracker.step`, which predicts and
  updates per frame in time order (as the research did inside a frame) and runs `end_frame` once.  This keeps the units the
  parameters were tuned in (N_CONFIRM = 3 cycles = 0.3 s, TENT_MAX_MISS, the 0.1 s existence step, the lane-state confirm of 3
  cycles) but strains: (a) a camera contributes two frames per cycle where the research gave one, so a track can collect two
  updates from one camera inside a cycle (counted as one hit); (b) the output is up to CYCLE_S + REORDER_S late; (c) the
  research had five cameras with overlapping views, here four.  CYCLE_S = 0.050 would halve the latency but halve the
  confirmation time (150 ms) and the tentative-miss budget; not chosen because it retunes in effect.
Overload: cycles wait in a queue of at most MAX_BACKLOG; when the core is behind the OLDEST waiting cycles are dropped whole and
  counted (`droppedCycles`).  The publisher keeps its 20 Hz; `validTimeNs` is the time of the last processed measurement set; a
  side whose newest processed measurement is older than the stale rule is `unknown` (stale).
"""
# ruff: noqa: C408
from collections import defaultdict, deque
from dataclasses import dataclass
from bisect import bisect_right
import math
import os
import threading
import time

import numpy as np

from openpilot.common.transformations.orientation import rot_from_euler
from openpilot.starpilot.sidepod import calibration as calibration_module
from openpilot.starpilot.sidepod import preferences as preferences_module
from openpilot.starpilot.sidepod.track import CameraFrame, CommaLanes, EgoSample, Measurements, PodTracker, TrackerConfig

# ---- constants (provisional ones are marked)
REORDER_S = 0.060          # PROVISIONAL: initial reorder window, to be set from the measured p99 arrival spread (E2)
CYCLE_S = 0.100            # PROVISIONAL: one tracker step per window of this length (see module docstring)
MAX_BACKLOG = 2            # cycles waiting for the core; more -> the oldest are dropped whole
PUBLISH_PERIOD_NS = 50_000_000
SYNC_BOUND_NS = 5_000_000
EXPECTED_PERIOD_NS = 50_000_000                         # one camera: 20 Hz
STALE_NS = max(300_000_000, 3 * EXPECTED_PERIOD_NS)     # stale rule of 7.4 (measurement age, side freshness)
LINK_STALE_NS = 1_500_000_000                           # podLinkState is 2 Hz
FUTURE_NS = 50_000_000
WARMUP_S = 0.5
DETECTOR_FAULT_MASK = 0x17                              # fault bits 0 cam0, 1 cam1, 2 ISP, 4 NPU / model
CLASSES = {"car": 0, "largeVehicle": 1, "rider": 2, "pedestrian": 3, "parkedTwoWheeler": 4}
SIDES = ("left", "right")
VALID_SYNC = ("locked", "holdover")
STATE_FAULT, STATE_UPDATE, STATE_ACTIVE = "fault", "update", "active"
STATION_COUNT = 61
PREFERENCES_PERIOD_S = 1.0
GYRO_STALE_NS = 200_000_000                             # gyroscope is ~104 Hz
BIAS_ALPHA = 0.0005                                     # per gyro sample at standstill: time constant ~19 s at 104 Hz
BIAS_GATE = 0.05                                        # rad/s: a standstill sample farther than this from the bias is not bias
IMU_STALE_NS = 200_000_000                              # podImu gravity older than this at the frame time -> no IMU prior
IMU_TAU_S = 0.05                                        # accel low-pass (the core itself subtracts a window mean, see pod_tracker)
YAW_NONE, YAW_GYRO, YAW_CAR = 0, 1, 2


def boot_ns():
  try:
    return time.clock_gettime_ns(time.CLOCK_BOOTTIME)
  except AttributeError:  # not Linux
    return time.monotonic_ns()


# ---------------------------------------------------------------- core factory
def make_core(config, calibs, which=None):
  """-> (core, name).  `which`: 'python', 'native' or 'auto' (default; env PODTRACKD_CORE overrides when `which` is None).
  The native core (track/native, ctypes) is used when its library is present and importable, else the Python reference."""
  which = which or os.environ.get("PODTRACKD_CORE", "auto")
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


@dataclass
class Counters:
  used: int = 0
  refused_sync_bound: int = 0
  refused_age: int = 0
  refused_unsynced: int = 0
  refused_late: int = 0
  refused_uncalibrated: int = 0
  dropped_cycles: int = 0
  core_errors: int = 0
  cycles: int = 0


class PodTrackDaemon:
  def __init__(self, prefs=None, load_calibration=None, core=None, core_factory=None, config=None, clock=boot_ns, directory=preferences_module.CALIBRATION_DIR):
    self.prefs = prefs or preferences_module.Preferences()
    self.config = config or TrackerConfig()
    self.core_choice = core
    self.make_core = core_factory or make_core
    self.clock = clock
    self.directory = directory
    self.load_calibration = load_calibration or (lambda name, serial: calibration_module.load(name, serial, self.directory))
    self.lock = threading.RLock()
    self.cals = {}                   # side -> PodCalibration | None
    self.core = None
    self.core_name = "python"
    self.core_cams = ()
    self.pending = {}
    self.released = {}               # key -> expiry ns (late-part detection)
    self.ready = []                  # released Pending not yet in a cycle
    self.cycles = deque()
    self.last_window = None
    self.counters = Counters()
    self.link = {}                   # serial -> dict(connected, state, fault, sync_state, bound)
    self.link_ns = None
    self.ego = []                    # EgoSample not yet given to the core
    self.model = None                # (logMonoTime, CommaLanes)
    self.output = None
    self.valid_ns = 0
    self.last_proc_ns = dict.fromkeys(SIDES)
    self.last_sync_refusal_ns = dict.fromkeys(SIDES)
    self.last_ok_ns = dict.fromkeys(SIDES)
    self.ready_since = dict.fromkeys(SIDES)
    self.zone_since = dict.fromkeys(SIDES, (None, None, 0))
    self.proc_ms = deque(maxlen=100)
    self.last_seen = {}
    self.seq = 0
    self.car_ns = None               # arrival of the newest carState
    self.standstill = False
    self.gyro_ns, self.gyro_yaw = None, 0.0   # newest gyro yaw rate (left positive, vehicle frame, bias NOT removed)
    self.bias = None                 # gyro yaw bias, rad/s, estimated at standstill; None until the first standstill sample
    self.calib_from_device = np.eye(3)
    self.mount_valid = False
    self.yaw_source = YAW_NONE
    self.imu = {s: ([], []) for s in SIDES}   # side -> (times ns, unit gravity vectors in the IMU frame)
    self.imu_filt = dict.fromkeys(SIDES)
    self.gravity_cams = {}           # camera name -> True when the last frame of it had gravity
    self.set_preferences(self.prefs)

  # ---------------------------------------------------------------- configuration
  def set_preferences(self, prefs):
    with self.lock:
      self.prefs = prefs
      self.cals = {}
      for serial, entry in prefs.pods:
        cal = self.load_calibration(entry.calibration, serial) if entry.calibration else None
        self.cals[entry.side] = (serial, cal)

  def _pod_of(self, side):
    serial, cal = self.cals.get(side, (None, None))
    return serial, cal

  # ---------------------------------------------------------------- ingest
  def on_link_state(self, msg, now_ns):
    with self.lock:
      self.link_ns = now_ns
      link = {}
      for p in msg.podLinkState.pods:
        link[str(p.serial)] = dict(connected=bool(p.connected), state=str(p.state), fault=int(p.faultBits), sync_state=str(p.sync.state),
                                   bound=int(p.sync.boundNs))
      self.link = link

  def on_extrinsics(self, msg):
    """device -> calibrated (x forward, y right, z down) frame from the comma's calibration; identity until valid (flagged)."""
    e = msg.extrinsicsCalibration
    with self.lock:
      if str(e.calStatus) == "calibrated" and len(e.rpyCalib) == 3 and np.all(np.isfinite(list(e.rpyCalib))):
        self.calib_from_device = rot_from_euler(np.array(list(e.rpyCalib), np.float64)).T
        self.mount_valid = True
      else:
        self.calib_from_device, self.mount_valid = np.eye(3), False

  def on_gyro(self, msg, now_ns):
    """raw gyroscope (device frame) -> yaw rate about the vehicle's up axis, left positive; bias learned only at standstill."""
    v = list(msg.gyroscope.gyro.v)
    if len(v) != 3 or not np.all(np.isfinite(v)):
      return
    with self.lock:
      yaw = -float((self.calib_from_device @ np.array(v, np.float64))[2])    # calibrated frame has z down: left-positive = -z
      self.gyro_ns, self.gyro_yaw = now_ns, yaw
      car_fresh = self.car_ns is not None and now_ns - self.car_ns <= STALE_NS
      if self.standstill and car_fresh:
        if self.bias is None:
          self.bias = yaw
        elif abs(yaw - self.bias) < BIAS_GATE:
          self.bias += BIAS_ALPHA * (yaw - self.bias)

  def on_car_state(self, msg, now_ns=None):
    cs = msg.carState
    now_ns = int(msg.logMonoTime) if now_ns is None else now_ns
    with self.lock:
      self.car_ns = now_ns
      self.standstill = bool(cs.standstill)
      if self.gyro_ns is not None and now_ns - self.gyro_ns <= GYRO_STALE_NS:
        yaw, self.yaw_source = self.gyro_yaw - (self.bias or 0.0), YAW_GYRO
      else:
        yaw, self.yaw_source = float(cs.yawRate), YAW_CAR          # only when the gyroscope is absent
      self.ego.append(EgoSample(msg.logMonoTime * 1e-9, speed=float(cs.vEgo), yaw_rate=yaw))
      del self.ego[:-2000]

  def on_imu(self, msg, now_ns):
    """podImu -> low-passed unit gravity ('down') in the IMU frame: the accelerometer reads +g upward at rest, so down = -accel."""
    b = msg.podImu
    side = str(b.side)
    if side not in SIDES or not b.timesConverted or str(b.syncState) not in VALID_SYNC or int(b.syncBoundNs) > SYNC_BOUND_NS:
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
        if not (1.0 < n < 40.0) or (times and t <= times[-1]):
          continue
        dt = (t - times[-1]) * 1e-9 if times else None
        filt = a if filt is None or dt is None or dt > 0.1 else filt + dt / (IMU_TAU_S + dt) * (a - filt)
        times.append(int(t))
        gs.append(-filt / np.linalg.norm(filt))
      del times[:-400], gs[:-400]
      self.imu_filt[side] = filt

  def _gravity(self, side, cam, mid_ns, model):
    """unit gravity in the camera frame at the frame time, or None (no / stale pod IMU -> the core runs without its IMU prior)."""
    times, gs = self.imu[side]
    i = bisect_right(times, mid_ns) - 1
    if i < 0 or mid_ns - times[i] > IMU_STALE_NS:
      return None
    return model.imu_to_camera @ gs[i]

  def on_model(self, msg):
    m = msg.modelV2
    try:
      if len(m.laneLines) != 4 or len(m.laneLineProbs) != 4 or len(m.laneLineStds) != 4:
        return
      lines = [dict(x=np.array(ln.x, np.float64), y=np.array(ln.y, np.float64)) for ln in m.laneLines]
      comma = CommaLanes(lines, [float(p) for p in m.laneLineProbs], [float(s) for s in m.laneLineStds])
    except Exception:
      return
    with self.lock:
      self.model = (int(msg.logMonoTime), comma)

  def _accept(self, body, kind, now_ns):
    """refusal rules of 7.4 -> Pending key or None."""
    c = self.counters
    side = str(body.side)
    if side not in SIDES or str(body.syncState) not in VALID_SYNC or not body.timesConverted or not body.midExposureValid or \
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
    if now_ns - mid > STALE_NS:
      c.refused_age += 1
      return None
    if mid - now_ns > FUTURE_NS:
      c.refused_unsynced += 1
      self.last_sync_refusal_ns[side] = now_ns
      return None
    _, cal = self._pod_of(side)
    if cal is None or int(body.cam) not in cal.cameras:
      c.refused_uncalibrated += 1
      return None
    key = (int(body.pod), int(body.cam), int(body.frameId))
    if key in self.released:
      c.refused_late += 1
      return None
    return side, key, mid

  def _on_part(self, body, kind, now_ns):
    with self.lock:
      got = self._accept(body, kind, now_ns)
      if got is None:
        return
      side, key, mid = got
      pf = self.pending.get(key)
      if pf is None:
        pf = self.pending[key] = Pending(key, side, int(body.cam), mid, now_ns)
      setattr(pf, kind, body)

  def on_detections(self, msg, now_ns):
    self._on_part(msg.podDetections, "det", now_ns)

  def on_lanes(self, msg, now_ns):
    self._on_part(msg.podLanes, "lane", now_ns)

  # ---------------------------------------------------------------- reorder buffer and cycles
  def tick(self, now_ns):
    """release frames whose reorder slot has passed and form the cycles of closed windows."""
    with self.lock:
      reorder = int(REORDER_S * 1e9)
      for key in [k for k, pf in self.pending.items() if now_ns >= pf.mid_ns + reorder]:
        pf = self.pending.pop(key)
        self.ready.append(pf)
        self.released[key] = now_ns + 2 * STALE_NS
      for key in [k for k, e in self.released.items() if e < now_ns]:
        del self.released[key]
      self._form_cycles(now_ns)
      self._update_sides(now_ns)

  def _form_cycles(self, now_ns):
    w_ns = int(CYCLE_S * 1e9)
    reorder = int(REORDER_S * 1e9)
    by_window = defaultdict(list)
    for pf in self.ready:
      by_window[pf.mid_ns // w_ns].append(pf)
    keep = []
    for w in sorted(by_window):
      frames = by_window[w]
      if (w + 1) * w_ns + reorder > now_ns:           # a frame of this window may still arrive
        keep += frames
        continue
      if self.last_window is not None and w <= self.last_window:
        self.counters.refused_late += len(frames)
        continue
      self.last_window = w
      frames.sort(key=lambda p: p.mid_ns)
      comma = None
      if self.model is not None and now_ns - self.model[0] <= STALE_NS:
        comma = self.model[1]
      self.cycles.append(Cycle(w, frames[-1].mid_ns, frames, comma))
    self.ready = keep
    while len(self.cycles) > MAX_BACKLOG:
      self.cycles.popleft()
      self.counters.dropped_cycles += 1

  # ---------------------------------------------------------------- the core
  def _ensure_core(self):
    names = tuple(sorted(f"{side[0]}{c}" for side, (_, cal) in self.cals.items() if cal is not None for c in cal.cameras))
    if self.core is not None and names == self.core_cams:
      return True
    if not names:
      return False
    calibs = []
    for side, (_, cal) in self.cals.items():
      if cal is not None:
        calibs += list(cal.calibs(side).values())
    self.core, self.core_name = self.make_core(self.config, calibs, self.core_choice)
    self.core_cams = names
    return True

  def _measurements(self, cyc):
    frames = []
    for pf in cyc.frames:
      _, cal = self._pod_of(pf.side)
      if cal is None:
        continue
      model = cal.cameras[pf.cam]
      dets, lines = [], []
      if pf.det is not None:
        for d in pf.det.detections:
          det = model.convert_detection(CLASSES.get(str(d.cls), 0), d.score, list(d.kpX), list(d.kpY), list(d.kpVisibility))
          if det is not None:
            dets.append(det)
      if pf.lane is not None:
        for ln in pf.lane.lines:
          lines += model.convert_line(0 if str(ln.kind) == "lane" else 1, ln.score, list(ln.xs), list(ln.ys))
      g = self._gravity(pf.side, pf.cam, pf.mid_ns, model)
      self.gravity_cams[f"{pf.side[0]}{pf.cam}"] = g is not None
      frames.append(CameraFrame(f"{pf.side[0]}{pf.cam}", pf.mid_ns * 1e-9, dets, lines, gravity_cam=g))
    return Measurements(frames, cyc.comma)

  def process_one(self):
    """run the oldest waiting cycle through the core (worker thread).  -> True if a cycle was processed."""
    with self.lock:
      if not self.cycles:
        return False
      cyc = self.cycles.popleft()
      if not self._ensure_core():
        return True
      core = self.core
      meas = self._measurements(cyc)
      ego = self.ego
      self.ego = []
    t0 = time.perf_counter()
    try:
      out = core.step(cyc.t_end_ns * 1e-9, meas, ego)
    except Exception:
      with self.lock:
        self.counters.core_errors += 1
        self.core = None
        self.core_cams = ()
        self.output = None
        self.ready_since = dict.fromkeys(SIDES)
      return True
    ms = (time.perf_counter() - t0) * 1e3
    with self.lock:
      self.proc_ms.append(ms)
      self.counters.cycles += 1
      self.counters.used += len(cyc.frames)
      self.output = out
      self.valid_ns = cyc.t_end_ns
      for pf in cyc.frames:
        self.last_ok_ns[pf.side] = pf.mid_ns
        prev = self.last_proc_ns[pf.side]
        self.last_proc_ns[pf.side] = pf.mid_ns if prev is None else max(prev, pf.mid_ns)
      for t in out.tracks:
        if t.seen_by:
          self.last_seen[t.id] = cyc.t_end_ns
      alive = {t.id for t in out.tracks}
      for k in [k for k in self.last_seen if k not in alive]:
        del self.last_seen[k]
    return True

  # ---------------------------------------------------------------- per-side state
  def side_reason(self, side, now_ns):
    """why `side` is unknown now, or None."""
    serial, cal = self._pod_of(side)
    if serial is None:
      return "disconnected"
    pod = self.link.get(serial)
    if self.link_ns is None or now_ns - self.link_ns > LINK_STALE_NS or pod is None or not pod["connected"]:
      return "disconnected"
    if cal is None:
      return "uncalibrated"
    if pod["state"] in (STATE_FAULT, STATE_UPDATE) or pod["fault"] & DETECTOR_FAULT_MASK:
      return "fault"
    if pod["sync_state"] not in VALID_SYNC or pod["bound"] > SYNC_BOUND_NS:
      return "unsynced"
    refused = self.last_sync_refusal_ns[side]
    if refused is not None and now_ns - refused <= STALE_NS and (self.last_ok_ns[side] is None or self.last_ok_ns[side] < refused):
      return "unsynced"
    last = self.last_proc_ns[side]
    if last is None or now_ns - last > STALE_NS or self.output is None:
      return "stale"
    if self.car_ns is None or now_ns - self.car_ns > STALE_NS:      # no speed, and with it no usable yaw-rate source
      return "ego"
    return None

  # ---------------------------------------------------------------- publish
  def build(self, now_ns, msg=None):
    """-> a `podTracks` message (capnp builder from messaging.new_message) describing the state at `now_ns`."""
    from openpilot.cereal import messaging
    msg = msg or messaging.new_message("podTracks")
    with self.lock:
      out = self.output
      reasons = self._update_sides(now_ns)
      p = msg.podTracks
      p.version = 1
      p.validTimeNs = int(self.valid_ns)
      fresh = [s for s in SIDES if reasons[s] is None]
      zone_out = {}
      for s in SIDES:
        reason = reasons[s]
        if reason is None and now_ns - self.ready_since[s] < WARMUP_S * 1e9:
          reason = "warmup"
        zo = out.zones[s] if out is not None else None
        if reason is None and (zo is None or zo.state == "unknown"):
          reason = "warmup"
        state = "unknown" if reason is not None else zo.state
        zone_out[s] = (state, reason, zo)
      for s in SIDES:
        state, reason, zo = zone_out[s]
        zone = p.left if s == "left" else p.right
        zone.state = state
        zone.reason = reason or "none"
        zone.probability = float(zo.p_occupied) if state != "unknown" and zo is not None else 0.0
        zone.occupyingIds = [int(i) for i in zo.occupying_ids] if state != "unknown" and zo is not None else []
        prev = self.zone_since[s]
        if (prev[0], prev[1]) != (state, reason):
          self.zone_since[s] = (state, reason, now_ns)
        zone.sinceNs = int(self.zone_since[s][2])
      if out is not None and fresh:
        self._fill_tracks(p, out)
      else:
        p.init("tracks", 0)
      self._fill_lanes(p, out if fresh else None)
      h = p.health
      c = self.counters
      h.measurementsUsed, h.refusedSyncBound, h.refusedAge = c.used, c.refused_sync_bound, c.refused_age
      h.refusedUnsynced, h.refusedLate, h.droppedCycles = c.refused_unsynced, c.refused_late, c.dropped_cycles
      h.reorderDelayMs = REORDER_S * 1e3
      pm = list(self.proc_ms)
      h.cycleMs = float(pm[-1]) if pm else 0.0
      h.processMsP50 = float(np.percentile(pm, 50)) if pm else 0.0
      h.processMsP99 = float(np.percentile(pm, 99)) if pm else 0.0
      h.podsUsed = sum(1 << i for i, s in enumerate(SIDES) if reasons[s] is None)
      h.leftAgeMs = -1.0 if self.last_proc_ns["left"] is None else (now_ns - self.last_proc_ns["left"]) * 1e-6
      h.rightAgeMs = -1.0 if self.last_proc_ns["right"] is None else (now_ns - self.last_proc_ns["right"]) * 1e-6
      h.backlogCycles = len(self.cycles)
      h.core = 1 if self.core_name == "native" else 0
      gyro_fresh = self.gyro_ns is not None and now_ns - self.gyro_ns <= GYRO_STALE_NS
      car_fresh = self.car_ns is not None and now_ns - self.car_ns <= STALE_NS
      h.yawSource = YAW_GYRO if gyro_fresh else (YAW_CAR if car_fresh else YAW_NONE)
      h.yawBiasRadS = float(self.bias or 0.0)
      h.mountIdentity = bool(h.yawSource == YAW_GYRO and not self.mount_valid)
      names = [f"{s[0]}{c}" for s in SIDES for c in (0, 1)]
      h.gravityMask = sum(1 << i for i, n in enumerate(names) if self.gravity_cams.get(n))
    return msg

  def _update_sides(self, now_ns):
    """per-side reasons; the warm-up clock starts when a side becomes usable and restarts every time it stops being usable.
    Called from tick() as well as build(), so the warm-up does not depend on how often podTracks is published."""
    reasons = {s: self.side_reason(s, now_ns) for s in SIDES}
    for s in SIDES:
      if reasons[s] is not None:
        self.ready_since[s] = None
      elif self.ready_since[s] is None:
        self.ready_since[s] = now_ns
    return reasons

  def _fill_tracks(self, p, out):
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
      o.flags = (1 if t.state == "coasting" else 0) | (2 if t.cls == 4 else 0) | (4 if t.age <= 3 and t.state == "confirmed" else 0)
      mask = 0
      for name in t.seen_by:
        mask |= 1 << ((0 if name[0] == "l" else 1) * 2 + int(name[1]))
      o.seenByMask = mask
      o.lastMeasurementNs = int(self.last_seen.get(t.id, 0))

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


# ---------------------------------------------------------------- process entry
def _worker(daemon, stop):
  while not stop.is_set():
    if not daemon.process_one():
      time.sleep(0.002)


def main():  # pragma: no cover - needs sockets
  from openpilot.cereal import messaging
  from openpilot.common.params import Params
  params = Params()
  daemon = PodTrackDaemon(preferences_module.effective(params))
  names = ["podDetections", "podLanes", "podLinkState", "podImu", "carState", "gyroscope", "extrinsicsCalibration", "modelV2"]
  socks = {n: messaging.sub_sock(n, conflate=False) for n in names}
  pm = messaging.PubMaster(["podTracks"])
  stop = threading.Event()
  threading.Thread(target=_worker, args=(daemon, stop), daemon=True).start()
  next_pub = daemon.clock()
  next_pref = time.monotonic()
  handlers = {"podDetections": lambda m, now: daemon.on_detections(m, now), "podLanes": lambda m, now: daemon.on_lanes(m, now),
              "podLinkState": lambda m, now: daemon.on_link_state(m, now), "carState": lambda m, now: daemon.on_car_state(m, now),
              "podImu": lambda m, now: daemon.on_imu(m, now), "gyroscope": lambda m, now: daemon.on_gyro(m, now),
              "extrinsicsCalibration": lambda m, now: daemon.on_extrinsics(m),
              "modelV2": lambda m, now: daemon.on_model(m)}
  while True:
    now = daemon.clock()
    for n, s in socks.items():
      for m in messaging.drain_sock(s):
        handlers[n](m, now)
    daemon.tick(now)
    if now >= next_pub:
      next_pub += PUBLISH_PERIOD_NS
      if next_pub < now:
        next_pub = now + PUBLISH_PERIOD_NS
      pm.send("podTracks", daemon.build(now))
    if time.monotonic() >= next_pref:
      next_pref = time.monotonic() + PREFERENCES_PERIOD_S
      prefs = preferences_module.effective(params)
      if prefs != daemon.prefs:
        daemon.set_preferences(prefs)
    time.sleep(0.003)


if __name__ == "__main__":
  main()
