"""The height-from-driving estimator in SHADOW MODE (HF2; design 16.13 and the coordinator's ruling: nothing is published until a real pod drive has
measured the range structure).

What it is: a side-car of podcalibd.  The daemon hands it cheap, already-validated inputs (an enqueue, nothing else, on the daemon's real-time path):
  * detections   per frame: the footprint-centre pixel of each car / large-vehicle detection (`offer_det`)
  * ego motion   speed and yaw rate of the car, 20 Hz (`offer_ego`)
  * the pod's published state, 4 Hz: calibrated or not, side, rotation, position, `mountEvents`, camera roles, lens (`offer_cal`; one lens for
    both cameras, or a tuple by wire camera when the pod's record states two)
  * clears       a redo / another car (`offer_clear`)
A WORKER THREAD (lowest Linux priority) does everything else: pixel -> ray, a small nearest-neighbour association to tracks (the daemon has no tracker;
the ids here exist only for this estimator), the stretch closing of 16.13 ruling 3 on the ended tracks, `HeightEstimator.fit_stretch` per closed
stretch, the accumulation (`result`), the pod-log records and the persistence file.

What it never does: publish.  The result goes to the POD LOG only (`podlog`, the pod's own text log: never a stock message, never logmessaged), as one
compact JSON line per closed stretch and per state change, behind the prefix `podheight `; the daemon's published `podCalibration` is byte-identical
with the shadow on and off (tests).  `HeightShadow.snapshot()` is for tests and tools.

Safety rules (each has a test)
  * the real-time path only appends to a bounded deque; when it is full the input is DROPPED and counted (`input_dropped`), never waited for
  * hard caps: queue 2048 items, the open stretch 3000 ended tracks (oldest dropped, `ring_dropped`), 600 rows per track, 48 live tracks per camera,
    600 stored stretches per pod (oldest dropped), 4 pods, the persistence file 2 MB
  * any exception inside the worker is caught, counted (`exceptions`) and DISABLES the shadow for the session (`dead`): the offers become no-ops, the
    daemon never sees it
  * the switch: `enabled` (the daemon polls the file `<pod root>/podcalibd_height_off`: present = off; default ON in shadow mode)

Persistence: `<pod root>/podcalibd_height.json` (the daemon's choice of path), versioned, atomic (tmp + fsync + rename), one entry per pod with its stored
stretches; discarded (counted `persist_corrupt` / `persist_stale`) when unreadable, from another format version, another car fingerprint, another side or
another `mountEvents` count; cleared (entry deleted) when the pod moved (`mountEvents` changed), on a redo and on another car.  Stretch times are boot
clock seconds; after a restart the new stretches are shifted to continue after the loaded ones (`t_off`), so the accumulated span and windows count driving
time, not wall time.

The open items of 16.13 are CHOICES here, recorded in `CHOICES` and in every record's `v` field, to be settled after the pod drive:
"""
import json
import math
import os
import threading
import time
import zlib
from collections import deque
from dataclasses import replace

import numpy as np

from . import height as H
from . import rot

FORMAT = 1                                   # the persistence file format
RECORD_VERSION = "h413.s1"                   # the record version: estimator revision 4.13 + shadow package 1 (+ CHOICES below)
CHOICES = {
  "rise_reference": "h_pub_ref = the pod's published height (position z) when the estimator for it was built",
  "windows": "separate ten-minute windows of the stretch mid-times on the continued (t_off) clock",
  "speed_span": "max - min of the accepted stretches' mean moving speeds, >= 3 m/s",
  "prior_weight": "the prior (0.9 m, sigma 0.10 m) is one vote of weight 1/0.10^2 in the median until the estimate is valid",
  "stopped": "ego speed < 0.3 m/s",
  "l_ref": "running n_fit-weighted centroid of the stored stretches' outward distance, 2.5-5.5 m; a stretch > 1.0 m from it is not used",
  "tracks": "own association, ONE track per object across both cameras: nearest neighbour on the ground (the estimator's projection at the prior height) against a standing object's predicted position, gate 1.5 m, 0.5 s gap, >= 6 rows; podTracks is not used",
  "cameras": "role 0 = the forward camera (nominal axes, yaw 45 deg), role 1 = the rear camera (yaw 135 deg); rpy / axes convention to be confirmed on the pod drive",
  "yaw": "carState.yawRate, positive = left turn",
}
__doc__ += "\n" + "\n".join("  %-15s %s" % (k, v) for k, v in CHOICES.items())

QUEUE_CAP = 2048
RING_TRACKS = 3000
TRACK_MAX_ROWS = 600
ACTIVE_MAX = 48
MAX_STORED = 600
MAX_PODS = 4
MAX_FILE_BYTES = 2_000_000
EGO_MIN_DT = 0.045                          # the real-time side keeps ego samples at least this far apart (20 Hz)
EGO_KEEP = 3000                             # ego samples kept (150 s)
EGO_MARGIN_S = 0.5
GATE_M = 1.5                                # association gate on the ground, m, against the constant-ground-velocity (standing object) prediction
TRACK_GAP_S = 0.5
TRACK_MIN_ROWS = 6
MAX_DETS = 16
GAP_BETWEEN_BOOTS_S = 60.0
PERSIST_EVERY_S = 60.0
COUNTERS_EVERY_S = 300.0
LOG_PREFIX = "podheight "
CLASSES = ("car", "largeVehicle")
MIN_SCORE = 0.4
MIN_VIS = 0.5


def _r(x, n=4):
  try:
    x = float(x)
  except (TypeError, ValueError):
    return None
  return round(x, n) if math.isfinite(x) else None


def default_emit(rec):
  from openpilot.starpilot.sidepod.podlog.log import podlog
  podlog.info(LOG_PREFIX + json.dumps(rec, separators=(",", ":")))


# ======================================================================================== association (worker side)
class _Assoc:
  """live tracks of ONE POD (both cameras: a car passes from the front to the rear camera as one track, which is what cancels the per-camera range
  structure): greedy nearest neighbour on the ground (car frame L), against the position a STANDING object would have moved to (the estimator's own
  motion model, the car's speed and yaw rate)"""

  def __init__(self):
    self.act = {}                            # id -> rows [(t, gx, gy, cam, rx, ry, rz), ...]

  @staticmethod
  def _pred(row, t, v, w):
    dt = t - row[0]
    if dt <= 0:
      return row[1], row[2]
    c, s = math.cos(-w * dt), math.sin(-w * dt)
    qx, qy = row[1] - v * dt, row[2]
    return c * qx - s * qy, s * qx + c * qy

  def update(self, t, pts, extra, ego_at, new_id):
    """pts (n, 2) ground positions of the frame's detections, extra[i] = (cam, rx, ry, rz); ego_at(t) -> (v, w in L) or None.
    -> (ended tracks as (id, rows) with enough rows, number of new ids used)"""
    ended, used = [], 0
    ids = list(self.act)
    match = {}
    if ids and len(pts):
      P = np.empty((len(ids), 2))
      for k, i in enumerate(ids):
        row = self.act[i][-1]
        e = ego_at(0.5 * (row[0] + t))
        P[k] = self._pred(row, t, *e) if e is not None else (row[1], row[2])
      D = np.hypot(P[:, None, 0] - pts[None, :, 0], P[:, None, 1] - pts[None, :, 1])
      ti, di = set(), set()
      for flat in np.argsort(D, axis=None):
        a, b = divmod(int(flat), D.shape[1])
        if D[a, b] > GATE_M:
          break
        if a in ti or b in di:
          continue
        ti.add(a)
        di.add(b)
        match[b] = ids[a]
    for b in range(len(pts)):
      row = (t, float(pts[b, 0]), float(pts[b, 1])) + tuple(extra[b])
      tid = match.get(b)
      if tid is None:
        if len(self.act) >= ACTIVE_MAX:
          continue
        tid = new_id()
        used += 1
        self.act[tid] = [row]
      elif len(self.act[tid]) < TRACK_MAX_ROWS:
        self.act[tid].append(row)
    for tid in list(self.act):
      rows = self.act[tid]
      if t - rows[-1][0] > TRACK_GAP_S or len(rows) >= TRACK_MAX_ROWS:
        del self.act[tid]
        if len(rows) >= TRACK_MIN_ROWS:
          ended.append((tid, rows))
    return ended, used


def _cat(parts):
  return H.HRecords(np.concatenate([p.t for p in parts]), np.concatenate([p.pod for p in parts]), np.concatenate([p.cam for p in parts]),
                    np.concatenate([p.track for p in parts]), np.concatenate([p.ray for p in parts]), np.concatenate([p.speed for p in parts]),
                    np.concatenate([p.yaw for p in parts]))


class _Pod:
  def __init__(self, serial):
    self.serial = serial
    self.active = False                      # calibrated, side known: detections are used
    self.side = ""
    self.key = None                          # (side sign, xy, h0, rpy) the estimator was built for
    self.est = None
    self.rpy = (0.0, 0.0, 0.0)
    self.lens = None
    self.lens_rec = None                     # which lens the records were computed with, see _lens_rec
    self.physical = (0, 1)
    self.mount_events = None
    self.adopted = False
    self.assoc = _Assoc()
    self.M = np.eye(3)                       # the estimator's own ground projection: pod frame -> L (rotation), the pod point, the prior height
    self.xy = (0.0, 0.0)
    self.h0 = 0.9
    self.side_sign = 1
    self.cur = []                            # ended tracks of the open stretch: (tbeg, tend, HRecords)
    self.t_start, self.t_check = math.inf, -math.inf
    self.stored = []                         # StretchEq (stored ones only), times on the continued clock
    self.t_off = 0.0
    self.t_off_set = False
    self.loaded_end = 0.0
    self.c = {}                              # counters
    self.last_state = None
    self.next_counters_t = None
    self.dirty = False
    self.t_latest = 0.0


class HeightShadow:
  def __init__(self, emit=None, persist_path=None, fingerprint="", enabled=True, queue_cap=QUEUE_CAP, ring_tracks=RING_TRACKS, clock=time.monotonic):
    self.emit = emit or default_emit
    self.persist_path = persist_path
    self.fingerprint = fingerprint
    self.enabled = enabled
    self.queue_cap = queue_cap
    self.ring_tracks = ring_tracks
    self.clock = clock
    self.q = deque()
    self.wake = threading.Event()
    self.dead = ""                           # why the shadow stopped for the session ("" = running)
    self.input_dropped = 0                   # written by the real-time side only
    self.exceptions = 0                      # written by the worker only
    self._last_ego_t = -1e9
    self.thread = None
    self._stop = threading.Event()
    # worker-owned
    self.pods = {}
    self.ego_t, self.ego_v, self.ego_w = deque(maxlen=EGO_KEEP), deque(maxlen=EGO_KEEP), deque(maxlen=EGO_KEEP)
    self.next_id = 1
    self._ego_key, self._ego_arr = None, None
    self.file_pods = None                    # persisted entries not (yet) taken by a pod: serial -> dict
    self.file_loaded = False
    self.counters = {"persist_corrupt": 0, "persist_stale": 0, "persist_writes": 0, "persist_unwritable": 0, "frames": 0, "tracks": 0, "tracks_short": 0,
                     "tracks_no_ego": 0, "tracks_ended": 0, "skipped_uncalibrated": 0, "cleared": 0}
    self.last_persist = -1e9
    self.persist_dirty = False
    self.records_logged = 0

  # ------------------------------------------------------------------ real-time side: enqueue only
  def _put(self, item):
    if len(self.q) >= self.queue_cap and item[0] not in ("clear", "fp"):       # clear / fp (a redo, another car) are rare and must never be dropped
      self.input_dropped += 1
      return
    self.q.append(item)
    self.wake.set()

  def offer_ego(self, t, v, w):
    if self.dead or not self.enabled or t - self._last_ego_t < EGO_MIN_DT:
      return
    self._last_ego_t = t
    self._put(("ego", t, v, w))

  def offer_det(self, serial, cam, t, uv):
    """uv: list of (u, v) footprint-centre pixels of the usable detections of one frame (may be empty: the frame still ages the tracks)"""
    if self.dead or not self.enabled:
      return
    self._put(("det", serial, cam, t, uv))

  def offer_cal(self, serial, calibrated, side, rpy, position, mount_events, physical, lens, lens_id=None):
    if self.dead or not self.enabled:
      return
    self._put(("cal", serial, calibrated, side, rpy, position, mount_events, physical, lens, lens_id))

  def offer_clear(self, serial, why):
    """serial None = every pod"""
    if self.dead:
      return
    self._put(("clear", serial, why))

  def offer_fingerprint(self, fp):
    if self.dead:
      return
    self._put(("fp", fp))

  # ------------------------------------------------------------------ worker
  def start(self):
    if self.thread is None:
      self.thread = threading.Thread(target=self._run, name="podheight", daemon=True)
      self.thread.start()

  def stop(self, timeout=5.0):
    self._stop.set()
    self.wake.set()
    alive = False
    if self.thread is not None:
      self.thread.join(timeout)
      alive = self.thread.is_alive()
      self.thread = None
    if alive:                                # the worker is still running: a second consumer (pump / persist) would race it; the daemon is exiting anyway
      return
    if not self.dead:
      try:
        self.pump()
        self._persist(force=True)
      except Exception:
        self._die("stop")

  def _run(self):
    try:
      os.setpriority(os.PRIO_PROCESS, threading.get_native_id(), 19)       # a thread has its own nice value on Linux
    except (AttributeError, OSError):
      pass
    while not self._stop.is_set() and not self.dead:
      self.wake.wait(0.25)
      self.wake.clear()
      self.pump()

  def _die(self, why):
    self.exceptions += 1
    if not self.dead:
      self.dead = why
      self.q.clear()
      try:
        self.emit({"v": RECORD_VERSION, "k": "dead", "why": why, "counters": self.snapshot()["counters"]})
      except Exception:
        pass

  def pump(self, limit=None):
    """worker body (public so tests can run it in the test's thread): handle queued items, then the maintenance"""
    n = 0
    while self.q and not self.dead and (limit is None or n < limit):
      try:
        item = self.q.popleft()
      except IndexError:
        break
      try:
        self._handle(item)
      except Exception as e:
        self._die("%s:%s" % (type(e).__name__, item[0]))
        return
      n += 1
      if n % 4 == 0:
        time.sleep(0)                        # let the daemon's main thread have the interpreter
    if not self.dead:
      try:
        self._persist()
      except Exception as e:
        self._die("%s:persist" % type(e).__name__)

  def _handle(self, item):
    k = item[0]
    if k == "det":
      self._on_det(*item[1:])
    elif k == "ego":
      self.ego_t.append(item[1])
      self.ego_v.append(item[2])
      self.ego_w.append(item[3])
    elif k == "cal":
      self._on_cal(*item[1:])
    elif k == "clear":
      self._on_clear(item[1], item[2])
    elif k == "fp":
      if item[1] != self.fingerprint:
        had = bool(self.fingerprint)
        self.fingerprint = item[1]
        if had:
          self._on_clear(None, "car")
        self.file_loaded = False

  # ---- calibration state
  def _pod(self, serial):
    p = self.pods.get(serial)
    if p is None and len(self.pods) < MAX_PODS:
      p = self.pods[serial] = _Pod(serial)
    return p

  def _load_file(self):
    if self.file_loaded:
      return
    self.file_loaded = True
    self.file_pods = {}
    if not self.persist_path or not os.path.exists(self.persist_path):
      return
    try:
      with open(self.persist_path, "rb") as f:
        raw = f.read(MAX_FILE_BYTES + 1)
      if len(raw) > MAX_FILE_BYTES:
        raise ValueError("too large")
      d = json.loads(raw)
      if d.get("format") != FORMAT:
        raise ValueError("format")
      if d.get("fingerprint") != self.fingerprint:
        self.counters["persist_stale"] += 1
        return
      pods = d["pods"]
      for serial, e in pods.items():
        _ = [H.StretchEq.from_dict(x) for x in e["stretches"][:MAX_STORED]]     # validate now, not at use
        self.file_pods[serial] = e
    except Exception:
      self.counters["persist_corrupt"] += 1
      self.file_pods = {}
      try:
        os.replace(self.persist_path, self.persist_path + ".bad")
      except OSError:
        pass

  def _on_cal(self, serial, calibrated, side, rpy, position, mount_events, physical, lens, lens_id=None):
    p = self._pod(serial)
    if p is None:
      return
    self._load_file()
    if mount_events is None:                                                   # the daemon's output failed its check: keep what is known
      mount_events = p.mount_events
    sign = {"left": 1, "right": -1}.get(side, 0)
    if p.mount_events is not None and (mount_events != p.mount_events or (p.side and side != p.side and sign)):
      self._clear_pod(p, "moved")
    p.mount_events = None if mount_events is None else int(mount_events)
    if sign:
      p.side = side
    p.lens, p.physical = lens, tuple(physical)
    p.lens_rec = self._lens_rec(lens, lens_id)
    ok = bool(calibrated) and sign != 0
    if ok and not p.adopted:
      p.adopted = True
      self._adopt_file(p, side)
    if not ok:
      if p.active:
        self._drop_open(p)
      p.active = False
      return
    key = (sign, (round(float(position[0]), 3), round(abs(float(position[1])), 3)), round(float(position[2]), 3), tuple(round(float(a), 5) for a in rpy))
    if key != p.key:
      cfg = H.HConfig(pod=H.PodGeom(side=sign, xy=key[1], h0=key[2]), pod_index=0, rpy=tuple(float(a) for a in rpy), stage=0, h_pub_ref=key[2])
      p.est = H.HeightEstimator(cfg)
      p.key, p.rpy = key, tuple(float(a) for a in rpy)
      p.M = rot.rot_z(p.rpy[2]) @ rot.rot_y(p.rpy[1]) @ rot.rot_x(p.rpy[0]) @ cfg.pod.R_pub
      p.xy, p.h0, p.side_sign = key[1], key[2], sign
    p.active = True

  def _adopt_file(self, p, side):
    e = (self.file_pods or {}).pop(p.serial, None)
    if e is None:
      return
    if e.get("side") != side or e.get("mount_events") != p.mount_events:
      self.counters["persist_stale"] += 1
      return
    try:
      p.stored = [H.StretchEq.from_dict(x) for x in e["stretches"][-MAX_STORED:]]
    except Exception:
      self.counters["persist_corrupt"] += 1
      return
    p.loaded_end = max([s.t1 for s in p.stored], default=0.0)
    p.c["loaded"] = len(p.stored)

  def _drop_open(self, p):
    p.cur, p.t_start, p.t_check = [], math.inf, -math.inf
    p.assoc.act.clear()

  def _clear_pod(self, p, why):
    n = len(p.stored)
    p.stored, p.t_off_set, p.t_off, p.loaded_end, p.last_state = [], False, 0.0, 0.0, None
    self._drop_open(p)
    p.dirty = True
    self.persist_dirty = True
    if self.file_pods is not None:
      self.file_pods.pop(p.serial, None)
    self.counters["cleared"] += 1
    self.emit({"v": RECORD_VERSION, "k": "clear", "pod": p.serial, "why": why, "dropped_stretches": n})

  @staticmethod
  def _lens_rec(lens, lens_id):
    """what every record says about the lens: `used` = the lens object, or the pair of them, the rays were made with (crc32 of its
    numbers), `src` / `crc` = the pod's factory
    record in force (design or factory record, and its checksum).  They differ while the estimator still uses the design lens for a pod with a factory record"""
    src, crc = (tuple(lens_id) + (None, None))[:2] if lens_id else (None, None)
    return {"used": None if lens is None else "%08x" % (zlib.crc32(repr(lens).encode()) & 0xffffffff), "src": src, "crc": crc}

  def _on_clear(self, serial, why):
    self._load_file()
    for s, p in list(self.pods.items()):
      if serial is None or s == serial:
        self._clear_pod(p, why)
    if serial is None:
      self.file_pods = {}
      self.persist_dirty = True
    elif self.file_pods is not None:
      self.file_pods.pop(serial, None)

  # ---- detections -> tracks
  def _on_det(self, serial, cam, t, uv):
    p = self.pods.get(serial)
    self.counters["frames"] += 1
    if p is None or not p.active or p.lens is None:
      self.counters["skipped_uncalibrated"] += 1
      return
    p.t_latest = max(p.t_latest, t)
    if cam not in p.physical:
      return
    role = p.physical.index(cam)
    arr = np.asarray(uv, float).reshape(-1, 2)
    pts, extra = np.zeros((0, 2)), []
    if len(arr):
      lens = p.lens[cam] if isinstance(p.lens, tuple) else p.lens
      cam_ray, _t, ok = lens.rays(arr)
      ray = cam_ray @ p.est.cfg.pod.axes[role].T            # camera axes (right, down, forward) -> pod frame, z up
      wv = ray @ p.M.T
      ok &= wv[:, 2] < -1e-3
      if ok.any():
        X = wv[ok, :2] * (p.h0 / -wv[ok, 2])[:, None] + np.array(p.xy)
        pts = X
        extra = [(role, *r) for r in ray[ok]]
    ego = self._ego_cache()
    ended, used = p.assoc.update(t, pts, extra, lambda tt: ego(tt, p.side_sign), self._new_id)
    self.counters["tracks"] += used
    for tid, rows in ended:
      self.counters["tracks_ended"] += 1
      self._emit_track(p, tid, rows)
    if p.next_counters_t is None:
      p.next_counters_t = t + COUNTERS_EVERY_S
    elif t >= p.next_counters_t:
      p.next_counters_t = t + COUNTERS_EVERY_S
      self.emit(self._counters_rec(p, t))

  def _new_id(self):
    self.next_id += 1
    return self.next_id

  def _ego_cache(self):
    """-> f(t, side_sign) -> (v, w * side) or None outside the ego samples (the arrays are rebuilt only when a sample arrived)"""
    key = (len(self.ego_t), self.ego_t[-1] if self.ego_t else 0.0)
    if self._ego_key != key:
      self._ego_key = key
      n = len(self.ego_t)
      self._ego_arr = (np.fromiter(self.ego_t, float, n), np.fromiter(self.ego_v, float, n), np.fromiter(self.ego_w, float, n))
    et, ev, ew = self._ego_arr

    def at(t, sign=1):
      if len(et) < 2 or t < et[0] - EGO_MARGIN_S or t > et[-1] + EGO_MARGIN_S:
        return None
      return float(np.interp(t, et, ev)), float(np.interp(t, et, ew)) * sign
    return at

  def _emit_track(self, p, tid, rows):
    a = np.asarray(rows, float)                              # t, gx, gy, cam, rx, ry, rz
    t = a[:, 0]
    if len(self.ego_t) < 2 or t[0] < self.ego_t[0] - EGO_MARGIN_S or t[-1] > self.ego_t[-1] + EGO_MARGIN_S:
      self.counters["tracks_no_ego"] += 1
      return
    self._ego_cache()
    et, ev, ew = self._ego_arr
    rec = H.HRecords(t, np.zeros(len(t), int), a[:, 3].astype(int), np.full(len(t), tid), a[:, 4:7], np.interp(t, et, ev), np.interp(t, et, ew))
    self._add_chunk(p, (float(t.min()), float(t.max()), rec))

  # ---- stretches (the closing rule of HeightEstimator.split_stretches, on ended tracks as they arrive)
  def _add_chunk(self, p, chunk):
    cur = p.cur
    cur.append(chunk)
    if len(cur) > self.ring_tracks:
      del cur[0]
      p.c["ring_dropped"] = p.c.get("ring_dropped", 0) + 1
    tbeg, tend = chunk[0], chunk[1]
    p.t_start = min(p.t_start, tbeg) if len(cur) > 1 else tbeg
    span = tend - p.t_start
    if len(cur) >= H.STRETCH_CLOSE_TRACKS and span >= H.STRETCH_CLOSE_S and tend - p.t_check >= H.STRETCH_CHECK_S:
      p.t_check = tend
      if p.est._resolved(_cat([c[2] for c in cur]))[0]:
        self._close(p, "resolved")
        return
    if span >= H.STRETCH_DROP_S:
      self._close(p, "ten_minutes")

  def _close(self, p, how):
    rec = _cat([c[2] for c in p.cur])
    p.cur, p.t_start, p.t_check = [], math.inf, -math.inf
    t0 = time.perf_counter()
    eq = p.est.fit_stretch(rec, p.rpy)
    ms = (time.perf_counter() - t0) * 1e3
    if not p.t_off_set:
      p.t_off = (p.loaded_end + GAP_BETWEEN_BOOTS_S - eq.t0) if p.loaded_end > 0 else 0.0
      p.t_off_set = True
    raw0, raw1 = eq.t0, eq.t1
    eq = replace(eq, t0=eq.t0 + p.t_off, t1=eq.t1 + p.t_off)
    key = "stored" if eq.stored else "dropped:" + (eq.reason or "?")
    p.c["closed"] = p.c.get("closed", 0) + 1
    p.c[key] = p.c.get(key, 0) + 1
    if eq.stored:
      p.stored.append(eq)
      if len(p.stored) > MAX_STORED:
        del p.stored[0]
        p.c["stored_dropped"] = p.c.get("stored_dropped", 0) + 1
      p.dirty = True
      self.persist_dirty = True
    res = p.est.result(p.stored)
    self.emit(self._stretch_rec(p, eq, res, how, raw0, raw1, ms))
    st = (res.valid, res.rise_ok, res.suspect)
    if st != p.last_state:
      p.last_state = st
      self.emit(self._state_rec(p, res))

  def _stretch_rec(self, p, e, res, how, raw0, raw1, ms):
    return {"v": RECORD_VERSION, "k": "stretch", "pod": p.serial, "side": p.side, "lens": p.lens_rec, "t": _r(raw1, 2), "t0": _r(raw0, 2), "t1": _r(raw1, 2),
            "tt0": _r(e.t0, 2), "tt1": _r(e.t1, 2), "closed_by": how, "ms": _r(ms, 1),
            "stored": bool(e.stored), "reason": e.reason, "h_fixed": _r(e.height), "h_sigma": _r(e.height_sigma), "q_fixed": _r(e.q), "q_fixed_sigma": _r(e.q_sigma),
            "q_free": _r(e.q_free), "q_free_sigma": _r(e.q_free_sigma), "n_eligible": e.n_eligible, "n_fit": e.n_fit, "share": _r(e.accepted_share, 3),
            "spread": _r(e.spread, 4), "scatter": _r(e.scatter), "l_centroid": _r(e.l_centroid, 3), "v_mean": _r(e.v_mean, 2), "stand_frac": _r(e.stand_frac, 3),
            "n_stops": e.n_stops, "rpy": [_r(a, 5) for a in e.rpy], "lam": _r(float(np.ravel(e.lam)[0]), 2), "eta": _r(float(np.ravel(e.eta)[0]), 2),
            "acc": self._acc(res), "c": dict(p.c)}

  @staticmethod
  def _acc(res):
    return {"median": _r(res.height), "pub": _r(res.height_pub), "sigma_pub": _r(res.sigma_pub), "sigma_stat": _r(res.sigma_stat), "birge": _r(res.birge, 3),
            "n": res.n_stretches, "held": res.n_held_back, "off_centre": res.n_off_centre, "windows": res.n_windows, "span_s": _r(res.span_s, 1),
            "speed_span": _r(res.speed_span, 2), "valid": bool(res.valid), "may_rise": bool(res.rise_ok), "suspect": bool(res.suspect), "l_ref": _r(res.l_ref, 3),
            "reason": res.reason, "floor": res.floor_m}

  def _state_rec(self, p, res):
    return {"v": RECORD_VERSION, "k": "state", "pod": p.serial, "side": p.side, "lens": p.lens_rec, "t": _r(p.t_latest, 2), "acc": self._acc(res)}

  def _counters_rec(self, p, t):
    return {"v": RECORD_VERSION, "k": "counters", "pod": p.serial, "lens": p.lens_rec, "t": _r(t, 2), "c": dict(p.c), "shadow": self.snapshot()["counters"]}

  # ---- persistence
  def _persist(self, force=False):
    if not self.persist_path or not self.persist_dirty:
      return
    now = self.clock()
    if not force and now - self.last_persist < PERSIST_EVERY_S:
      return
    pods = dict(self.file_pods or {})
    for s, p in self.pods.items():
      if p.mount_events is None:
        continue
      pods[s] = {"side": p.side, "mount_events": p.mount_events, "stretches": [e.to_dict() for e in p.stored[-MAX_STORED:]]}
    doc = {"format": FORMAT, "record": RECORD_VERSION, "fingerprint": self.fingerprint, "pods": {s: e for s, e in pods.items() if e.get("stretches") or s in self.pods}}
    raw = json.dumps(doc, separators=(",", ":")).encode()
    while len(raw) > MAX_FILE_BYTES:                                           # bounded: drop the oldest stretches of every pod until it fits
      for e in doc["pods"].values():
        del e["stretches"][: max(1, len(e["stretches"]) // 10)]
      raw = json.dumps(doc, separators=(",", ":")).encode()
    self.last_persist = now
    try:
      tmp = self.persist_path + ".tmp"
      with open(tmp, "wb") as f:
        f.write(raw)
        f.flush()
        os.fsync(f.fileno())
      os.replace(tmp, self.persist_path)
      self.counters["persist_writes"] += 1
      self.persist_dirty = False
    except OSError:
      self.counters["persist_unwritable"] += 1

  # ------------------------------------------------------------------ inspection
  def snapshot(self):
    c = dict(self.counters)
    c.update(input_dropped=self.input_dropped, exceptions=self.exceptions, queue=len(self.q), dead=self.dead, enabled=self.enabled)
    pods = {}
    for s, p in self.pods.items():
      pods[s] = {"active": p.active, "stored": len(p.stored), "open_tracks": len(p.cur), "c": dict(p.c), "side": p.side}
    return {"counters": c, "pods": pods}

  def result(self, serial):
    p = self.pods.get(serial)
    return p.est.result(p.stored) if p is not None and p.est is not None else None


def stretches_from_records(recs, pod=None):
  """the `stretch` records of the pod log -> [StretchEq] on the continued clock, for an OFFLINE re-run of the accumulation with other thresholds:
  `HeightEstimator(cfg).result(stretches_from_records(recs))` (and `hold_back`, `accumulate`).  Everything the accumulation reads is in the record
  (height, sigma, centroid, speed, times, counts); only the one-dimensional information (`lam`, `eta`) is rounded."""
  out = []
  for r in recs:
    if r.get("k") != "stretch" or (pod is not None and r.get("pod") != pod):
      continue
    h = float(r["h_fixed"])
    out.append(H.StretchEq(("h",), np.array([[float(r["lam"] or 0.0)]]), np.array([float(r["eta"] or 0.0)]), np.array([h]), h, float(r["h_sigma"] or 0.0),
                           float(r["q_fixed"] or 0.0), float(r["q_fixed_sigma"] or 0.0), int(r["n_eligible"]), int(r["n_fit"]), float(r["share"] or 0.0),
                           float(r["spread"] or 0.0), float(r["tt0"]), float(r["tt1"]), bool(r["stored"]), r["reason"], tuple(r["rpy"]), float(r["q_free"] or 0.0),
                           float(r["q_free_sigma"] or 0.0), float(r["l_centroid"] or 0.0), float(r["n_fit"]), float(r["scatter"] or 0.0), float(r["v_mean"] or 0.0),
                           float(r["stand_frac"] or 0.0), int(r["n_stops"])))
  return out
