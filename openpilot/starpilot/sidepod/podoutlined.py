"""podoutlined: learns, per pod camera, where our own car ends in the picture, WHILE DRIVING.  It runs while the car is started and the
switch `SidePodOutlineLearner` is on (default off), never with the car switched off.  Nothing in the tracker reads what it learns.

Pictures come from `outline_source.py`, the one replaceable part: the pod's small grey pictures (product; the pod and link side of it do
not exist yet), or, only with `SidePodOutlineRecordedSource` (default off), decoded recorded pictures at 8 a minute at most for bring-up.
Speed, road and angles are taken AT THE CAPTURE TIME of a picture, interpolated between the messages.

Inputs: `podCalibration` (status, side, mounting, stated errors, band, reasons), the seat file of podcalibd, the pod's calibration file
(lens), `carState` (speed), and what the picture source watches (`podLinkState`, `podEncodeIdx`).
Writes, under the pod root, atomically, mode 0600: the outline file (one entry per pod), the status file (`podcal/outline_status.py`,
with a heartbeat), and per camera that has no line yet its evidence (so that short trips add up); the picture requests in memory.  Publishes no message and writes no Params.  Never logs an outline, a serial or a path.

Refusals, all closed: no fresh calibration, not calibrated, side not confirmed, invalid mount band, disagreeing sources, suspect height,
stated angle error above its ceiling, no usable seat, a redo not yet applied, no lens.  A reduced mount band is usable.
A STORED outline is removed only when its seat ends or changes, the pod is counted as moved, or new evidence contradicts it.  Never because
of the angles or one mount band: while they are off, podcalibd publishes no id and the outline is kept.  The learner keeps its evidence while
the angles stay within max(`max_turn_deg`, stated error) of its own; beyond that for `TURN_HOLD_NS` it starts a new one beside the stored one.
"""
from collections import deque
from dataclasses import asdict, dataclass
import math
import os
import signal
import zlib

import time

import numpy as np

from openpilot.starpilot.sidepod import calibration, outline_source, outline_video
from openpilot.starpilot.sidepod.bodylearn import record
from openpilot.starpilot.sidepod.bodylearn.learner import Evidence, Learner, Prior, horizon_bulge
from openpilot.starpilot.sidepod.bodylearn.params import PARAMS
from openpilot.starpilot.sidepod.podcal import msg as pm
from openpilot.starpilot.sidepod.podcal import outline_status
from openpilot.starpilot.sidepod.podcal import seat as seat_mod

KEY_SWITCH = outline_status.KEY_SWITCH
KEY_RESET = "SidePodCalibrationReset"
KEY_RECORDED = "SidePodOutlineRecordedSource"      # bring-up only
SEAT_NAME = "podcalibd_seat.json"

SNAPSHOT_STALE_NS = 2_000_000_000     # `podCalibration` comes at 4 Hz
SPEED_STALE_NS = 500_000_000
HOUSEKEEPING_NS = 1_000_000_000
HEARTBEAT_NS = 2_000_000_000
TURN_HOLD_NS = 60_000_000_000         # the angles must stay far off this long before a new learner starts
HISTORY_NS = 15_000_000_000           # speed and angles kept for pictures that arrive late
EVIDENCE_EVERY = 2                    # evidence is stored every this many judged blocks, and at exit
MAX_EVIDENCE_BYTES = 8 * 2 ** 20
EVIDENCE_NAME = "podoutline_evidence_{}_{}.npz"
SMALL_CORES = {0, 1, 2, 3}            # the comma's slow cores
SOURCE_SILENT = 20                    # pictures in a row that did not load: counted as `sourceSilent`
# This long ASKING (only while a picture is wanted, so standing does not count) without one that loads: the source is silent, and a learned
# line gets no id.  Ten minutes, so that the worst source we know does not make it flap: two cameras sharing 8 pictures a minute with 80 % lost
# are 40 lost requests in a row per camera, chance 0.8 ** 40, about once in 150 hours of driving
SILENT_NS = 600_000_000_000
DEVICE_MARKER = "/AGNOS"              # the tree's own mark of the comma


def boot_ns():
  return time.clock_gettime_ns(time.CLOCK_BOOTTIME)


@dataclass(frozen=True)
class Snapshot:
  """one pod of the newest `podCalibration` message"""
  serial: str
  status: str
  side: str
  confirmed: bool
  position: tuple
  reasons: tuple
  mount_events: int
  disturbances: int
  cams: dict                          # wire camera -> (rotation, 9 numbers; stated errors, deg; mount band)
  rx_ns: int


def parse_pod(p, now_ns):
  """-> Snapshot.  Raises on anything this code does not understand (the caller drops that pod)."""
  cams = {}
  for c in p.cameras:
    rotation = tuple(float(v) for v in c.vehicleFromCamera)
    std = tuple(math.degrees(float(v)) for v in c.rpyStd)
    if len(rotation) != 9 or len(std) != 3 or not all(math.isfinite(v) for v in rotation):
      raise ValueError("camera")
    cams[int(c.physical)] = (rotation, std, int(c.mountBand))
  position = tuple(float(v) for v in p.position)
  if len(position) != 3 or not all(math.isfinite(v) for v in position):
    raise ValueError("position")
  return Snapshot(str(p.serial), str(p.status), str(p.side), bool(p.sideConfirmed), position, tuple(int(r.raw) for r in p.reasons),
                  int(p.mountEvents), int(p.disturbances), cams, int(now_ns))


@dataclass(frozen=True)
class Key:
  """everything the evidence of one camera belongs to; a different key starts from nothing"""
  serial: str
  factory_crc: int
  basis: int
  side: str
  car: str
  redo: int
  seat: int
  role: str
  cam: int                            # the wire camera: a changed camera order starts again
  width: int
  height: int
  lens: tuple

  def pod(self):
    return {"serial": self.serial, "factoryCrc": self.factory_crc, "basis": self.basis, "side": self.side, "car": self.car,
            "redo": self.redo, "seat": self.seat}


@dataclass(frozen=True)
class Condition:
  key: Key
  rotation: tuple
  std: tuple
  band: int
  model: object


@dataclass
class Camera:
  key: Key
  rotation: tuple                     # the one the learner's lines belong to
  learner: Learner
  stored: dict | None = None          # the camera part of the file this learner was restored from
  owned: bool = False                 # it had a line (learned or restored): only then may it remove the stored one
  seen: tuple = ()                    # the rotation of the newest picture it took
  turned_ns: int | None = None        # since when the angles in force are far from `rotation`
  tried: str = ""                     # the stored part already refused by `validate`
  stops: int = 0                      # stops seen when the newest picture was taken
  road_at: float = 0.0                # the odometer then
  saved_blocks: int = 0


def pin_to_small_cores(device=None, setaffinity=None):
  """on the device only.  -> True when pinned"""
  if not (os.path.isfile(DEVICE_MARKER) if device is None else device):
    return False
  try:
    (setaffinity or os.sched_setaffinity)(0, SMALL_CORES)
    return True
  except OSError:
    return False


def turn_deg(a, b):
  c = (float(np.trace(np.reshape(a, (3, 3)).T @ np.reshape(b, (3, 3)))) - 1.0) / 2.0
  return math.degrees(math.acos(max(-1.0, min(1.0, c))))


class OutlineDaemon:
  def __init__(self, params, root, lens_of, decode=outline_video.decode_key_picture, clock_ns=boot_ns, boot_id=None, log=None,
               grey_dir=None):
    """`lens_of(serial)` -> the cameras of that pod's calibration file ({wire camera: CameraModel}) or None"""
    self.params, self.root, self.lens_of, self.clock_ns, self.log = params, root, lens_of, clock_ns, log
    self.boot_id = outline_status.boot_id() if boot_id is None else boot_id
    self.outline_path = os.path.join(root, outline_status.OUTLINE_NAME)
    self.status_path = os.path.join(root, outline_status.STATUS_NAME)
    self.pod_source = outline_source.PodGreyPictures(grey_dir, self.count)
    self.recorded_source = outline_source.RecordedPictures(root, decode, self.count)
    self.source = self.pod_source
    self.motion = deque()               # (ns, speed, odometer m, stops so far)
    self.angles = {}                    # (serial, wire camera) -> deque of (ns, Condition | None)
    self.held = {}                      # (serial, wire camera) -> a picture waiting for the messages after its capture
    self.served = {}                    # (serial, wire camera) -> when a picture of it was last loaded
    self.missed = 0
    self.asking = {}                    # (serial, wire camera) -> ns it has been asked since a picture of it last loaded
    self.listened_ns = None             # when `asking` was last counted up
    self.heard = set()                  # (serial, role) a picture of which has loaded since its learner was made
    self.silent = set()                 # (serial, role) whose pictures do not come
    self.seat_path = os.path.join(root, SEAT_NAME)
    self.on = False
    self.stats = {}
    self.why = {}                       # (serial, wire camera) -> the refusal last counted
    self.snaps, self.lenses = {}, {}
    self.events, self.disturbances = {}, {}
    self.seats = None                   # the seat file as last read; None: cannot be read
    self.speed, self.speed_ns = 0.0, 0
    self.cameras = {}                   # (serial, role) -> Camera
    self.status = self._previous_status()
    self.status_written, self.status_ns = None, 0
    self.unsynced = set()               # (serial, role) whose outline file write failed
    self.next_slow_ns = 0

  def count(self, key):
    self.stats[key] = self.stats.get(key, 0) + 1

  def _previous_status(self):
    """what an earlier run left: only `learned` is carried over; everything else was in that process and is gone"""
    try:
      got = outline_status.read(self.status_path)
    except (OSError, ValueError):
      return {}
    out = {}
    for serial, pod in ({} if got is None else got[0]).items():
      cams = {role: v for role, v in pod["cams"].items() if v[0] == "learned"}
      if cams:
        out[serial] = {"seat": pod["seat"], "cams": cams}
    return out

  # ---------------------------------------------------------------- inputs
  def on_calibration(self, msg, now_ns):
    for p in msg.podCalibration.pods:
      try:
        s = parse_pod(p, now_ns)
      except Exception:
        self.count("refusedCalibration")
        self.snaps.pop(str(p.serial), None)
        continue
      self.snaps[s.serial] = s
      before = self.events.get(s.serial)
      self.events[s.serial] = max(s.mount_events, before or 0)          # a faulted pod reads 0: only a new highest count is an event
      if before is not None and s.mount_events > before:
        self.count("moved")
        self.forget(s.serial)
      if s.disturbances > self.disturbances.get(s.serial, s.disturbances):
        self.knock(s.serial)
      self.disturbances[s.serial] = s.disturbances
      for physical in s.cams:
        h = self.angles.setdefault((s.serial, physical), deque())
        h.append((now_ns, self.condition(s.serial, physical, now_ns)))
        while h and now_ns - h[0][0] > HISTORY_NS:
          h.popleft()

  def knock(self, serial):
    """the pod was disturbed: the unfinished block and the pictures not yet taken go, sampling is fast again"""
    self.source.drop(serial)
    for key in [k for k in self.held if k[0] == serial]:
      del self.held[key]
    for (s, _), cam in self.cameras.items():
      if s == serial:
        cam.learner.pause(True)
        cam.learner.pause(False)
        cam.learner.knock()

  def on_car_state(self, msg, now_ns):
    speed = float(msg.carState.vEgo)
    if not math.isfinite(speed):
      return
    speed = abs(speed)
    odo, stops = 0.0, 0
    if self.motion:
      t, v, odo, stops = self.motion[-1]
      if now_ns < t:
        return
      odo += speed * min((now_ns - t) / 1e9, PARAMS.max_step_s)           # one time step counts as at most this long
      stops += speed < PARAMS.stop_speed <= v
    self.speed, self.speed_ns = speed, now_ns
    self.motion.append((now_ns, speed, odo, stops))
    while self.motion and now_ns - self.motion[0][0] > HISTORY_NS:
      self.motion.popleft()

  def on_link_state(self, msg, now_ns):
    self.source.on_link_state(msg)

  def on_encode(self, msg, now_ns):
    if self.on:
      self.source.on_encode(msg, now_ns)

  # ---------------------------------------------------------------- the conditions
  def _read_seats(self):
    f = seat_mod.SeatFile(self.seat_path)
    self.seats = f if f.load() else None

  def _redo_pending(self, serial, seat):
    """a redo asked for this pod that podcalibd has not applied yet"""
    raw = self.params.get(KEY_RESET)
    if isinstance(raw, (bytes, bytearray)):
      raw = bytes(raw).decode("utf8", "replace")
    if not raw:
      return False
    gen, sep, target = str(raw).partition(":")
    return bool(sep) and target in ("all", serial) and seat.redo != seat_mod.redo_crc(gen)

  def _why_not(self, serial, cam, now_ns):
    s = self.snaps.get(serial)
    if s is None or now_ns - s.rx_ns > SNAPSHOT_STALE_NS:
      return "noCalibration", None
    if s.status != "calibrated":
      return "notCalibrated", None
    if not s.confirmed or s.side not in ("left", "right"):
      return "sideNotConfirmed", None
    if cam not in s.cams:
      return "noCamera", None
    rotation, std, band = s.cams[cam]
    if band not in record.USABLE_BANDS:
      return "mountInvalid", None
    if pm.Reason.sourcesDisagree in s.reasons:
      return "sourcesDisagree", None
    if pm.Reason.heightSuspect in s.reasons:
      return "heightSuspect", None
    gates = (PARAMS.gate_roll_std_deg, PARAMS.gate_pitch_std_deg, PARAMS.gate_yaw_std_deg)
    if not all(0 <= x <= gate for x, gate in zip(std, gates, strict=True)):
      return "angleError", None
    if self.seats is None:
      return "seatUnreadable", None
    seat = self.seats.usable(serial)
    if seat is None or seat.side != s.side:
      return "noSeat", None
    if self._redo_pending(serial, seat):
      return "redo", None
    files = self.lenses.get(serial)
    if not files or cam not in files:
      return "noLens", None
    model = outline_status.PublishedModel(files[cam], rotation, s.position)
    lens = model.lens
    key = Key(serial, seat.factory_crc, seat.basis, seat.side, seat.car, seat.redo, seat.seat, outline_status.role_of(rotation),
              cam, model.width, model.height, (lens.fx, lens.fy, lens.cx, lens.cy, tuple(lens.k)))
    return "", Condition(key, rotation, std, band, model)

  def condition(self, serial, cam, now_ns):
    """-> Condition when this camera may be learned now, else None (the reason is counted when it changes)"""
    why, cond = self._why_not(serial, cam, now_ns)
    if self.why.get((serial, cam)) != why:
      self.why[(serial, cam)] = why
      self.count("refused:" + why if why else "usable")
    return cond

  # ---------------------------------------------------------------- learners
  def _file_entries(self):
    """-> the entries of the outline file, or None when it cannot be read (then nothing is written)"""
    try:
      entries, why = record.read(self.outline_path)
    except OSError:
      self.count("outlineUnreadable")
      return None
    if why not in ("", "missing"):
      self.count("outlineIgnored")
    return entries

  def _put(self, serial, role, key, cam):
    """make the file say `cam` (None: nothing) for that camera; other cameras of the same key and other pods stay.  -> True when done"""
    entries = self._file_entries()
    if entries is None:
      return False
    old = next((e for e in entries if e["serial"] == serial), None)
    others = [e for e in entries if e["serial"] != serial]
    base = None if key is None else key.pod()
    cams = []
    if old is not None and base is not None and {k: v for k, v in old.items() if k != "cams"} == base:
      cams = [c for c in old["cams"] if c["role"] != role]
    if cam is not None:
      cams = sorted([*cams, cam], key=lambda c: c["role"])
    new = {**base, "cams": cams} if cams else None
    if new == old:
      return True
    if new is not None:
      others = [*others, new][-record.MAX_PODS:]
    while True:
      try:
        record.write(self.outline_path, others)
        return True
      except ValueError:                        # too large: the oldest entry goes
        if len(others) <= 1:
          self.count("outlineUnwritable")
          return False
        others = others[1:]
      except OSError:
        self.count("outlineUnwritable")
        return False

  def forget(self, serial):
    """the pod is not where it was: its evidence, its noted pictures and its stored outline go"""
    for key in [k for k in self.cameras if k[0] == serial]:
      del self.cameras[key]
    for key in [k for k in self.asking if k[0] == serial]:
      del self.asking[key]
    self.silent = {k for k in self.silent if k[0] != serial}
    self.heard = {k for k in self.heard if k[0] != serial}
    self.source.drop(serial)
    for key in [k for k in self.held if k[0] == serial]:
      del self.held[key]
    for role in outline_status.ROLES:
      self._remove_evidence(serial, role)
    self.status.pop(serial, None)
    if not self._put(serial, None, None, None):
      self.unsynced.add((serial, None))

  def _camera_for(self, cond, now_ns):
    """the learner of this camera under this condition: kept, restored from the file, or new.  None: the angles are far from the learner's,
    not yet long enough to start again"""
    k = cond.key
    cam = self.cameras.get((k.serial, k.role))
    if cam is not None and cam.key == k:
      if turn_deg(cam.rotation, cond.rotation) <= max(PARAMS.max_turn_deg, *cond.std):
        cam.turned_ns = None
        if not cam.owned and self._restore(cam, cond):
          self._sync(cam)
        return cam
      cam.turned_ns = now_ns if cam.turned_ns is None else cam.turned_ns
      if now_ns - cam.turned_ns < TURN_HOLD_NS:
        return None
    if cam is not None:
      self.count("restarted")
      del self.cameras[(k.serial, k.role)]
    self.heard.discard((k.serial, k.role))
    cam = Camera(k, cond.rotation, Learner(Prior(cond.model, k.side)), seen=cond.rotation)
    if not self._restore(cam, cond):
      self._load_evidence(cam, cond)
    self.cameras[(k.serial, k.role)] = cam
    self._sync(cam)
    return cam

  def _restore(self, cam, cond):
    """take the stored outline into `cam` when `validate` accepts it now.  -> True when done"""
    k = cam.key
    entry = next((e for e in self._file_entries() or [] if e["serial"] == k.serial), None)
    if entry is None:
      return False
    ctx = record.Context(k.serial, k.factory_crc, k.basis, k.side, True, "calibrated", k.car, k.redo, k.seat, cond.model, cond.std,
                         False, cond.band, False, False)
    if record.check_keys(entry, k.role, ctx) != "":
      return False
    stored = next(c for c in entry["cams"] if c["role"] == k.role)
    digest = repr((stored["columns"], cond.model.position))
    if digest == cam.tried:
      return False
    if record.validate(entry, k.role, ctx)[1] != "":
      cam.tried = digest
      return False
    cam.learner = Learner(Prior(cond.model, k.side))
    cam.learner.restore(stored["columns"], Evidence(**stored["evidence"]))
    cam.stored, cam.owned = stored, True
    cam.rotation = cam.seen = tuple(float(v) for v in stored["rotation"])
    self.count("restored")
    return True

  def _sync(self, cam):
    """the file and the status follow the learner.  A learner that never had a line leaves the stored one alone."""
    k, learner = cam.key, cam.learner
    part = None
    if learner.state == "learned":
      cam.owned = True
      columns = list(learner.columns)
      if cam.stored is not None and cam.stored["columns"] == columns \
         and (learner.restored or turn_deg(cam.stored["rotation"], cam.seen) <= PARAMS.max_turn_deg):
        part = cam.stored
      else:
        cam.stored = None
        part = {"role": k.role, "width": k.width, "height": k.height, "rotation": list(cam.seen), "columns": columns,
                "evidence": asdict(learner.evidence)}
    if not cam.owned or self._put(k.serial, k.role, k, part):
      self.unsynced.discard((k.serial, k.role))
    else:
      self.unsynced.add((k.serial, k.role))
    if cam.owned:
      self._remove_evidence(k.serial, k.role)
    elif learner.blocks >= cam.saved_blocks + EVIDENCE_EVERY:
      self._save_evidence(cam)
    pod = self.status.get(k.serial)
    if pod is None or pod["seat"] != k.seat:
      pod = self.status[k.serial] = {"seat": k.seat, "cams": {}}
    pod["cams"][k.role] = (learner.state, learner.progress)

  # ---------------------------------------------------------------- evidence over a restart
  def _evidence_path(self, serial, role):
    return os.path.join(self.root, EVIDENCE_NAME.format(f"{zlib.crc32(serial.encode()):08x}", role))

  def _remove_evidence(self, serial, role):
    try:
      os.unlink(self._evidence_path(serial, role))
    except FileNotFoundError:
      pass
    except OSError:
      self.count("evidenceUnwritable")

  def _save_evidence(self, cam):
    path = self._evidence_path(cam.key.serial, cam.key.role)
    try:
      os.makedirs(self.root, exist_ok=True)
      fd = os.open(path + ".tmp", os.O_WRONLY | os.O_CREAT | os.O_TRUNC | os.O_NOFOLLOW, 0o600)
      with os.fdopen(fd, "wb") as f:
        np.savez(f, key=np.array(repr(cam.key)), rotation=np.array(cam.seen), **cam.learner.dump())
      os.replace(path + ".tmp", path)
      cam.saved_blocks = cam.learner.blocks
    except OSError:
      self.count("evidenceUnwritable")

  def _load_evidence(self, cam, cond):
    """the evidence of the same seat, lens, side and camera, seen at the same angles.  Anything else is left alone or ignored."""
    path = self._evidence_path(cam.key.serial, cam.key.role)
    try:
      fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK | os.O_NOFOLLOW)
      with os.fdopen(fd, "rb") as f:
        st = os.fstat(f.fileno())
        if not outline_status.safe_file(st) or st.st_size > MAX_EVIDENCE_BYTES:
          self.count("evidenceRefused")
          return
        with np.load(f, allow_pickle=False) as data:
          rotation = tuple(float(v) for v in data["rotation"])
          if str(data["key"]) != repr(cam.key) or turn_deg(rotation, cond.rotation) > max(PARAMS.max_turn_deg, *cond.std):
            return
          cam.learner.load(data)
      cam.rotation = cam.seen = rotation
      cam.saved_blocks = cam.learner.blocks
      self.count("continued")
    except FileNotFoundError:
      pass
    except Exception:
      self.count("evidenceRefused")

  def stop(self):
    """at exit: the evidence collected since the last store"""
    for cam in self.cameras.values():
      if not cam.owned and cam.learner.blocks > cam.saved_blocks:
        self._save_evidence(cam)
    self.source.clear()

  # ---------------------------------------------------------------- the pictures
  def wanted(self, now_ns):
    """the (serial, wire camera) that want a picture NOW: everything right, the car fast enough, and enough road since the newest one"""
    if not self.on or now_ns - self.speed_ns > SPEED_STALE_NS or self.speed <= PARAMS.speed_min:
      return set()
    out = set()
    odo = self.motion[-1][2]
    for serial, s in self.snaps.items():
      for physical in s.cams:
        cond = self.condition(serial, physical, now_ns)
        if cond is None:
          continue
        cam = self.cameras.get((serial, cond.key.role))
        if cam is not None and cam.key == cond.key:
          if cam.learner.state == "gaveUp" or cam.learner.paused:
            continue
          if cam.learner.gate.road is not None and 0 <= odo - cam.road_at < cam.learner.spacing:
            continue
        out.add((serial, physical))
    return out

  def motion_at(self, t_ns):
    """-> (speed, odometer, stops) at `t_ns`; "wait" when the message after it has not come yet; None when it cannot be known"""
    return self._at(self.motion, t_ns, SPEED_STALE_NS,
                    lambda a, b, f: (a[1] + f * (b[1] - a[1]), a[2] + f * (b[2] - a[2]), a[3]))

  def condition_at(self, key, t_ns):
    """-> the Condition in force at `t_ns`, angles interpolated; "wait"; None"""
    def mix(a, b, f):
      x, y = a[1], b[1]
      if x is None or y is None or x.key != y.key:
        return None
      return Condition(x.key, tuple(p + f * (q - p) for p, q in zip(x.rotation, y.rotation, strict=True)), y.std, y.band, y.model)
    return self._at(self.angles.get(key, ()), t_ns, SNAPSHOT_STALE_NS, mix)

  @staticmethod
  def _at(history, t_ns, gap_ns, mix):
    if not history or t_ns > history[-1][0]:
      return "wait" if history and t_ns - history[-1][0] <= gap_ns else None
    after = None
    for sample in reversed(history):
      if sample[0] == t_ns:
        return mix(sample, sample, 0.0)
      if sample[0] < t_ns:
        if after[0] - sample[0] > gap_ns:
          return None
        return mix(sample, after, (t_ns - sample[0]) / (after[0] - sample[0]) if after[0] > sample[0] else 0.0)
      after = sample
    return None

  def process(self, now_ns):
    """ask for pictures and take at most one.  -> True when one was loaded"""
    if not self.on:
      return False
    wanted = self.wanted(now_ns)
    self.source.want(wanted, now_ns)
    self._listen(wanted, now_ns)
    keys = [(serial, physical) for serial, s in self.snaps.items() for physical in s.cams]
    for key in sorted(keys, key=lambda k: self.served.get(k, 0)):              # the one served longest ago first
      shot = self.held.pop(key, None) or self.source.take(key, now_ns)
      if shot is None:
        continue
      motion, then = self.motion_at(shot.t_ns), self.condition_at(key, shot.t_ns)
      if motion == "wait" or then == "wait":
        self.held[key] = shot
        continue
      current = self.condition(*key, now_ns)
      if motion is None or then is None or current is None or then.key != current.key \
         or turn_deg(then.rotation, current.rotation) > PARAMS.max_turn_deg:
        self.count("stalePicture")
        continue
      if self._picture(key, shot, then, current, motion, now_ns):
        self.served[key] = now_ns
        return True
    return False

  def _listen(self, wanted, now_ns):
    """requests that nothing answers are normal for a while; over `SILENT_NS` of asking they are a fact to report.  Never a fault, and the
    learner counts no road for them"""
    step = 0 if self.listened_ns is None else max(0, min(now_ns - self.listened_ns, int(PARAMS.max_step_s * 1e9)))
    self.listened_ns = now_ns
    for key in wanted:
      self.asking[key] = self.asking.get(key, 0) + step
      if self.asking[key] >= SILENT_NS:
        role = self._role_of(key)
        if role is not None and (key[0], role) not in self.silent:
          self.silent.add((key[0], role))
          self.count("sourceSilent")
          if self.log is not None:
            self.log(f"podoutlined: no pictures from the {role} camera in {SILENT_NS / 60e9:.0f} minutes of asking")

  def _heard(self, key, role):
    """a picture of this camera has loaded"""
    self.asking.pop(key, None)
    self.silent.discard((key[0], role))
    self.heard.add((key[0], role))

  def _role_of(self, key):
    s = self.snaps.get(key[0])
    return None if s is None or key[1] not in s.cams else outline_status.role_of(s.cams[key[1]][0])

  def _note(self, serial, role):
    """why this camera is not getting on, or why its line is not to be used now, for the status file"""
    cam = self.cameras.get((serial, role))
    if cam is not None and cam.learner.state == "gaveUp":
      learner = cam.learner
      if learner.judged and learner.prior.front and not PARAMS.front_fit_min_deg <= learner.fit <= PARAMS.front_fit_max_deg:
        return "frontFit"
      if learner.candidate is not None and horizon_bulge(learner.candidate, learner.prior) > PARAMS.horizon_bulge_deg:
        return "horizon"
    if (serial, role) in self.silent:
      return "sourceSilent"
    # a learned line nothing has been looked at with since this process or this learner began (the pod may have been turned while parked)
    learned = self.status.get(serial, {}).get("cams", {}).get(role, ("",))[0] == "learned"
    return "unconfirmed" if learned and (serial, role) not in self.heard else ""

  def _picture(self, shot_key, shot, then, current, motion, now_ns):
    k = current.key
    speed, odo, stops = motion
    used = []
    try:
      cam = self._camera_for(current, now_ns)
      if cam is None:
        return False

      def load():
        used.append(True)
        grey = self.source.load(shot, k.width // 4, k.height // 4)
        if grey is None:
          self.count("decodeFailed")
          self.missed += 1
          if self.missed == SOURCE_SILENT:
            self.count("sourceSilent")
        else:
          self.missed, cam.seen = 0, then.rotation
          self._heard(shot_key, k.role)
        return grey

      stopped, cam.stops, cam.road_at = stops != cam.stops, stops, odo
      event = cam.learner.picture(shot.t_ns / 1e9, speed, load, road=odo, stopped=stopped)
      if event == "dark":
        self.count("darkBlock")
      if event is not None:
        self._sync(cam)
      else:
        self.status.get(k.serial, {}).get("cams", {})[k.role] = (cam.learner.state, cam.learner.progress)
    except (ValueError, KeyError):                    # e.g. no open road in the picture, the body plane not in it
      self.count("pictureRefused")
    return bool(used)

  # ---------------------------------------------------------------- the slow work
  def housekeeping(self, now_ns):
    """once a second: the switch, the seat file, the lenses, restored outlines, failed writes"""
    self.on = outline_status.switched_on(self.params.get(KEY_SWITCH))
    source = self.recorded_source if outline_status.switched_on(self.params.get(KEY_RECORDED)) else self.pod_source
    if not self.on or source is not self.source:
      self.source.clear()                              # not needed any more: nothing is asked for or decoded
      self.held = {}
    self.source = source
    if not self.on:
      self.cameras = {}
      self.asking, self.silent, self.heard, self.listened_ns = {}, set(), set(), None
      return
    self._read_seats()
    for serial in list(self.snaps):
      try:
        self.lenses[serial] = self.lens_of(serial)
      except Exception:
        self.lenses[serial] = None
        self.count("lensUnreadable")
    if self.seats is not None:
      entries = self._file_entries() or []
      for e in entries:
        seat = self.seats.get(e["serial"])
        if seat is not None and seat.seat != e["seat"]:          # ended or given anew: the old outline is dropped at once
          self.forget(e["serial"])
      for (serial, role), cam in list(self.cameras.items()):
        seat = self.seats.get(serial)
        if seat is None or seat.seat != cam.key.seat:
          del self.cameras[(serial, role)]
      for serial, pod in list(self.status.items()):
        seat = self.seats.get(serial)
        if seat is not None and seat.seat != pod["seat"]:
          del self.status[serial]
    for serial, s in self.snaps.items():
      for physical in s.cams:
        cond = self.condition(serial, physical, now_ns)
        if cond is not None:
          try:
            self._camera_for(cond, now_ns)         # restores a stored outline without waiting for a picture
          except ValueError:
            self.count("cameraRefused")
    for serial, role in list(self.unsynced):
      if role is None:
        if self._put(serial, None, None, None):
          self.unsynced.discard((serial, role))
      elif (serial, role) in self.cameras:
        self._sync(self.cameras[(serial, role)])
      else:
        self.unsynced.discard((serial, role))

  def write_status(self, now_ns):
    """the status file, at once when it changed and every HEARTBEAT_NS for the heartbeat"""
    if not self.on or (not self.status and self.status_written is None):
      return
    pods = {s: {"seat": p["seat"], "cams": {r: (*v[:2], self._note(s, r)) for r, v in p["cams"].items()}} for s, p in self.status.items()}
    said = {s: (p["seat"], p["cams"]) for s, p in pods.items()}
    if said == self.status_written and now_ns - self.status_ns < HEARTBEAT_NS:
      return
    try:                                          # synced to the disk only when the content changed: the heartbeat must not stall other writers
      outline_status.write(self.status_path, pods, self.boot_id, now_ns, sync=said != self.status_written)
    except (OSError, ValueError):
      self.count("statusUnwritable")
      return
    self.status_written, self.status_ns = said, now_ns

  def tick(self, now_ns):
    """one main-loop pass.  -> True when a picture was decoded.  Never raises."""
    decoded = False
    try:
      if now_ns >= self.next_slow_ns:
        self.next_slow_ns = now_ns + HOUSEKEEPING_NS
        self.housekeeping(now_ns)
      decoded = self.process(now_ns)
      self.write_status(now_ns)
    except Exception:
      self.count("fault")
    return decoded

  def ingest(self, handler, msg, now_ns):
    try:
      handler(msg, now_ns)
    except Exception:
      self.count("badInput")


HANDLERS = {"podCalibration": "on_calibration", "podLinkState": "on_link_state", "podEncodeIdx": "on_encode", "carState": "on_car_state"}


def lens_reader(params):
  """-> lens_of(serial): the cameras of the calibration file the pod's preference entry names"""
  from openpilot.starpilot.sidepod import preferences

  def lens_of(serial):
    entry = preferences.effective(params).pod(serial)
    if entry is None or not entry.calibration:
      return None
    cal = calibration.load(entry.calibration, serial, preferences.calibration_dir())
    return None if cal is None else cal.cameras
  return lens_of


def main():  # pragma: no cover - needs sockets
  from openpilot.cereal import messaging
  from openpilot.common import pod_isolation
  from openpilot.common.params import Params
  from openpilot.starpilot.sidepod.podlog.log import podlog
  os.nice(19)                                     # this process and the decoder it starts run behind everything else
  pin_to_small_cores()
  params = Params()
  daemon = OutlineDaemon(params, pod_isolation.pod_root(), lens_reader(params), log=podlog.info)
  socks = {n: messaging.sub_sock(n, conflate=n in ("podCalibration", "carState")) for n in HANDLERS}
  last_stats, last_log = {}, time.monotonic()
  stopped = []      # the signal only sets this: an exception raised inside a failing capnp read crashes pycapnp 2.1.0
  for sig in (signal.SIGINT, signal.SIGTERM):
    signal.signal(sig, lambda signum, frame: stopped.append(signum))
  while not stopped:
    now = daemon.clock_ns()
    for n, s in socks.items():
      for m in messaging.drain_sock(s):
        daemon.ingest(getattr(daemon, HANDLERS[n]), m, now)
    if not daemon.tick(now):
      time.sleep(0.05)
    if time.monotonic() - last_log > 10.0 and daemon.stats != last_stats:
      last_stats, last_log = dict(daemon.stats), time.monotonic()
      podlog.info(f"podoutlined stats {last_stats}")
  daemon.stop()
  podlog.info(f"podoutlined stopped by signal {stopped[0]}")


if __name__ == "__main__":
  main()
