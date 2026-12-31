"""podoutlined: learns, per pod camera, where our own car ends in the picture.  It runs only while the car is started and the switch
`SidePodOutlineLearner` is on (default off).  Nothing in the tracker reads what it learns.

While driving it only NOTES which recorded key pictures were taken under good conditions (file position, time, speed).  It decodes and
learns only while the car STANDS, at lowest priority; no picture is decoded while the car moves.  Evidence and the list of noted pictures
live in this process: they are lost when it stops.

Inputs: `podCalibration` (status, side, mounting, stated errors, band, reasons), the seat file of podcalibd, the pod's calibration file
(lens), `podLinkState` (the video file names), `podEncodeIdx` (where each picture lies), `carState` (speed, standstill).
Writes, both under the pod root, atomically, mode 0600: the outline file (one entry per pod) and the status file (`podcal/outline_status.py`,
with a heartbeat).  Publishes no message and writes no Params.  Never logs an outline, a serial or a path.

Refusals, all closed: no fresh calibration, not calibrated, side not confirmed, invalid mount band, disagreeing sources, suspect height,
stated angle error above its ceiling, no usable seat, a redo not yet applied, no lens.  A reduced mount band is usable.  A new or ended seat,
a counted "moved" event, an invalid band or a turn of more than `max_turn_deg` drops the evidence and the stored outline of the pod.
"""
from collections import deque
from dataclasses import asdict, dataclass
import math
import os
import re
import signal
import time

import numpy as np

from openpilot.starpilot.sidepod import calibration, outline_video
from openpilot.starpilot.sidepod.bodylearn import record
from openpilot.starpilot.sidepod.bodylearn.learner import Evidence, Learner, Prior
from openpilot.starpilot.sidepod.bodylearn.params import PARAMS
from openpilot.starpilot.sidepod.podcal import msg as pm
from openpilot.starpilot.sidepod.podcal import outline_status
from openpilot.starpilot.sidepod.podcal import seat as seat_mod

KEY_SWITCH = outline_status.KEY_SWITCH
KEY_RESET = "SidePodCalibrationReset"
SEAT_NAME = "podcalibd_seat.json"

SNAPSHOT_STALE_NS = 2_000_000_000     # `podCalibration` comes at 4 Hz
SPEED_STALE_NS = 500_000_000
HOUSEKEEPING_NS = 1_000_000_000
HEARTBEAT_NS = 2_000_000_000
STAND_SPEED = 0.3                     # m/s: below this, and `standstill`, the car stands
QUEUE_MAX = 4000                      # noted pictures per camera (about an hour of key pictures); the oldest go first
ITEMS_PER_PASS = 200                  # noted pictures looked at in one pass (at most one of them is decoded)
_DIRECTORY = re.compile(r"[^/\\]+--(0|[1-9][0-9]{0,5})")
_FILE = re.compile(r"pod_[lr][fr]\.(hevc|h264)")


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
class Picture:
  cond: Condition
  t: float
  speed: float
  place: tuple                        # (slot, wire camera, segment number) until the file is known
  offset: int
  length: int
  codec: str
  path: str | None


@dataclass
class Camera:
  key: Key
  rotation: tuple                     # the one the learner's lines belong to
  learner: Learner
  stored: dict | None                 # the camera part of the file this learner was restored from


KNOCK = "knock"


def turn_deg(a, b):
  c = (float(np.trace(np.reshape(a, (3, 3)).T @ np.reshape(b, (3, 3)))) - 1.0) / 2.0
  return math.degrees(math.acos(max(-1.0, min(1.0, c))))


class OutlineDaemon:
  def __init__(self, params, root, lens_of, decode=outline_video.decode_key_picture, clock_ns=boot_ns, boot_id=None, log=None):
    """`lens_of(serial)` -> the cameras of that pod's calibration file ({wire camera: CameraModel}) or None"""
    self.params, self.root, self.lens_of, self.decode, self.clock_ns, self.log = params, root, lens_of, decode, clock_ns, log
    self.boot_id = outline_status.boot_id() if boot_id is None else boot_id
    self.outline_path = os.path.join(root, outline_status.OUTLINE_NAME)
    self.status_path = os.path.join(root, outline_status.STATUS_NAME)
    self.seat_path = os.path.join(root, SEAT_NAME)
    self.on = False
    self.stats = {}
    self.why = {}                       # (serial, wire camera) -> the refusal last counted
    self.snaps, self.slots, self.lenses = {}, {}, {}
    self.events, self.disturbances = {}, {}
    self.seats = None                   # the seat file as last read; None: cannot be read
    self.speed, self.standstill, self.speed_ns = 0.0, False, 0
    self.route, self.paths = "", {}     # (slot, wire camera, segment) -> video file
    self.queues = {}                    # (serial, wire camera) -> deque of Picture | KNOCK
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
      if any(band == pm.MOUNT_INVALID for _, _, band in s.cams.values()):
        self.forget(s.serial)
      if s.disturbances > self.disturbances.get(s.serial, s.disturbances):
        for (serial, _), q in self.queues.items():
          if serial == s.serial:
            q.append(KNOCK)
      self.disturbances[s.serial] = s.disturbances

  def on_car_state(self, msg, now_ns):
    cs = msg.carState
    v = float(cs.vEgo)
    if math.isfinite(v):
      self.speed, self.standstill, self.speed_ns = abs(v), bool(cs.standstill), now_ns

  def on_link_state(self, msg, now_ns):
    for lp in msg.podLinkState.pods:
      serial, slot = str(lp.serial), int(lp.slot)
      self.slots[slot] = serial
      rec = lp.recording
      directory = str(rec.directory)
      if not _DIRECTORY.fullmatch(directory):
        continue
      route, _, number = directory.rpartition("--")
      if route != self.route:
        self.route, self.paths = route, {}
        for q in self.queues.values():             # a segment number of another drive must not find this drive's file
          for item in q:
            if item is not KNOCK and item.path is None:
              item.place = (-1, -1, -1)
      segment = int(number)
      for cam, name in enumerate(rec.files):
        name = str(name)
        if cam > 1 or not _FILE.fullmatch(name) or (slot, cam, segment) in self.paths:
          continue
        path = self.paths[(slot, cam, segment)] = os.path.join(self.root, directory, name)
        for q in self.queues.values():
          for item in q:
            if item is not KNOCK and item.path is None and item.place == (slot, cam, segment):
              item.path = path

  def on_encode(self, msg, now_ns):
    """note one recorded key picture, when everything is right at this moment"""
    m = msg.podEncodeIdx
    if not self.on or not m.written or int(m.flags) & 3 != 3 or int(m.segmentNum) < 0:
      return
    serial, cam = self.slots.get(int(m.pod)), int(m.cam)
    codec = str(m.codec)
    if serial is None or cam not in (0, 1) or codec not in outline_video.CODECS or now_ns - self.speed_ns > SPEED_STALE_NS:
      return
    cond = self.condition(serial, cam, now_ns)
    if cond is None:
      return
    if int(m.width) * cond.key.height != int(m.height) * cond.key.width:          # a cropped video would put the outline elsewhere
      self.count("videoShape")
      return
    place = (int(m.pod), cam, int(m.segmentNum))
    q = self.queues.get((serial, cam))
    if q is None:
      q = self.queues[(serial, cam)] = deque(maxlen=QUEUE_MAX)
    t = (int(m.midExposureNs) or int(m.rxNs) or now_ns) / 1e9
    q.append(Picture(cond, t, self.speed, place, int(m.fileOffset), int(m.length), codec, self.paths.get(place)))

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
              model.width, model.height, (lens.fx, lens.fy, lens.cx, lens.cy, tuple(lens.k)))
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
    for key in [k for k in self.queues if k[0] == serial]:
      del self.queues[key]
    self.status.pop(serial, None)
    if not self._put(serial, None, None, None):
      self.unsynced.add((serial, None))

  def _camera_for(self, cond):
    """the learner of this camera under this condition: kept, restored from the file, or new"""
    k = cond.key
    cam = self.cameras.get((k.serial, k.role))
    if cam is not None and cam.key == k and turn_deg(cam.rotation, cond.rotation) <= PARAMS.max_turn_deg:
      return cam
    if cam is not None:
      self.count("restarted")
      del self.cameras[(k.serial, k.role)]
    learner = Learner(Prior(cond.model, k.side))
    stored, rotation = None, cond.rotation
    entry = next((e for e in self._file_entries() or [] if e["serial"] == k.serial), None)
    if entry is not None:
      ctx = record.Context(k.serial, k.factory_crc, k.basis, k.side, True, "calibrated", k.car, k.redo, k.seat, cond.model, cond.std,
                           False, cond.band, False, False)
      if record.validate(entry, k.role, ctx)[1] == "":
        stored = next(c for c in entry["cams"] if c["role"] == k.role)
        rotation = tuple(float(v) for v in stored["rotation"])
        learner.restore(stored["columns"], Evidence(**stored["evidence"]))
        self.count("restored")
    cam = self.cameras[(k.serial, k.role)] = Camera(k, rotation, learner, stored)
    self._sync(cam)
    return cam

  def _sync(self, cam):
    """the file and the status follow the learner"""
    k, learner = cam.key, cam.learner
    part = None
    if learner.state == "learned":
      columns = list(learner.columns)
      if cam.stored is not None and cam.stored["columns"] == columns:
        part = cam.stored
      else:
        cam.stored = None
        part = {"role": k.role, "width": k.width, "height": k.height, "rotation": list(cam.rotation), "columns": columns,
                "evidence": asdict(learner.evidence)}
    if self._put(k.serial, k.role, k, part):
      self.unsynced.discard((k.serial, k.role))
    else:
      self.unsynced.add((k.serial, k.role))
    pod = self.status.get(k.serial)
    if pod is None or pod["seat"] != k.seat:
      pod = self.status[k.serial] = {"seat": k.seat, "cams": {}}
    pod["cams"][k.role] = (learner.state, learner.progress)

  # ---------------------------------------------------------------- the pictures
  def may_decode(self, now_ns):
    """only with a fresh speed and the car STANDING (the process itself runs only while the car is started: `supervisor.sidepod_outline`)"""
    return self.on and now_ns - self.speed_ns <= SPEED_STALE_NS and self.standstill and self.speed < STAND_SPEED

  def process(self, now_ns):
    """take noted pictures, at most one decode.  -> True when a picture was decoded"""
    if not self.may_decode(now_ns):
      return False
    self._read_seats()
    for (serial, cam), q in self.queues.items():
      current = self.condition(serial, cam, now_ns) if q else None
      if current is None:                                           # waits: nothing is learned while something is wrong
        continue
      decoded = False
      for _ in range(ITEMS_PER_PASS):
        if not q or decoded:
          break
        item = q.popleft()
        if item is KNOCK:
          c = self.cameras.get((serial, current.key.role))
          if c is not None:
            c.learner.pause(True)                     # the unfinished block goes, sampling is fast again
            c.learner.pause(False)
            c.learner.knock()
          continue
        if item.cond.key != current.key:
          self.count("stalePicture")
          continue
        decoded = self._picture(item)
      if decoded:
        return True
    return False

  def _picture(self, item):
    k = item.cond.key
    used = []

    def load():
      used.append(True)
      if item.path is None:
        return None
      grey = self.decode(item.path, item.offset, item.length, item.codec, item.place[1], k.width // 4, k.height // 4)
      if grey is None:
        self.count("decodeFailed")
      return grey

    try:
      cam = self._camera_for(item.cond)
      if cam.learner.picture(item.t, item.speed, load) is not None:
        self._sync(cam)
      else:
        self.status[k.serial]["cams"][k.role] = (cam.learner.state, cam.learner.progress)
    except (ValueError, KeyError):                    # e.g. no open road in the picture, the body plane not in it
      self.count("pictureRefused")
    return bool(used)

  # ---------------------------------------------------------------- the slow work
  def housekeeping(self, now_ns):
    """once a second: the switch, the seat file, the lenses, restored outlines, failed writes"""
    self.on = outline_status.switched_on(self.params.get(KEY_SWITCH))
    if not self.on:
      self.queues, self.cameras = {}, {}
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
            self._camera_for(cond)                 # restores a stored outline without waiting for a stop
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
    said = {s: (p["seat"], dict(p["cams"])) for s, p in self.status.items()}
    if said == self.status_written and now_ns - self.status_ns < HEARTBEAT_NS:
      return
    try:
      outline_status.write(self.status_path, self.status, self.boot_id, now_ns)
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
  podlog.info(f"podoutlined stopped by signal {stopped[0]}")


if __name__ == "__main__":
  main()
