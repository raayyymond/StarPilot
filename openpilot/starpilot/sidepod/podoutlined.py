"""podoutlined: learns, per pod camera, where our own car ends in the picture.  It runs while the car is started and the switch
`SidePodOutlineLearner` is on (default off), never with the car switched off.  Nothing in the tracker reads what it learns.

The owner requires learning WHILE DRIVING.  This is NOT met yet: the pictures come from `outline_source.py`, the one replaceable part, and
the source in place delivers only while the car stands.  Evidence and noted pictures live in this process: they are lost when it stops.

Inputs: `podCalibration` (status, side, mounting, stated errors, band, reasons), the seat file of podcalibd, the pod's calibration file
(lens), `carState` (speed, standstill), and what the picture source watches (`podLinkState`, `podEncodeIdx`).
Writes, both under the pod root, atomically, mode 0600: the outline file (one entry per pod) and the status file (`podcal/outline_status.py`,
with a heartbeat).  Publishes no message and writes no Params.  Never logs an outline, a serial or a path.

Refusals, all closed: no fresh calibration, not calibrated, side not confirmed, invalid mount band, disagreeing sources, suspect height,
stated angle error above its ceiling, no usable seat, a redo not yet applied, no lens.  A reduced mount band is usable.
A STORED outline is removed only when its seat ends or changes, the pod is counted as moved, or new evidence contradicts it.  Never because
of the angles or one mount band: while they are off, podcalibd publishes no id and the outline is kept.  The learner keeps its evidence while
the angles stay within max(`max_turn_deg`, stated error) of its own; beyond that for `TURN_HOLD_NS` it starts a new one beside the stored one.
"""
from dataclasses import asdict, dataclass
import math
import os
import signal
import time

import numpy as np

from openpilot.starpilot.sidepod import calibration, outline_source, outline_video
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
TURN_HOLD_NS = 60_000_000_000         # the angles must stay far off this long before a new learner starts
ITEMS_PER_PASS = 200                  # pictures looked at in one pass (at most one of them is loaded)
SOURCE_SILENT = 20                    # pictures in a row that did not arrive: counted as `sourceSilent`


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


def turn_deg(a, b):
  c = (float(np.trace(np.reshape(a, (3, 3)).T @ np.reshape(b, (3, 3)))) - 1.0) / 2.0
  return math.degrees(math.acos(max(-1.0, min(1.0, c))))


class OutlineDaemon:
  def __init__(self, params, root, lens_of, decode=outline_video.decode_key_picture, clock_ns=boot_ns, boot_id=None, log=None):
    """`lens_of(serial)` -> the cameras of that pod's calibration file ({wire camera: CameraModel}) or None"""
    self.params, self.root, self.lens_of, self.clock_ns, self.log = params, root, lens_of, clock_ns, log
    self.boot_id = outline_status.boot_id() if boot_id is None else boot_id
    self.outline_path = os.path.join(root, outline_status.OUTLINE_NAME)
    self.status_path = os.path.join(root, outline_status.STATUS_NAME)
    self.source = outline_source.RecordedPictures(root, decode, self.count)
    self.missed = 0
    self.seat_path = os.path.join(root, SEAT_NAME)
    self.on = False
    self.stats = {}
    self.why = {}                       # (serial, wire camera) -> the refusal last counted
    self.snaps, self.lenses = {}, {}
    self.events, self.disturbances = {}, {}
    self.seats = None                   # the seat file as last read; None: cannot be read
    self.speed, self.standstill, self.speed_ns = 0.0, False, 0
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

  def knock(self, serial):
    """the pod was disturbed: the unfinished block and the pictures not yet taken go, sampling is fast again"""
    self.source.drop(serial)
    for (s, _), cam in self.cameras.items():
      if s == serial:
        cam.learner.pause(True)
        cam.learner.pause(False)
        cam.learner.knock()

  def on_car_state(self, msg, now_ns):
    cs = msg.carState
    v = float(cs.vEgo)
    if math.isfinite(v):
      self.speed, self.standstill, self.speed_ns = abs(v), bool(cs.standstill), now_ns

  def on_link_state(self, msg, now_ns):
    self.source.on_link_state(msg)

  def on_encode(self, msg, now_ns):
    if self.on:
      self.source.on_encode(msg, now_ns, self.speed if now_ns - self.speed_ns <= SPEED_STALE_NS else None, self.condition)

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
    self.source.drop(serial)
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
    cam = Camera(k, cond.rotation, Learner(Prior(cond.model, k.side)), seen=cond.rotation)
    self._restore(cam, cond)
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
    pod = self.status.get(k.serial)
    if pod is None or pod["seat"] != k.seat:
      pod = self.status[k.serial] = {"seat": k.seat, "cams": {}}
    pod["cams"][k.role] = (learner.state, learner.progress)

  # ---------------------------------------------------------------- the pictures
  def may_deliver(self, now_ns):
    return self.on and self.source.ready(self.speed, self.standstill, now_ns - self.speed_ns <= SPEED_STALE_NS)

  def process(self, now_ns):
    """take pictures from the source, at most one loaded.  -> True when one was"""
    if not self.may_deliver(now_ns):
      return False
    self._read_seats()
    for key in self.source.waiting():
      current = self.condition(*key, now_ns)
      if current is None:                                           # waits: nothing is learned while something is wrong
        continue
      for _ in range(ITEMS_PER_PASS):
        shot = self.source.take(key)
        if shot is None:
          break
        if shot.cond.key != current.key or turn_deg(shot.cond.rotation, current.rotation) > PARAMS.max_turn_deg:
          self.count("stalePicture")
          continue
        if self._picture(shot, current, now_ns):
          return True
    return False

  def _picture(self, shot, current, now_ns):
    k = current.key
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
          self.missed, cam.seen = 0, shot.cond.rotation
        return grey

      if cam.learner.picture(shot.t, shot.speed, load) is not None:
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
      self.source.clear()
      self.cameras = {}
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
    said = {s: (p["seat"], dict(p["cams"])) for s, p in self.status.items()}
    if said == self.status_written and now_ns - self.status_ns < HEARTBEAT_NS:
      return
    try:                                          # synced to the disk only when the content changed: the heartbeat must not stall other writers
      outline_status.write(self.status_path, self.status, self.boot_id, now_ns, sync=said != self.status_written)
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
