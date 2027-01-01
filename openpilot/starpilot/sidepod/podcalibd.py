"""podcalibd: the pod calibration daemon (design POD_CALIBRATION_DESIGN.md 8.1, 8.2, 8.5; package C4).

It adds no calibration behaviour of its own.  The library (`podcal.facade.PodCalibrator`, one per pod serial) decides everything; this
process turns bus messages into the library's feeds, steps the library at 4 Hz, validates what it returns and publishes `podCalibration`.

Inputs (subscribed in `main`; rates are the services' nominal rates)
  podImu 100 Hz (batches)   podLanes 80 Hz (2 pods x 2 cameras x 20 Hz)   podLinkState 2 Hz   accelerometer + gyroscope ~104 Hz each
  deviceMotion 20 Hz   extrinsicsCalibration 4 Hz   carState 100 Hz   carParams (0.02 Hz: until the first one the generic car is used)   modelV2 20 Hz
  podDetections (20 Hz per camera) is read ONLY for the height estimator's shadow mode (`podcal/shadow.py`: an enqueue; the daemon never calibrates
  from it; the library's `feed_object` stays unfed, the design does not define "expands" from detections).
Output: `podCalibration` at 4 Hz (one message, every pod), never logged by loggerd (a pod service; podlogd records it).
Params: reads `SidePodPreferences` (side preference), `SidePodCalibrationReset` ("<generation>:<serial or all>", polled at 1 Hz), reads and
  writes `SidePodCalibration` (the library's store, atomic through Params).  Nothing stock is written.
Files under the pod root: the redo generation last handled, the height shadow's, and `podcalibd_seat.json` (`podcal/seat.py`): a random seat
number per pod, ended at once by a "moved" event, a redo, another confirmed side or another car, and given anew only while the pod is
calibrated with its side confirmed and its camera order settled.  The redo file is written after the seat file.
The outline fields of the message (`outlineState`, `outlineProgress`, `outlineId`) are off / 0 / 0 unless the switch
`SidePodOutlineLearner` is on (default off); then `outline_publish.py` fills them from what the learner process wrote.

What is assumed about each pod (`podcal/record.py`): the camera order comes from the camera positions the pod announces in
`podLinkState` (two consecutive messages must agree), the chip axes and lenses from the optional `podRecord` of the calibration file
named by the pod's preference entry (read again when the file changes).  A change rebuilds that pod's calibrator, and a stored calibration
learned under other assumptions is dropped.  A file or block that cannot be used is refused: built-in values, a `recordRefused:<reason>`
count and one log line per change (slot and reason only).

Clock: ONE clock, the comma boot clock in seconds (`ns / 1e9`).  Messages stamped with CLOCK_MONOTONIC (cereal Python publishers, sensord) are
converted once at arrival (`mono_offset_ns`, refreshed every main-loop pass); pod messages are already on the boot clock.  Only `step`
advances the library's clock.  A stamp more than PAST_NS behind or FUTURE_NS ahead of the arrival is refused and counted.

Fail-safe (design 9 and the owner's rule that bad data never calibrates)
  * every handler runs inside `ingest`; an exception is counted and the pods read `invalid` for FAULT_HOLD_NS; the process never dies for
    bad input.  An exception inside the library for one pod puts THAT pod's status to `invalid` for the hold, drops its inputs meanwhile and
    rebuilds its calibrator (restored from the stored record) at the end of the hold.
  * non-finite, absurd, duplicated and out-of-order samples, unknown enum values and malformed messages are refused before the library and
    counted (`stats`).
  * the output of every pod is checked before publishing (finite, rotations orthonormal, sigmas positive, range in 0..15 m, progress 100 iff
    calibrated); a pod that fails reads `invalid` with range 0 and is counted.
  * a stalled pod IMU is the library's `imuDead`; a stalled comma IMU or carState is `unsynced` (range 0).  The message has no `Req` value for
    "input stalled", so `waitingFor` cannot name it (listed as a schema gap).
Single thread: every library call is made from the main loop.
"""
import dataclasses
import math
import os
import re
import signal
import stat
import time

import numpy as np

from openpilot.starpilot.sidepod.podcal import car as car_mod
from openpilot.starpilot.sidepod.podcal import factory as fac
from openpilot.starpilot.sidepod.podcal import lane_range
from openpilot.starpilot.sidepod.podcal import mount
from openpilot.starpilot.sidepod.podcal import msg as pm
from openpilot.starpilot.sidepod.podcal import record as record_mod
from openpilot.starpilot.sidepod.podcal import outline_status
from openpilot.starpilot.sidepod.podcal import seat as seat_mod
from openpilot.starpilot.sidepod.outline_publish import OutlinePublisher
from openpilot.starpilot.sidepod.podcal import shadow as shadow_mod
from openpilot.starpilot.sidepod.podcal import store as store_mod
from openpilot.starpilot.sidepod.podcal.facade import PodCalibrator
from openpilot.starpilot.sidepod.podcal.lane_direction import LaneLine

# ---- constants
VERSION = 2
STEP_PERIOD_NS = 250_000_000          # 4 Hz
STEP_SLACK_NS = 1_000_000             # a pass this early still steps (grid jitter of the caller)
SLOW_PERIOD_S = 1.0                   # preferences and redo key
SEAT_RETRY_S, SEAT_RETRY_MAX_S = 1.0, 60.0      # the wait before a failed seat file access is tried again: first, longest
LANE_DELTA_LOG_NS = 60 * 10 ** 9                  # the lane-step line in the log: at most one per pod in this time
LANE_MODELS_REMEMBERED = 16                       # unknown lane model ids counted per pod: further new ones are neither counted nor logged
FAULT_HOLD_NS = 2_000_000_000         # a pod reads invalid this long after its handler / the library raised (podtrackd: 2 publish periods; here 2 s)
PAST_NS = 1_000_000_000               # a sample stamp more than this behind its arrival is refused
FUTURE_NS = 100_000_000               # ... or this far ahead of it
STALL_COMMA_NS = 500_000_000          # no comma IMU pair / carState for this long on the arrival clock: `unsynced`, range 0
PAIR_TOL_NS = 3_000_000               # accelerometer and gyroscope events of one sample are stamped alike (sampling period 9.6 ms)
SYNC_BOUND_NS = 5_000_000
VALID_SYNC = ("locked", "holdover")
MAX_PODS = store_mod.MAX_PODS
MAX_ACCEL, MAX_GYRO = 200.0, 35.0     # m/s^2, rad/s: the library's own bounds, applied here first
MAX_SPEED, MAX_STEER_DEG = 100.0, 2000.0
MAX_PX = 8192.0                       # sensor pixels: nothing on a 4K sensor lies beyond this
MAX_LINE_PTS = 512
MAX_LINES = 16
RANGE_MAX_M = 15.0
PERSIST_BLOCKS, PERSIST_MIN_S = 5, 5.0   # write after this many new blocks (A1 + A2) and on any status change, at most every PERSIST_MIN_S; at exit
MODEL_NEAR_X_M, MODEL_SLOPE_X_M = 0.0, 30.0   # modelV2 line: lateral offset read at x = 0, heading from the slope over 30 m
# modelV2 states when its picture was taken (`timestampEof`).  A statement later than the message or more than the maximum before it is not
# believed, and the picture is then taken to be about one model frame older than the message.
MODEL_DELAY_NS, MODEL_MAX_DELAY_NS = 50_000_000, 500_000_000
FORWARD_GEARS = ("drive", "sport", "low", "eco", "manumatic")
KNOWN_GEARS = FORWARD_GEARS + ("unknown", "park", "neutral", "reverse", "brake")
_SERIAL = re.compile(r"[A-Za-z0-9_-]{1,64}")
_GENERATION = re.compile(r"[A-Za-z0-9._-]{1,64}")
KEY_STORE, KEY_RESET = "SidePodCalibration", "SidePodCalibrationReset"
SIDE_NUMBER = {1: "left", 2: "right"}
SIDE_ENUM = {"left": "left", "right": "right", "unknown": "unassigned"}


def boot_ns():
  try:
    return time.clock_gettime_ns(time.CLOCK_BOOTTIME)
  except AttributeError:  # not Linux
    return time.monotonic_ns()


def enum_name(value):
  """the name of a capnp enum value, or None when the wire carries a value this schema does not know (str() raises there)."""
  try:
    return str(value)
  except Exception:
    return None


def _finite(*xs):
  return all(isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x) for x in xs)


def _floats(seq, n=None):
  """list of floats, or None when it is not a sequence of n finite numbers"""
  try:
    v = [float(x) for x in seq]
  except (TypeError, ValueError):
    return None
  if (n is not None and len(v) != n) or not all(math.isfinite(x) for x in v):
    return None
  return v


def factory_claims_record(p):
  """True when the link state says the pod holds a usable record (`factoryState` open / sealed): used to count the ones that then do not verify"""
  try:
    return enum_name(p.factoryState) in ("open", "sealed") and len(bytes(p.factoryRecord)) > 0     # open with no bytes yet is waiting for the next send, not a bad record
  except Exception:
    return False


FACTORY_PENDING_MAX_S = 12.0          # the 10 s re-send period of podlinkd plus 2 s: how long a new pod waits for the bytes of a record its state announces


def factory_claims_pending(p):
  """True when the link state announces a record (open / sealed, crc not 0) but carries no bytes: the bytes are due, the pod is not yet judged"""
  try:
    return enum_name(p.factoryState) in ("open", "sealed") and int(p.factoryCrc) != 0 and len(bytes(p.factoryRecord)) == 0
  except Exception:
    return False


def factory_not_asked(p):
  """True when the link state says nothing about the record YET: `unknown` and not connected.  podlinkd clears its picture of a pod at every new USB session
  and fills it at the pod's HELLO, in the step that also sets `connected`.  `unknown` while connected is a podlinkd without the field: no record"""
  try:
    return enum_name(p.factoryState) == "unknown" and not bool(p.connected)
  except Exception:
    return False


def factory_says_none(p):
  """True only when the link state says the pod holds no record (`none`): every other state, and a message without the field, does not"""
  try:
    return enum_name(p.factoryState) == "none"
  except Exception:
    return False


def factory_from_link(p, held=None):
  """(source or None, crc) of the factory record of one pod, from its `PodLinkState.Pod` (`factoryState`, `factoryRecord`, `factoryCrc`).
  `held` (the daemon's dict serial -> (crc, label)): podlinkd sends the 288 bytes only when new and every 10 s (`Publisher::kFactoryRepublishNs`), so a message
  with the state open / sealed and NO bytes means "the record I sent before": it is taken when its crc is the verified one held here, and is no record when
  nothing is held for that crc (the daemon has just started: the bytes come within 10 s).
  source = the jig id of a real record, "design" for a stub record (source 2 / 3), None = no usable record: `noFactoryRecord`, range 0 (POD_FACTORY_CAL.md 3.7:
  the comma does not fall back to design intrinsics on its own).  podlinkd has checked the record; it is checked again here, against the same serial, because
  this is the one input that decides whether a zone may read free: state open / sealed, 288 bytes, magic, version, crc, serial, and the published crc must
  be the record's.  A podlinkd without the fields (the attributes do not exist, or the capnp defaults read `unknown`) is no record."""
  try:
    serial = str(p.serial)
    if enum_name(p.factoryState) not in ("open", "sealed"):
      if held is not None:
        held.pop(serial, None)
      return None, 0
    raw = bytes(p.factoryRecord)
    if not raw and held is not None:
      h = held.get(serial)
      if h is not None and h[0] == int(p.factoryCrc):
        return h[1], h[0]
      held.pop(serial, None)                         # another record is announced: the held one is not the one in force any more
      return None, 0
    rec = fac.parse(raw, serial=serial)
    if int(p.factoryCrc) != rec.crc:
      return None, 0
  except Exception:                                  # FactoryError, a missing attribute, a wrong type: all the same, no record
    return None, 0
  label = fac.source_label(rec)
  if held is not None:
    held[serial] = (rec.crc, label)
  return label, rec.crc


COMMA_FILE_SOURCE = "commaFile"       # factorySource of a pod whose calibration file stands in for its missing factory record (prototype only)


def library_source(source):
  """what the library is told about the record in force.  INTERIM (review of package link-factory, 2026-12-14): the library still computes with its design
  lens (`PodCalibrator(lens=...)` is never given the record's intrinsics), so a record, whatever its source, buys NO trust over the design stub: it gets the
  stub's floor ("design" = the 1.0 deg floor and the 6.5 m cap) until the record's lens reaches the library (follow-up package after the facade branch).
  None stays None (no record, range 0).  The message still says what was really received (`factorySource` is overwritten from the daemon's own label)."""
  return None if source is None else "design"


def file_record_reader(directory=None):
  """-> read(name, serial, stamp) of the pod's calibration file `name`: None while the file is as `stamp` says, else
  (stamp, PodCalibration or None, reason).  Only a regular file is opened; a missing one is no record, not an error."""
  def read(name, serial, stamp):
    # imported here, inside the daemon's guard: the module pulls in the tracker package
    from openpilot.starpilot.sidepod import calibration
    from openpilot.starpilot.sidepod.preferences import calibration_dir
    folder = directory or calibration_dir()
    try:
      st = os.stat(os.path.join(folder, name))
    except (OSError, ValueError):
      new = (name, None)
      return None if new == stamp else (new, None, "")
    new = (name, st.st_mtime_ns, st.st_size, st.st_ino, st.st_mode)
    if new == stamp:
      return None
    cal = calibration.load(name, serial, folder) if stat.S_ISREG(st.st_mode) else None
    return new, cal, "" if cal is not None else "unreadable"
  return read


# ======================================================================================== message conversion
def validate_pod(p):
  """-> "" for a pod that may be published, else why not.  Finite, rotations orthonormal, sigmas positive, ranges in 0..15 m, enums in range,
  progress 100 if and only if calibrated (design 7.2)."""
  try:
    if not isinstance(p.serial, str) or not _SERIAL.fullmatch(p.serial):
      return "serial"
    if not isinstance(p.status, pm.Status) or not isinstance(p.sideSource, pm.SideSource) or not isinstance(p.positionSource, pm.Source):
      return "enum"
    if p.side not in ("left", "right", "unknown") or not all(isinstance(r, pm.Reason) for r in p.reasons) \
       or not all(isinstance(r, pm.Req) for r in p.waitingFor):
      return "enum"
    if not (_finite(p.progress, p.refinement) and 0 <= p.progress <= 100 and 0 <= p.refinement <= 100):
      return "progress"
    if (p.progress == 100) != (p.status == pm.Status.calibrated):
      return "progressStatus"
    if not isinstance(p.laneMount, pm.LaneMount) or (p.laneMount != pm.LaneMount.notJudged) != (p.status == pm.Status.calibrated):
      return "laneMount"
    if not (type(p.cameraAnglesMeasured) is bool and type(p.cameraAnglesRefused) is bool) or (p.cameraAnglesMeasured and p.cameraAnglesRefused):
      return "cameraAngles"
    if len(p.rpy) != 3 or len(p.rpyStd) != 3 or len(p.position) != 3 or len(p.positionStd) != 3:
      return "shape"
    if not _finite(*p.rpy, *p.rpyStd, *p.position, *p.positionStd) or abs(p.rpy[0]) > math.pi + 1e-6 or abs(p.rpy[1]) > math.pi / 2 + 1e-6 \
       or abs(p.rpy[2]) > math.pi + 1e-6:
      return "attitude"
    if not all(s > 0 for s in (*p.rpyStd, *p.positionStd)):
      return "sigma"
    if not _finite(p.tiltMaxDeg, p.handlingMaxDeg) or not 0 <= p.mountEvents < 65536 or not 0 <= p.disturbances < 65536 or not 0 <= p.sinceNs < 2 ** 64:
      return "counters"
    if not (math.isnan(p.m1ReadingDeg) or math.isfinite(p.m1ReadingDeg)):
      return "m1"
    if not isinstance(p.factoryCrc, int) or not 0 <= p.factoryCrc < 2 ** 32:
      return "crc"
    if len(p.cameras) != 2:
      return "cameras"
    for c in p.cameras:
      m = _floats(c.vehicleFromCamera, 9)
      if m is None or len(c.rpyStd) != 3 or not _finite(*c.rpyStd) or not all(s > 0 for s in c.rpyStd):
        return "camera"
      r = np.array(m).reshape(3, 3)
      if not np.allclose(r @ r.T, np.eye(3), atol=1e-3) or abs(np.linalg.det(r) - 1.0) > 1e-3:
        return "rotation"
      if not _finite(c.trustedRangeM) or not 0.0 <= c.trustedRangeM <= RANGE_MAX_M or c.role not in (0, 1) or c.physical not in (0, 1) \
         or c.mountBand not in (0, 1, 2) or not all(-32768 <= x <= 32767 for x in (c.laneWindowDx, c.laneWindowDy, c.detWindowDy)):
        return "cameraValue"
      if not isinstance(c.outlineState, pm.OutlineState) or not 0 <= c.outlineProgress <= 100 or not 0 <= c.outlineId < 2 ** 32 \
         or (c.outlineProgress == 100 and c.outlineState != pm.OutlineState.learned) \
         or (c.outlineId and not (c.outlineState == pm.OutlineState.learned and p.status == pm.Status.calibrated and p.sideConfirmed is True)):
        return "outline"
    for r in p.requirements:
      if not isinstance(r.kind, pm.Req) or not (0 <= r.have < 65536 and 0 < r.need < 65536 and r.group in (0, 1)):
        return "requirement"
  except Exception:
    return "exception"
  return ""


def safe_pod(serial, slot, connected, physical=(0, 1), since_ns=0):
  """what a pod reads while it is faulted or its output failed the check: `invalid`, nothing trusted, range 0, side unknown"""
  cams = [pm.Camera(role, physical[role], (1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0), (math.pi,) * 3, 0.0, 0, 0, 0, 0, 0, 0) for role in (0, 1)]
  return pm.Pod(serial, slot, connected, pm.Status.invalid, 0, [pm.Reason.none], "unknown", pm.SideSource.none, False, (0.0, 0.0, 0.0), (math.pi,) * 3,
                (0.0, 0.0, 0.9), (1.0, 1.0, 1.0), pm.Source.prior, 0, "", cams, [], [], 0, int(since_ns))


def fill_message(b, cal):
  """msg.PodCalibration -> a capnp `PodCalibration` builder (every field of the schema is set)"""
  b.version, b.resetGeneration, b.commaCalibrated = int(cal.version), cal.resetGeneration, bool(cal.commaCalibrated)
  pods = b.init("pods", len(cal.pods))
  for o, p in zip(pods, cal.pods, strict=True):
    o.serial, o.slot, o.connected = p.serial, int(p.slot), bool(p.connected)
    o.status, o.progress = p.status.name, int(p.progress)
    o.reasons = [r.name for r in p.reasons]
    o.side, o.sideSource, o.sideConfirmed = SIDE_ENUM[p.side], p.sideSource.name, bool(p.sideConfirmed)
    o.rpy, o.rpyStd = [float(x) for x in p.rpy], [float(x) for x in p.rpyStd]
    o.position, o.positionStd = [float(x) for x in p.position], [float(x) for x in p.positionStd]
    o.positionSource, o.factoryCrc, o.factorySource = p.positionSource.name, int(p.factoryCrc), p.factorySource
    cams = o.init("cameras", len(p.cameras))
    for co, c in zip(cams, p.cameras, strict=True):
      co.role, co.physical = int(c.role), int(c.physical)
      co.vehicleFromCamera, co.rpyStd = [float(x) for x in c.vehicleFromCamera], [float(x) for x in c.rpyStd]
      co.trustedRangeM, co.mountBand = float(c.trustedRangeM), int(c.mountBand)
      co.laneWindowDx, co.laneWindowDy, co.detWindowDy = int(c.laneWindowDx), int(c.laneWindowDy), int(c.detWindowDy)
      co.framesUsed, co.framesRejected = int(c.framesUsed) & 0xFFFFFFFF, int(c.framesRejected) & 0xFFFFFFFF
      co.outlineState, co.outlineProgress, co.outlineId = c.outlineState.name, int(c.outlineProgress), int(c.outlineId)
    reqs = o.init("requirements", len(p.requirements))
    for ro, r in zip(reqs, p.requirements, strict=True):
      ro.kind, ro.have, ro.need, ro.group = r.kind.name, int(r.have), int(r.need), int(r.group)
    o.waitingFor = [w.name for w in p.waitingFor]
    o.mountEvents, o.sinceNs, o.refinement = int(p.mountEvents), int(p.sinceNs), int(p.refinement)
    o.tiltMaxDeg, o.handlingMaxDeg, o.disturbances = float(p.tiltMaxDeg), float(p.handlingMaxDeg), int(p.disturbances)
    o.m1ReadingDeg, o.turnsApplied, o.restTurnMax = float(p.m1ReadingDeg), int(p.turnsApplied), float(p.restTurnMax)
    o.laneMount = p.laneMount.name
    o.cameraAnglesMeasured, o.cameraAnglesRefused = bool(p.cameraAnglesMeasured), bool(p.cameraAnglesRefused)


def _read_outline(c):
  """-> (state, progress, id) of one capnp camera.  A state this code does not know (a newer writer) reads as off and nothing to use: only
  `.raw` can be read then, every other access to the value raises"""
  try:
    state = pm.OutlineState(c.outlineState.raw)
  except ValueError:
    return pm.OutlineState.off, 0, 0
  return state, int(c.outlineProgress), int(c.outlineId)


def _read_lane_mount(o):
  """a value this code does not know (a newer writer) reads as `outside`: nothing shows that the lanes may be used"""
  try:
    return pm.LaneMount(o.laneMount.raw)
  except ValueError:
    return pm.LaneMount.outside


def read_message(r):
  """a capnp `PodCalibration` reader -> msg.PodCalibration (the inverse of `fill_message`; the round-trip test and offline tools use it)"""
  side = {"left": "left", "right": "right", "unassigned": "unknown"}
  pods = []
  for o in r.pods:
    cams = [pm.Camera(int(c.role), int(c.physical), tuple(c.vehicleFromCamera), tuple(c.rpyStd), float(c.trustedRangeM), int(c.mountBand), int(c.laneWindowDx),
                      int(c.laneWindowDy), int(c.detWindowDy), int(c.framesUsed), int(c.framesRejected), *_read_outline(c)) for c in o.cameras]
    reqs = [pm.Requirement(pm.Req[str(q.kind)], int(q.have), int(q.need), int(q.group)) for q in o.requirements]
    pods.append(pm.Pod(str(o.serial), int(o.slot), bool(o.connected), pm.Status[str(o.status)], int(o.progress), [pm.Reason[str(x)] for x in o.reasons],
                       side[str(o.side)], pm.SideSource[str(o.sideSource)], bool(o.sideConfirmed), tuple(o.rpy), tuple(o.rpyStd), tuple(o.position),
                       tuple(o.positionStd), pm.Source[str(o.positionSource)], int(o.factoryCrc), str(o.factorySource), cams, reqs,
                       [pm.Req[str(x)] for x in o.waitingFor], int(o.mountEvents), int(o.sinceNs), int(o.refinement), float(o.tiltMaxDeg),
                       float(o.handlingMaxDeg), int(o.disturbances), float(o.m1ReadingDeg), int(o.turnsApplied), float(o.restTurnMax), _read_lane_mount(o),
                       bool(o.cameraAnglesMeasured), bool(o.cameraAnglesRefused)))
  return pm.PodCalibration(int(r.version), str(r.resetGeneration), bool(r.commaCalibrated), pods)


# ======================================================================================== the daemon
class _Pod:
  def __init__(self, serial, slot, cal):
    self.serial, self.slot, self.cal = serial, slot, cal
    self.connected = True
    self.link_up_count = None
    self.link_seen_ns = None
    self.link_synced = True
    self.last_imu_t = None                # newest accepted pod IMU sample time (s)
    self.fault_until_ns = 0
    self.rebuild = False
    self.status_prev = None
    self.out = None
    self.blocks_written = 0
    self.physical = (cal.flip, 1 - cal.flip)          # wire camera of role 0 / 1 while the side is unknown
    self.window_clip = 0                              # the clip bits last counted
    self.lane_models_counted = set()                  # the unknown lane model ids already counted (None: no id seen)
    self.lane_outside, self.lane_log_ns = False, None
    self.events_of, self.events = cal, 0              # the calibrator whose "moved" events are counted, and how many were seen (0: none yet)


class PodCalibDaemon:
  def __init__(self, params, read_prefs=None, clock_ns=boot_ns, car_table=None, factory_of=None, redo_state_path=None, now_ns=None,
               shadow=None, shadow_off_path=None, read_record=None, log=None, warn=None, seat_path=None, outline_dir=None):
    """params: get(key) -> bytes | str | None and put(key, value) (the real `Params`, or a fake).  read_prefs() -> Preferences.
    redo_state_path: where the last handled redo generation is kept (so a restarted daemon does not repeat it); None = in memory only.
    shadow: a `podcal.shadow.HeightShadow` (the height estimator in shadow mode: it only logs) or None = off; shadow_off_path: when this file exists the
    shadow is switched off (polled at 1 Hz)
    read_record: `file_record_reader()` or None = no calibration file is read (every pod then has the built-in values); log(text) or None;
    warn(text): for what needs attention, None = log
    seat_path: the file of the pods' seat numbers (`podcal/seat.py`); None = in memory only"""
    self.params, self.read_prefs, self.clock_ns = params, read_prefs, clock_ns
    self.factory_pending_since = {}        # serial -> now_ns when its record's bytes were first awaited (a pod with no calibrator yet)
    self.factory_held = {}               # serial -> (crc, label) of the last record that verified (podlinkd re-sends the bytes only when new / every 10 s)
    self.factory_of = factory_of if factory_of is not None else (lambda lp: factory_from_link(lp, self.factory_held))
    self.car_table = car_table if car_table is not None else car_mod.load()
    self.redo_state_path = redo_state_path
    self.shadow, self.shadow_off_path = shadow, shadow_off_path
    self.read_record, self.log = read_record, log
    self.warn = warn or log
    self.record_files = {}               # serial -> (stamp, PodCalibration | None, reason) of the file its preference entry names
    self.flips = {}                      # serial -> [camera order in use, the one the last link state said (None: it did not say), confirmed yet]
    self.sizes = {}                      # serial -> {wire camera: (width, height)} last announced
    self.assumed = {}                    # serial -> record_mod.Assumptions its calibrator was built with
    self.refused = {}                    # serial -> why its record is refused ("" = it is not)
    self.angles_noted = {}               # serial -> what was last said about the measured camera angles of its record ("": nothing to say)
    self.stats = {}
    self.mono_offset_ns = 0
    self.pods = {}                         # serial -> _Pod
    self.slots = {}                        # slot -> serial
    self.factory_by_serial = {}            # serial -> (source | None, crc) in force
    self.factory_refused = set()           # serials whose link state claims a record that did not verify (counted once per episode)
    self.start_ns = now_ns if now_ns is not None else clock_ns()
    self.car_key, self.fingerprint, self.wheelbase = None, "", 2.7
    self.comma_ready, self.rpy_calib = False, None
    self.records, self.store_loaded = {}, False
    self.deleted, self.deleted_all = set(), False
    self.reset_generation, self.rejected_redo = "", None
    self.next_step_ns, self.next_slow_s = None, 0.0
    self.accel_q, self.gyro_q = [], []
    self.comma_t, self.car_t = None, None  # newest comma IMU pair / carState time (s)
    self.last_comma_ns, self.last_car_ns = self.start_ns, self.start_ns
    self.last_persist_s, self.persisted, self.persist_pending = -1e9, None, False
    self.write_failed = False
    self.prefs = None
    self.handled_generation = self._read_handled()
    self.redo_unwritten = None             # a handled redo generation that is not in its file yet: written after the seat file
    self.seats = seat_mod.SeatFile(seat_path)
    self.seat_trouble = ""                 # "" / "seatUnreadable" / "seatUnwritable": counted when it changes
    self.loop_ns = self.start_ns           # the time of the last step or 1 Hz poll
    self.seat_retry_ns, self.seat_wait_s = 0, 0.0      # after a failure: not before then; the wait doubles up to the cap
    self.seat_damaged = False              # a damaged seat file was counted (once)
    self.seat_used = set()                 # serials whose seat was used in this run (moved to the end of the file's list once)
    self.outline_why = {}                  # (serial, role) -> why there is no outline to use, counted when it changes
    self.outline_reduced = {}              # (serial, role) -> the band was reduced at the last check
    self.seats.load()                      # before the first redo poll (in `poll_slow`), which ends seats
    self.outline = None                    # `outline_publish.py`: the outline fields of the message; None: always off / 0 / 0
    if outline_dir is not None:
      self.outline = OutlinePublisher(params, outline_dir, self.count, log=self.log)
    self.poll_slow(self.start_ns)

  # ---------------------------------------------------------------- bookkeeping
  def count(self, key, n=1):
    self.stats[key] = self.stats.get(key, 0) + n

  def _report_lane_check(self, p):
    """one warning per lane contradiction: nothing in the published message shows it when the motion sensors have confirmed the side"""
    n = p.cal.take_lane_contradictions()
    if not n:
      return
    self.count("laneContradiction", n)
    if self.warn:
      self.warn(f"podcalibd pod {p.slot}: the lane lines disagree with the side (motion sensors confirmed it: {p.cal.lever.passed})")

  def _shadow(self, name, *args):
    """the real-time side of the shadow estimator: an enqueue.  Whatever it raises disables the shadow for the session; it never reaches the caller.
    Only for arguments that are plain locals; anything computed at the call site goes through `_shadow_lazy`"""
    s = self.shadow
    if s is None or s.dead:
      return
    try:
      getattr(s, name)(*args)
    except Exception:
      self.count("shadowError")
      s.dead = "offer:" + name

  def _shadow_lazy(self, name, make_args):
    """like `_shadow`, but the arguments come from `make_args()` which runs INSIDE the guard: nothing the caller evaluates for the shadow can raise into
    the real-time path (pods, outputs and lenses are read here, not at the call site)"""
    s = self.shadow
    if s is None or s.dead or not s.enabled:
      return
    try:
      args = make_args()
      if args is not None:
        getattr(s, name)(*args)
    except Exception:
      self.count("shadowError")
      s.dead = "offer:" + name

  def _boot(self, mono_ns):
    return int(mono_ns) + self.mono_offset_ns

  def _now(self, now_ns):
    return self.clock_ns() if now_ns is None else now_ns

  def refresh_clock_offset(self):
    """boot - monotonic, sampled now (the main loop calls it before every drain)"""
    self.mono_offset_ns = self.clock_ns() - time.monotonic_ns()

  def _plausible(self, t_ns, now_ns, what):
    if now_ns is not None and (now_ns - t_ns > PAST_NS or t_ns - now_ns > FUTURE_NS):
      self.count("refusedStamp:" + what)
      return False
    return True

  def _fault(self, p, now_ns, why, rebuild=False):
    """pod p reads invalid for the hold; a library exception also rebuilds its calibrator at the end of the hold"""
    self.count("fault:" + why)
    p.fault_until_ns = max(p.fault_until_ns, now_ns + FAULT_HOLD_NS)
    p.rebuild = p.rebuild or rebuild

  def ingest(self, handler, msg, now_ns):
    """run one handler; whatever it raises is counted and every pod reads invalid for the hold: the loop goes on, nothing is guessed"""
    try:
      handler(msg, now_ns)
    except Exception:
      self.count("fault:handler")
      for p in self.pods.values():
        p.fault_until_ns = max(p.fault_until_ns, now_ns + FAULT_HOLD_NS)

  def _each(self, now_ns, fn, what):
    """fn(pod) for every pod that is not in its fault hold; a library exception faults that pod only"""
    for p in list(self.pods.values()):
      self._one(p, now_ns, fn, what)

  def _one(self, p, now_ns, fn, what):
    if now_ns < p.fault_until_ns:
      return
    try:
      fn(p)
    except Exception:
      self._fault(p, now_ns, what, rebuild=True)

  # ---------------------------------------------------------------- store, preferences, redo
  def _load_store(self):
    if self.store_loaded:
      return
    self.store_loaded = True
    try:
      raw = self.params.get(KEY_STORE)
    except Exception:
      raw = None
      self.count("storeUnreadable")
    if not raw:
      return
    records, why = store_mod.loads(raw, self.fingerprint)
    if why:
      self.count("storeIgnored:" + why)
      return
    self.records = {s: r for s, r in records.items() if not self.deleted_all and s not in self.deleted}

  def _make_cal(self, serial, slot, factory):
    car = car_mod.priors(self.car_table, self.fingerprint, self.wheelbase) if self.car_key is not None else None
    src, crc = factory
    assumed = self.assumed[serial] = self._wanted(serial)[0]
    cal = PodCalibrator(serial, slot=slot, car=car, preference=self._pref_of(serial), factory_source=library_source(src), factory_crc=crc,
                        **assumed.calibrator_args())
    self._load_store()
    rec = self.records.get(serial)
    if rec is not None and not cal.restore(rec):
      if rec.factory_crc != cal.factory_crc or rec.basis == cal.basis:
        if self._order_settled(serial) or not self._file_stands_in(serial):     # a stand-in waits for the camera order: judged again then
          self.count("storeVoidFactory")
      elif self._order_settled(serial):
        self.count("storeVoidBasis")
    if self.comma_ready:
      cal.feed_comma_calibration(self.rpy_calib, True)
    return cal

  # ---------------------------------------------------------------- what is assumed about a pod
  def _poll_records(self):
    """read the calibration file of every pod the preferences list, when it changed"""
    listed = {}
    for serial, entry in (self.prefs.pods if self.prefs is not None else ()):
      if entry.calibration:
        listed[serial] = entry.calibration
    for serial in [s for s in self.record_files if s not in listed]:
      del self.record_files[serial]
    for serial, name in listed.items():
      try:
        have = self.record_files.get(serial)
        got = self.read_record(name, serial, have[0] if have else None)
        if got is not None:
          self.record_files[serial] = got
      except Exception:
        self.record_files[serial] = (None, None, "unreadable")

  def _note_link(self, serial, lp):
    """camera order and sizes as this link state gives them; the order changes only when two consecutive messages agree"""
    state = self.flips.setdefault(serial, [0, None, False])
    said, before = record_mod.flip_from_link(lp), state[1]
    state[1] = said
    if said is not None and said == before:
      state[0], state[2] = said, True
    sizes = record_mod.sizes_from_link(lp)
    if sizes:
      self.sizes[serial] = sizes

  def _file_stands_in(self, serial):
    cal = self.record_files.get(serial, (None, None, ""))[1]
    return cal is not None and cal.pod_record is not None and cal.pod_record.stands_in_for_factory

  def _order_settled(self, serial):
    in_use, said, _ = self.flips.get(serial, (0, None, False))
    return said is None or said == in_use

  def _wanted(self, serial):
    """-> (record_mod.Assumptions, why the pod's record is refused or "")"""
    flip = self.flips.get(serial, (0, None, False))[0]
    _, cal, why = self.record_files.get(serial, (None, None, ""))
    try:
      assumed, refused = record_mod.from_calibration(cal, flip, self.sizes.get(serial, {}))
    except Exception:
      assumed, refused = record_mod.Assumptions(flip=flip), "content"
    return assumed, why or refused

  def _note_angles(self, serial, slot, assumed):
    """one count and one log line per change, like `_note_refused`: measured camera angles that are refused, or good ones that are not used
    because the switch in podcal/record.py is off.  assumed: None when the whole record is refused (that has been said)"""
    why = "" if assumed is None else assumed.angles_refused
    said = why or ("cameraAnglesPresentNotUsed" if assumed is not None and assumed.angles_not_used else "")
    if self.angles_noted.get(serial, "") == said:
      return
    self.angles_noted[serial] = said
    if not said:
      return
    self.count("cameraAnglesRefused:" + why if why else said)
    if self.log is not None:
      try:
        if why:
          self.log(f"podcalibd: measured camera angles of the pod in slot {slot} refused ({why}): using the drawing's angles, with a larger stated error")
        else:
          self.log(f"podcalibd: cameraAnglesPresentNotUsed: the file of the pod in slot {slot} has measured camera angles; using the drawing's angles")
      except Exception:
        self.count("logError")

  def _note_refused(self, serial, slot, why):
    """one count and one log line per change; nothing from the file, no serial"""
    if why == "order" and not (self._order_settled(serial) and self.flips.get(serial, (0, None, False))[2]):
      return                             # the pod's own order is not confirmed yet: its first link states often carry none
    if self.refused.get(serial, "") == why:
      return
    self.refused[serial] = why
    if not why:
      return
    self.count("recordRefused:" + why)
    if self.log is not None:
      try:
        self.log(f"podcalibd: record of the pod in slot {slot} refused ({why}): using the built-in values")
      except Exception:
        self.count("logError")

  def _pref_of(self, serial):
    entry = self.prefs.pod(serial) if self.prefs is not None else None
    return entry.side if entry is not None else "auto"

  def poll_slow(self, now_ns):
    """preferences (the side per serial) and the redo key, once per SLOW_PERIOD_S; a failure keeps what is running"""
    self.next_slow_s = now_ns / 1e9 + SLOW_PERIOD_S
    self.loop_ns = now_ns
    if self.shadow is not None and self.shadow_off_path:
      try:
        self.shadow.enabled = not os.path.exists(self.shadow_off_path)
      except Exception:
        pass
    if self.read_prefs is not None:
      try:
        prefs = self.read_prefs()
        if prefs != self.prefs:
          self.prefs = prefs
          for p in self.pods.values():
            p.cal.preference = self._pref_of(p.serial)
      except Exception:
        self.count("prefsUnreadable")
    if self.read_record is not None:
      try:
        self._poll_records()
      except Exception:
        self.count("recordError")
    try:
      self._poll_redo(now_ns)
    except Exception:
      self.count("redoError")
    self._flush_seats()                    # a file that could not be read or written is tried again, less and less often
    if self.outline is not None:
      self.outline.poll(now_ns)

  def _read_handled(self):
    if not self.redo_state_path:
      return None
    try:
      with open(self.redo_state_path) as f:
        return f.read(80).strip() or None
    except OSError:
      return None

  def _write_handled(self, generation):
    self.handled_generation = generation
    if not self.redo_state_path:
      return
    try:
      tmp = self.redo_state_path + ".tmp"
      with open(tmp, "w") as f:
        f.write(generation)
      os.replace(tmp, self.redo_state_path)
    except OSError:
      self.count("redoStateUnwritable")

  def _poll_redo(self, now_ns):
    """Params `SidePodCalibrationReset` = "<generation>:<serial or all>" (design 8.5): that pod's state and stored entry are deleted, the
    generation is echoed in `resetGeneration`.  Works while driving.  A generation is applied once, also across a restart of this process."""
    raw = self.params.get(KEY_RESET)
    if isinstance(raw, (bytes, bytearray)):
      raw = bytes(raw).decode("utf8", "replace")
    if not raw:
      return
    gen, sep, target = raw.partition(":")
    if not sep or not _GENERATION.fullmatch(gen) or not (target == "all" or _SERIAL.fullmatch(target)):
      if raw != self.rejected_redo:
        self.rejected_redo = raw
        self.count("redoRejected")
      return
    if gen == self.handled_generation:
      return
    self._load_store()
    hit = 0
    for p in self.pods.values():
      if target in ("all", p.serial):
        p.cal.redo(gen)
        p.fault_until_ns, p.rebuild = 0, False
        hit += 1
    if target == "all":
      self.deleted_all, self.records = True, {}
    else:
      self.deleted.add(target)
      self.records.pop(target, None)
    self._shadow("offer_clear", None if target == "all" else target, "redo")
    if not hit:
      self.count("redoNoPod")
    self.count("redo")
    self.reset_generation = gen
    self.handled_generation, self.redo_unwritten = gen, gen          # handled now; its file only after the seats are on disk
    crc = seat_mod.redo_crc(gen)
    for serial in ([target] if target != "all" else list(self.pods)):      # also a pod that is not connected: its entry in the file
      self.seats.end(serial, crc)
    if target == "all":
      self.seats.end_all(crc)
    self._flush_seats()
    self.persist(now_ns, force=True)

  # ---------------------------------------------------------------- the seat of each pod and what follows from it
  def _flush_seats(self, last=False):
    """the seat file, then the redo file.  Never raises.  After a failure nothing is touched until SEAT_RETRY_S has passed, doubled with
    every further failure up to SEAT_RETRY_MAX_S (the write and its fsync run in the calibration loop); `last`: try now (exit)"""
    if self.seat_trouble and not last and self.loop_ns < self.seat_retry_ns:
      return
    try:
      ok = self.seats.save()
      self.seat_wait_s = 0.0 if ok else min(max(SEAT_RETRY_S, 2 * self.seat_wait_s), SEAT_RETRY_MAX_S)
      self.seat_retry_ns = self.loop_ns + int(self.seat_wait_s * 1e9)
      if self.seats.damaged and not self.seat_damaged:
        self.seat_damaged = True
        self.count("seatDamaged")
      why = "" if ok else "seatUnwritable" if self.seats.loaded else "seatUnreadable"
      if why != self.seat_trouble:
        self.seat_trouble = why
        if why:
          self.count(why)
      if ok and self.redo_unwritten is not None:
        gen, self.redo_unwritten = self.redo_unwritten, None
        self._write_handled(gen)
    except Exception:
      self.count("seatError")

  def _note_events(self, p):
    """a "moved" event ends the seat at once.  Counted on the calibrator object (the published count reads 0 while a pod is faulted), from 0
    for every new object; call it before an object is replaced"""
    try:
      if p.events_of is not p.cal:
        p.events_of, p.events = p.cal, 0
      n = len(p.cal.moved_log)
      if n > p.events:
        p.events = n
        self.seats.end(p.serial)
        self._flush_seats()
    except Exception:
      self.count("seatError")

  def _seat_step(self, p, out):
    """keep the seat of one pod and say why its outline may not be used ("" never in this version: there is none to use).  `out`: the
    library's checked output of this step"""
    confirmed = out.sideConfirmed is True and out.side in ("left", "right")
    car = self.fingerprint[:seat_mod.MAX_CAR] if self.car_key is not None else None       # None: no real car parameters yet
    crc, basis = int(p.cal.factory_crc), int(p.cal.basis)
    have = self.seats.get(p.serial)
    if have is not None and have.seat and ((confirmed and have.side != out.side) or (car is not None and have.car != car)):
      self.seats.end(p.serial)                                             # another side or car: moving back does not revive it
      have = self.seats.get(p.serial)
    same = have is not None and have.seat != 0 and (have.factory_crc, have.basis, have.car) == (crc, basis, car) and (not confirmed or have.side == out.side)
    if not same and confirmed and car is not None and out.status == pm.Status.calibrated and self._order_settled(p.serial) and self.seats.loaded:
      before = 0 if have is None else have.seat
      self.seats.put(seat_mod.Seat(p.serial, seat_mod.new_number(before), out.side, crc, basis, car, 0 if have is None else have.redo))
    elif same and confirmed and p.serial not in self.seat_used:
      self.seat_used.add(p.serial)
      self.seats.used(p.serial)
    self._flush_seats()

  def _seat_of(self, p, out, car):
    """-> "" when the seat of this pod holds under what is in force now, else why not"""
    if not self.seats.loaded:
      return "seatUnreadable"
    if car is None:
      return "noCar"
    s = self.seats.usable(p.serial)
    if s is None:
      return "noSeat"
    for why, differs in (("factory", s.factory_crc != int(p.cal.factory_crc)), ("basis", s.basis != int(p.cal.basis)), ("car", s.car != car),
                         ("side", s.side != out.side)):
      if differs:
        return why
    return ""

  def _outline_check(self, p, out):
    """one reason per camera why there is no outline to use, counted when it changes.  Nothing here changes what is published
    (`_outline_fields` does).
    A reduced mount band is allowed (the angles are as good there; `outline:bandReduced` only says it): refused are an invalid band,
    disagreeing sources and a suspect height"""
    car = self.fingerprint[:seat_mod.MAX_CAR] if self.car_key is not None else None
    for c in out.cameras:
      reduced = c.mountBand == pm.MOUNT_REDUCED
      if reduced and self.outline_reduced.get((p.serial, c.role)) is not True:
        self.count("outline:bandReduced")
      self.outline_reduced[(p.serial, c.role)] = reduced
      if c.mountBand == pm.MOUNT_INVALID:                   # before the status: an invalid band makes the pod `invalid`
        why = "bandInvalid"
      elif out.status != pm.Status.calibrated:
        why = "notCalibrated"
      elif out.sideConfirmed is not True:
        why = "sideNotConfirmed"
      elif p.cal.disturbed is not False:
        why = "disturbed"
      elif pm.Reason.sourcesDisagree in out.reasons:
        why = "sourcesDisagree"
      elif pm.Reason.heightSuspect in out.reasons:
        why = "heightSuspect"
      else:
        why = self._seat_of(p, out, car) or (self.outline.why.get((p.serial, outline_status.role_of(c.vehicleFromCamera)), "noOutline")
                                             if self.outline is not None else "noOutline") or "usable"
      self._note_outline(p.serial, c.role, why)

  def _note_lane_mount(self, p, out, now_ns):
    """the lane-range answer in the statistics and, at a low rate, how far the lane step moves the motion sensors' attitude.  Changes nothing"""
    model = p.cal.lane_model_id
    judged = out.laneMount != pm.LaneMount.notJudged
    seen = p.lane_models_counted
    if model not in lane_range.TABLE and (model is not None or judged) and model not in seen and len(seen) < LANE_MODELS_REMEMBERED:
      seen.add(model)
      self.count("laneModelUnknown")
      if self.log is not None:
        name = "none" if model is None else f"{model:08x}"
        self.log(f"podcalibd: lane model id {name} of the pod in slot {p.slot} has no mounting range: the strictest applies")
    outside = out.laneMount == pm.LaneMount.outside
    if outside and not p.lane_outside:
      self.count("laneMountOutside")
    if judged:
      p.lane_outside = outside
    delta = p.cal.lane_step_delta
    if delta is not None and self.log is not None and (p.lane_log_ns is None or now_ns - p.lane_log_ns >= LANE_DELTA_LOG_NS):
      p.lane_log_ns = now_ns
      roll, pitch, yaw = delta
      self.log(f"podcalibd: lane step minus motion, slot {p.slot}: roll {roll:.2f} pitch {pitch:.2f} yaw {yaw:.2f} deg")

  def _outline_fields(self, p, out, now_ns):
    """the seam of the outline learner: `out` with its outline fields, or `out` untouched on anything wrong"""
    if self.outline is None or not self.outline.on:
      return out
    try:
      car = self.fingerprint[:seat_mod.MAX_CAR] if self.car_key is not None else None
      seat = self.seats.usable(p.serial)          # the seat in force in THIS step: an ended one is gone already
      cal = self.record_files.get(p.serial, (None, None, ""))[1]
      new = self.outline.apply(now_ns, out, seat, None if cal is None else cal.cameras, self._order_settled(p.serial), p.cal.disturbed,
                               int(p.cal.factory_crc), int(p.cal.basis), car)
      if new is not out and validate_pod(new):
        self.count("outlineRefusedMessage")
        return out
      return new
    except Exception:
      self.count("outlineError")
      return out

  def _note_window_clip(self, p):
    """the statistics line says which crop window of a pod is clipped (the message does not), counted when it starts"""
    bits = p.cal.window_clip
    for bit, key in ((mount.LANE_CLIPPED, "laneWindowClipped"), (mount.DET_CLIPPED, "detWindowClipped")):
      if bits & bit and not p.window_clip & bit:
        self.count(key)
    p.window_clip = bits

  def _note_outline(self, serial, role, why):
    if self.outline_why.get((serial, role)) != why:
      self.outline_why[(serial, role)] = why
      self.count("outline:" + why)

  def persist(self, now_ns, force=False):
    """write the library's store into Params (atomic there).  Entries of pods that are not here now are kept."""
    self._load_store()
    changed = False
    for p in self.pods.values():
      if now_ns < p.fault_until_ns:
        continue
      try:
        rec = p.cal.export()
      except Exception:
        self._fault(p, now_ns, "export", rebuild=True)
        continue
      if rec is not None and self.records.get(p.serial) != rec:
        self.records[p.serial] = rec
        changed = True
    if not changed and not force and not self.write_failed:
      return
    try:
      raw = store_mod.dumps(list(self.records.values()), self.fingerprint)
    except Exception:
      self.count("storeEncodeError")
      return
    if raw == self.persisted and not force:
      return
    try:
      self.params.put(KEY_STORE, raw)
      self.persisted, self.last_persist_s, self.persist_pending, self.write_failed = raw, now_ns / 1e9, False, False
    except Exception:
      self.count("storeUnwritable")
      self.write_failed = True                       # tried again at the next pass of the persist grid

  def shutdown(self, now_ns=None):
    """going offroad / exit: the last write (nothing when no pod was ever seen and nothing was redone)"""
    if self.pods or self.deleted or self.deleted_all:
      self.persist(self._now(now_ns), force=True)
    self._flush_seats(last=True)
    if self.outline is not None:
      self.outline.stop()
    if self.shadow is not None:
      try:
        self.shadow.stop()
      except Exception:
        self.count("shadowError")

  # ---------------------------------------------------------------- comma inputs
  def on_car_params(self, msg, now_ns=None):
    cp = msg.carParams
    fp, wb = str(cp.carFingerprint), float(cp.wheelbase)
    key = (fp, round(wb, 3) if math.isfinite(wb) else None)
    if key == self.car_key:
      return
    self.car_key, self.fingerprint, self.wheelbase = key, fp, wb
    self._shadow("offer_fingerprint", fp)
    self.store_loaded, self.records = False, {}
    if self.pods:
      # the first real car parameters after pods were built on the generic ones, or another car: what was learned is void, the stored record
      # is read again against the new fingerprint
      self.count("carChanged")
      for p in self.pods.values():
        self._note_events(p)
        p.cal = self._make_cal(p.serial, p.slot, self.factory_by_serial.get(p.serial, (None, 0)))
        p.fault_until_ns, p.rebuild, p.last_imu_t = 0, False, None

  def on_extrinsics(self, msg, now_ns=None):
    e = msg.extrinsicsCalibration
    status = enum_name(e.calStatus)
    rpy = _floats(e.rpyCalib, 3)
    ok = status == "calibrated" and rpy is not None and all(abs(x) <= math.pi for x in rpy)
    if status is None or (status == "calibrated" and not ok):
      self.count("badCalibration")
    self.comma_ready = ok
    self.rpy_calib = tuple(rpy) if ok else None
    self._each(self._now(now_ns), lambda p: p.cal.feed_comma_calibration(self.rpy_calib, ok), "calibration")

  def on_car_state(self, msg, now_ns=None):
    cs = msg.carState
    t_ns = self._boot(msg.logMonoTime)
    now_ns = self._now(now_ns)
    v, steer = float(cs.vEgo), float(cs.steeringAngleDeg)
    gear = enum_name(cs.gearShifter)
    if gear is None or gear not in KNOWN_GEARS:
      self.count("unknownEnum:gearShifter")
      return
    if not _finite(v, steer) or abs(v) > MAX_SPEED or abs(steer) > MAX_STEER_DEG:
      self.count("refusedCar")
      return
    if not self._plausible(t_ns, now_ns, "carState"):
      return
    t = t_ns / 1e9
    if self.car_t is not None and t <= self.car_t:
      self.count("outOfOrder:carState")
      return
    self.car_t, self.last_car_ns = t, now_ns
    if self.shadow is not None:
      self._shadow_lazy("offer_ego", lambda: self._ego_args(cs, t, v))
    forward, standstill = gear in FORWARD_GEARS, bool(cs.standstill)
    blinker = bool(cs.leftBlinker) or bool(cs.rightBlinker)
    self._each(now_ns, lambda p: p.cal.feed_car(t, v, standstill, forward, steer, blinker), "feed")

  def on_model(self, msg, now_ns=None):
    """modelV2 -> `feed_comma_lanes`: the two inner lines (index 1 left, 2 right) in the model frame (y RIGHT) turned to the library's V
    frame (y left), stamped with the time of the PICTURE (the pod pictures are matched to it): offset at x = 0, probabilities, heading of
    the car against the lane = the mean slope of the two lines over 30 m (lines that run off to the right as x grows mean the car points
    left of the lane: positive).  An unapproved reading of the signal, judged on the first drive."""
    m = msg.modelV2
    sent_ns = self._boot(msg.logMonoTime)
    t_ns = int(getattr(m, "timestampEof", 0))              # the camera's clock is the boot clock already
    if not 0 <= sent_ns - t_ns <= MODEL_MAX_DELAY_NS:
      t_ns = sent_ns - MODEL_DELAY_NS
      self.count("modelPictureTimeAssumed")
    now_ns = self._now(now_ns)
    lines, probs = m.laneLines, m.laneLineProbs
    if len(lines) != 4 or len(probs) != 4:
      self.count("refusedModel")
      return
    ys = []
    for ln in (lines[1], lines[2]):
      x, y = _floats(ln.x), _floats(ln.y)
      if x is None or y is None or len(x) != len(y) or not 2 <= len(x) <= 256 or any(b <= a for a, b in zip(x, x[1:], strict=False)) or x[0] > 5.0 \
         or x[-1] < MODEL_SLOPE_X_M or any(abs(v) > 1000.0 for v in x + y):
        self.count("refusedModel")
        return
      y0 = float(np.interp(MODEL_NEAR_X_M, x, y))
      y1 = float(np.interp(MODEL_SLOPE_X_M, x, y))
      ys.append((y0, (y1 - y0) / (MODEL_SLOPE_X_M - MODEL_NEAR_X_M)))
    pl, pr = float(probs[1]), float(probs[2])
    if not _finite(pl, pr) or not (0.0 <= pl <= 1.0 and 0.0 <= pr <= 1.0):
      self.count("refusedModel")
      return
    if not self._plausible(t_ns, now_ns, "modelV2"):
      return
    t = t_ns / 1e9
    chi = math.atan(0.5 * (ys[0][1] + ys[1][1]))
    y_left, y_right = -ys[0][0], -ys[1][0]
    self._each(now_ns, lambda p: p.cal.feed_comma_lanes(t, y_left, pl, y_right, pr, chi), "feed")

  def on_device_motion(self, msg, now_ns=None):
    w = msg.deviceMotion.angularVelocityDevice
    t_ns = self._boot(msg.logMonoTime)
    now_ns = self._now(now_ns)
    v = _floats((w.x, w.y, w.z), 3)
    if v is None or math.sqrt(sum(a * a for a in v)) > MAX_GYRO:
      self.count("refusedRate")
      return
    if not self._plausible(t_ns, now_ns, "deviceMotion"):
      return
    t, valid = t_ns / 1e9, bool(w.valid) and bool(msg.valid)
    self._each(now_ns, lambda p: p.cal.feed_comma_rate(t, v, valid), "feed")

  def _sensor_t(self, ev, msg):
    """the sensor event's own timestamp when it is plausible against the message stamp (podtrackd's rule), else the message stamp"""
    stamp, event = int(msg.logMonoTime), int(ev.timestamp)
    return self._boot(event if stamp - 500_000_000 <= event <= stamp + 20_000_000 else stamp)

  def on_accelerometer(self, msg, now_ns=None):
    ev = msg.accelerometer
    v = _floats(ev.acceleration.v, 3)
    if v is None or math.sqrt(sum(a * a for a in v)) > MAX_ACCEL:
      self.count("refusedAccel")
      return
    self.accel_q.append((self._sensor_t(ev, msg), v))
    del self.accel_q[:-8]
    self._pair(self._now(now_ns))

  def on_gyroscope(self, msg, now_ns=None):
    ev = msg.gyroscope
    if enum_name(ev.which()) != "gyroUncalibrated":
      return                                          # the sensord stream also carries calibrated and temperature events: not used
    v = _floats(ev.gyroUncalibrated.v, 3)
    if v is None or math.sqrt(sum(a * a for a in v)) > MAX_GYRO:
      self.count("refusedGyro")
      return
    self.gyro_q.append((self._sensor_t(ev, msg), v))
    del self.gyro_q[:-8]
    self._pair(self._now(now_ns))

  def _pair(self, now_ns):
    """the accelerometer and the gyroscope of one sample arrive as two messages: fed together, as the library takes them"""
    while self.accel_q and self.gyro_q:
      (ta, a), (tg, g) = self.accel_q[0], self.gyro_q[0]
      if abs(ta - tg) <= PAIR_TOL_NS:
        self.accel_q.pop(0)
        self.gyro_q.pop(0)
        if not self._plausible(tg, now_ns, "commaImu"):
          continue
        t = tg / 1e9
        if self.comma_t is not None and t <= self.comma_t:
          self.count("outOfOrder:commaImu")
          continue
        self.comma_t, self.last_comma_ns = t, now_ns
        self._each(now_ns, lambda p, t=t, a=a, g=g: p.cal.feed_comma_imu(t, a, g), "feed")
      elif ta < tg:
        self.accel_q.pop(0)
        self.count("unpairedAccel")
      else:
        self.gyro_q.pop(0)
        self.count("unpairedGyro")

  # ---------------------------------------------------------------- pod inputs
  def on_link_state(self, msg, now_ns=None):
    now_ns = self._now(now_ns)
    seen = set()
    for lp in msg.podLinkState.pods:
      serial, slot = str(lp.serial), int(lp.slot)
      if not _SERIAL.fullmatch(serial) or not 0 <= slot < 8:
        self.count("refusedLinkPod")
        continue
      state, sync = enum_name(lp.state), enum_name(lp.sync.state)
      if state is None or sync is None:
        self.count("unknownEnum:link")
      seen.add(serial)
      p = self.pods.get(serial)
      if p is not None and factory_not_asked(lp):
        factory = self.factory_by_serial.get(serial, (None, 0))     # nothing new was said: the record in force stays
      else:
        factory = self.factory_of(lp)
        self._note_factory(serial, lp, factory)
      received = factory                                            # what the pod itself says; `factory` is what is in force
      if p is not None or len(self.pods) < MAX_PODS:
        self._note_link(serial, lp)
        assumed, why = self._wanted(serial)
        self._note_refused(serial, slot, why)
        self._note_angles(serial, slot, None if why else assumed)     # a refused record has said its reason already
        factory = self._stand_in(lp, received, assumed)
        if p is not None and assumed != self.assumed.get(serial):
          self._rebuild_for_assumptions(p, factory, now_ns)
      if p is None:
        if len(self.pods) >= MAX_PODS:
          self.count("tooManyPods")
          continue
        if self._factory_pending(serial, lp, received, now_ns):
          continue                                                  # no calibrator, no store judgement, no entry in the message: see `_factory_pending`
        self.factory_by_serial[serial] = factory
        p = _Pod(serial, slot, self._make_cal(serial, slot, factory))
        self.pods[serial] = p
        p.connected, p.link_up_count = bool(lp.connected), int(lp.linkUpCount)
        if not p.connected:
          p.cal.disconnect(now_ns / 1e9)
      old = self.pods.get(self.slots.get(slot))
      if old is not None and old is not p and old.connected:       # another serial in this slot: the old pod is gone
        old.connected = False
        self._one(old, now_ns, lambda q: q.cal.disconnect(now_ns / 1e9), "link")
      self.slots[slot], p.slot = serial, slot
      self._one(p, now_ns, lambda q, lp=lp, factory=factory, sync=sync: self._link_pod(q, lp, factory, sync, now_ns), "link")
    for serial in [s for s in self.factory_pending_since if s not in seen]:
      del self.factory_pending_since[serial]                      # a pod that left the list starts its wait afresh when it returns
    for serial, p in self.pods.items():
      if serial not in seen and p.connected:
        p.connected = False
        self._one(p, now_ns, lambda q: q.cal.disconnect(now_ns / 1e9), "link")

  def _rebuild_for_assumptions(self, p, factory, now_ns):
    """the pod is assumed to be something else now: what was learned is void (the stored record is judged again by its `basis`)"""
    self.count("assumptionsChanged")
    self._note_events(p)
    try:
      self.factory_by_serial[p.serial] = factory
      p.cal = self._make_cal(p.serial, p.slot, factory)
      p.fault_until_ns, p.rebuild, p.last_imu_t, p.blocks_written = 0, False, None, 0
      p.physical = (p.cal.flip, 1 - p.cal.flip)
      if not p.connected:
        p.cal.disconnect(now_ns / 1e9)
    except Exception:
      self._fault(p, now_ns, "rebuild", rebuild=True)

  def _factory_pending(self, serial, lp, factory, now_ns):
    """True while a pod that has no calibrator yet has said nothing about its record (`factory_not_asked`), or announces a record (state open / sealed,
    crc not 0) whose bytes have not reached this daemon.
    podlinkd sends the bytes on a link-up, on a change and every 10 s (`Publisher::kFactoryRepublishNs`), so a daemon that starts in between (a restart after
    a crash) sees the state and the crc first.  Building the calibrator now would give it crc 0, and `restore` would throw the STORED calibration away (the
    gravity reference of "Pod moved" with it).  So nothing is built or judged: the pod is simply not in the published message yet (as before the first link
    state of any start), for at most FACTORY_PENDING_MAX_S; then the existing no-record path runs, with a counted fault `factoryBytesNeverArrived`, or
    `factoryNeverAsked` when the pod's HELLO never came."""
    not_asked = factory_not_asked(lp)
    if factory[0] is not None or not (not_asked or factory_claims_pending(lp)):
      self.factory_pending_since.pop(serial, None)
      return False
    since = self.factory_pending_since.setdefault(serial, now_ns)
    if now_ns - since < int(FACTORY_PENDING_MAX_S * 1e9):
      return True
    self.factory_pending_since.pop(serial, None)
    self.count("factoryNeverAsked" if not_asked else "factoryBytesNeverArrived")
    return False

  def _stand_in(self, lp, factory, assumed):
    """the factory record in force: what the pod holds, or, when its link state says `none` and its calibration file says so (`standsInForFactory`,
    off unless written there), the file, with the checksum of what it says as the record's crc.  In every other state the file is not taken"""
    if factory[0] is None and assumed.stands_in_for_factory and factory_says_none(lp):
      return COMMA_FILE_SOURCE, assumed.basis()
    return factory

  def _note_factory(self, serial, lp, factory):
    """count (once per episode, not at every 2 Hz message) a pod whose link state claims a record that did not verify here"""
    if factory[0] is None and factory_claims_record(lp):
      if serial not in self.factory_refused:
        self.factory_refused.add(serial)
        self.count("factoryRecordInvalid")
    else:
      self.factory_refused.discard(serial)

  def _link_pod(self, p, lp, factory, sync, now_ns):
    t = now_ns / 1e9
    connected, count = bool(lp.connected), int(lp.linkUpCount)
    if p.connected and not connected:
      p.cal.disconnect(t)
    elif not p.connected and connected:
      p.cal.connect(t)
    elif connected and p.link_up_count is not None and count != p.link_up_count:
      # reconnected between two 2 Hz link states (the counter moved, the flag never fell): a link-up with no recorded outage, which the library
      # counts when the car stands (its own rule of 7.3); the outage began after the previous state, so it is not claimed to be longer
      p.cal.connect(t)
    p.connected, p.link_up_count, p.link_seen_ns = connected, count, now_ns
    cfg = lp.effectiveConfig
    if bool(cfg.valid):
      n = int(cfg.side)
      if n in SIDE_NUMBER or n == 0:
        p.cal.set_applied_side(t, SIDE_NUMBER.get(n))
      else:
        self.count("unknownEnum:appliedSide")
    if factory != self.factory_by_serial.get(p.serial):
      self.factory_by_serial[p.serial] = factory
      p.cal.set_factory(library_source(factory[0]), factory[1])
    p.link_synced = sync in VALID_SYNC and int(lp.sync.boundNs) <= SYNC_BOUND_NS

  def _pod_of_slot(self, slot):
    serial = self.slots.get(int(slot))
    return self.pods.get(serial) if serial is not None else None

  def on_imu(self, msg, now_ns=None):
    b = msg.podImu
    now_ns = self._now(now_ns)
    p = self._pod_of_slot(b.pod)
    if p is None:
      self.count("noSerial:podImu")
      return
    if not bool(b.timesConverted) or enum_name(b.syncState) not in VALID_SYNC:
      self.count("refusedUnsynced:podImu")
      return
    ts, acc, gyr = list(b.sampleNs), list(b.accel), list(b.gyro)
    if len(acc) != 3 * len(ts) or len(gyr) != 3 * len(ts):
      self.count("malformed:podImu")
      return
    for i, t_ns in enumerate(ts):
      a, g = _floats(acc[3 * i:3 * i + 3], 3), _floats(gyr[3 * i:3 * i + 3], 3)
      if a is None or g is None or math.sqrt(sum(x * x for x in a)) > MAX_ACCEL or math.sqrt(sum(x * x for x in g)) > MAX_GYRO:
        self.count("refusedPodImu")
        continue
      t_ns = int(t_ns)
      if not self._plausible(t_ns, now_ns, "podImu"):
        continue
      t = t_ns / 1e9
      if p.last_imu_t is not None and t <= p.last_imu_t:
        self.count("outOfOrder:podImu")
        continue
      p.last_imu_t = t
      self._one(p, now_ns, lambda q, t=t, a=a, g=g: q.cal.feed_pod_imu(t, a, g), "feed")

  @staticmethod
  def _ego_args(cs, t, v):
    try:
      yaw = float(cs.yawRate)
    except (TypeError, ValueError, AttributeError):
      return None
    return (t, v, yaw) if math.isfinite(yaw) and abs(yaw) <= 10.0 else None       # None = an unusable sample: skipped, the shadow lives on

  def on_detections(self, msg, now_ns=None):
    """podDetections -> the shadow height estimator (the footprint-centre pixel of each usable car detection).  Nothing here can raise or change
    what is published: an enqueue, and any failure disables the shadow only"""
    s = self.shadow
    if s is None or s.dead or not s.enabled:
      return
    try:
      b = msg.podDetections
      now_ns = self._now(now_ns)
      p = self._pod_of_slot(b.pod)
      cam = int(b.cam)
      if p is None or cam not in (0, 1):
        return
      if not bool(b.timesConverted) or not bool(b.midExposureValid) or enum_name(b.syncState) not in VALID_SYNC:
        self.count("shadowRefused")
        return
      t_ns = int(b.midExposureNs)
      if not self._plausible(t_ns, now_ns, "podDetections"):
        return
      uv = []
      for d in b.detections:
        if len(uv) >= shadow_mod.MAX_DETS:
          break
        if float(d.score) < shadow_mod.MIN_SCORE or enum_name(d.cls) not in shadow_mod.CLASSES or float(d.kpVisibility[4]) < shadow_mod.MIN_VIS:
          continue
        x, y = float(d.kpX[4]), float(d.kpY[4])
        if _finite(x, y) and 0.0 <= x <= MAX_PX and 0.0 <= y <= MAX_PX:
          uv.append((x, y))
      s.offer_det(p.serial, cam, t_ns / 1e9, uv)
    except Exception:
      self.count("shadowError")
      s.dead = "on_detections"

  def on_lanes(self, msg, now_ns=None):
    b = msg.podLanes
    now_ns = self._now(now_ns)
    p = self._pod_of_slot(b.pod)
    if p is None:
      self.count("noSerial:podLanes")
      return
    cam = int(b.cam)
    side, sync = enum_name(b.side), enum_name(b.syncState)
    if side is None or sync is None:
      self.count("unknownEnum:podLanes")
      return
    if cam not in (0, 1):
      self.count("noPhysical")
      return
    model = int(b.modelId)                              # which model runs does not depend on the picture's times
    self._one(p, now_ns, lambda q: q.cal.set_lane_model(model), "feed")
    if not bool(b.timesConverted) or not bool(b.midExposureValid) or sync not in VALID_SYNC:
      self.count("refusedUnsynced:podLanes")
      return
    t_ns = int(b.midExposureNs)
    if not self._plausible(t_ns, now_ns, "podLanes"):
      return
    raw = list(b.lines)
    if len(raw) > MAX_LINES:
      self.count("malformed:podLanes")
      return
    lines = []
    for ln in raw:
      xs, ys, score = _floats(ln.xs), _floats(ln.ys), float(ln.score)
      kind = enum_name(ln.kind)
      if kind not in ("lane", "roadEdge"):
        self.count("unknownEnum:lineKind")
        return
      if xs is None or ys is None or len(xs) != len(ys) or len(xs) > MAX_LINE_PTS or not math.isfinite(score) or any(not -MAX_PX <= v <= MAX_PX for v in xs + ys):
        self.count("malformed:podLanes")
        return
      lines.append(LaneLine(0 if kind == "lane" else 1, score, np.stack([np.array(xs, float), np.array(ys, float)], 1) if xs else np.zeros((0, 2))))
    # the role the pod's own side gives this camera: a claim that the library only checks (design 8.1 item 3)
    slot = cam ^ p.cal.flip
    declared = slot if side == "left" else 1 - slot if side == "right" else None
    t = t_ns / 1e9
    self._one(p, now_ns, lambda q: q.cal.feed_pod_lanes(t, cam, lines, declared), "feed")

  # ---------------------------------------------------------------- stepping and output
  def _stalled(self, now_ns):
    return now_ns - self.last_comma_ns > STALL_COMMA_NS or now_ns - self.last_car_ns > STALL_COMMA_NS

  def step_pods(self, now_ns):
    """step every pod once at `now_ns` and return the validated `msg.PodCalibration`"""
    t = now_ns / 1e9
    self.loop_ns = now_ns
    stalled = self._stalled(now_ns)
    if stalled:
      self.count("stalledStep")
    order = sorted(self.pods.values(), key=lambda q: (q.slot, q.serial))
    outs = {}
    for p in order:
      self._note_events(p)                                   # also of a faulted pod, before its calibrator is replaced
      if p.rebuild and now_ns >= p.fault_until_ns:
        try:
          p.cal = self._make_cal(p.serial, p.slot, self.factory_by_serial.get(p.serial, (None, 0)))
          p.rebuild, p.last_imu_t = False, None
          if not p.connected:
            p.cal.disconnect(t)
        except Exception:
          self._fault(p, now_ns, "rebuild", rebuild=True)
      if now_ns < p.fault_until_ns:
        continue
      try:
        p.cal.set_synced(p.link_synced and not stalled)
        outs[p.serial] = p.cal.step(t)
        self._report_lane_check(p)
        self._note_events(p)
        self._note_window_clip(p)
      except Exception:
        self._fault(p, now_ns, "step", rebuild=True)
    if len(outs) == 2:
      (sa, a), (sb, b) = outs.items()
      for x, y, other in ((sa, sb, b), (sb, sa, a)):
        self._one(self.pods[x], now_ns, lambda q, y=y, other=other: q.cal.set_peer(other.side if other.side != "unknown" else None, self.pods[y].cal.tilt_change_deg), "peer")
    pods = []
    for p in order:
      out = outs.get(p.serial)
      why = "" if out is None else validate_pod(out)
      if why:
        self.count("badOutput:" + why)
        p.fault_until_ns, p.rebuild = max(p.fault_until_ns, now_ns + FAULT_HOLD_NS), True
      real = out is not None and not why
      if out is None or why:
        out = safe_pod(p.serial, p.slot, p.connected, p.physical, p.out.sinceNs if p.out is not None else 0)
      else:
        p.physical = tuple(c.physical for c in sorted(out.cameras, key=lambda c: c.role))
        out = dataclasses.replace(out, factorySource=self.factory_by_serial.get(p.serial, (None, 0))[0] or "")   # what was received, not the library's interim label
      try:
        if real:
          self._seat_step(p, out)
        self._outline_check(p, out)
      except Exception:
        for role in (0, 1):
          self._note_outline(p.serial, role, "checkError")
      try:
        if real:
          self._note_lane_mount(p, out, now_ns)
      except Exception:
        self.count("laneMountError")
      if real:
        out = self._outline_fields(p, out, now_ns)
      p.out = out
      pods.append(out)
      if self.shadow is not None:
        self._shadow_lazy("offer_cal", lambda p=p, out=out, real=real: (
          p.serial, real and out.status == pm.Status.calibrated, out.side if real else "unknown", out.rpy, out.position,
          out.mountEvents if real else None, p.physical, p.cal.lens if p.cal.lenses is None else p.cal.lenses,
          (p.cal.factory_source, p.cal.factory_crc)))
    self._persist_after_step(now_ns)
    return pm.PodCalibration(VERSION, self.reset_generation, bool(self.comma_ready), pods)

  def _persist_after_step(self, now_ns):
    """every 5 new blocks and on any status change, at most every PERSIST_MIN_S (the request waits for its turn)"""
    for p in self.pods.values():
      status = p.out.status if p.out is not None else None
      if p.status_prev is not None and status != p.status_prev:
        self.persist_pending = True
      p.status_prev = status
      if now_ns >= p.fault_until_ns:
        try:
          rec = p.cal.export()
        except Exception:
          continue
        if rec is not None and rec.n_a1 + rec.n_a2 - p.blocks_written >= PERSIST_BLOCKS:
          self.persist_pending = True
    if self.write_failed:
      self.persist_pending = True
    if self.persist_pending and now_ns / 1e9 - self.last_persist_s >= PERSIST_MIN_S:
      self.persist(now_ns)
      self.persist_pending, self.last_persist_s = False, now_ns / 1e9
      for p in self.pods.values():
        rec = p.cal.export() if now_ns >= p.fault_until_ns else None
        p.blocks_written = 0 if rec is None else rec.n_a1 + rec.n_a2

  def tick(self, now_ns):
    """one main-loop pass: the 1 Hz polls and, on the 4 Hz grid, a step.  -> a `podCalibration` capnp message or None"""
    if now_ns / 1e9 >= self.next_slow_s:
      self.poll_slow(now_ns)
    if self.next_step_ns is not None and now_ns < self.next_step_ns - STEP_SLACK_NS:
      return None
    self.next_step_ns = now_ns + STEP_PERIOD_NS
    return self.build(now_ns)

  def build(self, now_ns):
    """step and convert; never raises: a failure publishes an invalid, empty message"""
    from openpilot.cereal import messaging
    m = messaging.new_message("podCalibration")
    try:
      fill_message(m.podCalibration, self.step_pods(now_ns))
      m.valid = True
    except Exception:
      self.count("fault:build")
      m = messaging.new_message("podCalibration")
      m.valid = False
      m.podCalibration.version = VERSION
    return m


# ======================================================================================== process entry
HANDLERS = {"podLinkState": "on_link_state", "podImu": "on_imu", "podLanes": "on_lanes", "accelerometer": "on_accelerometer",
            "gyroscope": "on_gyroscope", "deviceMotion": "on_device_motion", "extrinsicsCalibration": "on_extrinsics", "carState": "on_car_state",
            "carParams": "on_car_params", "modelV2": "on_model", "podDetections": "on_detections"}

SHADOW_SUB = "podDetections"                # subscribed ONLY while the height shadow is on (switch file absent) and alive


def sync_shadow_sub(daemon, socks, subscribe):
  """keep the podDetections subscription in step with the shadow switch: subscribed while the shadow is enabled and alive, closed otherwise (a pod that
  has the shadow off does not even receive the 80 Hz stream).  A failure to subscribe turns the shadow off for the session, nothing else"""
  s = daemon.shadow
  want = s is not None and not s.dead and bool(s.enabled)
  if want and SHADOW_SUB not in socks:
    try:
      socks[SHADOW_SUB] = subscribe(SHADOW_SUB)
    except Exception:
      daemon.count("shadowError")
      s.dead = "subscribe"
  elif not want and SHADOW_SUB in socks:
    del socks[SHADOW_SUB]


def main():  # pragma: no cover - needs sockets
  from openpilot.cereal import messaging
  from openpilot.common import pod_isolation
  from openpilot.common.params import Params
  from openpilot.starpilot.sidepod import preferences as preferences_module
  from openpilot.starpilot.sidepod.podlog.log import podlog
  params = Params()
  root = pod_isolation.pod_root()
  off_path = os.path.join(root, "podcalibd_height_off")
  try:                                                  # shadow mode: it only logs; if it cannot even be built the daemon runs without it
    shadow = shadow_mod.HeightShadow(persist_path=os.path.join(root, "podcalibd_height.json"), enabled=not os.path.exists(off_path))
    shadow.start()
  except Exception:
    shadow = None
  daemon = PodCalibDaemon(params, read_prefs=lambda: preferences_module.effective(params), redo_state_path=os.path.join(root, "podcalibd_redo.txt"),
                          shadow=shadow, shadow_off_path=off_path, read_record=file_record_reader(), log=podlog.info, warn=podlog.warning,
                          seat_path=os.path.join(root, "podcalibd_seat.json"), outline_dir=root)
  socks = {n: messaging.sub_sock(n, conflate=False) for n in HANDLERS if n != SHADOW_SUB}
  sub = lambda n: messaging.sub_sock(n, conflate=False)
  pub = messaging.PubMaster(["podCalibration"])
  last_stats, last_log = {}, time.monotonic()
  stopped = []      # the signal only sets this: an exception raised inside a failing capnp read crashes pycapnp 2.1.0
  for sig in (signal.SIGINT, signal.SIGTERM):
    signal.signal(sig, lambda signum, frame: stopped.append(signum))
  try:
    while not stopped:
      daemon.refresh_clock_offset()
      now = daemon.clock_ns()
      sync_shadow_sub(daemon, socks, sub)
      for n, s in list(socks.items()):
        for m in messaging.drain_sock(s):
          daemon.ingest(getattr(daemon, HANDLERS[n]), m, now)
      out = daemon.tick(now)
      if out is not None:
        pub.send("podCalibration", out)
      if time.monotonic() - last_log > 10.0 and daemon.stats != last_stats:
        last_stats, last_log = dict(daemon.stats), time.monotonic()
        podlog.info(f"podcalibd stats {last_stats}")
      time.sleep(0.002)
    podlog.info(f"podcalibd stopped by signal {stopped[0]}")
  finally:
    daemon.shutdown()


if __name__ == "__main__":
  main()
