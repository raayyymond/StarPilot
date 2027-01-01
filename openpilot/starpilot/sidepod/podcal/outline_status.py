"""THE SEAM between the outline learner process (`podoutlined`, the one writer) and `podcalibd` (reader only): the status file
`<pod root>/podoutline_state.json`, the switch, and the camera model both sides build from what the daemon publishes.

Format, like the seat file: {"version": 1, "boot", "tNs", "pods": [{"serial", "seat", "cams": [{"role", "state", "progress"}]}], "crc"},
atomic replace, mode 0600.  `boot` + `tNs` (boot clock) are the writer's heartbeat.  A reader applies an entry only to the pod AND seat it
names, and believes NOTHING unless the heartbeat is young and of this boot (`visible`): stale data never reads as good.  A camera entry may
carry a "note": why it is not getting on (`NOTES`).
"""
import json
import os
import stat
import zlib

from openpilot.starpilot.sidepod.podcal import seat as seat_mod

KEY_SWITCH = "SidePodOutlineLearner"        # Params, BOOL, default off
STATUS_NAME = "podoutline_state.json"
OUTLINE_NAME = "podcalibd_outline.json"     # the outlines themselves (the learner's record format); one writer, the learner
VERSION = 1
MAX_BYTES = 8192
STALE_NS = 10_000_000_000                   # a heartbeat older than this: nothing is believed
ROLES = ("front", "rear")
STATES = ("learning", "learned", "rejected", "gaveUp")      # `off` is the absence of an entry
NOTES = ("sourceSilent", "unconfirmed", "frontFit", "horizon")      # no pictures arrive / none yet since the start / why it gave up
WITHHOLD = NOTES[:2]                        # with one of these a learned line gets no id: nothing has looked at it lately
BOOT_ID_PATH = "/proc/sys/kernel/random/boot_id"


def switched_on(value):
  """the value of the switch as Params gives it: only a plain yes turns it on"""
  return value is True or value in (b"1", "1")


def boot_id():
  try:
    with open(BOOT_ID_PATH) as f:
      return f.read(64).strip()
  except OSError:
    return ""


def role_of(rotation):
  """the learner's role of a camera from its vehicle-from-camera rotation (9 numbers, row-major): the sign of the view direction"""
  return "front" if rotation[2] > 0 else "rear"


class PublishedModel:
  """the camera model of one published camera: the lens and picture size of the pod's calibration file, the rotation and position
  `podCalibration` states"""

  def __init__(self, file_camera, rotation, position):
    self.cam, self.width, self.height, self.lens = file_camera.cam, file_camera.width, file_camera.height, file_camera.lens
    self.position = tuple(float(x) for x in position)
    self._rotation = tuple(float(x) for x in rotation)

  def rotation(self):
    import numpy as np
    return np.array(self._rotation, float).reshape(3, 3)


def _check(doc):
  if type(doc) is not dict or set(doc) != {"version", "boot", "tNs", "pods", "crc"} or type(doc["version"]) is not int \
     or doc["version"] != VERSION or type(doc["boot"]) is not str or len(doc["boot"]) > 64 or type(doc["tNs"]) is not int \
     or not 0 <= doc["tNs"] < 2 ** 63 or type(doc["pods"]) is not list or len(doc["pods"]) > seat_mod.MAX_PODS \
     or doc["crc"] != zlib.crc32(seat_mod._canon({k: v for k, v in doc.items() if k != "crc"}).encode()):
    return None
  pods = {}
  for p in doc["pods"]:
    if type(p) is not dict or set(p) != {"serial", "seat", "cams"} or type(p["serial"]) is not str \
       or not seat_mod._SERIAL.fullmatch(p["serial"]) or p["serial"] in pods or type(p["seat"]) is not int \
       or not 0 < p["seat"] < 2 ** 32 or type(p["cams"]) is not list or len(p["cams"]) > 2:
      return None
    cams = {}
    for c in p["cams"]:
      if type(c) is not dict or set(c) - {"note"} != {"role", "state", "progress"} or c.get("note", NOTES[0]) not in NOTES \
         or c["role"] not in ROLES or c["role"] in cams \
         or c["state"] not in STATES or type(c["progress"]) is not int or not 0 <= c["progress"] <= 100 \
         or (c["progress"] == 100) != (c["state"] == "learned"):
        return None
      cams[c["role"]] = (c["state"], c["progress"]) + ((c["note"],) if "note" in c else ())
    pods[p["serial"]] = {"seat": p["seat"], "cams": cams}
  return pods


def dumps(pods, boot, t_ns):
  """pods: {serial: {"seat": int, "cams": {role: (state, progress[, note])}}} -> bytes; ValueError for what could not be read back"""
  body = {"version": VERSION, "boot": boot, "tNs": t_ns,
          "pods": [{"serial": s, "seat": p["seat"], "cams": [{"role": r, "state": v[0], "progress": v[1], **({"note": v[2]} if len(v) > 2 and v[2] else {})}
                                                             for r, v in sorted(p["cams"].items())]}
                   for s, p in pods.items()]}
  doc = {**body, "crc": zlib.crc32(seat_mod._canon(body).encode())}
  raw = seat_mod._canon(doc).encode()
  if len(raw) > MAX_BYTES or _check(doc) is None:
    raise ValueError("status")
  return raw


def loads(raw):
  """-> (pods, boot, t_ns), or None when the content is not a status file (never half of one)"""
  try:
    if len(raw) > MAX_BYTES:
      return None
    doc = json.loads(raw.decode())
    pods = _check(doc)
    return None if pods is None else (pods, doc["boot"], doc["tNs"])
  except (ValueError, TypeError, KeyError, RecursionError):
    return None


def safe_file(st):
  """a regular file of our own that nobody else may write"""
  return stat.S_ISREG(st.st_mode) and st.st_uid == os.geteuid() and not st.st_mode & 0o022


def write(path, pods, boot, t_ns, sync=True):
  """atomic replace, mode 0600; `sync`: to the disk before the rename.  Raises OSError / ValueError."""
  data = dumps(pods, boot, t_ns)
  tmp = path + ".tmp"
  fd = os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
  try:
    if os.write(fd, data) != len(data):
      raise OSError("short write")
    if sync:
      os.fsync(fd)
  finally:
    os.close(fd)
  os.replace(tmp, path)


def read(path):
  """-> (pods, boot, t_ns); None when there is no file.  ValueError for content that is not one, OSError when it cannot be read or is not
  safe (a link, another owner, writable by others); a pipe or folder never blocks."""
  try:
    fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK | os.O_NOFOLLOW)
  except FileNotFoundError:
    return None
  try:
    if not safe_file(os.fstat(fd)):
      raise OSError("not a safe file")
    got = loads(os.read(fd, MAX_BYTES + 1))
  finally:
    os.close(fd)
  if got is None:
    raise ValueError("status")
  return got


def visible(state, progress, boot, t_ns, now_boot, now_ns):
  """what a reader shows of one entry: its state only while the writer's heartbeat is young and of this boot, else off.  A learned outline
  stays on disk; it is only not believed while nobody stands behind it, e.g. in the first seconds of a drive"""
  fresh = bool(boot) and boot == now_boot and -1_000_000_000 <= now_ns - t_ns <= STALE_NS
  return (state, progress) if fresh else ("off", 0)
