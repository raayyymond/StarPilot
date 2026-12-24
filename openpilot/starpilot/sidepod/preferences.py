"""Strict default-off saved side-pod settings; unknown or malformed documents never activate and are never rewritten."""

import contextlib
from dataclasses import dataclass
import hashlib
import json
import os
import re
import stat
from typing import Any

from openpilot.common import pod_isolation
from openpilot.starpilot.saved_source import read_saved
from openpilot.starpilot.sidepod.release import dev_env


KEY = "SidePodPreferences"
VERSION = 1
MAX_BYTES = 8192
CALIBRATION_DIR = "/data/sidepod/calibration"      # the product location
CALIBRATION_DIR_ENV = "POD_CALIBRATION_DIR"        # development-only override (bench under a private prefix); a release ignores it


def calibration_dir() -> str:
  """The calibration folder every pod process reads (podtrackd, podlinkd via the supervisor's `--calibration-dir`): POD_CALIBRATION_DIR in a
  development tree, else CALIBRATION_DIR.  The ONE place that reads the switch (`release.dev_env`: a release answers the product folder)."""
  return dev_env(CALIBRATION_DIR_ENV) or CALIBRATION_DIR

MODES = ("auto", "standby", "active")
VIDEO_PRESETS = ("off", "record", "high", "max")
CODECS = ("h264", "h265")
SIDES = ("left", "right")
MAX_PODS = 8
LINK_BUDGET_KBPS = (1000, 320000)  # the shared 480 Mb/s path carries about 40 MB/s
MAX_ASYMMETRY_NS = 1_000_000
DEFAULT_LINK_BUDGET_KBPS = 164000     # two cameras of one pod at 80 Mb/s, or four of two pods at 40
OLD_DEFAULT_LINK_BUDGET_KBPS = 120000  # saved whole documents carry it: read as the new default (podlinkd does the same), nothing is rewritten

_SERIAL = re.compile(r"[A-Za-z0-9_-]{1,64}")
_CALIBRATION = re.compile(r"[A-Za-z0-9_-]{1,64}\.json")
_KEYS = {"version", "enabled", "mode", "video", "codec", "ml", "imu", "linkBudgetKbps", "blockLaneChange",
         "asymmetryNs", "pods"}
# Optional (absent = false): a calibration record of asymmetryNs exists (the per-host constant was measured, design 5.3/5.7). Saved
# documents from before the key stay valid. Without it podlinkd marks every stamp asymmetryUncalibrated, whatever the value is
# (a measured constant can be exactly 0).
_OPTIONAL_KEYS = {"asymmetryCalibrated"}


@dataclass(frozen=True)
class PodEntry:
  side: str
  # File name inside CALIBRATION_DIR, or None when the pod has no calibration (the tracker then reports unknown).
  calibration: str | None = None


@dataclass(frozen=True)
class Preferences:
  enabled: bool = False
  mode: str = "auto"  # auto: ACTIVE while onroad, STANDBY offroad
  video: str = "record"
  codec: str = "h265"
  ml: bool = True
  imu: bool = True
  link_budget_kbps: int = DEFAULT_LINK_BUDGET_KBPS
  block_lane_change: bool = False
  asymmetry_ns: int = 0
  pods: tuple[tuple[str, PodEntry], ...] = ()  # sorted by serial; a pod not listed is connected and kept in STANDBY
  asymmetry_calibrated: bool = False  # asymmetry_ns comes from a calibration record (not the default)

  def pod(self, serial: str) -> PodEntry | None:
    return dict(self.pods).get(serial)


@dataclass(frozen=True)
class SavedPreferences:
  raw: bytes | None
  readable: bool
  valid: bool
  preferences: Preferences = Preferences()

  @property
  def fingerprint(self) -> str:
    return hashlib.sha256(self.raw or b"").hexdigest() if self.valid else ""


def _unique(pairs: list[tuple[str, object]]) -> dict[str, object]:
  result: dict[str, object] = {}
  for key, value in pairs:
    if key in result:
      raise ValueError("duplicate side-pod preference")
    result[key] = value
  return result


def _nonfinite(_: str) -> object:
  raise ValueError("nonfinite")


def _int(value: object, low: int, high: int) -> bool:
  return type(value) is int and low <= value <= high


def _valid(p: Preferences) -> bool:
  if type(p) is not Preferences or type(p.enabled) is not bool or type(p.ml) is not bool or \
     type(p.imu) is not bool or type(p.block_lane_change) is not bool or type(p.asymmetry_calibrated) is not bool:
    return False
  if p.mode not in MODES or p.video not in VIDEO_PRESETS or p.codec not in CODECS:
    return False
  if not _int(p.link_budget_kbps, *LINK_BUDGET_KBPS) or not _int(p.asymmetry_ns, -MAX_ASYMMETRY_NS, MAX_ASYMMETRY_NS):
    return False
  if type(p.pods) is not tuple or len(p.pods) > MAX_PODS:
    return False
  sides = []
  serials = []
  for item in p.pods:
    if type(item) is not tuple or len(item) != 2:
      return False
    serial, entry = item
    if type(serial) is not str or not _SERIAL.fullmatch(serial) or type(entry) is not PodEntry or entry.side not in SIDES:
      return False
    if entry.calibration is not None and (type(entry.calibration) is not str or not _CALIBRATION.fullmatch(entry.calibration)):
      return False
    serials.append(serial)
    sides.append(entry.side)
  # One pod per side: two serials claiming the same side would put two sets of lane windows on one side.
  return serials == sorted(serials) and len(set(sides)) == len(sides)


def decode(raw: bytes) -> Preferences | None:
  if type(raw) is not bytes or len(raw) > MAX_BYTES:
    return None
  try:
    # UTF-8 only, no byte-order mark, as podlinkd reads it (json.loads of bytes would also guess UTF-16 and UTF-32)
    data = json.loads(raw.decode("utf-8"), object_pairs_hook=_unique, parse_constant=_nonfinite)
    if type(data) is not dict or not _KEYS <= set(data) <= _KEYS | _OPTIONAL_KEYS or type(data["version"]) is not int \
       or data["version"] != VERSION:
      return None
    pods = data["pods"]
    if type(pods) is not dict:
      return None
    entries = []
    for serial in sorted(pods):
      entry = pods[serial]
      if type(entry) is not dict or set(entry) != {"side", "calibration"}:
        return None
      entries.append((serial, PodEntry(entry["side"], entry["calibration"])))
    budget = data["linkBudgetKbps"]
    if type(budget) is int and budget == OLD_DEFAULT_LINK_BUDGET_KBPS:
      budget = DEFAULT_LINK_BUDGET_KBPS
    preferences = Preferences(data["enabled"], data["mode"], data["video"], data["codec"], data["ml"], data["imu"],
                              budget, data["blockLaneChange"], data["asymmetryNs"], tuple(entries),
                              data.get("asymmetryCalibrated", False))
  except (UnicodeDecodeError, ValueError, TypeError, OverflowError, RecursionError):
    return None
  return preferences if _valid(preferences) else None


def encode(preferences: Preferences) -> bytes:
  if not _valid(preferences):
    raise ValueError("Invalid side-pod preferences")
  raw = json.dumps({"version": VERSION, "enabled": preferences.enabled, "mode": preferences.mode,
                    "video": preferences.video, "codec": preferences.codec, "ml": preferences.ml,
                    "imu": preferences.imu, "linkBudgetKbps": preferences.link_budget_kbps,
                    "blockLaneChange": preferences.block_lane_change, "asymmetryNs": preferences.asymmetry_ns,
                    "asymmetryCalibrated": preferences.asymmetry_calibrated,
                    "pods": {serial: {"side": entry.side, "calibration": entry.calibration}
                             for serial, entry in preferences.pods}},
                   sort_keys=True, separators=(",", ":"), allow_nan=False).encode()
  if len(raw) > MAX_BYTES:
    raise ValueError("Oversized side-pod preferences")
  return raw


def read_preferences(params: Any) -> SavedPreferences:
  raw, readable = read_saved(params, KEY, MAX_BYTES)
  if not readable:
    return SavedPreferences(raw, False, False)
  if raw is None:
    return SavedPreferences(None, True, True)
  preferences = decode(raw)
  return SavedPreferences(raw, True, preferences is not None, preferences or Preferences())


# A document that cannot be read or fails validation is a fault, never "off": the last good one stays in force. Off is only a valid document that says
# so, or no document. This process remembers the last good one; for a process that starts while the document is bad (a restarted supervisor or
# daemon, a reboot) the manager keeps a copy in the pod root (`remember`), which podlinkd reads too.
LAST_GOOD_NAME = "prefs_last_good.json"
_held: dict[str, Preferences] = {}
_fault = pod_isolation.Throttle(60.0)            # the document
_write_fault = pod_isolation.Throttle(60.0)      # the copy: its own, so that the document fault cannot hide it


def _last_good_path() -> str:
  return os.path.join(pod_isolation.pod_root(), LAST_GOOD_NAME)


def _read_copy(path: str) -> bytes:
  """The bytes of the copy (at most MAX_BYTES + 1).  Never blocks: a named pipe, a link, a directory or a device at that path is an OSError."""
  fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK | os.O_NOFOLLOW)
  try:
    if not stat.S_ISREG(os.fstat(fd).st_mode):
      raise OSError(f"{path} is not a regular file")
    with os.fdopen(fd, "rb", closefd=False) as f:
      return f.read(MAX_BYTES + 1)
  finally:
    os.close(fd)


def _stored_last_good() -> Preferences | None:
  try:
    return decode(_read_copy(_last_good_path()))
  except OSError:
    return None


def effective(params: Any) -> Preferences:
  """What may run: the saved document if valid; if it cannot be read or is invalid, the last good one (none known: the disabled defaults)."""
  saved = read_preferences(params)
  path = params.get_param_path(KEY)
  if saved.readable and saved.valid:
    _held[path] = saved.preferences
    return saved.preferences
  last = _held.get(path)
  if last is None:
    last = _stored_last_good()
  if last is None:
    last = Preferences()
  _fault.report(f"side-pod preferences {'invalid' if saved.readable else 'unreadable'}: keeping the last good ones (enabled={last.enabled})")
  return last


def remember(preferences: Preferences) -> None:
  """The manager's copy of the preferences in force (it is the only writer): kept while the pods are on, removed when they are off, so nothing is
  written where the pods were never switched on. Best effort: a full or broken disk must not stop the tick."""
  raw = encode(preferences) if preferences.enabled else None
  try:
    path = _last_good_path()
    try:
      old = _read_copy(path)
    except FileNotFoundError:
      old = None
    except OSError:
      old = b""          # something that is not a readable copy is there: replace or remove it
    if old == raw:
      return
    if raw is None:
      os.unlink(path)
      return
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with contextlib.suppress(FileNotFoundError):
      os.unlink(path + ".tmp")         # O_EXCL below: never opens what somebody left there (a pipe would block, a link would be written through)
    with os.fdopen(os.open(path + ".tmp", os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o666), "wb") as f:
      f.write(raw)
    os.replace(path + ".tmp", path)
  except OSError as e:
    _write_fault.report(f"side-pod preferences: the last good copy was not written: {e}")


def enabled(params: Any) -> bool:
  return effective(params).enabled


def block_lane_change(params: Any) -> bool:
  preferences = effective(params)
  return preferences.enabled and preferences.block_lane_change
