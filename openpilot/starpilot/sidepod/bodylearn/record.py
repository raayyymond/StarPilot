"""The private outline file (`<pod root>/podcalibd_outline.json`) and `validate`: may a stored outline be used now?

{"version": 1, "crc": <CRC-32 of the canonical JSON of everything else>, "pods": [
  {"serial", "factoryCrc", "basis", "side", "car", "redo", "seat",
   "cams": [{"role": "front" | "rear", "width", "height", "rotation": 9 numbers, "columns": height / 4 ints,
             "evidence": {"pictures", "metres", "stretches", "half90", "halfMax", "support", "share"}}]}]}

Written like `podcal/store.py` (strict keys, canonical JSON, CRC-32) and stricter: the bytes must be the canonical form.  Any defect refuses
the whole file.  The file describes one real car: it is never logged, uploaded or committed.
"""
from dataclasses import dataclass
import json
import math
import os
import re
import stat
import tempfile
import zlib

import numpy as np

from openpilot.starpilot.sidepod.bodylearn.learner import Prior, outward_bump, region
from openpilot.starpilot.sidepod.bodylearn.params import PARAMS, SCALE

VERSION = 1
MAX_PODS = 8
MAX_BYTES = 65536
ROLES = ("front", "rear")
_SERIAL = re.compile(r"[A-Za-z0-9_-]{1,64}")
_MAX_CAR = 128
_U32 = 2 ** 32 - 1
_POD_KEYS = {"serial", "factoryCrc", "basis", "side", "car", "redo", "seat", "cams"}
_CAM_KEYS = {"role", "width", "height", "rotation", "columns", "evidence"}
# evidence: name -> (integers only, lowest, highest)
_EVIDENCE = {"pictures": (True, 0, 10 ** 6), "metres": (False, 0, 1e9), "stretches": (True, 0, 10 ** 6), "half90": (False, 0, 1e9),
             "halfMax": (False, 0, 1e9), "support": (False, 0, 1), "share": (False, 0, 1)}


def _canon(obj):
  return json.dumps(obj, sort_keys=True, separators=(",", ":"), allow_nan=False)


def _number(v, lo, hi, integer=False):
  if type(v) not in ((int,) if integer else (int, float)) or not lo <= v <= hi:      # also refuses NaN and infinities
    raise ValueError("number")


def _list(v, n, lo, hi, integer=False):
  if type(v) is not list or len(v) != n:
    raise ValueError("list")
  for x in v:
    _number(x, lo, hi, integer)


def _camera(c):
  if type(c) is not dict or set(c) != _CAM_KEYS or c["role"] not in ROLES:
    raise ValueError("camera")
  for k in ("width", "height"):
    _number(c[k], 16 * SCALE, 8192, True)
    if c[k] % SCALE:
      raise ValueError("size")
  _list(c["rotation"], 9, -1.0001, 1.0001)
  r = np.array(c["rotation"], float).reshape(3, 3)
  if not np.allclose(r @ r.T, np.eye(3), atol=1e-3) or abs(np.linalg.det(r) - 1.0) > 1e-3:
    raise ValueError("rotation")
  _list(c["columns"], c["height"] // SCALE, 0, c["width"] // SCALE - 1, True)
  e = c["evidence"]
  if type(e) is not dict or set(e) != set(_EVIDENCE):
    raise ValueError("evidence")
  for name, (integer, lo, hi) in _EVIDENCE.items():
    _number(e[name], lo, hi, integer)


def _check(entries):
  """the strict shape of the pod list; ValueError."""
  if type(entries) is not list or len(entries) > MAX_PODS:
    raise ValueError("pods")
  serials = set()
  for p in entries:
    if type(p) is not dict or set(p) != _POD_KEYS:
      raise ValueError("pod keys")
    if type(p["serial"]) is not str or not _SERIAL.fullmatch(p["serial"]) or p["serial"] in serials:
      raise ValueError("serial")
    serials.add(p["serial"])
    for k in ("factoryCrc", "basis", "redo", "seat"):
      _number(p[k], 0, _U32, True)
    if p["side"] not in ("left", "right") or type(p["car"]) is not str or len(p["car"]) > _MAX_CAR:
      raise ValueError("side or car")
    cams = p["cams"]
    if type(cams) is not list or not 1 <= len(cams) <= 2:
      raise ValueError("cameras")
    for c in cams:
      _camera(c)
    if len({c["role"] for c in cams}) != len(cams):
      raise ValueError("roles")


def dumps(entries):
  """-> bytes.  ValueError for entries that could not be read back."""
  entries = list(entries)
  _check(entries)
  body = {"version": VERSION, "pods": entries}
  raw = _canon({**body, "crc": zlib.crc32(_canon(body).encode())}).encode()
  if len(raw) > MAX_BYTES:
    raise ValueError("too large")
  return raw


def loads(raw):
  """-> (entries, reason).  reason is "" when the data was used; the list is empty otherwise."""
  try:
    if not isinstance(raw, (bytes, bytearray)) or not raw or len(raw) > MAX_BYTES:
      return [], "empty or too large"
    doc = json.loads(bytes(raw).decode("ascii"))
    if type(doc) is not dict or set(doc) != {"version", "pods", "crc"}:
      return [], "unexpected keys"
    if type(doc["version"]) is not int or doc["version"] != VERSION:
      return [], "version"
    if type(doc["crc"]) is not int or doc["crc"] != zlib.crc32(_canon({"version": doc["version"], "pods": doc["pods"]}).encode()):
      return [], "crc"
    if _canon(doc).encode() != bytes(raw):
      return [], "not canonical"
    _check(doc["pods"])
    return doc["pods"], ""
  except (ValueError, TypeError, KeyError, OverflowError, RecursionError) as e:
    return [], f"corrupt: {type(e).__name__}"


def write(path, entries):
  """atomic: a temporary file in the same folder (mode 0600), fsync, rename."""
  raw = dumps(entries)
  fd, tmp = tempfile.mkstemp(prefix=".outline-", dir=os.path.dirname(os.path.abspath(path)))
  try:
    with os.fdopen(fd, "wb") as f:
      f.write(raw)
      f.flush()
      os.fsync(f.fileno())
    os.replace(tmp, path)
  finally:
    if os.path.lexists(tmp):
      os.unlink(tmp)


def read(path):
  """-> (entries, reason).  A regular file only; the size is checked before anything is parsed."""
  try:
    fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK)          # NONBLOCK: a pipe must not hang the caller
  except FileNotFoundError:
    return [], "missing"
  try:
    st = os.fstat(fd)
    if not stat.S_ISREG(st.st_mode):
      return [], "not a regular file"
    if st.st_size > MAX_BYTES:
      return [], "empty or too large"
    with os.fdopen(fd, "rb", closefd=False) as f:
      raw = f.read(MAX_BYTES + 1)
  finally:
    os.close(fd)
  return loads(raw)


def _camera_of(entry, role):
  return next((c for c in entry["cams"] if c["role"] == role), None)


def outline_id(entry, role):
  """CRC-32 over the pod keys and that camera's part; never 0 for a camera that is there, 0 for one that is not."""
  cam = _camera_of(entry, role)
  if cam is None:
    return 0
  pod = {k: v for k, v in entry.items() if k != "cams"}
  return zlib.crc32(_canon({"pod": pod, "cam": cam}).encode()) or 1


@dataclass(frozen=True)
class Context:
  """what is true now (from the calibration daemon)."""
  serial: str
  factory_crc: int
  basis: int
  side: str
  side_confirmed: bool
  status: str                    # "calibrated" or anything else
  car: str
  redo: int
  seat: int
  model: object                  # calibration.CameraModel in force
  rpy_std_deg: tuple             # stated angle uncertainty: roll, pitch, yaw
  disturbed: bool
  range_reduced: bool


def _turn_deg(a, b):
  c = (float(np.trace(a.T @ b)) - 1.0) / 2.0
  return math.degrees(math.acos(max(-1.0, min(1.0, c))))


def validate(entry, role, context, params=PARAMS):
  """-> (outline id, "") to use the camera's outline, else (0, reason).  `entry` is one parsed pod entry."""
  c = context
  for bad, reason in ((c.status != "calibrated", "notCalibrated"), (c.side_confirmed is not True, "sideNotConfirmed"),
                      (c.disturbed, "disturbed"), (c.range_reduced, "rangeReduced"),
                      (entry["serial"] != c.serial, "serial"), (entry["factoryCrc"] != c.factory_crc, "factory"),
                      (entry["basis"] != c.basis, "basis"), (entry["side"] != c.side, "side"), (entry["car"] != c.car, "car"),
                      (entry["redo"] != c.redo, "redo"), (entry["seat"] != c.seat, "seat")):
    if bad:
      return 0, reason
  cam = _camera_of(entry, role)
  R = np.asarray(c.model.rotation(), float)
  if cam is None or ("front" if R[0, 2] > 0 else "rear") != role:
    return 0, "role"
  if (cam["width"], cam["height"]) != (c.model.width, c.model.height):
    return 0, "size"
  roll, pitch, yaw = c.rpy_std_deg
  if not (0 <= roll <= params.gate_roll_std_deg and 0 <= yaw <= params.gate_yaw_std_deg and 0 <= pitch <= params.gate_pitch_std_deg):
    return 0, "angleError"
  if not (np.isfinite(R).all() and _turn_deg(np.array(cam["rotation"], float).reshape(3, 3), R) <= params.max_turn_deg):
    return 0, "turned"
  e = cam["evidence"]
  if not (e["pictures"] >= params.need_pictures and e["metres"] >= params.need_metres and e["stretches"] >= params.need_stretches and
          e["half90"] <= params.half_p90_px and e["halfMax"] <= params.half_max_px and e["support"] >= params.support):
    return 0, "evidence"
  try:
    prior = Prior(c.model, c.side, params)
  except ValueError:
    return 0, "model"
  columns = np.array(cam["columns"], int)
  if region(columns, prior.car_right, prior.width).mean() > params.max_share:
    return 0, "share"
  if not outward_bump(columns, prior, params) <= params.max_bump_deg:
    return 0, "bump"
  return outline_id(entry, role), ""
