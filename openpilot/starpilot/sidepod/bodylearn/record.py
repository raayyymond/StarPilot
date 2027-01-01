"""The private outline file (`<pod root>/podcalibd_outline.json`) and `validate`: may a stored outline be used now?

{"version": 1, "crc": <CRC-32 of the canonical JSON of everything else>, "pods": [
  {"serial", "factoryCrc", "basis", "side", "car", "redo", "seat",
   "cams": [{"role": "front" | "rear", "width", "height", "rotation": 9 numbers, "columns": height / 4 ints,
             "evidence": {"pictures", "metres", "stretches", "half90", "halfMax", "support", "share"}}]}]}

Written like `podcal/store.py` (strict keys, canonical JSON, CRC-32) and stricter: the bytes must be the canonical form.  Any defect refuses
the whole file.  The file describes one real car: it is never logged, uploaded or committed.
"""
from dataclasses import dataclass
import errno
import json
import math
import os
import re
import stat
import tempfile
import zlib

import numpy as np

from openpilot.starpilot.sidepod.bodylearn.learner import Prior, horizon_bulge, outward_bump, region
from openpilot.starpilot.sidepod.bodylearn.params import PARAMS, SCALE

VERSION = 1
MAX_PODS = 8
MAX_BYTES = 65536
ROLES = ("front", "rear")
_SERIAL = re.compile(r"[A-Za-z0-9_-]{1,64}")
_MAX_CAR = 128
_U32 = 2 ** 32 - 1
# mount bands as `podcal.msg` numbers them: full 0, reduced 1, invalid 2.  A reduced band is usable: the pod is far off its nominal angles,
# which says nothing against the calibrated angles
USABLE_BANDS = (0, 1)
# the stated-error ceilings (roll, pitch, yaw), degrees, as the caller of `ceiling_margin_ok` takes them
CEILINGS = (PARAMS.gate_roll_std_deg, PARAMS.gate_pitch_std_deg, PARAMS.gate_yaw_std_deg)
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
  """-> (entries, reason).  A regular file of our own that nobody else may write, never a link; the size is checked before anything is
  parsed."""
  try:
    fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK | os.O_NOFOLLOW)          # NONBLOCK: a pipe must not hang the caller
  except FileNotFoundError:
    return [], "missing"
  except OSError as e:
    if e.errno == errno.ELOOP:
      return [], "unsafe file"
    raise
  try:
    st = os.fstat(fd)
    if not stat.S_ISREG(st.st_mode):
      return [], "not a regular file"
    if st.st_uid != os.geteuid() or st.st_mode & 0o022:
      return [], "unsafe file"
    if st.st_size > MAX_BYTES:
      return [], "empty or too large"
    with os.fdopen(fd, "rb", closefd=False) as f:
      raw = f.read(MAX_BYTES + 1)
  finally:
    os.close(fd)
  return loads(raw)


def _camera_of(entry, role):
  return next((c for c in entry["cams"] if c["role"] == role), None)


def _outline_id(entry, role):
  """CRC-32 over the pod keys and that camera's part; never 0 for a camera that is there, 0 for one that is not."""
  cam = _camera_of(entry, role)
  if cam is None:
    return 0
  pod = {k: v for k, v in entry.items() if k != "cams"}
  return zlib.crc32(_canon({"pod": pod, "cam": cam}).encode()) or 1


@dataclass(frozen=True)
class Context:
  """what is true now (from the calibration daemon).  The four flags are plain bools and the band a plain int: anything else, "not known
  yet" included, refuses."""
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
  mount_band: int                # this camera's band (0 full, 1 reduced, 2 invalid)
  sources_disagree: bool         # the calibration's sources disagree
  height_suspect: bool


def _turn_deg(a, b):
  c = (float(np.trace(a.T @ b)) - 1.0) / 2.0
  return math.degrees(math.acos(max(-1.0, min(1.0, c))))


def _angles_ok(std, params):
  """three finite numbers (roll, pitch, yaw), each inside its gate."""
  if not isinstance(std, (tuple, list)) or len(std) != 3 or not all(type(x) in (int, float) for x in std):      # no numpy scalars
    return False
  gates = (params.gate_roll_std_deg, params.gate_pitch_std_deg, params.gate_yaw_std_deg)
  return all(0 <= x <= gate for x, gate in zip(std, gates, strict=True))          # False for NaN and infinities


def ceiling_margin_ok(ceilings, floors, params=PARAMS):
  """Is there room between the angle ceilings and the least error the calibration can state?  For a start-up check by the caller, who knows
  the lens file in force and writes the log.  `ceilings`, `floors`: (roll, pitch, yaw), degrees, each a tuple or list of plain int / float.
  -> (ok, worst_ratio): `worst_ratio` is the smallest ceiling / floor, `ok` only when it is at least `params.ceiling_margin`.  Anything
  missing, extra, not of the plain type, not finite, zero or negative gives (False, 0.0).  Never raises for these."""
  try:
    for values in (ceilings, floors):
      if type(values) not in (tuple, list) or len(values) != 3:
        return False, 0.0
      if not all(type(x) in (int, float) and math.isfinite(x) and x > 0 for x in values):
        return False, 0.0
    worst = min(float(c) / float(f) for c, f in zip(ceilings, floors, strict=True))
    if not math.isfinite(worst):
      return False, 0.0
    return worst >= params.ceiling_margin, worst
  except OverflowError:                                # a whole number too large for a float
    return False, 0.0


def _rotation_of(model):
  """-> the rotation of a usable camera model, else None.  Picture size in whole numbers, lens position and lens numbers finite, the lens
  above the road."""
  try:
    if not all(isinstance(x, (int, np.integer)) for x in (model.width, model.height)):
      return None
    position = np.asarray(model.position, float)
    lens = model.lens
    numbers = np.array([lens.fx, lens.fy, lens.cx, lens.cy, *lens.k], float)
    R = np.asarray(model.rotation(), float)
  except Exception:                                          # whatever a wrong object raises: refuse
    return None
  ok = (position.shape == (3,) and np.isfinite(position).all() and position[2] > 0 and numbers.shape == (8,) and    # fx fy cx cy and 4 k
        np.isfinite(numbers).all() and (numbers[:2] > 0).all())
  return R if ok and R.shape == (3, 3) else None


def _differs(value, kind, stored):
  """a context value against the stored one.  Any other type than `kind` (an array, a numpy scalar, a list) differs."""
  return type(value) is not kind or value != stored


def turn_deg(entry, role, model):
  """-> degrees between the angles the outline was learned with and those of `model`, else None.  For the caller's log: write it down with
  every "turned" refusal."""
  R = _rotation_of(model)
  cam = _camera_of(entry, role) if type(role) is str else None
  if R is None or cam is None:
    return None
  stored = np.array(cam["rotation"], float).reshape(3, 3)
  return _turn_deg(stored, R) if np.isfinite(R).all() and np.isfinite(stored).all() else None


def check_keys(entry, role, context, params=PARAMS):
  """The CHEAP part of `validate`: flags, keys, ids, seat and side, camera model, size, angle gates, turned, stored evidence.  No picture
  geometry.  -> "" when nothing speaks against the outline, else the refusal reason.  "" alone does NOT permit use: `check_geometry` must
  have passed as well.  Never raises for a parsed entry, whatever the context holds."""
  c = context
  for bad, reason in ((type(c.status) is not str or c.status != "calibrated", "notCalibrated"),
                      (c.side_confirmed is not True, "sideNotConfirmed"),
                      (c.disturbed is not False, "disturbed"),
                      (type(c.mount_band) is not int or c.mount_band not in USABLE_BANDS, "mountInvalid"),
                      (c.sources_disagree is not False, "sourcesDisagree"), (c.height_suspect is not False, "heightSuspect"),
                      (_differs(c.serial, str, entry["serial"]), "serial"), (_differs(c.factory_crc, int, entry["factoryCrc"]), "factory"),
                      (_differs(c.basis, int, entry["basis"]), "basis"), (_differs(c.side, str, entry["side"]), "side"),
                      (_differs(c.car, str, entry["car"]), "car"), (_differs(c.redo, int, entry["redo"]), "redo"),
                      (_differs(c.seat, int, entry["seat"]), "seat")):
    if bad:
      return reason
  R = _rotation_of(c.model)
  if R is None:
    return "model"
  cam = _camera_of(entry, role) if type(role) is str else None
  if cam is None or ("front" if R[0, 2] > 0 else "rear") != role:
    return "role"
  if (cam["width"], cam["height"]) != (c.model.width, c.model.height):
    return "size"
  if not _angles_ok(c.rpy_std_deg, params):
    return "angleError"
  turn = turn_deg(entry, role, c.model)
  if turn is None or not turn <= params.max_turn_deg:
    return "turned"
  e = cam["evidence"]
  if not (all(math.isfinite(e[k]) for k in _EVIDENCE) and
          e["pictures"] >= params.need_pictures and e["metres"] >= params.need_metres and e["stretches"] >= params.need_stretches and
          e["half90"] <= params.half_p90_px and e["halfMax"] <= params.half_max_px and e["support"] >= params.support):
    return "evidence"
  return ""


def check_geometry(entry, role, context, params=PARAMS):
  """The GEOMETRY part of `validate` (slow, tens of ms): the stored line against the body plane and the horizon of the camera model in force
  (share, bump, outside, horizon).  -> "" or the refusal reason.  It depends on the entry's columns, `context.side` and `context.model` (lens,
  position, rotation, size): run it again when one of them changes.  It does NOT look at the flags, keys or gates: "" alone never permits
  use.  Never raises for a parsed entry."""
  c = context
  try:
    if _rotation_of(c.model) is None:
      return "model"
    cam = _camera_of(entry, role) if type(role) is str else None
    if cam is None:
      return "role"
    if (cam["width"], cam["height"]) != (c.model.width, c.model.height):
      return "size"
    if _differs(c.side, str, entry["side"]):
      return "side"
    prior = Prior(c.model, c.side, params)
    columns = np.array(cam["columns"], int)
    if region(columns, prior.car_right, prior.width).mean() > params.max_share:
      return "share"
    if not outward_bump(columns, prior, params) <= params.max_bump_deg:
      return "bump"
    down = prior.el[prior.rows, columns] < 0           # every row that shows road, the top ones too: roll and pitch bring road up there
    if not (prior.a[prior.rows, columns][down] <= params.max_outside_deg).all():
      return "outside"
    if not horizon_bulge(columns, prior, params) <= params.horizon_bulge_deg:
      return "horizon"
  except Exception:                                    # a camera model the geometry cannot work with
    return "model"
  return ""


def validate(entry, role, context, params=PARAMS):
  """-> (outline id, "") to use the camera's outline, else (0, reason).  `entry` is one parsed pod entry.  Anything unknown, not a number or
  not of the plain type (str, int, bool, float) refuses; a parsed entry never raises.  It is `check_keys`, then `check_geometry`; a caller
  that runs them apart must use the outline only when both returned "" for what is in force now.  An id comes from here only, after
  both: such a caller calls `validate` when the geometry has to be run again and keeps the id.

  An accepted outline is NOT limited: it may lie up to `max_outside_deg` outside the body plane.  Only `cut_mask` limits what may be cut.
  Never hand the columns or their polygon to a box / vehicle filter.

  WHAT AN ID MEANS, as published in `podCalibration`: this line was learned from pictures for this pod, seat and camera and passes the checks
  here for the angles and errors in the same message; there, the learner is also alive in this boot and a picture has loaded since it started
  and within the last 10 minutes of asking (this function checks neither of the two).  USE IT ONLY to cut lane / road-edge points through
  `LineCut`, after calling this with the consumer's own camera model and comparing the id.  IT DOES NOT MEAN that our whole body is inside the
  line, NOR that a detection outside the line is not our own car."""
  reason = check_keys(entry, role, context, params) or check_geometry(entry, role, context, params)
  return (0, reason) if reason else (_outline_id(entry, role), "")
