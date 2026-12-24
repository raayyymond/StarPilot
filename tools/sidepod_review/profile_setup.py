"""Set up a recording: which side the pod is on, which camera looks where, the car, where the lens sits, the lens files and the mounting angles.

`save` writes into the recording's cache folder: profile.json, cal_profile.json (the calibration document the tracker reads) and copies of the
two lens files; and <home>/last_profile.json, from which the form of the next recording is filled in.  Nothing is written into a recording.

values (all optional on input: what is left out comes from this recording's saved profile, else from the last one saved, else the defaults):
  side "left"|"right", front_camera 0|1 (the recorded camera that looks forward), wheelbase, front_overhang, length, width,
  lens_side (m from the car's centre line to the lens), lens_height, lens_back (m from the front bumper back to the middle of the pod),
  lens_front / lens_rear (path of a lens calibration file, or the numbers {fx, fy, cx, cy, k}),
  angles_file (a tracker calibration document: its angles, camera positions and IMU matrices are taken),
  angles_front / angles_rear ([yaw, pitch down, roll] in degrees), circle_front / circle_rear ([cx, cy, r] of the lens image, or null),
  comma_x, comma_x_source "assumed"|"measured", note
"""
import json
import math
import os

import numpy as np

import replay
import runs
from openpilot.starpilot.sidepod import calibration
from openpilot.starpilot.sidepod.podcal import frames as F

MAX_FILE = 256 * 1024
CAL_NAME = "cal_profile.json"
VIEWS = ("front", "rear")
BODY_FROM_IMU = np.array([[0, 1.0, 0], [0, 0, 1.0], [1.0, 0, 0]])     # enclosure drawing: forward = IMU y, outward = IMU z, up = IMU x
CAMERA_SPACING = 0.0434          # m: each camera this far ahead of / behind the middle of the pod
# (key, words, low, high)
NUMBERS = [("wheelbase", "wheelbase", 2.0, 4.2), ("front_overhang", "front overhang", 0.4, 1.6), ("length", "car length", 3.0, 7.0),
           ("width", "car width", 1.4, 2.5), ("lens_side", "lens distance from the centre line", 0.5, 1.4),
           ("lens_height", "lens height", 0.3, 2.0), ("lens_back", "lens distance behind the front bumper", 0.0, 4.5),
           ("comma_x", "comma camera ahead of the rear axle", -1.0, 4.0)]
# the car and mounting figures are round PLACEHOLDERS for no car in particular; the form asks for them to be checked
DEFAULTS = {"side": "left", "front_camera": 0, "wheelbase": 2.70, "front_overhang": 0.90, "length": 4.60, "width": 1.80,
            "lens_side": 1.00, "lens_height": 1.00, "lens_back": 1.50, "comma_x": 1.4, "comma_x_source": "assumed", "note": ""}
ASKED = [("side", "which side of the car the pod is on"), ("front_camera", "which camera looks forward"),
         ("wheelbase", "the car figures"), ("lens_height", "the lens height and position"), ("lens_front", "the front camera's lens file"),
         ("lens_rear", "the rear camera's lens file"), ("angles_front", "the mounting angles")]


def _read(path, words):
  try:
    if os.path.getsize(path) > MAX_FILE:
      raise ValueError(f"{words}: file too large")
    with open(path) as f:
      return json.load(f)
  except OSError as ex:
    raise ValueError(f"{words}: cannot read {path} ({ex.strerror})") from ex
  except UnicodeDecodeError as ex:
    raise ValueError(f"{words}: not a JSON file") from ex
  except json.JSONDecodeError as ex:
    raise ValueError(f"{words}: not a JSON file (line {ex.lineno})") from ex


def _finite(v, low, high):
  return type(v) in (int, float) and math.isfinite(v) and low <= v <= high


def lens_numbers(doc, words):
  """the lens of a home-calibration file (or of the {fx, fy, cx, cy, k} we saved from one), checked."""
  if not isinstance(doc, dict):
    raise ValueError(f"{words}: not a lens file")
  if doc.get("width", 1920) != 1920 or doc.get("height", 1080) != 1080:
    raise ValueError(f"{words}: made for {doc.get('width')}x{doc.get('height')} pictures, the recording is 1920x1080")
  if doc.get("model", "KB4") != "KB4":
    raise ValueError(f"{words}: lens model {doc.get('model')!r} is not the fisheye model the tool reads (KB4)")
  for key, low, high in (("fx", 200, 2000), ("fy", 200, 2000), ("cx", 700, 1220), ("cy", 340, 740)):
    if not _finite(doc.get(key), low, high):
      raise ValueError(f"{words}: {key} is missing or out of range {low}..{high}")
  k = doc.get("k")
  if not isinstance(k, list) or len(k) != 4 or not all(_finite(v, -2, 2) for v in k):
    raise ValueError(f"{words}: k must be 4 numbers")
  out = {key: doc[key] for key in ("fx", "fy", "cx", "cy")}
  out["k"] = list(k)
  for key in ("cam", "utc", "verdict", "serial"):
    if isinstance(doc.get(key), str):
      out[key] = doc[key][:40]
  return out


def _angles_document(path):
  """{view: {angles, position, imu}} of a tracker calibration document."""
  doc = _read(path, "angles file")
  try:
    calibration.parse(doc)
  except ValueError as ex:
    raise ValueError(f"angles file: not a calibration document ({ex})") from ex
  out = {}
  for c in doc["cameras"]:
    e = c["extrinsics"]
    out[VIEWS[c["cam"]]] = dict(angles=[e["yawDeg"], e["pitchDownDeg"], e.get("rollDeg", 0.0)], position=list(e["position"]),
                                imu=c.get("imuToCamera"))
  if len(out) != 2:
    raise ValueError("angles file: needs both cameras")
  return out


def nominal(side):
  sign = 1.0 if side == "left" else -1.0
  return {v: [sign * calibration.NOMINAL_YAW_DEG[i], 30.0, 0.0] for i, v in enumerate(VIEWS)}


def profile_path(cache):
  return os.path.join(str(cache), "profile.json")


def saved_values(cache):
  """the values of this recording's profile (also of a profile written before this module), or {}."""
  if not os.path.isfile(profile_path(cache)):
    return {}
  try:
    prof = _read(profile_path(cache), "profile")
    if isinstance(prof.get("setup"), dict):
      return dict(prof["setup"])
    v = {"side": prof.get("side", "left"), "note": prof.get("note", ""), "comma_x": prof.get("comma_x", 1.4),
         "comma_x_source": prof.get("comma_x_source", "assumed")}
    v.update({k: prof["car"][k] for k in ("wheelbase", "front_overhang", "length", "width") if k in prof.get("car", {})})
    for name, c in prof.get("cameras", {}).items():
      if name[0] == v["side"][0]:
        view = c["looks"]
        v[f"circle_{view}"] = c.get("circle")
        if view == "front":
          v["front_camera"] = 0 if name[1] == "f" else 1
    cal = prof.get("calibration")
    if cal:
      cal = cal if os.path.isabs(cal) else os.path.join(str(cache), cal)
      doc = _read(cal, "calibration")
      parsed = _angles_document(cal)
      for c in doc["cameras"]:
        view = VIEWS[c["cam"]]
        v[f"lens_{view}"] = {**c["lens"], "k": list(c["lens"]["k"])}
        v[f"lens_{view}"].pop("maxFieldDeg", None)
        v[f"angles_{view}"] = parsed[view]["angles"]
        v[f"position_{view}"] = parsed[view]["position"]
        v[f"imu_{view}"] = parsed[view]["imu"]
      pos = np.array([parsed[x]["position"] for x in VIEWS]).mean(axis=0)
      sign = 1.0 if v["side"] == "left" else -1.0
      v["lens_side"], v["lens_height"] = round(float(sign * pos[1]), 3), round(float(pos[2]), 3)
      v["lens_back"] = round(float(v.get("wheelbase", DEFAULTS["wheelbase"]) + v.get("front_overhang", DEFAULTS["front_overhang"]) - pos[0]), 3)
    return v
  except (ValueError, KeyError, TypeError, IndexError, AttributeError):
    return {}


def status(cache, home):
  """{"present", "missing": [words], "values": what the form shows, "from": where they come from}."""
  own = saved_values(cache)
  last = {}
  if not own and home:
    try:
      last = _read(os.path.join(home, "last_profile.json"), "last profile")
    except ValueError:
      last = {}
  present = os.path.isfile(profile_path(cache))
  missing = [words for key, words in ASKED if key not in own]
  if present and not own:
    missing = ["a readable profile (profile.json is damaged)"]
  cal_ok = False
  if own:
    prof = runs.load_profile(None, cache)
    if prof.get("calibration"):
      try:
        replay.load_calibration(prof["calibration"])
        cal_ok = True
      except (OSError, ValueError):
        missing.append("a usable calibration (the saved one cannot be read)")
  source = "this recording" if own else "the last recording you set up" if last else "defaults, check every line"
  values = {**DEFAULTS, **(last or {}), **own}
  for view in VIEWS:
    values.setdefault(f"angles_{view}", nominal(values["side"])[view])
    values.setdefault(f"circle_{view}", None)
  return {"present": present and cal_ok and not missing, "missing": [] if present and cal_ok and not missing else missing,
          "values": values, "from": source}


def build(given, base, serials):
  """(values over `base`, checked) -> (profile, calibration document, values).  ValueError lists everything that is wrong.
  serials: {side: pod serial} of the recording; the calibration must carry the pod's serial or the tracker refuses every picture."""
  given = {k: v for k, v in (given or {}).items() if v not in (None, "") or k.startswith("circle_") or k == "note"}
  unknown = set(given) - set(DEFAULTS) - {f"{a}_{v}" for a in ("lens", "angles", "circle") for v in VIEWS} - {"angles_file"}
  if unknown:
    raise ValueError("unknown value(s): " + ", ".join(sorted(unknown)))
  v = {**DEFAULTS, **base, **given}
  wrong = []
  if v["side"] not in ("left", "right"):
    raise ValueError("side is left or right")
  if str(v["front_camera"]) not in ("0", "1"):
    raise ValueError("the forward camera is 0 or 1")
  v["front_camera"] = int(v["front_camera"])
  for key, words, low, high in NUMBERS:
    try:
      v[key] = float(v[key])
    except (TypeError, ValueError):
      wrong.append(f"{words}: not a number")
      continue
    if not (math.isfinite(v[key]) and low <= v[key] <= high):
      wrong.append(f"{words}: {v[key]:g} is outside {low:g} .. {high:g} m")
  if not wrong and v["length"] < v["wheelbase"] + v["front_overhang"]:
    wrong.append("car length is shorter than wheelbase plus front overhang")
  if v["comma_x_source"] not in ("assumed", "measured"):
    wrong.append("comma camera position is 'assumed' or 'measured'")
  v["note"] = str(v["note"])[:200]

  for view in VIEWS:
    lens = v.get(f"lens_{view}")
    try:
      if lens is None:
        raise ValueError(f"{view} lens file: not given")
      if isinstance(lens, str):
        from actions import linux_path
        lens = _read(linux_path(lens), f"{view} lens file")
      v[f"lens_{view}"] = lens_numbers(lens, f"{view} lens file")
    except ValueError as ex:
      wrong.append(str(ex))
  if not wrong and all(v["lens_front"][k] == v["lens_rear"][k] for k in ("fx", "fy", "cx", "cy")):
    wrong.append("the front and the rear lens file are the same: each camera has its own")

  same_side = base.get("side", v["side"]) == v["side"]
  if not same_side:
    for view in VIEWS:
      v.pop(f"position_{view}", None)
      v.pop(f"imu_{view}", None)
      if f"angles_{view}" not in given:
        v.pop(f"angles_{view}", None)
  if "angles_file" in v:
    path = v.pop("angles_file")
    try:
      from actions import linux_path
      for view, c in _angles_document(linux_path(path)).items():
        v[f"position_{view}"], v[f"imu_{view}"] = c["position"], c["imu"]
        if f"angles_{view}" not in given:
          v[f"angles_{view}"] = c["angles"]
    except ValueError as ex:
      wrong.append(str(ex))
  for view in VIEWS:
    a = v.get(f"angles_{view}") or nominal(v["side"])[view]
    if not (isinstance(a, list) and len(a) == 3 and all(_finite(x, -180, 180) for x in a)):
      wrong.append(f"{view} angles: give yaw, pitch down, roll in degrees")
    v[f"angles_{view}"] = a
    c = v.get(f"circle_{view}")
    if c is not None and not (isinstance(c, list) and len(c) == 3 and all(_finite(x, 0, 4000) for x in c) and c[2] > 100):
      wrong.append(f"{view} image circle: give centre x, centre y, radius in picture pixels")
    v.setdefault(f"circle_{view}", None)
  if not wrong and v["side"] == "right" and not all(v.get(f"imu_{x}") for x in VIEWS):
    wrong.append("right-hand pod: the IMU matrices are only known from an angles file (a calibration document of that pod)")
  if wrong:
    raise ValueError("; ".join(wrong))

  # positions: the stored ones moved so that their middle is where the form says, else from the form alone
  sign = 1.0 if v["side"] == "left" else -1.0
  middle = np.array([v["wheelbase"] + v["front_overhang"] - v["lens_back"], sign * v["lens_side"], v["lens_height"]])
  if all(v.get(f"position_{x}") for x in VIEWS):
    pos = np.array([v[f"position_{x}"] for x in VIEWS], float)
    shift = middle - pos.mean(axis=0)
    shift[np.abs(shift) < 1e-6] = 0.0
    pos = pos + shift
  else:
    pos = np.array([middle + [CAMERA_SPACING, 0, 0], middle - [CAMERA_SPACING, 0, 0]])
  cameras = []
  for i, view in enumerate(VIEWS):
    v[f"position_{view}"] = [float(x) for x in pos[i]]
    if not v.get(f"imu_{view}"):
      v[f"imu_{view}"] = [float(q) for q in (F.body_from_camera(i).T @ BODY_FROM_IMU).ravel()]
    lens = v[f"lens_{view}"]
    yaw, pitch, roll = (float(x) for x in v[f"angles_{view}"])
    cameras.append(dict(cam=i, width=1920, height=1080,
                        lens=dict(fx=lens["fx"], fy=lens["fy"], cx=lens["cx"], cy=lens["cy"], k=lens["k"], maxFieldDeg=65.0),
                        virtual=dict(hfovDeg=130.0),
                        extrinsics=dict(position=v[f"position_{view}"], yawDeg=yaw, pitchDownDeg=pitch, rollDeg=roll),
                        imuToCamera=v[f"imu_{view}"]))
  serial = serials.get(v["side"])
  if not serial:
    raise ValueError(f"the recording has no pod on the {v['side']} side (it names: {', '.join(sorted(serials)) or 'none'})")
  other = sorted({v[f"lens_{x}"].get("serial") for x in VIEWS} - {None, serial})
  if other:
    raise ValueError(f"the lens files were made on another pod ({', '.join(other)}); this recording is from pod {serial}")
  cal = dict(version=1, serial=serial, provenance="nominal", cameras=cameras)
  try:
    parsed = calibration.parse(cal)
  except ValueError as ex:
    raise ValueError(f"these figures do not make a usable calibration: {ex}") from ex
  mismatch = parsed.side_mismatch(v["side"])
  if mismatch:
    raise ValueError(f"the figures do not fit a {v['side']}-hand pod: {mismatch}")
  names = [v["side"][0] + "f", v["side"][0] + "r"]
  front = v["front_camera"]
  profile = {"side": v["side"], "note": v["note"],
             "cameras": {names[front]: {"looks": "front", "cal": 0, "circle": v["circle_front"]},
                         names[1 - front]: {"looks": "rear", "cal": 1, "circle": v["circle_rear"]}},
             "calibration": CAL_NAME, "car": {k: v[k] for k in ("wheelbase", "front_overhang", "length", "width")},
             "comma_x": v["comma_x"], "comma_x_source": v["comma_x_source"], "setup": v}
  return profile, cal, v


def _write(path, data):
  os.makedirs(os.path.dirname(path), exist_ok=True)
  tmp = f"{path}.{os.getpid()}.tmp"
  with open(tmp, "w") as f:
    json.dump(data, f, indent=1)
  os.replace(tmp, path)


def save(given, cache, home, serials):
  """checks and writes; -> status()."""
  now = status(cache, home)
  # what was never saved anywhere (angles, lenses) must not look as if it had been
  base = {k: v for k, v in now["values"].items() if now["from"] != "defaults, check every line" or k in DEFAULTS}
  profile, cal, values = build(given, base, serials)
  cache = str(cache)
  _write(os.path.join(cache, CAL_NAME), cal)
  for view in VIEWS:
    _write(os.path.join(cache, f"lens_{view}.json"), values[f"lens_{view}"])
  _write(profile_path(cache), profile)
  if home:
    _write(os.path.join(home, "last_profile.json"), {k: x for k, x in values.items() if k != "note"})
  return status(cache, home)
