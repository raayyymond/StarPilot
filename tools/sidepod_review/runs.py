"""Tracker runs and their cache, and the recording's profile.

  ~/.cache/sidepod-review/<route>/profile.json          written by hand (DESIGN.md 6.1)
  ~/.cache/sidepod-review/<route>/runs/<key>/steps.pkl, stats.json
The key covers the input logs, the settings, the calibration content and the tracker source: any change gives a new run, old runs stay.
Pickles are read only from this cache folder.  SIDEPOD_REVIEW_CACHE moves the folder.
"""
import hashlib
import json
import os
import pickle
import shutil
import time
from pathlib import Path

import replay
import selfcheck

VERSION = 1


def cache_root():
  return Path(os.environ.get("SIDEPOD_REVIEW_CACHE") or Path.home() / ".cache" / "sidepod-review")


def cache_dir(recording, cache=None):
  """the recording's cache folder; `cache` (a folder) overrides it."""
  return Path(cache) if cache else cache_root() / replay.as_recording(recording).route


def load_profile(recording, cache=None):
  """the profile of this recording over the defaults.  A relative "calibration" is below the cache folder."""
  prof = replay.default_profile()
  d = cache_dir(recording, cache)
  path = d / "profile.json"
  if path.is_file():
    with open(path) as f:
      own = json.load(f)
    prof["note"] = ""
    prof.update(own)
    prof["car"] = {**replay.default_profile()["car"], **own.get("car", {})}
  if prof.get("calibration") and not os.path.isabs(prof["calibration"]):
    prof["calibration"] = str(d / prof["calibration"])
  return prof


def make_settings(recording, cache=None, calibration=None, comma_lanes=True, edge_mask=False, own_car=True, own_mask=True):
  prof = load_profile(recording, cache)
  return dict(profile=prof, calibration=str(calibration) if calibration else prof.get("calibration"), comma_lanes=bool(comma_lanes),
              edge_mask=bool(edge_mask), own_car=bool(own_car), own_mask=bool(own_mask))


def can_compute(recording, settings):
  """"" or why the tracker cannot run."""
  rec = replay.as_recording(recording)
  if not any(s["stock"] for s in rec.segments.values()):
    return "no stock logs: our own speed is not known"
  if not replay.usable_segments(rec):
    return "no minute with both a pod log and a stock log"
  if not settings.get("calibration"):
    return "no calibration file"
  try:
    cal = replay.load_calibration(settings["calibration"])[0]
  except (OSError, ValueError) as e:
    return f"calibration file unusable: {type(e).__name__}"
  profile = settings.get("profile") or replay.default_profile()
  try:
    replay.camera_map(profile)
  except (KeyError, ValueError) as e:
    return str(e)
  serial = replay.pod_serials(rec).get(profile["side"])
  if serial and cal.serial != serial:
    return f"the calibration is for pod {cal.serial}, this recording is from pod {serial}: save the set-up again"
  return ""


def _key(input_signature, source_hash, s):
  """s: the "settings" entry of a run's stats."""
  doc = dict(version=VERSION, input=input_signature, source=source_hash, settings=s)
  return hashlib.sha256(json.dumps(doc, sort_keys=True).encode()).hexdigest()[:16]


def _normalized(settings):
  """the part of the settings that changes the tracker output (as run_replay writes it into stats)."""
  prof = settings.get("profile") or replay.default_profile()
  return dict(comma_lanes=bool(settings.get("comma_lanes", True)), edge_mask=bool(settings.get("edge_mask", False)),
              own_car=bool(settings.get("own_car", True)), own_mask=bool(settings.get("own_mask", True)), calibration_hash=replay.load_calibration(settings["calibration"])[1],
              side=prof["side"], cameras=prof["cameras"], car=prof["car"], segments=settings.get("segments"))


def run_key(recording, settings):
  rec = replay.as_recording(recording)
  return _key(replay.input_signature(rec), replay.source_hash(), _normalized(settings))


def _stats(d):
  """stats of a complete run folder, else None."""
  try:
    with open(d / "stats.json") as f:
      stats = json.load(f)
    if stats.get("cache_version") == VERSION and (d / "steps.pkl").stat().st_size == stats.get("steps_bytes"):
      return stats
  except (OSError, ValueError):
    pass
  return None


def _check(rec, settings, cache, progress, cancel):
  """the self-check as a run keeps it."""
  try:
    result = selfcheck.check(rec, settings, cache, progress, cancel)
  except replay.Cancelled:
    raise
  except Exception as ex:          # a check that cannot run must be seen, not stop the run
    if type(ex).__name__ == "Cancelled":
      raise replay.Cancelled() from ex
    return dict(error=f"{type(ex).__name__}: {ex}", warnings=[])      # not a verdict on the calibration
  if "texture" in result:      # the fit of every piece stays in the check's own file: the page shows these stats as a tooltip
    result = dict(result, texture={view: {k: v for k, v in r.items() if k != "fits"} for view, r in result["texture"].items()})
  return result


def compute(recording, settings, cache=None, progress=None, cancel=None):
  """-> the key of the run with these settings; computes it unless it exists.  A cancelled or failed run leaves nothing behind."""
  rec = replay.as_recording(recording)
  reason = can_compute(rec, settings)
  if reason:
    raise ValueError(reason)
  key = run_key(rec, settings)
  runs = cache_dir(rec, cache) / "runs"
  final = runs / key
  if stats := _stats(final):
    if selfcheck.outdated(stats.get("selfcheck")):      # the tracker's output stands; only the check is made again
      stats["selfcheck"] = _check(rec, settings, cache_dir(rec, cache), progress, cancel)
      tmp = final / f".stats-{os.getpid()}.json"
      with open(tmp, "w") as f:
        json.dump(stats, f, indent=1)
      os.replace(tmp, final / "stats.json")
    return key
  steps, stats = replay.run_replay(rec, settings, progress, cancel)
  if not steps:
    raise ValueError("the tracker produced no output at all; its counts: " +
                     ", ".join(f"{k} {stats[k]}" for k in ("frames_used", "refused_late", "refused_uncalibrated", "ego_samples")))
  runs.mkdir(parents=True, exist_ok=True)
  tmp = runs / f".tmp-{key}-{os.getpid()}"
  try:
    tmp.mkdir(exist_ok=True)
    with open(tmp / "steps.pkl", "wb") as f:
      pickle.dump(steps, f, protocol=4)
    stats["selfcheck"] = _check(rec, settings, cache_dir(rec, cache), progress, cancel)
    stats["output_warnings"] = selfcheck.output_faults(steps)
    stats.update(cache_version=VERSION, created=time.time(), steps_bytes=(tmp / "steps.pkl").stat().st_size,
                 calibration_name=os.path.basename(settings["calibration"]) if isinstance(settings["calibration"], str) else "document")
    with open(tmp / "stats.json", "w") as f:
      json.dump(stats, f, indent=1)
    shutil.rmtree(final, ignore_errors=True)     # a half-written folder of an earlier attempt
    os.replace(tmp, final)
  finally:
    shutil.rmtree(tmp, ignore_errors=True)
  return key


def label(stats):
  s = stats["settings"]
  text = f"{os.path.splitext(stats.get('calibration_name', 'calibration'))[0]}, comma lanes {'on' if s['comma_lanes'] else 'off'}"
  if s.get("edge_mask"):
    text += ", lens-edge boxes dropped"
  for name, words in (("own_car", "own car not filtered"), ("own_mask", "boxes on our car not ignored")):
    if not s.get(name, name != "own_mask"):          # a run from before the rule was computed without it
      text += ", " + words
  verdict = calibration_verdict(stats)
  if verdict in ("failed", "not checked"):      # the other states say nothing against the run: the page's bar and the video say them
    text += ", " + " ".join(selfcheck.HEADLINE[verdict])
  if stats.get("output_warnings"):
    text += ", IMPOSSIBLE VALUES IN OUTPUT"
  return text


def calibration_verdict(stats):
  """selfcheck.verdict of the check kept with a run; "" for no run."""
  return selfcheck.verdict(stats.get("selfcheck")) if stats else ""


SETUP = ("side", "cameras", "car", "calibration_hash")


def _now(rec, cache):
  """what an up-to-date run was computed from: (input signature, source hash, the present profile's set-up)."""
  prof = load_profile(rec, cache)
  folder = str(cache_dir(rec, cache))
  try:
    cal_hash = replay.load_calibration(prof["calibration"])[1]
  except (OSError, ValueError, TypeError, KeyError):
    cal_hash = None
  setup = dict(side=prof.get("side"), cameras=prof.get("cameras"), car=prof.get("car"), calibration_hash=cal_hash)
  return replay.input_signature(rec), replay.source_hash(), json.dumps(setup, sort_keys=True), folder


def _stale(stats, now):
  """"" for an up-to-date run, else what differs from the present."""
  setup = json.loads(now[2])
  named = stats.get("calibration_name")
  if named and now[3] is not None:
    try:
      setup["calibration_hash"] = replay.load_calibration(os.path.join(now[3], named))[1]
    except (OSError, ValueError, TypeError, KeyError):
      pass
  if json.dumps({k: stats["settings"].get(k) for k in SETUP}, sort_keys=True) != json.dumps(setup, sort_keys=True):
    return "other set-up"
  if stats["source_hash"] != now[1]:
    return "older code"
  return "" if stats["input_signature"] == now[0] else "other logs"


def stale(recording, stats, cache=None):
  rec = replay.as_recording(recording)
  return _stale(stats, _now(rec, cache))


def list_runs(recording, cache=None):
  """newest first.  current: computed from the present logs, tracker source and set-up (side, cameras, car, calibration);
  stale: "" or what differs."""
  rec = replay.as_recording(recording)
  runs = cache_dir(rec, cache) / "runs"
  if not runs.is_dir():
    return []
  now = _now(rec, cache)
  out = []
  for d in runs.iterdir():
    stats = None if d.name.startswith(".") else _stats(d)
    if stats:
      s = stats["settings"]
      why = _stale(stats, now)
      check = stats.get("selfcheck")
      out.append(dict(key=d.name, label=label(stats), calcheck=selfcheck.verdict(check), calnote=selfcheck.summary(check), created=stats["created"], comma_lanes=s["comma_lanes"], edge_mask=s["edge_mask"],
                      own_car=s["own_car"], own_mask=s.get("own_mask", False), current=not why, stale=why, stats=stats))
  return sorted(out, key=lambda r: -r["created"])


def newest_run(recording, settings, cache=None):
  """the key of the finished run that matches these settings (by construction the newest), or None."""
  rec = replay.as_recording(recording)
  if can_compute(rec, settings):
    return None
  key = run_key(rec, settings)
  return key if _stats(cache_dir(rec, cache) / "runs" / key) else None


def load_run(recording, key, cache=None):
  """-> (steps, stats)."""
  if not key or os.path.basename(key) != key or key.startswith("."):
    raise ValueError("bad run name")
  d = cache_dir(recording, cache) / "runs" / key
  stats = _stats(d)
  if not stats:
    raise ValueError(f"no run {key}")
  with open(d / "steps.pkl", "rb") as f:
    return pickle.load(f), stats
