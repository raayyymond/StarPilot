"""One plain function per user action of the review tool.  server.py and cli.py are thin wrappers around `Actions`; nothing else calls G1 / G2.

The index, the drawing lists and the export come from record.py, layers.py, paint.py; tracker runs, strips and events from
replay.py, runs.py, strips.py.
"""
import bisect
import glob
import hashlib
import io
import json
import os
import re
import subprocess
import sys
import threading
import time

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
for p in (HERE, ROOT):
  if p not in sys.path:
    sys.path.insert(0, p)
os.environ.setdefault("SIDEPOD_PROC", "1")
os.environ.setdefault("SIDEPOD_ROOT", ROOT)

import layers
import paint
import profile_setup
import record
import replay
import runs
import selfcheck
import strips

CODEC = "hev1.1.6.L120.B0"
MAX_VIDEO = 16 * 1024 * 1024
FPS = (10, 20)
PRIVACY_LINE = "The pictures themselves show streets, houses and perhaps number plates."


class ReviewError(Exception):
  """`status` is the HTTP status the server answers with."""
  def __init__(self, message, status=400):
    super().__init__(message)
    self.status = status


def linux_path(path):
  """accepts a Windows path (C:\\x, \\\\wsl.localhost\\Distro\\x) or a Linux path."""
  p = str(path).strip().strip('"')
  if len(p) >= 2 and p[1] == ":" and p[0].isalpha():
    p = f"/mnt/{p[0].lower()}/" + p[2:].replace("\\", "/").lstrip("/")
  elif p.startswith("\\\\wsl"):
    p = "/" + "/".join(p.lstrip("\\").split("\\")[2:])
  return os.path.abspath(os.path.expanduser(p))


def windows_path(path):
  p = os.path.abspath(path)
  if p.startswith("/mnt/") and len(p) > 6 and p[6] == "/":
    return f"{p[5].upper()}:\\" + p[7:].replace("/", "\\")
  try:
    return subprocess.run(["wslpath", "-w", p], capture_output=True, text=True, timeout=10, check=True).stdout.strip()
  except (OSError, subprocess.SubprocessError):
    return p


def inside(path, folder):
  path, folder = os.path.realpath(path), os.path.realpath(folder)
  return path == folder or path.startswith(folder.rstrip(os.sep) + os.sep)


def file_name_part(text, limit=80):
  """text made file-name safe; anything that looks like a device number, route name or position is left out."""
  text = re.sub(r"[0-9a-fA-F]{8,}(--[0-9a-fA-F]+)*|-?\d+\.\d{3,}", " ", str(text))
  words = [w for w in re.split(r"[^A-Za-z0-9]+", text) if w and not (len(w) >= 8 and sum(c.isdigit() for c in w) >= 4)]
  return "-".join(words)[:limit].rstrip("-")


def _write_json(path, data):
  os.makedirs(os.path.dirname(path), exist_ok=True)
  tmp = f"{path}.{os.getpid()}.{threading.get_ident()}.tmp"
  with open(tmp, "w") as f:
    json.dump(data, f)
  os.replace(tmp, path)


def _read_json(path, default=None):
  try:
    with open(path) as f:
      return json.load(f)
  except (OSError, ValueError):
    return default


def _signature(folder, route):
  """names, sizes and times of the recording's files: a change rebuilds the cached event list."""
  files = glob.glob(os.path.join(glob.escape(folder), "*", glob.escape(route) + "--*", "*"))
  return sorted([os.path.relpath(p, folder), os.path.getsize(p), os.stat(p).st_mtime_ns] for p in files)


class Actions:
  def __init__(self, home=None, export_dir=None, default_folder=None):
    self.home = os.path.abspath(home or os.environ.get("REVIEW_HOME") or os.environ.get("SIDEPOD_REVIEW_CACHE") or
                                os.path.expanduser("~/.cache/sidepod-review"))
    default_folder = default_folder or os.environ.get("REVIEW_DEFAULT_FOLDER")
    if not default_folder:
      found = sorted(glob.glob("/mnt/c/Users/*/pod-recordings"))
      default_folder = found[0] if found else None
    self.default_folder = linux_path(default_folder) if default_folder else None
    export_dir = export_dir or os.environ.get("REVIEW_EXPORT_DIR")
    if not export_dir:
      parts = (self.default_folder or "").split("/")
      if parts[:2] == ["", "mnt"] and len(parts) > 5 and parts[3] == "Users":
        export_dir = "/".join(parts[:5]) + "/Videos/pod-review"
      else:
        export_dir = "~/Videos/pod-review"
    self.export_dir = linux_path(export_dir)
    self.lock = threading.RLock()
    self.opened = {}       # rid -> (entry, G1 rec, {cam: set of segments})
    self.step_cache = {}   # (rid, run) -> (steps, stats)
    self.known_runs = set()

  def env(self):
    """environment of a job's subprocess: the same folders and caches."""
    e = dict(os.environ, REVIEW_HOME=self.home, REVIEW_EXPORT_DIR=self.export_dir, PYTHONDONTWRITEBYTECODE="1")
    if self.default_folder:
      e["REVIEW_DEFAULT_FOLDER"] = self.default_folder
    return e

  def status(self):
    return {"export_dir": self.export_dir, "export_dir_windows": windows_path(self.export_dir), "version": 1}

  # ---- folders and recordings ----
  def folders(self):
    saved = _read_json(os.path.join(self.home, "folders.json"))
    if saved is None:
      saved = [self.default_folder] if self.default_folder and os.path.isdir(self.default_folder) else []
    return saved

  def add_folder(self, path):
    p = linux_path(path)
    if not os.path.isdir(p):
      raise ReviewError(f"not a folder: {path}")
    if not self._scan(p):
      raise ReviewError(f"no recording found in {path} (expected pod/<route>--N)")
    _write_json(os.path.join(self.home, "folders.json"), [*[f for f in self.folders() if f != p], p])
    return self.recordings()

  def remove_folder(self, path):
    p = linux_path(path)
    _write_json(os.path.join(self.home, "folders.json"), [f for f in self.folders() if f != p])
    return self.recordings()

  def _routes(self, folder):
    names = {}
    for d in glob.glob(os.path.join(glob.escape(folder), "pod", "*--*")):
      route, _, seg = os.path.basename(d).rpartition("--")
      if seg.isdigit() and not route.startswith("offroad") and os.path.isdir(d):
        names.setdefault(route, []).append(int(seg))
    return {r: sorted(s) for r, s in names.items()}

  def _scan(self, folder):
    """recordings in a folder, or in its direct subfolders."""
    dirs = [folder] if os.path.isdir(os.path.join(folder, "pod")) else sorted(glob.glob(os.path.join(glob.escape(folder), "*", "")))
    out = []
    for d in (os.path.abspath(x) for x in dirs):
      for route, segs in sorted(self._routes(d).items()):
        rid = hashlib.sha1(f"{os.path.realpath(d)}\0{route}".encode()).hexdigest()[:12]
        out.append({"id": rid, "path": d, "route": route, "seg_list": segs})
    return out

  def cache_dir(self, entry):
    return os.path.join(self.home, entry["route"])

  def _public(self, e):
    core = _read_json(os.path.join(self.cache_dir(e), "summary.json"), {}).get(e["id"])
    dur = core["duration_s"] if core else None
    first = os.path.join(e["path"], "pod", f"{e['route']}--{e['seg_list'][0]}")
    logs = glob.glob(os.path.join(glob.escape(first), "podlog*"))
    when = time.strftime("%d %b %H:%M", time.localtime(os.path.getmtime((logs or [first])[0])))
    length = f"{dur / 60:.1f} min" if dur else f"about {len(e['seg_list'])} min"
    notes = [] if os.path.isdir(os.path.join(e["path"], "stock")) else ["no stock logs"]
    return {"id": e["id"], "label": f"{when}, {length}", "path": e["path"], "duration_s": dur,
            "has_profile": os.path.isfile(os.path.join(self.cache_dir(e), "profile.json")), "segments": len(e["seg_list"]), "notes": notes}

  def _entries(self):
    out, seen = [], set()
    for f in self.folders():
      for e in self._scan(f):
        if e["id"] not in seen:
          seen.add(e["id"])
          out.append(e)
    return out

  def recordings(self):
    return {"folders": self.folders(), "recordings": [self._public(e) for e in self._entries()]}

  def resolve(self, ref):
    """REC of the command line: an id, a folder path, or part of a label."""
    entries = self._entries()
    for e in entries:
      if e["id"] == ref:
        return e
    p = linux_path(ref)
    if os.path.isdir(p):
      found = self._scan(p)
      if found:
        return found[0]
    hits = [e for e in entries if ref.lower() in self._public(e)["label"].lower()]
    if len(hits) == 1:
      return hits[0]
    raise ReviewError(f"unknown recording: {ref}" + (" (matches several)" if hits else ""), 404)

  def _entry(self, rid):
    if rid in self.opened:
      return self.opened[rid][0]
    for e in self._entries():
      if e["id"] == rid:
        return e
    return self.resolve(rid)

  # ---- tracker helpers ----
  def _g2_rec(self, e):
    try:
      return replay.find_recording(e["path"], e["route"])
    except ValueError as ex:
      raise ReviewError(str(ex), 404) from ex

  # ---- the profile ----
  def profile(self, ref):
    e = self._entry(ref)
    return profile_setup.status(self.cache_dir(e), self.home)

  def set_profile(self, ref, values):
    """checks and saves a recording's profile; an opened copy of the recording is dropped (open it again)."""
    e = self._entry(ref)
    if values is not None and not isinstance(values, dict):
      raise ReviewError("values must be an object")
    try:
      out = profile_setup.save(values, self.cache_dir(e), self.home, replay.pod_serials(self._g2_rec(e)))
    except ValueError as ex:
      raise ReviewError(str(ex)) from ex
    with self.lock:
      for rid in [r for r, v in self.opened.items() if v[0]["route"] == e["route"]]:
        self.opened.pop(rid)
        for k in [k for k in self.step_cache if k[0] == rid]:
          self.step_cache.pop(k)
    return out

  # ---- open ----
  def open(self, ref, progress=None, cancel=None):
    """builds / loads the cache of a recording; returns a summary."""
    e = self._entry(ref)
    cache = self.cache_dir(e)
    with self.lock:
      rec = record.open_recording(e["path"], e["route"], cache,
                                       progress=None if progress is None else lambda f, t: progress(0.8 * f, t), cancel=cancel)
      self.opened[e["id"]] = (e, rec, {c: {p[1] for p in v["pictures"]} for c, v in rec.core["cameras"].items()})
      summary = _read_json(os.path.join(cache, "summary.json"), {})
      summary[e["id"]] = {"duration_s": rec.core["duration_s"]}
      _write_json(os.path.join(cache, "summary.json"), summary)
    if progress:
      progress(0.8, "finding events")
    events = self._events(e, rec)
    if progress:
      progress(1.0, "ready")
    core = rec.core
    return {"rec": e["id"], "duration_s": core["duration_s"], "pictures": {c: len(v["pictures"]) for c, v in core["cameras"].items()},
            "gaps": core["missing"], "events": len(events), "faults": sum(x.get("kind") == "fault" for x in events),
            "runs": [r["key"] for r in self.runs(e["id"])], "notes": core["notes"]}

  def _need(self, ref):
    e = self._entry(ref)
    if e["id"] not in self.opened:
      self.open(e["id"])
    return self.opened[e["id"]]

  def is_open(self, rid):
    return rid in self.opened

  def _events(self, e, rec):
    path = os.path.join(self.cache_dir(e), f"events_{e['id']}.json")
    run = self._default_run(e)
    key = [strips.VERSION, _signature(e["path"], e["route"]), run]
    saved = _read_json(path)
    if saved and saved.get("key") == json.loads(json.dumps(key)):
      return saved["events"]
    steps = self._steps(e, run)[0] if run else None
    try:
      events = strips.events(self._g2_rec(e), cache=self.cache_dir(e), steps=steps)
    except ReviewError:
      raise
    except Exception as ex:      # a damaged recording must still open
      return [{"t": 0.0, "kind": "fault", "code": "events_failed", "text": f"event list failed: {type(ex).__name__}: {ex}", "severity": "warning"}]
    _write_json(path, {"key": key, "events": events})
    return events

  def events(self, ref, kind=None):
    e, rec, _ = self._need(ref)
    return [x for x in self._events(e, rec) if kind is None or x.get("kind") == kind]

  # ---- runs, strips, lead ----
  def _settings(self, e, calibration=None, comma_lanes=True, edge_mask=False, own_car=True, own_mask=True):
    return runs.make_settings(self._g2_rec(e), cache=self.cache_dir(e), calibration=calibration, comma_lanes=comma_lanes,
                                       edge_mask=edge_mask, own_car=own_car, own_mask=own_mask)

  def _default_run(self, e):
    try:
      return runs.newest_run(self._g2_rec(e), self._settings(e), cache=self.cache_dir(e))
    except (ReviewError, OSError, ValueError, KeyError):
      return None

  def runs(self, ref):
    e = self._entry(ref)
    return runs.list_runs(self._g2_rec(e), cache=self.cache_dir(e))

  def run_key(self, ref, run):
    """"auto" -> the run the page opens: the newest of the usual settings, else the newest there is, else None.  "none" / None -> None;
    anything else must be a listed run."""
    if run in (None, "", "none"):
      return None
    e = self._entry(ref)
    if run == "auto":
      return self._default_run(e) or next((r["key"] for r in self.runs(e["id"])), None)
    # also the guard for load_run, which reads a pickle.  Listing runs stats the whole recording, so a listed key is remembered
    if (e["id"], run) not in self.known_runs:
      self.known_runs |= {(e["id"], r["key"]) for r in self.runs(e["id"])}
      if (e["id"], run) not in self.known_runs:
        raise ReviewError(f"no such tracker run: {run}", 404)
    return run

  def _steps(self, e, run):
    if run is None:
      return None, None
    k = (e["id"], run)
    if k not in self.step_cache:
      while len(self.step_cache) >= 2:
        self.step_cache.pop(next(iter(self.step_cache)))
      self.step_cache[k] = runs.load_run(self._g2_rec(e), run, cache=self.cache_dir(e))
    return self.step_cache[k]

  def _drawn_run(self, e, run):
    """(steps, stats) for a picture or a video; the stats say when the run is not up to date, so that it is printed on it."""
    steps, stats = self._steps(e, run)
    if stats:
      stats = dict(stats, stale=runs.stale(self._g2_rec(e), stats, cache=self.cache_dir(e)))
    return steps, stats

  def strips(self):
    return strips.STRIPS

  def strip(self, ref, name, run=None, t0=None, t1=None):
    e = self._need(ref)[0]
    if name not in self.strips():
      raise ReviewError(f"unknown strip: {name}", 404)
    steps, stats = self._steps(e, self.run_key(e["id"], run))
    return strips.strip(name, self._g2_rec(e), cache=self.cache_dir(e), steps=steps, stats=stats, t0=t0, t1=t1)

  def lead(self, ref, run="auto", source="model"):
    e = self._need(ref)[0]
    if source not in ("model", "radarState"):
      raise ReviewError("source is model or radarState")
    run = self.run_key(e["id"], run)
    if run is None:
      raise ReviewError("no tracker run: compute one first", 409)
    return strips.lead_compare(self._g2_rec(e), self._steps(e, run)[0], source=source, cache=self.cache_dir(e))

  def calibrations(self, e):
    out = {}
    for d in (self.cache_dir(e), e["path"]):
      for p in sorted(glob.glob(os.path.join(glob.escape(d), "cal*.json"))):
        out.setdefault(os.path.basename(p), p)
    return out

  def _calibration(self, e, calibration):
    """a name from the list; a path only from the command line (the server passes names)."""
    if calibration is None:
      return None
    found = self.calibrations(e).get(calibration) or (linux_path(calibration) if os.path.isfile(linux_path(calibration)) else None)
    if found is None:
      raise ReviewError("no such calibration file", 404)
    return found

  def selfcheck(self, ref, calibration=None, progress=None, cancel=None):
    """does this calibration agree with what the drive itself shows (selfcheck.py)?"""
    e = self._entry(ref)
    settings = self._settings(e, self._calibration(e, calibration))
    rec = self._g2_rec(e)
    reason = runs.can_compute(rec, settings)
    if reason:
      raise ReviewError(reason, 409)
    result = selfcheck.check(rec, settings, self.cache_dir(e), progress=progress, cancel=cancel)
    return dict(result, lines=selfcheck.lines(result))

  def replay(self, ref, calibration=None, comma_lanes=True, edge_mask=False, own_car=True, progress=None, cancel=None, own_mask=True):
    e = self._entry(ref)
    calibration = self._calibration(e, calibration)
    settings = self._settings(e, calibration, comma_lanes, edge_mask, own_car, own_mask)
    rec = self._g2_rec(e)
    reason = runs.can_compute(rec, settings)
    if reason:
      raise ReviewError(reason, 409)
    key = runs.compute(rec, settings, cache=self.cache_dir(e), progress=progress, cancel=cancel)
    stats = runs.load_run(rec, key, cache=self.cache_dir(e))[1]
    text = selfcheck.lines(stats["selfcheck"]) if stats.get("selfcheck") else ["this run was computed before the calibration self-check"]
    return {"run": key, "selfcheck": text + ["WARNING: " + x for x in stats.get("output_warnings", ())]}

  # ---- index and moments ----
  def layer_list(self):
    return layers.LAYERS

  def layer_names(self, layers=None):
    """None -> the default layers; else a list or comma string, checked."""
    known = [x["name"] for x in self.layer_list()]
    if layers is None:
      return {x["name"] for x in self.layer_list() if x.get("default", True)}
    names = set(layers.split(",") if isinstance(layers, str) else layers) - {""}
    if names - set(known):
      raise ReviewError(f"unknown layer(s): {', '.join(sorted(map(str, names - set(known))))}; known: {', '.join(known)}")
    return names

  def index(self, ref):
    e, rec, _ = self._need(ref)
    core = rec.core
    listed = self.runs(e["id"])
    default = self._default_run(e)
    try:
      can = runs.can_compute(self._g2_rec(e), self._settings(e))
    except (ReviewError, OSError, ValueError, KeyError) as ex:
      can = str(ex)
    cameras = {c: {k: v[k] for k in ("title", "width", "height", "pictures")} for c, v in core["cameras"].items()}
    setup = profile_setup.status(self.cache_dir(e), self.home)
    return {"profile": {"present": setup["present"], "missing": setup["missing"]},
            "id": e["id"], "label": self._public(e)["label"], "duration_s": core["duration_s"], "codec": CODEC, "panes": core["panes"],
            "notes": core["notes"], "cameras": cameras, "moments": core["moments"], "layers": self.layer_list(),
            "events": self._events(e, rec), "spans": {"moving": core["moving"], "missing": core["missing"]}, "strips": self.strips(),
            "runs": listed, "run": default, "calibrations": list(self.calibrations(e)), "can_compute": can}

  def moment_index(self, ref, t):
    core = self._need(ref)[1].core
    times = [m[0] for m in core["moments"]]
    if not times:
      raise ReviewError("the recording has no moments", 409)
    j = bisect.bisect_left(times, t)
    return min((x for x in (j - 1, j) if 0 <= x < len(times)), key=lambda x: abs(times[x] - t))

  def moments(self, ref, start=0, n=20, run=None, raw=False, zoom=1.0):
    e, rec, _ = self._need(ref)
    if not 0 <= start or not 0 < n <= 100:
      raise ReviewError("from >= 0 and 0 < n <= 100")
    run = self.run_key(e["id"], run)
    with self.lock:
      moments = layers.moments(rec, start, n, *self._steps(e, run), raw=raw, zoom=self._zoom(zoom))
    return {"from": start, "run": run, "moments": moments}

  def _zoom(self, zoom):
    zoom = float(zoom)
    if not 1.0 <= zoom <= layers.ZOOM_MAX:
      raise ReviewError(f"zoom is 1 .. {layers.ZOOM_MAX:g}")
    return zoom

  def data(self, ref, t, run="auto", raw=False):
    """everything drawn at time t, as numbers."""
    r = self.moments(ref, self.moment_index(ref, t), 1, run, raw)
    return {"run": r["run"], **r["moments"][0]}

  # ---- pictures ----
  def video(self, ref, cam, seg, offset, length):
    e, rec, segs = self._need(ref)
    if cam not in segs or seg not in segs[cam]:
      raise ReviewError("no such camera or minute", 404)
    if offset < 0 or not 0 < length <= MAX_VIDEO:
      raise ReviewError("bad byte range")
    path = rec.video_path(cam, seg)
    if not inside(path, e["path"]):
      raise ReviewError("file is outside the recording folder", 403)
    try:
      with open(path, "rb") as f:
        if offset + length > os.fstat(f.fileno()).st_size:
          raise ReviewError("byte range past the end of the file", 416)
        f.seek(offset)
        return f.read(length)
    except OSError as ex:
      raise ReviewError("video file cannot be read", 404) from ex

  def frame_jpg(self, ref, cam, i, width=960):
    e, rec, segs = self._need(ref)
    pics = rec.core["cameras"].get(cam, {}).get("pictures")
    if pics is None or not 0 <= i < len(pics) or not 16 <= width <= 1920:
      raise ReviewError("no such picture", 404)
    if not inside(rec.video_path(cam, pics[i][1]), e["path"]):
      raise ReviewError("file is outside the recording folder", 403)
    with self.lock:
      rgb = rec.frame_rgb(cam, i)
    if rgb is None:
      raise ReviewError("picture damaged or missing", 404)
    from PIL import Image
    img = Image.fromarray(rgb)
    img = img.resize((width, round(img.height * width / img.width)), Image.BILINEAR)
    b = io.BytesIO()
    img.save(b, "JPEG", quality=85)
    return b.getvalue()

  def _check_out(self, out):
    out = linux_path(out)
    for folder in [*self.folders(), *[v[0]["path"] for v in self.opened.values()]]:
      if inside(out, folder):
        raise ReviewError("never writes into a recording folder", 403)
    return out

  def frame_png(self, ref, t, layer_set=None, run="auto", out="frame.png", raw=False, zoom=1.0):
    e, rec, _ = self._need(ref)
    out = self._check_out(out)
    i = self.moment_index(e["id"], t)
    run = self.run_key(e["id"], run)
    with self.lock:
      img = paint.render(rec, i, self.layer_names(layer_set), *self._drawn_run(e, run), raw=raw, zoom=self._zoom(zoom))
    os.makedirs(os.path.dirname(out), exist_ok=True)
    img.save(out, "PNG")
    return {"path": out, "t": rec.core["moments"][i][0], "run": run}

  # ---- export ----
  def check_export(self, ref, t0, t1, fps, size="1080p"):
    """-> (t0, t1 cut to the recording)."""
    dur = self._need(ref)[1].core["duration_s"]
    t0, t1 = float(t0), min(float(t1), dur)
    if not 0 <= t0 < t1:
      raise ReviewError(f"bad range: the recording is 0 .. {dur:.1f} s")
    if fps not in FPS:
      raise ReviewError("fps is 10 or 20")
    if size not in paint.SIZES:
      raise ReviewError("size is " + " or ".join(paint.SIZES))
    return t0, t1

  def export(self, ref, t0, t1, layer_set=None, run="auto", fps=20, out=None, progress=None, cancel=None, raw=False, size="1080p", zoom=1.0):
    e, rec, _ = self._need(ref)
    zoom = self._zoom(zoom)
    t0, t1 = self.check_export(e["id"], t0, t1, fps, size)
    names = self.layer_names(layer_set)
    run = self.run_key(e["id"], run)
    if out is None:
      when = file_name_part(self._public(e)["label"].split(",")[0].replace(":", ""))        # date and time as the list shows them
      stats = self._steps(e, run)[1]
      what = file_name_part(runs.label(stats)) if stats else "no-tracker"
      stem = f"review_{when}_{what}_{round(t0)}-{round(t1)}s" + ("" if size == "1080p" else f"_{size}")
      out, k = os.path.join(self.export_dir, stem + ".mp4"), 1
      while os.path.exists(out):
        k += 1
        out = os.path.join(self.export_dir, f"{stem}_{k}.mp4")
    out = self._check_out(out)
    os.makedirs(os.path.dirname(out), exist_ok=True)
    part = f"{out}.part{os.getpid()}.mp4"
    try:
      steps, stats = self._drawn_run(e, run)
      paint.export(rec, t0, t1, names, steps, part, fps, progress=progress, cancel=cancel, stats=stats, raw=raw, size=size, zoom=zoom)
      os.replace(part, out)
    finally:
      if os.path.exists(part):
        os.remove(part)
    return {"path": out, "windows_path": windows_path(out), "name": os.path.basename(out), "t0": t0, "t1": t1, "run": run,
            "privacy": PRIVACY_LINE if "pictures" in names else "camera pictures off"}

  def reveal(self, name):
    """"show in folder" for an exported file."""
    path = os.path.join(self.export_dir, str(name))
    if os.path.basename(str(name)) != name or not name.endswith(".mp4") or not os.path.isfile(path) or not inside(path, self.export_dir):
      raise ReviewError("no such exported file", 404)
    try:
      subprocess.run(["explorer.exe", f"/select,{windows_path(path)}"], timeout=15, check=False)
    except (OSError, subprocess.SubprocessError) as ex:
      raise ReviewError(f"cannot open the folder: {ex}", 500) from ex
    return {"ok": True}


# ---- jobs: a slow action runs as `cli.py <command>`, so the page and the command line use the same code and the server stays responsive ----
class Jobs:
  def __init__(self, env):
    self.env, self.jobs, self.n, self.lock = env, {}, 0, threading.Lock()
    self.slot = {"open": threading.Lock(), "replay": threading.Lock(), "export": threading.Lock()}

  def start(self, kind, args, done=None):
    with self.lock:
      self.n += 1
      job = {"id": f"j{self.n}", "kind": kind, "state": "queued", "done": 0, "total": 1000, "message": "waiting", "result": None, "error": None,
             "proc": None, "cancel": False}
      self.jobs[job["id"]] = job
    t = threading.Thread(target=self._run, args=(job, args, done), daemon=True)
    job["thread"] = t
    t.start()
    return job["id"]

  def _run(self, job, args, done):
    heavy = self.slot["replay" if job["kind"] == "export" else job["kind"]]      # replay and export take turns (cores)
    with heavy:
      with self.lock:
        if job["cancel"]:
          job.update(state="cancelled", message="cancelled")
          return
        job["proc"] = subprocess.Popen([sys.executable, os.path.join(HERE, "cli.py"), *args, "--json", "--progress"],
                                       stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, env=self.env, start_new_session=True)
        job.update(state="running", message="starting")
      proc = job["proc"]
      out = []
      reader = threading.Thread(target=lambda: out.append(proc.stdout.read()), daemon=True)
      reader.start()
      tail = []
      for line in proc.stderr:
        if line.startswith("PROGRESS "):
          _, f, text = line.rstrip("\n").split(" ", 2)
          job.update(done=int(float(f) * 1000), message=text)
        else:
          tail = [*tail[-5:], line.rstrip()]
      code = proc.wait()
      reader.join()
    try:
      result = json.loads(out[0]) if out and out[0].strip() else None
    except ValueError:
      result = None
    if job["cancel"]:
      job.update(state="cancelled", message="cancelled")
    elif code in (0, 1) and result is not None:
      try:
        if done:
          done(result)
        job.update(state="done", done=1000, message="done", result=result)
      except Exception as ex:
        job.update(state="error", error=f"{type(ex).__name__}: {ex}")
    else:
      job.update(state="error", error=(result or {}).get("error") or " | ".join(tail) or f"exit {code}")

  def get(self, jid):
    job = self.jobs.get(jid)
    if job is None:
      raise ReviewError("no such job", 404)
    return {k: job[k] for k in ("id", "kind", "state", "done", "total", "message", "result", "error")}

  def cancel(self, jid):
    self.get(jid)
    job = self.jobs[jid]
    with self.lock:
      if job["state"] in ("queued", "running"):
        job["cancel"] = True
        if job["proc"] is not None and job["proc"].poll() is None:
          job["proc"].terminate()      # our own child; cli.py turns SIGTERM into cancel(), so nothing is left behind
    return self.get(jid)

  def close(self):
    for jid in list(self.jobs):
      self.cancel(jid)
    for job in list(self.jobs.values()):
      p = job["proc"]
      if p is not None:
        try:
          p.wait(timeout=20)
        except subprocess.TimeoutExpired:
          p.kill()
