"""Replay of one recorded drive through the unmodified podtrackd.PodTrackDaemon (Python core).

  run_replay(recording, settings, progress=None, cancel=None) -> (steps, stats)

`recording` is a folder (the drive_copy.py layout pod/ + stock/, or a pod-only folder) or a Recording; `settings` is a dict
{profile, calibration (path or document), comma_lanes, edge_mask, own_car, own_mask}.  The profile (DESIGN.md 6.1) says which recorded camera looks
where and which calibration camera it is.

CAMERA IDS.  In the recording, camera 0 = pod_lf.hevc and camera 1 = pod_lr.hevc.  In the calibration file and in ALL output (cam ids,
seen_by names l0 / l1) 0 = FORWARD and 1 = REARWARD: the profile's "cal" number of each recorded camera.
Frame: x forward, y left, origin rear-axle centre.  Times: comma boot clock, seconds.
"""
import collections
import hashlib
import json
import math
import os
import re
import sys
from pathlib import Path
from types import SimpleNamespace as NS

sys.dont_write_bytecode = True
ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
  sys.path.insert(0, str(ROOT))
os.environ.setdefault("SIDEPOD_PROC", "1")

import numpy as np
import zstandard
from openpilot.cereal import log
from openpilot.starpilot.sidepod import calibration, podtrackd

SEG_DIR = re.compile(r"^(?P<route>.+)--(?P<seg>\d+)$")
WIRE_CAMS = ("lf", "lr", "rf", "rr")          # pod_<name>.hevc; wire camera id of a side pod = 0 for ?f, 1 for ?r
# The lens-edge rule drops a box whose centre is beyond EDGE_FRAC of the image circle.  It exists only here: the live tracker on the comma
# has no such rule, so it is OFF unless asked for (it can make the zone read free with a vehicle beside us).
EDGE_FRAC = 0.97
TRACK_FIELDS = ("id", "x", "y", "heading", "length", "width", "speed", "p_exist", "cls", "state", "seen_by", "sigma_x", "sigma_y")
EVENTS = ("podDetections", "podLanes", "podLinkState", "podImu", "carState", "carParams", "gyroscope", "extrinsicsCalibration", "modelV2")
TICK_NS = 10_000_000
GAP_NS = 120_000_000_000       # a longer hole in the logs is jumped over, not ticked through
# files whose content decides a tracker run (with the files of this tool): paths below the sidepod package
SOURCES = ("podtrackd.py", "ownmask.py", "calibration.py", "limits.py", "preferences.py", "calsnap.py", "podcal", "track")


class Cancelled(Exception):
  pass


# ---- the recording --------------------------------------------------------------------------------------------

class Recording:
  """one route of a folder.  segments {n: {"pod": [log files], "stock": file or None}}; missing {"segments", "pod", "stock"}."""

  def __init__(self, folder, route, pod_root, stock_root, segments, missing):
    self.folder, self.route, self.pod_root, self.stock_root = folder, route, pod_root, stock_root
    self.segments, self.missing = segments, missing

  def files(self):
    """every log file the replay reads, in order."""
    for n in sorted(self.segments):
      s = self.segments[n]
      yield from s["pod"]
      if s["stock"]:
        yield s["stock"]


def _segment_dirs(root):
  out = collections.defaultdict(dict)
  if root and os.path.isdir(root):
    for e in os.scandir(root):
      m = SEG_DIR.match(e.name)
      if m and e.is_dir() and not m["route"].startswith("offroad"):
        out[m["route"]][int(m["seg"])] = e.path
  return out


def _pod_root(folder):
  sub = os.path.join(folder, "pod")
  return sub if os.path.isdir(sub) else folder


def _podlogs(d):
  def order(name):
    part = name.split(".")
    return (int(part[1]) if len(part) > 2 and part[1].isdigit() else -1, name)
  return [os.path.join(d, n) for n in sorted((n for n in os.listdir(d) if re.fullmatch(r"podlog(\.\d+)?\.zst", n)), key=order)]


def _stock_log(d):
  for n in ("rlog.zst", "rlog", "rlog.bz2"):
    if d and os.path.isfile(os.path.join(d, n)):
      return os.path.join(d, n)
  return None


def list_routes(folder):
  """route names of a folder, the one with the most segments first."""
  pods = _segment_dirs(_pod_root(str(folder)))
  return sorted((r for r in pods if any(_podlogs(d) for d in pods[r].values())), key=lambda r: (-len(pods[r]), r))


def find_recording(folder, route=None):
  folder = str(folder)
  routes = list_routes(folder)
  if route is None and routes:
    route = routes[0]
  if route not in routes:
    raise ValueError(f"no pod recording {route or ''} under {folder}")
  pod_root = _pod_root(folder)
  stock_root = os.path.join(folder, "stock")
  stock_root = stock_root if os.path.isdir(stock_root) else None
  pod, stock = _segment_dirs(pod_root)[route], _segment_dirs(stock_root).get(route, {})
  numbers = sorted(set(pod) | set(stock))
  segments, missing = {}, dict(segments=sorted(set(range(numbers[0], numbers[-1] + 1)) - set(numbers)), pod=[], stock=[])
  for n in numbers:
    logs = _podlogs(pod[n]) if n in pod else []
    st = _stock_log(stock.get(n))
    if not logs:
      missing["pod"].append(n)
    if not st:
      missing["stock"].append(n)
    segments[n] = dict(pod=logs, stock=st)
  return Recording(folder, route, pod_root, stock_root, segments, missing)


def pod_serials(recording):
  """{side: serial of that side's pod} as the recording's own link messages say it (the first minute that names one)."""
  rec = as_recording(recording)
  out = {}
  for n in sorted(rec.segments):
    for f in rec.segments[n]["pod"]:
      for m in read(f):
        if m.which() == "podLinkState":
          for q in m.podLinkState.pods:
            if str(q.serial):
              out.setdefault(str(q.side), str(q.serial))
          if len(out) == 2:
            return out
      if out:
        return out
  return out


def as_recording(recording):
  return recording if isinstance(recording, Recording) else find_recording(recording)


# ---- the profile ----------------------------------------------------------------------------------------------

def default_profile():
  """no profile: camera names as recorded.  The car figures are round PLACEHOLDERS for no car in particular: set up the recording."""
  return {"side": "left", "note": "front / rear not confirmed",
          "cameras": {"lf": {"looks": "front", "cal": 0, "circle": None}, "lr": {"looks": "rear", "cal": 1, "circle": None}},
          "calibration": None, "car": {"wheelbase": 2.70, "front_overhang": 0.90, "length": 4.60, "width": 1.80}, "comma_x": 1.4}


def camera_map(profile):
  """-> {wire cam id: output (calibration) cam id}, {output cam id: image circle or None}, the sentence that says it."""
  side = profile["side"]
  mapping, circle, words = {}, {}, []
  for name, c in profile["cameras"].items():
    if name[0] != side[0]:
      continue
    wire = 0 if name[1] == "f" else 1
    mapping[wire] = int(c["cal"])
    circle[int(c["cal"])] = c.get("circle")
    words.append(f"recorded cam {wire} (pod_{name}) looks {c['looks']} = output cam {c['cal']}")
  if sorted(mapping.values()) != list(range(len(mapping))) or not mapping:
    raise ValueError("profile: the cameras of side %r must have different cal numbers 0, 1" % side)
  return mapping, circle, "; ".join(words)


def own_car_box(car):
  """(x from, x to, |y| below) in metres: a track centre in here is inside our own car."""
  front = car["wheelbase"] + car["front_overhang"]
  return (round(front - car["length"], 1), round(front, 1), car["width"] / 2)


def source_hash():
  base = Path(podtrackd.__file__).resolve().parent
  files = []
  for s in SOURCES:
    p = base / s
    files += sorted(p.rglob("*.py")) if p.is_dir() else [p]
  files.append(Path(__file__).resolve())
  h = hashlib.sha256()
  for p in files:
    h.update(p.name.encode() + b"\0" + p.read_bytes())
  return h.hexdigest()[:16]


def input_signature(recording):
  """hash of the log files (name below the folder, size, modification time)."""
  rec = as_recording(recording)
  h = hashlib.sha256()
  for f in rec.files():
    st = os.stat(f)
    h.update(f"{os.path.relpath(f, rec.folder)}\0{st.st_size}\0{st.st_mtime_ns}\n".encode())
  return h.hexdigest()[:16]


def load_calibration(cal):
  """path or document -> parsed calibration, and the hash of its content."""
  if isinstance(cal, (str, os.PathLike)):
    with open(cal) as f:
      cal = json.load(f)
  return calibration.parse(cal), hashlib.sha256(json.dumps(cal, sort_keys=True).encode()).hexdigest()[:16]


# ---- the replay -----------------------------------------------------------------------------------------------

def drawable(q):
  return all(math.isfinite(v) for v in (q.x, q.y, q.heading, q.length, q.width, q.speed))


def track_tuple(q):
  """TRACK_FIELDS of one output track; a probability or deviation that is not a number (a dropped track) reads 0."""
  def num(v):
    return float(v) if math.isfinite(v) else 0.0
  return (q.id, q.x, q.y, q.heading, q.length, q.width, q.speed, num(q.p_exist), q.cls, q.state, tuple(q.seen_by),
          num(math.sqrt(max(float(q.cov[0][0]), 0.0))), num(math.sqrt(max(float(q.cov[1][1]), 0.0))))

class Body:
  """a pod message body with some fields replaced (the capnp reader itself stays untouched)."""
  def __init__(self, src, **over):
    self._src = src
    self.__dict__.update(over)

  def __getattr__(self, name):
    return getattr(self._src, name)


def in_dark_edge(det, circle):
  cx, cy, r = circle
  return math.hypot(det.kpX[4] - cx, det.kpY[4] - cy) > EDGE_FRAC * r


def adapt(which, msg, mapping, circles, edge_mask, counts):
  """the two input corrections (camera ids; the calibration file is the other) and the dark-edge mask."""
  if which in ("podDetections", "podLanes"):
    src = getattr(msg, which)
    cam = mapping[int(src.cam)]
    over = {"cam": cam}
    if which == "podDetections":
      dets = list(src.detections)
      for d in dets:
        counts[f"detections cam{cam} {d.cls}"] += 1
      if edge_mask and circles.get(cam):
        keep = []
        for d in dets:
          if len(d.kpX) == 5 and in_dark_edge(d, circles[cam]):
            counts[f"edge-masked cam{cam} {d.cls}"] += 1
          else:
            keep.append(d)
        over["detections"] = keep
    return NS(**{which: Body(src, **over), "logMonoTime": msg.logMonoTime})
  return msg


def read(path):
  """events of a .zst log; a damaged or cut log is read up to the break."""
  try:
    with open(path, "rb") as f:
      data = f.read()
    if path.endswith(".zst"):
      reader = zstandard.ZstdDecompressor().stream_reader(data, read_across_frames=True)
      chunks = []
      try:
        while chunk := reader.read(1 << 20):
          chunks.append(chunk)
      except zstandard.ZstdError:
        print("log cut off:", os.path.basename(path), file=sys.stderr)
      data = b"".join(chunks)
    elif path.endswith(".bz2"):
      import bz2
      data = bz2.decompress(data)
    yield from log.Event.read_multiple_bytes(data)
  except Exception as e:
    print("read error", os.path.basename(path), type(e).__name__, file=sys.stderr)


def usable_segments(rec, segments=None):
  """segments with both logs: the tracker needs our speed."""
  return [n for n in sorted(rec.segments) if rec.segments[n]["pod"] and rec.segments[n]["stock"] and (segments is None or n in segments)]


def drive_events(rec, segments, progress=None, cancel=None):
  """(t, which, msg) of the pod logs and the stock rlogs in time order, across segment boundaries."""
  carry = []
  for i, n in enumerate(segments):
    if cancel and cancel():
      raise Cancelled()
    if progress:
      progress(i / len(segments), f"minute {i + 1} of {len(segments)}")
    ev = []
    for f in (*rec.segments[n]["pod"], rec.segments[n]["stock"]):
      for m in read(f):
        w = m.which()
        if w in EVENTS:
          ev.append((m.logMonoTime, w, m))
    if not ev:
      continue
    hold = max(e[0] for e in ev) - 3_000_000_000
    ev = sorted(carry + ev, key=lambda e: e[0])
    carry = [e for e in ev if e[0] > hold]
    yield from (e for e in ev if e[0] <= hold)
  yield from carry


def run(events, cal, profile=None, comma_lanes=True, edge_mask=False, own_car=True, cancel=None, own_mask=True):
  """-> (steps, stats).  events: (t ns, which, msg) in time order, RECORDED camera ids; cal: a parsed calibration."""
  profile = profile or default_profile()
  mapping, circles, note = camera_map(profile)
  side = profile["side"]
  box = own_car_box(profile["car"])
  clk = [0]
  counts = collections.Counter()
  bad_ids = set()
  prefs = NS(pods=[(cal.serial, NS(side=side, calibration="cal.json"))])
  d = podtrackd.PodTrackDaemon(prefs, lambda name, serial: cal, core="python", clock=lambda: clk[0], own_car_mask=own_mask)
  if d.cal_reject:
    raise ValueError(f"calibration refused: {d.cal_reject}")
  original = podtrackd.valid_output

  def drop_bad(out, partial_zones=False):
    good = [t for t in out.tracks if podtrackd.valid_covariance(t.cov) and podtrackd.valid_covariance(t.point_cov)]
    if len(good) != len(out.tracks):
      out.review_dropped = [t for t in out.tracks if all(t is not g for g in good)]      # kept for the viewer, never published
      counts["tracks dropped for covariance (step x track)"] += len(out.tracks) - len(good)
      counts["steps with a covariance drop"] += 1
      bad_ids.update({t.id for t in out.tracks} - {t.id for t in good})
      out.tracks = good
    ok = original(out, partial_zones)
    counts["outputs refused by the daemon"] += not ok
    return ok

  steps, ego, wheelbase = [], [], set()
  born, inside_ids, latency = set(), set(), []
  nxt = None
  n_events = 0
  podtrackd.valid_output = drop_bad
  try:
    for t, w, m in events:
      n_events += 1
      if cancel and not n_events % 2000 and cancel():
        raise Cancelled()
      if nxt is None or t - nxt > GAP_NS:
        nxt = t
      while nxt < t:
        clk[0] = nxt
        d.safe_tick(nxt)
        while d.process_one():
          o = d.output
          if o is None or (steps and steps[-1]["t"] == d.valid_ns * 1e-9):
            continue
          now = d.valid_ns * 1e-9
          last = next((e for e in reversed(ego) if e[0] <= now), None)
          tr, tr_removed, new = [], [], []
          for q in o.tracks:
            if own_car and box[0] <= q.x <= box[1] and abs(q.y) < box[2]:
              counts["tracks removed inside own car (step x track)"] += 1
              inside_ids.add(q.id)
              tr_removed.append(track_tuple(q))
              continue
            if q.id not in born:
              born.add(q.id)
              new.append(q.id)
            tr.append(track_tuple(q))
          tr_dropped = [track_tuple(q) for q in getattr(o, "review_dropped", ()) if drawable(q)]
          why = d.side_reason(side, nxt)
          steps.append(dict(t=now, v=None if last is None else last[1], turn=None if last is None else last[2],
                            tr=tr, tr_removed=tr_removed, tr_dropped=tr_dropped,
                            tid_new=new,
                            lanes=[(np.array(b.y, np.float32), np.array(b.known, bool)) for b in o.lanes],
                            edges=[(np.array(b.y, np.float32), np.array(b.known, bool)) for b in o.edges],
                            zone={k: (z.state, z.p_occupied) for k, z in o.zones.items()}, reason=why, why=why,
                            lane_keys=[b.key for b in o.lanes], edge_keys=[b.key for b in o.edges], cams=note))
        nxt += TICK_NS
      clk[0] = t
      if w == "carParams":
        wheelbase.add(round(float(m.carParams.wheelbase), 4))
      if w == "modelV2" and not comma_lanes:
        continue
      if w == "podDetections" and m.podDetections.midExposureNs > 0:
        latency.append((t - m.podDetections.midExposureNs) * 1e-6)
      try:
        body = adapt(w, m, mapping, circles, edge_mask, counts)
      except Exception as e:
        counts[f"adapt error {w} {type(e).__name__}"] += 1
        continue
      d.dispatch(w, body, t)
      if w == "carState" and d.ego:
        s = d.ego[-1]
        if not ego or s.t > ego[-1][0]:
          ego.append((s.t, s.speed, s.yaw_rate))
  finally:
    podtrackd.valid_output = original
  # speed and turn rate drive the time shift of the viewer: always filled (steps before the first sample take the first one)
  first = ego[0] if ego else (0.0, 0.0, 0.0)
  for s in steps:
    if s["v"] is None:
      s["v"], s["turn"] = first[1], first[2]
    s["yaw_rate"] = s["turn"]
  c = d.counters
  cams = {"cal cam %d virtual f" % k: round(v.virtual_f) for k, v in cal.cameras.items()}
  stats = dict(camera_ids=note, comma_lanes=comma_lanes, edge_mask=edge_mask, edge_frac=EDGE_FRAC, own_car=own_car, own_mask=own_mask,
               own_car_ignored=list(c.own_car_ignored), own_car_bumper_x=float(d.snap.zone.ego_front),
               own_car_rear_x=float(d.snap.zone.ego_rear), core=d.core_name,
               steps=len(steps), frames_used=c.used, core_resets=c.core_errors + c.worker_errors, dropped_cycles=c.dropped_cycles,
               refused_late=c.refused_late, refused_uncalibrated=c.refused_uncalibrated, incomplete_frames=c.incomplete_frames,
               malformed=c.malformed, ego_refused=c.ego_refused, ego_samples=len(ego), distinct_tracks=len(born),
               tracks_dropped_ids=len(bad_ids), tracks_inside_car_ids=len(inside_ids), wheelbase_m=sorted(wheelbase),
               message_minus_midexposure_ms_median=float(np.median(latency)) if latency else None,
               why=dict(collections.Counter(str(s["why"]) for s in steps)), counts=dict(sorted(counts.items())),
               track_fields=list(TRACK_FIELDS), **cams)
  return steps, stats


def run_replay(recording, settings, progress=None, cancel=None):
  """the whole recording (settings["segments"]: only these).  Minutes without both logs are skipped and listed in stats."""
  rec = as_recording(recording)
  profile = settings.get("profile") or default_profile()
  if not settings.get("calibration"):
    raise ValueError("no calibration file: the tracker cannot run")
  cal, cal_hash = load_calibration(settings["calibration"])
  wanted = settings.get("segments")
  segments = usable_segments(rec, None if wanted is None else set(wanted))
  if not segments:
    raise ValueError("no minute with both a pod log and a stock log: the tracker cannot run")
  comma_lanes, own_car, own_mask = (bool(settings.get(k, True)) for k in ("comma_lanes", "own_car", "own_mask"))
  edge_mask = bool(settings.get("edge_mask", False))
  steps, stats = run(drive_events(rec, segments, progress, cancel), cal, profile, comma_lanes, edge_mask, own_car, cancel, own_mask)
  wb = stats["wheelbase_m"]
  assumed = profile["car"]["wheelbase"]
  stats["warnings"] = [] if not wb or all(abs(w - assumed) <= 0.005 for w in wb) else [
    f"carParams wheelbase {wb} m is not the profile's {assumed} m (the calibration's camera x assumes it)"]
  stats["segments"] = segments
  stats["segments_skipped"] = [n for n in rec.segments if n not in segments and (wanted is None or n in wanted)] + rec.missing["segments"]
  stats["settings"] = dict(comma_lanes=comma_lanes, edge_mask=edge_mask, own_car=own_car, own_mask=own_mask, calibration_hash=cal_hash,
                           side=profile["side"], cameras=profile["cameras"], car=profile["car"], segments=wanted)
  stats["input_signature"] = input_signature(rec)
  stats["source_hash"] = source_hash()
  if progress:
    progress(1.0, "done")
  return steps, stats
