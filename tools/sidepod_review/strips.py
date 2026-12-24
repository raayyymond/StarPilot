"""Event marks, the strips under the timeline and the comparison with the comma's lead car.

All times returned are seconds since time zero (record.time_zero, the video's own).  Nothing here reads
positions, VIN, serials or wall-clock time into its results.  The logs are read once per recording and kept in the cache.
"""
import glob
import json
import math
import os
import pickle
import sys

import numpy as np

import record
import replay
import runs
from layers import lead_position
from openpilot.starpilot.sidepod.podinspect import analyze, store

VERSION = 3
LEAD_PROB = 0.5
GATE_ALONG, GATE_SIDE = 8.0, 2.5        # m: the tracked car nearest the lead must be this close
MATCH_S = 0.1                           # s: a lead sample belongs to the tracker step this close
VEHICLES = (0, 1)                       # car, large vehicle
GAP_S = 1.0                             # a longer hole in a series is not bridged

STRIPS = {
  "speed": dict(title="speed", unit="m/s", needs_run=False),
  "zone": dict(title="side zone", unit="probability", needs_run=True),
  "lead_diff": dict(title="lead difference", unit="m", needs_run=True),
  "turn_rate": dict(title="turn rate", unit="rad/s", needs_run=False),
  "pod_imu": dict(title="pod IMU", unit="m/s^2", needs_run=False),
  "delay": dict(title="picture to comma delay", unit="ms", needs_run=False),
  "clock_bound": dict(title="clock bound", unit="us", needs_run=False),
  "exposure": dict(title="exposure", unit="us", needs_run=False),
  "gain": dict(title="gain", unit="x", needs_run=False),
  "temperature": dict(title="pod temperature", unit="deg C", needs_run=False),
}
# podinspect finding code -> event kind
KINDS = {"fault": "fault", "recovery": "fault", "pod_overtemp_protection": "temp", "pod_temp_near_limit": "temp", "pod_disconnect": "link",
         "stream_stale": "link", "sync_lost": "sync", "sync_holdover": "sync", "sync_step": "sync", "sync_never_locked": "sync",
         "times_not_converted": "sync"}


# ---- reading --------------------------------------------------------------------------------------------------

def _extract(rec, progress=None):
  """one pass over all logs -> plain lists; t = comma boot clock, s."""
  car, gyro, acc, model, lead1, lead2, alerts, marks = [], [], [], [], [], [], [], []
  imu, delay, frames, link = [], [], [], []
  active = set()
  clock = record.CommaClock()
  numbers = sorted(rec.segments)
  for i, n in enumerate(numbers):
    if progress:
      progress(i / len(numbers), f"reading minute {i + 1} of {len(numbers)}")
    seg = rec.segments[n]
    for f in seg["pod"]:
      for m in replay.read(f):
        w = m.which()
        t = m.logMonoTime * 1e-9
        if w == "podImu":
          b = m.podImu
          g, a, ns = list(b.gyro), list(b.accel), list(b.sampleNs)
          if b.timesConverted and len(ns) and len(g) == 3 * len(ns) == len(a):
            imu.append((sum(ns) / len(ns) * 1e-9, *np.mean(np.reshape(g, (-1, 3)), 0), *np.mean(np.reshape(a, (-1, 3)), 0)))
        elif w == "podDetections":
          b = m.podDetections
          if b.midExposureValid and b.midExposureNs:
            delay.append((b.midExposureNs * 1e-9, int(b.cam), (m.logMonoTime - b.midExposureNs) * 1e-6))
        elif w == "podFrame":
          b = m.podFrame
          if b.midExposureValid:
            frames.append((b.midExposureNs * 1e-9, int(b.cam), float(b.exposureUs), float(b.gain)))
        elif w == "podLinkState":
          for q in m.podLinkState.to_dict().get("pods", [])[:1]:
            sync, health = q.get("sync", {}), q.get("health") or {}
            bound = sync.get("boundNs", 0)
            ok = q.get("connected") and sync.get("state") in ("locked", "holdover") and 0 < bound < (1 << 62)
            temp = health.get("cpuTempC") if q.get("connected") and health.get("valid") else None
            link.append((t, bound * 1e-3 if ok else math.nan, math.nan if not temp else float(temp)))
    if seg["stock"]:
      for m in replay.read(seg["stock"]):
        w = m.which()
        t = m.logMonoTime * 1e-9
        if w == "carState":
          car.append((t, m.carState.vEgo))
        elif w == "gyroscope":
          gyro.append((t, *list(m.gyroscope.gyroUncalibrated.v)))
        elif w == "accelerometer":
          acc.append((t, *list(m.accelerometer.acceleration.v)))
        elif w == "modelV2":
          v, picture = m.modelV2.leadsV3, clock.model(m)
          if len(v):
            L = v[0]
            model.append((picture, L.prob, L.x[0], L.y[0], L.v[0]))
        elif w == "radarState":
          r = m.radarState
          for out, L in ((lead1, r.leadOne), (lead2, r.leadTwo)):
            if L.present:
              out.append((m.logMonoTime, r.mdMonoTime, L.modelProb, L.dRel, L.yRel, L.vLead, float(L.radar)))
        elif w == "onroadEvents":
          now = {str(e.name): e for e in m.onroadEvents}
          for name in sorted(set(now) - active):
            e = now[name]
            level = next((k for k in ("immediateDisable", "softDisable", "userDisable", "noEntry", "warning", "permanent") if getattr(e, k)), None)
            if level:
              alerts.append((t, name, level))
          active = set(now)
        elif w == "userBookmark":
          marks.append(t)

  lead1, lead2 = ([(clock.radar(r[0], r[1]), *r[2:]) for r in rows] for rows in (lead1, lead2))

  def arr(rows, width):
    a = np.array(rows, np.float64).reshape(-1, width)
    return a[np.argsort(a[:, 0], kind="stable")]

  return dict(t0=record.time_zero(rec) * 1e-9, car=arr(car, 2), gyro=arr(gyro, 4), acc=arr(acc, 4), imu=arr(imu, 7), delay=arr(delay, 3),
              frames=arr(frames, 4), link=arr(link, 3), model=arr(model, 5), leadOne=arr(lead1, 6), leadTwo=arr(lead2, 6),
              alerts=sorted(alerts), bookmarks=sorted(marks), health=_health(rec), snapshots=_snapshots(rec))


def _health(rec):
  """podinspect's findings as they happened -> ([(t s, code, severity, pod, cam, count)], "" or why there are none)."""
  token = store.POD_ROOT.set(rec.pod_root)
  try:
    sel = store.select(rec.route, rec.stock_root or rec.pod_root)
    a = analyze.Analysis(sel)
    return [(e["t"] * 1e-9, e["code"], e["severity"], e["pod"], e["cam"], e["n"]) for e in a.events], ""
  except Exception as e:           # a damaged recording must still open
    return [], f"health findings not available: {type(e).__name__}"
  finally:
    store.POD_ROOT.reset(token)


def _snapshots(rec):
  out = []
  for p in sorted(glob.glob(os.path.join(rec.pod_root, "drive", glob.escape(rec.route), "snapshot_*.json"))):
    try:
      with open(p) as f:
        doc = json.load(f)
      out.append((doc["clocks"]["bootNs"] * 1e-9, str(doc.get("when", ""))[:12]))
    except (OSError, ValueError, KeyError, TypeError):
      pass
  return out


_MEMORY = {}


def data(recording, cache=None, progress=None):
  """the recording's tables, from memory, the cache or the logs."""
  rec = replay.as_recording(recording)
  sig = f"{VERSION}-{replay.input_signature(rec)}"
  path = runs.cache_dir(rec, cache) / f"strips-{sig}.pkl"
  if str(path) not in _MEMORY:
    d = None
    try:
      with open(path, "rb") as f:
        d = pickle.load(f)         # our own cache, written below
    except (OSError, EOFError, pickle.UnpicklingError):
      pass
    if d is None:
      d = _extract(rec, progress)
      d["missing"] = rec.missing
      path.parent.mkdir(parents=True, exist_ok=True)
      tmp = f"{path}.{os.getpid()}.tmp"
      with open(tmp, "wb") as f:
        pickle.dump(d, f, protocol=4)
      os.replace(tmp, path)
    _MEMORY.clear()
    _MEMORY[str(path)] = d
  return _MEMORY[str(path)]


# ---- events ---------------------------------------------------------------------------------------------------

def events(recording, cache=None, steps=None):
  """[{t, kind, code, text, severity}] sorted by t.  steps (a tracker run) add "<pod's side> zone becomes occupied"."""
  d = data(recording, cache)
  t0 = d["t0"]
  out = []

  def add(t, kind, code, text, severity="info"):
    t = None if t is None else t - t0
    if t is not None and t < 0:                     # stock logs can start before the pod's: there is no picture to jump to
      if t < -1.0:
        text += f" ({-t:.0f} s before the video starts)"
      t = 0.0
    out.append(dict(t=None if t is None else round(t, 3), kind=kind, code=code, text=text, severity=severity))

  findings, problem = d["health"]
  for t, code, severity, _pod, cam, n in findings:
    words = code.replace("_", " ")
    if cam is not None and cam >= 0:
      words += f", camera {cam}"
    if n and n > 1:
      words += f" ({n})"
    add(t, KINDS.get(code, "missing"), code, words, severity)
  if problem:
    add(t0, "fault", "no_health", problem, "warn")
  starts = _segment_starts(replay.as_recording(recording), t0)
  for what, key in (("minute", "segments"), ("pod log of minute", "pod"), ("stock log of minute", "stock")):
    for n in d["missing"][key]:
      add(starts.get(n), "missing", "missing_" + key, f"{what} {n} is missing", "warn")
  for t, name, level in d["alerts"]:
    add(t, "comma", name, f"{name} ({level})", "error" if "Disable" in level else "warn" if level == "warning" else "info")
  for t in d["bookmarks"]:
    add(t, "bookmark", "bookmark", "bookmark")
  for t, when in d["snapshots"]:
    add(t, "snapshot", "snapshot", f"drive snapshot ({when})")
  occupied = False
  side = runs.load_profile(recording, cache)["side"] if steps else None
  for s in steps or ():
    state = s["zone"].get(side, ("unknown", 0.0))[0]
    if state == "occupied" and not occupied:
      add(s["t"], "zone", f"{side}_occupied", f"{side} zone becomes occupied")
    occupied = state == "occupied"
  return sorted(out, key=lambda e: -1.0 if e["t"] is None else e["t"])


def _segment_starts(rec, t0):
  """{segment number: its start, comma boot s}: 60 s per segment, counted from the first one with a pod log (time zero)."""
  zero = min((n for n, s in rec.segments.items() if s["pod"]), default=min(rec.segments))
  return {n: t0 + 60.0 * (n - zero) for n in range(min(rec.segments), max(rec.segments) + 1)}


# ---- the comma's lead -----------------------------------------------------------------------------------------

def match_track(tracks, x, y):
  """the tracked vehicle nearest to the lead inside the gate -> (id, along, side) = our rear bumper minus theirs, or None."""
  best = None
  for q in tracks:
    if q[8] not in VEHICLES:
      continue
    along = q[1] - q[4] / 2 * abs(math.cos(q[3])) - x
    side = q[2] - y
    if abs(along) <= GATE_ALONG and abs(side) <= GATE_SIDE and (best is None or math.hypot(along, side) < math.hypot(best[1], best[2])):
      best = (q[0], along, side)
  return best


def lead_text(row):
  text = f"lead {row['lead_m']:.1f} m, p {row['p']:.2f}, {row['kind']} | "
  if row["track"] is None:
    return text + "no tracked car near"
  return text + f"our #{row['track']}: {row['along']:+.1f} m along, {row['side']:+.1f} m sideways"


def compare(steps, samples, source, profile, t0):
  """one row per tracker step that has a lead with probability LEAD_PROB or more."""
  car = profile["car"]
  front = car["wheelbase"] + car["front_overhang"]
  times = samples[:, 0] if len(samples) else np.zeros(0)
  rows = []
  for s in steps:
    i = int(np.searchsorted(times, s["t"]))
    near = [j for j in (i - 1, i) if 0 <= j < len(times) and abs(times[j] - s["t"]) <= MATCH_S]
    if not near:
      continue
    j = min(near, key=lambda j: abs(times[j] - s["t"]))
    x, y, v, p, kind = lead_position(samples[j], source, profile["comma_x"], front)
    if p < LEAD_PROB:
      continue
    x += (v - s["v"]) * (s["t"] - times[j])        # moved to the step's time
    hit = match_track(s["tr"], x, y)
    row = dict(t=round(s["t"] - t0, 3), lead_m=round(float(x - front), 2), p=round(float(p), 2), kind=kind,
               track=None if hit is None else int(hit[0]), along=None if hit is None else round(float(hit[1]), 2),
               side=None if hit is None else round(float(hit[2]), 2))
    row["text"] = lead_text(row)
    rows.append(row)
  return rows


def summary(rows):
  hits = [r for r in rows if r["track"] is not None]
  out = dict(lead_steps=len(rows), matched=len(hits), share=round(len(hits) / len(rows), 3) if rows else None)
  for name in ("along", "side"):
    v = [r[name] for r in hits]
    out[name] = None if not v else dict(median=round(float(np.median(v)), 2), p10=round(float(np.percentile(v, 10)), 2),
                                        p90=round(float(np.percentile(v, 90)), 2))
  return out


def lead_compare(recording, steps, source="model", cache=None):
  """source: "model" (modelV2 lead), "radarState" / "leadOne", "leadTwo"."""
  key = {"model": "model", "radarState": "leadOne", "leadOne": "leadOne", "leadTwo": "leadTwo"}.get(source)
  if key is None:
    raise ValueError(f"unknown lead source {source!r}")
  d = data(recording, cache)
  rows = compare(steps, d[key], "model" if key == "model" else "radarState", runs.load_profile(recording, cache), d["t0"])
  return dict(source=source, rows=rows, summary=summary(rows), note="the comma's lead is itself an estimate: a reference, not truth")


# ---- strips ---------------------------------------------------------------------------------------------------

def series(label, t, v, t0=None, t1=None, max_points=2000):
  """-> {label, t, v}: cut to [t0, t1], at most about max_points, extremes kept, None where there is nothing known."""
  t = np.asarray(t, np.float64)
  v = np.asarray(v, np.float64)
  lo = 0 if t0 is None else int(np.searchsorted(t, t0))
  hi = len(t) if t1 is None else int(np.searchsorted(t, t1, side="right"))
  t, v = t[lo:hi], v[lo:hi]
  if len(t) > max_points > 0:
    width = (t[-1] - t[0]) / max(max_points // 2, 1) or 1.0
    bins = ((t - t[0]) / width).astype(np.int64)
    edges = np.flatnonzero(np.r_[True, np.diff(bins) != 0, True])
    keep = []
    for a, b in zip(edges[:-1], edges[1:]):
      part = v[a:b]
      if np.isnan(part).all():
        keep.append(a)
      else:
        keep += sorted({a + int(np.nanargmin(part)), a + int(np.nanargmax(part))})
    gap = max(GAP_S, 1.5 * width)
    t, v = t[keep], v[keep]
  else:
    gap = GAP_S
  out_t, out_v = [], []
  for i in range(len(t)):
    if i and t[i] - t[i - 1] > gap:
      out_t.append(round(float(t[i - 1]) + 1e-3, 3))
      out_v.append(None)
    out_t.append(round(float(t[i]), 3))
    out_v.append(None if math.isnan(v[i]) else round(float(v[i]), 4))
  return dict(label=label, t=out_t, v=out_v)


def yaw_about_up(gyro, acc_t, acc):
  """turn rate (left positive) = gyro projected on "up" = the low-passed accelerometer (+g up at rest); any sensor orientation."""
  if not len(gyro) or not len(acc):
    return np.zeros(0)
  k = np.exp(-np.linspace(-2, 2, 101) ** 2)
  k = k[: min(len(k), len(acc))]
  smooth = np.stack([np.convolve(acc[:, i], k, "same") / np.convolve(np.ones(len(acc)), k, "same") for i in range(3)], 1)
  up = np.stack([np.interp(gyro[:, 0], acc_t, smooth[:, i]) for i in range(3)], 1)
  up /= np.maximum(np.linalg.norm(up, axis=1, keepdims=True), 1e-9)
  return np.sum(gyro[:, 1:4] * up, axis=1)


def strip(name, recording, cache=None, steps=None, stats=None, t0=None, t1=None, max_points=2000):
  """-> {name, title, unit, note, series: [{label, t, v}]}."""
  if name not in STRIPS:
    raise ValueError(f"unknown strip {name!r}")
  info = STRIPS[name]
  out = dict(name=name, title=info["title"], unit=info["unit"], note="", series=[])
  if info["needs_run"] and steps is None:
    out["note"] = "no tracker output"
    return out
  d = data(recording, cache)
  z = d["t0"]

  def add(label, t, v):
    s = series(label, np.asarray(t) - z, v, t0, t1, max_points)
    if s["t"]:
      out["series"].append(s)

  if name == "speed":
    add("speed", d["car"][:, 0], d["car"][:, 1])
  elif name == "zone":
    side = runs.load_profile(recording, cache)["side"]
    out["title"] = f"{side} zone"
    t = [s["t"] for s in steps]
    zone = [s["zone"].get(side, ("unknown", math.nan)) for s in steps]
    add("probability occupied", t, [math.nan if st == "unknown" else p for st, p in zone])
    add("occupied", t, [math.nan if st == "unknown" else float(st == "occupied") for st, _ in zone])
  elif name == "lead_diff":
    rows = compare(steps, d["model"], "model", runs.load_profile(recording, cache), z)
    t = np.array([r["t"] for r in rows]) + z
    for label, key in (("along", "along"), ("sideways", "side")):
      add(label, t, [math.nan if r[key] is None else r[key] for r in rows])
    add("lead, no tracked car near", t, [0.0 if r["track"] is None else math.nan for r in rows])
    s = summary(rows)
    out["note"] = "no lead" if not rows else f"matched {s['matched']} of {s['lead_steps']} steps with a lead"
    if stats and stats["settings"]["comma_lanes"]:
      out["note"] += "; comma lanes were an input to this tracker run"
  elif name == "turn_rate":
    imu = d["imu"]
    add("pod gyro", imu[:, 0], yaw_about_up(imu[:, :4], imu[:, 0], imu[:, 4:7]))
    if len(d["gyro"]) and len(d["acc"]):
      add("comma gyro", d["gyro"][:, 0], yaw_about_up(d["gyro"], d["acc"][:, 0], d["acc"][:, 1:4]))
  elif name == "pod_imu":
    for i, label in enumerate(("accel x", "accel y", "accel z")):
      add(label, d["imu"][:, 0], d["imu"][:, 4 + i])
  elif name in ("delay", "exposure", "gain"):
    table, col = {"delay": ("delay", 2), "exposure": ("frames", 2), "gain": ("frames", 3)}[name]
    a = d[table]
    for cam in sorted(set(a[:, 1].astype(int))) if len(a) else ():
      m = a[:, 1] == cam
      add(f"recorded camera {cam}", a[m, 0], a[m, col])
  else:
    a = d["link"]
    add(info["title"], a[:, 0], a[:, 1 if name == "clock_bound" else 2])
  if not out["series"] and not out["note"]:
    out["note"] = "not in this recording"
  return out


if __name__ == "__main__":
  sys.exit("a module: use cli.py")
