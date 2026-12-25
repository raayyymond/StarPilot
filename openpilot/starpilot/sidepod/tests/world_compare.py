"""Whole-run comparison of two world trackers, and the runner for streams (synthetic ones, or recordings kept OUTSIDE the repository).

A stream: (header, cycles), the form described in tests/world_scenes.py; on disk a .jsonl / .jsonl.gz file, the header on the first line and one
cycle per line.  `run(stream, pipe)` feeds it to anything with wiring.WorldPipe's cycle() / reset() and gives one record per step;
`compare(reference, candidate, mode)` compares two such runs step by step:
  "recording"  zone answers, causes and narrow flags EQUAL, as many tracks, every track within 5 cm of one of the other (matched by place, not by
               number); other track numbers / classes are only noted
  "exact"      synthetic scenes: ids and every other discrete field equal, numbers within 1e-6

Runner:  python -m openpilot.starpilot.sidepod.tests.world_compare STREAM [--candidate native|python|module:factory] [--mode recording|exact]
prints the first difference (step, stage, field, both values) and a summary; exit status 1 when there is one."""
import argparse
import copy
import dataclasses
import gzip
import importlib
import json
import math
from pathlib import Path
import sys
import time
from types import SimpleNamespace

import numpy as np

from openpilot.starpilot.sidepod import calibration, ownmask
from openpilot.starpilot.sidepod.track.world import wiring
from openpilot.starpilot.sidepod.track.world.rules import ZoneRules
from openpilot.starpilot.sidepod.track.zone import ZoneConfig

NATIVE = "openpilot.starpilot.sidepod.track.native.world:NativeWorldPipe"     # package 7
POS_TOL = 0.05
MOVE_DEG = 0.7                     # a "recalibrate" event: the pod has moved by this much pitch
TRACK_FIELDS = ("id", "cls", "x", "y", "heading", "length", "width", "speed", "p_exist", "state", "seen_by", "cov")
ZONE_FIELDS = ("state", "cause", "narrow", "ids", "share", "probability")


# ---------------------------------------------------------------- streams on disk
def _open(path, mode):
  return gzip.open(path, mode + "t") if str(path).endswith(".gz") else open(path, mode)


def save_stream(path, stream):
  with _open(path, "w") as f:
    for item in (stream[0], *stream[1]) if isinstance(stream[1], list) else _chain(stream):
      f.write(json.dumps(item, separators=(",", ":")) + "\n")


def _chain(stream):
  yield stream[0]
  yield from stream[1]


def load_stream(path):
  """-> (header, lazy cycles)."""
  f = _open(path, "r")
  head = json.loads(f.readline())
  if head.get("version") != 1:
    raise ValueError("not a version 1 stream")

  def cycles():
    with f:
      for line in f:
        yield json.loads(line)
  return head, cycles()


# ---------------------------------------------------------------- feeding one tracker
def _spec(side, cam, model, generation):
  T = np.c_[model.rotation(), np.array(model.position, float)]
  return SimpleNamespace(name=f"{side[0]}{cam}", key=(side, cam, generation), forward=cam == 0, model=model, calib=SimpleNamespace(T_cam_to_vehicle=T),
                         usable=True)


def run(stream, pipe):
  """-> one record per cycle: {"t", "tracks": [{...}], "zones": {side: {...}}} (both empty while the tracker cannot run)."""
  head, cycles = stream
  zone = ZoneConfig(**head["zone"])
  outlines = ownmask.parse_outlines(copy.deepcopy(head["outlines"]))
  models = {(side, c): m for side, doc in head["calibration"].items() for c, m in calibration.parse(doc).cameras.items()}
  specs = {k: _spec(*k, m, 0) for k, m in models.items()}
  dropped, generation = {}, 0
  for c in cycles:
    for ev in c.get("events", ()):
      name = ev[0]
      if name == "drop":
        dropped[(ev[1], ev[2])] = specs.pop((ev[1], ev[2]))
      elif name == "restore":
        specs[(ev[1], ev[2])] = dropped.pop((ev[1], ev[2]))
      elif name == "recalibrate":
        key, generation = (ev[1], ev[2]), generation + 1
        models[key] = dataclasses.replace(models[key], pitch_down_deg=models[key].pitch_down_deg + MOVE_DEG)
        specs[key] = _spec(*key, models[key], generation)
      elif name == "zone":
        zone = ZoneConfig(**ev[1])
      elif name == "reset":
        pipe.reset()
      else:
        raise ValueError(f"unknown event {name}")
    frames = [(side, cam, t, [tuple(d) for d in dets], [tuple(q) for q in lines]) for side, cam, t, dets, lines in c["frames"]]
    ego = [SimpleNamespace(t=t, speed=v, yaw_rate=w) for t, v, w in c["ego"]]
    edges = {side: (np.array(x, float), np.array(y, float), np.array(k, bool), None if v is None else np.array(v, float))
             for side, (x, y, k, v) in c.get("edges", {}).items()}
    got = pipe.cycle(frames, specs, zone, outlines, ego, edges, c["t_ref"])
    yield record(c["t_ref"], got)


def record(t, got):
  """the plain form of one cycle() result."""
  if got is None:
    return dict(t=t, tracks=[], zones={})
  views, answers = got[0], got[1]
  tracks = []
  for v in views:
    d = {n: getattr(v, n) for n in TRACK_FIELDS}
    d["cov"] = np.asarray(d["cov"], float).ravel().tolist()
    d["seen_by"] = sorted(map(list, d["seen_by"]), key=repr) if isinstance(d["seen_by"], (tuple, list, set)) else d["seen_by"]
    tracks.append({k: (x.item() if isinstance(x, np.generic) else x) for k, x in d.items()})
  zones = {s: {n: (list(getattr(a, n)) if n == "ids" else getattr(a, n)) for n in ZONE_FIELDS} for s, a in answers.items()}
  return dict(t=t, tracks=tracks, zones=zones)


# ---------------------------------------------------------------- comparing
def match_by_place(a, b, tol):
  """-> {index in a: index in b}, a largest set of pairs nearer than tol (nearest tried first)."""
  near = {i: sorted((j for j, q in enumerate(b) if math.hypot(p["x"] - q["x"], p["y"] - q["y"]) <= tol),
                    key=lambda j, p=p: math.hypot(p["x"] - b[j]["x"], p["y"] - b[j]["y"])) for i, p in enumerate(a)}
  owner = {}

  def place(i, tried):
    for j in near[i]:
      if j not in tried:
        tried.add(j)
        if j not in owner or place(owner[j], tried):
          owner[j] = i
          return True
    return False

  for i in sorted(near, key=lambda i: len(near[i])):
    place(i, set())
  return {i: j for j, i in owner.items()}


def _close(a, b, tol):
  if isinstance(a, float) or isinstance(b, float):
    a, b = float(a), float(b)
    return a == b or (math.isnan(a) and math.isnan(b)) or abs(a - b) <= tol * (1 + abs(a))
  if isinstance(a, (list, tuple)):
    return len(a) == len(b) and all(_close(x, y, tol) for x, y in zip(a, b, strict=True))
  return a == b


def step_differences(a, b, mode="recording", pos_tol=POS_TOL):
  """a: reference record, b: candidate record -> ([(stage, field, reference, candidate)], [notes], largest matched position difference)."""
  bad, notes, worst = [], [], 0.0
  if set(a["zones"]) != set(b["zones"]):
    bad.append(("zone", "sides answered", sorted(a["zones"]), sorted(b["zones"])))
  same = ("state", "cause", "narrow") if mode == "recording" else ZONE_FIELDS
  for side in sorted(set(a["zones"]) & set(b["zones"])):
    for n in same:
      x, y = a["zones"][side][n], b["zones"][side][n]
      if not _close(x, y, 1e-6):
        bad.append(("zone", f"{side}.{n}", x, y))
  ta, tb = a["tracks"], b["tracks"]
  if len(ta) != len(tb):
    bad.append(("tracks", "number of tracks", [t["id"] for t in ta], [t["id"] for t in tb]))
  if mode == "recording":
    pairs = match_by_place(ta, tb, pos_tol)
    for i, p in enumerate(ta):
      if i in pairs:
        q = tb[pairs[i]]
        worst = max(worst, math.hypot(p["x"] - q["x"], p["y"] - q["y"]))
        if p["cls"] != q["cls"]:
          notes.append(f"class of the track at ({p['x']:.2f}, {p['y']:.2f}): {p['cls']} / {q['cls']}")
      else:
        near = min(tb, key=lambda q, p=p: math.hypot(p["x"] - q["x"], p["y"] - q["y"]), default=None)
        bad.append(("tracks", f"position of track {p['id']} (no track within {pos_tol} m; nearest of the other shown)",
                    (round(p["x"], 4), round(p["y"], 4)), None if near is None else (round(near["x"], 4), round(near["y"], 4))))
    number = {ta[i]["id"]: tb[j]["id"] for i, j in pairs.items()}
    for side in sorted(set(a["zones"]) & set(b["zones"])):
      x = sorted(number.get(i, -i) for i in a["zones"][side]["ids"])
      y = sorted(b["zones"][side]["ids"])
      if x != y:
        notes.append(f"{side}: the zone names other tracks (matched by place): {x} / {y}")
  else:
    for p, q in zip(ta, tb, strict=False):
      if p["id"] != q["id"]:
        bad.append(("tracks", "track numbers", [t["id"] for t in ta], [t["id"] for t in tb]))
        break
      worst = max(worst, math.hypot(p["x"] - q["x"], p["y"] - q["y"]))
      for n in TRACK_FIELDS:
        if not _close(p[n], q[n], 1e-6):
          bad.append(("tracks", f"track {p['id']}.{n}", p[n], q[n]))
  return bad, notes, worst


@dataclasses.dataclass
class Report:
  steps: int = 0
  bad_steps: int = 0
  first: tuple = None             # (step number, t, stage, field, reference value, candidate value)
  notes: int = 0
  first_note: str = ""
  worst: float = 0.0              # largest position difference of matched tracks, m
  answered: int = 0               # steps with a zone answer
  states: set = dataclasses.field(default_factory=set)

  @property
  def ok(self):
    return self.first is None and self.steps > 0

  def __str__(self):
    out = [f"{self.steps} steps, {self.answered} with a zone answer, {self.bad_steps} steps differ, largest matched position difference "
           f"{self.worst * 100:.4f} cm, {self.notes} notes"]
    if self.first:
      step, t, stage, field, a, b = self.first
      out.append(f"first difference: step {step} (t={t}), stage {stage}, field {field}: reference {a!r}, candidate {b!r}")
    if self.first_note:
      out.append("first note: " + self.first_note)
    if not self.steps:
      out.append("NOTHING WAS COMPARED")
    return "\n".join(out)


def compare(reference, candidate, mode="recording", keep_going=True, pos_tol=POS_TOL):
  """two iterables of step records -> Report.  keep_going False: stop at the first difference."""
  if mode not in ("recording", "exact"):
    raise ValueError(mode)
  rep = Report()
  end = object()
  a_it, b_it = iter(reference), iter(candidate)
  while True:
    a, b = next(a_it, end), next(b_it, end)
    if a is end and b is end:
      return rep
    if a is end or b is end:
      if rep.first is None:
        rep.first = (rep.steps, None, "run", "length", "ended" if a is end else "goes on", "ended" if b is end else "goes on")
      rep.bad_steps += 1
      return rep
    bad, notes, worst = step_differences(a, b, mode, pos_tol)
    rep.worst = max(rep.worst, worst)
    rep.answered += bool(a["zones"])
    rep.states |= {z["state"] for z in a["zones"].values()}
    if notes:
      rep.notes += len(notes)
      rep.first_note = rep.first_note or f"step {rep.steps}: {notes[0]}"
    if bad:
      rep.bad_steps += 1
      if rep.first is None:
        rep.first = (rep.steps, a["t"], *bad[0])
    rep.steps += 1
    if bad and not keep_going:
      return rep


def make_pipe(name):
  if name == "python":
    return wiring.WorldPipe(rules=ZoneRules.as_ported())
  mod, _, attr = (NATIVE if name == "native" else name).partition(":")
  return getattr(importlib.import_module(mod), attr)()


def compare_stream(make_stream, reference, candidate, **kw):
  """make_stream() is called once for each tracker (a lazy stream can be read once)."""
  return compare(run(make_stream(), reference), run(make_stream(), candidate), **kw)


def main(argv=None):
  p = argparse.ArgumentParser(description="compare two world trackers over a stream file kept outside the repository")
  p.add_argument("stream")
  p.add_argument("--candidate", default="native")
  p.add_argument("--reference", default="python")
  p.add_argument("--mode", default="recording", choices=("recording", "exact"))
  p.add_argument("--first", action="store_true", help="stop at the first difference")
  a = p.parse_args(argv)
  path = Path(a.stream).resolve()
  repo = Path(__file__).resolve().parents[4]
  if path.is_relative_to(repo):
    p.error("the stream is inside the repository: recordings must be kept outside it")
  t = time.monotonic()
  rep = compare_stream(lambda: load_stream(path), make_pipe(a.reference), make_pipe(a.candidate), mode=a.mode, keep_going=not a.first)
  print(rep)
  print(f"zone states seen: {sorted(rep.states)}; {time.monotonic() - t:.0f} s")
  return 0 if rep.ok else 1


if __name__ == "__main__":
  sys.exit(main())
