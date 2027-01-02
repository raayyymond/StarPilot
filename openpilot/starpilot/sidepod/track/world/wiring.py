"""podtrackd <-> the new tracker: the switch SidepodTracker = old (default) / shadow / new (env PODTRACKD_TRACKER, development only).

The new tracker is the C++ one (track/native/world.py).  When its library is missing, is for another processor or does not match the binding, `shadow`
and `new` publish the OLD output and log that once; the Python reference is never used instead (too slow for the road).  Tests ask for it with
pipe="python".  In `shadow` every cycle is recorded in the pod log folder (ShadowRecorder).

old     nothing here runs.
shadow  the old tracker acts and publishes; the new one gets the same cycle inputs in its OWN process (shadow_proc.py; a crash there ends the shadow,
        not podtrackd; at most 2 cycles wait, the oldest are dropped; a cycle that takes longer than `budget_s` stops after the picture in hand) and is only logged.
Without a body outline (body_outlines.json in the calibration folder) the new tracker does not run: one log line a minute says so and the shadow
record carries it as "status".

new     the old core still runs (it owns the lane and edge state and the near-edge signal, which pass through unchanged); tracks and side zones
        of its output are replaced by the new tracker's.
        A side the new tracker does not answer for (no library, no usable camera, no body outline, nothing accepted yet) is published as
        `unknown`: never the old tracker's zone or tracks beside it, and above all never its `free` (SR-03).  An exception makes both sides
        unknown (podtrackd).

Only the cycle path: the per-frame path stays on the old tracker."""
from collections import deque
import copy
from dataclasses import replace
import gzip
import json
import math
import os
import re
import shutil
import threading
import time

import numpy as np

from ..types import SideZoneOut, TrackOut
from ...calibration import AdapterStats
from ...ownmask import VIEW_NAMES
from .adapter import PodFrontEnd
from .config import WorldConfig
from .tracker import Picture, WorldTracker

MODES = ("old", "shadow", "new")
TRACKER_ENV = "PODTRACKD_TRACKER"
SIDES = ("left", "right")
EGO_KEEP_S = 10.0           # ego history kept for the picture times
SHADOW_BUDGET_S = 0.050     # C: processing time one shadow cycle may take (half a cycle)
SHADOW_QUEUE = 2            # C: cycles waiting for the shadow thread
LOG_EVERY_S = 1.0           # C: at most one comparison line per this long
NOT_RUNNING_LOG_S = 60.0    # C: at most one "not running" line per this long
NO_OUTLINE = "no outline: not running"
RECORD_FILE_BYTES = 20 * 10**6     # C: shadow record: a new file beyond this ...
RECORD_TOTAL_BYTES = 200 * 10**6   # C: ... and the oldest are deleted beyond this
RECORD_FLUSH_S = 1.0               # C: a gzip member at least this often (a crash loses at most this much)
RECORD_MIN_FREE = 2**30            # C: nothing is written below this much free disk


class EgoPath:
  """dead reckoning of the daemon's ego samples (speed, turn rate): the road-fixed frame of the tracker."""

  def __init__(self):
    self.s = deque()        # (t, v, w, x, y, psi)

  def add(self, samples):
    for e in sorted(samples, key=lambda e: e.t):
      v, w = float(e.speed), float(e.yaw_rate)
      if not self.s:
        self.s.append((float(e.t), v, w, 0.0, 0.0, 0.0))
        continue
      t0, v0, w0, x, y, psi = self.s[-1]
      dt = float(e.t) - t0
      if dt <= 0:
        continue
      if dt > 0.5:        # a gap of the ego input: we do not know how far we went
        dt = 0.0
      dp = (w0 + w) / 2 * dt
      pm, ds = psi + dp / 2, (v0 + v) / 2 * dt
      self.s.append((float(e.t), v, w, x + ds * math.cos(pm), y + ds * math.sin(pm), psi + dp))
    while len(self.s) > 2 and self.s[-1][0] - self.s[1][0] > EGO_KEEP_S:
      self.s.popleft()

  def at(self, t):
    """-> (pose (x, y, psi), speed, turn rate) at time t (held at the ends)."""
    a = np.array(self.s)
    v = [float(np.interp(t, a[:, 0], a[:, i])) for i in range(1, 6)]
    return (v[2], v[3], v[4]), v[0], v[1]


class WorldPipe:
  """one WorldTracker for both pods, fed with plain data of one cycle at a time."""

  def __init__(self, cfg=None, budget_s=None, clock=time.perf_counter, rules=None):
    self.cfg, self.budget_s, self.clock, self.rules = cfg or WorldConfig(), budget_s, clock, rules
    self.reset()

  def reset(self):
    self.trk, self.ego, self.front, self.zone = None, EgoPath(), {}, None
    self.overruns = 0
    self.why = None          # why (a part of) the tracker did not run in the last cycle, for the log and the shadow record

  def _front_end(self, side, specs, zone, outlines):
    """specs: camera number -> CamSpec of this side.  Rebuilt when a calibration or the car changes."""
    key = (tuple(sorted((c, s.key) for c, s in specs.items())), zone, id(outlines))
    have = self.front.get(side)
    if have is not None and have[0] == key:
      return have[1], have[2]
    why = None
    models, numbers = [None, None], {}
    for cam, spec in specs.items():
      view = 0 if spec.forward else 1
      m = copy.copy(spec.model)            # the lens of the file with the mounting in force
      T = np.array(spec.calib.T_cam_to_vehicle, float)
      m.position = tuple(float(v) for v in T[:, 3])
      m.rotation = lambda R=T[:, :3].copy(): R
      m.stats = AdapterStats()
      models[view], numbers[cam] = m, view
    try:
      fe = self._build_front(side, tuple(models), zone, outlines)
    except ValueError as e:                # no body outline for this side: the new tracker does not run on it
      fe = None
      why = NO_OUTLINE if str(e).startswith("no body outline") else f"outline refused ({e}): not running"
    if have is not None and self.trk is not None:
      self._reseat(side, fe)
    self.front[side] = (key, fe, numbers, why)
    return fe, numbers

  # ---- the three places where the native pipe (track/native/world.py) differs
  def _build_front(self, side, models, zone, outlines):
    return PodFrontEnd(models, zone, outlines, side, world_cfg=self.cfg, rules=self.rules)

  def _reseat(self, side, fe):
    for view in VIEW_NAMES:
      self.trk.set_camera((side, view), "reseat")

  def _new_tracker(self, zone, sides):
    return WorldTracker(zone, self.cfg, sides, rules=self.rules)

  def cycle(self, frames, specs, zone, outlines, ego, edges, t_ref):
    """frames: [(side, cam, t, [(cls, score, kx, ky, vis)], [(xs, ys)] or None)]; specs: (side, cam) -> usable CamSpec; edges: side ->
    (xs, ys, known, var) of the old tracker's edge slot.  -> (views, answers, sides that ran) or None when nothing can run."""
    self.ego.add(ego)
    self.why = None
    if not self.ego.s or zone is None:
      return None
    if outlines is None:
      self.why = NO_OUTLINE if specs else None
      return None
    fronts, missing = {}, {}
    for side in SIDES:
      s = {cam: sp for (sd, cam), sp in specs.items() if sd == side}
      if s:
        fe, numbers = self._front_end(side, s, zone, outlines)
        if fe is not None:
          fronts[side] = (fe, numbers)
        else:
          missing.setdefault(self.front[side][3], []).append(side)
    if missing:
      self.why = "; ".join(f"{why} ({', '.join(sides)})" for why, sides in missing.items())
    if not fronts:
      return None
    if self.trk is None or self.trk.sides != tuple(fronts):
      self.trk, self.zone = self._new_tracker(zone, tuple(fronts)), zone
    elif zone != self.zone:
      self.trk.set_zone(zone)
      self.zone = zone
    t0 = self.clock()
    for side, cam, t, dets, lines in sorted(frames, key=lambda f: f[2]):
      if side not in fronts or cam not in fronts[side][1]:
        continue
      fe, numbers = fronts[side]
      view = numbers[cam]
      pose, speed, yaw = self.ego.at(t)
      boxes = fe.boxes(view, t, dets, speed, yaw)
      e = {side: edges[side]} if side in edges else {}
      self.trk.frame(Picture(t, fe.cam_id(view), fe.origin(view), pose, speed, boxes, fe.views[view], fe.rays(view, lines or []), fe.placer,
                             e, {side: getattr(fe, "withheld", (0, 0))[view]}))
      if self.budget_s is not None and self.clock() - t0 > self.budget_s:
        self.overruns += 1
        break
    if self.trk.t is None:
      return None
    views = self.trk.publish(t_ref, self.ego.at(t_ref)[0])
    return views, self.trk.published, tuple(fronts)


def track_out(v, numbers, age):
  """TrackView -> the TrackOut the publisher reads.  numbers: (side, view) -> camera name."""
  c, s = math.cos(v.heading), math.sin(v.heading)
  vel = np.array([v.speed * c, v.speed * s])
  cov = 0.5 * (v.cov + v.cov.T)
  pc = np.zeros((4, 4))
  pc[:2, :2] = cov[:2, :2]
  pc[2:, 2:] = 0.5 * (v.vcov + v.vcov.T)
  corners = [(v.x + c * a * v.length - s * b * v.width, v.y + s * a * v.length + c * b * v.width) for a, b in ((.5, .5), (.5, -.5), (-.5, -.5), (-.5, .5))]
  near = (0.0, 0.0)
  if not (abs(c * v.x + s * v.y) <= v.length / 2 and abs(-s * v.x + c * v.y) <= v.width / 2):
    best = math.inf
    for (ax, ay), (bx, by) in zip(corners, corners[1:] + corners[:1], strict=True):
      u = min(1.0, max(0.0, -(ax * (bx - ax) + ay * (by - ay)) / max((bx - ax) ** 2 + (by - ay) ** 2, 1e-12)))
      p = (ax + u * (bx - ax), ay + u * (by - ay))
      if math.hypot(*p) < best:
        best, near = math.hypot(*p), p
  return TrackOut(v.id, v.cls, {v.cls: 1.0}, v.state, v.p_exist, v.x, v.y, v.heading, v.length, v.width, v.speed, cov,
                  np.array([v.x, v.y, *vel]), pc, near, True, False, True, False, tuple(numbers[c] for c in v.seen_by if c in numbers),
                  age, age + 1, 0, age + 1, None)


class ShadowRecorder:
  """shadow mode's record for comparing the two trackers after a drive: `<pod log root>/log/shadow_<k>.jsonl.gz`, one JSON line per cycle.  The pod log
  folder is outside the stock log root, so none of it is uploaded; tools/drive_copy.py copies it with the rest of `log/`.  Never raises: after a write
  error it says so once and stays off.

  line: {"t": reference time (boot clock, s; as podTracks.validTimeNs), "old": {"zones": {side: [state, ids, reason]}, "tracks": [[id, cls, x, y,
  heading, length, width, speed]]}, "new": null (the new tracker could not run) or {"zones": {side: [state, cause, narrow, ids, share,
  probability]}, "tracks": [[id, cls, x, y, heading, length, width, speed, p_exist, confirmed, cameras seeing it]]}, "over": budget overruns,
  "drop": cycles the shadow missed, "err": errors so far, and only when (a side of) the new tracker did not run "status": the reason, e.g.
  "no outline: not running (right)"}; a failed cycle: {"t", "fail": text}."""
  NAME = re.compile(r"shadow_(\d+)\.jsonl\.gz")

  def __init__(self, folder=None, log=None):
    self.folder, self.log = folder, log or (lambda text: None)
    self.path, self.buf, self.flushed, self.dead = None, [], None, False

  def _files(self):
    found = [(int(m.group(1)), n) for n in os.listdir(self.folder) if (m := self.NAME.fullmatch(n))]
    return [(k, os.path.join(self.folder, n)) for k, n in sorted(found)]

  def cycle(self, old, got, t_ref, **extra):
    """the line of one cycle.  Like everything here it never raises: a record that cannot be made is not an error of the shadow tracker."""
    if self.dead:
      return
    try:
      self.add(dict(record_of(old, got, t_ref), **extra))
    except Exception as e:
      self._give_up(e)

  def add(self, record):
    if self.dead:
      return
    try:
      self.buf.append(json.dumps(record, separators=(",", ":")))
      now = time.monotonic()
      if self.flushed is None:
        self.flushed = now
      if now - self.flushed >= RECORD_FLUSH_S:
        self.flush()
    except Exception as e:
      self._give_up(e)

  def flush(self):
    if self.dead or not self.buf:
      return
    try:
      if self.folder is None:
        from openpilot.starpilot.sidepod.podlog.paths import pod_log_root
        self.folder = os.path.join(pod_log_root(), "log")
      os.makedirs(self.folder, exist_ok=True)
      self.flushed = time.monotonic()
      data, self.buf = gzip.compress(("\n".join(self.buf) + "\n").encode(), 6), []
      if shutil.disk_usage(self.folder).free < RECORD_MIN_FREE:
        return
      if self.path is None or os.path.getsize(self.path) + len(data) > RECORD_FILE_BYTES:
        files = self._files()      # a new file per start as well: a damaged tail is never appended to
        self.path = os.path.join(self.folder, f"shadow_{files[-1][0] + 1 if files else 0}.jsonl.gz")
        total = sum(os.path.getsize(f) for _, f in files)
        for _, f in files:
          if total + RECORD_FILE_BYTES <= RECORD_TOTAL_BYTES:
            break
          total -= os.path.getsize(f)
          os.remove(f)
      with open(self.path, "ab") as f:
        f.write(data)
    except Exception as e:
      self._give_up(e)

  def _give_up(self, e):
    self.dead, self.buf = True, []
    self.log(f"podtrackd shadow record stopped: {type(e).__name__}: {e}")


def record_of(old, got, t_ref):
  """-> the record line of one shadow cycle (ShadowRecorder)."""
  def r(v):
    return round(float(v), 3)

  def box(k):
    return [int(k.id), int(k.cls), r(k.x), r(k.y), r(k.heading), r(k.length), r(k.width), r(k.speed)]

  new = None
  if got is not None:
    views, answers, _ = got
    new = dict(zones={s: [a.state, a.cause, int(a.narrow), [int(i) for i in a.ids], r(a.share), r(a.probability), a.block] for s, a in answers.items()},
               tracks=[[*box(v), r(v.p_exist), int(v.state == "confirmed"), len(v.seen_by)] for v in views])
  return dict(t=round(float(t_ref), 4), new=new,
              old=dict(zones={s: [z.state, [int(i) for i in z.occupying_ids], z.unknown_reason] for s, z in old.zones.items()},
                       tracks=[box(k) for k in old.tracks]))


class Wiring:
  def __init__(self, mode, cfg=None, log=None, threaded=True, pipe=None, record_dir=None, rules=None):
    """pipe: None = the C++ tracker (the product), "python" = the reference (tests), or a pipe object.  rules: ZoneRules; None = the default, the strict
    set; a set the C++ does not have makes it unusable (`new`: both sides unknown)."""
    if mode not in ("shadow", "new"):
      raise ValueError(mode)
    self.mode, self.log = mode, log or (lambda text: None)
    self.pipe = self._make_pipe(pipe, cfg, SHADOW_BUDGET_S if mode == "shadow" else None, rules)      # None: the new tracker cannot be used
    self.record = ShadowRecorder(record_dir, self.log) if mode == "shadow" else None
    self.born = {}              # track id -> first time published
    self.last = None            # shadow: the newest comparison (tests, tools)
    self.errors, self.dropped, self._logged, self._reset = 0, 0, -math.inf, False
    self._why_logged = -math.inf
    self.queue, self.wake, self.stop = deque(maxlen=SHADOW_QUEUE), threading.Event(), False
    self.idle = threading.Event()
    self.idle.set()
    self.thread = None
    if mode == "shadow" and threaded and self.pipe is not None:
      self.thread = threading.Thread(target=self._run, daemon=True)
      self.thread.start()

  def _make_pipe(self, pipe, cfg, budget_s, rules=None):
    if pipe == "python":
      return WorldPipe(cfg, budget_s, rules=rules)
    if pipe is not None:
      return pipe
    try:
      from openpilot.starpilot.sidepod.track.native.world import NativeWorldPipe
      return NativeWorldPipe(cfg, budget_s, rules=rules)
    except Exception as e:
      self.log(f"podtrackd tracker '{self.mode}': the C++ tracker cannot be used, {self._instead()}: {type(e).__name__}: {e}")
      return None

  def _instead(self):
    return "its sides are published as unknown" if self.mode == "new" else "the old tracker's output is published"

  def reset(self):
    """the daemon dropped its core: start again (in shadow mode, before the next queued cycle)."""
    self.queue.clear()
    self._reset = True

  def close(self, timeout=None):
    self.stop = True
    self.wake.set()
    if self.thread is not None:
      self.thread.join(1.0 if timeout is None else timeout)
    if self.record is not None and (self.thread is None or not self.thread.is_alive()):
      self.record.flush()

  def _cycle(self, item):
    if self._reset:
      self._reset = False
      self.pipe.reset()
      self.born = {}
    got = self.pipe.cycle(*item)
    why, t_ref = getattr(self.pipe, "why", None), item[-1]
    if why and t_ref - self._why_logged >= NOT_RUNNING_LOG_S:
      self._why_logged = t_ref
      self.log(f"podtrackd tracker '{self.mode}': {why}" + (f"; {self._instead()}" if self.mode == "new" else ""))
    return got

  def _convert(self, got, old, names, t_ref):
    views, answers, _ = got
    tracks = [track_out(v, names, max(0, int((t_ref - self.born.setdefault(v.id, t_ref)) / 0.1))) for v in views]
    self.born = {v.id: self.born[v.id] for v in views}
    zones = {s: self._no_answer(s, o) for s, o in old.zones.items()}      # a side without an answer of the new tracker stays unknown
    for side, a in answers.items():
      o = old.zones.get(side)
      zones[side] = SideZoneOut(side, a.state, a.probability, a.state == "occupied", a.ids, a.cause if a.state == "unknown" else None,
                                "rect" if o is None else o.lane_mode, False if o is None else o.lane_occupied,
                                guarded=a.state == "unknown" and a.block == "mismatch")
    return replace(old, tracks=tracks, zones=zones)

  @staticmethod
  def _no_answer(side, o):
    return SideZoneOut(side, "unknown", 0.0, False, (), "noEvidence", o.lane_mode, o.lane_occupied)

  def apply(self, old, frames, specs, zone, outlines, ego, t_end):
    """old: the old core's TrackerOutput of this cycle.  -> what is to be published.  'shadow' returns `old` itself, at once."""
    if self.pipe is None:
      return self._convert(([], {}, ()), old, {}, t_end) if self.mode == "new" else old
    edges = {"left" if b.key == "EL" else "right": (np.array(b.x), np.array(b.y), np.array(b.known), np.array(b.var))
             for b in old.edges if b.key in ("EL", "ER")}
    t_ref = old.t_ref if old.t_ref is not None else t_end
    item = (frames, specs, zone, outlines, list(ego), edges, t_ref)
    names = {(side, VIEW_NAMES[0 if sp.forward else 1]): sp.name for (side, _), sp in specs.items()}
    if self.mode == "new":
      got = self._cycle(item)
      return self._convert(([], {}, ()) if got is None else got, old, names, t_ref)
    if len(self.queue) == self.queue.maxlen:
      self.dropped += 1          # the shadow is behind: its oldest cycle goes
    self.queue.append((item, old))
    self.idle.clear()
    self.wake.set()
    if self.thread is None:
      self.drain()
    return old

  def drain(self):
    while self.queue:
      t_ref = None
      try:
        item, old = self.queue.popleft()
        t_ref = item[-1]
        got = self._cycle(item)
        if got is not None:
          self._compare(got, old, t_ref)
        if self.record is not None:
          why = getattr(self.pipe, "why", None)
          self.record.cycle(old, got, t_ref, over=self.pipe.overruns, drop=self.dropped, err=self.errors, **({"status": why} if why else {}))
      except Exception as e:       # the shadow never touches the product
        self.errors += 1
        self._reset = True
        if self.errors <= 3:
          self.log(f"podtrackd shadow tracker failed: {type(e).__name__}: {e}")
        if self.record is not None and t_ref is not None:
          self.record.add(dict(t=round(float(t_ref), 4), fail=f"{type(e).__name__}: {e}"[:200]))
    self.idle.set()

  def _run(self):
    while not self.stop:
      self.wake.wait(0.5)
      self.wake.clear()
      self.drain()

  def _compare(self, got, old, t_ref):
    views, answers, sides = got
    self.last = dict(t=t_ref, n_old=len(old.tracks), n_new=len(views),
                     zones={s: (old.zones[s].state if s in old.zones else None, a.state, a.cause) for s, a in answers.items()},
                     views=views, answers=answers)
    if t_ref - self._logged >= LOG_EVERY_S:
      self._logged = t_ref
      z = " ".join(f"{s}:old={o},new={n}/{c}" for s, (o, n, c) in self.last["zones"].items())
      self.log(f"podtrackd shadow: t={t_ref:.2f} tracks old={len(old.tracks)} new={len(views)} {z} overruns={self.pipe.overruns} "
               f"dropped={self.dropped}")


def make_wiring(mode, cfg=None, log=None, threaded=True, pipe=None, record_dir=None, isolate=None):
  """what podtrackd uses.  isolate (None = yes for the product's shadow mode): the shadow runs in a child process (shadow_proc.py), so that a
  crash of the C++ tracker cannot end podtrackd and with it today's output.  In-process shadow is for tests and replay tools."""
  if isolate is None:
    isolate = mode == "shadow" and pipe is None and threaded
  if isolate:
    if mode != "shadow" or pipe is not None:
      raise ValueError("only the shadow tracker can run in its own process")
    from .shadow_proc import IsolatedShadow
    return IsolatedShadow(cfg, log, record_dir)
  return Wiring(mode, cfg, log, threaded, pipe, record_dir)
