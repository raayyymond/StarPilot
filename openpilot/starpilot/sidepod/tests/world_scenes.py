"""Seeded synthetic scenes for the parity tests of the native world tracker: a made-up car, road, cameras and body outline (round numbers, nothing
from any recording).  Owner: package 6.

A scene is a STREAM in the form the tracker is fed (wiring.WorldPipe.cycle), plain JSON data:
  header  {"version", "zone": {...}, "outlines": {...}, "calibration": {side: calibration document}}
  cycles  each 0.1 s: {"t_ref", "frames": [[side, cam, t, [[cls, score, kx5, ky5, vis5]], [[xs, ys]]]], "ego": [[t, speed, yaw rate]],
          "edges": {side: [xs, ys, known, var]}, "events": [[name, ...]]}        cam 0 forward, 1 rear; sensor pixels
The same seed gives the same stream.  `scene(name)` -> one of SCENES; `traffic(seed, seconds)` -> a long mixed one (lazy cycles);
`mirror` -> the right pod; `pictures(stream)` -> the Picture stream the reference's front end makes of it (for stage tests)."""
import copy
import dataclasses
import math

import numpy as np

from openpilot.starpilot.sidepod import calibration
from openpilot.starpilot.sidepod.track.zone import ZoneConfig

W, H = 1920, 1080
ZONE = dict(ego_front=3.5, ego_rear=-1.0, ego_half_width=0.9)
FLIP = (1, 0, 3, 2, 4)                       # FL <-> FR, RR <-> RL, centre
CORNERS = ((.5, .5), (.5, -.5), (-.5, -.5), (-.5, .5))
SIZE = {0: (4.6, 1.85), 1: (9.0, 2.5), 2: (1.9, 0.7), 3: (0.6, 0.6), 4: (1.8, 0.6)}
MOUNT = {0: (2.5, 1.0, 45.0), 1: (2.0, 1.0, 135.0)}      # cam -> x, y, yaw of the left pod
DT = 0.1
T0 = 100.0


def calibration_document(side="left"):
  sign = 1.0 if side == "left" else -1.0
  cams = [dict(cam=c, width=W, height=H, lens=dict(fx=560.0, fy=560.0, cx=960.0 if side == "left" else W - 1 - 960.0, cy=540.0, k=[0.0, 0.0, 0.0, 0.0]),
               extrinsics=dict(position=[x, sign * y, 1.0], yawDeg=sign * yaw, pitchDownDeg=30.0, rollDeg=0.0))
          for c, (x, y, yaw) in MOUNT.items()]
  return dict(version=1, serial="0000abcd", provenance="example", cameras=cams)


def _mirror_outline(o):
  o = copy.deepcopy(o)
  o["side"] = "right" if o["side"] == "left" else "left"
  o["polygons"] = [[[W - 1 - u, v] for u, v in p] for p in o["polygons"]]
  if "handle" in o:
    u0, v0, u1, v1 = o["handle"]["box"]
    o["handle"]["box"] = [W - 1 - u1, v0, W - 1 - u0, v1]
  return o


def outline_document(sides=("left",)):
  # our body as the two cameras see it (right of / left of the road line 0.9 m beside the car's middle) and a mirror that sticks out into the view
  left = [dict(side="left", view="front", width=W, height=H, polygons=[[[1150, 1080], [1400, 450], [1920, 450], [1920, 1080]],
                                                                       [[750, 700], [1000, 560], [1200, 640], [950, 800]]]),
          dict(side="left", view="rear", width=W, height=H, polygons=[[[0, 420], [500, 420], [640, 800], [720, 1080], [0, 1080]],
                                                                      [[720, 520], [960, 480], [1150, 620], [850, 680]]],
               handle=dict(box=[420, 220, 520, 300], maxWidth=150, growPx=40, growRadius=90))]
  return dict(version=1, outlines=[o if side == "left" else _mirror_outline(o) for side in sides for o in left])


def header(sides=("left",), zone=None):
  return dict(version=1, zone=dict(zone or ZONE), outlines=outline_document(sides), calibration={s: calibration_document(s) for s in sides})


# ---------------------------------------------------------------- our own motion and the road
class Ego:
  """segments: [(seconds, speed at the end, yaw rate)]; the speed changes evenly within a segment.  Sampled at 100 Hz."""

  def __init__(self, segments, v0=None):
    t, v, w = [0.0], [segments[0][1] if v0 is None else v0], [segments[0][2]]
    for seconds, v1, yaw in segments:
      n, start = max(1, int(round(seconds * 100))), v[-1]
      for i in range(1, n + 1):
        t.append(t[-1] + 0.01)
        v.append(start + (v1 - start) * min(1.0, 2.0 * i / n))
        w.append(yaw if v[-1] > 0.3 else 0.0)
    self.t, self.v, self.w = (np.array(a) for a in (t, v, w))
    dt = np.diff(self.t)
    ds = (self.v[1:] + self.v[:-1]) / 2 * dt
    self.psi = np.r_[0.0, np.cumsum((self.w[1:] + self.w[:-1]) / 2 * dt)]
    mid = (self.psi[1:] + self.psi[:-1]) / 2
    self.s = np.r_[0.0, np.cumsum(ds)]
    self.x = np.r_[0.0, np.cumsum(ds * np.cos(mid))]
    self.y = np.r_[0.0, np.cumsum(ds * np.sin(mid))]
    keep = np.r_[True, np.diff(self.s) > 1e-9]                  # the path by arc length (standing samples removed)
    self.ps, self.px, self.py, self.pp = self.s[keep], self.x[keep], self.y[keep], self.psi[keep]

  def at(self, t):
    return tuple(float(np.interp(t, self.t, a)) for a in (self.x, self.y, self.psi, self.s))

  def road(self, s, d):
    """point d metres left of our path at arc length s -> (x, y, heading)."""
    s0, s1 = self.ps[0], self.ps[-1]
    if s < s0 or s > s1:                                        # straight on beyond the ends
      i = 0 if s < s0 else -1
      h = float(self.pp[i])
      x, y = self.px[i] + (s - self.ps[i]) * math.cos(h), self.py[i] + (s - self.ps[i]) * math.sin(h)
    else:
      x, y, h = (float(np.interp(s, self.ps, a)) for a in (self.px, self.py, self.pp))
    return float(x - d * math.sin(h)), float(y + d * math.cos(h)), float(h)


def actor(kind, d, rel=0.0, v=0.0, cls=0, on=0.0, off=1e9, gaps=(), factor=1.0, weave=0.0):
  """kind: "with"    s = our s + rel + v (t - on)            (passing: v > 0; overtaken: v < 0; beside: v = 0)
           "world"   s = our s at `on` + rel + v t'         (parked / standing: v = 0; oncoming: v < 0, heading reversed)
  d: metres left of our path; gaps: ((from, to), ...) without detections; factor: range error of its boxes; weave: m of lateral swing."""
  return dict(kind=kind, d=d, rel=rel, v=v, cls=cls, on=on, off=off, gaps=tuple(gaps), factor=factor, weave=weave)


def _place(ego, a, t):
  s_us = ego.at(t)[3]
  s = (s_us if a["kind"] == "with" else ego.at(a["on"])[3]) + a["rel"] + a["v"] * (t - a["on"])
  x, y, h = ego.road(s, a["d"] + a["weave"] * math.sin(0.7 * t))
  return x, y, h + (math.pi if a["kind"] == "world" and a["v"] < 0 else 0.0)


# ---------------------------------------------------------------- the detector
class Camera:
  def __init__(self, model):
    self.R, self.p, self.lens = model.rotation(), np.array(model.position, float), model.lens

  def project(self, pts):
    """vehicle-frame road points (n, 2) -> (u, v, lens angle)."""
    d = np.c_[pts, np.zeros(len(pts))] - self.p
    c = d @ self.R
    r = np.hypot(c[:, 0], c[:, 1])
    th = np.arctan2(r, c[:, 2])
    k = self.lens.k
    t2 = th * th
    td = th * (1 + t2 * (k[0] + t2 * (k[1] + t2 * (k[2] + t2 * k[3]))))
    q = td / np.maximum(r, 1e-12)
    return self.lens.fx * q * c[:, 0] + self.lens.cx, self.lens.fy * q * c[:, 1] + self.lens.cy, th


def _inside(u, v, margin=0.0):
  return (u > margin) & (u < W - 1 - margin) & (v > margin) & (v < H - 1 - margin)


def _to_car(pts, pose):
  x, y, psi = pose
  c, s = math.cos(psi), math.sin(psi)
  d = np.asarray(pts, float) - (x, y)
  return np.c_[c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1]]


@dataclasses.dataclass
class Detector:
  px: float = 2.0            # pixel noise of a keypoint
  detect: float = 0.93       # chance that a car in view gives a box
  false_rate: float = 0.03   # false boxes per picture
  max_range: float = 45.0
  line_px: float = 1.0
  line_detect: float = 0.95


def _box(cam, ego_pose, car, a, det, rng):
  x, y, h = car
  L, Wd = SIZE[a["cls"]]
  c, s = math.cos(h), math.sin(h)
  pts = [(x + c * i * L - s * j * Wd, y + s * i * L + c * j * Wd) for i, j in CORNERS] + [(x, y)]
  local = _to_car(pts, ego_pose)
  local = cam.p[:2] + (local - cam.p[:2]) * a["factor"]
  dist = float(np.hypot(*(local[4] - cam.p[:2])))
  u, v, th = cam.project(local)
  seen = _inside(u, v, 4.0) & (th < 1.6)
  if dist > det.max_range or th[4] > 1.45 or not (seen[4] or seen[:4].sum() >= 2):
    return None
  n = rng.normal(0.0, det.px, (2, 5)) if det.px else np.zeros((2, 5))
  u, v = np.clip(u + n[0], 0, W - 1), np.clip(v + n[1], 0, H - 1)
  score = float(np.clip(0.85 - dist / 120 + (rng.normal(0, 0.08) if det.px else 0.0), 0.1, 0.97))
  return [a["cls"], round(score, 4), [round(float(q), 3) for q in u], [round(float(q), 3) for q in v], [1.0 if ok else 0.2 for ok in seen]]


def _false_box(rng):
  u, v, hw = rng.uniform(100, W - 100), rng.uniform(450, H - 60), rng.uniform(15, 90)
  kx, ky = [u + hw, u + hw, u - hw, u - hw, u], [v - hw / 6, v + hw / 6, v + hw / 6, v - hw / 6, v]
  return [int(rng.choice([0, 0, 0, 1, 3])), round(float(rng.uniform(0.12, 0.55)), 4), [round(float(min(max(q, 0), W - 1)), 3) for q in kx],
          [round(float(min(max(q, 0), H - 1)), 3) for q in ky], [1.0] * 5]


def _lines(cam, ego, pose, s_us, offsets, det, rng):
  out = []
  for d in offsets:
    if rng.random() > det.line_detect:
      continue
    local = _to_car([ego.road(s_us + q, d)[:2] for q in np.arange(-24.0, 24.5, 1.5)], pose)
    u, v, th = cam.project(local)
    ok = _inside(u, v, 2.0) & (th < 1.4)
    run = []
    for i in range(len(u) + 1):
      if i < len(u) and ok[i]:
        run.append(i)
      elif run:
        if len(run) >= 2:
          n = rng.normal(0.0, det.line_px, (2, len(run))) if det.line_px else np.zeros((2, len(run)))
          out.append([[round(float(q), 2) for q in u[run] + n[0]], [round(float(q), 2) for q in v[run] + n[1]]])
        run = []
  return out


def cycles(seed, ego, actors, seconds, sides=("left",), det=None, edges=(), lines=(-1.8, 1.8, 5.4), edge_offsets=None):
  """-> the cycles, one at a time.  edges: ((from, to, metres from our body side), ...): when the edge slot sees an edge."""
  det = det or Detector()
  # two generators: our motion samples are the same for the same seed whatever the traffic is (two pods on one car)
  rng, ego_rng = np.random.default_rng([seed, 1]), np.random.default_rng([seed, 2])
  cals = {s: calibration.parse(calibration_document(s)).cameras for s in sides}
  cams = {s: {c: Camera(m) for c, m in cals[s].items()} for s in sides}
  signs = {s: 1.0 if s == "left" else -1.0 for s in sides}
  stations = [float(x) for x in range(-6, 7)]
  for k in range(int(round(seconds / DT))):
    start = k * DT
    samples = [[round(T0 + q, 4), round(float(np.interp(q, ego.t, ego.v)) + float(ego_rng.normal(0, 0.02)), 4),
                round(float(np.interp(q, ego.t, ego.w)) + float(ego_rng.normal(0, 0.001)), 6)] for q in (start + 0.01 * i for i in range(1, 11))]
    shots = sorted((start + 0.01 + 0.05 * i + 0.025 * c + float(rng.uniform(-0.002, 0.002)), n, s, c)
                   for i in range(2) for c in (0, 1) for n, s in enumerate(sides))
    frames = []
    for q, _, side, c in shots:
      x, y, psi, s_us = ego.at(q)
      pose = (x, y, psi)
      dets = []
      for a in actors:
        if not a["on"] <= q < a["off"] or any(g0 <= q < g1 for g0, g1 in a["gaps"]):
          continue
        if det.detect < 1.0 and rng.random() > det.detect:
          continue
        b = _box(cams[side][c], pose, _place(ego, a, q), a, det, rng)
        if b is not None:
          dets.append(b)
      if det.false_rate and rng.random() < det.false_rate:
        dets.append(_false_box(rng))
      dets = [dets[i] for i in rng.permutation(len(dets))]
      frames.append([side, c, round(T0 + q, 4), dets, _lines(cams[side][c], ego, pose, s_us, [signs[side] * o for o in lines], det, rng)])
    out = dict(t_ref=round(T0 + start + DT, 4), frames=frames, ego=samples, edges={}, events=[])
    for side in sides:
      for t0, t1, gap in edges:
        if t0 <= start < t1:
          ys = [round(signs[side] * (ZONE["ego_half_width"] + gap) + float(rng.normal(0, 0.03)), 4) for _ in stations]
          out["edges"][side] = [stations, ys, [True] * len(stations), [0.01] * len(stations)]
    yield out


# ---------------------------------------------------------------- the right pod
def mirror_cycle(c):
  def side(s):
    return "right" if s == "left" else "left"

  frames = [[side(s), cam, t,
             [[cls, score, [W - 1 - kx[i] for i in FLIP], [ky[i] for i in FLIP], [vis[i] for i in FLIP]] for cls, score, kx, ky, vis in dets],
             [[[W - 1 - u for u in xs], list(ys)] for xs, ys in lines]] for s, cam, t, dets, lines in c["frames"]]
  return dict(t_ref=c["t_ref"], frames=frames, ego=[[t, v, -w] for t, v, w in c["ego"]],
              edges={side(s): [list(e[0]), [-y for y in e[1]], list(e[2]), None if e[3] is None else list(e[3])] for s, e in c["edges"].items()},
              events=[[ev[0], *[side(a) if a in ("left", "right") else a for a in ev[1:]]] for ev in c["events"]])


def mirror(stream):
  """the same drive seen by a pod on the other side."""
  h, cs = stream
  sides = [("right" if s == "left" else "left") for s in h["calibration"]]
  return header(sides, h["zone"]), (mirror_cycle(c) for c in cs)


# ---------------------------------------------------------------- time faults
def clock_faults(cs, faults):
  """faults: [(cycle number, kind, value)]: "jump" the clock moves on by `value` s for good (negative: it steps back), "late" / "wild" the
  first picture of that cycle is stamped `value` s earlier / later."""
  shift = 0.0
  for k, c in enumerate(cs):
    for at, kind, value in faults:
      if at == k and kind == "jump":
        shift += value
    c = dict(c, t_ref=round(c["t_ref"] + shift, 4), frames=[[s, cam, round(t + shift, 4), d, q] for s, cam, t, d, q in c["frames"]],
             ego=[[round(t + shift, 4), v, w] for t, v, w in c["ego"]])
    for at, kind, value in faults:
      if at == k and kind in ("late", "wild") and c["frames"]:
        f = c["frames"][0]
        c["frames"] = [f[:2] + [round(f[2] + (-value if kind == "late" else value), 4)] + f[3:], *c["frames"][1:]]
    yield c


def with_events(cs, events):
  """events: {cycle number: [[name, ...], ...]}; "drop"/"restore" side cam, "recalibrate" side cam (the pod moved), "zone" {..}, "reset"."""
  for k, c in enumerate(cs):
    if k in events:
      c = dict(c, events=c["events"] + events[k])
    yield c


# ---------------------------------------------------------------- the named scenes
def _still(seconds, v=12.0):
  return Ego([(seconds, v, 0.0)])


def _make(seed, seconds, actors, ego=None, sides=("left",), **kw):
  return header(sides), cycles(seed, ego or _still(seconds), actors, seconds, sides, **kw)


def _with(stream, fn, arg):
  return stream[0], fn(stream[1], arg)


SCENES = {
  "pass": lambda s: _make(s, 14, [actor("with", 3.4, rel=-22, v=4.0, factor=1.08)]),
  "overtaken": lambda s: _make(s, 14, [actor("with", 3.4, rel=20, v=-3.5, factor=0.93)]),
  "parked_row": lambda s: _make(s, 16, [actor("world", 3.6, rel=r) for r in (-8, -2.5, 3, 8.5, 14)], ego=Ego([(4, 6.0, 0), (8, 0.0, 0), (4, 6.0, 0)])),
  "stop_and_go": lambda s: _make(s, 24, [actor("with", 3.3, rel=-1.0), actor("with", 3.5, rel=9, v=-0.5)],
                                 ego=Ego([(5, 10.0, 0), (7, 0.0, 0), (6, 8.0, 0), (6, 0.0, 0)])),
  "side_by_side": lambda s: _make(s, 14, [actor("with", 3.2, rel=-14, v=2.5), actor("with", 6.6, rel=-14.3, v=2.5)]),
  "long_vehicle": lambda s: _make(s, 14, [actor("with", 3.5, rel=-18, v=3.0, cls=1)]),
  "on_body": lambda s: _make(s, 12, [actor("with", 1.9, rel=-12, v=2.5, weave=0.3), actor("with", -3.4, rel=5)]),
  "gap_hold": lambda s: _make(s, 18, [actor("with", 3.3, rel=-12, v=2.0, gaps=((7.0, 9.5),)), actor("with", 3.3, rel=0.5, on=12.0, gaps=((14, 18),))]),
  "cap_10s": lambda s: _make(s, 22, [actor("world", 3.3, rel=0.5, off=5.0)], ego=_still(22, 0.0), lines=(),
                          det=Detector(false_rate=0.0)),
  "edge": lambda s: _make(s, 16, [actor("with", 3.3, rel=-20, v=3.5)], edges=((2.0, 6.0, 2.2), (6.0, 8.0, 3.0), (10.0, 14.0, 1.2))),
  "turns": lambda s: _make(s, 24, [actor("with", 3.4, rel=-1.0, weave=0.2), actor("world", 3.8, rel=45)],
                           ego=Ego([(4, 10.0, 0), (6, 6.0, 0.25), (3, 9.0, 0), (6, 7.0, -0.3), (5, 10.0, 0)])),
  "oncoming": lambda s: _make(s, 12, [actor("world", 4.0 + i % 2, rel=30 + 25 * i, v=-12.0) for i in range(3)]),
  "beside_long": lambda s: _make(s, 45, [actor("with", 3.3, rel=0.5, weave=0.25), actor("with", 3.4, rel=-30, v=1.0, cls=2)]),
  "people": lambda s: _make(s, 12, [actor("world", 4.5, rel=14, cls=3), actor("world", 3.0, rel=25, v=1.5, cls=4), actor("with", 3.5, rel=-9, v=1.0,
                                                                                                                       cls=2)], ego=_still(12, 4.0)),
  "ties": lambda s: _make(s, 8, [actor("with", 3.4, rel=-4), actor("with", 3.4, rel=1.0), actor("with", 6.6, rel=-1.5)],
                          det=Detector(px=0.0, detect=1.0, false_rate=0.0, line_px=0.0, line_detect=1.0)),
  "clock": lambda s: _with(_make(s, 24, [actor("with", 3.3, rel=0.0, gaps=((14, 24),))]), clock_faults,
                           [(30, "late", 0.1), (40, "late", 1.0), (50, "wild", 100.0), (60, "jump", 5.0), (150, "jump", -40.0), (170, "late", 0.05)]),
  "camera_removed": lambda s: _with(_make(s, 14, [actor("with", 3.4, rel=-16, v=2.5)]), with_events,
                                    {60: [["drop", "left", 1]], 100: [["restore", "left", 1]]}),
  "recalibrate": lambda s: _with(_make(s, 12, [actor("with", 3.4, rel=-6, v=1.0)]), with_events,
                                 {50: [["recalibrate", "left", 0]], 80: [["recalibrate", "left", 1]]}),
  "set_zone": lambda s: _with(_make(s, 12, [actor("with", 3.4, rel=-6, v=1.0)]), with_events,
                              {60: [["zone", dict(ego_front=3.9, ego_rear=-1.2, ego_half_width=0.98)]]}),
  "reset": lambda s: _with(_make(s, 12, [actor("with", 3.4, rel=-4, v=0.5)]), with_events, {60: [["reset"]]}),
  "right_pod": lambda s: mirror(_make(s, 16, [actor("with", 3.4, rel=-20, v=3.5, factor=1.1), actor("world", 3.8, rel=60)])),
  "both_pods": lambda s: _make(s, 16, [actor("with", 3.4, rel=-20, v=3.5), actor("with", -3.3, rel=15, v=-2.5), actor("world", -3.8, rel=70)],
                               sides=("left", "right")),
}


def scene(name, seed=1):
  """-> (header, list of cycles)."""
  h, cs = SCENES[name](seed)
  return h, list(cs)


def traffic(seed, seconds, sides=("left",)):
  """a long mixed drive: turns, stops, passing, overtaken, beside, parked, oncoming, gaps.  -> (header, lazy cycles)."""
  rng = np.random.default_rng([seed, 3])
  segments, t = [], 0.0
  while t < seconds:
    d, v, w = float(rng.uniform(4, 20)), float(rng.choice([0.0, 6.0, 10.0, 14.0, 20.0])), float(rng.choice([0.0, 0.0, 0.0, 0.15, -0.15]))
    segments.append((d, v, w))
    t += d
  actors, t = [], 0.0
  while t < seconds:
    kind = str(rng.choice(["pass", "overtaken", "beside", "parked", "oncoming"]))
    d = float(rng.uniform(3.0, 4.2)) * (1.0 if len(sides) == 1 or rng.random() < 0.5 else -1.0)
    cls = int(rng.choice([0, 0, 0, 0, 1, 2, 3]))
    life = float(rng.uniform(6, 25))
    gaps = ((t + life / 2, t + life / 2 + float(rng.uniform(0.3, 3.0))),) if rng.random() < 0.3 else ()
    f = float(rng.normal(1.0, 0.08))
    if kind == "pass":
      a = actor("with", d, rel=-25, v=float(rng.uniform(1.5, 6)), cls=cls, factor=f)
    elif kind == "overtaken":
      a = actor("with", d, rel=25, v=-float(rng.uniform(1.5, 6)), cls=cls, factor=f)
    elif kind == "beside":
      a = actor("with", d, rel=float(rng.uniform(-6, 3)), cls=cls, factor=f, weave=0.3)
    elif kind == "parked":
      a = actor("world", d, rel=float(rng.uniform(10, 40)), cls=cls, factor=f)
    else:
      a = actor("world", d + 2.0 * np.sign(d), rel=50, v=-float(rng.uniform(6, 15)), cls=cls, factor=f)
    a.update(on=t, off=t + life, gaps=gaps)
    actors.append(a)
    t += float(rng.uniform(1.0, 5.0))
  edges = [(q, q + 8.0, float(rng.uniform(0.8, 5.0))) for q in np.arange(5.0, seconds, 31.0)]
  return header(sides), cycles(seed, Ego(segments), actors, seconds, sides, edges=edges)


def zone_of(h):
  return ZoneConfig(**h["zone"])


# ---------------------------------------------------------------- the Picture stream (stage tests)
def pictures(stream, cfg=None):
  """run the reference's own front end (wiring.WorldPipe) over a stream and keep what it gives the tracker (the tracker itself is not run):
  [("picture", Picture) | ("set_camera", cam, mode) | ("set_zone", zone) | ("reset",)], and {cam: lens model} of the last pictures."""
  from openpilot.starpilot.sidepod.tests import world_compare as WC
  from openpilot.starpilot.sidepod.track.world import wiring
  out, models = [], {}

  class Recorder(wiring.WorldTracker):
    def frame(self, pic, reason=None, now=None):
      out.append(("picture", pic))      # not tracked here: the front end does not depend on the tracker, and the caller runs the tracker itself
      return False

    def set_camera(self, cam, mode="refine"):
      out.append(("set_camera", cam, mode))
      super().set_camera(cam, mode)

    def set_zone(self, zone):
      out.append(("set_zone", zone))
      super().set_zone(zone)

  class Pipe(wiring.WorldPipe):
    def reset(self):
      if getattr(self, "trk", None) is not None:
        out.append(("reset",))
      super().reset()

    def _front_end(self, side, specs, zone, outlines):
      fe, numbers = super()._front_end(side, specs, zone, outlines)
      if fe is not None:
        for k, m in enumerate(fe.models):
          if m is not None:
            models[fe.cam_id(k)] = m
      return fe, numbers

  saved = wiring.WorldTracker
  wiring.WorldTracker = Recorder
  try:
    for _ in WC.run(stream, Pipe(cfg)):
      pass
  finally:
    wiring.WorldTracker = saved
  return out, models
