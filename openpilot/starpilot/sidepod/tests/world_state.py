"""Python side of the flat state exchange of the native world tracker (track/native/src/world_state.hpp, world_testapi.cpp), and the stage runner.

`state_of(trk)` -> a plain nested dict of everything the reference tracker keeps (the canonical form); `flat` / `unflat` walk the order of the C++
visit; `restore` builds a reference tracker from it.  `NativeWorld` is the test interface of libpodtrack.so.  `compare_frame` runs one picture
stage by stage: before each checked stage the PYTHON state is written into the native tracker, the stage runs on both, and the states are compared,
so a difference is found in the stage that makes it and nothing accumulates.

A new field of the reference must be named in the tables below (`FIELDS`), else `unknown_fields` reports it and the tests fail."""
import ast
import collections
import ctypes as C
import dataclasses
import math
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np

from openpilot.starpilot.sidepod.tests.native_api import require_test_api
from openpilot.starpilot.sidepod.track.world import WorldTracker, tracker as T
from openpilot.starpilot.sidepod.track.world.config import WorldConfig
from openpilot.starpilot.sidepod.track.world.edge import NearEdge
from openpilot.starpilot.sidepod.track.world.rules import ZoneRules
from openpilot.starpilot.sidepod.track.world.zone import ZoneAnswer

SIDES = ("left", "right")                       # index = PW_LEFT / PW_RIGHT
VIEWS = ("front", "rear")
STATES = ("unknown", "free", "occupied")        # PW_UNKNOWN ...
CAUSES = ("", "vehicle", "hold", "noLane", "noEvidence", "warmup")     # 6 = external: the reason string is the cause
EXTERNAL = 6
REASONS = [None, "link", "calibration", "podMoved", "off"]             # external reason strings <-> the caller's codes
BLOCKS = ("", "tentative", "maybe", "weakBox", "withheld", "large", "expired", "dwell", "stale", "bodyCap", "mismatch")     # PW_BLOCK_*
AGAINST = ("weak", "withheld")                  # AGAINST_*
PRESETS = {"as_ported": ZoneRules.as_ported(), "default": ZoneRules()}      # every rule off / the strict set: the C++ has both
RULES = PRESETS["as_ported"]                    # the set in force for `restore` and `NativeWorld`; `use_rules` changes it per test
EDGE_KEYS = ("valid", "dist", "sigma", "x_from", "x_to", "age", "line_id", "slot")
STATS = ("restart", "refused_time", "refused_future", "refused_ahead", "refused_late", "reattached", "start_inside_ego", "duplicate_start",
         "non_finite_dropped", "capacity", "bad_input")
TRACK_SCALARS = ("id", "cls", "t0", "t_seen", "t_clear", "t_body", "mis_since", "mis_seen")
TRACK_FLAGS = ("stand", "conf", "in_view", "occluded")
TRACK_INT = {"id", "cls", "hits", "n_shape", "cam"}
ANGLES = {"h", "az_last", "heading", "psi", "paz", "az"}
STAGES = ("time_guard", "begin", "boxes", "slow", "pair", "reattach", "update", "body", "twins", "distinct", "miss", "births", "exclude", "guard",
          "prune", "forget", "zones", "frame", "reset", "restart", "set_calibration", "remove_camera")     # numbers = pt_test_world_state_stage
FRAME_ORDER = STAGES[1:17]                      # the order of tracker.py frame() after the time guard
PARTS = ("predict", "motion", "zones")             # numbers = pt_test_world_state_part
NOT_ON_LATE = ("miss", "zones")                 # skipped for a picture older than the state

# ---------------------------------------------------------------- every attribute of the reference's state, by class.  "state": exchanged;
# "config": set when the tracker is made, not exchanged; "output": written by publish(), never read; "not_ported" (none now): state the C++ lacks
FIELDS = {
  "WorldTracker": {"state": {"tracks", "next_id", "t", "pose", "speed", "still_since", "_ahead", "_back", "zones", "edge_filters", "edges",
                             "_map_edge", "reason", "answers", "held", "stats"},
                   "config": {"cfg", "zone_cfg", "meas_cfg", "sides", "rules"}, "output": {"published"}},
  "Track": {"state": {"id", "cls", "t0", "t_seen", "t_clear", "t_body", "mis_since", "mis_seen", "cls_w", "stand", "conf", "in_view", "occluded", "p_stand", "az_last", "xS",
                      "PS", "xM", "PM", "cam", "last_cam_t", "l", "rate", "n_opp", "score_mean", "hits", "hist", "h", "L", "vL", "W", "vW",
                      "n_shape", "ov", "twin", "distinct"}, "config": set(), "output": set()},
  "SideZone": {"state": {"window", "latch", "body", "released_t", "t0", "nl_since", "nl_last", "against", "kind", "empty_since", "expired",
                        "ok_since", "went",
                        "body_s", "capped", "t_prev", "clear_t", "mis"}, "config": {"side", "cfg", "zone", "cells", "rules"}, "output": set()},
  "EdgeFilter": {"state": {"since", "last"}, "config": {"side", "half_width", "cfg"}, "output": set()},
  "NearEdge": {"state": {"valid", "dist", "sigma", "x_from", "x_to", "age", "line_id", "source"}, "config": set(), "output": set()},
  "ZoneAnswer": {"state": {"state", "cause", "narrow", "share", "ids", "probability", "block"}, "config": set(), "output": set()},
  "Held": {"state": {"cls", "pos", "h", "L", "W", "cov", "l", "car"}, "config": set(), "output": set()},
  "_Box": {"state": {"i", "cls", "own", "score", "az", "lr", "R", "sa", "sr", "sb", "centre_ok", "paz", "pR", "pok", "pcut"},
           "config": {"m"}, "output": set()},
  "Picture": {"state": {"t", "cam", "origin", "pose", "speed", "boxes", "view", "rays", "placer", "edges", "withheld"}, "config": set(),
              "output": set()},
}
TRANSIENT = {"y", "H", "Rn", "S", "Si", "d2", "det"}       # filters.Innovation, not kept


def declared(cls):
  return set().union(*FIELDS[cls].values())


def stored_attributes(sources=("tracker", "zone", "edge", "shape", "filters")):
  """every attribute name the reference's source assigns (obj.name = ..., setattr(obj, "name", ...)), and the literal keys of `held`."""
  out = set()
  root = Path(T.__file__).parent
  for name in sources:
    for node in ast.walk(ast.parse((root / f"{name}.py").read_text())):
      if isinstance(node, ast.Attribute) and isinstance(node.ctx, ast.Store):
        out.add(node.attr)
      elif isinstance(node, ast.Call) and getattr(node.func, "id", "") == "setattr" and isinstance(node.args[1], ast.Constant):
        out.add(node.args[1].value)
      elif isinstance(node, ast.Call) and getattr(node.func, "id", "") == "dict" and any(k.arg == "car" for k in node.keywords):
        out |= {"held." + k.arg for k in node.keywords}
  return out


def unknown_fields(trk=None):
  """names the tables above do not know.  trk: a live tracker to look at as well as the source."""
  known = set().union(*(declared(c) for c in FIELDS)) | TRANSIENT
  bad = {n for n in stored_attributes() if not n.startswith("held.") and n not in known}
  bad |= {n for n in stored_attributes() if n.startswith("held.") and n[5:] not in declared("Held")}
  if trk is not None:
    objs = [("WorldTracker", trk)] + [("Track", k) for k in trk.tracks] + [("SideZone", z) for z in trk.zones.values()]
    objs += [("EdgeFilter", f) for f in trk.edge_filters.values()] + [("NearEdge", e) for e in trk.edges.values()]
    objs += [("ZoneAnswer", a) for a in trk.answers.values()]
    for name, o in objs:
      bad |= {f"{name}.{n}" for n in set(vars(o)) - declared(name)}
    for h in trk.held.values():
      bad |= {f"Held.{n}" for n in set(h) - declared("Held")}
  for cls, names in (("_Box", T._Box.__slots__), ("Picture", [f.name for f in dataclasses.fields(T.Picture)]),
                     ("NearEdge", [f.name for f in dataclasses.fields(NearEdge)]), ("ZoneAnswer", [f.name for f in dataclasses.fields(ZoneAnswer)])):
    bad |= {f"{cls}.{n}" for n in set(names) - declared(cls)}
  return sorted(bad)


# ---------------------------------------------------------------- codes
def cam_code(cam):
  """(side name, view name) -> side * 2 + view; None -> -1."""
  return -1 if cam is None else SIDES.index(cam[0]) * 2 + VIEWS.index(cam[1])


def cam_name(code):
  return None if code < 0 else (SIDES[code // 2], VIEWS[code % 2])


def reason_code(s):
  if s not in REASONS:
    REASONS.append(s)
  return REASONS.index(s)


def answer_of(a):
  ext = a.cause not in CAUSES
  return dict(state=STATES.index(a.state), cause=EXTERNAL if ext else CAUSES.index(a.cause), reason=reason_code(a.cause) if ext else 0,
              narrow=bool(a.narrow), share=float(a.share), probability=float(a.probability), ids=[int(i) for i in a.ids], block=BLOCKS.index(a.block))


def edge_of(e):
  return dict(valid=bool(e.valid), dist=float(e.dist), sigma=float(e.sigma), x_from=float(e.x_from), x_to=float(e.x_to), age=float(e.age),
              line_id=int(e.line_id), slot=e.source == "slot")


def _near(d):
  return NearEdge(d["valid"], d["dist"], d["sigma"], d["x_from"], d["x_to"], d["age"], d["line_id"], "slot" if d["slot"] else "map")


def _f(x):
  return None if x is None else float(x)


# ---------------------------------------------------------------- reference -> canonical
def track_state(k):
  if any(w == 0 for w in k.cls_w.values()):
    raise ValueError("a class vote of weight 0 cannot be told from no vote")
  return dict(
    id=int(k.id), cls=int(k.cls), t0=float(k.t0), t_seen=float(k.t_seen), t_clear=float(k.t_clear), t_body=float(k.t_body), mis_since=float(k.mis_since), mis_seen=float(k.mis_seen),
    cls_w=[float(k.cls_w.get(c, 0.0)) for c in range(5)], stand=bool(k.stand), conf=bool(k.conf), in_view=bool(k.in_view),
    occluded=bool(k.occluded), p_stand=float(k.p_stand), az_last=float(k.az_last), xS=k.xS.tolist(), PS=k.PS.tolist(), xM=k.xM.tolist(),
    PM=k.PM.tolist(), cam=cam_code(k.cam), last_cam_t=[float(k.last_cam_t.get(cam_name(c), -math.inf)) for c in range(4)], l=float(k.l),
    rate=float(k.rate), n_opp=float(k.n_opp), score_mean=float(k.score_mean), hits=int(k.hits), hist=k.hist.tolist(), h=float(k.h),
    L=float(k.L), vL=float(k.vL), W=float(k.W), vW=float(k.vW), n_shape=int(k.n_shape),
    ov={int(i): float(v) for i, v in sorted(k.ov.items())}, twin={int(i): int(v) for i, v in sorted(k.twin.items())},
    distinct={int(i): int(v) for i, v in sorted(k.distinct.items())})


def _side_state(trk, side):
  out = dict(window=[], latch={}, body={}, released_t=None, t0=None, nl_since=None, nl_last=None, against=[], ok_since=None, kind={},
             empty_since={}, expired_since=None, expired=None, went={}, body_s={}, capped={}, t_prev=None, clear_t=None, mis={}, filter_since=None, filter_last=None,
             edge=edge_of(NearEdge()), map=None, reason=0, answer=None)
  if side not in trk.zones:
    return out
  z, f = trk.zones[side], trk.edge_filters[side]
  out.update(window=[dict(t=float(t), cam=cam_code(c), seen=int.from_bytes(np.packbits(np.asarray(m, bool), bitorder="little").tobytes(), "little")) for t, c, m in z.window],
             latch={int(i): float(v) for i, v in sorted(z.latch.items())}, body={int(i): float(v) for i, v in sorted(z.body.items())},
             released_t=_f(z.released_t), t0=_f(z.t0), nl_since=_f(z.nl_since), nl_last=_f(z.nl_last),
             against=[dict(t=float(t), cam=cam_code(c), kind=AGAINST.index(k), n=int(n)) for t, c, k, n in z.against], ok_since=_f(z.ok_since),
             kind={int(i): int(v) for i, v in sorted(z.kind.items())},
             empty_since={int(i): float(v) for i, v in sorted((i, v) for i, v in z.empty_since.items() if i != "expired")},
             expired_since=_f(z.empty_since.get("expired")), expired=_f(z.expired),
             went={int(i): int(v) for i, v in sorted(z.went.items())}, body_s={int(i): float(v) for i, v in sorted(z.body_s.items())},
             capped={int(i): int(v) for i, v in sorted(z.capped.items())}, t_prev=_f(z.t_prev), clear_t=_f(z.clear_t), mis={int(i): float(v) for i, v in sorted(z.mis.items())}, filter_since=_f(f.since),
             filter_last=None if f.last is None else [float(v) for v in f.last], edge=edge_of(trk.edges[side]),
             reason=reason_code(trk.reason.get(side)), answer=answer_of(trk.answers[side]) if side in trk.answers else None)
  m = trk._map_edge.get(side)
  out["map"] = None if m is None else dict(t=float(m[0]), edge=edge_of(m[1]))
  return out


def state_of(trk):
  return dict(
    t=_f(trk.t), pose=[float(v) for v in trk.pose], speed=float(trk.speed), still_since=_f(trk.still_since), ahead=_f(trk._ahead),
    back=_f(trk._back), next_id=int(trk.next_id), tracks=[track_state(k) for k in trk.tracks], sides=[_side_state(trk, s) for s in SIDES],
    held={int(i): dict(cls=int(h["cls"]), pos=[float(v) for v in h["pos"]], h=float(h["h"]), L=float(h["L"]), W=float(h["W"]),
                       cov=np.asarray(h["cov"], float).tolist(), l=float(h["l"]), car=bool(h["car"])) for i, h in sorted(trk.held.items())},
    stats={k: int(trk.stats.get(k, 0)) for k in STATS})


# ---------------------------------------------------------------- canonical -> reference
def use_rules(monkeypatch, name):
  """for the autouse fixture of a module whose tests run once with every preset."""
  monkeypatch.setattr(sys.modules[__name__], "RULES", PRESETS[name])
  return PRESETS[name]


def restore(s, zone_cfg, cfg=None, sides=("left",), meas_cfg=None, rules=None):
  """-> a reference WorldTracker holding state `s`.  rules: None = RULES."""
  trk = WorldTracker(zone_cfg, cfg, sides, meas_cfg, rules=rules or RULES)
  trk.t, trk.pose, trk.speed, trk.still_since = s["t"], tuple(s["pose"]), s["speed"], s["still_since"]
  trk._ahead, trk._back, trk.next_id = s["ahead"], s["back"], s["next_id"]
  for d in s["tracks"]:
    k = T.Track(d["id"], d["t0"])
    for n in ("cls", "t_seen", "t_clear", "t_body", "mis_since", "mis_seen", "stand", "conf", "in_view", "occluded", "p_stand", "az_last", "l", "rate", "n_opp", "score_mean",
              "hits", "h", "L", "vL", "W", "vW", "n_shape"):
      setattr(k, n, d[n])
    for n in ("xS", "PS", "xM", "PM", "hist"):
      setattr(k, n, np.array(d[n], float))
    k.cls_w = {c: w for c, w in enumerate(d["cls_w"]) if w != 0}
    k.cam = cam_name(d["cam"])
    k.last_cam_t = {cam_name(c): t for c, t in enumerate(d["last_cam_t"]) if t != -math.inf}
    k.ov, k.twin, k.distinct = dict(d["ov"]), dict(d["twin"]), dict(d["distinct"])
    trk.tracks.append(k)
  trk.reason, trk.answers = {}, {}
  for n, side in enumerate(SIDES):
    d = s["sides"][n]
    if side not in trk.zones:
      continue
    z, f = trk.zones[side], trk.edge_filters[side]
    z.window = collections.deque((w["t"], cam_name(w["cam"]), np.array([w["seen"] >> i & 1 for i in range(len(z.cells))], bool)) for w in d["window"])
    z.latch, z.body = dict(d["latch"]), dict(d["body"])
    z.released_t, z.t0, z.nl_since, z.nl_last = d["released_t"], d["t0"], d["nl_since"], d["nl_last"]
    z.against = collections.deque((a["t"], cam_name(a["cam"]), AGAINST[a["kind"]], a["n"]) for a in d["against"])
    z.ok_since, z.expired, z.kind, z.empty_since = d["ok_since"], d["expired"], dict(d["kind"]), dict(d["empty_since"])
    z.went = dict(d["went"])
    z.body_s, z.capped, z.t_prev, z.clear_t = dict(d["body_s"]), dict(d["capped"]), d["t_prev"], d["clear_t"]
    z.mis = dict(d["mis"])
    if d["expired_since"] is not None:
      z.empty_since["expired"] = d["expired_since"]
    f.since, f.last = d["filter_since"], None if d["filter_last"] is None else tuple(d["filter_last"])
    trk.edges[side] = _near(d["edge"])
    trk._map_edge[side] = None if d["map"] is None else (d["map"]["t"], _near(d["map"]["edge"]))
    if d["reason"]:
      trk.reason[side] = REASONS[d["reason"]]
    a = d["answer"]
    if a is not None:
      cause = REASONS[a["reason"]] if a["cause"] == EXTERNAL else CAUSES[a["cause"]]
      trk.answers[side] = ZoneAnswer(STATES[a["state"]], cause, a["narrow"], a["share"], tuple(a["ids"]), a["probability"], BLOCKS[a["block"]])
  trk.held = {i: dict(h, pos=np.array(h["pos"], float), cov=np.array(h["cov"], float)) for i, h in s["held"].items()}
  trk.stats = {k: v for k, v in s["stats"].items() if v}
  return trk


# ---------------------------------------------------------------- the flat form (the order of world_state.hpp)
def _opt(x):
  return math.nan if x is None else x


class _Out(list):
  def map(self, d):
    self.append(len(d))
    for i, v in sorted(d.items()):
      self += [i, v]

  def edge(self, e):
    self += [e[k] for k in EDGE_KEYS]

  def seq(self, v):
    self.append(len(v))
    self += v


def flat(s):
  o = _Out()
  o += [_opt(s["t"]), *s["pose"], s["speed"], _opt(s["still_since"]), _opt(s["ahead"]), _opt(s["back"]), s["next_id"], len(s["tracks"])]
  for k in s["tracks"]:
    o += [k[n] for n in TRACK_SCALARS] + k["cls_w"] + [k[n] for n in TRACK_FLAGS] + [k["p_stand"], k["az_last"]] + k["xS"]
    o += [v for r in k["PS"] for v in r] + k["xM"] + [v for r in k["PM"] for v in r] + [k["cam"]] + k["last_cam_t"]
    o += [k["l"], k["rate"], k["n_opp"], k["score_mean"], k["hits"]] + k["hist"] + [k[n] for n in ("h", "L", "vL", "W", "vW", "n_shape")]
    for n in ("ov", "twin", "distinct"):
      o.map(k[n])
  for d in s["sides"]:
    o.append(len(d["window"]))
    for w in d["window"]:
      o += [w["t"], w["cam"], w["seen"]]
    o.map(d["latch"])
    o.map(d["body"])
    o += [_opt(d["released_t"]), _opt(d["t0"]), _opt(d["nl_since"]), _opt(d["nl_last"]), len(d["against"])]
    for a in d["against"]:
      o += [a["t"], a["cam"], a["kind"], a["n"]]
    o.append(_opt(d["ok_since"]))
    o.map(d["kind"])
    o.map(d["empty_since"])
    o += [_opt(d["expired_since"]), _opt(d["expired"])]
    o.map(d["went"])
    o.map(d["body_s"])
    o.map(d["capped"])
    o += [_opt(d["t_prev"]), _opt(d["clear_t"])]
    o.map(d["mis"])
    o.append(_opt(d["filter_since"]))
    o += [math.nan, 0, 0, 0, 0] if d["filter_last"] is None else d["filter_last"]
    o.edge(d["edge"])
    o.append(math.nan if d["map"] is None else d["map"]["t"])
    o.edge(edge_of(NearEdge()) if d["map"] is None else d["map"]["edge"])
  o.append(len(s["held"]))
  for i, h in sorted(s["held"].items()):
    o += [i, h["cls"], *h["pos"], h["h"], h["L"], h["W"], *[v for r in h["cov"] for v in r], h["l"], h["car"]]
  for d in s["sides"]:       # reason, answer
    a = d["answer"]
    o += [d["reason"], a is not None]
    a = a or dict(state=0, cause=0, reason=0, narrow=False, share=0.0, probability=0.0, ids=[], block=0)
    o += [a["state"], a["cause"], a["reason"], a["narrow"], a["share"], a["probability"]]
    o.seq(a["ids"])
    o.append(a["block"])
  o += [s["stats"][k] for k in STATS]
  return np.array(o, float)


class _In:
  def __init__(self, v):
    self.v, self.i = [float(x) for x in v], 0

  def f(self):
    self.i += 1
    return self.v[self.i - 1]

  def n(self):
    return int(self.f())

  def b(self):
    return bool(self.f())

  def opt(self):
    x = self.f()
    return None if math.isnan(x) else x

  def fs(self, n):
    return [self.f() for _ in range(n)]

  def mat(self, n, m):
    return [self.fs(m) for _ in range(n)]

  def map(self, typ):
    return {self.n(): typ(self.f()) for _ in range(self.n())}

  def edge(self):
    return dict(valid=self.b(), dist=self.f(), sigma=self.f(), x_from=self.f(), x_to=self.f(), age=self.f(), line_id=self.n(), slot=self.b())

  def end(self):
    if self.i != len(self.v):
      raise ValueError(f"flat form: {self.i} of {len(self.v)} numbers read")


def unflat(v):
  r = _In(v)
  s = dict(t=r.opt(), pose=r.fs(3), speed=r.f(), still_since=r.opt(), ahead=r.opt(), back=r.opt(), next_id=r.n())
  s["tracks"] = []
  for _ in range(r.n()):
    k = {n: (r.n() if n in TRACK_INT else r.f()) for n in TRACK_SCALARS}
    k["cls_w"] = r.fs(5)
    k.update({n: r.b() for n in TRACK_FLAGS})
    k.update(p_stand=r.f(), az_last=r.f(), xS=r.fs(3), PS=r.mat(3, 3), xM=r.fs(5), PM=r.mat(5, 5), cam=r.n(), last_cam_t=r.fs(4), l=r.f(), rate=r.f(),
             n_opp=r.f(), score_mean=r.f(), hits=r.n(), hist=r.fs(72), h=r.f(), L=r.f(), vL=r.f(), W=r.f(), vW=r.f(), n_shape=r.n())
    k.update(ov=r.map(float), twin=r.map(int), distinct=r.map(int))
    s["tracks"].append(k)
  sides = []
  for _ in SIDES:
    d = dict(window=[dict(t=r.f(), cam=r.n(), seen=r.n()) for _ in range(r.n())], latch=r.map(float), body=r.map(float), released_t=r.opt(),
             t0=r.opt(), nl_since=r.opt(), nl_last=r.opt())
    d["against"] = [dict(t=r.f(), cam=r.n(), kind=r.n(), n=r.n()) for _ in range(r.n())]
    d.update(ok_since=r.opt(), kind=r.map(int), empty_since=r.map(float), expired_since=r.opt(), expired=r.opt(), went=r.map(int), body_s=r.map(float), capped=r.map(int), t_prev=r.opt(), clear_t=r.opt(), mis=r.map(float),
             filter_since=r.opt())
    last = r.fs(5)
    d["filter_last"] = None if math.isnan(last[0]) else last
    d["edge"] = r.edge()
    t, edge = r.opt(), r.edge()
    d["map"] = None if t is None else dict(t=t, edge=edge)
    sides.append(d)
  s["sides"] = sides
  s["held"] = {r.n(): dict(cls=r.n(), pos=r.fs(2), h=r.f(), L=r.f(), W=r.f(), cov=r.mat(2, 2), l=r.f(), car=r.b()) for _ in range(r.n())}
  for d in sides:
    d["reason"] = r.n()
    has = r.b()
    a = dict(state=r.n(), cause=r.n(), reason=r.n(), narrow=r.b(), share=r.f(), probability=r.f())
    a["ids"] = [r.n() for _ in range(r.n())]
    a["block"] = r.n()
    d["answer"] = a if has else None
  s["stats"] = {k: r.n() for k in STATS}
  r.end()
  return s


def named(trk):
  """the reference's state by NAME, as pt_test_world_state_dump writes the native one (written separately from state_of on purpose)."""
  out = {}

  def put(name, v):
    out[name] = float(v)

  def arr(name, a):
    for i, v in enumerate(np.asarray(a, float).ravel()):
      put(f"{name}[{i}]", v)

  def edge(p, e):
    for n in ("valid", "dist", "sigma", "x_from", "x_to", "age", "line_id"):
      put(f"{p}.{n}", getattr(e, n))
    put(p + ".slot", e.source == "slot")

  put("next_id", trk.next_id)
  for n, v in (("t", trk.t), ("still_since", trk.still_since), ("ahead", trk._ahead), ("back", trk._back)):
    if v is not None:
      put(n, v)
  arr("pose", trk.pose)
  put("speed", trk.speed)
  for k in trk.tracks:
    p = f"tracks{{{k.id}}}"
    for n in ("id", "cls", "t0", "t_seen", "t_clear", "t_body", "mis_since", "mis_seen", "stand", "conf", "in_view", "occluded", "p_stand", "az_last", "l", "rate", "n_opp",
              "score_mean", "hits", "h", "L", "vL", "W", "vW", "n_shape"):
      put(f"{p}.{n}", getattr(k, n))
    put(p + ".cam", cam_code(k.cam))
    arr(p + ".cls_w", [k.cls_w.get(c, 0.0) for c in range(5)])
    for n in ("xS", "PS", "xM", "PM", "hist"):
      arr(f"{p}.{n}", getattr(k, n))
    arr(p + ".last_cam_t", [k.last_cam_t.get(cam_name(c), -math.inf) for c in range(4)])
    for n in ("ov", "twin", "distinct"):
      for i, v in getattr(k, n).items():
        put(f"{p}.{n}{{{i}}}", v)
  for s, side in enumerate(SIDES):
    p = f"side{s}"
    if side not in trk.zones:
      edge(p + ".edge", NearEdge())
      put(p + ".reason", 0)
      continue
    z, f = trk.zones[side], trk.edge_filters[side]
    for i, (t, cam, m) in enumerate(z.window):
      put(f"{p}.window[{i}].t", t)
      put(f"{p}.window[{i}].cam", cam_code(cam))
      put(f"{p}.window[{i}].seen", sum(2 ** j for j in np.flatnonzero(m).tolist()))
    for n, d in (("latch", z.latch), ("body", z.body), ("mis", z.mis)):
      for i, v in d.items():
        put(f"{p}.{n}{{{i}}}", v)
    for n in ("released_t", "t0", "nl_since", "nl_last", "ok_since", "expired"):
      if getattr(z, n) is not None:
        put(f"{p}.{n}", getattr(z, n))
    for i, (t, cam, kind, count) in enumerate(z.against):
      for n, v in (("t", t), ("cam", cam_code(cam)), ("kind", AGAINST.index(kind)), ("n", count)):
        put(f"{p}.against[{i}].{n}", v)
    for i, v in z.kind.items():
      put(f"{p}.kind{{{i}}}", v)
    for i, v in z.went.items():
      put(f"{p}.went{{{i}}}", v)
    for n, d in (("body_s", z.body_s), ("capped", z.capped)):
      for i, v in d.items():
        put(f"{p}.{n}{{{i}}}", v)
    for n in ("t_prev", "clear_t"):
      if getattr(z, n) is not None:
        put(f"{p}.{n}", getattr(z, n))
    for i, v in z.empty_since.items():
      put(p + ".exp_since" if i == "expired" else f"{p}.empty_since{{{i}}}", v)
    if f.since is not None:
      put(p + ".filter.since", f.since)
    if f.last is not None:
      for n, v in zip(("t", "dist", "sigma", "x0", "x1"), f.last, strict=True):
        put(f"{p}.filter.last.{n}", v)
    edge(p + ".edge", trk.edges[side])
    if trk._map_edge.get(side) is not None:
      put(p + ".map_t", trk._map_edge[side][0])
      edge(p + ".map_edge", trk._map_edge[side][1])
    put(p + ".reason", reason_code(trk.reason.get(side)))
    if side in trk.answers:
      a = answer_of(trk.answers[side])
      for n in ("state", "cause", "reason", "narrow", "share", "probability", "block"):
        put(f"{p}.answer.{n}", a[n])
      for i, v in enumerate(a["ids"]):
        put(f"{p}.answer.ids[{i}]", v)
  for i, h in trk.held.items():
    p = f"held{{{i}}}"
    for n in ("cls", "h", "L", "W", "l", "car"):
      put(f"{p}.{n}", h[n])
    arr(p + ".pos", h["pos"])
    arr(p + ".cov", h["cov"])
  for n in STATS:
    put("stats." + n, trk.stats.get(n, 0))
  return out


# ---------------------------------------------------------------- differences
def close(want, got, tol):
  """two flat forms equal within the tolerance?  The quick test before `differences`, which is slow and names what differs.  It is not looser: the
  same relative limit, no 2 pi for angles, whole numbers and flags equal."""
  want, got = np.asarray(want, float), np.asarray(got, float)
  if len(want) != len(got):
    return False
  with np.errstate(invalid="ignore"):
    return bool(np.all((want == got) | (np.isnan(want) & np.isnan(got)) | (np.abs(want - got) <= tol * (1 + np.abs(want)))))


def differences(want, got, tol=0.0, path="", key="", out=None, limit=20):
  """-> [(path, reference value, native value)].  Floats within tol * (1 + |reference|) (NaN = NaN); everything else equal; angles modulo 2 pi.
  Lists of tracks are matched by id."""
  out = [] if out is None else out
  if len(out) >= limit:
    return out
  if isinstance(want, dict) and isinstance(got, dict):
    for k in sorted(set(want) | set(got), key=repr):
      if k not in want or k not in got:
        out.append((f"{path}.{k}", want.get(k, "<absent>"), got.get(k, "<absent>")))
      else:
        differences(want[k], got[k], tol, f"{path}.{k}" if path else str(k), k if isinstance(k, str) else key, out, limit)
  elif isinstance(want, (list, tuple)) and isinstance(got, (list, tuple)):
    if len(want) != len(got):
      ids = [[d.get("id") for d in x] if x and isinstance(x[0], dict) and "id" in x[0] else len(x) for x in (want, got)]
      out.append((path + " (length / ids)", ids[0], ids[1]))
    else:
      for i, (a, b) in enumerate(zip(want, got, strict=True)):
        name = f"{path}[id={a['id']}]" if isinstance(a, dict) and "id" in a else f"{path}[{i}]"
        differences(a, b, tol, name, key, out, limit)
  else:
    if isinstance(want, float) or isinstance(got, float):
      if want is None or got is None:
        same = want is got
      else:
        a, b = float(want), float(got)
        same = a == b or (math.isnan(a) and math.isnan(b))
        if not same and tol and math.isfinite(a) and math.isfinite(b):
          d = a - b
          if key in ANGLES:
            d = (d + math.pi) % (2 * math.pi) - math.pi
          same = abs(d) <= tol * (1 + abs(a))
    else:
      same = want == got
    if not same:
      out.append((path, want, got))
  return out


# ---------------------------------------------------------------- work and picture
def box_state(b):
  return dict(i=int(b.i), cls=int(b.cls), own=int(b.own), score=float(b.score), az=float(b.az), lr=float(b.lr), R=float(b.R), sa=float(b.sa),
              sr=float(b.sr), sb=float(b.sb), centre_ok=bool(b.centre_ok), paz=[float(v) for v in b.paz], pR=[float(v) for v in b.pR],
              pok=[bool(v) for v in b.pok], pcut=[bool(v) for v in b.pcut])


def new_work():
  return SimpleNamespace(O=np.zeros(2), psi=0.0, lag=0.0, boxes=[], pairs=[], used_t=set(), used_b=set(), body=set())


def work_state(w):
  return dict(O=[float(v) for v in w.O], psi=float(w.psi), lag=float(w.lag), boxes=[box_state(b) for b in w.boxes],
              pairs=[dict(id=int(k.id), box=box_state(b)) for k, b in w.pairs], used_t=sorted(int(i) for i in w.used_t),
              body=sorted(int(i) for i in w.body), used_b=sorted(w.used_b))


def _box_flat(b):
  return [b[n] for n in ("i", "cls", "own", "score", "az", "lr", "R", "sa", "sr", "sb", "centre_ok")] + b["paz"] + b["pR"] + b["pok"] + b["pcut"]


def flat_work(s):
  o = [*s["O"], s["psi"], s["lag"], len(s["boxes"])]
  for b in s["boxes"]:
    o += _box_flat(b)
  o.append(len(s["pairs"]))
  for p in s["pairs"]:
    o += [p["id"], *_box_flat(p["box"])]
  for n in ("used_t", "body"):
    o += [len(s[n]), *s[n]]
  o += [len(s["boxes"]), *[1 if j in s["used_b"] else 0 for j in range(len(s["boxes"]))]]
  return np.array(o, float)


def unflat_work(v):
  r = _In(v)

  def box():
    return dict(i=r.n(), cls=r.n(), own=r.n(), score=r.f(), az=r.f(), lr=r.f(), R=r.f(), sa=r.f(), sr=r.f(), sb=r.f(), centre_ok=r.b(), paz=r.fs(4),
                pR=r.fs(4), pok=[r.b() for _ in range(4)], pcut=[r.b() for _ in range(4)])

  s = dict(O=r.fs(2), psi=r.f(), lag=r.f(), boxes=[box() for _ in range(r.n())])
  s["pairs"] = [dict(id=r.n(), box=box()) for _ in range(r.n())]
  s["used_t"] = sorted(r.n() for _ in range(r.n()))
  s["body"] = sorted(r.n() for _ in range(r.n()))
  s["used_b"] = [j for j, x in enumerate(r.fs(r.n())) if x]
  r.end()
  return s


def flat_picture(pic, view_kind, now=None, reason=None):
  o = [pic.t, _opt(now), *divmod(cam_code(pic.cam), 2), *pic.origin, *pic.pose, pic.speed, len(pic.boxes)]
  nan5 = [math.nan] * 5
  for m in pic.boxes:
    has = m.az is not None
    o += [m.cls, m.score, m.own, *m.origin, getattr(m, "lens_height", math.nan), has, m.from_corners]
    o += [_opt(getattr(m, n)) for n in ("az", "lr", "sigma_az", "sigma_lr", "sigma_bias")]
    for n in ("pt_az", "pt_R", "pt_theta", "pt_ok", "pt_cut"):
      o += list(np.asarray(getattr(m, n), float)) if getattr(m, n) is not None else nan5
  az, rng = pic.rays
  o += [len(az), *np.asarray(az, float), *np.asarray(rng, float), view_kind, pic.placer is not None]
  for side in SIDES:
    e = (pic.edges or {}).get(side)
    if e is None:
      o.append(0)
    elif hasattr(e, "valid"):
      d = edge_of(e)
      o += [2, *[d[k] for k in EDGE_KEYS]]
    else:
      xs, ys, known, var = e
      o += [1, len(xs), *np.asarray(xs, float), *np.asarray(ys, float),
            *(np.asarray(var, float) if var is not None else [math.nan] * len(xs)), *np.asarray(known, float)]
  o += [reason_code((reason or {}).get(s)) for s in SIDES]
  o += [(pic.withheld or {}).get(s, 0) for s in SIDES]
  return np.array(o, float)


# ---------------------------------------------------------------- the reference, one stage at a time (the body of tracker.py frame())
def py_stage(trk, name, pic, w, reason=None, now=None, arg=0):
  cfg = trk.cfg
  if name == "time_guard":
    return trk._time_guard(pic.t, now)
  if name == "begin":
    vars(w).update(vars(new_work()))
    trk.reason = dict(reason or {})
    if trk.t is None:
      trk.t = pic.t
    if pic.t < trk.t:
      w.lag = trk.t - pic.t
    else:
      dt = pic.t - trk.t
      if dt > 0:
        for k in trk.tracks:
          T.F.predict(k, dt, cfg)
      trk.t = pic.t
      trk.pose, trk.speed = tuple(float(v) for v in pic.pose), float(pic.speed)
      if abs(trk.speed) >= cfg.row_still_v:
        trk.still_since = None
      elif trk.still_since is None:
        trk.still_since = trk.t
    X, Y, w.psi = (float(v) for v in pic.pose)
    c, s = math.cos(w.psi), math.sin(w.psi)
    w.O = np.array([X + c * pic.origin[0] - s * pic.origin[1], Y + s * pic.origin[0] + c * pic.origin[1]])
  elif name == "boxes":
    w.boxes = trk._boxes(pic, w.psi)
  elif name == "slow":
    for k in trk.tracks:
      trk._slow(k, pic, w.O)
  elif name == "pair":
    w.pairs, w.used_t, w.used_b = trk._pair(pic, w.boxes, w.O, w.psi, w.lag)
  elif name == "reattach":
    trk._reattach(pic, w.boxes, w.O, w.psi, w.pairs, w.used_t, w.used_b)
  elif name == "update":
    for k, b in w.pairs:
      trk._update(k, b, pic, w.O, w.psi, w.lag)
  elif name == "body":
    w.body = trk._body_boxes(pic, w.boxes, w.O, w.psi, w.pairs, w.used_t, w.used_b, w.lag)
  elif name == "twins":
    trk._twins(w.used_t, w.O)
  elif name == "distinct":
    for i, (a, _) in enumerate(w.pairs):
      for b, _ in w.pairs[:i]:
        a.distinct[b.id] = a.distinct.get(b.id, 0) + 1
        b.distinct[a.id] = b.distinct.get(a.id, 0) + 1
  elif name == "miss":
    for k in trk.tracks:
      if k.id not in w.used_t and k.id not in w.body:
        trk._miss(k, pic, w.O, w.psi)
  elif name == "births":
    trk._births(pic, w.boxes, w.used_b, w.O, w.psi)
  elif name == "exclude":
    trk._exclude()
  elif name == "guard":
    trk._guard()
  elif name == "prune":
    trk._prune()
  elif name == "forget":
    trk._forget_dead()
  elif name == "zones":
    trk._zones(pic, w.boxes, trk.reason)
  elif name == "frame":
    return trk.frame(pic, reason, now)
  elif name == "reset":
    trk.reset()
  elif name == "restart":
    trk._restart(arg)
  elif name == "set_calibration":
    trk.set_calibration(cam_name(int(arg)))
  elif name == "remove_camera":
    trk.remove_camera(cam_name(int(arg)))
  else:
    raise ValueError(name)
  return None


# ---------------------------------------------------------------- the native tracker's test interface
class NativeWorld:
  def __init__(self, zone_cfg, cfg=None, sides=("left",), meas_cfg=None, lib=None, rules=None):
    """rules: ZoneRules; None = RULES."""
    from openpilot.starpilot.sidepod.track import native as N
    from openpilot.starpilot.sidepod.track import measure as ME
    require_test_api("pt_test_world_state_new")            # skip on the device, fail on a PC
    self.lib = L = lib or N.lib()
    self.fn = {}
    dp, vp = C.POINTER(C.c_double), C.c_void_p
    for name, res, args in (("new", vp, [vp, C.c_int, dp, C.c_int]), ("free", None, [vp]), ("set", C.c_int, [vp, dp, C.c_int]),
                            ("get", C.c_int, [vp, dp, C.c_int]), ("dump", C.c_int, [vp, C.c_char_p, C.c_int]),
                            ("lens", C.c_int, [vp, C.c_int, vp, dp, dp]), ("pic", C.c_int, [vp, dp, C.c_int]),
                            ("set_work", C.c_int, [vp, dp, C.c_int]), ("get_work", C.c_int, [vp, dp, C.c_int]),
                            ("stage", C.c_int, [vp, C.c_int, C.c_double]), ("part", C.c_int, [vp, C.c_int, dp, C.c_int]), ("set_zone", None, [vp, vp]), ("rules", C.c_int, [vp, dp, C.c_int]),
                            ("publish", C.c_int, [vp, C.c_double, dp, C.POINTER(C.c_int), dp, C.c_int])):
      self.fn[name] = fn = getattr(L, "pt_test_world_state_" + name)
      fn.restype, fn.argtypes = res, args
    L.pw_config_count.restype = C.c_int
    L.pw_config_name.restype, L.pw_config_name.argtypes = C.c_char_p, [C.c_int]
    self._lenses = set()
    zone = self._zone(zone_cfg)
    values = self._config(cfg or WorldConfig(), meas_cfg or ME.MeasureConfig())
    bits = sum(1 << SIDES.index(s) for s in sides)
    self.h = self.fn["new"](C.byref(zone), bits, self._ptr(values), len(values))
    if not self.h:
      raise RuntimeError("pt_test_world_state_new failed")
    self.set_rules(rules or RULES)

  def set_rules(self, rules):
    """every field, also the two the C interface refuses (the test interface ignores them)."""
    values = np.array([math.nan if getattr(rules, f.name) is None else float(getattr(rules, f.name)) for f in dataclasses.fields(rules)])
    if self.fn["rules"](self.h, self._ptr(values), len(values)) != 0:
      raise ValueError("the native side does not take these rules")

  def __del__(self):
    if getattr(self, "h", None):
      self.fn["free"](self.h)

  @staticmethod
  def _zone(zone_cfg):
    from openpilot.starpilot.sidepod.track import native as N
    return N.ZoneConfig(**{n: float(getattr(zone_cfg, n)) for n, _ in N.ZoneConfig._fields_})

  def _config(self, cfg, meas):
    out = []
    for i in range(self.lib.pw_config_count()):
      name = self.lib.pw_config_name(i).decode()
      obj = cfg if hasattr(cfg, name) or hasattr(cfg, name.rsplit("_", 1)[0]) else meas
      if hasattr(obj, name):
        out.append(float(getattr(obj, name)))
      else:
        base, k = name.rsplit("_", 1)
        out.append(float(getattr(obj, base)[int(k)]))
    return np.array(out, float)

  @staticmethod
  def _ptr(a):
    return a.ctypes.data_as(C.POINTER(C.c_double))

  def _read(self, fn):
    n = fn(self.h, None, 0)
    a = np.zeros(max(n, 1))
    fn(self.h, self._ptr(a), n)
    return a[:n]

  def set_flat(self, a):
    a = np.ascontiguousarray(a, float)
    if self.fn["set"](self.h, self._ptr(a), len(a)) != 0:
      raise ValueError("the native side does not take this state (flat form of another length or order?)")

  def get_flat(self):
    return self._read(self.fn["get"])

  def set(self, state):
    self.set_flat(flat(state))

  def get(self):
    return unflat(self.get_flat())

  def dump(self):
    n = self.fn["dump"](self.h, None, 0)
    buf = C.create_string_buffer(n + 1)
    self.fn["dump"](self.h, buf, n + 1)
    return {k: float(v) for k, v in (line.split(" ") for line in buf.value.decode().splitlines())}

  def set_lens(self, cam, model):
    """the lens model of camera `cam` (side name, view name): pictures of it use the native view function of the lens."""
    lens = _PwLens(model.lens.fx, model.lens.fy, model.lens.cx, model.lens.cy, (C.c_double * 4)(*model.lens.k), model.width, model.height)
    R = np.ascontiguousarray(model.rotation(), float).ravel()
    p = np.array(model.position, float)
    if self.fn["lens"](self.h, cam_code(cam), C.byref(lens), self._ptr(R), self._ptr(p)) != 0:
      raise ValueError("lens")
    self._lenses.add(cam)

  def picture(self, pic, now=None, reason=None):
    kind = 2 if pic.cam in self._lenses else 1 if pic.view is not None else 0
    a = flat_picture(pic, kind, now, reason)
    if self.fn["pic"](self.h, self._ptr(a), len(a)) != 0:
      raise ValueError("the native side does not take this picture")

  def set_work(self, state):
    a = flat_work(state)
    if self.fn["set_work"](self.h, self._ptr(a), len(a)) != 0:
      raise ValueError("the native side does not take this work")

  def work(self):
    return unflat_work(self._read(self.fn["get_work"]))

  def stage(self, name, arg=0.0):
    r = self.fn["stage"](self.h, STAGES.index(name), float(arg))
    if r < 0:
      raise ValueError(name)
    return r

  def part(self, name, args=()):
    """the leaf code of one package on the state, picture and work held (world_testapi.cpp).  -> False where the reference would raise."""
    a = np.ascontiguousarray([*args, 0.0], float)[:-1]
    r = self.fn["part"](self.h, PARTS.index(name), self._ptr(a), len(a))
    if r < 0:
      raise ValueError(name)
    return r == 0

  def near(self, tid, age=0.0, ahead=0.0):
    """find + zone_track + near_zone of the track `tid` held -> (near, the 20 numbers of the ZoneTrack)."""
    require_test_api("pt_test_world_state_near")
    fn = self.lib.pt_test_world_state_near
    fn.restype, fn.argtypes = C.c_int, [C.c_void_p, C.c_int64, C.c_double, C.c_double, C.POINTER(C.c_double)]
    out = np.zeros(20)
    r = fn(self.h, tid, float(age), float(ahead), self._ptr(out))
    if r < 0:
      raise ValueError(f"no track {tid}")
    return bool(r), out

  def row(self, tid):
    """World::row of the track `tid` held -> heading or None."""
    require_test_api("pt_test_world_state_row")
    fn = self.lib.pt_test_world_state_row
    fn.restype, fn.argtypes = C.c_int, [C.c_void_p, C.c_int64, C.POINTER(C.c_double)]
    h = C.c_double()
    r = fn(self.h, tid, C.byref(h))
    if r < 0:
      raise ValueError(f"no track {tid}")
    return h.value if r else None

  def set_zone(self, zone_cfg):
    z = self._zone(zone_cfg)
    self.fn["set_zone"](self.h, C.byref(z))

  def publish(self, t_ref, pose, reason=None):
    """-> (tracks, zones) in the canonical form of `publish_state`."""
    p = np.array(pose, float)
    codes = None if reason is None else (C.c_int * 2)(*[reason_code(reason.get(s)) for s in SIDES])
    a = np.zeros(20000)
    n = self.fn["publish"](self.h, float(t_ref), self._ptr(p), codes, self._ptr(a), len(a))
    r = _In(a[:n])
    r.f(), r.f()
    tracks = [dict(id=r.n(), cls=r.n(), coasting=r.b(), x=r.f(), y=r.f(), heading=r.f(), length=r.f(), width=r.f(), speed=r.f(), p_exist=r.f(),
                   cov=r.fs(9), vcov=r.fs(4), seen=r.n()) for _ in range(r.n())]
    zones = {}
    for s in SIDES:
      z = dict(has=r.b(), state=r.n(), cause=r.n(), reason=r.n(), narrow=r.b(), share=r.f(), probability=r.f())
      block = r.n()
      z["ids"] = [r.n() for _ in range(r.n())]
      z["block"] = block
      if z.pop("has"):
        zones[s] = z
    r.end()
    return tracks, zones


class _PwLens(C.Structure):
  _fields_ = [("fx", C.c_double), ("fy", C.c_double), ("cx", C.c_double), ("cy", C.c_double), ("k", C.c_double * 4), ("width", C.c_int),
              ("height", C.c_int)]


def publish_state(views, published):
  """the reference's publish() result in the form `NativeWorld.publish` returns."""
  tracks = [dict(id=int(v.id), cls=int(v.cls), coasting=v.state == "coasting", x=float(v.x), y=float(v.y), heading=float(v.heading),
                 length=float(v.length), width=float(v.width), speed=float(v.speed), p_exist=float(v.p_exist),
                 cov=np.asarray(v.cov, float).ravel().tolist(), vcov=np.asarray(v.vcov, float).ravel().tolist(),
                 seen=sum(1 << cam_code(c) for c in v.seen_by)) for v in views]
  return tracks, {s: answer_of(a) for s, a in published.items()}


# ---------------------------------------------------------------- stage by stage
class Difference(AssertionError):
  def __init__(self, stage, diffs, step=None):
    self.stage, self.diffs, self.step = stage, diffs, step
    where = f"step {step}, " if step is not None else ""
    path, want, got = diffs[0]
    super().__init__(f"{where}stage {stage}: {path}: reference {want!r}, native {got!r}  ({len(diffs)} difference(s))")


def compare_frame(trk, nat, pic, reason=None, now=None, stages=None, tol=1e-9, step=None):
  """one picture on the reference `trk` (which advances), and every stage in `stages` (default: all) also on `nat`, from the reference's state.
  -> False when the reference refused the picture.  Raises Difference at the first stage that differs."""
  stages = set(STAGES[:17] if stages is None else stages)
  w = new_work()

  now_flat = None                               # flat(state_of(trk)) as it is now, when already made (nothing changes trk between two stages)

  def run(name):
    nonlocal now_flat
    check = name in stages
    if check:
      nat.set_flat(flat(state_of(trk)) if now_flat is None else now_flat)
      nat.picture(pic, now, reason)
      if name != "begin":
        nat.set_work(work_state(w))
      got = nat.stage(name)
    want = py_stage(trk, name, pic, w, reason, now)
    now_flat = None
    if check:
      now_flat = flat(state_of(trk))
      failed = got == 2 and name != "frame"                   # the reference did not raise (we are here), so the native one must not either
      returned = name == "time_guard" and bool(want) != bool(got)
      work = name not in ("time_guard", "restart")
      if failed or returned or not close(now_flat, nat.get_flat(), tol) or (work and not close(flat_work(work_state(w)), flat_work(nat.work()), tol)):
        d = differences(state_of(trk), nat.get(), tol)
        if failed:
          d.insert(0, ("failed", False, True))
        if returned:
          d.insert(0, ("return", bool(want), bool(got)))
        if work:
          d += differences(work_state(w), nat.work(), tol, "work")
        if d:
          raise Difference(name, d, step)
    return want

  if not run("time_guard"):
    return False
  for name in FRAME_ORDER:
    if not (w.lag and name in NOT_ON_LATE):
      run(name)
  return True


def compare_publish(trk, nat, t_ref, pose, reason=None, tol=1e-9, step=None):
  nat.set(state_of(trk))
  got = nat.publish(t_ref, pose, reason)
  views = trk.publish(t_ref, pose, reason)
  want = publish_state(views, trk.published)
  d = differences({"tracks": want[0], "zones": want[1]}, {"tracks": got[0], "zones": got[1]}, tol)
  d += differences(state_of(trk), nat.get(), tol, "state after publish")      # publish() changes nothing
  if d:
    raise Difference("publish", d, step)
