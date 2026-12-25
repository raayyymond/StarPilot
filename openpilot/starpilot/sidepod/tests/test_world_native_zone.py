"""Native zone and edge (world_zone.cpp) against the Python reference (track/world/zone.py, edge.py): the answers must be EQUAL, not close.

Every function alone on seeded synthetic inputs, the reference's state loaded into the native one, long random sequences driven in lock step (state compared
after every step), and the edge cases of the zone rules.  Everything is made here from a few numbers; nothing comes from a recording."""
# ruff: noqa: C408
import ctypes as C
import dataclasses
import math
import time

import numpy as np
import pytest

from openpilot.starpilot.sidepod.tests.native_api import has_test_api, needs_test_api
from openpilot.starpilot.sidepod.track import native as N
from openpilot.starpilot.sidepod.track.world.config import WorldConfig
from openpilot.starpilot.sidepod.track.world.edge import EdgeFilter, NearEdge
from openpilot.starpilot.sidepod.track.world.rules import ZoneRules
from openpilot.starpilot.sidepod.track.world.zone import SideZone, ZoneTrack, cells, overlap_p, seen_through
from openpilot.starpilot.sidepod.track.zone import ZoneConfig

HAVE_TEST_API = has_test_api("pt_test_world_zone_new")
pytestmark = needs_test_api("pt_test_world_zone_new")

D, I, I64, U64, U8 = C.c_double, C.c_int, C.c_int64, C.c_uint64, C.c_uint8
STATE = {"unknown": 0, "free": 1, "occupied": 2}
CAUSE = {"": 0, "vehicle": 1, "hold": 2, "noLane": 3, "noEvidence": 4, "warmup": 5}
REASONS = {"link": 1, "calibration": 2}
EXTERNAL, EDGE_SLOT = 6, 1
ZCFG = ZoneConfig(ego_front=3.8, ego_rear=-1.0, ego_half_width=0.9)
_SIGS = {
  "overlap": (D, [C.POINTER(I64), C.POINTER(I), C.POINTER(D), C.POINTER(D), I]),
  "seen_through": (U64, [C.POINTER(D), C.POINTER(D), I, C.POINTER(D), C.POINTER(D), C.POINTER(D)]),
  "new": (C.c_void_p, [I, C.POINTER(D), C.POINTER(D)]),
  "free": (None, [C.c_void_p]),
  "set_zone": (None, [C.c_void_p, C.POINTER(D)]),
  "cells": (None, [C.c_void_p, C.POINTER(D)]),
  "add_view": (None, [C.c_void_p, D, C.POINTER(D), I, C.POINTER(D), C.POINTER(D), I]),
  "drop_camera": (None, [C.c_void_p, I]),
  "restart": (None, [C.c_void_p, D]),
  "merged": (None, [C.c_void_p, I64, I64]),
  "seen_share": (D, [C.c_void_p, D, C.POINTER(D), I, D]),
  "step": (None, [C.c_void_p, D, I, C.POINTER(I64), C.POINTER(I), C.POINTER(D), C.POINTER(D), I, I, C.POINTER(I), C.POINTER(D), C.POINTER(I64)]),
  "set_state": (None, [C.c_void_p, I, C.POINTER(D), C.POINTER(I), C.POINTER(U64), I, C.POINTER(I64), C.POINTER(D), I, C.POINTER(I64), C.POINTER(D),
                       C.POINTER(I), C.POINTER(D)]),
  "get_state": (None, [C.c_void_p, I, C.POINTER(I), C.POINTER(D), C.POINTER(I), C.POINTER(U64), C.POINTER(I64), C.POINTER(D), C.POINTER(I64),
                       C.POINTER(D), C.POINTER(I), C.POINTER(D)]),
  "edge_new": (C.c_void_p, [I, D, C.POINTER(D)]),
  "edge_free": (None, [C.c_void_p]),
  "edge_update": (None, [C.c_void_p, D, I, I, C.POINTER(D), C.POINTER(D), C.POINTER(U8), C.POINTER(D), C.POINTER(D)]),
  "bench": (D, [C.c_void_p, I, C.POINTER(D), I, C.POINTER(D), C.POINTER(D), I, C.POINTER(I64), C.POINTER(I), C.POINTER(D), C.POINTER(D), C.POINTER(D)]),
}


def native(name):
  f = getattr(N.lib(), "pt_test_world_zone_" + name)
  f.restype, f.argtypes = _SIGS[name]
  return f


def arr(t, values):
  values = list(values)
  return (t * max(1, len(values)))(*values)


def cfg_values(cfg):
  out = []
  for f in dataclasses.fields(cfg):
    v = getattr(cfg, f.name)
    out += [float(x) for x in v] if isinstance(v, tuple) else [float(v)]
  return arr(D, out)


def zone_values(z):
  return arr(D, [z.ego_front, z.ego_rear, z.ego_half_width, z.lat_min, z.lat_max, z.bsz_behind])


def edge_values(e):
  e = e or NearEdge()
  return arr(D, [e.valid, e.dist, e.sigma, e.x_from, e.x_to, e.age, e.line_id, e.source == "slot"])


def track_arrays(tracks):
  vals = []
  for k in tracks:
    vals += [k.x, k.y, k.heading, k.length, k.width, *np.asarray(k.cov, float).ravel(), k.age, k.p_exist, k.t_body]
  return arr(I64, [k.id for k in tracks]), arr(I, [k.cls for k in tracks]), arr(D, vals)


def mask_bits(m):
  return sum(1 << i for i, v in enumerate(m) if v)


def same(a, b):
  return a == b or (math.isnan(a) and math.isnan(b))


class Pair:
  """the reference's SideZone and the native one, fed the same things; every call compares."""

  def __init__(self, side=1, cfg=None, zone=ZCFG):
    self.cfg = cfg or WorldConfig()
    self.py = SideZone(side, zone, self.cfg, rules=ZoneRules.as_ported())
    self.h = native("new")(side, zone_values(zone), cfg_values(self.cfg))
    self.check_cells()

  def __del__(self):
    if getattr(self, "h", None):
      native("free")(self.h)

  def check_cells(self):
    out = (D * 66)()
    native("cells")(self.h, out)
    assert np.array_equal(np.array(out).reshape(33, 2), self.py.cells)

  def set_zone(self, zone):
    self.py.set_zone(zone)
    native("set_zone")(self.h, zone_values(zone))
    self.check_cells()

  def view(self, t, origin=(1.0, 0.9), az=(), rng=(), cam=0):
    self.py.add_view(t, origin, list(az), list(rng), cam)
    native("add_view")(self.h, t, arr(D, origin), len(az), arr(D, az), arr(D, rng), cam)
    self.check_state()

  def see_all(self, t, cam=0):
    """rays all round, far: every cell is seen empty."""
    az = np.linspace(-math.pi, math.pi, 400)
    self.view(t, az=az, rng=[50.0] * len(az), cam=cam)

  def drop_camera(self, cam):
    self.py.drop_camera(cam)
    native("drop_camera")(self.h, cam)
    self.check_state()

  def restart(self, t):
    self.py.restart(t)
    native("restart")(self.h, t)
    self.check_state()

  def merged(self, a, b):
    self.py.merged(a, b)
    native("merged")(self.h, a, b)
    self.check_state()

  def seen_share(self, t, edge=None, after=None):
    p = self.py.seen_share(t, edge, after)
    n = native("seen_share")(self.h, t, None if edge is None else edge_values(edge), after is not None, after or 0.0)
    assert p == n, (p, n)
    return p

  def load(self):
    """the reference's state into the native one."""
    p = self.py
    w = list(p.window)
    native("set_state")(self.h, len(w), arr(D, [x[0] for x in w]), arr(I, [x[1] for x in w]), arr(U64, [mask_bits(x[2]) for x in w]),
                        len(p.latch), arr(I64, p.latch), arr(D, p.latch.values()), len(p.body), arr(I64, p.body), arr(D, p.body.values()),
                        arr(I, [p.released_t is not None, p.t0 is not None, p.nl_since is not None]),
                        arr(D, [p.released_t or 0.0, p.t0 or 0.0, p.nl_since or 0.0, p.nl_last or 0.0]))
    self.check_state()

  def check_state(self):
    cap = 4096
    n3, flags, times = (I * 3)(), (I * 3)(), (D * 4)()
    wt, wc, ws = (D * cap)(), (I * cap)(), (U64 * cap)()
    lid, lt, bid, bt = (I64 * cap)(), (D * cap)(), (I64 * cap)(), (D * cap)()
    native("get_state")(self.h, cap, n3, wt, wc, ws, lid, lt, bid, bt, flags, times)
    p = self.py
    assert [(wt[i], wc[i], ws[i]) for i in range(n3[0])] == [(t, c, mask_bits(m)) for t, c, m in p.window]
    assert {lid[i]: lt[i] for i in range(n3[1])} == p.latch and n3[1] == len(p.latch)
    assert {bid[i]: bt[i] for i in range(n3[2])} == p.body and n3[2] == len(p.body)
    assert list(flags) == [p.released_t is not None, p.t0 is not None, p.nl_since is not None]
    for flag, mine, ref in ((0, times[0], p.released_t), (1, times[1], p.t0), (2, times[2], p.nl_since), (2, times[3], p.nl_last)):
      assert not flags[flag] or mine == ref

  def step(self, t, tracks=(), edge=None, reason=None, copy=False):
    """-> the reference's answer; the native one must be the same.  copy: asked as publish() asks, on a copy."""
    py = self.py.copy() if copy else self.py
    a = py.step(t, list(tracks), edge, reason)
    ids, cls, vals = track_arrays(tracks)
    oi, od, oid = (I * 5)(), (D * 2)(), (I64 * 512)()
    native("step")(self.h, t, len(tracks), ids, cls, vals, edge_values(edge), REASONS[reason] if reason else 0, copy, oi, od, oid)
    want = (STATE[a.state], EXTERNAL if reason else CAUSE[a.cause], REASONS.get(reason, 0), int(a.narrow), a.ids)
    got = (oi[0], oi[1], oi[2], oi[3], tuple(oid[i] for i in range(oi[4])))
    assert want == got, (t, want, got, a)
    assert same(a.share, od[0]) and same(a.probability, od[1]), (t, a, list(od))
    self.check_state()
    return a


def car(i=1, x=0.0, y=2.6, cls=0, age=0.0, p=0.99, t_body=-math.inf, heading=0.0, L=4.5, W=1.8, sig=0.1):
  cov = np.diag([sig ** 2, sig ** 2, math.radians(10.0) ** 2])
  return ZoneTrack(i, cls, x, y, heading, L, W, cov, age, p, t_body)


def warm(z, t0=0.0, t1=1.0, dt=0.1, **kw):
  for t in np.arange(t0, t1, dt):
    a = z.step(float(t), **kw)
  return a


# ------------------------------------------------------------------ the functions alone
def test_cells():
  rng = np.random.default_rng(1)
  for _ in range(100):
    z = ZoneConfig(ego_front=rng.uniform(1, 6), ego_rear=rng.uniform(-3, 0), ego_half_width=rng.uniform(0.5, 1.4), bsz_behind=rng.uniform(1, 6))
    for side in (1, -1):
      Pair(side, zone=z)                      # the constructor compares all 66 numbers bit for bit
  p = Pair(1)
  assert np.array_equal(p.py.cells, cells(ZCFG, 1, p.cfg))


def test_seen_through_equals_the_plain_loop():
  cfg = WorldConfig()
  cv = cfg_values(cfg)
  rng = np.random.default_rng(2)
  f = native("seen_through")
  some = none = 0
  for n in range(3000):
    side = 1 if n % 2 else -1
    pts = cells(ZCFG, side, cfg)
    origin = [rng.uniform(-2, 3), side * rng.uniform(0.0, 3.0)]
    m = int(rng.integers(0, 60))
    k = rng.integers(0, 33, m)
    d = pts[k] - origin
    # half of the rays aim at a cell, within a few bearings and reaches of its limits, also whole turns away
    az = np.arctan2(d[:, 1], d[:, 0]) + rng.choice([-1, 1], m) * (cfg.cell_bearing + rng.choice([-1e-3, -1e-9, 1e-9, 1e-3, -0.03, 1.0], m))
    az += 2 * math.pi * rng.integers(-3, 4, m)
    r = np.hypot(d[:, 0], d[:, 1]) + cfg.cell_behind + rng.choice([-1.0, -1e-9, 1e-9, 1.0, 20.0], m)
    loose = rng.random(m) < 0.5
    az[loose], r[loose] = rng.uniform(-20, 20, int(loose.sum())), rng.uniform(-1, 40, int(loose.sum()))
    for bad in (np.nan, np.inf, -np.inf):
      if m and rng.random() < 0.1:
        az[rng.integers(m)] = bad
      if m and rng.random() < 0.1:
        r[rng.integers(m)] = bad
    if n % 97 == 0:
      origin[0] = math.nan
    with np.errstate(invalid="ignore"):
      want = mask_bits(seen_through(pts, origin, az, r, cfg))
    got = f(arr(D, pts.ravel()), arr(D, origin), m, arr(D, az), arr(D, r), cv)
    assert want == got, (n, want, got)
    some += want != 0
    none += want == 0
  assert some > 500 and none > 100


def random_cov(rng):
  kind = rng.integers(0, 20)
  a = rng.normal(0, 1, (3, 3)) * rng.choice([0.02, 0.2, 0.8])
  cov = a @ a.T * np.outer([1, 1, 0.3], [1, 1, 0.3])
  cov = (cov + cov.T) / 2
  if kind == 0:
    cov[0, 0] = rng.choice([np.nan, np.inf, 1e6, -1.0])
  elif kind == 1:
    cov[0, 1] += 0.5                          # not symmetric
  elif kind == 2:
    cov = np.zeros((3, 3))
  elif kind == 3:
    cov[1, 2] = cov[2, 1] = np.nan
  return cov


def random_track(rng, i, side, t):
  x, y = rng.uniform(-14, 9), side * rng.uniform(0.2, 7.0)
  if rng.random() < 0.01:
    x = float(rng.choice([np.nan, np.inf]))
  t_body = -math.inf if rng.random() < 0.7 else t - rng.uniform(0, 1.6)
  return ZoneTrack(i, int(rng.integers(0, 5)), float(x), float(y), float(rng.uniform(-math.pi, math.pi)), float(rng.uniform(0.5, 14)),
                   float(rng.uniform(0.5, 2.6)), random_cov(rng), float(rng.choice([0.0, 0.05, 0.29, 0.3, 0.31, 1.0])),
                   float(rng.choice([0.05, 0.5, 0.99, 1.0, 1.2, np.nan])), float(t_body))


def test_overlap_equals_the_reference_both_sides():
  rng = np.random.default_rng(3)
  f = native("overlap")
  z = zone_values(ZCFG)
  partial = 0
  for n in range(4000):
    side = 1 if n % 2 else -1
    k = random_track(rng, n, side, 0.0)
    if n % 3 == 0:                            # well inside the zone's surroundings, where the answer is between 0 and 1
      k.x, k.y = float(rng.uniform(-7, 6)), float(side * rng.uniform(1.5, 5.5))
    ids, cls, vals = track_arrays([k])
    with np.errstate(invalid="ignore", over="ignore"):
      want = overlap_p(k, ZCFG, side)
    got = f(ids, cls, vals, z, side)
    assert want == got, (n, want, got, k)
    partial += 0.0 < want < 1.0
  assert partial > 200


def test_edge_filter_random_sequences():
  cfg = WorldConfig()
  cv = cfg_values(cfg)
  rng = np.random.default_rng(4)
  new, upd, free = native("edge_new"), native("edge_update"), native("edge_free")
  valid = steps = 0
  for seq in range(60):
    side = 1 if seq % 2 else -1
    py, h = EdgeFilter(side, 0.9, cfg), new(side, 0.9, cv)
    t, dist = 0.0, rng.uniform(0.0, 7.5)
    for _ in range(500):
      t += float(rng.choice([0.025, 0.05, 0.1, 0.14, 0.15, 0.16, 0.4], p=[0.5, 0.2, 0.15, 0.05, 0.03, 0.02, 0.05]))
      if rng.random() < 0.02:
        dist = rng.uniform(-0.5, 7.5) if rng.random() < 0.3 else rng.uniform(0.3, 5.0)
      kind = int(rng.choice([EDGE_SLOT, 0, -1], p=[0.88, 0.06, 0.06]))
      n = int(rng.integers(0, 12))
      xs = rng.uniform(-4, 5, n)
      xs[rng.random(n) < 0.1] = rng.choice([-2.0, 3.0])
      ys = side * (0.9 + dist + rng.uniform(0, rng.choice([0.1, 0.7, 1.0], p=[0.8, 0.1, 0.1]), n))
      ys[rng.random(n) < 0.05] = rng.choice([np.nan, np.inf, 26.0, -1.5e6, 25.0])
      known = (rng.random(n) < 0.9).astype(np.uint8)
      var = None if rng.random() < 0.2 else rng.choice([0.0, 0.001, 0.04, 0.3, -1.0, np.nan, np.inf], n)
      want = py.update(t, xs, ys, known.astype(bool), var) if kind == EDGE_SLOT else py.update(t)
      out = (D * 8)()
      upd(h, t, kind, n, arr(D, xs), arr(D, ys), arr(U8, known), None if var is None else arr(D, var), out)
      w = edge_values(want)
      assert all(same(a, b) for a, b in zip(w, out, strict=True)), (seq, t, want, list(out))
      valid += want.valid
      steps += 1
    free(h)
  assert steps == 30000 and valid > 1000, (steps, valid)


def test_seen_share_drivable_and_the_window():
  rng = np.random.default_rng(5)
  for n in range(150):
    side = 1 if n % 2 else -1
    z = Pair(side)
    t = 0.0
    for _ in range(12):
      t += float(rng.choice([0.0, 0.1, 0.5, 1.0, 1.2]))
      m = int(rng.integers(0, 12))
      z.view(t, origin=(rng.uniform(-1, 2), side * 0.9), az=side * rng.uniform(0, math.pi, m), rng=rng.uniform(0, 20, m), cam=int(rng.integers(4)))
      edge = NearEdge(bool(rng.random() < 0.8), float(rng.uniform(0, 3)), float(rng.choice([0.0, 0.05, 0.4])), float(rng.uniform(-3, 1)),
                      float(rng.uniform(0, 4)), 0.0) if rng.random() < 0.7 else None
      after = None if rng.random() < 0.5 else t - float(rng.uniform(0, 1.2))
      z.seen_share(t + float(rng.choice([0.0, 0.3, 1.0])), edge, after)
      if rng.random() < 0.15:
        z.drop_camera(int(rng.integers(4)))
      z.check_state()


def test_state_of_the_reference_loaded_then_one_step():
  """the reference's state injected into the native zone, one step on each: a difference would be found in the step that makes it."""
  rng = np.random.default_rng(6)
  cfgs = [WorldConfig(), WorldConfig(no_lane=True, latch_s=2.0)]
  for n in range(2500):
    side = 1 if n % 2 else -1
    z = Pair(side, cfgs[n % 4 // 2])
    p, t = z.py, float(rng.uniform(5, 500))
    for _ in range(int(rng.integers(0, 6))):
      p.window.append((t - float(rng.uniform(0, 1.3)), int(rng.integers(4)), rng.random(33) < rng.choice([0.3, 0.95, 1.0])))
    for i in range(int(rng.integers(0, 4))):
      p.latch[i] = t - float(rng.choice([0.0, 0.4, 1.0, 1.99, 2.0, 2.01, 9.99, 10.0, 10.01]))
      if rng.random() < 0.5:
        p.body[i] = t - float(rng.choice([0.0, 0.3, 1.0, 1.01]))
    if rng.random() < 0.5:
      p.released_t = t - float(rng.choice([0.0, 0.29, 0.3, 0.31]))
    if rng.random() < 0.9:
      p.t0 = t - float(rng.choice([0.0, 0.49, 0.5, 5.0]))
    if rng.random() < 0.5:
      p.nl_since, p.nl_last = t - float(rng.choice([0.5, 1.0, 1.5])), t - float(rng.choice([0.0, 0.14, 0.15, 0.16]))
    z.load()
    tracks = [random_track(rng, i, side, t) for i in range(int(rng.integers(0, 4)))]
    with np.errstate(invalid="ignore", over="ignore"):
      z.step(t, tracks, random_edge(rng), "link" if rng.random() < 0.05 else None, copy=n % 5 == 0)


def random_edge(rng):
  u = rng.random()
  if u < 0.4:
    return None
  dist = float(rng.choice([0.3, 1.0, 1.99, 2.0, 2.1, 2.5, 3.29, 3.3, 5.0]))
  return NearEdge(u < 0.95, dist, float(rng.choice([0.0, 0.05, 0.5])), -2.0, float(rng.choice([0.0, 3.0])), 0.0,
                  source="slot" if rng.random() < 0.8 else "map")


# ------------------------------------------------------------------ long random sequences
class World:
  """a few road users drifting past, into and out of the zone, with gaps in their detection, clock gaps and restarts."""

  def __init__(self, seed, side, cfg):
    self.rng, self.side, self.z = np.random.default_rng(seed), side, Pair(side, cfg)
    self.users, self.next_id, self.t = {}, 1, 100.0

  def spawn(self):
    r = self.rng
    cls = int(r.choice([0, 1, 2, 3, 4], p=[0.55, 0.15, 0.1, 0.1, 0.1]))
    self.users[self.next_id] = dict(cls=cls, x=float(r.uniform(-16, 8)), y=float(self.side * r.uniform(1.0, 6.5)),
                                    vx=float(r.choice([0.0, r.uniform(-8, 8)])), vy=float(r.choice([0.0, 0.0, r.uniform(-1, 1)])),
                                    h=float(r.normal(0, 0.15)), L=float(r.uniform(0.6, 12)), W=float(r.uniform(0.6, 2.5)),
                                    last=self.t, body=-math.inf, sig=float(r.choice([0.05, 0.3, 1.0])), lost=0.0)
    self.next_id += 1

  def run(self, steps, count):
    r, z = self.rng, self.z
    edge = None
    for _ in range(steps):
      dt = float(r.choice([0.025, 0.05, 0.1, 0.35, 1.2, 4.0, 11.0], p=[0.55, 0.25, 0.14, 0.03, 0.015, 0.01, 0.005]))
      self.t += dt
      if r.random() < 0.002:
        self.t -= float(r.uniform(0.0, 0.1))              # a late picture
      if r.random() < 0.002:
        self.t = float(r.uniform(0.0, 50.0))              # the clock jumped
        z.restart(self.t)
        for u in self.users.values():
          u["last"], u["body"] = self.t, -math.inf
      if len(self.users) < 3 and r.random() < 0.03:
        self.spawn()
      tracks = []
      for i, u in list(self.users.items()):
        u["x"] += u["vx"] * min(dt, 0.5)
        u["y"] += u["vy"] * min(dt, 0.5)
        u["lost"] -= dt
        if r.random() < 0.01:
          u["lost"] = float(r.choice([0.2, 1.0, 3.0]))
        if u["lost"] <= 0:
          u["last"] = self.t
          if abs(u["y"]) < 2.2 and r.random() < 0.15:
            u["body"] = self.t
        if abs(u["x"]) > 30 or r.random() < 0.004:
          del self.users[i]
          if self.users and r.random() < 0.5:
            new = int(r.choice(list(self.users)))
            z.merged(i, new)
          continue
        if r.random() < 0.01:
          u["vx"] = float(r.choice([0.0, r.uniform(-8, 8)]))
        cov = np.diag([u["sig"] ** 2, u["sig"] ** 2, math.radians(10.0) ** 2])
        cov[0, 1] = cov[1, 0] = 0.3 * u["sig"] ** 2
        tracks.append(ZoneTrack(i, u["cls"], u["x"], u["y"], u["h"], u["L"], u["W"], cov, max(0.0, self.t - u["last"]),
                                float(r.choice([0.3, 0.9, 0.99])), u["body"]))
      cam = int(r.integers(2))
      u = r.random()
      if u < 0.45:                                        # a good look at the zone, or a part of it
        lo, hi = (0.0, math.pi) if r.random() < 0.7 else sorted(r.uniform(0, math.pi, 2))
        az = self.side * np.linspace(lo, hi, 90)
        z.view(self.t, origin=(1.0, self.side * 0.9), az=az, rng=np.full(90, float(r.choice([3.0, 30.0]))), cam=cam)
      elif u < 0.8:
        m = int(r.integers(0, 15))
        z.view(self.t, origin=(1.0, self.side * 0.9), az=self.side * r.uniform(-0.5, 3.5, m), rng=r.uniform(0, 30, m), cam=cam)
      if r.random() < 0.001:
        z.drop_camera(cam)
      if r.random() < 0.0005:
        z.set_zone(ZoneConfig(ego_front=float(r.uniform(2, 5)), ego_rear=-1.0, ego_half_width=float(r.uniform(0.7, 1.2))))
      if r.random() < 0.01:
        edge = random_edge(r)
      a = z.step(self.t, tracks, random_edge(r) if r.random() < 0.02 else edge, "calibration" if r.random() < 0.004 else None, copy=r.random() < 0.03)
      count[a.state, a.cause] = count.get((a.state, a.cause), 0) + 1


def test_long_random_sequences():
  count, total = {}, 0
  cfgs = [WorldConfig(), WorldConfig(), WorldConfig(no_lane=True), WorldConfig(latch_s=1.5, rel_s=0.1, clear_share=0.7, warmup_s=0.1)]
  for seed in range(8):
    World(1000 + seed, 1 if seed % 2 else -1, cfgs[seed // 2]).run(5000, count)
    total += 5000
  print(f"\nlong sequences: {total} steps, 0 differences; answers {sorted(count.items())}")
  assert total >= 40000
  for key in (("occupied", "vehicle"), ("occupied", "hold"), ("occupied", "noLane"), ("free", ""), ("unknown", "noEvidence"),
              ("unknown", "warmup"), ("unknown", "calibration")):
    assert count.get(key, 0) >= 20, (key, count)


# ------------------------------------------------------------------ the rules, on both
def held_car(side=1, cfg=None, x=0.0):
  """a warmed-up zone holding car 1 (seen beside us at t = 1.0, then no longer detected)."""
  z = Pair(side, cfg)
  warm(z)
  assert z.step(1.0, [car(1, x, side * 2.6)]).cause == "vehicle"
  return z


@pytest.mark.parametrize("side", [1, -1])
def test_unknown_until_something_was_seen(side):
  z = Pair(side)
  assert z.step(0.0).cause == "warmup"
  a = warm(z, 0.1, 2.0)
  assert (a.state, a.cause, a.probability, a.share) == ("unknown", "noEvidence", 0.0, 0.0)
  z.see_all(2.0)
  assert z.step(2.0).state == "free"
  assert z.step(3.5).state == "unknown"               # the evidence ages out
  assert z.step(3.6, reason="link").state == "unknown"


@pytest.mark.parametrize("side", [1, -1])
def test_hold_until_seen_empty(side):
  z = held_car(side)
  for t in (1.4, 2.0, 5.0):
    assert z.step(t).cause == "hold"
  z.see_all(5.0)
  assert z.step(5.0).state == "free"


def test_evidence_older_than_the_last_box_does_not_release():
  z = held_car()
  z.see_all(0.98)                                     # before the car's last box
  assert z.step(1.5).cause == "hold"


def test_release_asks_for_every_cell_whatever_the_edge_says():
  z = held_car()
  edge = NearEdge(True, 1.0, 0.0, -20.0, 20.0, 0.0, source="map")     # cells beyond 1 m from our side are behind it
  pts = z.py.cells
  near = pts[pts[:, 1] - 0.9 < 1.0]
  d = near - (1.0, 0.9)
  az, rng = np.arctan2(d[:, 1], d[:, 0]), np.hypot(d[:, 0], d[:, 1]) + 0.4
  z.view(1.5, az=az, rng=rng)
  a = z.step(1.5, edge=edge)
  assert a.cause == "hold" and a.share == 1.0 and a.narrow is False
  assert z.step(2.0, edge=edge).cause == "hold"
  z.see_all(2.1)
  assert z.step(2.1, edge=edge).state == "free"


def test_nothing_drivable_is_not_free():
  """an edge in front of every cell: there is nothing to have seen, so the answer is not `free`."""
  z = Pair(1)
  warm(z)
  z.see_all(1.0)
  a = z.step(1.0, edge=NearEdge(True, 0.3, 0.0, -20.0, 20.0, 0.0))
  assert (a.state, a.share) == ("unknown", 0.0)


def test_seen_empty_needs_clear_share_of_all_cells():
  for missing, state in ((3, "free"), (4, "occupied")):
    z = held_car()
    z.py.window.append((1.5, 0, np.arange(33) >= missing))     # the masks are set directly: which cells were seen is the whole input
    z.load()
    a = z.step(1.6)
    assert a.state == state, (missing, a)


@pytest.mark.parametrize("cap", [10.0, 2.0])
def test_latch_cap(cap):
  z = held_car(cfg=WorldConfig(latch_s=cap))
  assert z.step(1.0 + cap).cause == "hold"
  a = z.step(1.0 + cap + 0.01)
  assert (a.state, a.ids) == ("unknown", ())


def test_hold_survives_a_clock_restart_without_seeing_the_car_again():
  z = held_car()
  z.see_all(1.1)
  z.restart(500.0)
  assert z.step(500.0).cause == "warmup"
  a = z.step(501.0)
  assert (a.state, a.cause, a.ids) == ("occupied", "hold", (1,))
  assert z.step(509.9).cause == "hold"                  # counted from the new time
  assert z.step(510.1).state == "unknown"


def test_restart_clears_evidence_and_the_release_timer():
  z = held_car()
  z.step(1.1, [car(1, 30.0)])                           # tracked elsewhere: released at 1.1
  z.see_all(1.2)
  z.restart(1.15)
  warm(z, 1.15, 1.6, 0.1)
  a = z.step(1.7)
  assert (a.state, a.cause, a.share) == ("unknown", "noEvidence", 0.0)


def test_tracked_elsewhere_releases_after_rel_s():
  z = held_car()
  assert z.step(1.2, [car(1, 30.0)]).cause == "hold"
  assert z.step(1.49, [car(1, 30.0)]).cause == "hold"
  assert z.step(1.51, [car(1, 30.0)]).state == "unknown"


def test_a_stale_prediction_elsewhere_does_not_release():
  z = held_car()
  assert z.step(2.0, [car(1, 30.0, age=1.0)]).cause == "hold"


def test_seen_only_on_our_body_renews_the_hold_and_blocks_seen_empty():
  z = held_car()
  for t in np.arange(1.4, 14.0, 0.2):
    z.see_all(float(t))
    a = z.step(float(t), [car(1, 0.0, 2.6, age=float(t) - 1.0, t_body=float(t) - 0.1)])
    assert (a.state, a.cause) == ("occupied", "hold"), t       # also beyond latch_s after the last clear box
  z.see_all(16.0)
  assert z.step(16.0).state == "free"


def test_on_body_box_does_not_start_a_hold_outside_the_zone():
  z = Pair(1)
  warm(z)
  a = z.step(1.0, [car(1, 30.0, age=5.0, t_body=1.0)])
  assert a.ids == () and a.state == "unknown"


@pytest.mark.parametrize("cls", [0, 1, 2, 4])
def test_standing_vehicle_is_never_ignored(cls):
  z = Pair(1)
  warm(z)
  for t in np.arange(1.0, 40.0, 0.5):
    z.see_all(float(t))
    assert z.step(float(t), [car(7, 0.0, 2.6, cls=cls)]).cause == "vehicle"
  assert z.step(41.0).cause == "hold"


def test_person_class_counts_only_while_seen():
  z = Pair(1)
  warm(z)
  assert z.step(1.0, [car(1, 0.0, 2.6, cls=3, L=0.6, W=0.6)]).cause == "vehicle"
  assert z.step(1.2).cause == "hold"                     # rel_s only
  a = z.step(1.4)
  assert a.state == "unknown" and a.ids == ()


def test_merged_track_keeps_the_hold():
  z = held_car()
  z.merged(1, 9)
  a = z.step(2.0, [car(9, 30.0, age=1.0)])
  assert (a.cause, a.ids) == ("hold", (9,))
  z.merged(9, 9)
  assert z.step(2.1).ids == (9,)


def test_no_lane_is_off_by_default_and_steady_when_on():
  edge = NearEdge(True, 1.0, 0.05, -2.0, 3.0, 0.0, source="slot")
  for on in (False, True):
    z = Pair(1, WorldConfig(no_lane=on))
    for t in np.arange(0.0, 3.0, 0.1):
      a = z.step(float(t), edge=edge)
    assert (a.cause == "noLane") == on
    a = z.step(3.3, edge=edge)                           # a drop-out longer than edge_drop_s starts the second again
    assert a.cause != "noLane"


@pytest.mark.parametrize("seed", [0, 1, 2])
def test_right_is_the_mirror_of_left(seed):
  rng = np.random.default_rng(seed)
  left, right = Pair(1), Pair(-1)
  t = 0.0
  states = set()
  for _ in range(1500):
    t += float(rng.choice([0.05, 0.1, 1.5], p=[0.6, 0.38, 0.02]))
    tracks = [random_track(rng, i, 1, t) for i in range(int(rng.integers(0, 3)))]
    m = np.diag([1.0, -1.0, -1.0])
    with np.errstate(invalid="ignore"):
      mirrored = [dataclasses.replace(k, y=-k.y, heading=-k.heading, cov=m @ k.cov @ m) for k in tracks]
    az = np.linspace(0.0, math.pi, 60) if rng.random() < 0.4 else rng.uniform(0, 3, 5)
    left.view(t, origin=(1.0, 0.9), az=az, rng=np.full(len(az), 30.0))
    right.view(t, origin=(1.0, -0.9), az=-az, rng=np.full(len(az), 30.0))
    with np.errstate(invalid="ignore", over="ignore"):
      a, b = left.step(t, tracks), right.step(t, mirrored)
    assert (a.state, a.cause, a.ids, a.share, a.probability) == (b.state, b.cause, b.ids, b.share, b.probability)
    states.add(a.state)
  assert states == {"unknown", "free", "occupied"}


def test_order_of_the_answer():
  """external reason, warm-up, vehicle, hold, noLane, free, unknown: each one wins over all that follow."""
  edge = NearEdge(True, 1.0, 0.0, -20.0, 20.0, 0.0, source="slot")
  z = Pair(1, WorldConfig(no_lane=True, edge_no_lane_steady_s=0.0))
  z.see_all(0.0)
  assert z.step(0.0, [car()], edge, "link").cause == "link"
  assert z.step(0.1, [car()], edge).cause == "warmup"
  assert z.step(1.0, [car()], edge).cause == "vehicle"
  assert z.step(1.1, edge=edge).cause == "hold"
  z.see_all(1.2)
  assert z.step(1.2, edge=edge).cause == "noLane"
  z.see_all(1.3)
  assert z.step(1.3).state == "free"
  assert z.step(9.0).cause == "noEvidence"


def test_time_gaps():
  z = held_car()
  z.see_all(1.1)
  a = z.step(8.0)                                      # a gap: the old evidence is gone, the hold is not
  assert (a.cause, a.share) == ("hold", 0.0)
  assert z.step(30.0).state == "unknown"                # past the cap
  z = Pair(1)
  z.see_all(0.0)
  assert z.step(0.0).cause == "warmup"
  assert z.step(100.0).state == "unknown"


# ------------------------------------------------------------------ speed
@pytest.mark.parametrize("ntracks,npoints", [(3, 350), (8, 1500), (16, 2300), (19, 4000)])
def test_bench(ntracks, npoints):
  rng = np.random.default_rng(11)
  cv = cfg_values(WorldConfig())
  h = native("new")(1, zone_values(ZCFG), cv)
  tracks = [car(i, float(rng.uniform(-9, 8)), float(rng.uniform(1.5, 6.0))) for i in range(ntracks)]
  az, r = rng.uniform(-0.3, 3.4, npoints), rng.uniform(2, 40, npoints)
  # the heavy case for the seen-empty cells: rays that never reach the outer row, so no cell of it is ever done
  worst = np.minimum(r, 2.5)
  ids, cls, vals = track_arrays(tracks)
  for name, rr in (("usual", r), ("unseen", worst)):
    view = (D * 1)()
    ns = native("bench")(h, 200, arr(D, (1.0, 0.9)), npoints, arr(D, az), arr(D, rr), ntracks, ids, cls, vals, edge_values(None), view)
    print(f"\nbench {name}: {ntracks} tracks, {npoints} rays: {ns / 1000:.1f} us per picture and side, of which cells {view[0] / 1000:.1f} us")
  native("free")(h)
  t0 = time.perf_counter()
  py = SideZone(1, ZCFG, WorldConfig(), rules=ZoneRules.as_ported())
  for i in range(20):
    py.add_view(i * 0.025, (1.0, 0.9), az, r, 0)
    py.step(i * 0.025, tracks)
  print(f"reference: {(time.perf_counter() - t0) / 20 * 1000:.2f} ms")
