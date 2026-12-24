"""MEASUREMENTS of the per-frame path (run with -s; each prints one MEASURE line).  The asserts are loose sanity limits, not budgets: the numbers are the result.

  frame / tick time at the worst track count of the scene, per core;
  verdict at every frame's own time, strict order against jittered arrival and late bursts, several thousand samples, per core;
  refusals by reason."""
import random
import time
from dataclasses import replace

import numpy as np
import pytest

from openpilot.starpilot.sidepod.tests import test_track_frame_path as FP
from openpilot.starpilot.sidepod.tests import test_track_invariance as I
from openpilot.starpilot.sidepod.tests import test_track_scene as S
from openpilot.starpilot.sidepod.tests import test_track_timing_requirements as R
from openpilot.starpilot.sidepod.track.zone import ZoneConfig

N_LONG = 300


def long_frames(n_cyc=N_LONG, extra='12'):
  return FP.all_frames(extra, 'rcar', n_cyc)


def orders(fr, seed):
  rnd = random.Random(seed)
  strict = [(f.t + 0.02, f) for f in fr]
  jit = R.monotone([(0, f) for f in fr], lambda f: rnd.uniform(0.0, 0.09))
  # late bursts: every 2 s one pod's frames of 100 ms are held and delivered together 130 ms after the first of them
  held = {}

  def burst(f):
    k = int(f.t / 2.0)
    if S.SIDE_OF[f.cam] == ('left' if k % 2 == 0 else 'right') and (f.t % 2.0) < 0.1:
      held.setdefault(k, f.t)
      return held[k] + 0.13 - f.t
    return 0.02
  bur = R.monotone([(0, f) for f in fr], burst)
  return {'strict': strict, 'jitter': jit, 'burst': bur}


def verdicts(core, events, n_cyc):
  tr = R.make(core)
  for k in range(n_cyc):
    tr.add_ego(I.ego_for(k))
  per_frame, tf, tt, to = {}, [], [], []
  for a, f in sorted(events, key=lambda e: (e[0], e[1].t)):
    t0 = time.perf_counter()
    r = tr.frame(f, a)
    t1 = time.perf_counter()
    tr.tick(a)
    t2 = time.perf_counter()
    tf.append((t1 - t0) * 1e3)
    if r.accepted and r.oos:
      to.append((t1 - t0) * 1e3)
    tt.append((t2 - t1) * 1e3)
    if r.accepted:
      per_frame[(f.cam, round(f.t, 4))] = (r.zone.state, r.zone.unknown_reason)
  return tr, per_frame, tf, tt, to


@pytest.mark.parametrize('core', R.CORES)
def test_measure_time_and_verdict_history(core):
  n_cyc = N_LONG if core == 'native' else 60
  fr = long_frames(n_cyc)
  res = {}
  for name, ev in orders(fr, 3).items():
    tr, pf, tf, tt, to = verdicts(core, ev, n_cyc)
    res[name] = (tr, pf, tf, tt, to)
  ref = res['strict'][1]
  q = lambda v, p: float(np.percentile(v, p))
  allf = [x for r in res.values() for x in r[2]]
  allt = [x for r in res.values() for x in r[3]]
  print(f"MEASURE {core} core, {len(allf)} frames over 3 orders: frame mean {np.mean(allf):.3f} ms p99 {q(allf, 99):.3f} ms max {max(allf):.3f} ms; "
        f"tick mean {np.mean(allt):.4f} ms p99 {q(allt, 99):.3f} ms max {max(allt):.3f} ms")
  alo = [x for r in res.values() for x in r[4]]
  print(f"MEASURE {core} late frames (replay), {len(alo)}: mean {np.mean(alo):.3f} ms p99 {q(alo, 99):.3f} ms max {max(alo):.3f} ms; "
        f"in-order frames mean {np.mean([x for r in res.values() for x in r[2]][:200]):.3f} ms")
  for name in ('jitter', 'burst'):
    tr, pf = res[name][0], res[name][1]
    print(f"MEASURE {core} {name} replay counters {tr.replay}")
    keys = ref.keys() & pf.keys()
    diff = sum(1 for k in keys if ref[k] != pf[k])
    unsafe = sum(1 for k in keys if ref[k][0] == 'occupied' and pf[k][0] == 'free')
    toward = sum(1 for k in keys if ref[k][0] == 'free' and pf[k][0] == 'occupied')
    print(f"MEASURE {core} verdict at each frame's own time, {name} vs strict: {diff} differences of {len(keys)} samples "
          f"({unsafe} occupied->free, {toward} free->occupied); frames out of sequence {tr.oos_frames}; refused {({k: v for k, v in tr.refused_by.items() if v})}")
  assert q(allf, 99) < 500.0


def car_inside(sc, side, t, margin=0.0):
  """ground truth: a car of the scene reaches into the zone (more than `margin` m) of `side` at time t (the car F, placed ON the zone edge to sit at the
  decision threshold, does not count; all others drive well inside the zone's width)."""
  cfg = ZoneConfig()
  x0, x1, _ = cfg.bsz(1 if side == 'left' else -1)
  for c in (sc.lc[:4] if side == 'left' else sc.rc):
    if isinstance(c, I.Active) and not c.t0 <= t < c.t1:
      continue
    if t >= c.ts and min(c.rel_x(t) + c.length / 2, x1) - max(c.rel_x(t) - c.length / 2, x0) > margin:
      return True
  return False


@pytest.mark.parametrize('core', R.CORES)
def test_the_arrival_order_never_frees_a_side_with_a_car_in_it(core):
  n_cyc = N_LONG if core == 'native' else 60
  fr = long_frames(n_cyc)
  sc = I.Scene(12, 'rcar', I.Y_THR)
  seeds = range(1, 13) if core == 'native' else (3, 8)
  ref, counts, checked = None, {}, 0
  for seed in seeds:
    ev = orders(fr, seed)
    if ref is None:
      ref = verdicts(core, ev['strict'], n_cyc)[1]
    for name in ('jitter', 'burst'):
      pf = verdicts(core, ev[name], n_cyc)[1]
      inside = [k for k in ref.keys() & pf.keys() if car_inside(sc, S.SIDE_OF[k[0]], k[1])]
      checked += len(inside)
      n = sum(1 for k in inside if ref[k][0] == 'occupied' and pf[k][0] == 'free')
      if n:
        counts[(seed, name)] = n
  print(f"MEASURE {core} samples with a car inside {checked}, occupied->free by arrival order {counts}")
  assert checked > 1000 and not counts, counts
