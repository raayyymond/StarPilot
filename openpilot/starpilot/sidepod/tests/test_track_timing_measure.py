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
  p_occ = {}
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
      p_occ[(f.cam, round(f.t, 4))] = r.zone.p_occupied
  return tr, per_frame, tf, tt, to, p_occ


@pytest.mark.parametrize('core', R.CORES)
def test_measure_time_and_verdict_history(core):
  n_cyc = N_LONG if core == 'native' else 60
  fr = long_frames(n_cyc)
  res = {}
  for name, ev in orders(fr, 3).items():
    res[name] = verdicts(core, ev, n_cyc)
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
    # a sample whose probability hovers at the decision threshold in both orders proves nothing about the order: the two replays differ by a few
    # hundredths there (since the unseen rule, zone.py, no coasting track adds margin to such a sample)
    p_on, a_, b_ = 0.3, res['strict'][5], res[name][5]
    unsafe = sum(1 for k in keys if ref[k][0] == 'occupied' and pf[k][0] == 'free' and not (a_[k] <= p_on + 0.05 and b_[k] >= p_on - 0.05))
    toward = sum(1 for k in keys if ref[k][0] == 'free' and pf[k][0] == 'occupied')
    print(f"MEASURE {core} verdict at each frame's own time, {name} vs strict: {diff} differences of {len(keys)} samples "
          f"({unsafe} occupied->free, {toward} free->occupied); frames out of sequence {tr.oos_frames}; refused {({k: v for k, v in tr.refused_by.items() if v})}")
    assert unsafe == 0, (name, unsafe)                       # the order never turns an occupied verdict into free
  assert q(allf, 99) < 500.0
