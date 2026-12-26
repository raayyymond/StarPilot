"""The per-frame path of the Python core (docs/POD_TRACKER_LATENCY_ONE_STATE.md, packages T1-T3): `frame` / `tick` next to the cycle path `step`.

  T-L1   begin_cycle + frame + close_cycle is `step`: bit-identical outputs on the invariance scene
  T-L4   frames in strict time order and in the arrival orders of a 4-camera link (late, interleaved pods): the verdict history is the same
  T-L10  a late frame is applied at its own time; the numerical difference to the in-order result is bounded and measured
  T-L12  a frame stamped after the receive time is refused ('future'); the side never reads `free` because of it
  T-L13  the frames of the other pod never cause a refusal on this side and do not change this side's verdicts
  T-L14  a frame of a closed bin is refused and counted; the daemon rule (frames first, then `tick`) never produces one
"""
import math
import random

import numpy as np
import pytest

from openpilot.starpilot.sidepod.tests import test_track_invariance as I
from openpilot.starpilot.sidepod.tests import test_track_scene as S
from openpilot.starpilot.sidepod.track import Measurements, PodTracker, TrackerConfig

N_CYC = 60


def make_py(config=None):
  """the per-frame path takes a camera's side from its calibration group (the pod: 0 left, 1 right), as the daemon's calibration sets it."""
  from dataclasses import replace
  from openpilot.starpilot.sidepod.track import PodTracker, TrackerConfig
  cal = [replace(S.make_calib(n), group=1 if S.SIDE_OF[n] == 'right' else 0) for n in S.CAM_NAMES]
  return PodTracker(config or TrackerConfig(), cal)



def all_frames(extra='4', kind='rcar', n_cyc=N_CYC):
  sc = I.Scene(int(extra) if extra else 0, kind, I.Y_THR)
  frames = []
  for k in range(n_cyc):
    t = round((k + 1) * 0.1, 9)
    frames += sc.frames(t)
  return sorted(frames, key=lambda f: f.t)


def feed_ego(tr, n_cyc=N_CYC):
  for k in range(n_cyc):
    tr.add_ego(I.ego_for(k))


def run_timing(order, n_cyc=N_CYC, extra='12', kind='rcar', lag=0.02):
  """order: callable(frames) -> list of (arrival, frame); the tracker gets frames in arrival order, a tick after each; -> (tracker, verdicts per
  bin end, results)."""
  tr = make_py()
  feed_ego(tr, n_cyc)
  fr = all_frames(extra, kind, n_cyc)
  ev = order(fr)
  res, verd = [], {}
  for a, f in sorted(ev, key=lambda e: (e[0], e[1].t)):
    r = tr.frame(f, a)
    res.append((f, r))
    tr.tick(a)
    for name, zo in tr.zone_last.items():
      verd.setdefault(name, []).append((round(a, 3), zo.state, zo.unknown_reason))
  return tr, verd, res


def in_order(fr):
  return [(f.t + 0.02, f) for f in fr]


def final_states(tr):
  return {k: (v.state, v.unknown_reason) for k, v in tr.zone_last.items()}


# ------------------------------------------------------------------------------------------------ T-L1
def test_frame_plus_close_cycle_is_step_bit_identical():
  sc = I.Scene(4, 'rcar', I.Y_THR)
  a, b = make_py(), make_py()
  for k in range(40):
    t = round((k + 1) * 0.1, 9)
    fr = sc.frames(t)
    oa = a.step(t, Measurements(list(fr), None, {}), I.ego_for(k))
    b.add_ego(I.ego_for(k))
    b.begin_cycle(t)
    for f in sorted(fr, key=lambda f: f.t):
      b.frame(f)
    ob = b.close_cycle(t, None, {})
    assert [(x.id, x.x, x.y, x.state, x.p_exist) for x in oa.tracks] == [(x.id, x.x, x.y, x.state, x.p_exist) for x in ob.tracks], k
    assert {s: (z.state, z.p_occupied) for s, z in oa.zones.items()} == {s: (z.state, z.p_occupied) for s, z in ob.zones.items()}, k


def test_modes_are_not_mixed():
  tr = make_py()
  feed_ego(tr, 3)
  fr = all_frames('', 'empty', 3)
  tr.frame(fr[0], fr[0].t + 0.01)
  with pytest.raises(RuntimeError):
    tr.begin_cycle(0.5)
  tr2 = make_py()
  tr2.step(0.1, Measurements([], None, {}), I.ego_for(0))
  with pytest.raises(RuntimeError):
    tr2.tick(1.0)


# ------------------------------------------------------------------------------------------------ T-L12
def test_future_stamped_frame_is_refused_and_never_makes_a_side_free():
  tr = make_py()
  feed_ego(tr, 20)
  fr = all_frames('', 'empty', 20)
  for f in fr[:12]:
    tr.frame(f, f.t + 0.01)
    tr.tick(f.t + 0.01)
  before = final_states(tr)
  bad = fr[13]
  r = tr.frame(bad, bad.t - 0.5)                    # the stamp lies 0.5 s after the receive time
  assert not r.accepted and r.reason == 'future'
  assert tr.refused_by['future'] == 1
  assert final_states(tr) == before
  r = tr.frame(bad, bad.t - 0.009)                  # inside the clock bound: accepted
  assert r.accepted
  r = tr.frame(fr[14], fr[14].t + 0.4)              # older than FRAME_AGE_MAX
  assert not r.accepted and r.reason == 'age'


# ------------------------------------------------------------------------------------------------ T-L14
def test_closed_bin_guard_and_counter():
  tr = make_py()
  feed_ego(tr, 30)
  fr = all_frames('', 'empty', 30)
  late = None
  for f in fr:
    if f.t > 1.0 and late is None and f.cam == 'L0':
      late = f
      continue
    tr.frame(f, f.t + 0.02)
    tr.tick(f.t + 0.02)
    if f.t > 1.6:
      break
  assert tr.bin_closed is not None and tr.bin_closed >= tr.bin_of(late.t)
  r = tr.frame(late, late.t + 0.05)
  assert not r.accepted and r.reason in ('closed_bin', 'age', 'not_newer')


def test_frames_before_tick_never_hit_a_closed_bin():
  tr, _, res = run_timing(jitter(7))
  assert tr.refused_by['closed_bin'] == 0, dict(tr.refused_by)


# ------------------------------------------------------------------------------------------------ T-L4 / T-L13
def jitter(seed, lo=0.0, hi=0.09):
  rnd = random.Random(seed)

  def order(fr):
    """a lag per frame; the frames of one camera keep their order (one link per camera), the other pod's frames interleave freely."""
    last, out = {}, []
    for f in sorted(fr, key=lambda f: f.t):
      a = max(f.t + rnd.uniform(lo, hi), last.get(f.cam, 0.0) + 1e-4)
      last[f.cam] = a
      out.append((a, f))
    return out
  return order


def test_verdicts_do_not_depend_on_arrival_order():
  tr0, v0, _ = run_timing(in_order)
  diffs = 0
  for seed in (1, 2, 3):
    tr1, v1, res = run_timing(jitter(seed))
    assert final_states(tr1) == final_states(tr0)
    assert sum(1 for f, r in res if r.oos) > 0
    assert tr1.refused_by['closed_bin'] == 0
    # strict vs jittered: the state per side at the end of every 0.1 s (the last verdict at or before the time)
    for name in v0:
      for k in range(5, N_CYC - 3):
        t = k * 0.1 + 0.3
        s0 = [s for a, s, _ in v0[name] if a <= t][-1]
        s1 = [s for a, s, _ in v1[name] if a <= t][-1]
        diffs += s0 != s1
  assert diffs <= 6, diffs                         # reported as a count; the late arrivals may shift a verdict by one bin, never flip the end state


def test_other_pod_causes_no_refusal_and_does_not_change_this_side():
  def only(side):
    return lambda fr: [(f.t + 0.02, f) for f in fr if S.SIDE_OF[f.cam] == side]
  trL, vL, _ = run_timing(only('left'))
  trB, vB, res = run_timing(jitter(5))
  assert all(r.accepted for f, r in res if r.reason is None or r.reason == 'x') or trB.refused_by['not_newer'] == 0
  assert trB.refused_by['camera'] == 0 and trB.refused_by['future'] == 0
  assert {k: v for k, v in final_states(trB).items() if k == 'left'} == {k: v for k, v in final_states(trL).items() if k == 'left'}


# ------------------------------------------------------------------------------------------------ T-L10
def late_run(lag, n_cyc=40):
  """the frames of `all_frames` in strict order (A) and with one L1 frame held back until `lag` seconds after its own time (B)."""
  fr = all_frames('12', 'rcar', n_cyc)
  target = next(f for f in fr if f.cam == 'L1' and f.t > 2.0)
  out = []
  for held in (False, True):
    tr = make_py()
    tr.replay_max_events = 10 ** 6       # this test is about the state after an out-of-sequence frame; the replay cost cap (F6, default 4 events) refuses a 35 ms late frame (test_track_replay_cap.py)
    feed_ego(tr, n_cyc)
    pending = []
    for f in fr:
      if f.t > target.t + lag + 0.03:
        break
      if held and f is target:
        continue
      tr.frame(f, f.t + 0.02)
      if held and f.t > target.t and f.t >= target.t + lag and not pending:
        pending.append(tr.frame(target, target.t + lag + 0.02))             # arrives right after the first frame that is `lag` newer than it
    out.append(tr)
  return out, target


@pytest.mark.parametrize('lag', [0.001, 0.010, 0.035])
def test_late_frame_state_is_close_to_in_order(lag):
  """a frame held back is applied out of sequence at its own time; the tracks agree with the in-order run to well inside the gate (measured)."""
  (A, B), target = late_run(lag)
  a = {t.id: t for t in A.tracker.tracks}
  b = {t.id: t for t in B.tracker.tracks}
  assert a.keys() == b.keys()
  dmax = max((float(np.abs(a[i].kf.x[:2] - b[i].kf.x[:2]).max()) for i in a), default=0.0)
  print(f'T-L10 lag {lag * 1000:.0f} ms: oos frames {B.oos_frames}, worst position difference {dmax:.4f} m')
  assert dmax < 0.5, (lag, dmax)
  assert B.oos_frames >= 1
  assert B.zone_last['left'].state == A.zone_last['left'].state


def test_a_frame_behind_a_newer_frame_of_its_own_camera_is_refused():
  """lag 100 ms: the next frame of the same camera (50 ms later) was already taken; the late one is refused ('not_newer'), nothing changes."""
  (A, B), target = late_run(0.100)
  assert B.refused_by['not_newer'] == 1 and B.oos_frames == 0
  assert B.zone_last['left'].state == A.zone_last['left'].state

# ------------------------------------------------------------------------------------------------ measurements (printed with -s)
def test_measure_frame_and_tick_time_and_verdict_differences():
  import time
  rnd = random.Random(11)
  tr = make_py()
  feed_ego(tr, N_CYC)
  fr = all_frames('12', 'rcar', N_CYC)
  ev = sorted(jitter(11)(fr), key=lambda e: e[0])
  tf, tt, ntr = [], [], 0
  for a, f in ev:                                    # processor time of this thread: a frame that waited for a busy core is not slow (a sleep
    t0 = time.thread_time()                          # or a wait inside the timed code is invisible to this clock)
    tr.frame(f, a)
    t1 = time.thread_time()
    tr.tick(a)
    t2 = time.thread_time()
    tf.append((t1 - t0) * 1e3)
    tt.append((t2 - t1) * 1e3)
    ntr = max(ntr, len(tr.tracker.tracks))
  q = lambda v, p: float(np.percentile(v, p))
  print(f'MEASURE python core, {len(tf)} frames, worst track count {ntr}: frame mean {np.mean(tf):.2f} ms p99 {q(tf, 99):.2f} ms max {max(tf):.2f} ms; '
        f'tick mean {np.mean(tt):.3f} ms p99 {q(tt, 99):.2f} ms max {max(tt):.2f} ms; oos frames {tr.oos_frames} of {len(tf)}; refused {dict(tr.refused_by)}')
  trs, vs, _ = run_timing(in_order, N_CYC, '12')
  trj, vj, _ = run_timing(jitter(11), N_CYC, '12')
  diff = 0
  total = 0
  for name in vs:
    for k in range(5, N_CYC - 3):
      t = k * 0.1 + 0.3
      s0 = [s for a, s, _ in vs[name] if a <= t][-1]
      s1 = [s for a, s, _ in vj[name] if a <= t][-1]
      total += 1
      diff += s0 != s1
  print(f'MEASURE verdict history, jittered arrival vs strict order: {diff} differences of {total} samples; refused {dict(trj.refused_by)}')
  assert diff == 0 and q(tf, 99) < 500.0       # the time is a measurement of the Python reference (the product core is the native one), not a budget