"""EXACT out-of-sequence handling by replay (method chosen by the orchestrator, not the designer's text, not owner-approved): a frame older than the
tracker's time must give the state that in-order processing of the same events gives.  The reference of every test is the SAME event stream with each late
frame moved to the position it has in time order (before the first frame that is newer than it), ticks left where they are.  States compared: every track
(point and rectangle state, covariances, existence), the lane and edge boundaries, the verdicts; ids compared separately (a track already published keeps
its id; a track started by a late frame gets a fresh one, so tracks are matched by position)."""
import random

import numpy as np
import pytest

from openpilot.starpilot.sidepod.tests import test_track_invariance as I
from openpilot.starpilot.sidepod.tests import test_track_scene as S
from openpilot.starpilot.sidepod.tests import test_track_timing_requirements as R

CORES = R.CORES
N_CYC = 25


def frames(n_cyc=N_CYC, extra='4', kind='rcar'):
  sc = I.Scene(int(extra), kind, I.Y_THR)
  out = []
  for k in range(n_cyc):
    out += sc.frames(round((k + 1) * 0.1, 9))
  return sorted(out, key=lambda f: f.t)


def with_ticks(arrivals):
  """[(arrival, frame)] -> events: every frame followed by a tick at its arrival time (the daemon's rule: frames first, then the slow path)."""
  ev = []
  for a, f in sorted(arrivals, key=lambda e: (e[0], e[1].t)):
    ev.append(('f', a, f))
    ev.append(('t', a, None))
  return ev


def in_time_order(events):
  """the reference stream: every frame that arrives after a newer frame of the stream moves to just before the first newer frame it is older than."""
  out = []
  for e in events:
    if e[0] == 'f':
      pos = next((i for i, x in enumerate(out) if x[0] == 'f' and x[2].t > e[2].t), len(out))
      out.insert(pos, e)
    else:
      out.append(e)
  return out


def run_events(core, events, n_cyc=N_CYC, use_now=True):
  tr = R.make(core)
  tr.replay_max_events = 10 ** 6      # these tests are about the EXACTNESS of a replay of any length: the cost cap (replay_max_events, default 4) is off here
  for k in range(n_cyc):
    tr.add_ego(I.ego_for(k))
  res = []
  for kind, a, f in events:
    if kind == 'f':
      res.append((f, tr.frame(f, a if use_now else None)))
    else:
      tr.tick(a)
  return tr, res


def state_of(tr):
  o = tr.snapshot()
  trk = sorted(o.tracks, key=lambda t: (round(float(t.x), 6), round(float(t.y), 6)))
  rows = [np.concatenate([np.ravel([t.x, t.y, t.heading, t.length, t.width, t.speed, t.p_exist, t.age, t.hits, t.miss]), np.ravel(t.point), np.ravel(t.point_cov),
                          np.ravel(t.cov)]) for t in trk]
  lanes = [np.concatenate([b.y, b.var]) for b in o.lanes + o.edges]
  zones = {k: (z.state, z.unknown_reason, round(z.p_occupied, 9)) for k, z in o.zones.items()}
  return dict(n=len(trk), rows=rows, lanes=lanes, zones=zones, classes=[t.cls for t in trk])


def assert_same(a, b, what, tol=1e-10):
  assert a['n'] == b['n'], (what, a['n'], b['n'])
  assert a['classes'] == b['classes'], what
  assert a['zones'] == b['zones'], (what, a['zones'], b['zones'])
  worst = 0.0
  for x, y in zip(a['rows'] + a['lanes'], b['rows'] + b['lanes'], strict=True):
    assert x.shape == y.shape, what
    worst = max(worst, float(np.max(np.abs(x - y) / np.maximum(1.0, np.abs(y)), initial=0.0)))
  print(f'REPLAY {what}: {a["n"]} tracks, worst relative difference to in-order {worst:.2e}')
  assert worst <= tol, (what, worst)


def jitter(fr, seed, hi=0.09, cams=None):
  rnd = random.Random(seed)
  return R.monotone([(0, f) for f in fr], lambda f: 0.02 + (rnd.uniform(0.0, hi) if cams is None or f.cam in cams else 0.0))


@pytest.mark.parametrize('core', CORES)
@pytest.mark.parametrize('seed', [1, 2])
def test_jitter_gives_the_state_of_time_order(core, seed):
  ev = with_ticks(jitter(frames(), seed))
  tr, res = run_events(core, ev)
  ref, _ = run_events(core, in_time_order(ev))
  assert tr.oos_frames > 20
  assert not [r for _, r in res if not r.accepted], tr.refused_by
  assert_same(state_of(tr), state_of(ref), f'{core} jitter {seed} ({tr.oos_frames} frames out of sequence)')


@pytest.mark.parametrize('core', CORES)
def test_late_frame_that_starts_a_track(core):
  """all frames of L1 are late by 80 ms: the tracks only L1 sees are started by late frames; ids published before stay."""
  fr = frames(20, '4')
  ev = with_ticks(R.monotone([(0, f) for f in fr], lambda f: 0.02 + (0.08 if f.cam == 'L1' else 0.0)))
  tr = R.make(core)
  tr.replay_max_events = 10 ** 6      # exactness of any replay length: the cost cap (default 4 events) is off here
  for k in range(20):
    tr.add_ego(I.ego_for(k))
  seen, born_late = {}, 0
  for kind, a, f in ev:
    if kind == 'f':
      n0 = len(tr.snapshot().tracks) if tr.t_prev is not None else 0
      r = tr.frame(f, a)
      if r.oos and tr.snapshot() is not None and len(tr.snapshot().tracks) > n0:
        born_late += 1
      o = tr.snapshot()
      for t in (o.tracks if o else []):
        if t.state == 'confirmed':
          seen.setdefault(t.id, (t.cls))
    else:
      tr.tick(a)
  final = {t.id for t in tr.snapshot().tracks}
  assert born_late >= 1, 'the scene must have a track started by a late frame'
  assert all(i in final for i in seen), (sorted(seen), sorted(final))      # nothing published disappeared or changed id
  ref, _ = run_events(core, in_time_order(ev), 20)
  assert_same(state_of(tr), state_of(ref), f'{core} track started by a late frame')


@pytest.mark.parametrize('core', CORES)
def test_slow_path_deletion_and_late_frames(core):
  """the cars are gone from 1.2 s on except for what L1 sees (its frames are late and arrive after the closes that already aged the tracks)."""
  from dataclasses import replace
  fr = [replace(f, detections=[]) if (f.t > 1.2 and f.cam != 'L1') else f for f in frames(25, '4')]
  ev = with_ticks(R.monotone([(0, f) for f in fr], lambda f: 0.02 + (0.09 if f.cam == 'L1' else 0.0)))
  tr, res = run_events(core, ev)
  ref, _ = run_events(core, in_time_order(ev))
  assert tr.oos_frames > 5
  assert_same(state_of(tr), state_of(ref), f'{core} slow path with late frames')


@pytest.mark.parametrize('core', CORES)
def test_two_late_frames_in_a_row(core):
  fr = frames(15, '4')
  held = [f for f in fr if f.cam == 'L1' and 1.0 <= f.t < 1.1]
  assert len(held) == 2
  arr = [(f.t + 0.02, f) for f in fr if f not in held] + [(held[0].t + 0.11, held[0]), (held[1].t + 0.0601, held[1])]
  ev = with_ticks(arr)
  tr, res = run_events(core, ev, 15)
  ref, _ = run_events(core, in_time_order(ev), 15)
  assert tr.oos_frames >= 2 and all(r.accepted for _, r in res)
  assert_same(state_of(tr), state_of(ref), f'{core} two late frames')


@pytest.mark.parametrize('core', CORES)
def test_late_frame_of_the_other_pod_while_this_pods_bin_closes(core):
  fr = frames(20, '4')
  late = next(f for f in fr if f.cam == 'R0' and 1.25 <= f.t < 1.3)
  ev = []
  for f in fr:
    if f is late or f.t > 1.31:
      continue
    ev += [('f', f.t + 0.02, f)]
  ev.append(('t', 1.41, None))                # closes the bins up to 1.2 s: the left pod's, and the verdict of the silent right side
  ev.append(('f', 1.43, late))                # the right pod's frame (1.25 s) arrives after that close, behind frames up to 1.3 s
  ev.append(('t', 1.43, None))
  tr, res = run_events(core, ev, 20)
  r = res[-1][1]
  assert r.accepted and r.oos, (r.reason, tr.refused_by)
  ref, _ = run_events(core, in_time_order(ev), 20)
  assert_same(state_of(tr), state_of(ref), f'{core} other pod late across a close')


@pytest.mark.parametrize('core', CORES)
def test_frame_older_than_the_log_is_refused_with_its_reason(core):
  fr = frames(15, '4')
  silent = [f for f in fr if f.cam == 'L1']
  ev = [('f', f.t + 0.02, f) for f in fr if f.cam != 'L1']
  tr, _ = run_events(core, ev, 15, use_now=True)
  old = next(f for f in silent if 0.3 < f.t < 0.5)
  ok = next(f for f in silent if f.t > tr.t_prev - 0.15)
  r = tr.frame(old, None)
  assert not r.accepted and r.reason == 'ring', (r.reason, tr.t_prev)
  assert tr.refused_by['ring'] == 1
  r = tr.frame(ok, None)
  assert r.accepted and r.oos
