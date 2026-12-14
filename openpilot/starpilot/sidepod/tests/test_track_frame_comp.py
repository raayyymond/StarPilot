"""Delay compensation on the per-frame path (docs/POD_TRACKER_LATENCY_ONE_STATE.md rev 3, 2.8 with 2.3-2.5; merge of the compensation with the per-frame
timing).  The prediction of the output is OUTPUT ONLY: it is made on copies when a snapshot is taken (`set_out_ref`, then `snapshot`), and nothing
of it enters the stored state, the saved states of the event log or the verdicts the frames returned.

 * `test_replay_gives_the_same_states_with_compensation_on_or_off`: the same event stream with jitter (frames out of sequence, so replays), once with
   a compensated snapshot after every third frame and once with plain snapshots at the same places: every frame result, every tick verdict, every
   track and lane state at the end and the stored zone verdicts are IDENTICAL (zero tolerance).
 * `test_compensated_snapshot_is_the_prediction_of_the_plain_one`: x - comp is where the filter holds the car (the plain snapshot's x), lead and
   t_ref follow the arrival stamp + T_PROC, the clamp is counted.
 * the output-only hold timer: a reference that steps back does not shorten a hold; a plain snapshot after compensated ones is the plain one.
 * `test_cores_agree_with_compensation_on`: the five orderings of the timing parity test, a compensated snapshot every 0.25 s of arrival time: zero
   discrete differences, floats within the parity tolerance."""
import numpy as np
import pytest

from openpilot.starpilot.sidepod.tests import test_track_frame_parity as FPAR
from openpilot.starpilot.sidepod.tests import test_track_invariance as I
from openpilot.starpilot.sidepod.tests import test_track_replay_exact as RE
from openpilot.starpilot.sidepod.tests import test_track_timing_requirements as R

CORES = R.CORES
T_PROC = 0.01
COMP_MAX = 0.16


def has_comp(core):
  if core == 'python':
    return True
  return FPAR.N is not None and FPAR.N.has_comp()


def zone_key(z):
  return None if z is None else (z.state, z.unknown_reason, tuple(z.occupying_ids), z.lane_mode, z.lane_occupied, z.p_occupied, z.raw_on)


def run_stream(core, events, n_cyc, comp, every=3):
  """events: with_ticks(...) -> (tracker, log of every frame result and tick verdict, [(arrival, compensated snapshot)], [(arrival, plain snapshot)]).
  After every `every`-th frame a snapshot is taken: compensated (reference = arrival + T_PROC) when `comp`, else plain.  The plain one is also taken
  in the compensated run right after it (the comparison reference for x - comp)."""
  tr = R.make(core)
  for k in range(n_cyc):
    tr.add_ego(I.ego_for(k))
  log, cs, ps = [], [], []
  n = 0
  for kind, a, f in events:
    if kind == 'f':
      r = tr.frame(f, a)
      log.append(('f', f.cam, round(f.t, 6), r.accepted, r.reason, r.side, r.oos, r.changed, zone_key(r.zone)))
      n += 1
      if n % every == 0 and tr.t_prev is not None:
        if comp:
          tr.set_out_ref(a + T_PROC)
          cs.append((a, tr.snapshot()))
          ps.append((a, tr.snapshot()))
        else:
          ps.append((a, tr.snapshot()))
    else:
      for side, zo, ch in tr.tick(a):
        log.append(('t', round(a, 6), side, ch, zone_key(zo)))
  return tr, log, cs, ps


def stored(tr):
  """the stored state: the plain snapshot (tracks, lanes, zones) + the core's stored verdicts + its counters except the compensation's own."""
  o = tr.snapshot()
  st = {k: v for k, v in o.health.stats.items() if k != 'comp_clamped'}
  return RE.state_of(tr), {k: zone_key(v) for k, v in tr.zone_last.items()}, st, tr.oos_frames, dict(tr.replay) if hasattr(tr, 'replay') else None


def stream_frames(scene):
  """'plain': the replay-exact scene; 'vanish': the cars are gone from 1.2 s on (only L1 still sees them, late), so verdicts leave `occupied` through
  the hold timer, which is where a reference time that leaked into the stored zone state would show."""
  from dataclasses import replace
  fr = RE.frames(25, '4')
  if scene == 'vanish':
    fr = [replace(f, detections=[]) if (f.t > 1.2 and f.cam != 'L1') else f for f in fr]
  return fr


@pytest.mark.parametrize('core', CORES)
@pytest.mark.parametrize('seed,scene', [(1, 'plain'), (2, 'plain'), (1, 'vanish'), (2, 'vanish')])
def test_replay_gives_the_same_states_with_compensation_on_or_off(core, seed, scene):
  if not has_comp(core):
    pytest.skip('library without podtrack_comp.h')
  ev = RE.with_ticks(RE.jitter(stream_frames(scene), seed))
  tr_on, log_on, cs, _ = run_stream(core, ev, RE.N_CYC, True)
  tr_off, log_off, _, _ = run_stream(core, ev, RE.N_CYC, False)
  assert tr_on.oos_frames > 20 and cs, 'the stream must contain replays and compensated snapshots'
  assert any(o.t_ref is not None and o.lead_s > 0 for _, o in cs)
  assert log_on == log_off                                # every frame result and tick verdict: identical
  a, b = stored(tr_on), stored(tr_off)
  assert a[1] == b[1] and a[2] == b[2] and a[3] == b[3] and a[4] == b[4]
  RE.assert_same(a[0], b[0], f'{core} compensation on vs off after replays', tol=0.0)


@pytest.mark.parametrize('core', CORES)
def test_compensated_snapshot_is_the_prediction_of_the_plain_one(core):
  if not has_comp(core):
    pytest.skip('library without podtrack_comp.h')
  ev = RE.with_ticks(RE.jitter(RE.frames(), 1))
  tr, _, cs, ps = run_stream(core, ev, RE.N_CYC, True)
  assert cs
  checked = moved = 0
  for (a, oc), (_, op) in zip(cs, ps, strict=True):
    raw = a + T_PROC - op.t
    lead = min(max(raw, 0.0), COMP_MAX)
    assert oc.t_ref is not None and abs(oc.t_ref - (op.t + lead)) < 1e-9 and abs(oc.lead_s - lead) < 1e-9, (oc.t_ref, op.t, lead)
    assert [t.id for t in oc.tracks] == [t.id for t in op.tracks]
    for tc, tp in zip(oc.tracks, op.tracks, strict=True):
      if lead == 0.0:
        assert tc.comp is None and tc.x == tp.x and tc.y == tp.y
        continue
      if tc.comp is None or tc.rect_withheld != tp.rect_withheld or tc.has_rect != tp.has_rect:
        continue
      checked += 1
      assert abs((tc.x - tc.comp[0]) - tp.x) < 1e-6 and abs((tc.y - tc.comp[1]) - tp.y) < 1e-6
      moved += abs(tc.comp[0]) + abs(tc.comp[1]) > 1e-3
    assert [b.y.tolist() for b in oc.lanes] == [b.y.tolist() for b in op.lanes]      # the lane state stays at the core's time
  assert checked > 20 and moved > 5, (checked, moved)


@pytest.mark.parametrize('core', CORES)
def test_clamp_and_negative_lead_are_counted_and_do_not_predict(core):
  if not has_comp(core):
    pytest.skip('library without podtrack_comp.h')
  ev = RE.with_ticks(RE.jitter(RE.frames(), 1))
  tr = R.make(core)
  for k in range(RE.N_CYC):
    tr.add_ego(I.ego_for(k))
  for kind, a, f in ev[:80]:
    if kind == 'f':
      tr.frame(f, a)
    else:
      tr.tick(a)
  t = tr.t_prev
  plain = tr.snapshot()
  assert plain.health.stats.get('comp_clamped', 0) == 0
  tr.set_out_ref(t + 1.0)
  far = tr.snapshot()
  assert abs(far.lead_s - COMP_MAX) < 1e-9 and far.health.stats['comp_clamped'] == 1
  tr.set_out_ref(t - 0.5)
  back = tr.snapshot()
  assert back.lead_s == 0.0 and all(tk.comp is None for tk in back.tracks) and back.health.stats['comp_clamped'] == 2
  again = tr.snapshot()                                   # a reference is consumed by one snapshot
  assert again.t_ref is None
  assert [tk.x for tk in again.tracks] == [tk.x for tk in plain.tracks]


@pytest.mark.parametrize('core', CORES)
def test_the_hold_timer_of_the_output_is_monotone_and_not_stored(core):
  """a car leaves the zone: the compensated verdict holds for hold_s in reference time; a reference that steps back does not shorten the hold, and
  the stored verdict (zone_last) never sees the reference time."""
  if not has_comp(core):
    pytest.skip('library without podtrack_comp.h')
  ev = RE.with_ticks(RE.jitter(RE.frames(), 1))
  tr = R.make(core)
  for k in range(RE.N_CYC):
    tr.add_ego(I.ego_for(k))
  seen_occ = False
  for kind, a, f in ev:
    if kind == 'f':
      tr.frame(f, a)
    else:
      tr.tick(a)
    if tr.t_prev is None:
      continue
    zl = {k: zone_key(v) for k, v in tr.zone_last.items()}
    hold = {sd: z.last_on_t for sd, z in tr.zones.items()} if core == 'python' else None       # the Python core's stored hold timers
    tr.set_out_ref(a + T_PROC)
    o1 = tr.snapshot()
    tr.set_out_ref(a - 1.0)                            # a reference that steps back: lead 0, the hold timer must not go back
    o2 = tr.snapshot()
    assert {k: zone_key(v) for k, v in tr.zone_last.items()} == zl, 'the stored verdicts changed by a compensated snapshot'
    assert hold is None or hold == {sd: z.last_on_t for sd, z in tr.zones.items()}, 'a reference time leaked into the stored hold timer'
    for name in o1.zones:
      if o1.zones[name].state == 'occupied':
        seen_occ = True
        assert o2.zones[name].state == 'occupied'      # not shortened by the step back
  assert seen_occ, 'the scene must put a car in a zone'


# ------------------------------------------------------------------------------------------------------------------ cross-core, five orderings
def run_comp(core, order):
  tr = FPAR.make(core)
  for k in range(FPAR.N_CYC):
    tr.add_ego(I.ego_for(k))
  log, comp = [], []
  next_snap = 0.5
  for a, f in FPAR.ordering(order, FPAR.frames()):
    r = tr.frame(f, a)
    z = r.zone
    log.append(('f', f.cam, round(f.t, 6), r.accepted, r.reason, r.side, r.oos, r.changed,
                None if z is None else (z.state, z.unknown_reason, z.occupying_ids, z.lane_mode, z.lane_occupied), None if z is None else z.p_occupied))
    for side, zo, ch in tr.tick(a):
      log.append(('t', round(a, 6), side, ch, zo.state, zo.unknown_reason, zo.occupying_ids, zo.lane_mode, zo.lane_occupied, zo.p_occupied))
    if a >= next_snap and tr.t_prev is not None:
      next_snap += 0.25
      tr.set_out_ref(a + T_PROC)
      o = tr.snapshot()
      comp.append((round(a, 6), o.t_ref, o.lead_s, tuple((t.id, t.state, t.cls, t.has_rect, t.rect_withheld, t.comp is None) for t in o.tracks),
                   [(t.x, t.y, t.heading, t.speed, t.p_exist, *(t.comp or (0.0, 0.0, 0.0))) for t in o.tracks],
                   {k: (v.state, v.unknown_reason, tuple(v.occupying_ids), v.lane_mode, v.lane_occupied, v.p_occupied, v.raw_on) for k, v in o.zones.items()},
                   o.health.stats.get('comp_clamped', 0.0)))
  return tr, log, comp


@pytest.mark.skipif(not FPAR.NATIVE or FPAR.N is None or not FPAR.N.has_comp(), reason='native library with per-frame + compensation entry points not built')
@pytest.mark.parametrize('order', FPAR.ORDERS)
def test_cores_agree_with_compensation_on(order):
  tp, lp, cp = run_comp('python', order)
  tn, ln, cn = run_comp('native', order)
  diffs, worst = FPAR.compare(lp, ln)
  assert len(cp) == len(cn) and len(cp) > 10
  zdiff, fworst, moved = 0, 0.0, 0
  for a, b in zip(cp, cn, strict=True):
    assert a[0] == b[0]
    zdiff += a[3] != b[3] or a[5].keys() != b[5].keys() or any(a[5][k][:5] != b[5][k][:5] for k in a[5]) or a[6] != b[6]
    fa = np.array([v for row in a[4] for v in row] + [a[1] or 0.0, a[2]] + [a[5][k][5] for k in sorted(a[5])])
    fb = np.array([v for row in b[4] for v in row] + [b[1] or 0.0, b[2]] + [b[5][k][5] for k in sorted(b[5])])
    if fa.shape != fb.shape:
      zdiff += 1
      continue
    fworst = max(fworst, float(np.max(np.abs(fa - fb) / np.maximum(np.abs(fb), 1.0), initial=0.0)))
    assert FPAR.close(fa, fb), (a[0], np.abs(fa - fb).max())
    moved += any(abs(r[5]) + abs(r[6]) > 1e-3 for r in a[4])
  print(f'COMP PARITY {order}: {len(cp)} compensated snapshots, discrete differences {diffs + zdiff}, worst float deviation {fworst:.2e}, snapshots with a moved track {moved}')
  assert diffs + zdiff == 0
  assert moved > 3
