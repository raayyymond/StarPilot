"""The replay has a cost cap (review rti1 finding 8).  A late frame whose replay would apply more than `replay_max_events` events (frames and bin closes
after it) again is REFUSED with the counted reason `replay_cost`, like a frame older than the event log (`ring`): nothing changes, the caller counts it, a
camera that keeps being refused goes stale.  Default REPLAY_MAX_EVENTS = 4 (NOT APPROVED BY THE OWNER: 4 x 9.5 ms per frame on the device <= 40 ms).
Also: the late frame goes into its bin in TIME order, so the lane input order after a replay is the strict order."""
import numpy as np
import pytest

from openpilot.starpilot.sidepod.tests import test_track_frame_parity as FPAR
from openpilot.starpilot.sidepod.tests import test_track_invariance as I
from openpilot.starpilot.sidepod.tests import test_track_replay_exact as RE
from openpilot.starpilot.sidepod.tests import test_track_timing_requirements as R
from openpilot.starpilot.sidepod.track import pod_tracker

CORES = R.CORES


def lanes_of(tr):
  o = tr.snapshot()
  return [np.concatenate([b.y, b.var]) for b in o.lanes + o.edges]


def test_the_default_cap_is_four_events_on_both_cores():
  assert pod_tracker.REPLAY_MAX_EVENTS == 4
  for core in CORES:
    assert R.make(core).replay_max_events == 4


@pytest.mark.parametrize('core', CORES)
def test_a_late_frame_that_costs_more_than_the_cap_is_refused_and_counted(core):
  fr = RE.frames(15, '4')
  silent = [f for f in fr if f.cam == 'L1']
  ev = [('f', f.t + 0.02, f) for f in fr if f.cam != 'L1']
  tr, _ = RE.run_events(core, ev, 15)
  tr.replay_max_events = pod_tracker.REPLAY_MAX_EVENTS               # run_events lifts the cap for the exactness tests: back to the default
  late = next(f for f in silent if f.t > tr.t_prev - 0.15)            # inside the log, but behind a dozen events
  before = RE.state_of(tr)
  oos0 = tr.oos_frames
  r = tr.frame(late, None)
  assert not r.accepted and r.reason == 'replay_cost', (r.reason, tr.refused_by)
  assert tr.refused_by['replay_cost'] == 1 and tr.oos_frames == oos0
  RE.assert_same(RE.state_of(tr), before, f'{core} state after a refused late frame', tol=0.0)
  cheap = [f for f in silent if late.t < f.t < tr.t_prev - 1e-9]      # newer than the refused one, still behind the newest: costs fewer events
  assert cheap
  r = tr.frame(cheap[-1], None)
  assert r.accepted and r.oos, (r.reason, tr.t_prev, cheap[-1].t)
  assert tr.refused_by['replay_cost'] == 1                             # the cheap one was not counted


def test_refusals_are_the_same_on_both_cores_and_few_in_the_jitter_orderings():
  if len(CORES) < 2:
    pytest.skip('no native core')
  out = {}
  for core in CORES:
    rows = []
    for order in FPAR.ORDERS:
      tr = FPAR.make(core)
      for k in range(FPAR.N_CYC):
        tr.add_ego(I.ego_for(k))
      for a, f in FPAR.ordering(order, FPAR.frames()):
        r = tr.frame(f, a)
        rows.append((order, f.cam, round(f.t, 6), r.accepted, r.reason, r.oos))
        tr.tick(a)
    out[core] = rows
  assert out['python'] == out['native']
  n = {o: sum(1 for r in out['python'] if r[0] == o) for o in FPAR.ORDERS}
  ref = {o: sum(1 for r in out['python'] if r[0] == o and r[4] == 'replay_cost') for o in FPAR.ORDERS}
  oos = {o: sum(1 for r in out['python'] if r[0] == o and r[3] and r[5]) for o in FPAR.ORDERS}
  print('REPLAY CAP refusals per ordering', {o: (ref[o], n[o], oos[o]) for o in FPAR.ORDERS})
  assert sum(ref.values()) > 0, 'the jitter orderings must reach the cap at least once'


@pytest.mark.parametrize('core', CORES)
@pytest.mark.parametrize('seed', [1, 2])
def test_lane_output_after_a_replay_is_the_strict_order_output(core, seed):
  ev = RE.with_ticks(RE.jitter(RE.frames(), seed))
  tr2 = R.make(core)
  tr2.replay_max_events = 10 ** 6
  for k in range(RE.N_CYC):
    tr2.add_ego(I.ego_for(k))
  for kind, a, f in ev:
    tr2.frame(f, a) if kind == 'f' else tr2.tick(a)
  ref, _ = RE.run_events(core, RE.in_time_order(ev))
  assert tr2.oos_frames > 20
  for x, y in zip(lanes_of(tr2), lanes_of(ref), strict=True):
    assert np.array_equal(x, y)                                         # exactly


@pytest.mark.parametrize('seed', [1, 2, 3])
def test_the_frames_of_an_open_bin_are_in_time_order_after_late_frames(seed):
  """Python core: the pending frames of every open bin (their lane lines are applied at the bin's close in this order) are sorted by time."""
  ev = RE.with_ticks(RE.jitter(RE.frames(), seed))
  tr = R.make('python')
  tr.replay_max_events = 10 ** 6
  for k in range(RE.N_CYC):
    tr.add_ego(I.ego_for(k))
  checked = 0
  for kind, a, f in ev:
    if kind == 'f':
      tr.frame(f, a)
    else:
      tr.tick(a)
    for b, lst in tr.pend.items():
      ts = [x[0].t for x in lst]
      assert ts == sorted(ts), (b, ts)
      checked += len(ts) > 1
  assert tr.oos_frames > 20 and checked > 20
