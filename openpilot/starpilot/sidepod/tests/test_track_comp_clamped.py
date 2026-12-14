"""The compensation's clamp counter (`health.stats['comp_clamped']`) is an OUTPUT counter: it lives outside the tracker's stored state, so a replay of a
late frame does not roll it back (review rti1 finding 4).  Before: it was one of the tracker's stats, which the event log saves and a replay restores;
the daemon read the drop as a rebuilt core and added the whole counter again.

 * `test_the_counter_survives_replays`: both cores, a jittered stream (replays) with clamped snapshots (reference far ahead) every 5th frame: the
   counter is monotone and equals the number of clamped snapshots taken.
 * `test_the_daemons_total_is_exact_across_replays`: the per-frame daemon (both cores) with clamped references on some publications: its
   `clamped_total` equals the number of clamped snapshots (no double count after a replay)."""
import pytest

from openpilot.starpilot.sidepod.tests import test_podtrackd_threads as TT
from openpilot.starpilot.sidepod.tests import test_track_frame_comp as FC
from openpilot.starpilot.sidepod.tests import test_track_frame_parity as FPAR
from openpilot.starpilot.sidepod.tests import test_track_invariance as I
from openpilot.starpilot.sidepod.tests import test_track_replay_exact as RE
from openpilot.starpilot.sidepod.tests import test_track_timing_requirements as R

CORES = FC.CORES


@pytest.mark.parametrize('core', CORES)
def test_the_counter_survives_replays(core):
  if not FC.has_comp(core):
    pytest.skip('library without podtrack_comp.h')
  ev = RE.with_ticks(RE.jitter(FC.stream_frames('plain'), 1))
  tr = R.make(core)
  for k in range(RE.N_CYC):
    tr.add_ego(I.ego_for(k))
  n = clamped = 0
  last = 0.0
  for kind, a, f in ev:
    if kind != 'f':
      tr.tick(a)
      continue
    tr.frame(f, a)
    n += 1
    if n % 5 == 0 and tr.t_prev is not None:
      tr.set_out_ref(tr.t_prev + 0.5)                       # lead 0.5 s > 0.16 s: clamped
      o = tr.snapshot()
      clamped += 1
      got = o.health.stats.get('comp_clamped', 0.0)
      assert got == clamped, (n, got, clamped)              # a replay in between must not have taken it back
      assert got >= last
      last = got
  assert tr.oos_frames > 20 and clamped > 10


@pytest.mark.parametrize('core', CORES)
def test_the_daemons_total_is_exact_across_replays(core):
  if not FC.has_comp(core):
    pytest.skip('library without podtrack_comp.h')
  seen = {'n': 0}

  class Far(TT.Proxy):
    def set_out_ref(self, t_ref):
      seen['n'] += 1
      if seen['n'] % 3 == 0:                                # every third snapshot is asked for a reference far ahead
        seen['clamped'] = seen.get('clamped', 0) + 1
        t_ref = t_ref + 0.5
      return self._core.set_out_ref(t_ref)

  d, c, _, scene = TT.make_daemon(core, wrap=Far)
  for i, (a, f) in enumerate(FPAR.ordering('jitter', FPAR.frames())[:300]):
    TT.feed(d, scene, a, f, i)
  assert c.oos_frames > 10 and seen.get('clamped', 0) > 10
  assert d.clamped_total == seen['clamped'], (d.clamped_total, seen['clamped'])
