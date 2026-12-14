"""A zone that FREES: the hold timer of the stored verdicts is not touched by a compensated snapshot (review rti1 finding 3).

The earlier comp tests never had a verdict leave `occupied` (their scenes end occupied), so a reference time that leaked into the stored hold timer could
not show.  Scene: a car overtaken on the left (relative speed -3 m/s) and a car overtaking on the right (+3 m/s) pass through the zones: each side goes
free -> occupied -> (hold) -> free.  The same event stream (late frames, replays, ticks) runs with and without `set_out_ref` + `snapshot` after EVERY
event, on both cores.  Compared after every event: the frame result / tick verdict incl. `raw_on`, `on_hold` (state occupied with raw_on false), the
stored `zone_last`, the stored hold timer `last_on_t` of both sides (through the native TEST API for the native core), and the event at which each side
frees (index and time).  The output-only hold timer is compared across the two cores."""
import ctypes as C

import numpy as np
import pytest

from openpilot.starpilot.sidepod.tests import test_track_frame_comp as FC
from openpilot.starpilot.sidepod.tests import test_track_invariance as I
from openpilot.starpilot.sidepod.tests import test_track_replay_exact as RE
from openpilot.starpilot.sidepod.tests import test_track_scene as S
from openpilot.starpilot.sidepod.tests import test_track_timing_requirements as R

CORES = FC.CORES
N_CYC = 85
SIDES = (('left', 1), ('right', -1))


def scene_frames():
  sc = I.Scene(4, 'rcar', I.Y_THR)
  sc.lc = [S.Car(0.0, +3.2, -3.0, 14.0)]            # overtaken by the ego: crosses the left zone between 3.8 s and 6.5 s
  sc.rc = [S.Car(0.0, -3.2, +3.0, -14.0)]           # overtaking: crosses the right zone between 2.8 s and 5.5 s
  out = []
  for k in range(N_CYC):
    out += sc.frames(round((k + 1) * 0.1, 9))
  return sorted(out, key=lambda f: f.t)


def hold_api(core):
  """-> f(tracker, stored, side) -> (last_on_t or None, t_hold or None): the stored zone state (stored=True) or the output-only one."""
  if core == 'python':
    def py(tr, stored, side):
      sd = 1 if side == 'left' else -1
      if stored:
        return tr.zones[sd].last_on_t, None
      return tr._out_zone[sd].last_on_t, tr._t_hold[sd]
    return py
  from openpilot.starpilot.sidepod.track import native as N
  f = getattr(N.lib(), 'pt_test_zone_hold', None)
  if f is None:
    pytest.skip('libpodtrack.so without the test API')
  f.argtypes = [C.c_void_p, C.c_int, C.c_int, C.POINTER(C.c_double)]
  f.restype = C.c_int

  def nat(tr, stored, side):
    buf = (C.c_double * 4)()
    assert f(tr._h, 1 if stored else 0, 1 if side == 'left' else -1, buf)
    return (buf[1] if buf[0] else None), (buf[3] if buf[2] else None)
  return nat


def run(core, comp, seed=1):
  tr = R.make(core)
  for k in range(N_CYC):
    tr.add_ego(I.ego_for(k))
  hold = hold_api(core)
  ev = RE.with_ticks(RE.jitter(scene_frames(), seed))
  rows, free_at, prev, outhold = [], {}, {}, []
  for i, (kind, a, f) in enumerate(ev):
    if kind == 'f':
      r = tr.frame(f, a)
      row = ('f', f.cam, r.accepted, r.oos, r.changed, FC.zone_key(r.zone))
    else:
      row = ('t', tuple((s, FC.zone_key(z), ch) for s, z, ch in tr.tick(a)))
    if comp and tr.t_prev is not None:
      tr.set_out_ref(a + 0.01)
      o = tr.snapshot()
      outhold.append(tuple(hold(tr, False, s) for s, _ in SIDES))
      assert o.t_ref is not None
    last = {s: tr.zone_last[s] for s, _ in SIDES if s in tr.zone_last}
    for s, z in last.items():
      if prev.get(s) == 'occupied' and z.state == 'free':
        free_at.setdefault(s, []).append((i, round(a, 6)))
      prev[s] = z.state
    stored = tuple(hold(tr, True, s) for s, _ in SIDES)
    on_hold = {s: (z.state == 'occupied' and not z.raw_on) for s, z in last.items()}
    rows.append((row, {s: FC.zone_key(z) for s, z in last.items()}, stored, on_hold))
  return tr, rows, free_at, outhold


@pytest.mark.parametrize('core', CORES)
def test_a_zone_that_frees_gives_the_same_verdicts_with_compensated_snapshots(core):
  if not FC.has_comp(core):
    pytest.skip('library without podtrack_comp.h')
  hold_api(core)
  tr_a, rows_a, free_a, _ = run(core, False)
  tr_b, rows_b, free_b, out_b = run(core, True)
  assert tr_a.oos_frames > 20, 'the stream must contain replays'
  # the scene must exercise the hold: both sides occupied -> free, with at least one event in `on_hold` before it
  assert set(free_a) == {'left', 'right'}, free_a
  assert any(r[3].get(s) for r in rows_a for s in ('left', 'right')), 'no event inside a hold'
  assert free_a == free_b, (free_a, free_b)                      # the time of the free change
  bad = [i for i, (x, y) in enumerate(zip(rows_a, rows_b, strict=True)) if x != y]
  assert not bad, (bad[:5], rows_a[bad[0]], rows_b[bad[0]])
  assert any(h is not None for o in out_b for pair in o for h in pair), 'the output-only hold timers never ran'


@pytest.mark.skipif(len(CORES) < 2, reason='no native core')
def test_the_output_only_hold_timers_agree_between_the_cores():
  _, _, _, py = run('python', True)
  _, _, _, nat = run('native', True)
  assert len(py) == len(nat)
  for a, b in zip(py, nat, strict=True):
    for (la, ta), (lb, tb) in zip(a, b, strict=True):
      assert (la is None) == (lb is None) and (ta is None) == (tb is None)
      if la is not None:
        assert abs(la - lb) < 1e-9
      if ta is not None:
        assert abs(ta - tb) < 1e-9
  assert np.isfinite([x for o in py for pair in o for x in pair if x is not None]).all()
