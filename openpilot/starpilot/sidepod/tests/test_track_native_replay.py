"""Full-replay parity of the native tracker (`NativePodTracker`) against the research fixture and the Python `PodTracker`.

  test_native_replay_fixture      native vs fixture with the same `compare()` as the Python parity test (float32 fixture, 1e-6)
  test_native_vs_python_live      native vs live Python (float64), every discrete decision identical, floats <= 1e-6 relative;
                                  slow (about 2 minutes of Python): run with PODTRACK_SLOW=1
  test_config_defaults_equal      pt_config_default == the Python TrackerConfig defaults, field by field
  test_sigma_literals             the pinned fit_sigma literals equal the least-squares values the reference computes at import
"""
import math
import os
from pathlib import Path

import numpy as np
import pytest

from openpilot.starpilot.sidepod.tests import test_track_parity as TP
from openpilot.starpilot.sidepod.tests.native_api import needs_test_api
from openpilot.starpilot.sidepod.track import PodTracker, TrackerConfig

try:
  from openpilot.starpilot.sidepod.track import native as N
  N.lib()
  NATIVE = True
except ImportError:
  NATIVE = False

FIXTURE = Path(TP.FIXTURE)
needs = pytest.mark.skipif(not NATIVE or not FIXTURE.exists(), reason='libpodtrack.so or fixture missing')


def native_replay(F, config=None, cycles=None, setup=None):
  cams = TP.make_calibs(F)
  tracker, cur, fed = None, None, -np.inf
  for ci in (range(len(F['c_t'])) if cycles is None else cycles):
    si = int(F['c_seq'][ci])
    if si != cur:
      tracker, cur, fed = N.NativePodTracker(config or TP.research_config(), cams), si, -np.inf
      if setup is not None:
        setup(tracker)
    t = float(F['c_t'][ci])
    ego = TP.ego_samples(F, si, fed, t + 0.15)
    fed = max([fed] + [s.t for s in ego])
    yield ci, tracker.step(t, TP.cycle_measurements(F, ci), ego)

@needs
def test_native_replay_fixture():
  F = TP.load_fixture()
  got = list(native_replay(F))
  assert len(got) == len(F['c_t'])
  # TP.compare checks all discrete outputs exactly and the structure; its float bound is widened ONLY so that it does not stop at P2.
  # Per-field float bounds are asserted separately below (1e-6 for everything except P2).
  # EXCEPTION P2 (published point covariance, 2x2 at slots 7..10): bound 5e-6 (relative to max(|x|, 1)); measured 2.3e-6 absolute, 1.4e-6 relative, at
  # cycle 26 track 138 (sequence 0).  MECHANISM (traced with the live Python / native pair, native_golden notes): the published covariance is floored at
  # 0.55 x the last measurement covariance, which is inv(info) of the iterative rectangle fit; from cycle 23 (the first long-range update that sets the
  # floor: P2 jumps 35 -> 129) the two cores' fits differ by ~3e-7 relative (their rect_P differ by 2.8e-6 absolute at the same cycles: LAPACK solve in
  # numpy against the hand-written Cholesky / elimination of the native fit; the fit's stopping point moves by ~1e-7).  The floor is a copy of that, so the
  # diagonal (129) differs by 4.4e-5 = 3e-7 relative and the off-diagonal (1.6, behind cancellation) by 1.4e-6 relative to max(|x|, 1).  It is NOT the
  # predict (operation order / FMA of the filters agrees to 2e-9 up to cycle 22) and it is not reproducible in numpy, so it is not made smaller here.
  saved = TP.RTOL, TP.ATOL
  TP.RTOL, TP.ATOL = 5e-6, 3e-6
  try:
    worst = TP.compare(F, got)
  finally:
    TP.RTOL, TP.ATOL = saved
  print(f"native parity: {len(got)} cycles, {worst['n_tracks']} published tracks, max relative deviation tracks {worst['tracks']:.3g}, "
        + f"lanes {worst['lanes']:.3g}, zone probability {worst['zone_p']:.3g}")
  assert worst["n_tracks"] > 100
  ti, tf = F["e_tr_i"], F["e_tr_f"]
  # EXCEPTION x (published point state, slots 2..5), added with K2 (S4): bound 2e-6; measured 1.55e-6 relative to max(|x|, 1) at cycle 27 track 168
  # (sequence 0), velocity component 2.  MECHANISM (traced, diag2): the track is a far (56 m) coasting track whose rectangle refit is ill-conditioned
  # (gate distance 36 m vs a 16.8 m threshold, rectangle withheld); the two cores' fits differ by ~3e-8 relative there (same LAPACK-vs-hand-solve
  # origin as the P2 exception above), K2 copies s = u * v of that rectangle into the point velocity at the first miss, so the difference reaches x.
  # Until cycle 26 the point states agree to 6e-9.  All discrete decisions identical (also the gate); exception is field specific, 1e-6 stays for the rest.
  field_worst = {"P2": 0.0, "x": 0.0, "other": 0.0}
  for ci, out in got:
    for o, r in zip(out.debug["outs"], np.nonzero(ti[:, 0] == ci)[0], strict=True):
      mine = np.array([o["p_exist"], np.nan if o["yaw"] is None else o["yaw"], *o["x"], *o["P2"].ravel(),
                       *(o["rect"] if o["rect"] is not None else [np.nan] * 7), *(o["rect_P"].ravel() if o["rect_P"] is not None else [np.nan] * 9)])
      f = tf[r]
      ok = ~np.isnan(f)
      d = np.abs(mine - f) / np.maximum(np.abs(f), 1.0)
      d[~ok] = 0.0
      field_worst["P2"] = max(field_worst["P2"], float(d[7:11].max()))
      d[7:11] = 0.0
      field_worst["x"] = max(field_worst["x"], float(d[2:6].max()))
      d[2:6] = 0.0
      field_worst["other"] = max(field_worst["other"], float(d.max()))
  print("per-field worst relative deviation:", field_worst)
  assert field_worst["P2"] <= 5e-6
  assert field_worst["x"] <= 2e-6
  assert field_worst["other"] <= 1e-6


@needs
def test_native_output_consistent():
  F = TP.load_fixture()
  for _ci, out in native_replay(F, cycles=range(40, 60)):
    ids = [o['id'] for o in out.debug['outs']]
    assert [t.id for t in out.tracks] == ids
    for t in out.tracks:
      assert t.cov.shape == (3, 3) and np.isfinite(t.cov).all() and t.length > 0 and t.width > 0
      assert np.isclose(sum(t.class_probs.values()), 1.0)
    assert [lb.key for lb in out.lanes] == ['L2', 'L1', 'R1', 'R2'] and [lb.key for lb in out.edges] == ['EL', 'ER']
    assert out.health.n_tracks_published == len(out.tracks)


def _flat(x):
  return np.asarray(x, float).ravel()


@needs
@pytest.mark.skipif(not os.environ.get('PODTRACK_SLOW'), reason='slow (2 min of Python); set PODTRACK_SLOW=1')
def test_native_vs_python_live():
  F = TP.load_fixture()
  py = dict(TP.replay(F))
  from openpilot.starpilot.sidepod.tests.test_track_pubgate import Margins
  worst, worst_p2, worst_x, n_tracks = 0.0, 0.0, 0.0, 0
  margins = Margins()
  for ci, no in native_replay(F):
    po = py[ci]
    assert [o['id'] for o in po.debug['outs']] == [o['id'] for o in no.debug['outs']], ci
    for a, b in zip(po.debug['outs'], no.debug['outs'], strict=True):
      for k in ('cls', 'state', 'age', 'long', 'rect_withheld'):
        assert a[k] == b[k], (ci, a['id'], k)
      assert (a['rect'] is None) == (b['rect'] is None)
      margins.add((ci, a['id']), a, b)
      for k in ('p_exist', 'yaw', 'x', 'P2', 'rect', 'rect_P'):
        x, y = _flat(np.nan if a[k] is None else a[k]), _flat(np.nan if b[k] is None else b[k])
        assert np.array_equal(np.isnan(x), np.isnan(y))
        m = ~np.isnan(x)
        dev = float((np.abs(x[m] - y[m]) / np.maximum(np.abs(x[m]), 1.0)).max(initial=0.0))
        if k == 'P2':      # the documented P2 exception of test_native_replay_fixture (cycle 26, track 138: 2.3e-6 absolute; bound 5e-6)
          worst_p2 = max(worst_p2, dev)
        elif k == 'x':     # the documented x exception of test_native_replay_fixture (cycle 27, track 168: 1.55e-6; bound 2e-6)
          worst_x = max(worst_x, dev)
        else:
          worst = max(worst, dev)
      n_tracks += 1
    assert [(a[0], a[1], a[5]) for a in po.debug['alive']] == [(a[0], a[1], a[5]) for a in no.debug['alive']], ci
    for sd in (1, -1):
      assert po.debug['lzone'][sd]['mode'] == no.debug['lzone'][sd]['mode'] and po.debug['lzone'][sd]['occ'] == no.debug['lzone'][sd]['occ']
      za, zb = po.debug['zone'][sd], no.debug['zone'][sd]
      assert (za['state'], za['raw_on'], za['on_hold'], za['unknown_reason'], list(za['ids'])) == (zb['state'], zb['raw_on'], zb['on_hold'], zb['unknown_reason'], list(zb['ids']))
      assert abs(za['p'] - zb['p']) < 1e-9
    for a, b in zip(po.tracks, no.tracks, strict=True):
      assert (a.seen_by, a.has_rect, a.long, a.in_view, a.occluded, a.hits, a.miss, a.n_meas) == (b.seen_by, b.has_rect, b.long, b.in_view, b.occluded, b.hits, b.miss, b.n_meas)
      assert sorted(a.class_probs) == sorted(b.class_probs)
    assert list(po.health.stats) == list(no.health.stats)
    for k in po.health.stats:
      if k != 'pregate_reject':      # diagnostic counter: see the report, numerically singular rectangle covariances (numpy LinAlgError vs LU)
        assert po.health.stats[k] == no.health.stats[k], (ci, k)
  print(f'native vs python live: {len(py)} cycles, {n_tracks} published tracks, max relative float deviation {worst:.3g} (published point covariance P2: {worst_p2:.3g}, point state x: {worst_x:.3g})')
  print(margins.text())
  margins.check()          # S1' T-P4: the publish-time gate decides identically in both cores, with a margin 100 x the between-core difference
  assert worst < 1e-6 and worst_p2 < 5e-6 and worst_x < 2e-6


@needs
def test_config_defaults_equal():
  import ctypes as C
  cfg = TrackerConfig()
  c = N.Config()
  N.lib().pt_config_default(C.byref(c))
  mine = N.make_config(cfg)
  assert bytes(c) == bytes(mine), 'pt_config_default differs from the Python TrackerConfig defaults'


def _pinned_sigma(name):
  import re
  src = (Path(__file__).parent.parent / 'track/native/src/measure.cpp').read_text()
  m = re.search(rf'static const double {name}\[3\] = \{{([^}}]*)\}};', src)
  assert m, f'{name} not found in measure.cpp'
  return np.array([float(x) for x in m.group(1).split(',')])


# the product never evaluates the model below 1 m: `covariance` clamps r = max(1.0, hypot(p)) (measure.cpp:26, measurement.py:77); the one r = 0 use
# (s0 in `covariance`) is a difference s1^2 - s0^2 in which a0 cancels
R_GRID = np.linspace(1.0, 70.0, 277)


def _model_var(c, r=R_GRID):
  return c[0] + c[1] * r ** 2 + c[2] * r ** 4


def test_sigma_literals():
  """the native build pins the results of the import-time least-squares fits of measurement.py (numpy lstsq on NOISE_TABLE) as literals in
  track/native/src/measure.cpp; read them from there and require that they describe the same noise model.

  What must agree is what the product uses: sigma_range(r)^2 = a0 + a2 r^2 + a4 r^4 for r >= 1 m, and B_SIGMA.  They agree to 1e-12 relative on every
  platform.  The coefficients themselves do not: the rect_img table has 2 points for 3 unknowns, so lstsq returns the minimum-norm solution through an
  SVD, and the small a0 (1.2e-5) is the ill-conditioned component: the PC (x86_64 OpenBLAS) and the comma (aarch64) differ in it by 3.7e-11 relative
  (measured on the device, 2026-12-14).  a0 is about 1.5e-3 of sigma^2 at 1 m (its largest share; less farther out), so sigma^2 moves by 5.5e-14
  relative at worst.  The coefficients are compared at 1e-6 (any change of NOISE_TABLE or of the fit moves them by orders more), the model at 1e-12
  over r = 1 ... 70 m.  test_sigma_literals_tolerate_the_devices_a0 proves the limit holds with the device's difference."""
  from openpilot.starpilot.sidepod.track import measurement as MM
  for key, name in (('plane', 'SIGMA_PLANE'), ('rect_img', 'SIGMA_RECT_IMG')):
    lit, ref = _pinned_sigma(name), np.array(MM.SIGMA_COEF[key])
    assert np.allclose(lit, ref, rtol=1e-6, atol=0), (key, lit, ref)
    assert np.allclose(_model_var(lit), _model_var(ref), rtol=1e-12, atol=0), (key, float(np.max(np.abs(_model_var(lit) / _model_var(ref) - 1))))
  assert np.isclose(math.sqrt(_pinned_sigma('SIGMA_PLANE')[2]) * MM.H_NOM, MM.B_SIGMA, rtol=1e-12)


@pytest.mark.parametrize('rel', [3.7e-11, -3.7e-11])
def test_sigma_literals_tolerate_the_devices_a0(rel, name='SIGMA_RECT_IMG'):
  """what the comma 4 measured (rect_img a0 3.7e-11 relative off the PC's) simulated on the PC: the coefficient check passes and the model check holds
  from r = 1 m; from r = 0 (where the model is a0 alone) it could not, which is why the grid starts at 1 m."""
  lit = _pinned_sigma(name)
  dev = lit.copy()
  dev[0] *= 1 + rel
  assert np.allclose(lit, dev, rtol=1e-6, atol=0)
  assert np.allclose(_model_var(lit), _model_var(dev), rtol=1e-12, atol=0)
  r0 = np.linspace(0.0, 70.0, 281)
  assert not np.allclose(_model_var(lit, r0), _model_var(dev, r0), rtol=1e-12, atol=0)


@needs
@needs_test_api('pt_test_switch')
def test_native_replay_old_fixture():
  """the native core against the OLD fixture (docs/POD_TRACKER_TIMING.md B): same bounds and 0 discrete differences as the Python core."""
  if not TP.OLD_FIXTURE.exists():
    pytest.skip("old fixture missing")
  TP.check_old_fixture("native")


@needs
def test_python_and_native_agree_with_the_new_rules_on():
  """the recorded fixture with the SHIPPED settings (hold rule and standing state on): the two cores give the same zones and tracks."""
  F = TP.load_fixture()
  py = dict(TP.replay(F, TrackerConfig()))
  stood = 0
  for ci, no in native_replay(F, TrackerConfig()):
    po = py[ci]
    for s in ('left', 'right'):
      a, b = po.zones[s], no.zones[s]
      assert (a.state, a.unknown_reason, a.raw_on, sorted(a.occupying_ids)) == (b.state, b.unknown_reason, b.raw_on, sorted(b.occupying_ids)), (ci, s)
      assert abs(a.p_occupied - b.p_occupied) <= 1e-6, (ci, s)
    assert [t.id for t in po.tracks] == [t.id for t in no.tracks], ci
    for a, b in zip(po.tracks, no.tracks, strict=True):
      assert abs(a.x - b.x) <= 1e-3 and abs(a.y - b.y) <= 1e-3 and abs(a.speed - b.speed) <= 1e-3, (ci, a.id)
    stood = max(stood, po.health.stats.get('stand_enter', 0))
  assert stood > 0, 'the fixture must exercise the standing state'


@needs
@needs_test_api('pt_test_track_seen')
def test_merged_tracks_keep_the_newer_last_seen_time_in_both_cores():
  """the fixture merges tracks both ways (the merge test and the new-duplicate test): the "last seen" time the zone uses is the same in both cores,
  and newer than the surviving track's own detection where the other one was seen later."""
  import ctypes as C
  F = TP.load_fixture()
  cams = TP.make_calibs(F)
  L = N.lib()
  L.pt_test_track_seen.argtypes, L.pt_test_track_seen.restype = [C.c_void_p, C.c_int], C.c_double
  py, nat, cur, fed, taken = None, None, None, -np.inf, 0
  for ci in range(len(F['c_t'])):
    si = int(F['c_seq'][ci])
    if si != cur:
      py, nat, cur, fed = PodTracker(TrackerConfig(), cams), N.NativePodTracker(TrackerConfig(), cams), si, -np.inf
    t = float(F['c_t'][ci])
    ego = TP.ego_samples(F, si, fed, t + 0.15)
    fed = max([fed] + [s.t for s in ego])
    py.step(t, TP.cycle_measurements(F, ci), ego)
    nat.step(t, TP.cycle_measurements(F, ci), ego)
    for tr in py.tracker.tracks:
      got = L.pt_test_track_seen(nat._h, tr.id)
      if got < 0:
        continue                  # not published in this step: no zone record
      seen = max(tr.t_update, tr.t_merged)
      assert got == pytest.approx(seen, abs=1e-6), (ci, tr.id)
      taken += seen > tr.t_update
  assert taken > 20, 'the fixture must exercise the takeover'
