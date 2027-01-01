"""Replay parity of the extracted tracker against the research pipeline.

Three fixture files with the SAME inputs (three PandaSet validation sequences 042, 089, 119, 80 cycles of 5 cameras each):
  `track_parity_t.npz`         outputs of the research tracker PATCHED like the product (twin mode r5 = r3 + K2, the tie of a coasting track, + P, the
                               publish-time gate: docs/POD_TRACKER_LATENCY_ONE_STATE.md; r3 = rectangle-start guard + elapsed-time process noise,
                               docs/POD_TRACKER_NOISE.md, constant box weight); the regression reference of BOTH cores at 1e-6 relative, every
                               discrete value identical;
  `track_parity.npz`           outputs of the fixed core BEFORE the noise change (frame-count noise), kept as the record of what changed:
                               the noise model is different by design, so it is replayed and MEASURED (`native_golden/measure_vs_fixture.py`),
                               never compared at 1e-6;
  `track_parity_research.npz`  outputs of the original research tracker (frame-count noise, no rectangle-start guard), the same.
The fixtures hold the inputs the package consumes (detections, lane pieces, per-image extrinsics, gravity, emulated IMU noise, emulated comma report,
ego poses).  Regenerate `track_parity_t.npz` with `dump_reference_t.py` of the twin (NOISE_MODE=r5, see tests/reports/k2p_rescore.md).
2026-12-24: in `track_parity_t.npz` the lane / edge values and the track floats that follow from them were re-recorded from the Python core
(`gen_parity_fixture.arrays_from_outputs`) after line pieces came to be merged alike on both sides of the car (lanes.merge_candidates).  Right-side
lines moved (edges up to 0.18 m); no discrete value changed.  The twin does not have this rule.
"""
# ruff: noqa: C408  (dict(...) calls kept as in the research code)
import contextlib
import math
from pathlib import Path

import numpy as np
import pytest

from openpilot.starpilot.sidepod.track import (CameraCalib, CameraFrame, CommaLanes, Detection, EgoSample, LaneLine, Measurements,
                                               PodTracker, TrackerConfig)

FIXTURE = Path(__file__).parent / 'track_parity_t.npz'                    # inputs + outputs of the patched research code with the TIME-ADDITIVE noise (regression, 1e-6)
OLD_FIXTURE = Path(__file__).parent / 'track_parity.npz'                  # the same inputs, outputs of the fixed core BEFORE the noise change (estimate bounds only)
STATES = ['tentative', 'confirmed', 'coasting']
RTOL, ATOL = 1e-6, 1e-7
# The ONE place where the zone probability of the extracted core differs from the recorded research outputs, since the zone quick reject is bounded by the
# track's footprint instead of a fixed 8 m reach of its centre (zone.py, commit 6966e4ceb): (cycle, side sign) -> the probability now expected.  At cycle 224
# on the left, the coasting rectangle of track 116 (12.2 m away, position variance 14.8) is no longer rejected by the 8 m rule; the zone stays `free`, the
# hold flag is unchanged.  Measured with the whole fixture (210 cycles, both sides): no other cycle differs, no discrete output differs.
ZONE_P_DEVIATIONS = {(224, 1): 0.026000000000000023}


def load_fixture(path=FIXTURE):
  z = np.load(path)
  F = {k: z[k] for k in z.files}
  F['piece_pts'] = (np.cumsum(F['piece_pts_q8_delta'].astype(np.int32), axis=0) / 8.0).astype(np.float32)     # 1/8 px, delta coded
  F['e_tr_f'], F['e_al_f'] = F['e_tr_f'].astype(np.float64), F['e_al_f'].astype(np.float64)
  return F


def research_config():
  """the tracker the research code recorded the fixtures with: the rules added since on purpose are off (they have their own tests:
  test_zone_hold.py, test_track_standing.py)."""
  c = TrackerConfig()
  c.zone.unseen_in_s = -1.0       # no limit on what an unseen track may add to the zone (the existence decay alone)
  c.rect.standing = False         # no "standing" state (test_track_standing.py)
  c.lane.c1 = True                # the runs of record turned headings toward lane lines; off in the product (test_lane_line_never_frees.py)
  return c


def make_calibs(F):
  cams = []
  for i, name in enumerate(F['cam_names']):
    row = F['cam_ego_row'][i]
    cams.append(CameraCalib(str(name), F['cam_K'][i], F['cam_Tcv'][i], 1280, 720, F['cam_plane_n'][i], float(F['cam_plane_h'][i]),
                            None if np.isnan(row) else float(row)))
  return cams


def cycle_measurements(F, ci):
  """the camera frames and the comma report of cycle ci."""
  b0, nb = int(F['c_b0'][ci]), int(F['c_nb'][ci])
  frames = []
  for b in range(b0, b0 + nb):
    rows = F['det_cents'][F['b_det_off'][b]:F['b_det_off'][b + 1]] / 100.0
    dets = [Detection(int(r[5]), float(r[4]), r[6:21].reshape(5, 3), tuple(float(v) for v in r[:4])) for r in rows]
    p0, p1 = int(F['b_piece_off'][b]), int(F['b_piece_off'][b + 1])
    # pieces' point offsets: cumulative sizes of all pieces before p0
    start = int(F['piece_n'][:p0].sum())
    lanes = []
    for p in range(p0, p1):
      n = int(F['piece_n'][p])
      lanes.append(LaneLine(int(F['piece_kind'][p]), float(F['piece_score'][p]), F['piece_pts'][start:start + n]))
      start += n
    frames.append(CameraFrame(str(F['cam_names'][F['b_cam'][b]]), float(F['b_ts'][b]), dets, lanes, F['b_gc'][b], F['b_Tcv'][b], F['b_noise'][b]))
  comma = CommaLanes([dict(x=F['comma_x'], y=F['c_comma_y'][ci][k].astype(np.float64)) for k in range(4)], [float(p) for p in F['c_comma_p'][ci]],
                     [float(F['comma_std'])] * 4)
  return Measurements(frames, comma)


def ego_samples(F, si, t_from, t_to):
  a, b = int(F['pose_off'][si]), int(F['pose_off'][si + 1])
  t = F['pose_t'][a:b]
  m = (t > t_from) & (t <= t_to)
  return [EgoSample(float(F['pose_t'][a + i]), pose=(float(F['pose_x'][a + i]), float(F['pose_y'][a + i]), float(F['pose_yaw'][a + i])))
          for i in np.nonzero(m)[0]]


@contextlib.contextmanager
def k2p_off():
  """the behaviour of BEFORE packages S2 / S1' in the Python core: no tie of a coasting track, no publish-time gate.  The old-fixture proof ("nothing but
  the noise model changed") runs under it; the native counterpart is pt_test_switch."""
  from openpilot.starpilot.sidepod.track import pod_tracker, rect_tracker
  saved = rect_tracker.RectTracker._tie, pod_tracker.RECT_GATE_M
  rect_tracker.RectTracker._tie = lambda self, tr, r: None
  pod_tracker.RECT_GATE_M = math.inf
  try:
    yield
  finally:
    rect_tracker.RectTracker._tie, pod_tracker.RECT_GATE_M = saved


def replay(F, config=None, cycles=None, per_cycle=None):
  """run every cycle of the fixture (a new tracker per sequence); yields (cycle index, TrackerOutput)."""
  cams = make_calibs(F)
  tracker, cur, fed = None, None, -np.inf
  idx = range(len(F['c_t'])) if cycles is None else cycles
  for ci in idx:
    si = int(F['c_seq'][ci])
    if si != cur:
      tracker, cur, fed = PodTracker(config or research_config(), cams), si, -np.inf
    t = float(F['c_t'][ci])
    ego = ego_samples(F, si, fed, t + 0.15)
    fed = max([fed] + [s.t for s in ego])
    out = tracker.step(t, cycle_measurements(F, ci), ego)
    if per_cycle is not None:
      per_cycle(ci, out)
    yield ci, out


def compare(F, outs_by_cycle, deviations=()):
  """-> dict of the worst deviations; raises AssertionError on any structural difference.  `deviations`: (cycle, track id) pairs whose float
  values are NOT compared (the documented bug-fix deviations from the research tracker); worst['deviating'] = those among them that do differ."""
  worst = dict(tracks=0.0, lanes=0.0, zone_p=0.0, deviating=set())
  ti, tf = F['e_tr_i'], F['e_tr_f']
  ai, af = F['e_al_i'], F['e_al_f']
  n_tracks = 0
  for ci, out in outs_by_cycle:
    dbg = out.debug
    rows = np.nonzero(ti[:, 0] == ci)[0]
    got = dbg['outs']
    assert len(got) == len(rows), (ci, len(got), len(rows))
    for o, r in zip(got, rows, strict=True):
      i, f = ti[r], tf[r]
      assert (o['id'], o['cls'], STATES.index(o['state']), o['age'], int(o['long']), int(o['rect'] is not None)) == tuple(i[1:]), (ci, o['id'], i)
      mine = np.array([o['p_exist'], np.nan if o['yaw'] is None else o['yaw'], *o['x'], *o['P2'].ravel(),
                       *(o['rect'] if o['rect'] is not None else [np.nan] * 7), *(o['rect_P'].ravel() if o['rect_P'] is not None else [np.nan] * 9)])
      assert np.array_equal(np.isnan(mine), np.isnan(f)), (ci, o['id'])
      ok = ~np.isnan(f)
      dev = np.abs(mine[ok] - f[ok]) / np.maximum(np.abs(f[ok]), 1.0)
      if (ci, o['id']) in deviations:
        if (dev > RTOL).any():
          worst['deviating'].add((ci, o['id']))
        n_tracks += 1
        continue
      worst['tracks'] = max(worst['tracks'], float(dev.max(initial=0.0)))
      np.testing.assert_allclose(mine[ok], f[ok], rtol=RTOL, atol=ATOL, err_msg=f'cycle {ci} track {o["id"]}')
      n_tracks += 1
    arows = np.nonzero(ai[:, 0] == ci)[0]
    assert len(dbg['alive']) == len(arows), ci
    for a, r in zip(dbg['alive'], arows, strict=True):
      assert (a[0], STATES.index(a[1]), a[5]) == tuple(ai[r][1:]), (ci, a)
      np.testing.assert_allclose([a[2], a[3], a[4]], af[r], rtol=RTOL, atol=ATOL)
    for name, snap, keys, Y, V in (('lane', dbg['lane'], ('L2', 'L1', 'R1', 'R2'), F['e_lane_y'], F['e_lane_var']),
                                   ('edge', dbg['edge'], ('EL', 'ER'), F['e_edge_y'], F['e_edge_var'])):
      for k, key in enumerate(keys):
        for mine, ref in ((snap['y'][key], Y[ci, k]), (snap['var'][key], V[ci, k])):
          worst['lanes'] = max(worst['lanes'], float((np.abs(mine.astype(np.float64) - ref) / np.maximum(np.abs(ref), 1.0)).max()))
          np.testing.assert_allclose(mine, ref, rtol=RTOL, atol=1e-6, err_msg=f'cycle {ci} {name} {key}')
    for s, sd in enumerate((1, -1)):
      lz = dbg['lzone'][sd]
      assert (int(lz['mode'] == 'lane'), int(lz['occ'])) == tuple(F['e_lzone'][ci, s]), (ci, sd)
      z = dbg['zone'][sd]
      want_p = F['e_zone_p'][ci, s]
      if (ci, sd) in ZONE_P_DEVIATIONS:
        assert want_p == 0.0, (ci, sd, want_p)         # the research tracker rejected this track by the 8 m reach of its centre: the recorded value is 0
        want_p = ZONE_P_DEVIATIONS[(ci, sd)]
      worst['zone_p'] = max(worst['zone_p'], abs(z['p'] - want_p))
      assert abs(z['p'] - want_p) <= 1e-9, (ci, sd, z['p'], want_p)
      assert bool(z['on_hold']) == bool(F['e_zone_hold'][ci, s]), (ci, sd)
      side = out.zones['left' if sd > 0 else 'right']
      if side.unknown_reason is None:
        assert (side.state == 'occupied') == bool(F['e_zone_hold'][ci, s])
      else:
        assert side.unknown_reason == 'warmup' and side.state == 'unknown'
  worst['n_tracks'] = n_tracks
  return worst


_REPLAYED = {}


def replayed():
  """the full replay of the fixture inputs through the Python core, computed once per process (the two parity tests share it)."""
  if 'got' not in _REPLAYED:
    _REPLAYED['got'] = list(replay(load_fixture()))
  return _REPLAYED['got']


@pytest.mark.skipif(not FIXTURE.exists(), reason='fixture missing')
def test_replay_parity():
  """regression reference: the fixed Python core against its own recorded outputs (every float within 1e-6 relative)."""
  F = load_fixture()
  got = replayed()
  assert len(got) == len(F['c_t'])
  worst = compare(F, got)
  print(f"parity: {len(got)} cycles, {worst['n_tracks']} published tracks, max relative deviation tracks {worst['tracks']:.3g}, "
        + f"lanes {worst['lanes']:.3g}, zone probability {worst['zone_p']:.3g}")
  assert worst['n_tracks'] > 100


# bounds against the OLD fixture (docs/POD_TRACKER_TIMING.md B: the reviewer's measured worst values with the box weight 0.5, rounded up)
OLD_BOUNDS = {'p_exist': 1e-6, 'x,y point (m)': 5e-3, 'v point (m/s)': 5e-3, 'P2 variance diag': 0.05, 'rect x,y (m)': 0.10,
              'rect heading (deg)': 0.2, 'rect speed (m/s)': 0.1, 'rect L,W (m)': 0.06, 'rect_P variance diag': 0.05,
              'rect_P all entries (rel to sqrt(dii djj))': 0.05}


def check_old_fixture(which):
  """the OLD fixture is the outputs of before the noise change: the cores reproduce them with K2 (tie) and P (publish-time gate) switched off, the two
  packages that change the behaviour on purpose (test hooks: k2p_off / pt_test_switch)."""
  from openpilot.starpilot.sidepod.tests.native_golden import measure_vs_fixture as MV
  disc, dev = MV.run(str(OLD_FIXTURE), which, k2p_off=True)
  assert not disc, disc[:10]
  for k, bound in OLD_BOUNDS.items():
    assert max(dev[k], default=0.0) <= bound, (k, max(dev[k]), bound)


@pytest.mark.skipif(not OLD_FIXTURE.exists(), reason='old fixture missing')
def test_replay_old_fixture():
  """the Python core against the outputs of BEFORE the noise change, all 210 cycles (docs/POD_TRACKER_TIMING.md B): 0 discrete differences
  (ids, classes, states, ages, long, has-rectangle, zone raw_on / hold, lane-zone mode and decision, known stations) and the float bounds
  of OLD_BOUNDS.  The proof that nothing but the intended noise model changed; it holds with K2 and P switched off (they change the behaviour on purpose)."""
  check_old_fixture('python')


@pytest.mark.skipif(not FIXTURE.exists(), reason='fixture missing')
def test_public_output_consistent_with_debug():
  F = load_fixture()
  for _ci, out in replay(F, cycles=range(40, 60)):
    ids = [o['id'] for o in out.debug['outs']]
    assert [t.id for t in out.tracks] == ids
    for t in out.tracks:
      assert t.cov.shape == (3, 3) and np.isfinite(t.cov).all() and t.length > 0 and t.width > 0
      assert np.isclose(sum(t.class_probs.values()), 1.0)
    assert [lb.key for lb in out.lanes] == ['L2', 'L1', 'R1', 'R2'] and [lb.key for lb in out.edges] == ['EL', 'ER']
    assert out.health.n_tracks_published == len(out.tracks)


from pytest import mark as _mark  # noqa: E402

pytestmark = _mark.python_reference
