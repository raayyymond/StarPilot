"""Replay parity of the extracted tracker against the research pipeline.

Two fixture files with the SAME inputs: `track_parity_research.npz` (outputs of the original research tracker) and `track_parity.npz`
(outputs of the FIXED Python core, `native_golden/gen_parity_fixture.py`).  The research tracker, and this package until the fix, started a
rectangle filter from a singular fit (a car cut by the image edges: no corner, 3-4 border keypoints, the position along the border
unobservable) with a covariance of order 1e18 that is not even positive definite; `rect_fit.cov_ok` now refuses such starts and the track
keeps its point state until a detection constrains the rectangle.  Replayed through the fixed core the published outputs are identical to the
research ones EXCEPT for the (cycle, track) pairs of `FIX_DEVIATIONS` (sequence 0 track 212, sequence 2 tracks 21 and 13: a rectangle that
starts 1-2 cycles later); no discrete value, zone probability, hold or lane value differs anywhere.  `test_replay_parity_vs_research`
documents and pins that set; `test_replay_parity` is the regression reference of the fixed core.

The fixture `track_parity_research.npz` holds, for three PandaSet validation sequences (042, 089, 119; 80 cycles of 5 cameras each),
the inputs the package consumes (detections, lane pieces, per-image extrinsics, gravity, the emulated IMU noise, the
emulated comma report, ego poses) and the outputs of the ORIGINAL research code (run of record `i_b640_comma`: tracks,
rectangle states, lane / edge states, zone probability and hold).  Regenerate with
`ppusb/tools/track_parity/run_dump.sh` (branch pod-link).  The test replays the inputs through `PodTracker` and requires
identical track ids / classes / states / ages, identical lane-zone and hold decisions, and every float within 1e-6 relative.
"""
# ruff: noqa: C408  (dict(...) calls kept as in the research code)
from pathlib import Path

import numpy as np
import pytest

from openpilot.starpilot.sidepod.track import (CameraCalib, CameraFrame, CommaLanes, Detection, EgoSample, LaneLine, Measurements,
                                               PodTracker, TrackerConfig)

FIXTURE = Path(__file__).parent / 'track_parity.npz'                      # inputs + outputs of the fixed Python core
RESEARCH = Path(__file__).parent / 'track_parity_research.npz'            # the same inputs + the outputs of the research tracker
# published (cycle, track id) pairs whose floats differ from the research tracker BY THE DOCUMENTED BUG FIX (a refused singular rectangle start)
FIX_DEVIATIONS = ({(ci, 212) for ci in range(36, 70)} | {(ci, 21) for ci in range(144, 152)} | {(ci, 13) for ci in range(155, 158)})
STATES = ['tentative', 'confirmed', 'coasting']
RTOL, ATOL = 1e-6, 1e-7


def load_fixture(path=FIXTURE):
  z = np.load(path)
  F = {k: z[k] for k in z.files}
  F['piece_pts'] = (np.cumsum(F['piece_pts_q8_delta'].astype(np.int32), axis=0) / 8.0).astype(np.float32)     # 1/8 px, delta coded
  F['e_tr_f'], F['e_al_f'] = F['e_tr_f'].astype(np.float64), F['e_al_f'].astype(np.float64)
  return F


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


def replay(F, config=None, cycles=None, per_cycle=None):
  """run every cycle of the fixture (a new tracker per sequence); yields (cycle index, TrackerOutput)."""
  cams = make_calibs(F)
  tracker, cur, fed = None, None, -np.inf
  idx = range(len(F['c_t'])) if cycles is None else cycles
  for ci in idx:
    si = int(F['c_seq'][ci])
    if si != cur:
      tracker, cur, fed = PodTracker(config or TrackerConfig(), cams), si, -np.inf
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
      worst['zone_p'] = max(worst['zone_p'], abs(z['p'] - F['e_zone_p'][ci, s]))
      assert abs(z['p'] - F['e_zone_p'][ci, s]) <= 1e-9, (ci, sd, z['p'], F['e_zone_p'][ci, s])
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


@pytest.mark.skipif(not RESEARCH.exists(), reason='research fixture missing')
def test_replay_parity_vs_research():
  """the fixed core against the RESEARCH tracker's outputs.  Everything is identical (discrete values, zone probability and hold, lanes) except
  the floats of the (cycle, track) pairs in FIX_DEVIATIONS, which deviate BY A DOCUMENTED BUG FIX: the research tracker started their rectangle
  filter from a singular fit (covariance ~1e18, indefinite) one or two cycles before the fixed core does (`rect_fit.cov_ok`).  The set is pinned
  exactly: a fix regression that stops refusing the start, or a new deviation anywhere else, fails here."""
  F = load_fixture(RESEARCH)
  got = replayed()
  worst = compare(F, got, deviations=FIX_DEVIATIONS)
  print(f"parity vs research: {worst['n_tracks']} published tracks, max relative deviation outside the documented fix {worst['tracks']:.3g}, "
        + f"{len(worst['deviating'])} (cycle, track) pairs deviate by the documented fix of {len(FIX_DEVIATIONS)} allowed")
  assert worst['deviating'] == FIX_DEVIATIONS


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
