"""Regenerates the OUTPUT arrays (`e_*`) of `tests/track_parity.npz` from the Python core.

`track_parity_research.npz` is the original fixture: inputs and the outputs of the research tracker (npu/bevtrack).  The research
tracker started rectangle filters from singular fits (a border-only view: the position along the border is unobservable) with a
~1e18, indefinite covariance (and, in weaker form, with a position variance larger than the range squared); the extracted tracker
refuses those starts (`rect_fit.cov_ok`, documented bug fix).  `track_parity.npz` = the same inputs with the outputs of the FIXED Python
core: the regression reference of the Python core and of the native replays.  `test_track_parity.py` compares the fixed core to
BOTH files: to the research file with the documented deviations of the fix (`FIX_DEVIATIONS`), to this file exactly.

    python -m openpilot.starpilot.sidepod.tests.native_golden.gen_parity_fixture      (about 7 minutes of Python)
"""
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent.parent
STATES = ['tentative', 'confirmed', 'coasting']


def arrays_from_outputs(F, outs):
  """-> dict of the e_* arrays from an iterable of (cycle index, TrackerOutput) covering every cycle of F."""
  n = len(F['c_t'])
  ti, tf, ai, af = [], [], [], []
  lane_y, lane_v = np.zeros((n, 4, 16), np.float32), np.zeros((n, 4, 16), np.float32)
  edge_y, edge_v = np.zeros((n, 2, 16), np.float32), np.zeros((n, 2, 16), np.float32)
  lz, zp, zh = np.zeros((n, 2, 2), np.int8), np.zeros((n, 2)), np.zeros((n, 2), np.int8)
  seen = 0
  for ci, out in outs:
    assert ci == seen, (ci, seen)
    seen += 1
    dbg = out.debug
    for o in dbg['outs']:
      ti.append([ci, o['id'], o['cls'], STATES.index(o['state']), o['age'], int(o['long']), int(o['rect'] is not None)])
      tf.append([o['p_exist'], np.nan if o['yaw'] is None else o['yaw'], *o['x'], *np.ravel(o['P2']),
                 *(o['rect'] if o['rect'] is not None else [np.nan] * 7), *(np.ravel(o['rect_P']) if o['rect_P'] is not None else [np.nan] * 9)])
    for a in dbg['alive']:
      ai.append([ci, a[0], STATES.index(a[1]), a[5]])
      af.append([a[2], a[3], a[4]])
    for snap, keys, Y, V in ((dbg['lane'], ('L2', 'L1', 'R1', 'R2'), lane_y, lane_v), (dbg['edge'], ('EL', 'ER'), edge_y, edge_v)):
      for k, key in enumerate(keys):
        Y[ci, k], V[ci, k] = snap['y'][key], snap['var'][key]
    for s, sd in enumerate((1, -1)):
      lzn, z = dbg['lzone'][sd], dbg['zone'][sd]
      lz[ci, s] = (int(lzn['mode'] == 'lane'), int(lzn['occ']))
      zp[ci, s], zh[ci, s] = z['p'], int(bool(z['on_hold']))
  assert seen == n
  return dict(e_tr_i=np.array(ti, np.int32), e_tr_f=np.array(tf, np.float32), e_al_i=np.array(ai, np.int32), e_al_f=np.array(af, np.float32),
              e_lane_y=lane_y, e_lane_var=lane_v, e_edge_y=edge_y, e_edge_var=edge_v, e_lzone=lz, e_zone_p=zp, e_zone_hold=zh)


def main():
  from openpilot.starpilot.sidepod.tests import test_track_parity as TP
  src = np.load(HERE / 'track_parity_research.npz')
  F = TP.load_fixture(HERE / 'track_parity_research.npz')
  new = arrays_from_outputs(F, TP.replay(F))
  out = {k: src[k] for k in src.files}
  out.update(new)
  np.savez_compressed(HERE / 'track_parity.npz', **out)
  print('wrote', HERE / 'track_parity.npz', {k: v.shape for k, v in new.items()})


if __name__ == '__main__':
  main()
