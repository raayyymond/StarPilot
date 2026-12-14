"""Measure the Python (or native) core against a parity fixture without asserting anything: every discrete difference (sequence / cycle /
track) and the distribution of the float deviations per quantity.  Used for the time-additive noise change (docs/POD_TRACKER_NOISE.md 6 b): the
fixture `track_parity.npz` is the recorded output of the core BEFORE the change.

    python -m openpilot.starpilot.sidepod.tests.native_golden.measure_vs_fixture [fixture.npz] [python|native]
"""
import sys
from pathlib import Path

import numpy as np

from openpilot.starpilot.sidepod.tests import test_track_parity as TP
from openpilot.starpilot.sidepod.track import TrackerConfig

STATES = TP.STATES
# columns of e_tr_f: p_exist, yaw, x(x y vx vy), P2(4), rect(x y psi L W dh v), rect_P(3x3)
QUANT = {'p_exist': (lambda f: f[0], 0.01), 'x,y point (m)': (lambda f: f[2:4], 0.02), 'v point (m/s)': (lambda f: f[4:6], 0.1),
         'P2 variance diag': (lambda f: f[[6, 9]], None), 'rect x,y (m)': (lambda f: f[10:12], 0.02),
         'rect heading (deg)': (lambda f: f[12], 0.2), 'rect speed (m/s)': (lambda f: f[16], 0.1), 'rect L,W (m)': (lambda f: f[13:15], None),
         'rect_P variance diag': (lambda f: f[[17, 21, 25]], None), 'rect_P all entries (rel to sqrt(dii djj))': (None, None)}


def pct(a):
  a = np.asarray(a, float)
  if not a.size:
    return 'n=0'
  return 'n=%d  median %.3g  p90 %.3g  p99 %.3g  max %.3g' % (a.size, *np.percentile(a, [50, 90, 99]), a.max())


def run(path, which='python', cycles=None, k2p_off=False):
  """k2p_off: the behaviour of before K2 (tie) and P (publish-time gate): test hooks (Python: parity.k2p_off, native: pt_test_switch)."""
  F = TP.load_fixture(Path(path))
  if which == 'native':
    import ctypes as C
    from openpilot.starpilot.sidepod.tests.test_track_native_replay import native_replay
    from openpilot.starpilot.sidepod.track import native as N

    def setup(tr):
      f = N.lib().pt_test_switch
      f.argtypes = [C.c_void_p, C.c_int, C.c_int]
      f.restype = C.c_int
      assert f(tr._h, 1, 1) == 1
    got = list(native_replay(F, TrackerConfig(), cycles=cycles, setup=setup if k2p_off else None))
  elif k2p_off:
    with TP.k2p_off():
      got = list(TP.replay(F, TrackerConfig(), cycles=cycles))
  else:
    got = list(TP.replay(F, TrackerConfig(), cycles=cycles))
  ti, tf, ai, af = F['e_tr_i'], F['e_tr_f'], F['e_al_i'], F['e_al_f']
  seq = F['c_seq']
  disc, dev = [], {k: [] for k in QUANT}
  lane_y, lane_v, zone_p = [], [], []
  for ci, out in got:
    dbg = out.debug
    rows = np.nonzero(ti[:, 0] == ci)[0]
    mine = {o['id']: o for o in dbg['outs']}
    ref = {int(ti[r, 1]): r for r in rows}
    if set(mine) != set(ref):
      disc.append((int(seq[ci]), ci, 'track ids', sorted(mine), sorted(ref)))
    for tid in sorted(set(mine) & set(ref)):
      o, r = mine[tid], ref[tid]
      i, f = ti[r], tf[r]
      got_i = (o['cls'], STATES.index(o['state']), o['age'], int(o['long']), int(o['rect'] is not None))
      if got_i != tuple(i[2:]):
        disc.append((int(seq[ci]), ci, tid, 'cls/state/age/long/has_rect', got_i, tuple(int(v) for v in i[2:])))
      m = np.array([o['p_exist'], np.nan if o['yaw'] is None else o['yaw'], *o['x'], *o['P2'].ravel(),
                    *(o['rect'] if o['rect'] is not None else [np.nan] * 7), *(o['rect_P'].ravel() if o['rect_P'] is not None else [np.nan] * 9)])
      if not np.array_equal(np.isnan(m), np.isnan(f)):
        continue
      for k, (fn, _bound) in QUANT.items():
        if fn is None:
          P1 = m[17:26].reshape(3, 3) if not np.isnan(m[17]) else None
          if P1 is not None:
            P0 = f[17:26].reshape(3, 3)
            d = np.sqrt(np.outer(np.abs(np.diag(P0)), np.abs(np.diag(P0))))
            dev[k].extend((np.abs(P1 - P0) / d).ravel())
          continue
        a, b = np.atleast_1d(fn(m)), np.atleast_1d(fn(f))
        if np.isnan(a).any():
          continue
        d = np.abs(a - b)
        if k.startswith('rect heading'):
          d = np.degrees(np.abs((a - b + np.pi) % (2 * np.pi) - np.pi))
        elif 'variance' in k:
          d = d / np.maximum(np.abs(b), 1e-12)
        dev[k].extend(d.ravel())
    arows = np.nonzero(ai[:, 0] == ci)[0]
    if len(arows) != len(dbg['alive']):
      disc.append((int(seq[ci]), ci, 'alive count', len(dbg['alive']), len(arows)))
    else:
      for a, r in zip(dbg['alive'], arows, strict=True):
        if (a[0], STATES.index(a[1]), a[5]) != tuple(int(v) for v in ai[r][1:]):
          disc.append((int(seq[ci]), ci, a[0], 'alive id/state/cls'))
    for name, snap, keys, Y, V in (('lane', dbg['lane'], ('L2', 'L1', 'R1', 'R2'), F['e_lane_y'], F['e_lane_var']),
                                   ('edge', dbg['edge'], ('EL', 'ER'), F['e_edge_y'], F['e_edge_var'])):
      for k, key in enumerate(keys):
        yk = np.abs(snap['y'][key].astype(np.float64) - Y[ci, k])
        known_a, known_b = snap['var'][key] < 0.09, V[ci, k] < 0.09
        if (known_a != known_b).any():
          disc.append((int(seq[ci]), ci, name, key, 'known stations differ', int((known_a != known_b).sum())))
        lane_y.extend(yk[known_a & known_b])
        lane_v.extend((np.abs(snap['var'][key].astype(np.float64) - V[ci, k]) / np.maximum(np.abs(V[ci, k]), 1e-9))[known_a & known_b])
    for s, sd in enumerate((1, -1)):
      lz, z = dbg['lzone'][sd], dbg['zone'][sd]
      if (int(lz['mode'] == 'lane'), int(lz['occ'])) != tuple(F['e_lzone'][ci, s]):
        disc.append((int(seq[ci]), ci, 'lane-zone mode/decision', sd))
      if bool(z['on_hold']) != bool(F['e_zone_hold'][ci, s]):
        disc.append((int(seq[ci]), ci, 'zone hold', sd))
      zone_p.append(abs(z['p'] - F['e_zone_p'][ci, s]))
      if (z['p'] >= 0.3) != (F['e_zone_p'][ci, s] >= 0.3):
        disc.append((int(seq[ci]), ci, 'zone raw_on', sd, z['p'], float(F['e_zone_p'][ci, s])))
  print(f'{which} core against {Path(path).name}: {len(got)} cycles')
  print(f'discrete differences: {len(disc)}')
  for d in disc:
    print('  ', d)
  for k, v in dev.items():
    print(f'{k:42s} {pct(v)}')
  print(f'{"lane/edge station |dy| (m), known":42s} {pct(lane_y)}')
  print(f'{"lane/edge station variance (rel), known":42s} {pct(lane_v)}')
  print(f'{"zone probability |dp| (48 samples: 0.0208)":42s} {pct(zone_p)}')
  return disc, dev


if __name__ == '__main__':
  cyc = None
  if len(sys.argv) > 3:
    a, b = sys.argv[3].split(':')
    cyc = range(int(a), int(b))
  run(sys.argv[1] if len(sys.argv) > 1 else str(TP.FIXTURE), sys.argv[2] if len(sys.argv) > 2 else 'python', cyc)
