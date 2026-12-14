"""Generates tests/track_parity_comp.npz: the PUBLISHED output of the Python core with delay compensation (docs/POD_TRACKER_LATENCY_ONE_STATE.md 2.8, T-C5)
for the three PandaSet validation sequences of track_parity_t.npz (the same inputs: the measurements, ego poses, lanes), every cycle published with the
reference time t + REF_LEAD_S (90 ms: the product's typical photonToRx 80 ms + T_PROC 10 ms, measured per frame in operation).  The native core replays the
same inputs with the same reference times and is compared to this file (tests/test_track_comp_parity.py).  The file is NEW: no existing fixture or golden
is touched.

    python3 -m openpilot.starpilot.sidepod.tests.native_golden.gen_comp_fixture            (about 2 minutes of Python)
"""
import sys
from pathlib import Path

import numpy as np

from openpilot.starpilot.sidepod.tests import test_track_parity as TP
from openpilot.starpilot.sidepod.track import PodTracker, TrackerConfig

REF_LEAD_S = 0.09
OUT = Path(__file__).parents[1] / 'track_parity_comp.npz'
STATES = TP.STATES
ZSTATES = ('occupied', 'free', 'unknown')
NF = 55                          # float columns of a track row, see row()


def row(tk, o):
  rect = o['rect'] if o['rect'] is not None else np.full(7, np.nan)
  rect_P = o['rect_P'].ravel() if o['rect_P'] is not None else np.full(9, np.nan)
  comp = tk.comp if tk.comp is not None else (0.0, 0.0, 0.0)
  return np.array([tk.p_exist, tk.x, tk.y, tk.heading, tk.length, tk.width, tk.speed, *np.asarray(tk.cov, float).ravel(), *tk.point,
                   *np.asarray(tk.point_cov, float).ravel(), *comp, *rect, *rect_P])


def reference_times(F, ci):
  return float(F['c_t'][ci]) + REF_LEAD_S


def replay_with_reference(F, make_tracker, cycles=None):
  """TP.replay with the reference time set before every step; yields (cycle, output)."""
  cams = TP.make_calibs(F)
  tracker, cur, fed = None, None, -np.inf
  for ci in (range(len(F['c_t'])) if cycles is None else cycles):
    si = int(F['c_seq'][ci])
    if si != cur:
      tracker, cur, fed = make_tracker(TrackerConfig(), cams), si, -np.inf
    t = float(F['c_t'][ci])
    ego = TP.ego_samples(F, si, fed, t + 0.15)
    fed = max([fed] + [s.t for s in ego])
    tracker.set_out_ref(reference_times(F, ci))
    yield ci, tracker.step(t, TP.cycle_measurements(F, ci), ego)


def main():
  F = TP.load_fixture()
  tr_i, tr_f, z_i, z_p, z_ids, c_stat = [], [], [], [], [], []
  for ci, out in replay_with_reference(F, PodTracker):
    for tk, o in zip(out.tracks, out.debug['outs'], strict=True):
      tr_i.append([ci, tk.id, tk.cls, STATES.index(tk.state), tk.age, int(tk.has_rect), int(tk.rect_withheld), int(tk.comp is not None)])
      tr_f.append(row(tk, o))
    zi, zp, zid = [], [], []
    for s in ('left', 'right'):
      z = out.zones[s]
      ids = list(z.occupying_ids)[:16]
      zi.append([ZSTATES.index(z.state), int(z.raw_on), len(z.occupying_ids)])
      zp.append(z.p_occupied)
      zid.append(ids + [-1] * (16 - len(ids)))
    z_i.append(zi)
    z_p.append(zp)
    z_ids.append(zid)
    c_stat.append([out.lead_s, out.health.stats.get('comp_clamped', 0.0), out.health.stats.get('rect_withheld', 0.0)])
  np.savez_compressed(OUT, tr_i=np.array(tr_i, np.int32), tr_f=np.array(tr_f, np.float64), z_i=np.array(z_i, np.int32), z_p=np.array(z_p, np.float64),
                      z_ids=np.array(z_ids, np.int32), c_stat=np.array(c_stat, np.float64), ref_lead=np.float64(REF_LEAD_S))
  print('wrote', OUT, len(tr_i), 'track rows,', len(z_i), 'cycles', file=sys.stderr)


if __name__ == '__main__':
  main()
