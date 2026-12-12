"""Micro-benchmark of `PodTracker.step` on the parity fixture (5 cameras per cycle, PandaSet).

  python -m openpilot.starpilot.sidepod.tests.test_track_bench [--profile]
or as a test (`SIDEPOD_TRACK_BENCH=1 pytest .../test_track_bench.py -s`).  Reports mean / p50 / p99 of the step time per cycle
and per camera frame, and with --profile the functions that use most of the time.
"""
# ruff: noqa: C408  (dict(...) calls kept as in the research code)
import cProfile
import os
import pstats
import sys
import time

import numpy as np
import pytest

from openpilot.starpilot.sidepod.track import PodTracker, TrackerConfig

from .test_track_parity import FIXTURE, cycle_measurements, ego_samples, load_fixture, make_calibs


def bench(F, profile=False, config=None):
  cams = make_calibs(F)
  prof = cProfile.Profile() if profile else None
  times, nframes = [], []
  tracker, cur, fed = None, None, -np.inf
  for ci in range(len(F['c_t'])):
    si = int(F['c_seq'][ci])
    if si != cur:
      tracker, cur, fed = PodTracker(config or TrackerConfig(), cams), si, -np.inf
    t = float(F['c_t'][ci])
    ego = ego_samples(F, si, fed, t + 0.15)
    fed = max([fed] + [s.t for s in ego])
    meas = cycle_measurements(F, ci)
    t0 = time.perf_counter()
    if prof is not None:
      prof.enable()
    tracker.step(t, meas, ego)
    if prof is not None:
      prof.disable()
    times.append(time.perf_counter() - t0)
    nframes.append(len(meas.frames))
  times = np.array(times) * 1e3
  res = dict(cycles=len(times), mean_ms=float(times.mean()), p50_ms=float(np.percentile(times, 50)), p99_ms=float(np.percentile(times, 99)),
             max_ms=float(times.max()), per_frame_mean_ms=float(times.sum() / sum(nframes)))
  return res, prof


@pytest.mark.skipif(not (FIXTURE.exists() and os.environ.get('SIDEPOD_TRACK_BENCH')), reason='set SIDEPOD_TRACK_BENCH=1')
def test_bench():
  res, _ = bench(load_fixture())
  print(res)


if __name__ == '__main__':
  res, prof = bench(load_fixture(), profile='--profile' in sys.argv)
  print({k: round(v, 2) if isinstance(v, float) else v for k, v in res.items()})
  if prof is not None:
    pstats.Stats(prof).sort_stats('tottime').print_stats(18)
