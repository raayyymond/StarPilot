"""Cost per solve and the sigma over driving time on synthetic scenes with structured range errors (podcal/height.py, revision 4.13).
In 4.13 the estimate is valid only after 8 stretches over 30 minutes (3 windows, 3 m/s of speed span): before that the published sigma is the prior's
0.10 m, and in stage 0 it never drops below 0.10 m; the table shows what the statistics alone would give.

    python3 height_sigma_priors.py [--drives N] [--minutes 5,10,20]
Part 1: ms per stretch fit at 60 / 300 / 1000 fitting tracks, and per accumulate / result.  (Run it on a free core: the figures are meant for the
board's budget discussion, not for a loaded PC.)
Part 2 (ruling 5 of 16.12): over N simulated drives (structured range errors of 1.5 %/m, speed scale 0.3 %, factory lens), the median statistical sigma
after the Birge inflation, the Birge ratio, the published sigma and the error against the effective height, after 5 / 10 / 20 minutes of driving.
Design numbers to compare with: statistical 3-5 cm (5-10 min) / 1.5-2.5 cm (20 min) / under 1 cm (hours); published 0.06-0.07 / 0.05 / 0.045 m."""
import argparse
import math
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.abspath(os.path.join(HERE, *[".."] * 5)))
sys.path.insert(0, os.path.abspath(os.path.join(HERE, "..")))
from openpilot.starpilot.sidepod.podcal import height as H  # noqa: E402
import podcal_height_sim as S  # noqa: E402


def cost():
  print("| fitting tracks in the stretch | rows | ms per fit_stretch | ms per result() of 40 stretches |")
  print("|---|---|---|---|")
  for n_obj in (70, 330, 1100):
    cfg = S.make_cfg()
    est = H.HeightEstimator(cfg)
    rec = S.make_scene(np.random.default_rng(1), cfg, S.Truth(h=0.8), seconds=90, n_obj=n_obj)[0]
    ts = []
    for _ in range(3):
      t0 = time.perf_counter()
      e = est.fit_stretch(rec)
      ts.append((time.perf_counter() - t0) * 1e3)
    eqs = [e] * 40
    t0 = time.perf_counter()
    for _ in range(20):
      est.result(eqs)
    tr = (time.perf_counter() - t0) / 20 * 1e3
    print("| %d | %d | %.0f | %.2f |" % (e.n_fit, len(rec), min(ts), tr))


def over_time(drives, minutes):
  print("| minutes | drives | stretches accumulated (median) | statistical sigma, cm | Birge ratio | published sigma, cm | error vs effective height: median / worst, cm |")
  print("|---|---|---|---|---|---|---|")
  cfg = S.make_cfg(speed_std=0.003)
  est = H.HeightEstimator(cfg)
  runs = []
  for k in range(drives):
    rng = np.random.default_rng(900 + k)
    truth = S.Truth(h=0.9 + 0.05 * float(rng.standard_normal()), sv=0.003 * float(rng.standard_normal()))
    rec = S.make_scene(rng, cfg, truth, seconds=60.0 * max(minutes) + 30, n_obj=int(110 * max(minutes)), struct=S.Struct.draw(rng), car_kind="town_var")[0]
    eqs = [est.fit_stretch(p) for p in est.split_stretches(rec)]
    runs.append((truth, eqs))
  for m in minutes:
    rows = []
    for truth, eqs in runs:
      part = [e for e in eqs if e.t1 <= 60.0 * m + 30]
      r = est.result(part)
      if r.n_stretches:
        rows.append((r.n_stretches, 100 * r.sigma_stat, r.birge, 100 * r.sigma_pub, 100 * (r.height - S.effective_height(truth, cfg, l_ref=r.l_ref))))
    if not rows:
      continue
    a = np.array(rows)
    print("| %d | %d | %d | %.1f | %.2f | %.1f | %+.1f / %.1f |" % (m, len(rows), np.median(a[:, 0]), np.median(a[:, 1]), np.median(a[:, 2]), np.median(a[:, 3]),
                                                                np.median(a[:, 4]), np.abs(a[:, 4]).max()))


if __name__ == "__main__":
  ap = argparse.ArgumentParser()
  ap.add_argument("--drives", type=int, default=3)
  ap.add_argument("--minutes", default="5,10,20")
  ap.add_argument("--skip-cost", action="store_true")
  a = ap.parse_args()
  if not a.skip_cost:
    cost()
    print()
  over_time(a.drives, [int(x) for x in a.minutes.split(",")])
