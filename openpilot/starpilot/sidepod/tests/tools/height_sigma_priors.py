"""Cost per solve and the height sigma as a function of the lens and speed-scale priors, on synthetic scenes (podcal/height.py, revision 4.11).

    python3 height_sigma_priors.py
Part 1: ms per stretch fit at 60 / 300 / 1000 fitting tracks, and per accumulate / result.
Part 2: sigma of the height (cm, statistical = the speed scale held; total = speed prior included) after one 60 s stretch and after 10 min, for
lens priors 0.05 / 0.10 / 0.30 deg and speed-scale priors 0.3 / 1 / 2.5 %, against the review's additive check
0.9 m x (1 / 0.111^2 + 1 / (sigma_lens^2 + sigma_speed^2))^-1/2 (4.17 cm at 5 % / 1 %): the angle-space re-projection does better where the
distance dependence of the lens effect separates it from the height."""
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
  print("| fitting tracks in the stretch | rows | ms per fit_stretch | ms per result() |")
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
    t0 = time.perf_counter()
    for _ in range(20):
      est.result([e] * 40)
    tr = (time.perf_counter() - t0) / 20 * 1e3
    print("| %d | %d | %.0f | %.2f |" % (e.n_fit, len(rec), min(ts), tr))


def sigmas():
  print("| lens prior | speed prior | review's additive check, cm | 1 stretch: stat / total, cm | 10 min: stat / total, cm | estimate error at 10 min, cm |")
  print("|---|---|---|---|---|---|")
  for lens in (0.05, 0.10, 0.30, 0.5, 2.5):                           # 0.5 / 2.5 deg at 50 deg = 1 % / 5 % focal scale (the review's check)
    for sp in (0.003, 0.01, 0.025):
      cfg = S.make_cfg(lens_deg=lens, speed_std=sp)
      est = H.HeightEstimator(cfg)
      rec = S.make_scene(np.random.default_rng(3), cfg, S.Truth(h=0.8), seconds=600, n_obj=900)[0]
      parts = est.split_stretches(rec)
      eqs = [est.fit_stretch(p) for p in parts]
      r1 = est.result(eqs[:1])
      r = est.result(eqs)
      sl = lens / 50.0                                                  # the lens as a relative scale sigma: angle sigma / angle
      add = 0.9 * (1 / 0.111 ** 2 + 1 / (sl ** 2 + sp ** 2)) ** -0.5
      print("| %.2f deg | %.1f %% | %.2f | %.2f / %.2f | %.2f / %.2f | %+.2f |" % (lens, 100 * sp, 100 * add, 100 * r1.sigma_stat, 100 * r1.sigma_total,
                                                                          100 * r.sigma_stat, 100 * r.sigma_total, 100 * (r.height - 0.8)))


if __name__ == "__main__":
  cost()
  print()
  sigmas()
