"""Reproduces the review's failures of revision 3 on the UNFIXED library with the restored simulator defaults (design 10.1, step 1 of R4).

    PODCAL_PKG=podcal_old python3 repro_old.py [workers]        # podcal_old = a copy of podcal/ at the revision-3 commit, on PYTHONPATH

The package name is read from PODCAL_PKG (default: the library in the tree), so the same script scores the old and the new library.
"""
import importlib
import math
import multiprocessing as mp
import os
import sys

import numpy as np

from openpilot.starpilot.sidepod.tests import podcal_sim as ps

PKG = os.environ.get("PODCAL_PKG", "openpilot.starpilot.sidepod.podcal")
D = 180 / math.pi


def make(serial="P0"):
  return importlib.import_module(PKG + ".facade").PodCalibrator(serial)


def clean(arg):
  prof, seed, side = arg
  rng = np.random.default_rng(seed)
  dev = tuple(float(x) for x in rng.uniform(-4, 4, 3))
  scn = ps.Scenario(profile=prof, duration_s=600, seed=seed, pods=(ps.PodSpec("P0", side, dev_deg=dev),))
  cal = make()
  res = ps.drive(scn, {"P0": cal})
  rows = ps.trace(res, "P0")
  s = ps.summary(res, "P0")
  # sigma coverage of every axis at every sample after the pod reported `calibrated`
  z = [np.abs(e) / np.maximum(np.degrees(p.rpyStd), 1e-3) for t, p, e, _ in rows if p.status.name == "calibrated"]
  progress_zero_cal = sum(1 for t, p, e, _ in rows if p.status.name == "calibrated" and p.progress == 0)
  n_cal = sum(1 for t, p, e, _ in rows if p.status.name == "calibrated")
  acc_reasons = {r: dict(cal.acc[r].reasons) for r in (0, 1)} if hasattr(cal, "acc") else {}
  return dict(prof=prof, seed=seed, side=side, events=s["events"], t_cal=s["t_cal"], z=np.array(z), prog0=progress_zero_cal, ncal=n_cal,
              rms_roll=float(np.sqrt(np.mean([e[0] ** 2 for t, p, e, _ in rows if p.status.name == "calibrated"] or [0]))),
              sig_roll=float(np.median([np.degrees(p.rpyStd[0]) for t, p, e, _ in rows if p.status.name == "calibrated"] or [0])),
              acc_reasons=acc_reasons)


def sign_error(arg):
  prof, seed, mode = arg
  scn = ps.Scenario(profile=prof, duration_s=240, seed=seed, inject=ps.Inject(shared_sign_error=True, declared_role_mode=mode),
                    pods=(ps.PodSpec("P0", "left", dev_deg=(1.0, -1.0, 2.0)),))
  res = ps.drive(scn, {"P0": make()})
  reasons, t_contra = set(), None
  for t, out in res.steps:
    for r in out["P0"].reasons:
      reasons.add(r.name)
      if r.name == "sideContradicted" and t_contra is None:
        t_contra = t
  p = res.steps[-1][1]["P0"]
  return dict(prof=prof, seed=seed, mode=mode, status=p.status.name, side=p.side, confirmed=p.sideConfirmed, t_contra=t_contra,
              final_reasons=[r.name for r in p.reasons], ever=sorted(reasons))


def future_stamp():
  cal = make()
  cal.feed_car(5.0, 10.0, False, True, 0.0, False)
  cal.feed_car(1e6, 10.0, False, True, 0.0, False)               # one stamp from the far future
  return cal.last_t


if __name__ == "__main__":
  workers = int(sys.argv[1]) if len(sys.argv) > 1 else 6
  jobs = [("town", 100 + i, "left" if i % 2 else "right") for i in range(9)] + [("straight", 200 + i, "left" if i % 2 else "right") for i in range(7)]
  with mp.Pool(workers) as pool:
    out = pool.map(clean, jobs)
    se = pool.map(sign_error, [("town", 301, "told"), ("town", 302, "truth"), ("town", 303, "truth")])
  print(f"package {PKG}: {len(out)} clean 10-minute drives (9 town, 7 straight)")
  ev = [(o["prof"], o["seed"], o["events"]) for o in out if o["events"]]
  print(f"false mount events: {sum(e[2] for e in ev)} events in {len(ev)} of {len(out)} runs {ev}")
  zs = np.concatenate([o["z"] for o in out if len(o["z"])])
  for ax, name in enumerate(("roll", "pitch", "yaw")):
    print(f"  {name}: share of samples within 1 / 2 / 3 sigma: " + " / ".join(f"{(zs[:, ax] <= k).mean() * 100:.0f}" for k in (1, 2, 3)) + " %")
  print(f"roll rms error (deg) per run: {[round(o['rms_roll'], 2) for o in out]}   median published roll sigma {[round(o['sig_roll'], 2) for o in out]}")
  tc = sorted(o["t_cal"] for o in out if o["t_cal"] is not None)
  for prof in ("town", "straight"):
    t = sorted(o["t_cal"] for o in out if o["prof"] == prof and o["t_cal"] is not None)
    n = sum(1 for o in out if o["prof"] == prof)
    print(f"time to calibrated {prof}: {len(t)} of {n} runs reached it; median {np.median(t) if t else None}; max {max(t) if t else None}")
  print(f"samples with status calibrated and progress 0: {sum(o['prog0'] for o in out)} of {sum(o['ncal'] for o in out)}")
  print("spacing rejections of the gated frames (forward / rear camera role), straight and town:")
  for prof in ("straight", "town"):
    fw = sum(o["acc_reasons"].get(0, {}).get("spacing", 0) for o in out if o["prof"] == prof)
    rr = sum(o["acc_reasons"].get(1, {}).get("spacing", 0) for o in out if o["prof"] == prof)
    print(f"  {prof}: forward {fw}, rear {rr}")
  for r in se:
    print(f"shared sign error {r['prof']} seed {r['seed']} roles {r['mode']}: final status {r['status']} side {r['side']} confirmed {r['confirmed']} "
          f"sideContradicted at {r['t_contra']}; final reasons {r['final_reasons']}")
  print(f"one future timestamp in feed_car: the library clock is now {future_stamp()} (it should be 5.0)")
