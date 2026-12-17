"""What the height estimator does over an hour of simulated town driving (podcal/height.py, revision 4.13): the stored-stretch RATE per pod side, the
accumulated error over time, and the effect of queue time.  Uses the simulator's independent projection (tests/podcal_height_sim.py).

    python3 height_hour.py rate  [--drives N] [--workers W]              stored stretches per hour: kerb-side pod (about 33 tracks per minute at a
                                                                         mean 3.6 m outward) and traffic-side pod (19 per minute at 4.6 m), the numbers
                                                                         measured on the recorded sequences (16.13 ruling 2); also with traffic lights
    python3 height_hour.py queue  VARIANT [--drives N] [--workers W]     the hour with queue time (the designer's hour413.py variants): q0, q20 (2 of 10
                                                                         six-minute segments beside a queue of share 0.35 / 0.5 / 0.65 creeping at about
                                                                         1 m/s), q20first (the first two), q50, q20real (a third of the object density),
                                                                         q20prop (queue speed proportional to the car's)
Seeds 4130 + i as in the designer's script.  Output: a text summary on stdout (plain numbers, error = estimate - along-track effective height, + = read
high)."""
import argparse
import os
import sys
from multiprocessing import Pool

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.abspath(os.path.join(HERE, *[".."] * 5)))
sys.path.insert(0, os.path.abspath(os.path.join(HERE, "..")))
from openpilot.starpilot.sidepod.podcal import height as H  # noqa: E402
import podcal_height_sim as S  # noqa: E402

SEG, NSEG = 360.0, 10
SIDES = {"kerb": dict(target=32.8 / 60.0, obj_range=(1.5, 5.6)), "traffic": dict(target=18.6 / 60.0, obj_range=(3.0, 6.3))}
_DENS = {}


def tracks_per_second(side, dens, seed=1):
  cfg = S.make_cfg(speed_std=0.003)
  est = H.HeightEstimator(cfg)
  rec = S.make_scene(np.random.default_rng(seed), cfg, S.Truth(), seconds=300, n_obj=int(dens * 300), car_kind="town_var", obj_range=SIDES[side]["obj_range"])[0]
  d = est._prep(rec, cfg.rpy)
  c = est._select(est.mean[:1], d)
  return c.ntr / 300.0


def density_for(side):
  """objects per second of the simulator that give the recorded eligible tracks per second on this pod side"""
  if side not in _DENS:
    d = 1.0
    for _ in range(3):
      d *= SIDES[side]["target"] / max(tracks_per_second(side, d), 1e-3)
    _DENS[side] = d
  return _DENS[side]


def rate_drive(arg):
  side, lights, seed = arg
  rng = np.random.default_rng(4130 + seed)
  cfg = S.make_cfg(speed_std=0.003)
  est = H.HeightEstimator(cfg)
  st = S.Struct.draw(rng)
  dens = density_for(side)
  car = S.car_profile(rng, 3600.0, "town_var")
  if lights:                                                             # a stop of 20-40 s at a light every 2-3 minutes
    t, v, w = car
    v = v.copy()
    k = 0.0
    while k < t[-1]:
      k += float(rng.uniform(120, 180))
      v[(t >= k) & (t < k + float(rng.uniform(20, 40)))] = 0.0
    car = (t, v, w)
  rec = S.make_scene(rng, cfg, S.Truth(), seconds=3600.0, n_obj=int(dens * 3600), struct=st, car=car, obj_range=SIDES[side]["obj_range"])[0]
  eqs = [est.fit_stretch(p) for p in est.split_stretches(rec)]
  r = est.result(eqs)
  reasons = {}
  for e in eqs:
    reasons[e.reason or "stored"] = reasons.get(e.reason or "stored", 0) + 1
  return dict(stored=sum(e.stored for e in eqs), n=len(eqs), reasons=reasons, err=100 * (r.height - S.effective_height(S.Truth(), cfg, l_ref=r.l_ref)),
              valid=r.valid, acc=r.n_stretches, held=r.n_held_back, l_ref=r.l_ref, pub=r.height_pub, off=r.n_off_centre)


def rate(a):
  jobs = [(side, lights, i) for side in SIDES for lights in (False, True) for i in range(a.drives)]
  with Pool(a.workers) as pool:
    res = pool.map(rate_drive, jobs)
  for side in SIDES:
    for lights in (False, True):
      rr = [r for j, r in zip(jobs, res) if j[0] == side and j[1] == lights]
      reasons = {}
      for r in rr:
        for k, c in r["reasons"].items():
          reasons[k] = reasons.get(k, 0) + c
      e = np.array([r["err"] for r in rr])
      print("%-7s pod, %s: %d one-hour drives (%.2f objects/s): stored stretches per hour median %d (min %d, max %d); accepted %d; valid in %d of %d; "
            "error cm mean %+.1f rms %.1f worst %+.1f; L_REF median %.2f m; reasons %s" % (
                side, "with traffic lights" if lights else "no stops", len(rr), density_for(side), np.median([r["stored"] for r in rr]),
                min(r["stored"] for r in rr), max(r["stored"] for r in rr), np.median([r["acc"] for r in rr]), sum(r["valid"] for r in rr), len(rr),
                e.mean(), np.sqrt((e ** 2).mean()), e[np.argmax(np.abs(e))], np.median([r["l_ref"] for r in rr]), reasons))


def queue_drive(arg):
  var, seed = arg
  nq = {"q0": 0, "q50": 5}.get(var, 2)
  dens = (900 / 480.0) * (1 / 3.0 if "real" in var else 1.0)
  rng = np.random.default_rng(4130 + seed)
  cfg = S.make_cfg(speed_std=0.003)
  est = H.HeightEstimator(cfg)
  st = S.Struct.draw(rng)
  qs = list(range(nq)) if var == "q20first" else sorted(rng.choice(NSEG, nq, replace=False).tolist())
  eqs, kinds, out = [], [], []
  for i in range(NSEG):
    isq = i in qs
    share = float(rng.choice([0.35, 0.5, 0.65])) if isq else 0.0
    rec = S.make_scene(rng, cfg, S.Truth(), seconds=SEG, n_obj=int(dens * SEG), mover_frac=share, mover_kind="prop" if var == "q20prop" else "creep", struct=st,
                       car_kind="town_var")[0]
    rec.t[:] = rec.t + i * (SEG + 40.0)
    for p in est.split_stretches(rec):
      e = est.fit_stretch(p)
      eqs.append(e)
      kinds.append((isq, e.stored, e.height - 0.9 if e.stored else np.nan, e.reason))
    if i + 1 in (2, 4, NSEG):
      r = est.result(eqs)
      out.append((6 * (i + 1), r.height - S.effective_height(S.Truth(), cfg, l_ref=r.l_ref), r.sigma_pub, r.n_stretches, r.valid, r.height_pub - 0.9))
  return out, kinds


def queue(a):
  with Pool(a.workers) as pool:
    res = pool.map(queue_drive, [(a.variant, i) for i in range(a.drives)])
  print("== variant %s: %d drives of 60 min (10 segments of 6 min); error = estimate - along-track effective height at the pod's L_REF, + = read high" % (a.variant, a.drives))
  for j, mins in enumerate((12, 24, 60)):
    e = np.array([r[0][j][1] for r in res]) * 100
    n = np.array([r[0][j][3] for r in res])
    v = np.array([r[0][j][4] for r in res])
    p = np.array([r[0][j][5] for r in res]) * 100
    print("  after %2d min: error cm mean %+.2f, median %+.2f, rms %.2f, worst up %+.2f, worst down %+.2f | accepted stretches median %d | valid %d of %d | "
          "published value minus 0.9 m: max %+.1f cm" % (mins, e.mean(), np.median(e), np.sqrt((e ** 2).mean()), e.max(), e.min(), np.median(n), v.sum(), len(v), p.max()))
  K = [k for r in res for k in r[1]]
  for isq in (False, True):
    kk = [k for k in K if k[0] == isq]
    if not kk:
      continue
    st_ = np.array([k[2] for k in kk if k[1]]) * 100
    reasons = {}
    for k in kk:
      reasons[k[3] or "stored"] = reasons.get(k[3] or "stored", 0) + 1
    print("  %s stretches: %d, stored %.0f %%, the stored read median %+.1f cm (sd %.1f), up > 4.5 cm in %.0f %%; reasons %s" % (
        "queue" if isq else "clean", len(kk), 100 * np.mean([k[1] for k in kk]), np.median(st_) if len(st_) else np.nan, st_.std() if len(st_) else np.nan,
        100 * np.mean(st_ > 4.5) if len(st_) else np.nan, reasons))


if __name__ == "__main__":
  ap = argparse.ArgumentParser()
  ap.add_argument("cmd", choices=["rate", "queue"])
  ap.add_argument("variant", nargs="?", default="q20")
  ap.add_argument("--drives", type=int, default=8)
  ap.add_argument("--workers", type=int, default=4)
  a = ap.parse_args()
  rate(a) if a.cmd == "rate" else queue(a)
