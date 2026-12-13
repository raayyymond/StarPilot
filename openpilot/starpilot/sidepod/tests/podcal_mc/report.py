"""Reads results/<set>.jsonl, writes results/<set>.csv and RESULTS.md (pass / fail against each acceptance number of design 10.1, rev 4)."""
import csv
import json
import os

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "results")


def load(name):
  path = os.path.join(OUT, f"{name}.jsonl")
  rows = []
  if os.path.exists(path):
    with open(path) as f:
      for line in f:
        try:
          rows.append(json.loads(line))
        except Exception:
          pass
  return rows


def write_csv(name, rows):
  if not rows:
    return
  keys = []
  for r in rows:
    for k in r:
      if k not in keys:
        keys.append(k)
  with open(os.path.join(OUT, f"{name}.csv"), "w", newline="") as f:
    w = csv.DictWriter(f, fieldnames=keys)
    w.writeheader()
    for r in rows:
      w.writerow({k: json.dumps(v) if isinstance(v, (list, dict)) else v for k, v in r.items()})


def pct(x, q):
  return float(np.percentile(x, q)) if len(x) else float("nan")


def dist(x):
  return f"median {pct(x, 50):.1f} / p90 {pct(x, 90):.1f} / max {max(x):.1f} (n={len(x)})" if len(x) else "n=0"


def ok(b):
  return "PASS" if b else "FAIL"


class Table:
  def __init__(self):
    self.rows = []

  def add(self, item, number, measured, passed):
    self.rows.append((item, number, measured, "n/a" if passed is None else ok(passed)))

  def md(self):
    s = ["| item | acceptance | measured | result |", "|---|---|---|---|"]
    for r in self.rows:
      s.append("| " + " | ".join(str(x).replace("|", "/") for x in r) + " |")
    return "\n".join(s)


def clean(rows, T, notes):
  good = [r for r in rows if not r.get("error")]
  bad = [r for r in rows if r.get("error")]
  if bad:
    notes.append(f"clean: {len(bad)} runs raised: {[r['id'] for r in bad][:5]}")
  n = len(good)
  T.add("clean: runs done", "120", n, n == 120)
  T.add("clean: wrong side confirmed", "0", sum(r["wrong_confirmed"] for r in good), sum(r["wrong_confirmed"] for r in good) == 0)
  T.add("clean: wrong side shown at all (unconfirmed)", "(info)", sum(r["wrong_side_ever"] for r in good), None)
  T.add("clean: moved events", "0", f"{sum(r['moved'] for r in good)} in {sum(1 for r in good if r['moved'])} runs", sum(r["moved"] for r in good) == 0)
  T.add("clean: range back to zero once above", "0", sum(r["range_back_to_zero"] for r in good), sum(r["range_back_to_zero"] for r in good) == 0)
  # sigma coverage per axis
  for key, label in (("z_10", "10 s after calibrated"), ("z_end", "end")):
    zs = np.array([r[key] for r in good if r.get(key)])
    if not len(zs):
      continue
    for i, ax in enumerate(("roll", "pitch", "yaw")):
      z = zs[:, i]
      cov = [float((z <= k).mean()) * 100 for k in (1, 2, 3)]
      rms = float(np.sqrt(np.mean(z ** 2)))
      T.add(f"sigma coverage {ax}, {label}", "within 1/2/3 sigma >= 60/90/98 %, rms 0.4-1.1",
            f"{cov[0]:.0f}/{cov[1]:.0f}/{cov[2]:.0f} %, rms {rms:.2f} (n={len(z)})", cov[0] >= 60 and cov[1] >= 90 and cov[2] >= 98 and 0.4 <= rms <= 1.1)
  for key, label in (("z_nopair", "while no lane pair exists (last calibrated sample)"), ("z_with_pairs", "at the end, 3+ lane pairs")):
    zs = np.array([r[key] for r in good if r.get(key)])
    if not len(zs):
      continue
    for i, ax in enumerate(("roll", "pitch", "yaw")):
      z = zs[:, i]
      cov = [float((z <= k).mean()) * 100 for k in (1, 2, 3)]
      rms = float(np.sqrt(np.mean(z ** 2)))
      T.add(f"sigma coverage {ax}, {label}", "within 1/2/3 sigma >= 60/90/98 %, rms 0.4-1.1",
            f"{cov[0]:.0f}/{cov[1]:.0f}/{cov[2]:.0f} %, rms {rms:.2f} (n={len(z)})", cov[0] >= 60 and cov[1] >= 90 and cov[2] >= 98 and 0.4 <= rms <= 1.1)
  # time to calibrated
  for prof, lim in (("town", 90), ("straight", 90), ("motorway", 240)):
    rr = [r for r in good if r["profile"] == prof]
    t = [r["t_cal"] for r in rr if r["t_cal"] is not None]
    T.add(f"time to calibrated, {prof}", f"median <= {lim} s", f"{dist(t)}, never {len(rr) - len(t)}", bool(t) and pct(t, 50) <= lim)
  marked = [r for r in good if r["profile"] != "town_nolines"]
  nev = [r for r in marked if r["t_cal"] is None]
  T.add("marked / cornering runs calibrated within 10 min", "all", f"{len(marked) - len(nev)}/{len(marked)} (never: {[ (r['id'], r['profile']) for r in nev][:6]})", not nev)
  for prof in sorted({r["profile"] for r in good}):
    rr = [r for r in good if r["profile"] == prof]
    t = [r["t_cal"] for r in rr if r["t_cal"] is not None]
    T.add(f"  t_cal {prof}", "(info)", f"{dist(t)}, never {len(rr) - len(t)}/{len(rr)}", None)
  # range vs bar
  per = [r["range_within_1x"] / r["range_samples"] for r in good if r["range_samples"]]
  tot = sum(r["range_samples"] for r in good)
  pooled = sum(r["range_within_1x"] for r in good) / tot * 100 if tot else float("nan")
  low = [r["id"] for r in good if r["range_samples"] and r["range_within_1x"] / r["range_samples"] < 0.68]
  T.add("range within 1x bar, per run", ">= 68 % of samples", f"{len(low)} runs below; min {min(per) * 100:.0f} % over {len(per)} runs" if per else "n=0", not low)
  T.add("range within 1x bar, pooled", ">= 85 %", f"{pooled:.1f} % of {tot} samples", pooled >= 85)
  w = max((r["range_worst_ratio"] for r in good), default=0.0)
  T.add("range: sample beyond 2x bar", "none", f"worst {w:.2f}x bar", w <= 2.0)
  # lane test
  for cam in ("front", "rear"):
    v = [r[f"geom_rej_{cam}"] for r in good if r.get(f"geom_rej_{cam}") is not None and r["profile"] not in ("town_nolines",)]
    T.add(f"geometric rejections, {cam}", "<= 15 % per camera (pooled over marked runs)", f"mean {np.mean(v) * 100:.1f} %, p90 {pct(v, 90) * 100:.1f} %, max {max(v) * 100:.1f} %" if v else "n=0",
          bool(v) and float(np.mean(v)) <= 0.15)
  dif = [abs(r["geom_rej_front"] - r["geom_rej_rear"]) * 100 for r in good if r.get("geom_rej_front") is not None and r.get("geom_rej_rear") is not None and r["profile"] != "town_nolines"]
  T.add("front vs rear rejection gap", "<= 5 points", f"median {pct(dif, 50):.1f}, max {max(dif):.1f}" if dif else "n=0", bool(dif) and pct(dif, 50) <= 5)
  for prof, lim in (("town", 150), ("straight", 90)):
    rr = [r for r in good if r["profile"] == prof]
    t = [r["t_pairs3"] for r in rr if r["t_pairs3"] is not None]
    inn = sum(1 for x in t if x <= lim)
    T.add(f"3 pair blocks by {lim} s, {prof}", "per design", f"{inn}/{len(rr)} runs; times {dist(t)}", inn == len(rr))
  bp = [r["b_sq_pitch"] for r in good if r.get("b_sq_pitch") is not None]
  by = [r["b_sq_yaw"] for r in good if r.get("b_sq_yaw") is not None]
  if bp:
    rp, ry = float(np.sqrt(np.mean(bp))), float(np.sqrt(np.mean(by)))
    T.add("B pitch / yaw rms error (while B drives the yaw)", "<= 0.6 deg", f"pitch {rp:.2f}, yaw {ry:.2f} deg ({len(bp)} runs)", rp <= 0.6 and ry <= 0.6)
  ends = {}
  for r in good:
    ends[r["status_end"]] = ends.get(r["status_end"], 0) + 1
  T.add("status at 10 min", "(info)", ends, None)


def imu(rows, T, notes):
  good = [r for r in rows if not r.get("error")]
  n = len(good)
  hrs = n * 600 / 3600.0
  T.add("imu: simulated hours", "50 h", f"{hrs:.1f} h in {n} runs", n >= 300)
  T.add("imu: moved events", "0", f"{sum(r['moved'] for r in good)} in {sum(1 for r in good if r['moved'])} runs", sum(r["moved"] for r in good) == 0)
  mt = max((r["tilt_max"] for r in good), default=0.0)
  T.add("imu: largest tilt change", "< 1.8 deg", f"{mt:.2f} deg", mt < 1.8)
  for prof in sorted({r["profile"] for r in good}):
    rr = [r for r in good if r["profile"] == prof]
    T.add(f"  imu {prof}", "(info)", f"{len(rr) * 10 / 60:.1f} h, moved {sum(r['moved'] for r in rr)}, tilt max {max(r['tilt_max'] for r in rr):.2f}, never calibrated {sum(1 for r in rr if r['t_cal'] is None)}", None)
  T.add("imu: wrong side confirmed", "0", sum(r["wrong_confirmed"] for r in good), sum(r["wrong_confirmed"] for r in good) == 0)


def removal(rows, T, notes):
  good = [r for r in rows if not r.get("error")]
  T.add("removal: runs done", "80", len(good), len(good) == 80)
  for kind in ("unplug", "cable_in", "slide"):
    rr = [r for r in good if r["kind"] == kind]
    must = [r for r in rr if r["must_catch"]]
    missed = [r["id"] for r in must if not r["moved"]]
    det = [r for r in rr if r["moved"]]
    T.add(f"removal {kind}: re-seat above 1.5 deg tilt gives moved", "all", f"{len(must) - len(missed)}/{len(must)} caught; {len(det)} of {len(rr)} flagged in all; missed {missed[:6]}", not missed)
    la = [r["latency_from_action"] for r in det if r["latency_from_action"] is not None]
    lb = [r["latency_from_back"] for r in det if r["latency_from_back"] is not None]
    if det:
      T.add(f"  latency {kind} (from the action start / from the pod back)", "(distribution)", f"{dist(la)} / {dist(lb)}", None)
  w = max((r["max_range_before_fresh"] for r in good), default=0.0)
  bad = [r["id"] for r in good if r["max_range_before_fresh"] > 0]
  T.add("every counted link-up: range 0 until side and A1 are fresh", "0 m", f"worst {w:.2f} m; {len(bad)} runs above 0 {bad[:6]}", not bad)
  tf = [r["t_fresh"] for r in good if r["t_fresh"] is not None]
  T.add("  time from link-up to fresh side + A1", "(distribution)", dist(tf), None)
  zm = [r["z_max_after"] for r in good if r["z_max_after"] is not None]
  over = [r["id"] for r in good if r["z_max_after"] is not None and r["z_max_after"] > 3.0]
  T.add("error <= 3 sigma on every axis afterwards (every sample with range > 0)", "<= 3", f"worst {max(zm):.2f}; {len(over)} runs above {over[:6]}; {len(zm)} runs with range", not over)
  nr = [r["id"] for r in good if r["n_range_samples"] == 0]
  T.add("  runs that never published range after the link-up", "(info)", f"{len(nr)} {nr[:6]}", None)
  wc = sum(r["wrong_confirmed"] for r in good)
  T.add("removal: wrong side confirmed", "0", wc, wc == 0)
  rw = max((r["range_worst_ratio_after"] for r in good), default=0.0)
  T.add("removal: worst true position error / bar after the link-up", "(info; no sample beyond 2x)", f"{rw:.2f}x", rw <= 2.0)
  rd = [r for r in good]
  T.add("redo: resets cleanly (no moved event, flag shown, range 0, progress fresh, calibrated again, flag cleared)", "every run",
        f"moved {sum(r['redo_moved'] for r in rd)}, flagged {sum(r['redo_flagged'] for r in rd)}/{len(rd)}, range 0 {sum(r['redo_range0'] for r in rd)}/{len(rd)}, "
        f"first progress max {max((r['redo_first_progress'] or 0) for r in rd)}, recalibrated {sum(r['redo_recalibrated'] for r in rd)}/{len(rd)}, "
        f"flag cleared {sum(r['redo_flag_cleared'] for r in rd)}/{len(rd)}",
        all(r["redo_moved"] == 0 and r["redo_flagged"] and r["redo_range0"] and r["redo_recalibrated"] and r["redo_flag_cleared"] and (r["redo_first_progress"] or 0) < 100 for r in rd))
  tr = [r["redo_t_cal"] for r in rd if r["redo_t_cal"] is not None]
  T.add("  redo: time to calibrated again", "(distribution)", dist(tr), None)


def signerr(rows, T, notes):
  good = [r for r in rows if not r.get("error")]
  T.add("signerr: runs done", "30", len(good), len(good) == 30)
  c = sum(r["confirmed_ever"] for r in good)
  T.add("signerr: confirmed", "0", c, c == 0)
  cal = sum(r["calibrated_ever"] for r in good)
  T.add("signerr: calibrated ever", "(info)", cal, None)
  late = [r["id"] for r in good if r["contra_after_move"] is None or r["contra_after_move"] > 120.0]
  la = [r["contra_after_move"] for r in good if r["contra_after_move"] is not None]
  T.add("signerr: sideContradicted within 120 s of first movement", "all", f"{len(good) - len(late)}/{len(good)}; delay {dist(la)}; late {late[:8]}", not late)
  mr = max((r["max_range"] for r in good), default=0.0)
  T.add("signerr: range ever shown", "(0 expected)", f"{mr:.2f} m", mr == 0.0)
  ends = {}
  for r in good:
    k = (r["profile"], r["chain"], r["status_end"], r["reasons_end"])
    ends[k] = ends.get(k, 0) + 1
  for k, v in sorted(ends.items()):
    T.add(f"  ends: {k[0]}/{k[1]}", "(how each run ends)", f"{v} x status {k[2]} reasons {k[3]}", None)


def knock(rows, T, notes):
  good = [r for r in rows if not r.get("error")]
  ks = [k for r in good for k in r["knocks"]]
  T.add("knock: runs / knocks", "20 / 40", f"{len(good)} / {len(ks)}", len(good) == 20 and len(ks) == 40)
  T.add("knock: moved events", "0", sum(r["moved"] for r in good), sum(r["moved"] for r in good) == 0)
  ta = [k["t_applied"] for k in ks if k["t_applied"] is not None]
  never = len(ks) - len(ta)
  T.add("knock: tilt applied within 4.5 s", "all (knocks at steady moments)", f"{sum(1 for x in ta if x <= 4.5)}/{len(ks)}; {dist(ta)}; never {never}", never == 0 and all(x <= 4.5 for x in ta))
  for prof in ("town", "straight"):
    t = [k["t_applied"] for r in good if r["profile"] == prof for k in r["knocks"] if k["t_applied"] is not None]
    T.add(f"  applied-latency {prof}", "(distribution)", dist(t), None)
  low = [(k["range_before"], k["range_min_after"]) for k in ks if k["range_min_after"] < min(7.5, k["range_before"]) - 0.01]
  mins = [k["range_min_after"] for k in ks]
  btw = [k["range_min_between"] for k in ks]
  T.add("knock: range never below 7.5 m because of the knock (except between detection and application)", "no drop",
        f"{len(low)} knocks lowered it after application; min after {min(mins):.1f} m; min between detection and application {min(btw):.1f} m; range before: median {pct([k['range_before'] for k in ks], 50):.1f} m",
        not low)
  zm = [k["z_max_after"] for k in ks]
  bad = [k for k in zm if k > 3.0]
  T.add("knock: error <= 3 sigma on every axis from the first detection on", "<= 3", f"{len(bad)}/{len(ks)} knocks beyond; worst |e|/sigma per knock: {dist(zm)}", not bad)
  cl = sum(k["knock_cleared_90s"] for k in ks)
  T.add("knock: ring re-centred (knock inflation cleared) within 90 s", "all", f"{cl}/{len(ks)}", cl == len(ks))


def side(rows, T, notes):
  good = [r for r in rows if not r.get("error")]
  T.add("side: runs done", "1000", len(good), len(good) == 1000)
  pull = [r for r in good if r["t_first_pull"] is not None]
  dec = [r for r in pull if r["decided_lag"] is not None]
  w = sum(r["wrong"] for r in good)
  T.add("side: decided wrong", "0", w, w == 0)
  lag = [r["decided_lag"] for r in dec]
  late = [r["id"] for r in pull if r["decided_lag"] is None or r["decided_lag"] > 5.0]
  T.add("side: decided within 5 s of the first pull-away from rest (>= 2 m/s^2 for >= 2.5 s)", "all drives that have one",
        f"{len(pull) - len(late)}/{len(pull)} drives with a qualifying pull-away ({len(good) - len(pull)} had none in 150 s); lag {dist(lag)}; late {late[:6]}", not late)
  nm = sum(r["not_mounted"] for r in good)
  T.add("side: notMounted ever", "0", nm, nm == 0)
  wc = sum(r["wrong_confirmed"] for r in good)
  conf = [r for r in good if r["t_confirmed"] is not None and r["t_confirmed"] <= 120.0]
  T.add("side: Form 2 confirms 0 wrong", "0", wc, wc == 0)
  T.add("side: Form 2 confirms >= 95 % within 120 s", ">= 95 %", f"{len(conf) / len(good) * 100:.1f} %", len(conf) / len(good) >= 0.95)


SECTIONS = (("clean", clean), ("imu", imu), ("removal", removal), ("signerr", signerr), ("knock", knock), ("side", side))


def main():
  md = ["# podcal revision 4: Monte-Carlo results", "", "Generated by `report.py` from `results/*.jsonl` (raw per-run rows in `results/*.csv`). "
        "Library under test: the tree at the commit that contains this file. Driver: `mc.py`. Every case is seeded (the seed is in the row).", ""]
  for name, fn in SECTIONS:
    rows = load(name)
    write_csv(name, rows)
    md.append(f"## {name} ({len(rows)} runs)")
    md.append("")
    if not rows:
      md += ["not run", ""]
      continue
    T, notes = Table(), []
    fn(rows, T, notes)
    md += [T.md(), ""] + [f"- {n}" for n in notes] + [""]
    errs = [r for r in rows if r.get("error")]
    if errs:
      md += [f"{len(errs)} runs raised; first: `{errs[0]['id']}`", "", "```", errs[0]["error"], "```", ""]
  with open(os.path.join(HERE, "RESULTS.md"), "w") as f:
    f.write("\n".join(md) + "\n")
  print("wrote RESULTS.md")


if __name__ == "__main__":
  main()
