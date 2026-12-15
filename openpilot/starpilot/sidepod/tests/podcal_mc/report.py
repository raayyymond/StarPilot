"""Reads results/<set>.jsonl, writes results/<set>.csv and RESULTS.md (pass / fail against each acceptance number of design 10.1, revision 4.4; every row carries its tag: [D] derived, [M] measured target, [R] replaced).
A rule that finds no case is printed as FAILED (`n_cases=0`).  The rules of S2 and the direction step (D5 / D6, never built) are gone with revision 4.4.  A row whose input the
stored rows do not carry (older harness) reads `not recorded` and has no verdict."""
import csv
import json
import os

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.environ.get("MC_OUT") or os.path.join(HERE, "results")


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
      if k not in keys and k != "rng_series":                 # (the per-message ranges stay in the jsonl)
        keys.append(k)
  with open(os.path.join(OUT, f"{name}.csv"), "w", newline="") as f:
    w = csv.DictWriter(f, fieldnames=keys)
    w.writeheader()
    for r in rows:
      w.writerow({k: json.dumps(v) if isinstance(v, (list, dict)) else v for k, v in r.items() if k != "rng_series"})


def pct(x, q):
  return float(np.percentile(x, q)) if len(x) else float("nan")


def dist(x):
  return f"median {pct(x, 50):.1f} / p90 {pct(x, 90):.1f} / max {max(x):.1f} (n={len(x)})" if len(x) else "n=0"


def ok(b):
  return "PASS" if b else "FAIL"


class Table:
  def __init__(self):
    self.rows = []

  def add(self, item, number, measured, passed, tag="", n_cases=None):
    if n_cases is not None:
      measured = f"{measured} [{n_cases} cases]"
      if n_cases == 0:
        passed = False
    res = "n/a" if passed is None else ok(passed)
    if n_cases == 0:
      res = "FAILED (no case)"
    self.rows.append((item, (tag + " " if tag else "") + str(number), measured, res))

  def not_built(self, item, number, tag=""):
    self.rows.append((item, (tag + " " if tag else "") + str(number), "not built: owner (D5 / D6 are not part of this library)", "n/a"))

  def md(self):
    s = ["| item | acceptance | measured | result |", "|---|---|---|---|"]
    for r in self.rows:
      s.append("| " + " | ".join(str(x).replace("|", "/") for x in r) + " |")
    return "\n".join(s)


def coverage_rows(good, T, key, label, lower_axes):
  zs = np.array([r[key] for r in good if r.get(key)])
  if not len(zs):
    return
  for i, ax in enumerate(("roll", "pitch", "yaw")):
    z = zs[:, i]
    cov = [float((z <= k).mean()) * 100 for k in (1, 2, 3)]
    rms = float(np.sqrt(np.mean(z ** 2)))
    low = ax in lower_axes
    T.add(f"sigma coverage {ax}, {label}", f"within 1/2/3 sigma >= 60/90/98 %, rms {'0.4-1.1' if low else '<= 1.1 (no lower bound here)'}",
          f"{cov[0]:.0f}/{cov[1]:.0f}/{cov[2]:.0f} %, rms {rms:.2f} (n={len(z)})", cov[0] >= 60 and cov[1] >= 90 and cov[2] >= 98 and rms <= 1.1 and (rms >= 0.4 or not low),
          "[D]+[M]" if low else "[D]+[R]")


def load_base(name):
  d = os.environ.get("MC_BASE")
  if not d:
    return None
  path = os.path.join(d, f"{name}.jsonl")
  if not os.path.exists(path):
    return None
  with open(path) as f:
    return [json.loads(x) for x in f if x.strip()]


def clean(rows, T, notes):
  allgood = [r for r in rows if not r.get("error")]
  bad = [r for r in rows if r.get("error")]
  if bad:
    notes.append(f"clean: {len(bad)} runs raised: {[r['id'] for r in bad][:5]}")
  good = [r for r in allgood if not r.get("nodm")]
  nodm = [r for r in allgood if r.get("nodm")]
  T.add("clean: runs done", "120 + 20 nodm", f"{len(good)} + {len(nodm)}", len(good) == 120 and len(nodm) == 20, "[D]")
  for nm, g in (("", allgood),):
    wc = sum(r["wrong_confirmed"] for r in g)
    T.add("clean: wrong side confirmed", "0", wc, wc == 0, "[D]")
    T.add("clean: wrong side shown at all (unconfirmed)", "(info)", sum(r["wrong_side_ever"] for r in g), None)
    T.add("clean: moved events", "0", f"{sum(r['moved'] for r in g)} in {sum(1 for r in g if r['moved'])} runs {[r['id'] for r in g if r['moved']][:6]}", sum(r["moved"] for r in g) == 0, "[D]")
    ds = sum(r.get("disturbances", 0) for r in g)
    T.add("clean: disturbances (S1 openings)", "0", f"{ds} in {sum(1 for r in g if r.get('disturbances'))} runs {[r['id'] for r in g if r.get('disturbances')][:6]}", ds == 0, "[D]")
    T.add("clean: range back to zero once above", "0", f"{sum(r['range_back_to_zero'] for r in g)} {[r['id'] for r in g if r['range_back_to_zero']][:6]}", sum(r["range_back_to_zero"] for r in g) == 0, "[D]")
    if all("recal_s" in r for r in g):
      rc = [r["id"] for r in g if r["recal_s"] > 0]
      T.add("clean: once calibrated, the status never reads calibrating again (6.4 a)", "0 runs", f"{len(rc)} runs {rc[:6]}, {sum(r['recal_s'] for r in g):.1f} s", not rc, "[D]")
    else:
      T.add("clean: once calibrated, the status never reads calibrating again (6.4 a)", "0 runs", "not recorded (rows of an older harness)", None, "[D]")
    ylw = [(r["id"], r.get("disagree_s", 0.0)) for r in g if r.get("disagree_s", 0.0) > 0]
    dsum = sum(x for _, x in ylw)
    T.add("clean: yellow (reason sourcesDisagree), summed over the runs, and runs with any", "<= 60 s in at most 5 runs", f"{dsum:.1f} s in {len(ylw)} runs {ylw[:8]}", dsum <= 60.0 and len(ylw) <= 5, "[M]")
  nev = [r for r in allgood if r["t_cal"] is None]
  T.add("every run calibrated within 10 min (stop-and-go included)", "all", f"{len(allgood) - len(nev)}/{len(allgood)} (never: {[(r['id'], r['profile']) for r in nev][:8]})", not nev, "[R]")
  coverage_rows(good, T, "z_10", "10 s after calibrated", ("roll", "pitch", "yaw"))
  coverage_rows(good, T, "z_end", "end", ("roll",))
  coverage_rows(good, T, "z_nopair", "while no lane pair exists (last calibrated sample)", ("roll", "pitch", "yaw"))
  coverage_rows(good, T, "z_with_pairs", "at the end, 3+ lane pairs", ("roll",))
  for prof, lim in (("town", 90), ("straight", 90), ("motorway", 240), ("stopgo", 120)):
    for lab, g in (("", good), (" (nodm)", nodm)):
      rr = [r for r in g if r["profile"] == prof]
      if not rr:
        continue
      t = [r["t_cal"] for r in rr if r["t_cal"] is not None]
      T.add(f"time to calibrated, {prof}{lab}", f"median <= {lim} s" if not lab else "(info; the nodm runs are judged in pairs)", f"{dist(t)}, never {len(rr) - len(t)}",
            (bool(t) and pct(t, 50) <= lim) if not lab else None, "[M]")
  for prof in sorted({r["profile"] for r in good}):
    rr = [r for r in good if r["profile"] == prof]
    t = [r["t_cal"] for r in rr if r["t_cal"] is not None]
    T.add(f"  t_cal {prof}", "(info)", f"{dist(t)}, never {len(rr) - len(t)}/{len(rr)}", None)
  # range against the bar, judged over runs
  q = [(r["id"], k, r["q_cam"][k]) for r in good for k in range(2) if r.get("q_cam") and r["q_cam"][k] is not None]
  if q:
    n = len(q)
    f1 = sum(1 for _, _, x in q if x <= 1.0) / n * 100
    f2 = sum(1 for _, _, x in q if x <= 2.0) / n * 100
    over3 = sorted({i for i, _, x in q if x > 3.0})
    over4 = sorted({i for i, _, x in q if x > 4.0})
    hts = {r["id"]: r.get("height_true_m") for r in good}
    unexplained = [i for i in over3 if hts.get(i) is None or hts[i] >= 0.63]
    T.add("range against the bar: q <= 1.0 (per run and camera)", ">= 60 %", f"{f1:.1f} % of {n} (run, camera) pairs", f1 >= 60, "[D]")
    T.add("range against the bar: q <= 2.0", ">= 90 %", f"{f2:.1f} %", f2 >= 90, "[D]")
    T.add("range against the bar: runs with q > 3.0 / > 4.0", "<= 2 / <= 1 of 140 (a rate)", f"{len(over3)} {over3[:6]} / {len(over4)} {over4[:6]}", len(over3) <= 2 and len(over4) <= 1, "[D]")
    T.add("range against the bar: every run with q > 3.0 has a drawn true height under 0.63 m", "all", f"{len(over3) - len(unexplained)}/{len(over3)} explained; heights {[(i, hts.get(i)) for i in over3][:6]}; defects {unexplained[:6]}", not unexplained, "[D]")
    T.add("  q median / p90 / max", "(info)", dist([x for _, _, x in q]), None)
  tot = sum(r["range_samples"] for r in good)
  pooled = sum(r["range_within_1x"] for r in good) / tot * 100 if tot else float("nan")
  T.add("  pooled share of samples within 1x bar (dropped as a criterion)", "(info)", f"{pooled:.1f} % of {tot} samples; worst sample {max((r['range_worst_ratio'] for r in good), default=0):.2f}x", None)
  # lane test
  for cam in ("front", "rear"):
    v = [r[f"geom_rej_{cam}"] for r in good if r.get(f"geom_rej_{cam}") is not None and r["profile"] not in ("town_nolines",)]
    T.add(f"geometric rejections, {cam}", "mean <= 15 % per camera (pooled over marked runs)", f"mean {np.mean(v) * 100:.1f} %, p90 {pct(v, 90) * 100:.1f} %, max {max(v) * 100:.1f} %" if v else "n=0", bool(v) and float(np.mean(v)) <= 0.15, "[M]")
  dif = [abs(r["geom_rej_front"] - r["geom_rej_rear"]) * 100 for r in good if r.get("geom_rej_front") is not None and r.get("geom_rej_rear") is not None and r["profile"] != "town_nolines"]
  T.add("front vs rear rejection gap", "median <= 5 points", f"median {pct(dif, 50):.1f}, max {max(dif):.1f}" if dif else "n=0", bool(dif) and pct(dif, 50) <= 5, "[M]")
  for prof, lim, lim90 in (("town", 150, 240), ("straight", 90, 180)):
    for lab, g in (("", good), (" (nodm)", nodm)):
      rr = [r for r in g if r["profile"] == prof]
      if not rr:
        continue
      t = [r["t_pairs3"] for r in rr if r["t_pairs3"] is not None]
      T.add(f"3 pair blocks, {prof}{lab}", f"median <= {lim} s, p90 <= {lim90} s" if not lab else "(info; the nodm runs are judged in pairs)", f"{dist(t)}; {len(rr) - len(t)} never",
            (bool(t) and pct(t, 50) <= lim and pct(t, 90) <= lim90) if not lab else None, "[M]")
  # [4.3] the nodm runs are judged in PAIRS against their twin with deviceMotion (same seed)
  byid = {r["id"]: r for r in good}
  from openpilot.starpilot.sidepod.tests.podcal_mc import mc as _mc
  twin = {c["id"]: c["same_as"] for c in _mc.cases("clean") if c.get("same_as")}         # rows of the older harness did not store `same_as`; the case list has it
  diffs = [(r["id"], abs(r["t_pairs3"] - byid[r.get("same_as") or twin[r["id"]]]["t_pairs3"])) for r in nodm
           if (r.get("same_as") or twin.get(r["id"])) in byid and r.get("t_pairs3") is not None and byid[r.get("same_as") or twin[r["id"]]].get("t_pairs3") is not None]
  if diffs:
    dv = [d for _, d in diffs]
    T.add("3 pair blocks, nodm against its twin: every pair within 40 s, median within 10 s", "[D]", f"max {max(dv):.1f} s ({max(diffs, key=lambda x: x[1])[0]}), median {pct(dv, 50):.1f} s, {len(dv)} pairs", max(dv) <= 40 and pct(dv, 50) <= 10, "[D]", n_cases=len(dv))
  else:
    T.add("3 pair blocks, nodm against its twin", "[D]", "no pairs", False, "[D]", n_cases=0)
  bp = [r["b_sq_pitch"] for r in good if r.get("b_sq_pitch") is not None]
  by = [r["b_sq_yaw"] for r in good if r.get("b_sq_yaw") is not None]
  if bp:
    rp, ry = float(np.sqrt(np.mean(bp))), float(np.sqrt(np.mean(by)))
    T.add("B pitch / yaw rms error (while B drives the yaw)", "<= 0.6 deg", f"pitch {rp:.2f}, yaw {ry:.2f} deg ({len(bp)} runs)", rp <= 0.6 and ry <= 0.6, "[M]")
  ends = {}
  for r in allgood:
    ends[r["status_end"]] = ends.get(r["status_end"], 0) + 1
  T.add("status at 10 min", "(info)", ends, None)


def imu(rows, T, notes):
  good = [r for r in rows if not r.get("error")]
  n = len(good)
  hrs = n * 600 / 3600.0
  T.add("imu: simulated hours", "50 h", f"{hrs:.1f} h in {n} runs", n >= 300, "[D]")
  T.add("imu: moved events", "0", f"{sum(r['moved'] for r in good)} in {sum(1 for r in good if r['moved'])} runs {[r['id'] for r in good if r['moved']][:6]}", sum(r["moved"] for r in good) == 0, "[D]")
  mt = max((r["tilt_max"] for r in good), default=0.0)
  T.add("imu: largest tilt change (tiltMaxDeg)", "< 2.0 deg", f"{mt:.2f} deg", mt < 2.0, "[M]")
  hm = max((r.get("handling_max_deg", 0.0) for r in good), default=0.0)
  T.add("imu: largest handling integral (handlingMaxDeg)", "< 2.5 deg", f"{hm:.2f} deg", hm < 2.5, "[D]")
  ds = sum(r.get("disturbances", 0) for r in good)
  T.add("imu: disturbances (S1 openings)", "0", f"{ds} in {sum(1 for r in good if r.get('disturbances'))} runs {[r['id'] for r in good if r.get('disturbances')][:6]}", ds == 0, "[D]")
  sm = max((r.get("s1_max_deg", 0.0) for r in good), default=0.0)
  T.add("imu: largest S1 window sum", "< 0.5 deg", f"{sm:.2f} deg", sm < 0.5, "[M]")
  for prof in sorted({r["profile"] for r in good}):
    rr = [r for r in good if r["profile"] == prof]
    T.add(f"  imu {prof}", "(info)", f"{len(rr) * 10 / 60:.1f} h, moved {sum(r['moved'] for r in rr)}, tilt max {max(r['tilt_max'] for r in rr):.2f}, never calibrated {sum(1 for r in rr if r['t_cal'] is None)}", None)
  T.add("imu: wrong side confirmed", "0", sum(r["wrong_confirmed"] for r in good), sum(r["wrong_confirmed"] for r in good) == 0, "[D]")


def m1(rows, T, notes):
  good = [r for r in rows if not r.get("error")]
  T.add("m1: runs done", "6 x 20", len(good), len(good) == 120, "[D]")
  labs = (("a", "untouched, car standing at the link-up"), ("b", "untouched, link returns while moving"), ("c", "re-seated, true tilt 0.5-0.6 deg"),
          ("d", "re-seated, true tilt 2.4-2.5 deg"), ("e", "re-seated, 1.1-1.2 deg (reported)"), ("f", "re-seated, 1.8-1.9 deg (reported)"))
  for var, lab in labs:
    rr = [r for r in good if r["variant"] == var and r.get("calibrated_before", 1)]            # [4.4] judged on pods that were calibrated before the outage
    ev = [r["id"] for r in rr if r["moved"]]
    mr = [r["m1_reading_deg"] for r in rr if r.get("m1_reading_deg") is not None]
    rd = f"; readings {min(mr):.2f}-{max(mr):.2f} deg" if mr else "; no m1ReadingDeg"
    if var == "d":
      T.add(f"m1 ({var}) {lab}: M1 raised", "20 / 20", f"{len(rr) - len(ev)}... missed {[r['id'] for r in rr if not r['moved']][:6]}{rd}".replace("...", f" of {len(rr)}") if False else f"{len(ev)}/{len(rr)} raised; missed {[r['id'] for r in rr if not r['moved']][:6]}{rd}", len(ev) == len(rr) == 20, "[D]", n_cases=len(rr))
    elif var in ("e", "f"):
      T.add(f"m1 ({var}) {lab}", "(reported: between 0.65 and 2.35 deg either answer is right)", f"{len(ev)} of {len(rr)} raised {ev[:6]}; missed {[r['id'] for r in rr if not r['moved']][:6]}{rd}", None, "[M]", n_cases=len(rr))
    else:
      T.add(f"m1 ({var}) {lab}: false moved", "0", f"{len(ev)} of {len(rr)} {ev[:6]} {[r['moved_kinds'] for r in rr if r['moved']][:4]}{rd}", not ev, "[D]", n_cases=len(rr))
  w = max((r["max_range_before_fresh"] for r in good), default=0.0)
  badr = [r["id"] for r in good if r["max_range_before_fresh"] > 0]
  T.add("m1: range 0 from the link-up until side and A1 are fresh", "0 m in every run", f"worst {w:.2f} m; {len(badr)} runs above 0 {badr[:6]}", not badr, "[D]", n_cases=len(good))
  tf = [r["t_fresh"] for r in good if r["t_fresh"] is not None]
  T.add("  time from link-up to fresh side + A1", "(distribution)", dist(tf), None)
  nc = [r["id"] for r in good if not r["calibrated_before"]]
  T.add("  runs not calibrated before the outage even after 3 redraws (not judged)", "(info)", f"{len(nc)} {nc[:6]}", None)
  rd = [(r["id"], r["attempt"]) for r in good if r.get("attempt")]
  T.add("  runs redrawn (seed + 1000 per attempt) because the pod was not calibrated 7 s before the outage", "(info)", f"{len(rd)} {rd[:8]}", None)


def removal(rows, T, notes):
  good = [r for r in rows if not r.get("error")]
  T.add("removal: runs done", "80", len(good), len(good) == 80, "[D]")
  unp = [r for r in good if r["kind"] == "unplug"]
  hi = [r for r in unp if r.get("group") == "high"]
  lo = [r for r in unp if r.get("group") == "low"]
  mid = [r for r in unp if r.get("group") == "mid"]
  missed = [r["id"] for r in hi if not r["moved"]]
  T.add("removal unplug: M1 for every re-seat of 2.4-4.0 deg of tilt", "all (20)", f"{len(hi) - len(missed)}/{len(hi)} caught; missed {missed[:6]}", not missed, "[D]", n_cases=len(hi))
  below = [r["id"] for r in lo if r["moved"]]
  T.add("removal unplug: no event for 0-0.6 deg of tilt", "none (10)", f"{len(below)} of {len(lo)} {below[:6]}", not below, "[D]", n_cases=len(lo))
  T.add("  removal unplug: 0.7-2.3 deg (reported)", "(either answer is right)", f"{sum(1 for r in mid if r['moved'])} of {len(mid)} raised", None, n_cases=len(mid))
  lu = [r for r in good if "lu_msgs" in r and r.get("calibrated_before")]
  if lu:
    bad = [(r["id"], r["lu_not_recal"], r["lu_status_other"]) for r in lu if r["lu_not_recal"] or r["lu_range_max"] > 0 or r["lu_mount_changed"] or not r["lu_reached_calibrated"]]
    inv = [(r["id"], r["lu_invalid_msgs"], r["lu_invalid"]) for r in lu if r.get("lu_invalid_msgs")]
    T.add("removal, counted link-up without a moved event: status `recalibrating` in every message until `calibrated`, range 0, reason mountChanged absent (a message `invalid` for the mount band is listed, not counted)", "all",
          f"{len(lu) - len(bad)}/{len(lu)}; deviating {bad[:6]}; `invalid` messages listed (not counted): {inv[:6]}", not bad, "[D]", n_cases=len(lu))
  else:
    T.add("removal, counted link-up without a moved event: status `recalibrating` in every message until `calibrated`", "all", "not recorded (rows of an older harness)", None, "[D]")
  det = [r for r in unp if r["moved"]]
  la = [r["latency_from_back"] for r in det if r["latency_from_back"] is not None]
  if det:
    T.add("  latency unplug (from the pod back)", "(distribution)", dist(la), None)
  yo = [r for r in good if r["kind"] == "slide" and r.get("group") == "yawonly"]
  sh = [r for r in good if r["kind"] == "slide" and r.get("group") == "high"]
  bad = [r["id"] for r in yo if r["moved"] or r["max_range_before_fresh"] > 0]
  T.add("removal slide, yaw-only 4 deg: zero moved, range 0 until fresh", "all (10)", f"{len(yo) - len(bad)}/{len(yo)}; wrong {bad[:6]}", not bad, "[D]", n_cases=len(yo))
  ms = [r["id"] for r in sh if not r["moved"]]
  T.add("removal slide with a tilt of 2.4-4.0 deg: M1", "10 / 10", f"{len(sh) - len(ms)}/{len(sh)}; missed {ms[:6]}", not ms, "[D]", n_cases=len(sh))
  rr = [r for r in good if r["kind"] == "cable_in"]
  m3 = [r["id"] for r in rr if not r["m3_in_handling"]]
  T.add("removal cable_in: M3 during the handling", "20 / 20", f"{len(rr) - len(m3)}/{len(rr)}; missed {m3[:6]}", not m3 and len(rr) == 20, "[M]", n_cases=len(rr))
  more = [(r["id"], r["events_in_handling"]) for r in rr if r["events_in_handling"] != 1]
  T.add("removal cable_in: exactly ONE moved event per handling", "all", f"{len(rr) - len(more)}/{len(rr)}; others {more[:6]}", not more, "[D]", n_cases=len(rr))
  la = [r["latency_from_action"] for r in rr if r["latency_from_action"] is not None]
  T.add("  latency cable_in (from the handling start)", "(distribution)", dist(la), None)
  w = max((r["max_range_before_fresh"] for r in good), default=0.0)
  bad = [r["id"] for r in good if r["max_range_before_fresh"] > 0]
  T.add("every counted link-up (unplug, slide) and every handling: range 0 until side and A1 are fresh", "0 m", f"worst {w:.2f} m; {len(bad)} runs above 0 {bad[:6]}", not bad, "[D]")
  tf = [r["t_fresh"] for r in good if r["t_fresh"] is not None]
  T.add("  time from link-up / handling to fresh side + A1", "(distribution)", dist(tf), None)
  zm = [r["z_max_after"] for r in good if r["z_max_after"] is not None]
  over = [r["id"] for r in good if r["z_max_after"] is not None and r["z_max_after"] > 3.0]
  T.add("error <= 3 sigma on every axis afterwards (every sample with range > 0)", "<= 3 (80 / 80)", f"worst {max(zm):.2f}; {len(over)} runs above {over[:6]}; {len(zm)} runs with range" if zm else "n=0", not over, "[M]")
  nr = [r["id"] for r in good if r["n_range_samples"] == 0]
  T.add("  runs that never published range after the event", "(info)", f"{len(nr)} {nr[:6]}", None)
  wc = sum(r["wrong_confirmed"] for r in good)
  T.add("removal: wrong side confirmed", "0", wc, wc == 0, "[D]")
  rw = max((r["range_worst_ratio_after"] for r in good), default=0.0)
  T.add("  worst true position error / bar after the event (not judged: a 1-sigma bar)", "(info)", f"{rw:.2f}x", None, "[R]")
  rd = good
  T.add("redo: resets cleanly (no moved event, flag shown, range 0, progress fresh, calibrated again, flag cleared)", "every run",
        f"moved {sum(r['redo_moved'] for r in rd)}, flagged {sum(r['redo_flagged'] for r in rd)}/{len(rd)}, range 0 {sum(r['redo_range0'] for r in rd)}/{len(rd)}, "
        f"first progress max {max((r['redo_first_progress'] or 0) for r in rd)}, recalibrated {sum(r['redo_recalibrated'] for r in rd)}/{len(rd)}, "
        f"flag cleared {sum(r['redo_flag_cleared'] for r in rd)}/{len(rd)}",
        all(r["redo_moved"] == 0 and r["redo_flagged"] and r["redo_range0"] and r["redo_recalibrated"] and r["redo_flag_cleared"] and (r["redo_first_progress"] or 0) < 100 for r in rd), "[M]")
  tr = [r["redo_t_cal"] for r in rd if r["redo_t_cal"] is not None]
  T.add("  redo: time to calibrated again", "(distribution)", dist(tr), None)


def gentle(rows, T, notes):
  good = [r for r in rows if not r.get("error")]
  T.add("gentle: runs done", "20 fast + 20 slow", f"{sum(1 for r in good if r['speed'] == 'fast')} + {sum(1 for r in good if r['speed'] == 'slow')}", len(good) == 40, "[D]")
  mv = [r["id"] for r in good if r["moved"]]
  T.add("gentle: moved events", "0", f"{len(mv)} {mv[:6]} {[r['moved_kinds'] for r in good if r['moved']][:4]}", not mv, "[D]")
  stb = [r["id"] for r in good if r["status_bad_samples"]]
  T.add("gentle: status calibrated throughout", "all", f"{len(stb)} runs with another status {stb[:6]}", not stb, "[D]")
  rz = [r["id"] for r in good if r["range_zero_samples"]]
  T.add("gentle: range never zero", "all", f"{len(rz)} runs {rz[:6]}", not rz, "[D]")
  fast = [r for r in good if r["speed"] == "fast"]
  slow = [r for r in good if r["speed"] == "slow"]
  op = [r["id"] for r in fast if not r["s1_opened"]]
  T.add("gentle fast: S1 opens during the re-seat", "20 / 20", f"{len(fast) - len(op)}/{len(fast)}; missed {op[:8]}", not op and len(fast) == 20, "[M]")
  off = [(r["id"], r["s1_phi"], r["angle_true"]) for r in fast if r["s1_opened"] and abs(r["s1_phi"] - r["angle_true"]) > 0.3]
  T.add("gentle fast: phi within 0.3 deg of the true rotation angle", "all that opened", f"{len(fast) - len(op) - len(off)}/{len(fast) - len(op)}; off {off[:6]}", not off, "[M]")
  ph = [(round(r["s1_phi"], 2), r["angle_true"]) for r in fast][:20:4]
  notes.append(f"gentle fast: sample of (phi, true angle): {ph}")
  zb = [(r["id"], r["z_max_after"]) for r in fast if r["z_max_after"] > 3.0]
  T.add("gentle fast: error <= 3 sigma on every axis at every later sample", "all", f"{len(zb)} runs beyond {zb[:6]}; worst {max((r['z_max_after'] for r in fast), default=0):.2f}", not zb, "[D]")
  wr = [(r["id"], r["yaw_e_max_after"], r["yaw_e_before"], r["rdev"][2]) for r in slow if r["yaw_e_max_after"] > abs(r["yaw_e_before"]) + abs(r["rdev"][2]) + 0.3]
  T.add("gentle slow: yaw error never above (before + shift + 0.3 deg)", "all", f"{len(slow) - len(wr)}/{len(slow)}; above {wr[:6]}", not wr, "[D]")
  nb = [(r["id"], r["yaw_back_within_1deg_s"]) for r in slow if r["yaw_back_within_1deg_s"] is None or r["yaw_back_within_1deg_s"] > 300.0]
  bk = [r["yaw_back_within_1deg_s"] for r in slow if r["yaw_back_within_1deg_s"] is not None]
  T.add("gentle slow: yaw error back within 1.0 deg of its value before the shift within 300 s of the shift's end", "20 / 20", f"{len(slow) - len(nb)}/{len(slow)}; {dist(bk)}; late {nb[:6]}", not nb and len(slow) == 20, "[M]", n_cases=len(slow))
  T.add("gentle slow: the same, median", "<= 150 s", f"median {pct(bk, 50):.1f} s" if bk else "n=0", bool(bk) and pct(bk, 50) <= 150.0, "[M]")
  for sp, g, lim in (("fast", fast, 60.0), ("slow", slow, 600.0)):
    ys = sum(r.get("disagree_s", 0.0) for r in g)
    yr = [(r["id"], r.get("disagree_s")) for r in g if r.get("disagree_s", 0.0) > 0]
    T.add(f"gentle {sp}: yellow (sourcesDisagree) seconds, summed", f"<= {lim:.0f} s", f"{ys:.1f} s in {len(yr)} runs", ys <= lim, "[M]")
  for sp, g in (("fast", fast), ("slow", slow)):
    ex = [r for r in g if r.get("sd_before_m", 1.0) < 0.4]
    exs = sum(r.get("over_bar_s", 0.0) for r in ex)
    T.add(f"  gentle {sp}: seconds beyond the sideways bar at the published range, runs under 0.4 m before the turn (reported, not judged)", "(info)", f"{exs:.1f} s in {len(ex)} runs", None)
    zu = [r["z_over3_until"] for r in g if r["z_over3_until"] is not None]
    T.add(f"  gentle {sp}: time until error / sigma stays under 3 (reported, not judged)", "(info)", f"{len(zu)} of {len(g)} runs ever above 3; {dist(zu)}", None)
    T.add(f"  gentle {sp}: largest error / sigma, largest sideways / fore-aft error (reported, not judged)", "(info)",
          f"z max {max((r['z_max_after'] for r in g), default=0):.2f}; sideways max {max((r['sd_max_m'] for r in g), default=0):.2f} m; fore-aft max {max((r['fa_max_m'] for r in g), default=0):.2f} m", None)
  T.add("  gentle: disturbances opened in total (info)", "(info)", sum(r["disturbances_total"] for r in good), None)


def creep(rows, T, notes):
  good = [r for r in rows if not r.get("error")]
  T.add("creep: runs done", "20", len(good), len(good) == 20, "[D]")
  mv = [r["id"] for r in good if r["moved"]]
  T.add("creep: moved events", "0", f"{len(mv)} {mv[:6]}", not mv, "[D]", n_cases=len(good))
  stb = [r["id"] for r in good if r["status_bad_samples"]]
  T.add("creep: status calibrated throughout", "all", f"{len(stb)} runs with another status {stb[:6]}", not stb, "[D]", n_cases=len(good))
  big = [r for r in good if r["lines"] and abs(r["rdev"][2]) >= 3.0 and r["kind"] == "yaw"]
  w60 = [r["id"] for r in big if r["yaw_back_within_1deg_s"] is None or r["yaw_back_within_1deg_s"] > 60.0]
  w240 = [(r["id"], r["yaw_back_within_1deg_s"]) for r in big if r["yaw_back_within_1deg_s"] is None or r["yaw_back_within_1deg_s"] > 240.0]
  bk = [r["yaw_back_within_1deg_s"] for r in big if r["yaw_back_within_1deg_s"] is not None]
  T.add("creep, lane lines and 3 deg or more: yaw back within 1.0 deg of its value before, within 60 s of the end in at least 9 of 12", ">= 9 / 12", f"{len(big) - len(w60)}/{len(big)}; {dist(bk)}; later {w60[:8]}", len(big) - len(w60) >= 9, "[M]", n_cases=len(big))
  T.add("creep, the same, within 240 s in all", "all (12 / 12)", f"{len(big) - len(w240)}/{len(big)}; never or late {w240[:6]}", not w240, "[M]", n_cases=len(big))
  ys = sum(r.get("disagree_s", 0.0) for r in good)
  T.add("creep: yellow (sourcesDisagree) seconds, summed over the 20 runs", "<= 600 s", f"{ys:.1f} s in {sum(1 for r in good if r.get('disagree_s', 0) > 0)} runs", ys <= 600.0, "[M]")
  for kind in ("yaw", "mixed", "nolines"):
    rr = [r for r in good if r["kind"] == kind]
    bk = [r["yaw_back_within_1deg_s"] for r in rr if r["yaw_back_within_1deg_s"] is not None]
    T.add(f"  creep {kind}: yaw back within 1.0 deg (reported)", "(info)", f"{len(bk)}/{len(rr)} back; {dist(bk)}; never {[r['id'] for r in rr if r['yaw_back_within_1deg_s'] is None][:6]}", None)
  for sz in (2.0, 3.0, 4.0):
    rr = [r for r in good if r["kind"] == "yaw" and abs(r["rdev"][2]) == sz and r["cdur"] == 20.0]
    bk = [r["yaw_back_within_1deg_s"] for r in rr if r["yaw_back_within_1deg_s"] is not None]
    T.add(f"  creep {sz:.0f} deg in 20 s: time back within 1.0 deg after the end (reported)", "(info)", f"{len(bk)}/{len(rr)} back; {dist(bk)}", None)
  ex = [r for r in good if r.get("sd_before_m", 1.0) < 0.4]
  T.add("  creep: seconds beyond the sideways bar, runs under 0.4 m before the turn (reported)", "(info)", f"{sum(r['over_bar_s'] for r in ex):.1f} s in {len(ex)} runs", None)
  T.add("  creep: seconds with error over 3 sigma, all runs (reported)", "(info)", f"{sum(r['z_over3_s'] for r in good):.1f} s", None)
  T.add("  creep: redrawn runs", "(info)", [(r["id"], r["attempt"]) for r in good if r["attempt"]], None)


def wash(rows, T, notes):
  good = [r for r in rows if not r.get("error")]
  T.add("wash: runs done", "36", len(good), len(good) == 36, "[D]")
  p1 = [r for r in good if r["push"] == 1.0]
  bad = [r["id"] for r in p1 if r["moved"]]
  T.add("wash, pushes of 1.0 deg: zero moved", "0", f"{len(bad)} of {len(p1)} {bad[:6]}", not bad, "[D]", n_cases=len(p1))
  p5 = [r for r in good if r["push"] == 5.0]
  nm = [r["id"] for r in p5 if not r["m3"]]
  T.add("wash, pushes of 5.0 deg: moved (M3)", "all (12)", f"{len(p5) - len(nm)}/{len(p5)}; none in {nm[:6]}", not nm, "[D]", n_cases=len(p5))
  ne = [(r["id"], r["moved"]) for r in p5 if r["moved"] != 1]
  T.add("wash, pushes of 5.0 deg: mountEvents rises by exactly 1 per wash", "all", f"{len(p5) - len(ne)}/{len(p5)}; others {ne[:6]}", not ne, "[D]", n_cases=len(p5))
  p2 = [r for r in good if r["push"] == 2.5]
  T.add("  wash, pushes of 2.5 deg (either; reported)", "(info)", f"{sum(1 for r in p2 if r['moved'])} of {len(p2)} raised; events {[r['moved'] for r in p2]}", None, n_cases=len(p2))
  ev = [r for r in good if r["moved"]]
  r0 = [r["id"] for r in ev if r["max_range_before_fresh"] > 0]
  T.add("wash: in every run with an event the range is 0 from the event until side and A1 are fresh", "0 m", f"{len(ev) - len(r0)}/{len(ev)}; above 0 in {r0[:6]}", not r0, "[D]", n_cases=len(ev))
  z = [(r["id"], r["z_max_60_after"]) for r in good if r["z_max_60_after"] > 3.0]
  T.add("wash: error within 3 sigma on every axis from 60 s after the wash's end", "all", f"{len(good) - len(z)}/{len(good)}; beyond {z[:6]}; worst {max((r['z_max_60_after'] for r in good), default=0):.2f}", not z, "[D]", n_cases=len(good))
  tc = [r["t_drive_off_to_calibrated"] for r in good if r["t_drive_off_to_calibrated"] is not None]
  T.add("  wash: time from driving off to calibrated (reported)", "(info)", dist(tc), None)
  T.add("  wash: wrong side confirmed", "0", sum(r["wrong_confirmed"] for r in good), sum(r["wrong_confirmed"] for r in good) == 0, "[D]")


def people(rows, T, notes):
  good = [r for r in rows if not r.get("error")]
  T.add("people: runs done", "20", len(good), len(good) == 20, "[D]")
  mv = [r["id"] for r in good if r["moved"]]
  T.add("people: zero moved in all 20", "0", f"{len(mv)} {mv[:6]}", not mv, "[D]", n_cases=len(good))
  un = [r for r in good if r["variant"] == "untouched"]
  tu = [r for r in good if r["variant"] == "turned"]
  ds = [r["id"] for r in un if r["disturbances"]]
  T.add("people untouched: disturbances = 0", "0", f"{len(ds)} of {len(un)} {ds[:6]}", not ds, "[D]", n_cases=len(un))
  if un and all("yaw_end_dev_deg" in r for r in un):
    ye = [(r["id"], r["yaw_end_dev_deg"]) for r in un if r["yaw_end_dev_deg"] > 1.0]
    T.add("people untouched: the yaw error at the end within 1.0 deg of its value before the stop", "10 / 10", f"{len(un) - len(ye)}/{len(un)}; beyond {ye[:6]}", not ye, "[D]", n_cases=len(un))
  else:
    T.add("people untouched: the yaw error at the end within 1.0 deg of its value before the stop", "10 / 10", "not recorded (rows of an older harness)", None, "[D]")
  if tu and all("yaw_back_after_drive_off_s" in r for r in tu):
    nv = [(r["id"], r["yaw_back_after_drive_off_s"]) for r in tu if r["yaw_back_after_drive_off_s"] is None or r["yaw_back_after_drive_off_s"] > 120.0]
    bk = [r["yaw_back_after_drive_off_s"] for r in tu if r["yaw_back_after_drive_off_s"] is not None]
    T.add("people turned: the yaw error back within 1.0 deg of its value before the turn within 120 s of driving off, never = 0", "10 / 10", f"{len(tu) - len(nv)}/{len(tu)}; {dist(bk)}; late or never {nv[:6]}", not nv, "[M]", n_cases=len(tu))
    op = [r for r in tu if r["s1_opened"]]
    zb = [(r["id"], r["z_max_after_s1"]) for r in op if r["z_max_after_s1"] is not None and r["z_max_after_s1"] > 3.0]
    T.add("people turned, where S1 opened: error <= 3 sigma on every axis at every sample after it", "all", f"{len(op) - len(zb)}/{len(op)} (S1 opened in {len(op)} of {len(tu)}); beyond {zb[:6]}", not zb, "[D]", n_cases=len(op))
    no = [r for r in tu if not r["s1_opened"]]
    # [4.5] ruling 4: the verdict row "S1 did not open: yaw back within 300 s" is DROPPED (no such case exists; the slow-turn row of `gentle` tests the rule); the count is printed
    T.add("  people turned: runs where S1 did not open (count; the verdict row 'where S1 did not open: yaw back within 300 s' is DROPPED by revision 4.5)", "(info)", f"{len(no)} of {len(tu)} {[r['id'] for r in no][:6]}", None)
    T.add("  people turned: S1 phi where opened (reported)", "(info)", [r["s1_phi"] for r in op], None)
    T.add("  people turned: largest error / sigma after the turn; seconds beyond the sideways bar; yellow seconds (reported)", "(info)",
          f"z max {max((r['z_max_after_turn'] for r in tu), default=0):.2f}; beyond bar {sum(r['over_bar_s'] for r in tu):.1f} s; yellow {sum(r['disagree_s'] for r in tu):.1f} s", None)
  else:
    T.add("people turned: the yaw error back within 1.0 deg within 120 s of driving off", "10 / 10", "not recorded (rows of an older harness)", None, "[M]")


def signerr(rows, T, notes):
  allg = [r for r in rows if not r.get("error")]
  good = [r for r in allg if not r.get("form1")]
  f1 = [r for r in allg if r.get("form1")]
  T.add("signerr: runs done", "30 + 10 form-1-alone", f"{len(good)} + {len(f1)}", len(good) == 30 and len(f1) == 10, "[D]")
  c = sum(r["confirmed_ever"] for r in allg)
  T.add("signerr: confirmed (all 40)", "0", c, c == 0, "[D]")
  cal = sum(r["calibrated_ever"] for r in allg)
  T.add("signerr: calibrated ever", "(info)", cal, None)
  from openpilot.starpilot.sidepod.tests.podcal_mc import mc as _mc
  cases = {c["id"]: c for c in _mc.cases("signerr")}
  for r in allg:
    if "lever_x_m" not in r:                                  # rows of an older harness: the lever is a function of the seed
      r["lever_x_m"] = round(_mc.signerr_lever(cases[r["id"]]), 3)
  long_ = [r for r in good if abs(r["lever_x_m"]) >= 0.6]
  short = [r for r in good if abs(r["lever_x_m"]) < 0.6]
  late = [(r["id"], r["contra_after_move"]) for r in long_ if r["contra_after_move"] is None or r["contra_after_move"] > 120.0]
  la = [r["contra_after_move"] for r in long_ if r["contra_after_move"] is not None]
  T.add("signerr: sideContradicted within 120 s of first movement, runs whose true lever arm has an x part of at least 0.6 m", "all", f"{len(long_) - len(late)}/{len(long_)}; delay {dist(la)}; late {late[:8]}", not late, "[M]", n_cases=len(long_))
  T.add("  signerr: runs with a lever x part under 0.6 m (reported; only 'never confirmed' is a rule for them)", "(info)",
        [(r["id"], r["lever_x_m"], r["contra_after_move"], r["confirmed_ever"]) for r in short], None)
  fl = [r["contra_after_move"] for r in f1 if r["contra_after_move"] is not None]
  T.add("signerr form 1 alone: time to sideContradicted by the lane correlation", "(reported, not judged)", f"{len(fl)}/{len(f1)} contradicted; {dist(fl)}", None, "[M]")
  mr = max((r["max_range"] for r in allg), default=0.0)
  T.add("signerr: range ever shown", "(0 expected)", f"{mr:.2f} m", mr == 0.0)
  ends = {}
  for r in allg:
    k = (r["profile"], r["chain"], r["status_end"], r["reasons_end"], bool(r.get("form1")))
    ends[k] = ends.get(k, 0) + 1
  for k, v in sorted(ends.items(), key=str):
    T.add(f"  ends: {k[0]}/{k[1]}{' form1' if k[4] else ''}", "(how each run ends)", f"{v} x status {k[2]} reasons {k[3]}", None)


def knock(rows, T, notes):
  good = [r for r in rows if not r.get("error")]
  ks = [k for r in good for k in r["knocks"]]
  T.add("knock: runs / knocks", "20 / 40", f"{len(good)} / {len(ks)}", len(good) == 20 and len(ks) == 40, "[D]")
  # (1)
  T.add("knock (1): moved events", "0", sum(r["moved"] for r in good), sum(r["moved"] for r in good) == 0, "[D]")
  if all("status_bad_samples" in r for r in good):
    stb = [r["id"] for r in good if r.get("status_bad_samples")]
    T.add("knock (1): status calibrated throughout", "all", f"{len(stb)} runs with another status {stb[:6]}", not stb, "[D]")
    rz = [r["id"] for r in good if r.get("range_zero_samples")]
    T.add("knock (1): range never zero", "all", f"{len(rz)} runs {rz[:6]}", not rz, "[D]")
  else:
    T.add("knock (1): status calibrated throughout", "all", "not recorded (rows of an older harness)", None, "[D]")
    T.add("knock (1): range never zero", "all", "not recorded (rows of an older harness)", None, "[D]")
  # (2)
  ta = [k["t_applied"] for k in ks if k["t_applied"] is not None]
  never = len(ks) - len(ta)
  T.add("knock (2): tilt applied within 5.0 s", "all", f"{sum(1 for x in ta if x <= 5.0)}/{len(ks)}; {dist(ta)}; never {never}", never == 0 and all(x <= 5.0 for x in ta), "[R]")
  # (3)
  bad = [(r["id"], k["tk"], k["z_all"]) for r in good for k in r["knocks"] if k["z_all"] > 3.0]
  T.add("knock (3): error <= 3 sigma on every axis at every sample from 0.75 s after the knock, yellow or not", "<= 3", f"{len(bad)}/{len(ks)} knocks beyond {bad[:6]}; worst {dist([k['z_all'] for k in ks])}", not bad, "[D]", n_cases=len(ks))
  # (4b)
  if all("ylw_short_m" in k for k in ks):
    yk = [(r["id"], k) for r in good for k in r["knocks"] if k["n_ylw_nopend"] > 0]
    yb = [(i, k["tk"], k["ylw_short_m"]) for i, k in yk if k["ylw_short_m"] > 1e-9]
    T.add("knock (4b): while yellow and not pending, the range is not more than 0.5 m below min(range before, rule (2) of 2.2 for the true yaw error + 0.5 deg)", "all", f"{len(yk) - len(yb)}/{len(yk)} knocks with such samples; below {yb[:6]}", not yb, "[D]", n_cases=len(yk))
  else:
    T.add("knock (4b): while yellow and not pending, the range is not more than 0.5 m below min(range before, rule (2) of 2.2 for the true yaw error + 0.5 deg)", "all", "not recorded (rows of an older harness)", None, "[D]")
  # (4c)
  dr = [(r["id"], k["tk"], k["range_before"], k["drop_clear"] if "drop_clear" in k else k["drop"]) for r in good for k in r["knocks"]]     # older rows:  is the same quantity
  over05 = [x for x in dr if x[3] > 0.5 + 1e-9]
  over15 = [x for x in dr if x[3] > 1.5 + 1e-9]
  T.add("knock (4c): otherwise (not yellow, not pending) not more than 0.5 m below the range before, in at least 36 of 40 knocks", ">= 36 / 40", f"{len(dr) - len(over05)}/{len(dr)}; lower {over05[:6]}", len(dr) - len(over05) >= 36, "[M]", n_cases=len(dr))
  T.add("knock (4c): never more than 1.5 m below", "none", f"{len(over15)} {over15[:4]}; drop {dist([x[3] for x in dr])}", not over15, "[M]", n_cases=len(dr))
  # (5)
  ytot = sum(k["dis_s"] for k in ks)
  ylong = [(r["id"], k["tk"], k["dis_s"]) for r in good for k in r["knocks"] if k["dis_s"] > 120.0]
  ny = sum(1 for k in ks if k["dis_s"] > 0)
  T.add("knock (5): yellow seconds summed over the 40 knocks", "<= 240 s", f"{ytot:.1f} s after {ny} knocks; moving {sum(k.get('dis_moving_s', 0) for k in ks):.1f} s, standing {sum(k.get('dis_standing_s', 0) for k in ks):.1f} s", ytot <= 240.0, "[M]")
  T.add("knock (5): yellow seconds after any one knock", "<= 120 s", f"longest {max((k['dis_s'] for k in ks), default=0):.1f} s; above {ylong[:4]}", not ylong, "[M]")
  dl = [(r["id"], k["tk"], k["dis_last"], k["t_closed"]) for r in good for k in r["knocks"] if k.get("dis_last") is not None and (k["t_closed"] is None or k["dis_last"] > k["t_closed"] + 5.0)]
  T.add("knock (5): yellow ends by the time the ring replacement closes (+5 s)", "all", f"{len(dl)} knocks later {dl[:6]}", not dl, "[D]", n_cases=ny)
  # (6)
  pk = [(r["id"], k["tk"], k["pitch_excess"]) for r in good for k in r["knocks"] if k.get("pitch_excess") is not None]
  pb = [x for x in pk if x[2] > 1e-9]
  if not all("pitch_excess" in k for k in ks):
    T.add("knock (6): B keeps the pitch: with 3 or more pairs, at every sample after the application that is not yellow, pitch sigma <= hypot(0.5, s / sqrt(n), pending) + 0.005 deg", "all", "not recorded (rows of an older harness)", None, "[D]")
  else:
   T.add("knock (6): B keeps the pitch: with 3 or more pairs, at every sample after the application that is not yellow, pitch sigma <= hypot(0.5, s / sqrt(n), pending) + 0.005 deg", "all",
         f"{len(pk) - len(pb)}/{len(pk)} knocks with such samples; above {pb[:6]}; largest excess {max((x[2] for x in pk), default=0.0):.3f} deg", not pb, "[D]", n_cases=len(pk))
  # (7)
  nc = [k for k in ks if k["t_closed"] is None]
  tc = [k["t_closed"] for k in ks if k["t_closed"] is not None]
  T.add("knock (7): ring replacement closed by count (the time is reported)", "all closed", f"{len(ks) - len(nc)}/{len(ks)} closed; {dist(tc)}", not nc, "[R]")
  for prof in ("town", "straight"):
    t = [k["t_applied"] for r in good if r["profile"] == prof for k in r["knocks"] if k["t_applied"] is not None]
    T.add(f"  applied-latency {prof}", "(distribution)", dist(t), None)


def side(rows, T, notes):
  good = [r for r in rows if not r.get("error")]
  T.add("side: runs done", "1000", len(good), len(good) == 1000, "[D]")
  pull = [r for r in good if r["t_first_pull"] is not None]
  straight = [r for r in pull if (r.get("yaw_first2_dps") or 0.0) < 10.0]
  turning = [r for r in pull if (r.get("yaw_first2_dps") or 0.0) >= 10.0]
  dec = [r for r in pull if r["decided_lag"] is not None]
  w = sum(r["wrong"] for r in good)
  T.add("side: decided wrong", "0", w, w == 0, "[D]")
  lag = [r["decided_lag"] for r in dec]
  late = lambda rr, lim: [r["id"] for r in rr if r["decided_lag"] is None or r["decided_lag"] > lim]
  l5, l6 = late(straight, 5.0), late(straight, 6.0)
  share = (len(straight) - len(l5)) / max(len(straight), 1) * 100
  T.add("side, straight pull-aways (>= 2 m/s^2 for >= 3.0 s, yaw rate under 10 deg/s in the first 2 s): within 5.0 s", ">= 99 %", f"{share:.2f} % of {len(straight)}; lag {dist([r['decided_lag'] for r in straight if r['decided_lag'] is not None])}; late {l5[:6]}", share >= 99, "[M]", n_cases=len(straight))
  T.add("side, straight pull-aways: within 6.0 s, all", "all", f"{len(straight) - len(l6)}/{len(straight)}; late {l6[:6]}", not l6, "[M]", n_cases=len(straight))
  l8 = late(turning, 8.0)
  T.add("side, turning pull-aways (yaw rate 10 deg/s or more in the first 2 s): within 8.0 s, all", "all; their number is printed", f"{len(turning) - len(l8)}/{len(turning)}; lag {dist([r['decided_lag'] for r in turning if r['decided_lag'] is not None])}; late {l8[:6]}", not l8, "[M]", n_cases=len(turning))
  l57 = late(turning, 5.7)
  T.add("  side, turning pull-aways within 5.7 s (design 15, point 6; reported)", "(info)", f"{len(turning) - len(l57)}/{len(turning)}; late {l57[:6]}", None)
  T.add("  side: drives with no qualifying pull-away in 150 s", "(info)", len(good) - len(pull), None)
  nm = sum(r["not_mounted"] for r in good)
  T.add("side: notMounted ever", "0", nm, nm == 0, "[D]")
  wc = sum(r["wrong_confirmed"] for r in good)
  conf = [r for r in good if r["t_confirmed"] is not None and r["t_confirmed"] <= 120.0]
  T.add("side: form 2 confirms 0 wrong", "0", wc, wc == 0, "[D]")
  T.add("side: form 2 confirms >= 93 % within 120 s", ">= 93 %", f"{len(conf) / len(good) * 100:.1f} %", len(conf) / len(good) >= 0.93, "[M]")


def pubrot(name, good, T):
  """[4.5] the row "published rotation" of 10.1 for every set: between two consecutive messages that are both `calibrated` with equal `mountEvents`, `rpy` and every
  `vehicleFromCamera` turn by at most 0.2 deg (+0.01 deg for float32) and `position` does not change; the first `calibrated` message after any other status
  carries the estimate itself (residual 0).  Reported: seconds with a residual and seconds of them with a range below the range before the residual began"""
  if not good:
    return
  if not all("pub_max_deg" in r for r in good):
    T.add(f"published rotation ({name}): at most 0.2 deg per message, position unchanged", "0 violations", "not recorded (rows of an older harness)", None, "[D]")
    return
  mx = [r["pub_max_deg"] for r in good]
  bad = [(r["id"], r["pub_max_deg"]) for r in good if r["pub_viol"] > 0 or r["pub_max_deg"] > 0.21 or r["pub_pos_max"] > 1e-9]
  T.add(f"published rotation ({name}): between consecutive calibrated messages with equal mountEvents, at most 0.2 deg (+0.01), position unchanged", "0 violations",
        f"{len(bad)} runs above {bad[:6]}; largest change per run: median {pct(mx, 50):.3f} / max {max(mx):.3f} deg; position {max(r['pub_pos_max'] for r in good):.3f} m", not bad, "[D]", n_cases=len(good))
  fr = [(r["id"], r["pub_first_resid_deg"]) for r in good if r["pub_first_resid_deg"] > 1e-3]
  nf = sum(1 for r in good if r["pub_first_n"])
  if nf:                                                          # (a set whose pod never reaches `calibrated`, signerr, has no such message: the row is not made)
    T.add(f"published rotation ({name}): the first calibrated message after any other status carries the estimate itself", "residual 0",
          f"{len(fr)} runs with a residual {fr[:6]}", not fr, "[D]", n_cases=nf)
  rs = [r["resid_s"] for r in good]
  if all("slew_cost_s" in r for r in good):
    cs = [r["slew_cost_s"] for r in good]
    cm = [r["slew_cost_max_m"] for r in good]
    T.add(f"published rotation, range cost ({name}): per run, seconds in which the published range is below the range the same message carries without the residual, and the largest difference",
          "(info, no bar)", f"residual {pct(rs, 50):.1f} median / {max(rs):.1f} max s; cost seconds median {pct(cs, 50):.2f} / p90 {pct(cs, 90):.2f} / max {max(cs):.2f}; "
          f"runs affected {sum(1 for x in cs if x > 0)} of {len(good)}; largest difference per run median-of-affected {pct([m for m in cm if m > 0], 50) if any(m > 0 for m in cm) else 0:.1f} / max {max(cm):.1f} m; "
          f"runs with 1.0 m or more {sum(1 for m in cm if m >= 1.0)}", None)
  else:
    rl = [r["resid_lower_s"] for r in good]
    T.add(f"  published rotation ({name}): seconds per run with a residual; of them with a range below the range before (reported, no bar)", "(info)",
          f"residual {pct(rs, 50):.1f} median / {max(rs):.1f} max s; range lower {pct(rl, 50):.1f} median / {max(rl):.1f} max s, by at most {max(r['resid_lower_max_m'] for r in good):.1f} m", None)


def recal_info(name, good, T):
  """[4.4] whether the status reads `calibrating` after `calibrated` in ANY run (judged in clean; elsewhere reported: after a counted event it is by design)"""
  pubrot(name, good, T)
  if name == "clean" or not good or not all("recal_s" in r for r in good):
    return
  rc = [(r["id"], r["recal_s"]) for r in good if r["recal_s"] > 0]
  ev = [x for x in rc if next(r for r in good if r["id"] == x[0]).get("moved", 0)]
  T.add("  status calibrating after calibrated, any run (reported)", "(info)", f"{len(rc)} of {len(good)} runs {rc[:8]}; of them with a moved event (by design) {len(ev)}", None)


def paired_md():
  """[4.6] the range cost of the slew alone, from PAIRED runs: the same seeds with (OUT/<set>.jsonl) and without the slew (OUT/noslew/<set>.jsonl, run with MC_NOSLEW=1).
  Per run: the seconds in which the published range is below the range of the unslewed run in the same message, and the largest difference; the per-message ranges are
  kept as `rng_series` (one character per message, 48 + 2 x range).  The library's own counterfactual (`slew_cost_s`: the range of the same message without the residual)
  is compared with it run by run."""
  out = []
  for name, _ in SECTIONS:
    a = {r["id"]: r for r in load(name) if not r.get("error") and r.get("rng_series")}
    path = os.path.join(OUT, "noslew", f"{name}.jsonl")
    if not a or not os.path.exists(path):
      continue
    b = {}
    with open(path) as f:
      for line in f:
        try:
          r = json.loads(line)
        except Exception:
          continue
        if not r.get("error") and r.get("rng_series"):
          b[r["id"]] = r
    ids = sorted(set(a) & set(b))
    if not ids:
      continue
    cs, cm, diff_cf = [], [], []
    for i in ids:
      pa, pb = a[i]["rng_series"].split("|"), b[i]["rng_series"].split("|")          # one piece per drive of the run
      d = []
      for sa, sb in zip(pa, pb):
        d += [(ord(sb[k]) - ord(sa[k])) * 0.5 for k in range(min(len(sa), len(sb)))]
      cs.append(0.25 * sum(1 for x in d if x > 0))
      cm.append(max([x for x in d if x > 0], default=0.0))
      diff_cf.append(abs(cs[-1] - a[i].get("slew_cost_s", cs[-1])))
    nz = [m for m in cm if m > 0]
    out.append(f"| {name} | {len(ids)} | {pct(cs, 50):.2f} / {pct(cs, 90):.2f} / {max(cs):.2f} | {sum(1 for x in cs if x > 0)} | "
               f"{pct(nz, 50) if nz else 0:.1f} / {max(cm):.1f} | {sum(1 for m in cm if m >= 1.0)} | {sum(1 for x in diff_cf if x > 0.26)} |")
  if not out:
    return []
  return ["## slew cost, paired runs (design 10.1 [4.6])", "",
          "Method: every run listed was driven twice with the same seed, once with the slew (`results/`) and once with it switched off (`MC_NOSLEW=1`, `results/noslew/`; the "
          "estimate, the rings and the events do not depend on the slew, so the unslewed run is the library as it was before revision 4.5).  Cost of the slew alone = per run the "
          "seconds in which the published range of the slewed run is lower than the range of the unslewed run in the same message (4 Hz), and the largest such difference.  "
          "The per-message ranges of the paired runs are kept at a resolution of 0.5 m (the published range moves in 0.05 m/s steps while the ceiling rises), so a difference below 0.25 m is not seen in the paired result; the library counterfactual is exact, and therefore a little higher (a few messages per run).  The last column counts the runs in which the library's own counterfactual (the range of the same message without the residual) differs from the paired result by more than one message.", "",
          "| set | paired runs | cost seconds per run: median / p90 / max | runs affected | largest difference per affected run: median / max (m) | runs with 1.0 m or more | runs where the counterfactual differs |",
          "|---|---|---|---|---|---|---|"] + out + [""]


SECTIONS = (("clean", clean), ("imu", imu), ("m1", m1), ("removal", removal), ("gentle", gentle), ("creep", creep), ("wash", wash), ("people", people),
            ("signerr", signerr), ("knock", knock), ("side", side))


def main():
  md = ["# podcal revision 4.5: Monte-Carlo results", "", "Generated by `report.py` from `results/*.jsonl` (raw per-run rows in `results/*.csv`). "
        "Library under test: the tree at the commit that contains this file. Driver: `mc.py`. Every case is seeded (the seed is in the row). "
        "Tags (design 10.1): [D] derived by construction, [M] measured target, [R] replaced. A rule that finds no case is FAILED.", ""]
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
    recal_info(name, [r for r in rows if not r.get("error")], T)
    md += [T.md(), ""] + [f"- {n}" for n in notes] + [""]
    errs = [r for r in rows if r.get("error")]
    if errs:
      md += [f"{len(errs)} runs raised; first: `{errs[0]['id']}`", "", "```", errs[0]["error"], "```", ""]
  md += paired_md()
  with open(os.path.join(HERE if OUT == os.path.join(HERE, "results") else OUT, "RESULTS.md"), "w") as f:
    f.write("\n".join(md) + "\n")
  print("wrote RESULTS.md")


if __name__ == "__main__":
  main()
