"""The measured values behind section 15 of the design (revision 4.4), from one results directory (full sets):

    python -m openpilot.starpilot.sidepod.tests.podcal_mc.section15 DIR
"""
import sys

import numpy as np

from openpilot.starpilot.sidepod.tests.podcal_mc import report


def main():
  report.OUT = sys.argv[1]
  L = {n: [r for r in report.load(n) if not r.get("error")] for n, _ in report.SECTIONS}
  out = []
  kn = [k for r in L["knock"] for k in r["knocks"]]
  if kn:
    ys = [k["dis_s"] for k in kn]
    drop = "drop_clear" if "drop_clear" in kn[0] else "drop"
    out.append(f"1 knocks: yellow {sum(ys):.1f} s after {sum(1 for y in ys if y > 0)} of {len(kn)} knocks, longest {max(ys):.1f} s; moving {sum(k.get('dis_moving_s', 0) for k in kn):.1f} s, standing {sum(k.get('dis_standing_s', 0) for k in kn):.1f} s")
    dips = [(r["id"], k["tk"], k[drop]) for r in L["knock"] for k in r["knocks"] if k[drop] > 0.5 + 1e-9]
    out.append(f"2 knocks whose range dips more than 0.5 m below the range before (outside yellow and pending): {len(dips)} of {len(kn)} {dips[:8]}; worst {max(k[drop] for k in kn):.2f} m")
  g = L["gentle"]
  if g:
    fast = [r for r in g if r["speed"] == "fast"]
    slow = [r for r in g if r["speed"] == "slow"]
    out.append(f"3 quick re-seats (gentle fast): yellow {sum(r.get('disagree_s', 0) for r in fast):.1f} s in {sum(1 for r in fast if r.get('disagree_s', 0) > 0)} runs; slow: {sum(r.get('disagree_s', 0) for r in slow):.1f} s in {sum(1 for r in slow if r.get('disagree_s', 0) > 0)} runs")
    bk = [r["yaw_back_within_1deg_s"] for r in slow if r["yaw_back_within_1deg_s"] is not None]
    out.append(f"4 slow turn corrected within 1.0 deg: {len(bk)}/{len(slow)} runs, median {np.median(bk):.0f} s, p90 {np.percentile(bk, 90):.0f} s, max {max(bk):.0f} s")
  sd = L["side"]
  if sd:
    pull = [r for r in sd if r["t_first_pull"] is not None]
    turning = [r for r in pull if (r.get("yaw_first2_dps") or 0.0) >= 10.0]
    ok = [r for r in turning if r["decided_lag"] is not None and r["decided_lag"] <= 5.7]
    lags = [r["decided_lag"] for r in turning if r["decided_lag"] is not None]
    out.append(f"5 turning pull-aways decided within 5.7 s: {len(ok)} of {len(turning)}; max {max(lags):.1f} s, median {np.median(lags):.1f} s; late {[r['id'] for r in turning if r['decided_lag'] is None or r['decided_lag'] > 5.7][:8]}")
  c = L["clean"]
  if c:
    base = [r for r in c if not r.get("nodm")]
    yl = [(r["id"], r["disagree_s"]) for r in c if r.get("disagree_s", 0) > 0]
    n60 = [(i, s) for i, s in yl if s >= 60.0]
    out.append(f"6 clean set ({len(c)} runs): yellow {sum(s for _, s in yl):.1f} s in {len(yl)} runs {yl[:10]}; runs with 60 s or more: {len(n60)}")
  rec = []
  for name, rows in L.items():
    for r in rows:
      if r.get("recal_s", 0) > 0:
        rec.append((name, r["id"], r["recal_s"], r.get("moved", 0)))
  out.append(f"7 status calibrating after calibrated: {len(rec)} runs {rec[:12]}  (name, id, seconds, moved events in the run; a counted event resets by design)")
  moved = {}
  for name, rows in L.items():
    moved[name] = sum(r.get("moved", 0) for r in rows if not (name in ("removal", "m1") or (name == "wash" and r.get("push", 0) >= 2.5) or (name == "m1")))
  w = L["wash"]
  wash5 = [r["moved"] for r in w if r["push"] == 5.0]
  wash1 = [r["moved"] for r in w if r["push"] == 1.0]
  fal = {k: v for k, v in moved.items() if v}
  out.append(f"8 false 'Pod moved' events in the sets that must have none (clean, imu, gentle, creep, people, signerr, knock, wash 1.0 deg): {fal if fal else 0}; wash 5.0 deg events per wash {wash5}; wash 1.0 deg {wash1}")
  m1 = L["m1"]
  fm1 = [(r["id"], r["moved"]) for r in m1 if r["variant"] in "abc" and r["moved"]]
  out.append(f"  m1 (a)(b)(c) false events: {fm1}; (d) raised {sum(1 for r in m1 if r['variant'] == 'd' and r['moved'])} of {sum(1 for r in m1 if r['variant'] == 'd' and r.get('calibrated_before', 1))}")
  pe = L["people"]
  if pe and all("yaw_back_after_drive_off_s" in r for r in pe):
    tu = [r for r in pe if r["variant"] == "turned"]
    bk = [r["yaw_back_after_drive_off_s"] for r in tu if r["yaw_back_after_drive_off_s"] is not None]
    out.append(f"9 people turned: yaw right again after driving off {len(bk)}/{len(tu)} runs, median {np.median(bk) if bk else float('nan'):.0f} s, max {max(bk) if bk else float('nan'):.0f} s (bar 120 s); S1 opened in {sum(r['s1_opened'] for r in tu)}")
  print("\n".join(out))


if __name__ == "__main__":
  main()
