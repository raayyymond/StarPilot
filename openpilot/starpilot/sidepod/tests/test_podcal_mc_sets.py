"""R4d D1: the Monte-Carlo sets and rules of design 10.1 (revision 4.3): their size and their reporting, not their results."""
import collections

from openpilot.starpilot.sidepod.tests.podcal_mc import mc, report


def test_the_sets_of_10_1_have_their_sizes():
  assert {n: len(mc.cases(n)) for n in ("clean", "imu", "m1", "removal", "gentle", "creep", "wash", "people", "signerr", "knock", "side")} == \
      dict(clean=140, imu=300, m1=120, removal=80, gentle=40, creep=20, wash=36, people=20, signerr=40, knock=20, side=1000)


def test_m1_has_the_six_bands_and_removals_are_drawn_by_tilt():
  m1 = collections.Counter(c["variant"] for c in mc.cases("m1"))
  assert m1 == {v: 20 for v in "abcdef"}
  lo = {v: (min(c["tilt_true"] for c in mc.cases("m1") if c["variant"] == v), max(c["tilt_true"] for c in mc.cases("m1") if c["variant"] == v)) for v in "cdef"}
  assert 0.5 <= lo["c"][0] and lo["c"][1] <= 0.6 and 2.4 <= lo["d"][0] and lo["d"][1] <= 2.5 and lo["e"][1] <= 1.2 and lo["f"][0] >= 1.8
  g = collections.Counter((c["kind"], c["group"]) for c in mc.cases("removal"))
  assert g == {("unplug", "high"): 20, ("unplug", "low"): 10, ("unplug", "mid"): 10, ("cable_in", "handled"): 20, ("slide", "yawonly"): 10, ("slide", "high"): 10}
  import math
  for c in [c for c in mc.cases("removal") if c["kind"] != "cable_in"]:
    t = math.hypot(c["rdev"][0], c["rdev"][1])
    lo_, hi_ = {"high": (2.4, 4.0), "low": (0.0, 0.6), "mid": (0.7, 2.3), "yawonly": (0.0, 0.0)}.get(c["group"], (0.0, 4.0))
    assert lo_ - 1e-2 <= t <= hi_ + 1e-2, (c["id"], t)


def test_a_rule_that_finds_no_case_is_printed_as_failed():
  T = report.Table()
  T.add("rule", "all", "0 of 0", True, "[D]", n_cases=0)
  T.add("rule 2", "all", "3 of 3", True, "[D]", n_cases=3)
  assert T.rows[0][3] == "FAILED (no case)" and T.rows[1][3] == "PASS"


def test_the_side_set_splits_straight_and_turning_pull_aways():
  rows = [dict(id=f"s{i}", t_first_pull=10.0, yaw_first2_dps=(3.0 if i else 15.0), decided_lag=4.0, wrong=0, wrong_confirmed=0, t_confirmed=30.0, not_mounted=0) for i in range(1000)]
  T = report.Table()
  report.side(rows, T, [])
  items = {r[0]: r for r in T.rows}
  assert any("turning" in k and "1 cases" in items[k][2] for k in items)
  none_turning = [dict(r, yaw_first2_dps=1.0) for r in rows]
  T2 = report.Table()
  report.side(none_turning, T2, [])
  assert [r for r in T2.rows if "turning" in r[0]][0][3] == "FAILED (no case)"


# ---- revision 4.4, package R4e E1: harness corrections
def _clean_rows():
  import json
  import os
  with open(os.path.join(os.path.dirname(report.__file__), "results", "clean.jsonl")) as f:           # stored rows (any harness version): the shapes the rules read
    return [json.loads(x) for x in f if x.strip()]


def test_the_people_runs_last_640_s():
  assert {c["dur"] for c in mc.cases("people")} == {640}


def test_the_nodm_runs_are_judged_only_in_pairs_and_their_absolute_rows_have_no_verdict():
  T = report.Table()
  report.clean(_clean_rows(), T, [])
  nodm_rows = [r for r in T.rows if "(nodm)" in r[0] and ("time to calibrated" in r[0] or "3 pair blocks" in r[0])]
  assert len(nodm_rows) == 4 and all(r[3] == "n/a" for r in nodm_rows)
  pair = [r for r in T.rows if "against its twin" in r[0]][0]
  assert pair[3] == "PASS" and "20 cases" in pair[2]                          # the twin is read from the case list when the row has no 


def test_clean_yellow_is_at_most_60_s_in_at_most_5_runs():
  def judge(secs):
    rows = [dict(r, disagree_s=0.0) for r in _clean_rows()]
    for i, x in enumerate(secs):
      rows[i]["disagree_s"] = x
    T = report.Table()
    report.clean(rows, T, [])
    return [r for r in T.rows if "yellow" in r[0]][0][3]
  assert judge([12.0] * 5) == "PASS" and judge([12.0] * 6) == "FAIL" and judge([61.0]) == "FAIL" and judge([60.0]) == "PASS"


def _knock_rows(drops, ylw=0.0):
  rows = []
  for i in range(20):
    ks = [dict(tk=100.0 + 200 * j, tilt=1.0, yaw=1.0, t_applied=2.5, range_before=8.0, drop_clear=drops[2 * i + j], n_clear=100, range_min_pending=6.0, ylw_short_m=-99.0,
               n_ylw_nopend=0, z_all=1.5, t_detected=0.5, pairs_before=5, pitch_excess=-0.005, n_pitch=50, t_closed=30.0, dis_s=ylw, dis_moving_s=ylw, dis_standing_s=0.0,
               dis_last=None) for j in range(2)]
    rows.append(dict(id=f"knock-{i:03d}", set="knock", profile="town", moved=0, knocks=ks, status_bad_samples=0, range_zero_samples=0))
  return rows


def test_the_knock_range_rule_is_36_of_40_within_0_5_m_and_never_1_5_m_below():
  def row(drops, item):
    T = report.Table()
    report.knock(_knock_rows(drops), T, [])
    return [r for r in T.rows if item in r[0]][0][3]
  ok = [0.0] * 40
  assert row(ok, "in at least 36 of 40") == "PASS"
  assert row([0.7] * 4 + [0.0] * 36, "in at least 36 of 40") == "PASS"
  assert row([0.7] * 5 + [0.0] * 35, "in at least 36 of 40") == "FAIL"
  assert row([1.6] + [0.0] * 39, "never more than 1.5 m") == "FAIL" and row([1.5] + [0.0] * 39, "never more than 1.5 m") == "PASS"


def test_the_knock_yellow_bars_are_240_s_summed_and_120_s_after_any_one():
  def row(ylw, item):
    T = report.Table()
    rows = _knock_rows([0.0] * 40)
    for r in rows[:len(ylw)]:
      r["knocks"][0]["dis_s"] = ylw[rows.index(r)]
    report.knock(rows, T, [])
    return [r for r in T.rows if item in r[0]][0][3]
  assert row([100.0, 100.0, 40.0], "summed over the 40 knocks") == "PASS" and row([100.0, 100.0, 41.0], "summed over the 40 knocks") == "FAIL"
  assert row([120.0], "after any one knock") == "PASS" and row([120.5], "after any one knock") == "FAIL"
