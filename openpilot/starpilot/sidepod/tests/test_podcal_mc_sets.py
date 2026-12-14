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
