"""podcal package R4d (design revision 4.3): the uncontested items, one red test each (D2, D7, D8, D9)."""
import math

import numpy as np
import pytest

from openpilot.starpilot.sidepod.podcal import budget, fusion as fu, rot
from openpilot.starpilot.sidepod.podcal.facade import PodCalibrator
from openpilot.starpilot.sidepod.podcal.msg import Reason, Status
from openpilot.starpilot.sidepod.tests import podcal_sim as ps

D = math.pi / 180
R_VW = np.eye(3)
SIG_BG = dict(roll=1.0 * D, pitch=0.5 * D, yaw=0.6 * D, height=0.10, x=0.30, y=0.06)         # the B-and-G state of 2.2
SIG_A1 = dict(roll=1.5 * D, pitch=0.9 * D, yaw=1.0 * D, height=0.10, x=0.30, y=0.06)         # A1 only


# ------------------------------------------------------------------ D2: the error sum of 2.2 rule (2)
@pytest.mark.parametrize("step,expected", [(1.5, 8.0), (2.0, 7.0), (3.0, 5.0), (4.0, 4.0), (5.0, 3.0)])
def test_B1_a_measured_yaw_step_adds_straight_onto_the_root_sum(step, expected):
  assert budget.trusted_range(SIG_BG, dict(yaw=step * D)) == expected


@pytest.mark.parametrize("step,expected", [(2.0, 5.5), (3.0, 4.0), (4.0, 3.5), (5.0, 2.5)])
def test_B1b_the_same_from_the_A1_only_state(step, expected):
  assert budget.trusted_range(SIG_A1, dict(yaw=step * D)) == expected


def test_B1c_no_bias_is_the_old_budget():
  assert budget.trusted_range(SIG_BG) == 8.0 and budget.trusted_range(SIG_BG, dict(roll=0.0, pitch=0.0, yaw=0.0)) == 8.0


def test_fusion_estimate_separates_the_measured_steps_from_the_sigmas():
  f = fu.Fusion()
  rng = np.random.default_rng(0)
  for _ in range(8):
    f.add_a1(rot.from_euler(*(rng.normal(0, 0.3 * D, 3))), R_VW)
  est0 = f.estimate(R_VW)
  assert np.allclose(est0.bias, 0.0) and np.allclose(est0.sigma_rss, est0.sigma)
  f.add_a1(rot.from_euler(0, 0, 20 * D), R_VW)
  f.add_a1(rot.from_euler(0, 0, -40 * D), R_VW)                            # a yaw step of the A1 ring in disagreement
  est = f.estimate(R_VW)
  assert est.sources_disagree and est.bias[2] / D > 15.0 and est.bias[0] / D < 5.0
  assert est.sigma[2] / D > 15.0                                         # the published sigma keeps the step in it
  assert est.sigma_rss[2] / D < 2.0                                       # the range root-sums what is left
  f2 = fu.Fusion()
  for _ in range(8):
    f2.add_a1(np.eye(3), R_VW)
  f2.pending_tilt = 1.0 * D
  e2 = f2.estimate(R_VW)
  assert np.allclose(e2.bias, 0.0)                                       # the pending tilt stays a root-summed sigma (7.3 table; see test_B4)
  assert e2.sigma_rss[1] > e2.sigma_settled_rss[1] and e2.bias_settled[1] == 0.0


@pytest.fixture(scope="module")
def bg_state():
  """a calibrated pod in the B-and-G state (3 lane pairs, range 8.0 m), jig record, the CI drive's fixed priors"""
  inj = ps.Inject(comma_roll_deg=1.0, pos_x_err=0.0, pos_y_err=0.0, pos_height_err=0.0)
  scn = ps.Scenario(profile="straight", duration_s=700, seed=3, inject=inj, pods=(ps.PodSpec("P0", "left", dev_deg=(1.0, -2.0, 3.0)),))
  cal = PodCalibrator("P0", factory_source="jig", factory_crc=1)
  res = ps.drive(scn, {"P0": cal})
  t, out = res.steps[-1]
  assert out["P0"].status == Status.calibrated and out["P0"].cameras[0].trustedRangeM == 8.0 and cal.fusion.bp.count >= 3
  return cal, t


def test_B2_a_B_ring_disagreeing_by_3_deg_in_yaw_publishes_5_m(bg_state):
  import copy
  cal0, t = bg_state
  cal = copy.deepcopy(cal0)
  cal.fusion.bp.disagree = 3.0 * D
  cal.fusion.bp_step = np.array([3.0 * D, 0.0])                            # (azimuth, elevation) step of the pair blocks
  cal.est_dirty = True
  p = cal.step(t + 0.25)
  assert p.status == Status.calibrated and Reason.sourcesDisagree in p.reasons
  assert [c.trustedRangeM for c in p.cameras] == [5.0, 5.0]


def test_B3_an_applied_knock_of_2_deg_without_a_ring_disagreement_leaves_the_range(bg_state):
  import copy
  cal0, t = bg_state
  cal = copy.deepcopy(cal0)
  cal.fusion.kn["b"] = 2.0 * D                                             # the allowance for the yaw that came with an applied tilt: a sigma, root-summed
  cal.est_dirty = True
  p = cal.step(t + 0.25)
  est = cal._estimate()
  assert np.allclose(est.bias, 0.0) and Reason.sourcesDisagree not in p.reasons
  assert [c.trustedRangeM for c in p.cameras] == [8.0, 8.0]


# ------------------------------------------------------------------ D7: the A1 ring keeps 15 mini-blocks
def test_R15_a_2_deg_yaw_shift_that_no_test_flags_is_out_of_the_estimate_after_5_minutes_of_mini_blocks():
  f = fu.Fusion()
  rng = np.random.default_rng(5)
  for _ in range(60):                                                      # a long drive at the old yaw
    f.add_a1(rot.from_euler(*rng.normal(0, 0.4 * D, 3)), R_VW)
  shifted = rot.from_euler(0, 0, 2.0 * D)
  for _ in range(15):                                                      # 15 mini-blocks of 20 s: 5 minutes; within A1's 3 deg tolerance, so every one is accepted
    assert f.add_a1(shifted @ rot.from_euler(*rng.normal(0, 0.4 * D, 3)), R_VW) == "ok"
  yaw = rot.to_euler(f.estimate(R_VW).r_vb)[2] / D
  assert abs(yaw - 2.0) < 1.0, yaw                                         # red with 60 kept: 0.5 deg of the 2.0 has arrived


def test_R15b_with_a_scatter_of_1_deg_and_G_in_the_range_without_lane_pairs_is_still_7_m():
  f = fu.Fusion()
  rng = np.random.default_rng(6)
  for _ in range(15):
    f.add_a1(rot.from_euler(*rng.normal(0, 0.6 * D, 3)), R_VW)
  est = f.estimate(R_VW, g_b=np.array([0.0, 0.0, 1.0]))
  s = np.degrees(est.sigma_rss)
  assert est.g_active and 0.9 <= s[1] <= 0.97 and 1.0 <= s[2] <= 1.07, s                 # pitch / yaw 0.94 / 1.03 deg
  sig = dict(roll=est.sigma_rss[0], pitch=est.sigma_rss[1], yaw=est.sigma_rss[2], height=0.10, x=0.30, y=0.06)
  assert budget.trusted_range(sig, dict(roll=0.0, pitch=0.0, yaw=0.0)) == 7.0


# ------------------------------------------------------------------ D8: the side decision keeps out sharp-turn bins
# The two slow cases of R4c (side-0060 / side-0267, 7.0 and 6.7 s) are no longer slow in the new simulator: the library before D8 decides all 574
# pull-aways of the new side set within 3.2 s.  Pinned instead: pull-aways into a corner of the new set.  side-0110: the corner of the design text
# (-16 deg/s peak); side-0300: 26 deg/s falling to 10 over the whole 3 s of acceleration.
@pytest.mark.parametrize("cid,limit", [
    ("side-0110", 5.5),
    pytest.param("side-0300", 8.0, marks=pytest.mark.xfail(strict=True, reason="[R4d D8] the gate of 6.2 keeps the only excitation (yaw 26 -> 10 deg/s over the 3 s pull) "
                                                                              "out of the decision block: decided after 22.6 s, 3.0 s without the gate; 7 of 555 turning "
                                                                              "pull-aways exceed 8.0 s: mismatch for the designer")),
])
def test_R1b_a_pull_away_into_a_corner_is_decided_in_time(cid, limit):
  from openpilot.starpilot.sidepod.tests.podcal_mc import mc
  r = mc.run_side(next(c for c in mc.cases("side") if c["id"] == cid))
  assert r["wrong"] == 0 and r["decided_lag"] is not None and r["decided_lag"] <= limit, r


# ------------------------------------------------------------------ D9: one event per handling episode, the new fields
def _bin(t, rate_pod):
  from types import SimpleNamespace
  return SimpleNamespace(t=t, g_b=np.array([rate_pod, 0.0, 0.0]), g_w=np.zeros(3))


def _handle(cal, t0, v):
  """a hand turns the pod at 100 deg/s for 0.8 s (80 deg: far over M3's 5 deg in 2 s) with the car at speed v"""
  cal.connected, cal.v = True, v
  for k in range(8):
    cal._handling(_bin(t0 + 0.1 * k, 100.0 * D))
  return t0 + 0.8


def test_F2b_a_handling_that_goes_on_for_a_minute_at_creeping_speed_is_one_event():
  cal = PodCalibrator("P0")
  t = 10.0
  for k in range(6):                                                       # six pushes, 10 s apart: more than the old rule's 10 s between triggers
    t = _handle(cal, t, 0.25) + 10.0
  assert len(cal.moved_log) == 1 and cal.fusion.mount_events == 1          # red: 3 or more


def test_F2c_two_handlings_with_a_drive_between_them_are_two_events():
  cal = PodCalibrator("P0")
  t = _handle(cal, 10.0, 0.25)
  cal.v = 5.0
  cal._handling(_bin(t + 1.0, 0.0))                                        # the car exceeded 2.0 m/s: the episode is over
  _handle(cal, t + 30.0, 0.25)
  assert len(cal.moved_log) == 2 and cal.fusion.mount_events == 2


def test_F2d_the_same_wash_in_the_simulator_raises_exactly_one_event():
  wash = ps.Wash(250.0, 60.0, 5.0, (0.0, 0.0, 2.0), 0.25)
  scn = ps.Scenario(profile="town", duration_s=420, seed=31, inject=ps.Inject(washes=(wash,)), pods=(ps.PodSpec("P0", "left", dev_deg=(1.0, -2.0, 3.0)),))
  cal = PodCalibrator("P0", factory_source="jig", factory_crc=1)
  res = ps.drive(scn, {"P0": cal})
  assert [k for _, k in cal.moved_log] == ["M3"] and res.steps[-1][1]["P0"].mountEvents == 1


def test_D9_the_message_carries_the_three_new_fields():
  from openpilot.starpilot.sidepod.podcal import msg
  cal = PodCalibrator("P0")
  p = cal.step(1.0)
  assert math.isnan(p.m1ReadingDeg) and p.turnsApplied == 0 and p.restTurnMax == 0.0
  cal.m1_reading_deg, cal.turn_log, cal.rest_turn_max = 1.23, [(5.0, 2.0, "s2")], 0.4
  p = cal.step(2.0)
  assert p.m1ReadingDeg == pytest.approx(1.23) and p.turnsApplied == 1 and p.restTurnMax == pytest.approx(0.4)
  assert {"m1ReadingDeg", "turnsApplied", "restTurnMax"} <= set(msg.Pod.__dataclass_fields__)


def test_D9_m1_reading_is_set_at_a_counted_link_up_with_the_car_at_rest():
  rem = ps.Removal(250.0, "unplug", dur_s=15.0, dev_deg=(2.5, 0.0, 1.0))
  scn = ps.Scenario(profile="town", duration_s=420, seed=32, inject=ps.Inject(removals=(rem,)), pods=(ps.PodSpec("P0", "left", dev_deg=(1.0, -2.0, 3.0)),))
  cal = PodCalibrator("P0", factory_source="jig", factory_crc=1)
  res = ps.drive(scn, {"P0": cal})
  assert cal.m1_reading_deg is not None and 1.5 < cal.m1_reading_deg < 3.5, cal.m1_reading_deg
  assert res.steps[-1][1]["P0"].m1ReadingDeg == pytest.approx(cal.m1_reading_deg, abs=1e-6)


# ------------------------------------------------------------------ the pending tilt keeps the root sum of the 7.3 table
@pytest.mark.parametrize("p,expected", [(0.5, 7.5), (1.0, 6.5), (2.0, 5.0), (3.0, 3.5)])
def test_B4_a_pending_tilt_from_the_B_and_G_state_gives_the_range_of_table_7_3_i(p, expected):
  """the pending tilt is NOT a straight bias (that would read 5.5 / 4.5 / 1.5 / 0.5 m): all three sigmas carry it, root-summed"""
  f = fu.Fusion()
  for _ in range(8):
    f.add_a1(np.eye(3), R_VW)
  f.pending_tilt = p * D
  est = f.estimate(R_VW)
  assert np.allclose(est.bias, 0.0)
  base = dict(roll=1.0 * D, pitch=0.5 * D, yaw=0.6 * D, height=0.10, x=0.30, y=0.06)
  sig = {k: (math.hypot(base[k], p * D) if k in ("roll", "pitch", "yaw") else base[k]) for k in base}
  assert budget.trusted_range(sig) == expected
  assert est.sigma_rss[0] == pytest.approx(est.sigma[0]) and est.sigma_rss[1] == pytest.approx(est.sigma[1])    # the range sees what is published


# ------------------------------------------------------------------ D3 (P3): a small applied tilt turns the disagreement evidence
def _pairs_then_two_disagreeing(az_deg=2.0):
  from openpilot.starpilot.sidepod.tests.test_podcal_r4c import fusion_with_pairs, pair_dir
  f = fusion_with_pairs()
  d = pair_dir(az_deg, 0.0)
  assert [f.add_pair(d, 0.0, R_VW), f.add_pair(d, 0.0, R_VW)] == ["outlier", "disagree"]
  return f, d


def _turned(f, d, q):
  r0 = f._r_wb0()[0]
  return (r0.T @ q.T @ r0) @ d


def test_P3a_a_small_tilt_keeps_two_disagreeing_pairs_and_the_third_recentres_the_ring():
  f, d = _pairs_then_two_disagreeing()
  q = rot.from_euler(0.3 * D, 0.0, 0.0)
  d3 = _turned(f, d, q)                                      # the road direction in the turned pod
  f.apply_tilt(q)
  assert len(f.bp.pending) == 2 and f.bp.disagree > 0       # red: the tilt wiped them
  assert f.add_pair(d3, 0.0, R_VW) == "recentre"


def test_P3b_a_tilt_of_0_7_deg_still_clears_them_the_knock_path():
  f, d = _pairs_then_two_disagreeing()
  q = rot.from_euler(0.7 * D, 0.0, 0.0)
  d3 = _turned(f, d, q)
  f.apply_tilt(q)
  assert f.bp.pending == [] and f.bp.disagree == 0.0
  assert f.add_pair(d3, 0.0, R_VW) == "outlier"


# ------------------------------------------------------------------ D4: T2's step evidence survives small tilts and lapses
def test_T2a_a_small_applied_tilt_turns_the_rejected_directions_and_keeps_the_verdicts():
  from openpilot.starpilot.sidepod.tests.test_podcal_lane import Road, run
  road = Road(5, offsets=(1.8, 5.4))
  cam, subs = run(road, 15)
  cam, subs = run(road, 8, taper_idx=1, taper=0.02, cam=cam)
  n_rej, n_ver = len(cam.rejected_dirs), sum(cam.verdicts)
  assert n_rej >= 5 and n_ver >= 6
  m = rot.from_euler(0.3 * D, 0.0, 0.0)
  before = [d.copy() for d in cam.rejected_dirs]
  cam.rotate_reference(m)
  assert len(cam.rejected_dirs) == n_rej and sum(cam.verdicts) == n_ver                 # red: 0 and 0
  assert all(np.allclose(a, m @ b / np.linalg.norm(m @ b)) for a, b in zip(cam.rejected_dirs, before))
  assert cam.step_candidate


def test_T2b_a_candidate_followed_by_10_accepted_sub_blocks_is_no_candidate():
  from openpilot.starpilot.sidepod.tests.test_podcal_lane import Road, run
  road = Road(5, offsets=(1.8, 5.4))
  cam, subs = run(road, 15)
  cam, subs = run(road, 12, taper_idx=1, taper=0.02, cam=cam)
  assert cam.step_candidate
  cam, subs = run(road, 14, cam=cam)                                                    # the taper is over: straight road again
  assert sum(1 for s in subs if not s.reason) >= 10
  assert not cam.step_candidate                                                         # red: latched for ever


# ================================================================== revision 4.4, package R4e E2: the range rules in Fusion.estimate
def _bg_copy(bg_state, tight=False, **kw):
  """a copy of the calibrated B-and-G state.  tight=True: A1's blocks all at their centre and no knock allowance, i.e. the SIG_BG sigmas of 2.2 (roll 1.0, pitch 0.5,
  yaw 0.6 deg) that the numbers of T-B4 and T-B5 are stated for (the drive's own A1 scatter of 1.7 deg makes the roll sigma 1.09 deg and the same step 6.5 m)"""
  import copy
  cal0, t = bg_state
  cal = copy.deepcopy(cal0)
  if tight:
    c = cal.fusion._r_wb0()[0]
    cal.fusion.a1.items = [c.copy() for _ in cal.fusion.a1.items]
    cal.fusion.kn = {"a1": 0.0, "b": 0.0}
  for k, v in kw.items():
    setattr(cal.fusion, k, v)
  cal.est_dirty = True
  return cal, t


def _b_step(cal, az=2.0, el=0.3):
  cal.fusion.bp.disagree = max(az, el) * D
  cal.fusion.bp_step = np.array([az * D, el * D])                          # (azimuth, elevation) step of the pair blocks


# [R4e E2 mismatch for the designer] the design gives 7.0 m (red 5.5 m) for T-B4 / T-B5 "from the B-and-G state" (the sigmas of 2.2: roll 1.0, pitch 0.5, yaw 0.6 deg).
# The library's own B-and-G state has a roll sigma of 1.03 deg at best (A1's scatter is at least 1.0 deg; 15 blocks: hypot(1.0, 1.0 / sqrt(15))) and the same
# step publishes 6.5 m (red: 5.5 m).  The designed number is kept and marked strict-xfail; the rule it tests is asserted in the `_rule` tests next to it.
_TB_MISMATCH = pytest.mark.xfail(strict=True, reason="[R4e E2] designed 7.0 m needs roll 1.0 deg; the library's B-and-G state has 1.03 deg and publishes 6.5 m")


@_TB_MISMATCH
def test_TB4_a_B_pair_step_is_a_yaw_bias_only_and_the_elevation_part_is_a_sigma(bg_state):
  base, t = _bg_copy(bg_state, tight=True)
  est0 = base._estimate()
  cal, t = _bg_copy(bg_state, tight=True)
  _b_step(cal, 2.0, 0.3)
  p = cal.step(t + 0.25)
  est = cal._estimate()
  assert est.b_active and Reason.sourcesDisagree in p.reasons
  assert est.bias[0] == 0.0 and est.bias[1] == 0.0 and est.bias[2] / D == pytest.approx(2.0)
  assert est.sigma_rss[1] == pytest.approx(math.hypot(est0.sigma_rss[1], 0.3 * D))
  assert [c.trustedRangeM for c in p.cameras] == [7.0, 7.0]                # red: 5.5 m (the elevation part was added straight as well)


@_TB_MISMATCH
def test_TB5_a_measured_yaw_step_replaces_the_knock_allowance_in_the_range_but_the_published_sigma_keeps_both(bg_state):
  base, t = _bg_copy(bg_state, tight=True)
  est0 = base._estimate()
  cal, t = _bg_copy(bg_state, tight=True, kn={"a1": 0.0, "b": 2.0 * D})
  _b_step(cal, 2.0, 0.3)
  p = cal.step(t + 0.25)
  est = cal._estimate()
  assert est.bias[2] / D == pytest.approx(2.0)
  assert est.sigma_rss[2] == pytest.approx(est0.sigma_rss[2])              # the allowance is not counted twice on top of a measured step
  assert est.sigma[2] == pytest.approx(math.sqrt(est0.sigma[2] ** 2 + (2.0 * D) ** 2 + (2.0 * D) ** 2))      # hypot(sigma, 2.0, 2.0)
  assert [c.trustedRangeM for c in p.cameras] == [7.0, 7.0]                # red: 5.5 m


def test_TB4_rule_a_B_pair_step_is_a_yaw_bias_only_and_the_elevation_part_is_a_sigma(bg_state):
  base, t = _bg_copy(bg_state, tight=True)
  est0 = base._estimate()
  cal, t = _bg_copy(bg_state, tight=True)
  _b_step(cal, 2.0, 0.3)
  p = cal.step(t + 0.25)
  est = cal._estimate()
  assert est.b_active and Reason.sourcesDisagree in p.reasons
  assert est.bias[0] == 0.0 and est.bias[1] == 0.0 and est.bias[2] / D == pytest.approx(2.0)
  assert est.sigma_rss[1] == pytest.approx(math.hypot(est0.sigma_rss[1], 0.3 * D))
  sig = dict(roll=est.sigma_rss[0], pitch=est.sigma_rss[1], yaw=est.sigma_rss[2], height=p.positionStd[2], x=p.positionStd[0], y=p.positionStd[1])
  assert p.cameras[0].trustedRangeM == budget.trusted_range(sig, dict(yaw=est.bias[2]))             # the range is rule (2) of 2.2 on the estimate
  assert budget.trusted_range(dict(SIG_BG, pitch=math.hypot(0.5, 0.3) * D), dict(yaw=2.0 * D)) == 7.0       # the designed 7.0 m, on the sigmas of 2.2


def test_TB5_rule_the_range_does_not_count_the_knock_allowance_on_top_of_a_measured_yaw_step(bg_state):
  base, t = _bg_copy(bg_state, tight=True)
  est0 = base._estimate()
  cal, t = _bg_copy(bg_state, tight=True, kn={"a1": 0.0, "b": 2.0 * D})
  _b_step(cal, 2.0, 0.3)
  p = cal.step(t + 0.25)
  est = cal._estimate()
  assert est.bias[2] / D == pytest.approx(2.0)
  assert est.sigma_rss[2] == pytest.approx(est0.sigma_rss[2])              # red: the allowance was root-summed into the range's yaw sigma as well
  assert est.sigma[2] == pytest.approx(math.sqrt(est0.sigma[2] ** 2 + (2.0 * D) ** 2 + (2.0 * D) ** 2))      # the published sigma keeps both: hypot(sigma, 2.0, 2.0)
  cal2, t = _bg_copy(bg_state, tight=True)
  _b_step(cal2, 2.0, 0.3)
  assert cal2.step(t + 0.25).cameras[0].trustedRangeM == p.cameras[0].trustedRangeM            # the allowance changes nothing in the range


def test_TB6_B_disagreement_is_not_evaluated_while_B_does_not_serve_the_yaw(bg_state):
  base, t = _bg_copy(bg_state, kn_big={"a1": False, "b": True})
  base._estimate()
  est0 = base._estimate()
  assert not est0.b_active and est0.b_pitch                                # B serves the pitch only: its yaw is stale after a knock
  cal, t = _bg_copy(bg_state, kn_big={"a1": False, "b": True})
  _b_step(cal, 2.0, 0.3)
  p = cal.step(t + 0.25)
  est = cal._estimate()
  assert not est.sources_disagree and Reason.sourcesDisagree not in p.reasons             # red: flagged
  assert np.allclose(est.bias, 0.0)
  assert est.sigma[1] == pytest.approx(est0.sigma[1]) and est.sigma_rss[1] == pytest.approx(est0.sigma_rss[1])      # red: pitch inflated by the elevation step


def test_TB7_a_B_disagreement_held_for_30_s_and_closed_by_a_recentre_is_back_at_its_value_in_the_first_message_after(bg_state):
  cal, t = _bg_copy(bg_state)
  before = cal.step(t + 0.25)
  assert [c.trustedRangeM for c in before.cameras] == [8.0, 8.0]
  for k in range(2, 122):                                                  # 30 s of messages with the step open
    _b_step(cal, 2.0, 0.0)
    cal.est_dirty = True
    cal.last_pod_imu_t = t + 0.25 * k                                      # the IMU feed is alive (the test feeds no samples)
    p = cal.step(t + 0.25 * k)
    assert [c.trustedRangeM for c in p.cameras] == [7.0, 7.0]
  cal.fusion.bp.disagree = 0.0                                             # the re-centre closes it
  cal.fusion.bp_step = np.zeros(2)
  cal.est_dirty = True
  cal.last_pod_imu_t = t + 0.25 * 122
  p = cal.step(t + 0.25 * 122)
  assert Reason.sourcesDisagree not in p.reasons
  assert [c.trustedRangeM for c in p.cameras] == [8.0, 8.0]                # red: the ceiling had followed the step down and climbs back at 0.05 m/s


def test_TB8_an_A1_step_with_a_roll_part_of_2_deg_is_a_roll_sigma_not_a_bias(bg_state):
  cal, t = _bg_copy(bg_state)
  cal.fusion.a1.disagree = 2.0 * D
  cal.fusion.a1_step_w = cal.r_vw.T @ np.array([2.0 * D, 0.0, 0.0])
  p = cal.step(t + 0.25)
  est = cal._estimate()
  assert est.b_active and est.g_active and est.sources_disagree
  assert np.allclose(est.bias, 0.0)
  assert [c.trustedRangeM for c in p.cameras] == [7.5, 7.5]                # red: 5.5 m


# ================================================================== revision 4.4, package R4e E3: 6.4 (a) is held once the pod is calibrated
def _bad_a2(cal, deg=40.0, n=5):
  """n closed A2 blocks whose heading in V lies `deg` from A1's (sigma 20 deg: weak blocks of a stop-and-go road)"""
  cal.a2_recent.clear()
  for _ in range(n):
    cal.a2_recent.append(cal.r_vw.T @ rot.from_euler(0.0, 0.0, cal.psi_a1 + deg * D))


def _heading_events(p):
  from openpilot.starpilot.sidepod.podcal.msg import Req
  r = next(x for x in p.requirements if x.kind == Req.headingEvents)
  return r.have, r.need


def test_TA5_five_weak_A2_blocks_after_calibrated_do_not_bring_calibrating_back(bg_state):
  cal, t = _bg_copy(bg_state)
  assert cal.step(t + 0.25).status == Status.calibrated
  _bad_a2(cal)
  p = cal.step(t + 0.5)
  assert p.status == Status.calibrated and _heading_events(p) == (1, 1)                  # red: calibrating, 0 / 1
  assert [c.trustedRangeM for c in p.cameras] == [8.0, 8.0]                              # red: 0
  assert cal.a_held


def test_TA6_the_same_blocks_before_the_first_calibrated_are_not_confirmed(bg_state):
  cal, t = _bg_copy(bg_state)
  cal.a_held = False                                       # a pod that has not been calibrated yet holds nothing
  _bad_a2(cal)
  p = cal.step(t + 0.25)
  assert p.status != Status.calibrated and _heading_events(p) == (0, 1) and not cal.a_held


def test_TA7_after_a_counted_link_up_the_hold_is_gone_and_a_is_judged_afresh(bg_state):
  cal, t = _bg_copy(bg_state)
  cal.step(t + 0.25)
  assert cal.a_held
  cal.down_t, cal.down_standstill = t - 10.0, True         # an outage with the car standing: the link-up counts
  cal.connect(t + 1.0)
  assert not cal.a_held and not cal.a2_recent
  cal.psi_a1 = 0.0                                         # (a1 heading learned afresh; A2 blocks 40 deg away)
  cal.a2_recent.clear()
  cal.a2_recent.append(cal.r_vw.T @ rot.from_euler(0.0, 0.0, 40.0 * D))
  assert _heading_events(cal.step(t + 1.5))[0] == 0


def test_TA7b_a_redo_and_a_side_flip_clear_the_hold_too(bg_state):
  cal, t = _bg_copy(bg_state)
  cal.step(t + 0.25)
  assert cal.a_held
  cal.redo("g1")
  assert not cal.a_held
  cal2, t = _bg_copy(bg_state)
  cal2.step(t + 0.25)
  cal2._flip(0.0)
  assert not cal2.a_held


def test_TA8_clean_111_for_600_s_never_leaves_calibrated():
  """a guard (not red after E0, where the body-rate spikes that fed it are gone): the stop-and-go run whose weak blocks took the status back at 481 s"""
  from openpilot.starpilot.sidepod.tests.podcal_mc import mc
  r = mc.run_clean(next(c for c in mc.cases("clean") if c["id"] == "clean-111"))
  assert r["t_cal"] is not None and r["recal_s"] == 0.0 and r["range_back_to_zero"] == 0 and r["status_end"] == "calibrated", r
