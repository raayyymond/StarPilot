"""podcal revision 4, step 5: fusion and "moved" events (design 7.2, 7.3).  F1 disagreement is never an event; F2 a knock is applied, never an
event; F3 M2 / M3; F4 link outages (M1); F5 roll sigma 1.5 without G and 1.0 with; plus the A1 evidence sigma and the ring rules."""
import copy
import math

import numpy as np
import pytest

from openpilot.starpilot.sidepod.podcal import budget, fusion as fu, rot
from openpilot.starpilot.sidepod.podcal.facade import PodCalibrator, _generic_car
from openpilot.starpilot.sidepod.podcal.msg import Reason, Status
from openpilot.starpilot.sidepod.tests import podcal_sim as ps

D = math.pi / 180
R_VW = np.eye(3)


def blocks(f, n, scatter_deg=0.0, seed=0, base=None):
  rng = np.random.default_rng(seed)
  base = np.eye(3) if base is None else base
  for _ in range(n):
    f.add_a1(rot.from_euler(*(rng.normal(0, scatter_deg * D, 3))) @ base, R_VW)


def test_F1_block_disagreement_of_any_size_is_never_an_event():
  f = fu.Fusion()
  blocks(f, 8, 0.5)
  before = f.mount_events
  res = [f.add_a1(rot.from_euler(0, 0, 25 * D) @ np.eye(3), R_VW), f.add_a1(rot.from_euler(0, 0, -40 * D), R_VW),
         f.add_a1(rot.from_euler(0, 20 * D, 0), R_VW)]
  assert set(res) <= {"outlier", "disagree"} and res[0] == "outlier" and res[1] == "disagree"
  assert f.mount_events == before
  est = f.estimate(R_VW)
  # R4c L5 (design 7.3, 4.2): each axis carries ITS part of the last step (here a 20 deg pitch step), not the whole angle
  assert est.sources_disagree and est.sigma[1] / D > 20.0 and est.sigma[2] / D < 5.0 and est.sigma[0] / D < 5.0
  assert est.r_vb is not None


def test_F1b_three_agreeing_blocks_recentre_the_ring_and_clear_the_flag():
  f = fu.Fusion()
  blocks(f, 8, 0.5)
  new = rot.from_euler(0, 8 * D, 0)
  res = [f.add_a1(new @ rot.from_euler(0, 0.2 * D * k, 0), R_VW) for k in range(3)]
  assert res == ["outlier", "disagree", "recentre"]
  est = f.estimate(R_VW)
  assert not est.sources_disagree and abs(rot.to_euler(est.r_vb)[1] - 8 * D) < 0.5 * D


def test_F1c_a2_outliers_and_lane_pair_disagreement_do_not_reach_the_facade_as_events():
  cal = PodCalibrator("P0")
  for k in range(4):
    cal._block_result("outlier", "a2", 1.0)
    cal._block_result("disagree", "b", 1.0)
    cal._block_result("recentre", "a1", 1.0)
  assert cal.moved_log == [] and not cal.mount_changed and cal.fusion.mount_events == 0


def test_F1d_clean_drive_has_no_moved_event_and_no_mountChanged_reason():
  scn = ps.Scenario(profile="town", duration_s=300, seed=11, pods=(ps.PodSpec("P0", "left", dev_deg=(1.0, -2.0, 3.0)),))
  cal = PodCalibrator("P0")
  res = ps.drive(scn, {"P0": cal})
  assert cal.moved_log == []
  assert all(Reason.mountChanged not in out["P0"].reasons for _, out in res.steps)
  assert cal.tilt_log_max < 1.8


def test_A1_sigma_carries_the_evidence_and_the_floor():
  f = fu.Fusion()
  blocks(f, 2, 0.0)
  s2 = np.degrees(f.estimate(R_VW).sigma)
  assert s2[1] == pytest.approx(math.hypot(0.9, 1.0 / math.sqrt(2)), abs=0.02) and s2[2] == pytest.approx(math.hypot(1.0, 1.0 / math.sqrt(2)), abs=0.02)
  f = fu.Fusion()
  blocks(f, 50, 0.3)
  s50 = np.degrees(f.estimate(R_VW).sigma)
  assert 0.9 <= s50[1] < 0.96 and 1.0 <= s50[2] < 1.05 and 1.5 <= s50[0] < 1.55          # the floors are never divided by sqrt(n)


def test_A1_first_two_blocks_must_agree_within_3_deg():
  f = fu.Fusion()
  assert f.add_a1(np.eye(3), R_VW) == "ok"
  assert f.add_a1(rot.from_euler(0, 6 * D, 0), R_VW) == "outlier" and f.a1.count == 1
  assert f.add_a1(rot.from_euler(0, 6.5 * D, 0), R_VW) == "ok" and f.a1.count == 2               # the later pair agrees: it is the evidence


def test_F5_roll_sigma_1_5_without_G_and_1_0_with():
  f = fu.Fusion()
  blocks(f, 20, 1.0, seed=3)
  est = f.estimate(R_VW)
  assert 1.5 <= est.sigma[0] / D < 1.6 and not est.g_active
  g_b = est.r_vb.T @ np.array([0.0, 0.0, 1.0])                                    # the pod's gravity agrees with A1
  est_g = f.estimate(R_VW, g_b=g_b)
  # [4.4 E5] the ring keeps 15 blocks (R4d D7): the roll sigma with G is hypot(1.0, scatter / sqrt(n)) = 1.108 deg at this test's scatter of 1.85 deg; "< 1.1" was for 20 blocks
  assert est_g.g_active and est_g.sigma[0] / D == pytest.approx(math.hypot(1.0, est.a1_scatter_deg / math.sqrt(f.a1.count)), abs=1e-3) and est_g.sigma[0] / D < 1.2
  assert not est_g.sources_disagree
  g_bad = rot.rot_x(8 * D).T @ g_b                                                # 8 deg apart: beyond 5.9
  est_bad = f.estimate(R_VW, g_b=g_bad)
  assert est_bad.roll_disagree and est_bad.sources_disagree and est_bad.sigma[0] / D > 7.5


def run_sim(inj, seed, dur, dev=(1.0, -2.0, 3.0), profile="town", side="left"):
  scn = ps.Scenario(profile=profile, duration_s=dur, seed=seed, inject=inj, pods=(ps.PodSpec("P0", side, dev_deg=dev),))
  cal = PodCalibrator("P0")
  return cal, ps.drive(scn, {"P0": cal})


def err_at(res, t):
  rows = ps.trace(res, "P0")
  return min(rows, key=lambda r: abs(r[0] - t))


def steady_t(profile, seed, start=240.0, dur=700):
  """a time at which the car has been steady for 3 s before and 8 s after: A3 measures a tilt change only in steady driving or at rest
  (design 7.3); the Monte-Carlo reports the latency of knocks at other moments separately"""
  return ps.steady_moments(ps.Scenario(profile=profile, duration_s=dur, seed=seed), start=start)[0]


def test_F2_a_1_5_deg_knock_is_applied_within_3_s_and_is_never_an_event():
  """[4.6 G1] the ESTIMATE is applied within 3.2 s; the PUBLISHED rotation follows at 0.2 deg per message (1.5 deg: 1.9 s later, 5.35 s after the knock); and the
  published error stays within 3 published sigmas at every message from 0.75 s after the knock.  The slew is not bypassed"""
  tk = steady_t("town", 12)
  inj = ps.Inject(knocks=((tk, (0.0, 1.5, 1.5)),))
  scn = ps.Scenario(profile="town", duration_s=tk + 200, seed=12, inject=inj, pods=(ps.PodSpec("P0", "left", dev_deg=(1.0, -2.0, 3.0)),))
  cal = PodCalibrator("P0")
  est_r = []
  res = ps.drive(scn, {"P0": cal}, step_hook=lambda t, out: est_r.append((t, None if cal.est is None else cal.est.r_vb)))
  assert cal.moved_log == []
  assert all(Reason.mountChanged not in out["P0"].reasons for _, out in res.steps)
  sp = res.specs[0]
  rows = ps.trace(res, "P0", stride=1)
  at = lambda t: min(rows, key=lambda r: abs(r[0] - t))
  before = at(tk - 4.0)
  assert abs(before[2][1]) < 1.0
  # (a) the estimate, read through the step hook, against the truth
  te, r_est = min(((t, r) for t, r in est_r if r is not None), key=lambda x: abs(x[0] - (tk + 3.2)))
  e_est = ps.attitude_error_deg(rot.to_euler(r_est), res.world.r_vb(sp, te))
  assert abs(e_est[1]) < 0.75, e_est                                       # the tilt part (1.5 deg of pitch) is applied 3.2 s after the knock
  # (b) the published rotation 1.5 / 0.8 + 0.25 s later
  after = at(tk + 3.2 + 1.5 / 0.8 + 0.25)
  assert abs(after[2][1]) < 0.75, (before[2], after[2])
  assert after[1].status == Status.calibrated and all(out["P0"].status != Status.invalid for t, out in res.steps if t > tk + 2)
  assert np.degrees(at(tk + 3.2)[1].rpyStd)[2] >= 1.5 * 0.9               # the yaw sigma carries the applied tilt until fresh blocks agree
  # (c) the published error is within 3 published sigmas on every axis at every message from 0.75 s after the knock to the end
  worst = max(max(abs(r[2][i]) / max(np.degrees(r[1].rpyStd)[i], 1e-9) for i in range(3)) for r in rows if r[0] >= tk + 0.75)
  assert worst <= 3.0, worst
  late = at(tk + 90.0)                                                    # ring re-centred within 90 s
  assert cal.fusion.kn["a1"] == 0.0 and abs(late[2][2]) < 3 * np.degrees(late[1].rpyStd)[2], (late[2], late[1].rpyStd)


def test_F3_a_tilt_of_3_5_deg_held_is_moved_M2():
  tk = steady_t("town", 13)
  cal, res = run_sim(ps.Inject(knocks=((tk, (0.0, 3.6, 0.0)),)), 13, tk + 120)
  assert [k for _, k in cal.moved_log] == ["M2"]
  assert tk < cal.moved_log[0][0] < tk + 6.0
  assert any(Reason.mountChanged in out["P0"].reasons for t, out in res.steps if t > tk + 10 and out["P0"].status == Status.recalibrating)


def test_F3b_rough_road_kerbs_and_slams_are_not_moved():
  cal, res = run_sim(ps.Inject(kerbs_per_min=6.0, bump_scale=3.0, slams=(),), 14, 300, profile="rough")
  assert cal.moved_log == [] and cal.tilt_log_max < 1.8


def test_F3c_handled_at_standstill_is_moved_M3_or_M2():
  rem = ps.Removal(250.0, "cable_in", dev_deg=(0.0, 1.2, 2.5))
  cal, res = run_sim(ps.Inject(removals=(rem,)), 15, 480)
  kinds = [k for _, k in cal.moved_log]
  assert kinds and kinds[0] in ("M3", "M2"), cal.moved_log
  assert 244.0 < cal.moved_log[0][0] < 262.0
  assert any(out["P0"].status == Status.recalibrating and Reason.mountChanged in out["P0"].reasons for t, out in res.steps if t > 262)


def test_F4_an_outage_of_2_s_in_motion_resets_nothing():
  cal, res = run_sim(ps.Inject(link_outages=((300.0, 2.0),)), 16, 400)
  assert cal.moved_log == [] and cal.stats.get("shortOutage", 0) >= 1
  assert all(Reason.mountChanged not in out["P0"].reasons for _, out in res.steps)
  assert res.steps[-1][1]["P0"].sideConfirmed and res.steps[-1][1]["P0"].status == Status.calibrated


def test_F4b_outage_at_a_stop_with_a_4_deg_yaw_slide_is_no_event_and_fresh_A1_replaces_the_heading():
  """design 7.3 revision 4.1: a yaw-only slide is no event; range 0 at link-up, the stored heading is never reused, fresh A1 is the calibration"""
  rem = ps.Removal(250.0, "slide", dur_s=20.0, dev_deg=(0.0, 0.0, 4.0))
  cal, res = run_sim(ps.Inject(removals=(rem,)), 17, 560)
  assert cal.moved_log == []
  t_up = 250.0 + 20.0
  after = [(t, out["P0"]) for t, out in res.steps if t_up <= t <= t_up + 100.0]
  assert max(c.trustedRangeM for t, p in after[:40] for c in p.cameras) == 0.0
  end = res.steps[-1][1]["P0"]
  r_true = res.world.r_vb(res.specs[0], res.steps[-1][0])
  err = ps.attitude_error_deg(end.rpy, r_true)
  assert end.status == Status.calibrated and all(abs(e) <= 3.0 * math.degrees(sg) for e, sg in zip(err, end.rpyStd, strict=True)), (err, end.rpyStd)


def computed_range(est):
  """the trusted range of an estimate, as the calibrator takes it: the smaller of the published set and the ceiling's set"""
  car = _generic_car()

  def one(sigma, bias):
    sig = dict(zip(("roll", "pitch", "yaw"), map(float, sigma), strict=True), height=car.height_std_m, x=car.x_std_m, y=car.y_std_m)
    return budget.trusted_range(sig, dict(zip(("roll", "pitch", "yaw"), map(float, bias), strict=True)))
  return min(one(est.sigma_rss, est.bias), one(est.sigma_settled_rss, est.bias_settled))


@pytest.mark.parametrize("step,turn,tilt", [(0.2, 3.6, 0.0), (0.35, 5.0, 2.0)], ids=["S1 held", "a pending tilt"])
def test_a_small_kept_yaw_step_does_not_switch_off_the_allowance_for_a_turn(step, turn, tilt):
  """the lane pairs disagree by a yaw step of a fraction of a degree (and a pitch step), then S1 closes after a turn of a few degrees.  The step replaces the allowance for the turn only
  when it is at least as large: keeping it must never give a longer range than erasing it did"""
  f, ahead = fu.Fusion(), np.array([1.0, 0.0, 0.0])
  blocks(f, 8)
  for _ in range(8):
    f.add_pair(ahead, 0.0, R_VW)
  turned = rot.rot_z(step * D) @ rot.rot_y(-1.2 * D) @ ahead
  assert [f.add_pair(turned, 0.0, R_VW) for _ in range(2)][-1] == "disagree"
  assert 0.8 * step < f.bp_step[0] / D < 1.2 * step
  erased = copy.deepcopy(f)
  for ring, keep in ((f, True), (erased, False)):
    ring.disturb(turn * D, keep_step=keep)
    ring.s1_phi, ring.pending_tilt = (0.0, tilt * D) if tilt else (turn * D, 0.0)
  kept, gone = f.estimate(R_VW), erased.estimate(R_VW)
  assert kept.b_active and kept.bias[2] > 0.0 == gone.bias[2]                    # a measured step is left, and only where it was kept
  print(f"\nstep {step} turn {turn} tilt {tilt}: range with the step kept {computed_range(kept)} m, erased {computed_range(gone)} m")
  assert 0.0 < computed_range(kept) <= computed_range(gone)


def test_a_yaw_step_as_large_as_the_turn_replaces_its_allowance():
  """the same turn is not counted twice (design 2.2): a step at least as large as the allowance stands for it"""
  f, ahead = fu.Fusion(), np.array([1.0, 0.0, 0.0])
  blocks(f, 8)
  for _ in range(8):
    f.add_pair(ahead, 0.0, R_VW)
  assert [f.add_pair(rot.rot_z(3.0 * D) @ ahead, 0.0, R_VW) for _ in range(2)][-1] == "disagree"
  without = f.estimate(R_VW).sigma_rss[2]
  f.kn["b"] = 2.0 * D
  assert f.estimate(R_VW).sigma_rss[2] == without
  f.kn["b"] = 4.0 * D
  assert f.estimate(R_VW).sigma_rss[2] > without + 3.0 * D
