"""podcal revision 4.2, package R4c: unit tests of the new rules on a synthetic rig (no simulator).  Named after the design's T-xx rows."""
import math

import numpy as np
import pytest

from openpilot.starpilot.sidepod.tests.podcal_rig import DEG, Rig


def spin(t0, t1, w):
  """a gyro vector w (rad/s) between t0 and t1, else zero"""
  return lambda t: np.asarray(w, float) if t0 <= t < t1 else np.zeros(3)


# ---------------------------------------------------------------------------------------------------- L1: M3 by speed, one event
def test_TF1_a_pod_lifted_while_the_car_rolls_at_walking_pace_is_a_handling():
  r = Rig()
  r.run(3.0, v=1.0, standstill=False)                                    # the flag is false: a creeping car (the simulator's old "standstill")
  r.run(2.0, v=1.0, standstill=False, pod_w=spin(r.t, r.t + 1.5, [0.15, 0.0, 0.0]))
  r.run(2.0, v=1.0, standstill=False)
  assert [k for _, k in r.cal.moved_log] == ["M3"], r.cal.moved_log


def test_TF1b_above_walking_pace_it_is_never_a_handling():
  r = Rig()
  r.run(3.0, v=2.5, standstill=False)
  r.run(2.0, v=2.5, standstill=False, pod_w=spin(r.t, r.t + 1.5, [0.15, 0.0, 0.0]))
  assert r.cal.moved_log == []


def test_TF2_one_handling_is_one_event():
  r = Rig()
  r.run(3.0)
  r.run(4.0, pod_w=spin(r.t, r.t + 3.0, [0.2, 0.0, 0.0]))                # a 3 s handling: the 5 deg threshold is crossed every 0.5 s
  r.run(4.0)
  assert len(r.cal.moved_log) == 1 and r.cal.fusion.mount_events == 1, (r.cal.moved_log, r.cal.fusion.mount_events)
  r.run(15.0, v=5.0, standstill=False)                                   # [R4d D9: old -> new] a second handling is a second event only after the car exceeded 2.0 m/s (was: more than 10 s later)
  r.run(3.0, pod_w=spin(r.t, r.t + 2.0, [0.2, 0.0, 0.0]))
  r.run(3.0)
  assert len(r.cal.moved_log) == 2 and r.cal.fusion.mount_events == 2, (r.cal.moved_log, r.cal.fusion.mount_events)


def test_TF3_full_lock_circle_at_2_ms_with_scale_errors_and_biases_is_no_event():
  r = Rig()
  w = np.array([0.0, 0.0, 0.40])                                         # 23 deg/s: full lock at 2 m/s
  bias_p, bias_c = np.array([0.3, 0.3, 0.3]) * DEG, np.array([-0.3, 0.0, -0.3]) * DEG
  r.run(60.0, v=2.0, standstill=False, pod_w=lambda t: w * 1.01 + bias_p, comma_w=lambda t: w * 0.99 + bias_c, noise_dps=0.1)
  assert r.cal.moved_log == []
  assert 0.0 < r.cal.handling_max_deg < 2.5, r.cal.handling_max_deg


# ---------------------------------------------------------------------------------------------------- L2: M1 reads only at rest
from openpilot.starpilot.sidepod.podcal import rot
from openpilot.starpilot.sidepod.podcal.facade import PodCalibrator
from openpilot.starpilot.sidepod.tests import podcal_sim as ps


@pytest.fixture(scope="module")
def calibrated_pod():
  scn = ps.Scenario(profile="straight", duration_s=200, seed=31, pods=(ps.PodSpec("P0", "left", dev_deg=(1.0, -1.0, 2.0)),))
  cal = PodCalibrator("P0", factory_source="jig", factory_crc=1)
  ps.drive(scn, {"P0": cal}, lanes=False)
  assert cal.tilt.ref is not None
  return cal


def counted_link_up(cal0, tilt_deg, moving):
  import copy
  cal = copy.deepcopy(cal0)
  t = cal.clock
  cal.disconnect(t - 10.0)
  cal.down_standstill = True
  cal.connect(t)
  assert cal.link_pending
  cal.v, cal.standstill = (10.0, False) if moving else (0.0, True)
  cal.rest_bins = 0 if moving else 4
  q = rot.rot_x(tilt_deg * DEG)
  cal.tilt.change = lambda: q
  cal.tilt.ref = cal.tilt.ref or (np.eye(3), np.zeros(3), np.zeros(3), np.zeros(3))
  return cal, t


def test_TM1a_a_window_while_driving_never_raises_M1(calibrated_pod):
  cal, t = counted_link_up(calibrated_pod, 1.7, moving=True)          # a steady window while driving reads 1.7 deg through a disturbance
  cal._tilt_step(t + 1.0)
  assert cal.moved_log == [], cal.moved_log
  cal.fusion.a1.items = [np.eye(3)] * 3                               # A1 becomes valid first: M1 is skipped for this link-up
  cal._tilt_step(t + 2.0)
  assert cal.moved_log == [] and not cal.link_pending


def test_TM1b_1_9_deg_at_rest_is_M1(calibrated_pod):
  cal, t = counted_link_up(calibrated_pod, 1.9, moving=False)
  cal._tilt_step(t + 1.0)
  assert [k for _, k in cal.moved_log] == ["M1tilt"]


def test_TM1c_1_1_deg_at_rest_is_no_event(calibrated_pod):
  cal, t = counted_link_up(calibrated_pod, 1.1, moving=False)
  cal._tilt_step(t + 1.0)
  assert cal.moved_log == [] and not cal.link_pending


# ---------------------------------------------------------------------------------------------------- L3: bias-free rates for the lane gates
from openpilot.starpilot.sidepod.podcal import lane_direction as ld

RAW_BIAS = np.array([0.0, 0.3, 0.3]) * DEG          # device frame y, z: pitch and yaw rate of the vehicle after the (identity) calibration


def gate_ok(cal, v):
  return ld.gate_reason(v, cal.yaw_rate, cal.pitch_rate_2s, 99.0, 0.0)


def test_TC1_a_valid_device_motion_rate_passes_the_curvature_and_vertical_gates():
  r = Rig()
  r.run(30.0, v=10.0, standstill=False, comma_w=lambda t: RAW_BIAS, rate=lambda t: (np.array([0.0, 0.0, 0.0]) + 0.02 * DEG, True))
  assert gate_ok(r.cal, 10.0) is None, (r.cal.yaw_rate, r.cal.pitch_rate_2s)


def test_TC1b_without_the_rate_the_raw_bias_closes_the_gates():
  r = Rig()
  r.run(30.0, v=10.0, standstill=False, comma_w=lambda t: RAW_BIAS)
  assert gate_ok(r.cal, 10.0) is not None                 # the failure this rule removes: 0.3 deg/s is the whole pitch-rate gate


def test_TC2_without_device_motion_the_bias_learned_at_a_stop_is_removed():
  r = Rig()
  r.run(6.0, v=0.0, comma_w=lambda t: RAW_BIAS)           # one stop of 6 s: the bias is the median of the quiet bins from 1 s on
  r.run(30.0, v=10.0, standstill=False, comma_w=lambda t: RAW_BIAS)
  assert gate_ok(r.cal, 10.0) is None, (r.cal.yaw_rate, r.cal.pitch_rate_2s)


def test_TC2b_a_stop_jerk_in_the_first_second_is_not_the_bias():
  r = Rig()
  jerk = lambda t: RAW_BIAS + (np.array([0.0, 0.6, 0.6]) if t < 0.9 else 0.0)        # 0.6 rad/s in the first 0.9 s of the stop
  r.run(8.0, v=0.0, comma_w=jerk)
  b = r.cal._rest_bias(r.cal.bias_c)
  assert np.abs(b - RAW_BIAS).max() < 0.05 * DEG, b / DEG


def test_TC3_a_stale_rate_is_not_used():
  r = Rig()
  r.run(5.0, v=10.0, standstill=False, comma_w=lambda t: RAW_BIAS, rate=lambda t: (np.zeros(3), True))
  t_last = r.t
  r.run(1.0, v=10.0, standstill=False, comma_w=lambda t: RAW_BIAS)                     # the rate stopped: after 0.2 s it is not used any more
  assert abs(r.cal.pitch_rate_2s) > 0.2 * DEG, r.cal.pitch_rate_2s / DEG
  assert t_last > 0


# ---------------------------------------------------------------------------------------------------- L4: monitor S1
from openpilot.starpilot.sidepod.podcal.fusion import NEED


def s1_rig(seed=2):
  r = Rig(seed=seed)
  r.cal.fusion.a1.items = [np.eye(3)] * NEED["a1"]                        # the rig's pod is level and straight: R_WB = identity
  return r


def yaw_sigma_deg(cal):
  return float(np.degrees(cal._estimate().sigma[2]))


def test_TS1a_a_turn_at_rest_is_carried_by_every_sigma_and_is_no_event():
  r = s1_rig()
  r.run(8.0)
  s0 = yaw_sigma_deg(r.cal)
  rate = 2.5 * DEG / 3.0
  r.run(3.0, pod_w=spin(r.t, r.t + 3.0, [0.0, 0.0, rate]))
  assert yaw_sigma_deg(r.cal) >= 2.5, (s0, yaw_sigma_deg(r.cal))
  r.run(6.0)
  assert r.cal.moved_log == [] and len(r.cal.disturbance_log) == 1
  assert abs(r.cal.disturbance_log[0][1] - 2.5) < 0.3, r.cal.disturbance_log
  assert r.cal.fusion.kn["a1"] >= 2.4 * DEG                               # the rings are stale by phi


def test_TS1b_door_slams_and_people_getting_in_open_nothing():
  r = s1_rig(seed=3)
  r.run(8.0)
  for k in range(30):                                                      # a slam every 20 s: +0.4 deg then -0.4 deg, noise 0.2 deg/s
    r.run(10.0, noise_dps=0.2, pod_w=spin(r.t + 4.0, r.t + 4.02, [0.0, 0.0, 20.0 * DEG]))
    r.run(10.0, noise_dps=0.2, pod_w=spin(r.t + 4.0, r.t + 4.02, [0.0, 0.0, -20.0 * DEG]))
  assert r.cal.disturbance_log == [] and not r.cal.s1_open
  assert r.cal.s1_max_deg < 1.0, r.cal.s1_max_deg


def test_TS1c_a_stop_jerk_in_the_first_second_is_not_read():
  r = s1_rig(seed=4)
  r.run(8.0, v=10.0, standstill=False)
  r.run(8.0, v=0.0, pod_w=spin(r.t, r.t + 0.8, [0.0, 0.0, 5.0 * DEG]))
  assert r.cal.disturbance_log == [] and not r.cal.s1_open


def test_TS1d_a_slow_drift_below_the_window_threshold_opens_nothing():
  r = s1_rig(seed=5)
  r.run(8.0)
  r.run(10.0, pod_w=lambda t: np.array([0.0, 0.0, 0.3 * DEG]))
  assert r.cal.disturbance_log == [] and not r.cal.s1_open


# ---------------------------------------------------------------------------------------------------- L5: knocks
from openpilot.starpilot.sidepod.podcal import fusion as fu

R_VW = np.eye(3)


def fusion_with_pairs(n_a1=8, n_pairs=6, scatter_deg=0.3, seed=0):
  f = fu.Fusion()
  rng = np.random.default_rng(seed)
  for _ in range(n_a1):
    f.add_a1(rot.from_euler(*(rng.normal(0, 0.3 * DEG, 3))), R_VW)
  for _ in range(n_pairs):
    az, el = rng.normal(0, scatter_deg * DEG, 2)
    f.add_pair(np.array([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)]), 0.0, R_VW)
  return f


def pair_dir(az_deg, el_deg):
  az, el = az_deg * DEG, el_deg * DEG
  return np.array([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)])


def test_TD1_a_pure_yaw_step_of_B_does_not_inflate_the_pitch():
  f = fusion_with_pairs()
  s0 = f.estimate(R_VW).sigma / DEG
  assert f.bp.count >= 3
  for _ in range(2):                                                       # two pairs 2 deg away in yaw: a ring disagreement
    f.add_pair(pair_dir(2.0, 0.0), 0.0, R_VW)
  est = f.estimate(R_VW)
  assert est.sources_disagree
  assert est.sigma[1] / DEG < s0[1] + 0.3, (s0, est.sigma / DEG)           # red before: the whole 2 deg went onto the pitch
  assert est.sigma[2] / DEG > 1.5


def test_TD2_a_knock_with_pairs_in_the_ring_keeps_B_pitch_while_the_yaw_is_inflated():
  f = fusion_with_pairs()
  s0 = f.estimate(R_VW).sigma / DEG
  f.apply_tilt(rot.from_euler(0, 0, 1.5 * DEG))                           # a knock of 1.5 deg
  est = f.estimate(R_VW)
  assert f.kn_big["a1"] and f.kn_big["b"]
  assert est.sigma[2] / DEG > 1.4                                          # the yaw is inflated
  assert est.sigma[1] / DEG < s0[1] + 0.2, (s0, est.sigma / DEG)           # the pitch stays on B's floor (red: A1's pitch)
  # A1's ring is replaced by two fresh mini-blocks; B's is not yet
  for _ in range(2):
    f.add_a1(rot.from_euler(0, 0, 1.5 * DEG), R_VW)
  assert not f.kn_big["a1"] and f.kn_big["b"]
  est = f.estimate(R_VW)
  assert not est.b_active and est.b_pitch                                  # A1 serves the yaw, B the pitch


def test_TD3_a_small_applied_tilt_does_not_hand_the_yaw_back_to_a_stale_B():
  f = fusion_with_pairs()
  f.apply_tilt(rot.from_euler(0, 0, 1.5 * DEG))
  for _ in range(2):
    f.add_a1(rot.from_euler(0, 0, 1.5 * DEG), R_VW)
  assert not f.kn_big["a1"] and f.kn_big["b"]
  f.apply_tilt(rot.from_euler(0.3 * DEG, 0, 0))                           # A3 noise: 0.3 deg
  est = f.estimate(R_VW)
  assert f.kn_big["b"] and not est.b_active, "the yaw went back to B's stale ring"
  assert f.knock_effective > 0


def test_TD5_a_2_deg_step_in_the_newest_bin_only_is_carried_at_once(calibrated_pod):
  import copy
  cal = copy.deepcopy(calibrated_pod)
  _, g, c, _ = cal.tilt.ref
  a_mag, c_mag = 9.80665, 9.80665
  c2 = rot.rot_x(2.0 * DEG) @ c
  cal.tilt.win = [(g * a_mag, c * c_mag)] * 3 + [(g * a_mag, c2 * c_mag)]
  cal.apply_tilt_now = False
  cal.tilt_since = None
  cal._tilt_step(cal.clock + 1.0)
  mean_deg = math.degrees(rot.angle(cal.tilt.change()))
  assert mean_deg < 1.2                                                    # the window mean holds three old bins
  assert cal.fusion.pending_tilt / DEG > 1.8, cal.fusion.pending_tilt / DEG  # red before: p = the window mean


# ---------------------------------------------------------------------------------------------------- the table of 7.3 (what the range IS after a knock)
from openpilot.starpilot.sidepod.podcal import budget

KNOCK_TABLE = (                                 # (roll, pitch, yaw before in deg; expected ranges for k = 0.7 / 1.5 / 2.0 / 2.5 / 3.0)
  ("B and G", (1.0, 0.5, 0.6), (8.0, 8.0, 8.0, 8.0, 8.0)),
  ("B, no G yet", (1.5, 0.5, 0.6), (8.0, 8.0, 8.0, 8.0, 8.0)),
  ("A1 mature, no pairs", (1.5, 0.9, 1.0), (7.0, 7.0, 7.0, 7.0, 6.5)),
  ("A1 with 2-5 blocks", (1.5, 1.15, 1.22), (6.5, 6.5, 6.5, 6.5, 6.0)),
)


@pytest.mark.parametrize("name,before,expected", KNOCK_TABLE, ids=[r[0] for r in KNOCK_TABLE])
def test_the_range_after_a_knock_is_the_table_of_7_3(name, before, expected):
  roll, pitch, yaw = before
  for k, want in zip((0.7, 1.5, 2.0, 2.5, 3.0), expected):
    sig = dict(roll=roll * DEG, pitch=pitch * DEG, yaw=math.hypot(yaw, k) * DEG, height=0.10, x=0.30, y=0.06)
    assert budget.trusted_range(sig) == want, (name, k, budget.trusted_range(sig))


# ---------------------------------------------------------------------------------------------------- L6: stop-and-go (laneBlock row, coarse block, A2 medoid)
from openpilot.starpilot.sidepod.podcal.msg import Req, Status


def test_TA1_stop_and_go_calibrates_within_120_s_and_the_rows_tell_the_truth():
  scn = ps.Scenario(profile="stopgo", duration_s=200, seed=10110, pods=(ps.PodSpec("P0", "right", dev_deg=(0.466, 0.159, -3.953)),))
  cal = PodCalibrator("P0", factory_source="jig", factory_crc=1)
  res = ps.drive(scn, {"P0": cal})
  t_cal = None
  for t, out in res.steps:
    p = out["P0"]
    assert (p.progress == 100) == (p.status == Status.calibrated), (t, p.progress, p.status)
    if p.progress < 100 and p.status in (Status.calibrating, Status.uncalibrated):
      assert p.waitingFor or p.requirements, (t, p.progress)
      assert p.waitingFor, (t, p.progress, "99 % with nothing listed")
    if p.status == Status.calibrated and t_cal is None:
      t_cal = t
  assert t_cal is not None and t_cal < 120.0, t_cal


def test_TA2_a_bad_first_A2_block_does_not_hold_6_4_a():
  cal = PodCalibrator("P0", factory_source="jig", factory_crc=1)
  cal.psi_a1 = 0.0
  cal.r_vw = np.eye(3)
  good, bad = rot.from_euler(0, 0, 2 * DEG), rot.from_euler(0, 0, 40 * DEG)
  cal.a2_recent.append(bad)
  assert abs(cal._a2_medoid() - 40 * DEG) < 1e-6                           # one block: it is the medoid
  cal.a2_recent.append(good)
  cal.a2_recent.append(good)
  assert abs(cal._a2_medoid() - 2 * DEG) < 1e-6, "met at the third block"
  for _ in range(2):
    cal.a2_recent.append(good)
  assert abs(cal._a2_medoid() - 2 * DEG) < 1e-6


def test_TA3_cameras_turned_20_deg_are_flagged_from_the_first_coarse_block_and_never_calibrate():
  inj = ps.Inject()
  scn = ps.Scenario(profile="stopgo", duration_s=200, seed=10110, inject=inj, pods=(ps.PodSpec("P0", "right", dev_deg=(0.466, 0.159, -3.953)),))
  cal = PodCalibrator("P0", factory_source="jig", factory_crc=1)
  # the factory record says the cameras look where they do not: the same drive, the library's camera frames turned 20 deg about the vertical
  from openpilot.starpilot.sidepod.podcal import frames
  orig = frames.body_from_camera

  def turned(physical):
    return rot.rot_z(20 * DEG) @ orig(physical)
  frames.body_from_camera = turned
  try:
    res = ps.drive(scn, {"P0": cal})
  finally:
    frames.body_from_camera = orig
  assert cal.stats.get("coarseDisagree", 0) >= 1 and cal.vision_block_bad
  assert all(out["P0"].status != Status.calibrated for _, out in res.steps)


def test_TA4_a_coarse_block_is_never_offered_to_the_fusion():
  scn = ps.Scenario(profile="stopgo", duration_s=120, seed=10110, pods=(ps.PodSpec("P0", "right", dev_deg=(0.466, 0.159, -3.953)),))
  cal = PodCalibrator("P0", factory_source="jig", factory_crc=1)
  fine, offered = [], []
  orig_blk, orig_pair, orig_single = cal._on_lane_block, cal.fusion.add_pair, cal.fusion.add_single
  cal._on_lane_block = lambda *a, **k: (fine.append(1), orig_blk(*a, **k))[1]
  cal.fusion.add_pair = lambda *a, **k: (offered.append(1), orig_pair(*a, **k))[1]
  cal.fusion.add_single = lambda *a, **k: (offered.append(1), orig_single(*a, **k))[1]
  ps.drive(scn, {"P0": cal})
  assert cal.stats.get("coarseBlock", 0) >= 1
  assert len(offered) <= len(fine), (len(offered), len(fine))              # everything the fusion got came through the fine path


def test_TD4a_GravityRoll_rotate_turns_the_blocks_and_the_open_block_with_the_pod():
  from openpilot.starpilot.sidepod.podcal.imu_align import GravityRoll
  g = GravityRoll()
  base = np.array([0.01, -0.02, 1.0]) * 9.81
  for _ in range(GravityRoll.NEED * GravityRoll.BLOCK_BINS + 5):
    g.add_bin(base, 10.0)
  v0 = g.vector()
  assert v0 is not None and g.cur
  m = rot.rot_x(2.0 * DEG).T                                               # the pod rolled 2 deg: its gravity in B turns the other way
  g.rotate(m)
  assert np.allclose(g.vector(), rot.unit(m @ v0), atol=1e-6)
  assert np.allclose(g.cur[0], m @ rot.unit(base), atol=1e-6)


@pytest.mark.parametrize("seed", [24, 29])
def test_TD4_a_2_deg_roll_knock_with_G_active_leaves_the_roll_error_within_0_5_deg_of_its_value_before(seed):
  """design L5 (iii): G's blocks are in B and turn with the pod; red before: the stale blocks pulled the roll 1.0-1.2 deg off (seeds 24: +3-20 s, 29: +20 s)"""
  tk = ps.steady_moments(ps.Scenario(profile="straight", duration_s=900, seed=seed), start=420.0)[0]
  scn = ps.Scenario(profile="straight", duration_s=tk + 60, seed=seed, inject=ps.Inject(knocks=((tk, (2.0, 0.0, 0.0)),)),
                    pods=(ps.PodSpec("P0", "left", dev_deg=(1.0, -2.0, 3.0)),))
  cal = PodCalibrator("P0")
  res = ps.drive(scn, {"P0": cal})
  rows = ps.trace(res, "P0")
  assert cal.gravity_roll.count >= 5
  before = min(rows, key=lambda r: abs(r[0] - (tk - 4)))[2][0]
  for dt in (10, 20, 40):
    after = min(rows, key=lambda r: abs(r[0] - (tk + dt)))[2][0]
    assert abs(after - before) <= 0.5, (seed, dt, before, after)
