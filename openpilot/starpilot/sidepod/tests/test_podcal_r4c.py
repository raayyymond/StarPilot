"""podcal revision 4.2, package R4c: unit tests of the new rules on a synthetic rig (no simulator).  Named after the design's T-xx rows."""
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
  r.run(15.0)                                                            # a second handling, more than 10 s later, is a second event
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
