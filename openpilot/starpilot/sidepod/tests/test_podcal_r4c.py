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
