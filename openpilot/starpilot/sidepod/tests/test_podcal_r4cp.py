"""podcal R4c patches (diagnosis dpr4c, 2026-12-13): one regression test per patch.  Each pinned Monte-Carlo case is a run that FAILED on the
tree before the patch (numbers in the comments) and passes after it.  The cases are `podcal_mc.mc` cases, run with `mc.work` (deterministic by
seed; 20 to 120 s each)."""
import functools

import numpy as np
import pytest

from openpilot.starpilot.sidepod.tests.podcal_mc import mc
from openpilot.starpilot.sidepod.tests.podcal_rig import DEG, Rig


@functools.lru_cache(maxsize=None)
def case(set_, cid):
  d = mc.work(next(c for c in mc.cases(set_) if c["id"] == cid))
  assert not d["error"], d["error"]
  return d


# ---------------------------------------------------------------------------------------------------- H1: the stop jerk of the simulator
def test_H1_hard_brakes_do_not_make_pitch_steps_of_4_deg_at_every_stop():
  """imu-047: with hard brakes injected the speed was smoothed over 5 samples (24 ms): pitch jumped 3.9 deg at every stop, so the largest 2 s
  handling integral read 3.81 deg (bar < 2.5); 0.68 with the 0.25 s smoothing"""
  d = case("imu", "imu-047")
  assert d["handling_max_deg"] < 2.5, d["handling_max_deg"]


# ---------------------------------------------------------------------------------------------------- H2: the road under a standing car
def test_H2_a_standing_car_does_not_roll_with_the_road_clock():
  """gentle-fast-015: the road slope changed with time, the standing car rolled about 1 deg/s during the re-seat and S1's comma-rate gate kept
  emptying the window: phi 1.07 deg against a true angle of 2.69 (bar 0.3); 2.67 with the road clock frozen at standstill"""
  d = case("gentle", "gentle-fast-015")
  assert d["s1_opened"] and abs(d["s1_phi"] - d["angle_true"]) <= 0.3, (d["s1_phi"], d["angle_true"])


# ---------------------------------------------------------------------------------------------------- P1a: A3 norm-difference gate
def test_P1a_one_vibration_bin_does_not_become_the_pending_tilt_imu228():
  """imu-228 (63.05 s): one quiet 0.5 s bin whose accelerometer norm differs by 0.90 m/s^2 from the comma's gave a tilt change of 2.02 deg
  (bar < 2.0); 1.12 with the norm-difference gate"""
  d = case("imu", "imu-228")
  assert d["tilt_max"] < 2.0, d["tilt_max"]


def test_P1a_one_vibration_bin_does_not_zero_the_range_clean085():
  """clean-085 (175.55 s): a bin with |a_pod| - |a_comma| = 0.9 m/s^2 set the pending tilt to 5.42 deg, the trusted range of both cameras went
  to zero for about 6 s in a clean drive; no return to zero with the gate"""
  d = case("clean", "clean-085")
  assert d["range_back_to_zero"] == 0, d["range_back_to_zero"]


# ---------------------------------------------------------------------------------------------------- P2: S1 needs a valid A1
def test_P2_s1_does_not_run_on_the_preliminary_estimate():
  """design 7.3: S1 reads R_BW from a valid A1.  With only the preliminary estimate (no A1 block yet, imu-145 after a counted link-up) the standing
  body's roll leaked through the wrong R_BW: a 2.5 deg turn at rest opened a disturbance (imu-145: S1 window sum 0.53 deg)"""
  from openpilot.starpilot.sidepod.tests.test_podcal_r4c import spin
  r = Rig(seed=2)
  r.cal.fusion.a2.items = [np.eye(3)]                                      # a preliminary R_WB from A2, no A1 block
  r.run(8.0)
  est = r.cal._estimate()
  assert est.source == "prelim" and est.r_wb is not None
  r.run(3.0, pod_w=spin(r.t, r.t + 3.0, [0.0, 0.0, 2.5 * DEG / 3.0]))
  r.run(6.0)
  assert r.cal.disturbance_log == [] and not r.cal.s1_open and r.cal.s1_max_deg == 0.0, (r.cal.disturbance_log, r.cal.s1_max_deg)


# ---------------------------------------------------------------------------------------------------- harness: range back to zero at the output rate
def test_harness_range_back_to_zero_sees_a_dip_of_one_output_step():
  """the clean-set check sampled the trace at 1 Hz (stride 4) and missed dips under 1 s; it now reads every 4 Hz output"""
  from types import SimpleNamespace as NS

  def out(r0, r1):
    return {"P0": NS(cameras=[NS(trustedRangeM=r0), NS(trustedRangeM=r1)])}

  steps = [(0.25 * i, out(8.0 if i != 5 else 0.0, 8.0)) for i in range(40)]     # camera 0 dips to zero for ONE 0.25 s output
  steps[0] = (0.0, out(0.0, 0.0))                                                  # starts at zero (not "back to zero")
  assert mc.range_returns_to_zero(steps) == 1
  assert mc.range_returns_to_zero(steps[::4]) == 0                                 # the old 1 Hz sampling: the dip is invisible
  assert mc.range_returns_to_zero([(0.25 * i, out(8.0, 8.0)) for i in range(8)]) == 0
