"""podcal revision 4, step 2: the interface of design 8.1 (physical camera index only, declared role as a checked claim, objects only
counted, form 1 of the side check on differences, (b) needs a fresh block, clock rules).  Each test failed on the revision-3 library."""
import functools
import math

import numpy as np
import pytest

from openpilot.starpilot.sidepod.podcal import frames, side as sd
from openpilot.starpilot.sidepod.podcal.facade import PodCalibrator
from openpilot.starpilot.sidepod.podcal.msg import Reason, Status
from openpilot.starpilot.sidepod.tests import podcal_sim as ps


def names(pod):
  return {r.name for r in pod.reasons}


@functools.lru_cache(maxsize=None)
def sign_error_run(seed, mode, minutes, profile="town", marked=None):
  scn = ps.Scenario(profile=profile, duration_s=minutes * 60, seed=seed, marked=marked,
                    inject=ps.Inject(shared_sign_error=True, declared_role_mode=mode),
                    pods=(ps.PodSpec("P0", "left", dev_deg=(1.0, -1.0, 2.0)),))
  return ps.drive(scn, {"P0": PodCalibrator("P0")})


def test_I1_sign_error_with_pod_labelled_roles_ends_in_side_contradicted():
  """the pod labels its roles by the TRUE side; the library works on the physical index: the wrong side is found, not hidden"""
  res = sign_error_run(6, "truth", 4)
  seen, t_contra = set(), None
  for t, out in res.steps:
    p = out["P0"]
    seen |= names(p)
    assert not p.sideConfirmed and all(c.trustedRangeM == 0 for c in p.cameras)
    if Reason.sideContradicted in p.reasons and t_contra is None:
      t_contra = t
  assert t_contra is not None and t_contra <= 200.0, f"never contradicted; reasons seen {sorted(seen)}"
  assert res.steps[-1][1]["P0"].status == Status.invalid


def test_I1b_sign_error_with_told_roles_ends_in_side_contradicted():
  res = sign_error_run(6, "told", 4)
  assert any(Reason.sideContradicted in out["P0"].reasons for t, out in res.steps)
  assert not any(out["P0"].sideConfirmed for t, out in res.steps)


def test_I2_opposite_declared_roles_for_5_s_is_a_role_mismatch():
  scn = ps.Scenario(profile="town", duration_s=100, seed=5, inject=ps.Inject(declared_role_mode="inverted"),
                    pods=(ps.PodSpec("P0", "left", dev_deg=(1.0, -1.0, 2.0)),))
  res = ps.drive(scn, {"P0": PodCalibrator("P0")})
  first = next((t for t, out in res.steps if Reason.roleMismatch in out["P0"].reasons), None)
  assert first is not None and first < 100.0
  assert res.steps[-1][1]["P0"].status == Status.invalid
  assert not any(out["P0"].sideConfirmed for t, out in res.steps)


def test_I2b_consistent_declared_roles_never_raise_a_mismatch():
  scn = ps.Scenario(profile="town", duration_s=90, seed=5, pods=(ps.PodSpec("P0", "right", dev_deg=(1.0, -1.0, 2.0)),))
  res = ps.drive(scn, {"P0": PodCalibrator("P0")})
  assert not any(Reason.roleMismatch in out["P0"].reasons for t, out in res.steps)


def test_I3_sign_error_with_overtaking_objects_and_no_lines_is_never_confirmed():
  """objects expanding in the camera that the (wrong) side makes the forward one used to CONFIRM it"""
  res = sign_error_run(3, "told", 6, profile="slowlane", marked=False)
  assert not any(out["P0"].sideConfirmed for t, out in res.steps)
  assert res.steps[-1][1]["P0"].status != Status.calibrated


def test_I3b_objects_are_only_counted():
  c = PodCalibrator("P0")
  c.step(1.0)
  for i in range(50):
    c.feed_object(1.0 + i * 0.01, 0, True)
    c.feed_object(1.0 + i * 0.01, 1, False)
  assert not c.check.confirmed and not c.check.contradicted_any
  assert c.stats.get("objects", 0) == 100


def test_I4_lane_change_relabel_jumps_alone_do_not_pass_form_1():
  """both series jump by a lane width when the line labels change; with the differences taken they are dropped"""
  chk = sd.SideCheck()
  rng = np.random.default_rng(1)
  t, off_p, off_c = 0.0, 1.8, 1.8
  for k in range(400):
    t += 0.5
    if k % 20 == 19:
      off_p += 3.6 * (1 if (k // 20) % 2 == 0 else -1)
      off_c += 3.6 * (1 if (k // 20) % 2 == 0 else -1)
    chk.feed(t, off_p + rng.normal(0, 0.004), off_c + rng.normal(0, 0.004))
    chk.feed(t + 0.1, off_p + rng.normal(0, 0.004), off_c + rng.normal(0, 0.004))
  assert not chk.passed and not chk.contradicted


def test_I4b_real_wander_passes_and_inverse_wander_contradicts():
  for sign, attr in ((1.0, "passed"), (-1.0, "contradicted")):
    chk = sd.SideCheck()
    rng = np.random.default_rng(2)
    t = 0.0
    for k in range(200):
      t += 0.5
      w = 0.15 * math.sin(2 * math.pi * 0.1 * t) + rng.normal(0, 0.02)
      chk.feed(t, 1.8 + sign * w + rng.normal(0, 0.005), 1.8 + w + rng.normal(0, 0.005))
    assert getattr(chk, attr)


def test_I5_form_1_without_a_fresh_block_does_not_confirm():
  ok = dict(detected="left", a_agree=True, form1=True, form2=False, fresh_blocks=1, lines_seen=True, vision_disagrees=False, contradicted=False, bad=None)
  assert sd.confirmation(**ok)
  assert not sd.confirmation(**{**ok, "fresh_blocks": 0})                      # a stored base is not a block made since this link-up
  assert not sd.confirmation(**{**ok, "fresh_blocks": 0, "form1": False, "form2": False})
  waived = {**ok, "form1": False, "form2": True, "fresh_blocks": 0, "lines_seen": False}
  assert sd.confirmation(**waived)                                              # form 2, and no lane line has been seen at all
  assert not sd.confirmation(**{**waived, "lines_seen": True})
  assert not sd.confirmation(**{**ok, "contradicted": True})
  assert not sd.confirmation(**{**ok, "vision_disagrees": True})


def test_I6_a_future_timestamp_in_feed_car_does_not_pin_the_clock():
  c = PodCalibrator("P0")
  c.step(1.0)
  c.feed_car(1.0, 10.0, False, True, 0.0, False)
  c.feed_car(1e6, 10.0, False, True, 0.0, False)
  assert c.stats.get("clockJump", 0) == 1
  c.step(20.0)
  assert c.clock == 20.0 and c.limiter[frames.ROLE_FORWARD].t == 20.0
  c.feed_comma_lanes(23.5, 1.8, 0.9, -1.8, 0.9, 0.0)               # 3.5 s ahead of the clock
  assert c.stats.get("clockJump", 0) == 2
  c.feed_pod_lanes(1e9, 0, [], 0)
  c.feed_object(1e9, 0, True)
  assert c.stats.get("clockJump", 0) == 4
  c.step(21.0)
  assert c.clock == 21.0


def test_I6b_a_backward_step_clock_re_anchors_without_letting_the_range_rise():
  c = PodCalibrator("P0")
  c.step(100.0)
  c.limiter[0].value = c.limiter[1].value = 3.0
  c.step(97.0)                                                   # a small step back: ignored
  assert c.clock == 100.0 and c.stats.get("timeBackwards", 0) == 1
  c.step(10.0)                                                   # more than 5 s back: every timer re-anchored
  assert c.clock == 10.0 and c.limiter[0].t == 10.0 and c.limiter[0].value <= 3.0
  c.step(10.5)
  assert c.limiter[0].value <= 3.0


def test_garbage_and_absurd_values_are_rejected_without_state_change():
  c = PodCalibrator("P0")
  c.step(1.0)
  before = (c.v, c.standstill, len(c.v_hist))
  nan, inf = float("nan"), float("inf")
  for args in ((1.0, nan, False, True, 0.0, False), (1.0, inf, False, True, 0.0, False), (1.0, 1e9, False, True, 0.0, False),
               (1.0, 10.0, False, True, 1e9, False), (nan, 10.0, False, True, 0.0, False)):
    c.feed_car(*args)
  assert (c.v, c.standstill, len(c.v_hist)) == before
  c.feed_comma_imu(1.0, (1e30, 0, 0), (0, 0, 0))
  c.feed_pod_imu(1.0, (0, 0, 9.8), (1e9, 0, 0))
  c.feed_pod_lanes(1.0, 0, [], 7)
  c.feed_pod_lanes(1.0, 2, [], 0)
  c.feed_pod_lanes(inf, 0, [], 0)
  c.feed_object(1.0, 5, True)
  assert c.stats.get("garbage", 0) + c.stats.get("absurd", 0) + c.al.counters["garbage"] >= 9
  assert c.step(2.0).status in (Status.uncalibrated, Status.calibrating)
