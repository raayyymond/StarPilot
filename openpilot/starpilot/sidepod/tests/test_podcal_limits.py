"""The static lean limit (podcal/limits.py) and the checks that must not move with it.  Made-up pod only (podcal_odd.py)."""
import functools
import math

import numpy as np
import pytest

from openpilot.starpilot.sidepod.podcal import budget, facade, frames, fusion, limits, mount, rot, side
from openpilot.starpilot.sidepod.podcal.msg import MOUNT_FULL, MOUNT_INVALID, Reason
from openpilot.starpilot.sidepod.tests import podcal_odd as odd
from openpilot.starpilot.sidepod.tests import podcal_sim as ps
from openpilot.starpilot.sidepod.tests.test_podcal_odd_pod import TRUE

D = math.pi / 180.0
WIDE = (60.0, 60.0)                  # roll limits of the tests that look at something else than the limit


def scenario(lean, duration_s=odd.DRIVE_S, inject=None):
  pod = odd.spec("left", dev_deg=(lean, 2.0, 3.0))
  return ps.Scenario(profile="town", duration_s=duration_s, seed=3, pods=(pod,), inject=inject or ps.Inject())


@functools.cache
def drive(lean, wide=False, knock=0.0, replug=0.0, duration_s=odd.DRIVE_S, small_angle=False):
  """-> (result, calibrator).  wide: the roll limit is out of the way; small_angle: see `_shortcut`"""
  inject = ps.Inject(knocks=((60.0, (knock, 0.0, 0.0)),) if knock else (),
                     removals=(ps.Removal(75.0, "unplug", dur_s=20.0, dev_deg=(replug, 0.0, 0.0)),) if replug else ())
  with pytest.MonkeyPatch.context() as patch:
    if wide:
      patch.setitem(mount.LIMITS_DEG, "roll", WIDE)
    if small_angle:
      patch.setattr(fusion.Fusion, "estimate", _shortcut(fusion.Fusion.estimate))
    cal = facade.PodCalibrator("P0", **TRUE)
    return ps.drive(scenario(lean, duration_s, inject), {"P0": cal}), cal


def _shortcut(estimate):
  """the attitude with the deviation from the designed mount (the lean) applied as I + [v x] made a rotation again, instead of exactly"""
  def patched(self, r_vw, *a, **kw):
    est = estimate(self, r_vw, *a, **kw)
    if est.r_vb is not None:
      nominal = frames.vehicle_from_body_nominal("left")
      v = rot.to_rotvec(est.r_vb @ nominal.T)
      skew = np.array([[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]])
      est.r_vb = rot.project(np.eye(3) + skew) @ nominal
    return est
  return patched


def pods(res):
  return [out["P0"] for _, out in res.steps]


def names(p):
  return {r.name for r in p.reasons}


# ---------------------------------------------------------------------------------------------------------------- the limit
def test_the_lean_is_tested_on_estimate_plus_sigma_against_20_with_hysteresis():
  assert limits.STATIC_LEAN_LIMIT_DEG == 20.0 and mount.LIMITS_DEG["roll"] == (20.0, 20.0)
  for sign in (1.0, -1.0):
    band = mount.BandState()
    assert band.update((sign * 15.0, 0, 0), frames.LEFT, 5.0) == (MOUNT_FULL, [])
    assert band.update((sign * 18.5, 0, 0), frames.LEFT, 1.5) == (MOUNT_FULL, [])
    assert band.update((sign * 18.6, 0, 0), frames.LEFT, 1.5) == (MOUNT_INVALID, [Reason.rolled])
    assert band.update((sign * 18.1, 0, 0), frames.LEFT, 1.5)[0] == MOUNT_INVALID          # back only 0.5 deg inside
    assert band.update((sign * 18.0, 0, 0), frames.LEFT, 1.5) == (MOUNT_FULL, [])


def test_pitch_yaw_and_the_movement_checks_keep_their_values():
  assert mount.LIMITS_DEG["pitch"] == mount.LIMITS_DEG["yaw"] == (10.0, 15.0)
  assert (mount.HYSTERESIS_DEG, side.TILT_NOT_MOUNTED_DEG) == (0.5, 25.0)
  want = {"LINK_GAP_S": 3.0, "LINK_TILT_MOVED_DEG": 1.5, "TILT_APPLY_DEG": 0.2, "TILT_MOVED_DEG": 3.0, "HANDLING_MOVED_DEG": 5.0,
          "S1_OPEN_DEG": 1.0, "PEER_SAME_DEG": 0.3, "SLEW_DEG": 0.2}
  assert {k: getattr(facade, k) for k in want} == want
  assert facade.TILT_HOLD_S == 2.0


@pytest.mark.parametrize("lean", [-15.0, 15.0])
def test_a_pod_leaning_15_deg_calibrates_and_is_never_red_on_the_way(lean):
  res, _ = drive(lean)
  assert pods(res)[-1].status.name == "calibrated"
  assert all(c.mountBand == MOUNT_FULL for c in pods(res)[-1].cameras)
  assert not [p for p in pods(res) if p.status.name == "invalid" or "rolled" in names(p)]


@pytest.mark.parametrize("lean", [-20.5, 20.5])
def test_a_pod_leaning_past_the_limit_never_calibrates(lean):
  res, _ = drive(lean)
  assert not [p for p in pods(res) if p.status.name == "calibrated"]
  assert all(c.trustedRangeM == 0.0 for p in pods(res) for c in p.cameras)
  assert pods(res)[-1].status.name == "invalid" and "rolled" in names(pods(res)[-1])


@pytest.mark.parametrize("source,blocks,lean,refused", [("prelim", 0, 16.0, False), ("a1", 1, 16.0, False), ("a1", 2, 16.0, True),
                                                        ("prelim", 0, 19.9, False), ("prelim", 0, 21.0, True), ("a1", 1, 21.0, True)])
def test_a_preliminary_estimate_is_judged_without_its_sigma(monkeypatch, source, blocks, lean, refused):
  """sigma 5 deg in every case: with it 16 deg would be refused; 2 blocks count as measured"""
  cal = facade.PodCalibrator("P0")
  cal.decider.side = "left"
  est = fusion.Estimate()
  r_vb = rot.rot_x(lean * D) @ frames.vehicle_from_body_nominal("left")
  est.r_vb, est.r_wb, est.source = r_vb, r_vb, source
  est.sigma = est.sigma_rss = est.sigma_settled = est.sigma_settled_rss = np.full(3, 5.0 * D)
  est.bias = est.bias_settled = np.zeros(3)
  monkeypatch.setattr(cal, "_estimate", lambda: est)
  monkeypatch.setattr(cal.fusion, "counts", lambda: {"a1": blocks, "a2": 1, "pairs": 0, "b": 0, "singles": 0})
  out = cal.step(10.0)
  assert [c.mountBand == MOUNT_INVALID for c in out.cameras] == [refused, refused]


# ---------------------------------------------------------------------------------------------------------------- the lean and the maths
def lean_errors(small_angle=False):
  """{lean: (roll, pitch, yaw) error in deg of the final published attitude against the truth}"""
  out = {}
  for lean in (0.0, -15.0, 15.0, -20.0, 20.0):
    res, _ = drive(lean, wide=True, small_angle=small_angle)
    last = pods(res)[-1]
    assert last.status.name == "calibrated", lean
    t = res.steps[-1][0]
    out[lean] = ps.attitude_error_deg(last.rpy, res.world.r_vb(res.specs[0], t))
  return out


def assert_the_lean_does_not_change_the_error(errors):
  for lean, e in errors.items():
    assert np.abs(np.array(e) - np.array(errors[0.0])).max() <= 0.5, (lean, e, errors[0.0])


def test_the_attitude_error_does_not_grow_with_the_lean():
  assert_the_lean_does_not_change_the_error(lean_errors())


def test_a_small_angle_shortcut_would_be_noticed():
  errors = lean_errors(small_angle=True)
  with pytest.raises(AssertionError):
    assert_the_lean_does_not_change_the_error(errors)


# ---------------------------------------------------------------------------------------------------------------- movement checks and the lean
def moved(lean, **what):
  res, cal = drive(lean, wide=True, **what)
  return cal.moved_log


@pytest.mark.parametrize("what", [{"knock": 4.0, "duration_s": 150.0}, {"replug": 2.5, "duration_s": 130.0}])
def test_a_moved_pod_is_noticed_at_the_same_time_whatever_the_lean(what):
  level = moved(0.0, **what)
  assert len(level) == 1
  for lean in (-20.0, 20.0):
    got = moved(lean, **what)
    assert [trigger for _, trigger in got] == [trigger for _, trigger in level], lean
    assert abs(got[0][0] - level[0][0]) <= 1.0, (lean, got, level)


def test_a_small_change_at_a_replug_is_no_moved_event_at_any_lean():
  for lean in (0.0, -20.0, 20.0):
    assert moved(lean, replug=1.0, duration_s=130.0) == [], lean


# ---------------------------------------------------------------------------------------------------------------- the ceiling on the range
@pytest.mark.parametrize("formula,published", [(12.0, 8.5), (8.5, 8.5), (8.0, 8.0), (6.5, 6.5)])
def test_the_trusted_range_is_the_formula_and_never_above_8_5(monkeypatch, formula, published):
  assert limits.TRUSTED_RANGE_CEILING_M == 8.5
  monkeypatch.setattr(budget, "trusted_range", lambda *a, **kw: formula)
  monkeypatch.setattr(budget, "RISE_M_PER_S", 100.0)          # the rise limit is not what is looked at here
  cal = facade.PodCalibrator("P0", **TRUE)
  res = ps.drive(scenario(0.0), {"P0": cal})
  assert [c.trustedRangeM for c in pods(res)[-1].cameras] == [published, published]
  assert set(cal.range_noresid.values()) == {published}


pytestmark = pytest.mark.montecarlo
