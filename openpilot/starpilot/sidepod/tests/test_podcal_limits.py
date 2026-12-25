"""The static lean limit (podcal/limits.py) and the checks that must not move with it.  Made-up pod only (podcal_odd.py)."""
import functools
import math

import numpy as np
import pytest

from openpilot.starpilot.sidepod import calibration
from openpilot.starpilot.sidepod.podcal import budget, facade, frames, fusion, limits, mount, record, rot, side
from openpilot.starpilot.sidepod.podcal.msg import MOUNT_FULL, MOUNT_INVALID, Reason
from openpilot.starpilot.sidepod.tests import podcal_odd as odd
from openpilot.starpilot.sidepod.tests import podcal_sim as ps
from openpilot.starpilot.sidepod.tests.test_podcal_odd_pod import TRUE
from openpilot.starpilot.sidepod.tests.test_podcal_record import SIZES, odd_document
from openpilot.starpilot.sidepod.tests.test_podcalibd_record import World, put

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


# ---------------------------------------------------------------------------------------------------------------- stated optics uncertainties
def sets(est):
  return np.degrees([est.sigma, est.sigma_settled, est.sigma_rss, est.sigma_settled_rss])


@pytest.fixture(scope="module")
def learned():
  """the fusion of a pod that has driven (rings filled)"""
  cal = facade.PodCalibrator("P0", **TRUE)
  ps.drive(scenario(0.0), {"P0": cal})
  return cal


def estimate_with(cal, design_lens, optics):
  cal.fusion.design_lens, cal.fusion.optics_sigma_deg = design_lens, optics
  return cal.fusion.estimate(cal.r_vw, g_b=cal.gravity_roll.vector())


def test_without_stated_optics_the_design_lens_floor_stays(monkeypatch, learned):
  assert fusion.FLOOR["design_lens"] == 1.0
  monkeypatch.setitem(fusion.FLOOR, "design_lens", 3.0)        # above what the drive reaches, so that it is seen
  plain, floored = sets(estimate_with(learned, False, None)), sets(estimate_with(learned, True, None))
  assert plain[:, 1:].max() < 3.0
  assert np.allclose(floored[:, 1:], 3.0)                      # pitch and yaw of all four sets
  assert np.allclose(floored[[0, 2, 3], 0], plain[[0, 2, 3], 0]) and floored[1, 0] == pytest.approx(3.0)      # roll: the settled set only, as before


@pytest.mark.parametrize("optics", [0.2, 0.5, 0.8])
def test_stated_optics_are_root_summed_into_every_set_and_replace_the_floor(monkeypatch, learned, optics):
  monkeypatch.setitem(fusion.FLOOR, "design_lens", 3.0)        # a floor that were still applied would be seen
  plain = sets(estimate_with(learned, False, None))
  assert np.allclose(sets(estimate_with(learned, True, optics)), np.hypot(plain, optics))


def test_the_calibrator_hands_the_stated_optics_to_the_fusion_and_publishes_them():
  none = facade.PodCalibrator("P0", **TRUE)
  some = facade.PodCalibrator("P0", optics_sigma_deg=0.8, **TRUE)
  some.redo("1:P0")
  assert none.fusion.optics_sigma_deg is None and some.fusion.optics_sigma_deg == 0.8
  out = [ps.drive(scenario(0.0), {"P0": c}).steps[-1][1]["P0"] for c in (none, facade.PodCalibrator("P0", optics_sigma_deg=0.8, **TRUE))]
  assert all(math.degrees(min(c.rpyStd[i] for c in out[1].cameras)) >= 0.8 for i in range(3))
  assert math.degrees(out[0].cameras[0].rpyStd[0]) < math.degrees(out[1].cameras[0].rpyStd[0])


# the table of the design: (roll, pitch, yaw sigma) of three states x the extra camera sigma, height 10 cm
TABLE = [((1.52, 0.94, 1.03), (6.5, 6.5, 6.5, 6.5, 6.0)),
         ((1.52, 0.53, 0.63), (7.5, 7.5, 7.5, 7.0, 6.5)),
         ((1.03, 0.53, 0.63), (8.0, 8.0, 7.5, 7.5, 6.5))]


@pytest.mark.parametrize("sigma,ranges", TABLE)
def test_the_range_that_follows_from_the_stated_optics(sigma, ranges):
  for extra, want in zip((0.0, 0.2, 0.3, 0.5, 0.8), ranges, strict=True):
    roll, pitch, yaw = (math.hypot(x, extra) * D for x in sigma)
    assert budget.trusted_range({"roll": roll, "pitch": pitch, "yaw": yaw, "height": 0.10, "x": 0.30, "y": 0.06}) == want, extra


def stated(**values):
  doc = odd_document()
  doc["podRecord"].update(values)
  return calibration.parse(doc)


def test_stated_optics_are_read_root_summed_and_leave_the_basis_alone():
  with_them, without = stated(lensSigmaDeg=0.3, cameraAngleSigmaDeg=0.4), stated()
  a, b = (record.from_calibration(c, odd.FLIP, SIZES)[0] for c in (with_them, without))
  assert a.optics_sigma_deg == pytest.approx(0.5) and b.optics_sigma_deg is None
  assert a.basis() == b.basis() and a.calibrator_args()["optics_sigma_deg"] == a.optics_sigma_deg
  assert stated(lensSigmaDeg=0.05, cameraAngleSigmaDeg=0.1).pod_record_error == ""
  assert stated(lensSigmaDeg=5.0, cameraAngleSigmaDeg=5.0).pod_record_error == ""


@pytest.mark.parametrize("values", [{"lensSigmaDeg": 0.3}, {"cameraAngleSigmaDeg": 0.4}]
                         + [{"lensSigmaDeg": bad, "cameraAngleSigmaDeg": 0.4} for bad in (0.0, 0.04, -0.3, 5.1, float("nan"), float("inf"), True, "0.3", None)]
                         + [{"lensSigmaDeg": 0.3, "cameraAngleSigmaDeg": bad} for bad in (0.0, 0.09, -0.4, 5.1, float("nan"), False, None)])
def test_a_block_with_unusable_optics_numbers_is_refused(values):
  cal = stated(**values)
  assert cal.pod_record is None and cal.pod_record_error in ("keys", "lensSigmaDeg", "cameraAngleSigmaDeg")


def test_the_daemon_builds_the_calibrator_with_the_stated_optics(tmp_path):
  doc = odd_document()
  doc["podRecord"].update(lensSigmaDeg=0.3, cameraAngleSigmaDeg=0.4)
  put(tmp_path, doc)
  w = World(tmp_path).link(3)
  assert w.cal.fusion.optics_sigma_deg == pytest.approx(0.5)


pytestmark = pytest.mark.montecarlo
