"""The static lean limit (podcal/limits.py) and the checks that must not move with it.  Made-up pod only (podcal_odd.py)."""
import functools
import math

import numpy as np
import pytest

from openpilot.starpilot.sidepod import calibration, podcalibd
from openpilot.starpilot.sidepod.podcal import budget, facade, frames, fusion, limits, mount, record, rot, side
from openpilot.starpilot.sidepod.podcal import msg as pm
from openpilot.starpilot.sidepod.podcal.msg import MOUNT_FULL, MOUNT_INVALID, MOUNT_REDUCED, Reason
from openpilot.starpilot.sidepod.tests import podcal_odd as odd
from openpilot.starpilot.sidepod.tests import factory_util as fu
from openpilot.starpilot.sidepod.tests import podcal_sim as ps
from openpilot.starpilot.sidepod.tests import podcalibd_util as u
from openpilot.starpilot.sidepod.tests.test_podcal_odd_pod import TRUE
from openpilot.starpilot.sidepod.tests.test_podcal_record import SIZES, odd_document
from openpilot.starpilot.sidepod.tests.test_podcalibd_record import FLIPPED, World, listed, put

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
    band.settle()
    assert band.update((sign * 15.0, 0, 0), frames.LEFT, 5.0) == (MOUNT_FULL, [])
    assert band.update((sign * 18.5, 0, 0), frames.LEFT, 1.5) == (MOUNT_FULL, [])
    assert band.update((sign * 18.6, 0, 0), frames.LEFT, 1.5) == (MOUNT_INVALID, [Reason.rolled])
    assert band.update((sign * 18.1, 0, 0), frames.LEFT, 1.5)[0] == MOUNT_INVALID          # back only 0.5 deg inside
    assert band.update((sign * 18.0, 0, 0), frames.LEFT, 1.5) == (MOUNT_FULL, [])


@pytest.mark.parametrize("sign", [1.0, -1.0])
def test_nothing_is_latched_before_the_pod_is_calibrated(sign):
  """18.2 deg of lean: refused with the large early sigma, inside the limit with the later one -- the same answer on both sides"""
  band = mount.BandState()
  assert band.update((sign * 18.2, 0, 0), frames.LEFT, 1.9)[0] == MOUNT_INVALID
  assert band.update((sign * 18.2, 0, 0), frames.LEFT, 1.67)[0] == MOUNT_FULL
  band.settle()                                                                          # calibrated: from here on 0.5 deg to come back
  assert band.update((sign * 18.2, 0, 0), frames.LEFT, 1.9)[0] == MOUNT_INVALID
  assert band.update((sign * 18.2, 0, 0), frames.LEFT, 1.67)[0] == MOUNT_INVALID
  assert band.update((sign * 17.8, 0, 0), frames.LEFT, 1.67)[0] == MOUNT_FULL
  assert band.update((sign * 19.0, 0, 0), frames.LEFT, 1.67)[0] == MOUNT_INVALID          # above the usable limit: refused
  band.reset()
  assert not band.settled


def angle_steps(cal, monkeypatch, leans, sigma_deg):
  """the calibrator over made-up estimates, one step per entry -> [(status, mount bands)]"""
  cal.decider.side = "left"
  now = {}
  monkeypatch.setattr(cal, "_estimate", lambda: now["est"])
  monkeypatch.setattr(cal.fusion, "counts", lambda: {"a1": 3, "a2": 1, "pairs": 0, "b": 0, "singles": 0})
  out = []
  for k, (lean, sigma) in enumerate(zip(leans, sigma_deg, strict=True)):
    est = now["est"] = fusion.Estimate()
    est.r_vb = est.r_wb = rot.rot_x(lean * D) @ frames.vehicle_from_body_nominal("left")
    est.source = "a1"
    est.sigma = est.sigma_rss = est.sigma_settled = est.sigma_settled_rss = np.full(3, sigma * D)
    est.bias = est.bias_settled = np.zeros(3)
    step = cal.step(10.0 + k)
    out.append(sorted({c.mountBand for c in step.cameras}))
  return out


@pytest.mark.parametrize("lean", [18.2, -18.2])
def test_the_calibrator_settles_its_bands_only_when_calibrated_and_again_after_a_move(monkeypatch, lean):
  cal = facade.PodCalibrator("P0")
  assert angle_steps(cal, monkeypatch, [lean, lean], [1.9, 1.67]) == [[MOUNT_INVALID], [MOUNT_FULL]]
  assert not any(b.settled for b in cal.bands.values())                                   # never `calibrated`: still no memory
  for b in cal.bands.values():
    b.settle()
  cal._moved(20.0, "M2tilt")
  assert not any(b.settled or max(b.level.values()) for b in cal.bands.values())


def test_no_flicker_once_calibrated(monkeypatch):
  """a calibrated pod whose yaw then wavers over the full limit changes its band once, not with every step"""
  monkeypatch.setattr(budget, "trusted_range", lambda *a, **kw: 8.0)
  cal = facade.PodCalibrator("P0", **TRUE)
  res = ps.drive(scenario(0.0), {"P0": cal})
  assert cal.status.name == "calibrated"
  t, yaw = res.steps[-1][0], [11.8]
  monkeypatch.setattr(mount, "attitude_error_deg", lambda r_vc, r_design: (0.0, 0.0, yaw[0]))
  bands = []
  for k in range(20):
    yaw[0] = 12.2 if k % 2 else 11.8
    bands.append({c.mountBand for c in cal.step(t + 0.25 * (k + 1)).cameras})
  assert bands == [{MOUNT_FULL}] + [{MOUNT_REDUCED}] * 19


def test_pitch_yaw_and_the_movement_checks_keep_their_values():
  assert (mount.LIMITS_DEG["pitch"], mount.LIMITS_DEG["yaw"]) == ((10.0, 18.0), (12.0, 20.0))
  assert (mount.HYSTERESIS_DEG, side.TILT_NOT_MOUNTED_DEG) == (0.5, 35.0)
  assert [side.mount_reason(t) for t in (26.0, 34.9, 35.1, 90.1)] == [None, None, Reason.notMounted, Reason.upsideDown]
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


# ---------------------------------------------------------------------------------------------------------------- the range in the reduced band
@pytest.mark.parametrize("dev,formula,band,published", [
  ((0.0, 2.0, 16.0), 8.0, MOUNT_REDUCED, 8.0),         # turned: reduced by the angle, no window clipped
  ((0.0, 2.0, 16.0), 12.0, MOUNT_REDUCED, 8.5),        # never above the ceiling
  ((0.0, 3.0, 14.0), 8.0, MOUNT_REDUCED, 8.0),
  ((0.0, 12.0, 3.0), 8.0, MOUNT_REDUCED, 6.0),         # tipped: reduced by the angle and the detector window clipped
  ((0.0, 7.0, 3.0), 8.0, MOUNT_FULL, 8.0),             # inside the full pitch limit: a clipped detector window changes nothing
  ((0.0, 7.0, 3.0), 12.0, MOUNT_FULL, 8.5),
  ((0.0, 12.0, 3.0), 5.5, MOUNT_REDUCED, 5.5),
  ((0.0, 7.0, -11.0), 8.0, MOUNT_FULL, 6.0),           # yaw 10-12 was reduced before: a clip still caps it
  ((0.0, 3.0, 11.0), 8.0, MOUNT_FULL, 8.0),
  ((0.0, 7.0, -9.0), 8.0, MOUNT_FULL, 8.0),
  ((0.0, 2.0, 3.0), 8.0, MOUNT_FULL, 8.0)])
def test_a_reduced_band_is_capped_only_while_a_window_is_clipped(monkeypatch, dev, formula, band, published):
  monkeypatch.setattr(budget, "trusted_range", lambda *a, **kw: formula)
  monkeypatch.setattr(budget, "RISE_M_PER_S", 100.0)
  cal = facade.PodCalibrator("P0", **TRUE)
  scn = ps.Scenario(profile="town", duration_s=odd.DRIVE_S, seed=3, pods=(odd.spec("left", dev_deg=dev),))
  last = ps.drive(scn, {"P0": cal}).steps[-1][1]["P0"]
  assert last.status.name == "calibrated"
  assert [(c.mountBand, c.trustedRangeM) for c in last.cameras] == [(band, published)] * 2
  assert cal.window_clip == (mount.DET_CLIPPED if dev[1] > 5.0 else 0) and set(cal.range_noresid.values()) == {published}
  assert {lim.value for lim in cal.limiter.values()} == {published}      # the rise limiter is capped with it: no jump when the cap goes
  daemon = u.new_daemon()                              # and the clip is counted
  daemon._note_window_clip(podcalibd._Pod("P0", 0, cal))
  assert daemon.stats.get("detWindowClipped", 0) == (dev[1] > 5.0) and "laneWindowClipped" not in daemon.stats


def test_a_clip_of_the_front_camera_alone_caps_both(monkeypatch):
  monkeypatch.setattr(budget, "trusted_range", lambda *a, **kw: 8.0)
  monkeypatch.setattr(budget, "RISE_M_PER_S", 100.0)
  wanted = mount.wanted_window
  monkeypatch.setattr(mount, "wanted_window", lambda lens, r_vc, r_design, role:
                      (*wanted(lens, r_vc, r_design, role)[:3], mount.DET_CLIPPED if role == frames.ROLE_FORWARD else 0))
  cal = facade.PodCalibrator("P0", **TRUE)
  scn = ps.Scenario(profile="town", duration_s=odd.DRIVE_S, seed=3, pods=(odd.spec("left", dev_deg=(0.0, 3.0, 14.0)),))
  last = ps.drive(scn, {"P0": cal}).steps[-1][1]["P0"]
  assert [(c.mountBand, c.trustedRangeM) for c in last.cameras] == [(MOUNT_REDUCED, 6.0)] * 2


def test_no_valid_pixel_counts_as_clipped():
  class Blind:
    def pixels(self, rays):
      return np.full((len(rays), 2), np.nan)

  nominal = frames.nominal_vehicle_from_camera(frames.LEFT, frames.ROLE_FORWARD)
  assert mount.wanted_window(Blind(), nominal, nominal, frames.ROLE_FORWARD) == (0, 0, 0, mount.LANE_CLIPPED | mount.DET_CLIPPED)


def test_the_yaw_cap_comes_back_only_half_a_degree_inside_once_settled():
  band = mount.BandState()
  band.update((0, 0, 10.3), frames.LEFT)
  assert band.wide_yaw
  band.update((0, 0, 9.8), frames.LEFT)
  assert not band.wide_yaw                                   # not settled: no memory
  band.update((0, 0, -10.3), frames.LEFT)
  band.settle()
  assert band.update((0, 0, -9.8), frames.LEFT)[0] == MOUNT_FULL and band.wide_yaw
  band.update((0, 0, 9.4), frames.LEFT)
  assert not band.wide_yaw
  band.update((0, 0, 9.8), frames.LEFT)
  assert not band.wide_yaw


def test_a_clipped_lane_window_still_lowers_a_full_band(monkeypatch):
  monkeypatch.setattr(budget, "trusted_range", lambda *a, **kw: 8.0)
  monkeypatch.setattr(budget, "RISE_M_PER_S", 100.0)
  wanted = mount.wanted_window
  monkeypatch.setattr(mount, "wanted_window", lambda *a: (*wanted(*a)[:3], mount.LANE_CLIPPED))
  cal = facade.PodCalibrator("P0", **TRUE)
  last = ps.drive(scenario(0.0), {"P0": cal}).steps[-1][1]["P0"]
  assert [(c.mountBand, c.trustedRangeM) for c in last.cameras] == [(MOUNT_REDUCED, 6.0)] * 2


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


# ---------------------------------------------------------------------------------------------------------------- the file standing in
NONE = ("none", b"", 0)


def stand_in_file(folder, stands_in=True, **more):
  doc = odd_document()
  if stands_in is not None:
    doc["podRecord"]["standsInForFactory"] = stands_in
  doc["podRecord"].update(more)
  put(folder, doc)


def world(folder, factory=NONE, n=4, **link):
  w = World(folder)
  w.d.factory_of = lambda lp: podcalibd.factory_from_link(lp, w.d.factory_held)
  return w.link(n, factory=factory, **link)


def published(w):
  return w.d.step_pods(w.t).pods[0]


def test_the_flag_is_off_unless_the_file_writes_it():
  assert stated().pod_record.stands_in_for_factory is False and record.Assumptions().stands_in_for_factory is False
  assert record.from_calibration(stated(standsInForFactory=True), odd.FLIP, SIZES)[0].stands_in_for_factory is True
  for bad in (1, 0, "true", None):
    assert stated(standsInForFactory=bad).pod_record_error == "standsInForFactory", bad


@pytest.mark.parametrize("flag", [None, False])
def test_without_the_flag_a_pod_without_a_record_has_none(tmp_path, flag):
  stand_in_file(tmp_path, flag)
  out = published(world(tmp_path))
  assert (out.factorySource, out.factoryCrc) == ("", 0) and pm.Reason.noFactoryRecord in out.reasons


def test_with_the_flag_the_file_is_the_factory_record(tmp_path):
  stand_in_file(tmp_path)
  w = world(tmp_path)
  out = published(w)
  assert (out.factorySource, out.factoryCrc) == ("commaFile", w.d.assumed["P0"].basis()) and out.factoryCrc != 0
  assert pm.Reason.noFactoryRecord not in out.reasons
  assert w.cal.factory_source == "design" and w.cal.fusion.design_lens            # it earns no more than the design lens does


@pytest.mark.parametrize("what", ["cameraSize", "refusedBlock"])
def test_a_refused_file_does_not_stand_in(tmp_path, what):
  stand_in_file(tmp_path, **({"calFieldDeg": 12.5} if what == "refusedBlock" else {}))
  other = [(0, "rear", 1920, 1080), (1, "forward", 1920, 1080)]
  out = published(world(tmp_path, **({"cameras": other} if what == "cameraSize" else {})))
  assert (out.factorySource, out.factoryCrc) == ("", 0) and pm.Reason.noFactoryRecord in out.reasons


def record_of_pod():
  rec = fu.record_for("P0")
  return ("open", rec, int.from_bytes(rec[284:288], "little"))


def test_a_record_of_the_pod_wins_also_when_it_arrives_later(tmp_path):
  stand_in_file(tmp_path)
  w = world(tmp_path, factory=record_of_pod())
  assert published(w).factorySource == "BOOTH-P1-R1" and w.cal.factory_crc == record_of_pod()[2]
  w = world(tmp_path)
  assert published(w).factorySource == "commaFile"
  w.link(2, factory=record_of_pod())
  assert published(w).factorySource == "BOOTH-P1-R1" and w.cal.factory_crc == record_of_pod()[2]


@pytest.mark.parametrize("claim", ["bad", "pending", "neverArrives"])
def test_a_record_the_pod_claims_is_never_replaced_by_the_file(tmp_path, claim):
  stand_in_file(tmp_path)
  factory = ("open", fu.flip(fu.record_for("P0"), 100), 7) if claim == "bad" else ("open", b"", 7)
  w = world(tmp_path, factory=factory, n=2 if claim == "pending" else 30)      # 30 link states: past the 12 s the bytes are waited for
  if claim == "pending":
    assert "P0" not in w.d.pods
  else:
    out = published(w)
    assert (out.factorySource, out.factoryCrc) == ("", 0) and pm.Reason.noFactoryRecord in out.reasons


# every state that is not `none`, with what such a message can carry; None = a podlinkd without the factory fields
NOT_NONE = [("unknown", b"", 0), ("unsupported", b"", 0), ("corrupt", b"", 0), ("rejected", b"", 0), ("wrongSerial", b"", 0),
            ("open", b"", 0), ("sealed", b"", 0), None]


@pytest.mark.parametrize("factory", NOT_NONE, ids=[f[0] if f else "noField" for f in NOT_NONE])
def test_only_the_state_none_lets_the_file_stand_in(tmp_path, factory):
  stand_in_file(tmp_path)
  w = world(tmp_path, factory=factory)
  out = published(w)
  assert (out.factorySource, out.factoryCrc) == ("", 0) and pm.Reason.noFactoryRecord in out.reasons
  assert w.cal.factory_crc == 0
  w.link(2, factory=NONE)                                                       # the same file does stand in once the pod says `none`
  assert published(w).factorySource == "commaFile"
  w.link(2, factory=factory)                                                    # and stops when the pod no longer says it
  assert (published(w).factorySource, published(w).factoryCrc) == ("", 0)


@pytest.mark.parametrize("state", ["unknown", "corrupt"])
def test_a_pod_with_a_record_is_not_switched_to_the_file(tmp_path, state):
  stand_in_file(tmp_path)
  w = world(tmp_path, factory=record_of_pod())
  assert published(w).factorySource == "BOOTH-P1-R1"
  for _ in range(4):
    w.link(1, factory=(state, b"", 0))
    out = published(w)
    assert (out.factorySource, out.factoryCrc) == ("", 0) and w.cal.factory_crc == 0 and pm.Reason.noFactoryRecord in out.reasons


def test_a_restart_keeps_what_was_learned_with_the_file_standing_in(tmp_path):
  stand_in_file(tmp_path)
  log, serials = u.record(scenario(0.0), cal_args=TRUE)
  params = u.FakeParams()

  def daemon():
    return u.new_daemon(params=params, factory="link", t0=0, read_prefs=lambda: listed(),
                        read_record=podcalibd.file_record_reader(str(tmp_path)))

  fields = {"P0": {"applied": 1, "cameras": FLIPPED, "factory": NONE}}
  first = daemon()
  steps, _ = u.replay_daemon(log, serials, daemon=first, link_fields=fields)
  first.shutdown(u.ns_of(steps[-1][0]))
  assert steps[-1][1]["P0"].status.name == "calibrated" and steps[-1][1]["P0"].factorySource == "commaFile"
  second = daemon()
  u.replay_daemon(log[:400], serials, daemon=second, link_fields=fields)
  assert second.pods["P0"].cal.tilt.ref is not None                             # the stored gravity reference was taken over
  assert not [k for k in second.stats if k.startswith("storeVoid")]


def test_nothing_in_the_repository_switches_the_stand_in_on():
  import pathlib
  root = pathlib.Path(__file__).resolve().parents[1]
  assert not [p for p in root.rglob("*.json") if "standsInForFactory" in p.read_text(errors="ignore")]


pytestmark = pytest.mark.montecarlo
