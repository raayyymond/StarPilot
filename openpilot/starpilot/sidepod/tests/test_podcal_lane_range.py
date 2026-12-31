"""`Pod.laneMount`: is the pod mounted inside its lane model's range.  Every angle here is made up."""
# ruff: noqa: C408
import copy
import dataclasses
import itertools
import math
from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.cereal import log, messaging
from openpilot.starpilot.sidepod import podcalibd
from openpilot.starpilot.sidepod.podcal import facade, frames, fusion, lane_range, mount, rot
from openpilot.starpilot.sidepod.podcal import msg as pm
from openpilot.starpilot.sidepod.tests import podcal_sim as ps
from openpilot.starpilot.sidepod.tests import podcalibd_util as u

D = math.pi / 180.0
IN, OUT, NOT = pm.LaneMount.inRange, pm.LaneMount.outside, pm.LaneMount.notJudged
PRODUCT = lane_range.PRODUCT_LANE_MODEL_ID
UP = {"left": 1.0, "right": -1.0}              # the sign of the roll that turns this pod's cameras up


# ======================================================================================== the table
def test_the_table_row_of_the_product_model():
  r = lane_range.row(PRODUCT)
  assert (r.down, r.up, r.pitch, r.yaw, lane_range.RELEASE_DEG) == (6.0, 20.0, 10.0, 10.0, 0.5)


def test_release_the_shipped_lane_model_has_its_own_row():
  """the model file is not in this repository: its id is pinned here (the first 4 bytes of its sha256, as the pod puts them in a message)"""
  shipped = int.from_bytes(bytes.fromhex("43963046"), "little")
  assert shipped == PRODUCT != 0 and lane_range.has_row(shipped)
  assert lane_range.model_id_of("43963046" + "5" * 56) == shipped and not lane_range.has_row(None) and not lane_range.has_row(shipped ^ 1)


@pytest.mark.parametrize("model", [None, 0, 1, PRODUCT ^ 1])
def test_a_model_without_a_row_takes_the_strictest_limits_of_every_row(model):
  assert lane_range.row(model) == lane_range.strictest() == lane_range.row(PRODUCT)          # one row today


def test_an_unknown_model_is_judged_by_the_tightest_limit_of_each_axis_of_all_rows(monkeypatch):
  """with a second, made-up row that is wider on some axes and tighter on others: no single row is the strictest"""
  monkeypatch.setitem(lane_range.TABLE, 12345, lane_range.Row(down=3.0, up=25.0, pitch=14.0, yaw=4.0))
  assert lane_range.row(777) == lane_range.Row(down=3.0, up=20.0, pitch=10.0, yaw=4.0)
  assert lane_range.row(12345).pitch == 14.0 and lane_range.row(PRODUCT).down == 6.0
  for angles, known, unknown in (((-4.0, 0.0, 0.0), IN, OUT), ((0.0, 12.0, 0.0), OUT, OUT), ((0.0, 0.0, 5.0), IN, OUT)):
    assert lane_range.LaneRange().judge(PRODUCT, "left", angles, (0.0,) * 3) == known, angles
    assert lane_range.LaneRange().judge(777, "left", angles, (0.0,) * 3) == unknown, angles


# ======================================================================================== the rule
def expected(side, angles, sigma):
  """the rule said a second time: reading plus stated error against the row, lean in the pod's own up / down"""
  roll, pitch, yaw = angles
  up = roll if side == "left" else -roll
  bad = up + sigma[0] > 20.0 or -up + sigma[0] > 6.0 or abs(pitch) + sigma[1] > 10.0 or abs(yaw) + sigma[2] > 10.0
  return OUT if bad else IN


def test_a_grid_of_lean_pitch_yaw_error_and_side():
  leans = (-12.0, -6.2, -5.8, -4.6, -4.4, 0.0, 15.0, 18.4, 18.6, 19.9, 20.1)
  turns = (-11.0, -10.1, -9.9, -8.6, -8.4, 0.0, 8.4, 8.6, 9.9, 10.1, 11.0)
  seen = set()
  for side, err in itertools.product(("left", "right"), (0.0, 1.5)):
    for lean, pitch, yaw in itertools.product(leans, turns, turns):
      angles, sigma = (UP[side] * lean, pitch, yaw), (err,) * 3
      want = expected(side, angles, sigma)
      seen.add(want)
      assert lane_range.LaneRange().judge(PRODUCT, side, angles, sigma) == want, (side, err, lean, pitch, yaw)
  assert seen == {IN, OUT}


@pytest.mark.parametrize("side", ["left", "right"])
def test_each_axis_has_its_own_stated_error(side):
  for axis, angles in enumerate(((UP[side] * -4.0, 0.0, 0.0), (0.0, 8.0, 0.0), (0.0, 0.0, -8.0))):
    for k in range(3):
      sigma = [0.0] * 3
      sigma[k] = 2.5
      assert lane_range.LaneRange().judge(PRODUCT, side, angles, sigma) == (OUT if k == axis else IN), (axis, k)


@pytest.mark.parametrize("make, lim", [(lambda v: (-v, 0.0, 0.0), 6.0), (lambda v: (v, 0.0, 0.0), 20.0), (lambda v: (0.0, v, 0.0), 10.0),
                                       (lambda v: (0.0, -v, 0.0), 10.0), (lambda v: (0.0, 0.0, v), 10.0)],
                         ids=["down", "up", "pitchPlus", "pitchMinus", "yaw"])
def test_hysteresis_in_and_out(make, lim):
  lr, zero = lane_range.LaneRange(), (0.0, 0.0, 0.0)
  got = [lr.judge(PRODUCT, "left", make(lim + d), zero) for d in (-0.2, 0.1, -0.2, -0.45, 0.0, -0.6, -0.2, 0.0)]
  assert got == [IN, OUT, OUT, OUT, OUT, IN, IN, IN]
  lr.judge(PRODUCT, "left", make(lim + 1.0), zero)
  lr.reset()
  assert lr.judge(PRODUCT, "left", make(lim - 0.2), zero) == IN


def test_the_hysteresis_of_one_axis_does_not_hold_another():
  lr, zero = lane_range.LaneRange(), (0.0, 0.0, 0.0)
  assert lr.judge(PRODUCT, "left", (0.0, 10.5, 0.0), zero) == OUT
  assert lr.judge(PRODUCT, "left", (0.0, 0.0, 9.8), zero) == IN       # pitch is released, yaw inside its release band was never out


@pytest.mark.parametrize("bad", [float("nan"), float("inf")])
def test_numbers_that_are_not_finite_read_outside(bad):
  for k in range(3):
    angles = [0.0] * 3
    angles[k] = bad
    assert lane_range.LaneRange().judge(PRODUCT, "left", angles, (0.0,) * 3) == OUT
    assert lane_range.LaneRange().judge(PRODUCT, "left", (0.0,) * 3, angles) == OUT


# ======================================================================================== the calibrator
def drive(side, dev_deg, duration_s=130.0):
  scn = ps.Scenario(profile="straight", duration_s=duration_s, seed=1, pods=(ps.PodSpec("P0", side, dev_deg=dev_deg),))
  cal = facade.PodCalibrator("P0")
  res = ps.drive(scn, {"P0": cal})
  return [out["P0"] for _, out in res.steps], cal, res.steps[-1][0]


@pytest.fixture(scope="module")
def rough():
  """a made-up rough mounting: leaning up about 15 deg, small pitch and yaw"""
  return {side: drive(side, (UP[side] * 15.0, 2.0, 3.0)) for side in ("left", "right")}      # the simulator's angles are about the car's axes


@pytest.mark.parametrize("side", ["left", "right"])
def test_a_rough_mounting_that_leans_up_stays_in_range_and_is_judged_only_when_calibrated(rough, side):
  steps, cal, _ = rough[side]
  assert cal.status == pm.Status.calibrated
  for p in steps:
    assert p.laneMount == (IN if p.status == pm.Status.calibrated else NOT)
  assert any(p.status != pm.Status.calibrated for p in steps)
  est = cal._estimate()
  lean = UP[side] * mount.attitude_error_deg(est.r_vb_motion, frames.vehicle_from_body_nominal(side))[0]
  assert 13.0 < lean < 17.0                                     # "up" is positive for both pods


@pytest.mark.parametrize("side", ["left", "right"])
def test_a_lean_down_past_the_limit_is_outside(side):
  steps, cal, _ = drive(side, (UP[side] * -9.0, 2.0, 3.0))
  assert cal.status == pm.Status.calibrated
  assert {p.laneMount for p in steps if p.status == pm.Status.calibrated} == {OUT}


def with_motion(monkeypatch, cal, side):
  """-> set(angles, sigma): from now on the calibrator's estimate is the real one with these motion-only angles (deg)"""
  real = cal._estimate()
  now = {"est": real}
  monkeypatch.setattr(cal, "_estimate", lambda: now["est"])

  def set_(angles, sigma=(0.5, 0.5, 0.5)):
    r = rot.from_euler(*(a * D for a in angles)) @ frames.vehicle_from_body_nominal(side)
    now["est"] = dataclasses.replace(real, r_vb_motion=r, sigma_motion=np.array(sigma) * D)
  return set_


@pytest.mark.parametrize("side", ["left", "right"])
def test_the_calibrator_judges_the_motion_angles_with_their_error_and_mirrors_only_the_lean(monkeypatch, rough, side):
  cal = copy.deepcopy(rough[side][1])
  set_, t = with_motion(monkeypatch, cal, side), rough[side][2]
  cases = (((UP[side] * -6.0, 0, 0), 0.5, OUT), ((UP[side] * 6.0, 0, 0), 0.5, IN), ((0, 9.0, 0), 1.5, OUT), ((0, -8.0, 0), 1.0, IN),
           ((0, 0, -9.6), 0.5, OUT), ((0, 0, 8.0), 0.5, IN))
  for k, (angles, sigma, want) in enumerate(cases):
    set_(angles, (sigma,) * 3)
    p = cal.step(t + 0.25 * (k + 1))
    assert p.status == pm.Status.calibrated and p.laneMount == want, (angles, sigma)


@pytest.mark.parametrize("side", ["left", "right"])
def test_the_logged_difference_is_the_attitude_with_the_lanes_minus_without(monkeypatch, rough, side):
  cal = copy.deepcopy(rough[side][1])
  real, t = cal._estimate(), rough[side][2]
  turned = lambda *a: rot.from_euler(*(x * D for x in a)) @ frames.vehicle_from_body_nominal(side)
  est = dataclasses.replace(real, r_vb=turned(1.0, -2.0, 7.0), r_vb_motion=turned(3.0, 1.0, -4.0), b_pitch=True)
  monkeypatch.setattr(cal, "_estimate", lambda: est)
  cal.step(t + 0.25)
  assert cal.lane_step_delta == pytest.approx((-2.0, -3.0, 11.0))


def test_a_calibrated_pod_without_motion_angles_reads_outside(monkeypatch, rough):
  cal = copy.deepcopy(rough["left"][1])
  real, t = cal._estimate(), rough["left"][2]
  for k, missing in enumerate(({"r_vb_motion": None}, {"sigma_motion": None})):
    est = dataclasses.replace(real, **missing)
    monkeypatch.setattr(cal, "_estimate", lambda est=est: est)
    p = cal.step(t + 0.25 * (k + 1))
    assert p.status == pm.Status.calibrated and p.laneMount == OUT, missing


@pytest.mark.parametrize("anew", [lambda cal, t: cal._moved(t, "M2tilt"), lambda cal, t: cal.redo("made-up")], ids=["moved", "redo"])
def test_the_model_id_is_the_pods_and_is_kept_when_it_is_learned_anew(rough, anew):
  cal = copy.deepcopy(rough["left"][1])
  cal.set_lane_model(12345)
  anew(cal, rough["left"][2] + 0.25)
  assert cal.lane_model_id == 12345


def test_no_memory_before_calibrated(monkeypatch):
  cal = facade.PodCalibrator("P0")
  cal.decider.side = "left"
  est = fusion.Estimate()
  est.r_vb = est.r_wb = frames.vehicle_from_body_nominal("left")
  est.r_vb_motion, est.sigma_motion = rot.rot_x(-30.0 * D), np.zeros(3)
  est.source = "a1"
  est.sigma = est.sigma_rss = est.sigma_settled = est.sigma_settled_rss = np.full(3, D)
  est.bias = est.bias_settled = np.zeros(3)
  monkeypatch.setattr(cal, "_estimate", lambda: est)
  p = cal.step(10.0)
  assert p.status != pm.Status.calibrated and p.laneMount == NOT and not any(cal.lane_range.out.values())


@pytest.mark.parametrize("anew", [lambda cal, t: cal._moved(t, "M2tilt"), lambda cal, t: cal.redo("made-up")], ids=["moved", "redo"])
def test_a_pod_learned_anew_forgets_the_hysteresis(monkeypatch, rough, anew):
  cal = copy.deepcopy(rough["left"][1])
  set_, t = with_motion(monkeypatch, cal, "left"), rough["left"][2]
  set_((0, 11.0, 0))
  assert cal.step(t + 0.25).laneMount == OUT
  set_((0, 9.3, 0))                                             # inside, but not by the release
  assert cal.step(t + 0.5).laneMount == OUT
  anew(cal, t + 0.75)
  assert not any(cal.lane_range.out.values())


def test_wrong_lane_pairs_of_11_deg_do_not_move_the_decision(rough):
  cal = copy.deepcopy(rough["left"][1])
  t = rough["left"][2]
  assert cal.fusion.bp.count >= fusion.NEED["b"]
  before = cal._estimate()
  turn = rot.rot_z(11.0 * D)
  cal.fusion.bp.items = [(turn @ d, chi) for d, chi in cal.fusion.bp.items]
  cal.est_dirty = True
  after = cal._estimate()
  assert rot.angle(before.r_vb.T @ after.r_vb) > 9.0 * D and not after.vision_disagrees      # the lanes do move the attitude ...
  assert np.allclose(before.r_vb_motion, after.r_vb_motion) and np.allclose(before.sigma_motion, after.sigma_motion)
  p = cal.step(t + 0.25)
  assert p.status == pm.Status.calibrated and p.laneMount == IN                              # ... and not the answer
  assert abs(cal.lane_step_delta[2]) > 9.0                                                   # the difference that is logged


def test_without_lane_blocks_the_motion_angles_are_the_published_ones(rough):
  cal = copy.deepcopy(rough["left"][1])
  cal.fusion.bp.clear()
  est = cal.fusion.estimate(cal.r_vw, None, cal.gravity_roll.vector())
  assert np.array_equal(est.r_vb, est.r_vb_motion) and np.array_equal(est.bare_sigma, est.sigma_motion)
  cal.fusion.watch_phi = 3.0 * D                                  # a knock watch lowers the range, it does not move this answer
  watched = cal.fusion.estimate(cal.r_vw, None, cal.gravity_roll.vector())
  assert np.array_equal(watched.sigma_motion, est.sigma_motion) and not np.array_equal(watched.sigma, est.sigma)


# ======================================================================================== the daemon
def daemon_with_pod(lines=None):
  d = u.new_daemon()
  if lines is not None:
    d.log = lines.append
  d.ingest(d.on_link_state, u.link_msg([dict(serial="P0")], real=True), u.T0)
  return d, d.pods["P0"]


def note(d, p, out, model, delta, now_ns):
  p.cal = NS(lane_model_id=model, lane_step_delta=delta)
  d._note_lane_mount(p, NS(laneMount=out), now_ns)


def test_an_unknown_model_id_is_counted_and_logged_once():
  for model, known in ((PRODUCT, True), (0, False), (7, False), (None, False)):
    lines = []
    d, p = daemon_with_pod(lines)
    for k in range(5):
      note(d, p, IN, model, None, u.T0 + k)
    assert d.stats.get("laneModelUnknown", 0) == (0 if known else 1), model
    assert len([x for x in lines if "no mounting range" in x]) == (0 if known else 1)


def test_unknown_ids_in_turn_are_counted_once_each_and_the_memory_is_bounded():
  lines = []
  d, p = daemon_with_pod(lines)
  for k in range(20):
    note(d, p, IN, (7, 9, None)[k % 3], None, u.T0 + k)
  assert d.stats["laneModelUnknown"] == 3 and len(lines) == 3
  for k in range(100):
    note(d, p, IN, 1000 + k, None, u.T0 + k)
  assert d.stats["laneModelUnknown"] == podcalibd.LANE_MODELS_REMEMBERED == len(lines) == len(p.lane_models_counted)
  note(d, p, IN, 7, None, u.T0)                                        # the first ones are still remembered
  assert len(lines) == podcalibd.LANE_MODELS_REMEMBERED


def test_nothing_is_counted_before_a_lane_message_and_before_calibrated():
  d, p = daemon_with_pod([])
  note(d, p, NOT, None, None, u.T0)
  assert not d.stats.get("laneModelUnknown") and not d.stats.get("laneMountOutside")


def test_outside_is_counted_each_time_it_starts_and_the_lane_step_is_logged_at_a_low_rate():
  lines = []
  d, p = daemon_with_pod(lines)
  s = 10 ** 9
  for k, out in enumerate((IN, OUT, OUT, NOT, OUT, IN, OUT)):
    note(d, p, out, PRODUCT, (0.25, -1.5, 11.0), u.T0 + k * s)
  assert d.stats["laneMountOutside"] == 2
  assert lines == ["podcalibd: lane step minus motion, slot 0: roll 0.25 pitch -1.50 yaw 11.00 deg"]
  note(d, p, IN, PRODUCT, (0.0, 0.0, 0.0), u.T0 + 61 * s)
  assert len(lines) == 2
  quiet, q = daemon_with_pod()                        # a daemon without a log
  note(quiet, q, OUT, 0, (0.0, 0.0, 0.0), u.T0)
  assert quiet.stats["laneModelUnknown"] == 1


@pytest.mark.parametrize("real", [False, True])
def test_the_lane_messages_give_the_calibrator_their_model_id(real):
  d, p = daemon_with_pod()
  assert p.cal.lane_model_id is None
  for model, converted in ((12345, True), (PRODUCT, False)):         # which model runs does not depend on the picture's times
    d.on_lanes(u.lanes_msg(0, 0, u.T0, [], real=real, model=model, converted=converted), u.T0)
    assert p.cal.lane_model_id == model
  p.cal.redo("made-up")
  assert p.cal.lane_model_id == PRODUCT


def test_the_daemons_step_counts_an_unknown_model_of_a_drive():
  """the whole path: lane messages with no model id, the pod's step, the statistics"""
  log_, serials = u.record(ps.Scenario(profile="straight", duration_s=130.0, seed=1, pods=(ps.PodSpec("P0", "left", dev_deg=(-9.0, 2.0, 3.0)),)))
  d = u.new_daemon(t0=0)
  lines = []
  d.log = lines.append
  real_lanes = d.on_lanes

  def no_id(msg, now_ns=None):
    msg.podLanes.modelId = 0
    return real_lanes(msg, now_ns)
  d.on_lanes = no_id
  steps, d = u.replay_daemon(log_, serials, daemon=d)
  assert [o["P0"].laneMount for _, o in steps][-1] == OUT
  assert d.stats["laneModelUnknown"] == 1 and d.stats["laneMountOutside"] >= 1 and "laneMountError" not in d.stats
  assert any("no mounting range" in x for x in lines) and any("lane step minus motion" in x for x in lines)


# ======================================================================================== the message
def one_pod(status, lane_mount):
  return dataclasses.replace(podcalibd.safe_pod("P0", 0, True), status=status, progress=100 if status == pm.Status.calibrated else 0, laneMount=lane_mount)


def test_the_validator_wants_an_answer_exactly_when_calibrated():
  for status, value in itertools.product(pm.Status, pm.LaneMount):
    want = "" if (value != NOT) == (status == pm.Status.calibrated) else "laneMount"
    assert podcalibd.validate_pod(one_pod(status, value)) == want, (status, value)
  assert podcalibd.validate_pod(one_pod(pm.Status.invalid, 0)) == "laneMount"


def read_back(m):
  with log.Event.from_bytes(m.to_bytes()) as ev:
    return podcalibd.read_message(ev.podCalibration)


def test_the_message_round_trip_and_an_older_message():
  for value in pm.LaneMount:
    m = messaging.new_message("podCalibration")
    podcalibd.fill_message(m.podCalibration, pm.PodCalibration(pods=[one_pod(pm.Status.calibrated, value)]))
    assert read_back(m).pods[0].laneMount == value
  m = messaging.new_message("podCalibration")                        # written without the field, calibrated: read, not refused
  o = m.podCalibration.init("pods", 1)[0]
  o.status, o.side = "calibrated", "left"
  p = read_back(m).pods[0]
  assert p.status == pm.Status.calibrated and p.laneMount == NOT


def test_a_value_of_a_newer_writer_reads_outside():
  assert podcalibd._read_lane_mount(NS(laneMount=NS(raw=7))) == OUT
