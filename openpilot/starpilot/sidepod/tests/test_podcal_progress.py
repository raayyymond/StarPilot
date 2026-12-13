"""podcal revision 4, step 6: progress, refinement, mountChanged (design 7.2, 7.3 and the coordinator's contract).

  P1  status `calibrated` <=> progress 100 at every step of every sim run (the review: 0 while calibrated)
  P2  remount mode shows FRESH counts, never the stored ones
  C1  `mountChanged` is set ONLY by a moved event (M1-M3), for the whole recalibrating time after it, and clears exactly when calibrated
      again; a user redo is `redoRequested`, never `mountChanged`
  C2  after a moved event progress counts the fresh evidence: low at first, 100 exactly when calibrated again
  C3  progress == 100 iff calibrated (including reduced range), in every state"""
import numpy as np
import pytest

from openpilot.starpilot.sidepod.podcal.facade import PodCalibrator
from openpilot.starpilot.sidepod.podcal.msg import MOUNT_REDUCED, Reason, Req, Status
from openpilot.starpilot.sidepod.tests import podcal_sim as ps


def run(inj, seed, dur, dev=(1.0, -2.0, 3.0), profile="town", side="left", hook=None):
  scn = ps.Scenario(profile=profile, duration_s=dur, seed=seed, inject=inj, pods=(ps.PodSpec("P0", side, dev_deg=dev),))
  cal = PodCalibrator("P0")
  return cal, ps.drive(scn, {"P0": cal}, step_hook=hook)


@pytest.fixture(scope="module")
def handled():
  """a pod that is handled at a stop (cable in) after it has calibrated: a moved event, then recalibrating, then calibrated again"""
  rem = ps.Removal(230.0, "cable_in", dev_deg=(0.0, 1.5, 3.0))
  return run(ps.Inject(removals=(rem,)), 21, 560)


def test_P1_calibrated_iff_progress_100_at_every_step(handled):
  cal, res = handled
  assert cal.moved_log, "the handling must have been seen"
  n_cal = 0
  for t, out in res.steps:
    p = out["P0"]
    assert (p.status == Status.calibrated) == (p.progress == 100), (t, p.status, p.progress, [r.name for r in p.reasons])
    n_cal += p.status == Status.calibrated
  assert n_cal > 100                                           # and it was calibrated for a good part of the run (the old library read 0 there)


def test_P1b_status_rows_and_refinement_rows_are_separate(handled):
  cal, res = handled
  p = res.steps[-1][1]["P0"]
  status_rows = {r.kind for r in p.requirements if r.group == 0}
  assert status_rows == {Req.sideDecision, Req.headingEvents, Req.rotation, Req.sideCheck, Req.commaReady, Req.laneBlock}   # [4.2] laneBlock is a status row (8.2)
  ref_rows = {r.kind for r in p.requirements if r.group == 1}
  assert {Req.lanePairs, Req.laneFront, Req.laneRear, Req.gravityRoll, Req.rotation} == ref_rows
  assert 0 <= p.refinement <= 100


def test_C1_mountChanged_only_from_a_moved_event_and_until_calibrated_again(handled):
  cal, res = handled
  t_moved = cal.moved_log[0][0]
  seen_after = False
  state = "before"
  for t, out in res.steps:
    p = out["P0"]
    has = Reason.mountChanged in p.reasons
    if t < t_moved - 0.3:
      assert not has, (t, "mountChanged before any moved event")
      continue
    if t > t_moved + 0.5 and state == "before":
      state = "recal"
    if state == "recal":
      if p.status == Status.calibrated:
        state = "after"
        assert not has, (t, "mountChanged must clear exactly when calibrated")
      else:
        assert has, (t, p.status, "mountChanged must stay for the whole recalibration")
        seen_after = True
    elif state == "after" and p.status == Status.calibrated:
      assert not has
  assert seen_after and state == "after", "it must have recalibrated and returned to calibrated"


def test_C1b_a_user_redo_is_redoRequested_never_mountChanged():
  def hook(t, outs):
    if 150.0 <= t < 150.25:
      cal.redo("g2")

  scn = ps.Scenario(profile="straight", duration_s=330, seed=22, pods=(ps.PodSpec("P0", "left", dev_deg=(1.0, -2.0, 3.0)),))
  cal = PodCalibrator("P0")
  res = ps.drive(scn, {"P0": cal}, step_hook=hook)
  assert cal.moved_log == []
  seen = False
  for t, out in res.steps:
    p = out["P0"]
    assert Reason.mountChanged not in p.reasons, t
    if 151.0 < t < 180.0:
      seen |= Reason.redoRequested in p.reasons
  assert seen
  assert res.steps[-1][1]["P0"].status == Status.calibrated and Reason.redoRequested not in res.steps[-1][1]["P0"].reasons
  # the redo resets cleanly: range 0, progress counts FRESH evidence (starts low, rises, reaches 100 exactly when calibrated again), no event
  after = [(t, out["P0"]) for t, out in res.steps if t > 150.5]
  first = after[0][1]
  assert first.status != Status.calibrated and first.progress < 60 and all(c.trustedRangeM == 0.0 for c in first.cameras)
  assert first.mountEvents == 0
  prog = [p.progress for t, p in after]
  assert all(b >= a for a, b in zip(prog, prog[1:], strict=False)), "progress fell again after the redo"
  assert all((p.progress == 100) == (p.status == Status.calibrated) for t, p in after)


def test_C1c_disagreement_and_sigma_inflation_never_set_mountChanged():
  cal = PodCalibrator("P0")
  for k in range(6):
    cal._block_result("disagree", "a1", float(k))
    cal._block_result("recentre", "b", float(k))
  cal.fusion.knock = 0.5
  out = cal.step(1.0)
  assert Reason.mountChanged not in out.reasons and not cal.mount_changed and cal.moved_log == []


def test_C2_progress_after_a_moved_event_counts_fresh_evidence(handled):
  cal, res = handled
  t_moved = cal.moved_log[0][0]
  after = [(t, out["P0"]) for t, out in res.steps if t > t_moved + 1.0]
  first = after[0][1]
  assert first.progress < 60, first.progress                   # starts low: the stored counts are not shown
  rot = [r for r in first.requirements if r.kind == Req.rotation and r.group == 0][0]
  assert rot.have < rot.need
  t_back = next(t for t, p in after if p.status == Status.calibrated)
  for t, p in after:
    if t < t_back:
      assert p.progress < 100, t                               # 100 exactly when calibrated again
  assert dict((t, p.progress) for t, p in after)[t_back] == 100
  assert max(p.progress for t, p in after if t < t_back) <= 99


def test_C3_progress_100_only_when_calibrated_in_every_state():
  # states: no data, calibrating, invalid with all rows met, disconnected, reduced range
  cal = PodCalibrator("P0")
  p = cal.step(0.0)
  assert p.progress < 100 and p.status != Status.calibrated
  cal.disconnect(1.0)
  p = cal.step(2.0)
  assert p.progress < 100 and p.status == Status.uncalibrated
  # a full set of rows with an invalid reason is 99, never 100
  scn = ps.Scenario(profile="town", duration_s=200, seed=23, inject=ps.Inject(shared_sign_error=True),
                    pods=(ps.PodSpec("P0", "left", dev_deg=(1.0, -2.0, 3.0)),))
  c2 = PodCalibrator("P0")
  res = ps.drive(scn, {"P0": c2})
  for t, out in res.steps:
    q = out["P0"]
    assert (q.progress == 100) == (q.status == Status.calibrated), (t, q.status, q.progress)
  assert any(out["P0"].status == Status.invalid for t, out in res.steps)


def test_C3b_reduced_range_is_calibrated_with_progress_100():
  rem_dev = (0.0, 12.0, 0.0)                                   # 12 deg of pitch: the reduced band
  scn = ps.Scenario(profile="town", duration_s=240, seed=24, pods=(ps.PodSpec("P0", "left", dev_deg=rem_dev),))
  cal = PodCalibrator("P0")
  res = ps.drive(scn, {"P0": cal})
  last = res.steps[-1][1]["P0"]
  assert last.status == Status.calibrated and last.progress == 100
  assert all(c.mountBand == MOUNT_REDUCED and 0.0 < c.trustedRangeM <= 6.0 for c in last.cameras), [(c.mountBand, c.trustedRangeM) for c in last.cameras]


def test_P2_remount_mode_shows_fresh_counts_not_the_stored_ones():
  rem = ps.Removal(230.0, "unplug", dur_s=20.0, dev_deg=(0.0, 0.0, 0.0))        # put back exactly: nothing moved
  cal, res = run(ps.Inject(removals=(rem,)), 25, 420)
  before = next(out["P0"] for t, out in reversed(res.steps) if t < 224.0)
  rot_before = [r for r in before.requirements if r.kind == Req.rotation and r.group == 0][0]
  head_before = [r for r in before.requirements if r.kind == Req.headingEvents][0]
  assert rot_before.have >= rot_before.need and head_before.have >= head_before.need
  link_up = 230.0 + 6.0 + 20.0 + 0.01
  now = next(out["P0"] for t, out in res.steps if t > link_up + 1.0)
  rot_now = [r for r in now.requirements if r.kind == Req.rotation and r.group == 0][0]
  head_now = [r for r in now.requirements if r.kind == Req.headingEvents][0]
  assert rot_now.have < rot_before.have and head_now.have == 0, (rot_now, head_now)
  assert now.progress < 100 and now.status != Status.calibrated
  assert Reason.mountChanged not in now.reasons                 # a link-up that counts is not by itself a moved event
  final = res.steps[-1][1]["P0"]
  assert final.status == Status.calibrated and final.progress == 100
