"""podcal package R4f (design revision 4.5): the published rotation is slewed, 0.2 deg per message while `calibrated` with no mount event (F1)."""
import copy
import functools
import math

import numpy as np
import pytest

from openpilot.starpilot.sidepod.podcal import budget, rot
from openpilot.starpilot.sidepod.podcal.facade import PodCalibrator
from openpilot.starpilot.sidepod.podcal.msg import Status
from openpilot.starpilot.sidepod.tests import podcal_sim as ps

D = math.pi / 180
SLEW = 0.2


_BG_STATE = []


def build_bg_state():
  """the calibrated B-and-G state (3 lane pairs, range 8.0 m, jig record, the CI drive's fixed priors): one 700 s drive, run ONCE per process and shared
  by test_podcal_r4d.py, test_podcal_r4f.py and test_podcal_r4g.py (each of them built the identical drive, 60 s of CPU each).  Sharing is safe because
  no test touches the returned calibrator: every one of them deep-copies it first (`copy.deepcopy(cal0)` / r4d's `_bg_copy`)."""
  if not _BG_STATE:
    inj = ps.Inject(comma_roll_deg=1.0, pos_x_err=0.0, pos_y_err=0.0, pos_height_err=0.0)
    scn = ps.Scenario(profile="straight", duration_s=700, seed=3, inject=inj, pods=(ps.PodSpec("P0", "left", dev_deg=(1.0, -2.0, 3.0)),))
    cal = PodCalibrator("P0", factory_source="jig", factory_crc=1)
    res = ps.drive(scn, {"P0": cal})
    t, out = res.steps[-1]
    assert out["P0"].status == Status.calibrated and out["P0"].cameras[0].trustedRangeM == 8.0 and cal.fusion.bp.count >= 3
    _BG_STATE.append((cal, t))
  return _BG_STATE[0]


@pytest.fixture(scope="module")
def bg_state():
  """the calibrated B-and-G state of test_podcal_r4d.py (read only: deep-copy it)"""
  return build_bg_state()


def _cam_rot(p):
  return np.array(p.cameras[0].vehicleFromCamera).reshape(3, 3)


def _turn(cal, deg_yaw):
  """the estimate turns by `deg_yaw` about the vehicle z axis, as if the rings had moved: no source, no event"""
  orig = cal._estimate

  def est():
    e = copy.copy(orig())
    rz = rot.from_euler(0.0, 0.0, deg_yaw * D)
    e.r_vb = rz @ e.r_vb
    return e
  cal._estimate = est


def test_TP1_a_1_5_deg_yaw_step_of_the_estimate_is_published_0_2_deg_per_message(bg_state):
  cal0, t = bg_state
  cal = copy.deepcopy(cal0)
  p0 = cal.step(t + 0.25)
  assert p0.status == Status.calibrated
  est0 = cal._estimate()
  _turn(cal, 1.5)
  est1 = cal._estimate()
  steps, prev, pubs = [], _cam_rot(p0), []
  for i in range(1, 11):
    cal.last_pod_imu_t = t + 0.25 + 0.25 * i                                            # the IMU is alive: only the clock is stepped here
    p = cal.step(t + 0.25 + 0.25 * i)
    assert p.status == Status.calibrated
    r = _cam_rot(p)
    steps.append(math.degrees(rot.angle(prev.T @ r)))
    pubs.append(p)
    prev = r
  assert steps[:7] == pytest.approx([SLEW] * 7, abs=1e-3), steps                      # red: 1.5 deg in one message
  assert steps[7] == pytest.approx(0.1, abs=1e-3) and steps[8] == pytest.approx(0.0, abs=1e-3)
  assert np.allclose(np.array(pubs[-1].rpy), rot.to_euler(est1.r_vb), atol=1e-6)                                  # arrived: equals the estimate
  # the first message: the residual 1.3 deg of yaw is root-summed into the published sigma and into the sigmas of the range
  p = pubs[0]
  sig_yaw = math.hypot(est1.sigma[2], 1.3 * D)
  assert p.rpyStd[2] == pytest.approx(sig_yaw, rel=2e-3)
  sig = dict(roll=est1.sigma_rss[0], pitch=est1.sigma_rss[1], yaw=math.hypot(est1.sigma_rss[2], 1.3 * D), height=p.positionStd[2], x=p.positionStd[0], y=p.positionStd[1])
  bias = dict(roll=float(est1.bias[0]), pitch=float(est1.bias[1]), yaw=float(est1.bias[2]))
  assert p.cameras[0].trustedRangeM <= budget.trusted_range(sig, bias) + 1e-9
  assert pubs[-1].rpyStd[2] == pytest.approx(est1.sigma[2], rel=1e-6) and pubs[-1].cameras[0].trustedRangeM >= p.cameras[0].trustedRangeM


@functools.lru_cache(maxsize=None)
def _clean_000():
  scn = ps.Scenario(profile="town", duration_s=150, seed=0, pods=(ps.PodSpec("P0", "left", dev_deg=(1.0, -2.0, 3.0)),))
  cal = PodCalibrator("P0")
  ests = []
  res = ps.drive(scn, {"P0": cal}, step_hook=lambda t, out: ests.append((t, cal._estimate().r_vb)))
  return res, ests


def _largest_change(steps):
  worst, prev = 0.0, None
  for t, out in steps:
    p = out["P0"]
    cur = (p.status, p.mountEvents, _cam_rot(p), p.position)
    if prev is not None and prev[0] == Status.calibrated and cur[0] == Status.calibrated and prev[1] == cur[1]:
      worst = max(worst, math.degrees(rot.angle(prev[2].T @ cur[2])))
      assert prev[3] == cur[3]                                                          # the position never changes in the output stage
    prev = cur
  return worst


def test_TP4_clean_drive_150_s_changes_the_published_rotation_by_at_most_0_2_deg_per_message():
  res, _ = _clean_000()
  assert any(out["P0"].status == Status.calibrated for _, out in res.steps)
  assert _largest_change(res.steps) <= SLEW + 0.01, _largest_change(res.steps)         # red: 1.44 deg at 79 s


def test_TP2_the_first_calibrated_message_after_any_other_status_is_the_estimate_itself():
  res, ests = _clean_000()
  prev_status, n = None, 0
  for (t, out), (te, r_est) in zip(res.steps, ests):
    p = out["P0"]
    if p.status == Status.calibrated and prev_status != Status.calibrated:
      n += 1
      assert np.allclose(np.array(p.rpy), rot.to_euler(r_est), atol=1e-6), (t, p.rpy, rot.to_euler(r_est))        # no residual: the estimate itself
    prev_status = p.status
  assert n >= 1


@functools.lru_cache(maxsize=None)
def _knock_run():
  inj = ps.Inject(knocks=((KNOCK_T, (0.0, 2.0, 0.0)),))
  scn = ps.Scenario(profile="straight", duration_s=480, seed=1, inject=inj, pods=(ps.PodSpec("P0", "right", dev_deg=(2.0, -3.0, -4.0)),))
  cal = PodCalibrator("P0")
  est = []
  res = ps.drive(scn, {"P0": cal}, step_hook=lambda t, out: est.append((t, cal._estimate().r_vb)))
  return res, est


KNOCK_T = ps.steady_moments(ps.Scenario(profile="straight", duration_s=480, seed=1), start=240.0)[0]


def test_TP3_a_2_deg_knock_is_published_at_0_2_deg_per_message_and_equals_the_estimate_within_2_75_s_of_its_application():
  res, est = _knock_run()
  assert _largest_change(res.steps) <= SLEW + 0.01, _largest_change(res.steps)         # red: 2.0 deg in one message
  rows = ps.trace(res, "P0", stride=1)
  t_app = next(t for (t, r), (t0, r0) in zip(est[1:], est) if t > KNOCK_T and math.degrees(rot.angle(r0.T @ r)) > 0.5)
  # the published rotation (camera 0) against the estimate: equal 2.75 s after the application
  for (t, out), (te, r_est) in zip(res.steps, est):
    if t >= t_app + 2.75 and out["P0"].status == Status.calibrated:
      assert math.degrees(rot.angle(rot.from_euler(*out["P0"].rpy).T @ r_est)) < 0.01, (t, t_app)
      break
  for t, p, e, _ in rows:
    if t >= KNOCK_T + 0.75 and p.status == Status.calibrated and t < KNOCK_T + 30:
      sig = np.degrees(p.rpyStd)
      assert all(abs(e[i]) <= 3.0 * sig[i] for i in range(3)), (t, e, sig)
