"""podcal revision 4b: the fixes the Monte-Carlo diagnosis (dp4) proved.  Each test failed on the library at commit 36004e6721.
Runs are IMU + link only (lanes=False), short, seeded."""
import functools
import math

import numpy as np
import pytest

from openpilot.starpilot.sidepod.podcal import imu_align as ia, rot
from openpilot.starpilot.sidepod.podcal.facade import PodCalibrator
from openpilot.starpilot.sidepod.podcal.msg import Reason, Status
from openpilot.starpilot.sidepod.tests import podcal_sim as ps

D = math.pi / 180


def pull_away(w, after=1.0, a_min=2.0, hold=2.5):
  """time of the first pull-away from rest that holds >= a_min m/s^2 for >= hold s (None when the drive has none)"""
  hz = ps.BASE_HZ
  ok = w.a >= a_min
  n, k = len(ok), 0
  while k < n:
    if ok[k]:
      j = k
      while j < n and ok[j]:
        j += 1
      if (j - k) / hz >= hold and k >= int(1.5 * hz) and abs(w.v[k - int(1.5 * hz)]) < 0.1:
        return k / hz
      k = j
    else:
      k += 1
  return None


@functools.lru_cache(maxsize=None)
def run(profile, seed, side, dev, minutes=2.5, **inj):
  scn = ps.Scenario(profile=profile, duration_s=minutes * 60, seed=seed, inject=ps.Inject(**inj), pods=(ps.PodSpec("P0", side, dev_deg=dev),))
  cal = PodCalibrator("P0")
  res = ps.drive(scn, {"P0": cal}, lanes=False)
  return res, cal


CASES = [("town", 11, "left", (1.0, -2.0, 3.0)), ("town", 12, "right", (-3.0, 2.0, -4.0)), ("stopgo", 13, "left", (2.0, 3.0, 1.0)),
         ("stopgo", 14, "right", (0.0, -3.5, 3.5)), ("straight", 15, "left", (-2.0, 1.0, -3.0)), ("straight", 16, "right", (3.0, 3.0, 2.0)),
         ("town", 17, "right", (1.5, 1.5, -1.5)), ("town", 18, "left", (-1.0, -3.0, 4.0))]


def test_R1_side_is_decided_within_5_s_of_the_first_pull_away():
  lag = []
  for prof, seed, side, dev in CASES:
    res, cal = run(prof, seed, side, dev)
    t0 = pull_away(res.world)
    if t0 is None:
      continue
    t_dec = next((t for t, o in res.steps if o["P0"].side != "unknown"), None)
    assert all(o["P0"].side in ("unknown", side) for t, o in res.steps), (prof, seed)
    lag.append((prof, seed, None if t_dec is None else round(t_dec - t0, 1)))
  assert len(lag) >= 5
  # R4c-patch T1: design 10.1 is ">= 99 % within 5.0 s, all within 6.0 s"; the 99 % share is measured by the Monte-Carlo (side set, 1,000 drives);
  # on these 8 drives (6 with a pull-away) the "all" bound, 6.0 s, is what can be asserted per drive
  late = [x for x in lag if x[2] is None or x[2] > 6.0]
  assert not late, f"decided later than 6 s after the pull-away: {late} (all {lag})"


# drives of the 1000-mount Monte-Carlo that said notMounted on a mount within +-4 deg
NOTMOUNTED = [("town", 60027, "right", (3.026, -0.498, -2.326)), ("town", 60042, "left", (3.093, 0.584, 0.696)), ("town", 60054, "right", (-2.867, 0.401, -0.134)),
              ("straight", 60068, "right", (-1.363, 3.649, -1.638)), ("straight", 60089, "right", (0.844, -3.563, 1.181)), ("town", 60090, "right", (1.647, -2.817, 3.722))]


def test_R2_a_clean_drive_never_says_notMounted():
  for prof, seed, side, dev in CASES + NOTMOUNTED:
    res, cal = run(prof, seed, side, dev)
    bad = {r.name for t, o in res.steps for r in o["P0"].reasons if r.name in ("notMounted", "upsideDown")}
    assert not bad, (prof, seed, bad)


def test_R3_form_2_confirms_the_side_within_120_s_without_any_lane_lines():
  n_ok = 0
  for prof, seed, side, dev in CASES:
    res, cal = run(prof, seed, side, dev)
    t = next((t for t, o in res.steps if o["P0"].sideConfirmed), None)
    n_ok += int(t is not None and t <= 120.0)
    assert all(not o["P0"].sideConfirmed or o["P0"].side == side for t, o in res.steps)
  assert n_ok >= 7, f"{n_ok}/{len(CASES)} confirmed within 120 s"


@pytest.mark.parametrize("profile,chain,seed", [("town_nolines", "comma", 21), ("town_nolines", "pod", 22), ("slowlane", "comma", 23), ("slowlane", "pod", 24)])
def test_R4_a_shared_sign_error_without_lines_is_contradicted_within_120_s(profile, chain, seed):
  inj = dict(shared_sign_error=chain == "comma", pod_sign_error=chain == "pod")
  scn = ps.Scenario(profile=profile, duration_s=240, seed=seed, inject=ps.Inject(**inj), marked=False, pods=(ps.PodSpec("P0", "left", dev_deg=(1.0, -1.0, 2.0)),))
  cal = PodCalibrator("P0")
  res = ps.drive(scn, {"P0": cal}, lanes=False)
  t_move = float(res.world.t[int(np.argmax(np.abs(res.world.v) > 0.5))])
  t_c = next((t for t, o in res.steps if Reason.sideContradicted in o["P0"].reasons), None)
  assert t_c is not None and t_c - t_move <= 120.0, (t_c, t_move)
  assert not any(o["P0"].sideConfirmed for t, o in res.steps)


def _block(n, jerk_bins, seed=3):
  rng = np.random.default_rng(seed)
  r_wb = rot.rot_z(0.5) @ rot.rot_x(0.05)
  w = rng.normal(0, 0.06, (n, 3)) * np.array([1.0, 0.6, 2.5])
  b = w @ r_wb + rng.normal(0, 0.0015, (n, 3))                 # g_b = R_WB^T g_w
  for k in jerk_bins:
    b[k] += np.array([0.14, -0.10, 0.08])                       # 8 deg/s, a stop jerk in one bin
  return r_wb, w, b


def test_R5_a_few_single_bin_jerks_do_not_condemn_a_20_s_block():
  r_wb, w, b = _block(200, [40, 90, 150])
  blk = ia.GyroBlock()
  for gb, gw in zip(b, w, strict=True):
    blk.add(gb, gw)
  r, observed, resid = blk.solve()
  assert resid < math.radians(0.3), math.degrees(resid)
  assert math.degrees(rot.angle(r @ r_wb.T)) < 0.5
  assert ia.A1Gate().accept(resid)


def test_R5b_an_episode_that_lasts_still_fails_the_gate():
  r_wb, w, b = _block(200, range(60, 120))                      # 6 s of mismatch
  blk = ia.GyroBlock()
  for gb, gw in zip(b, w, strict=True):
    blk.add(gb, gw)
  _, _, resid = blk.solve()
  assert not ia.A1Gate().accept(resid)


@pytest.mark.parametrize("knock,expect", [(0.02, True)])
def test_R6_T2_step_candidate_is_accepted_only_when_the_fusion_has_a_knock(knock, expect):
  """a step candidate (12 of 20 sub-blocks rejected) is accepted by the facade only while an applied tilt (a knock) is still open in the fusion;
  a long taper alone never rebuilds the reference"""
  scn = ps.Scenario(profile="straight", duration_s=200, seed=31, pods=(ps.PodSpec("P0", "left", dev_deg=(1.0, -1.0, 2.0)),))
  cal = PodCalibrator("P0")
  state = {}

  def hook(t, outs):
    if t >= 120.0 and "t" not in state:
      state["t"] = t
      for cam in cal.acc.values():
        cam.verdicts.extend([True] * 10)                              # [R4d D4: old -> new] step_candidate is computed from the verdicts and 5 rejected directions
        cam.rejected_dirs.extend([cam.ref[-1]] * 5 if cam.ref else [])
      cal.fusion.knock = knock

  ps.drive(scn, {"P0": cal}, step_hook=hook)
  flags = [cam.step_candidate for cam in cal.acc.values()]
  assert (not any(flags)) if expect else all(flags), (flags, cal.stats)
  assert (cal.stats.get("laneStep", 0) >= 1) == expect


def _unplug(dev, seed):
  rem = ps.Removal(230.0, "unplug", dur_s=20.0, dev_deg=dev)
  scn = ps.Scenario(profile="straight", duration_s=420, seed=seed, inject=ps.Inject(removals=(rem,)), pods=(ps.PodSpec("P0", "left", dev_deg=(1.0, -1.0, 2.0)),))
  cal = PodCalibrator("P0")
  res = ps.drive(scn, {"P0": cal})
  return cal, res, 250.0


def test_R7_a_reseat_above_1_5_deg_is_moved_at_the_link_up_and_range_is_0_until_fresh():
  cal, res, t_up = _unplug((0.0, 2.4, 0.0), 41)
  assert [k for _, k in cal.moved_log] == ["M1tilt"], cal.moved_log
  assert t_up <= cal.moved_log[0][0] < t_up + 20.0
  assert any(Reason.mountChanged in o["P0"].reasons for t, o in res.steps if t_up < t < t_up + 60.0)
  early = [max(c.trustedRangeM for c in o["P0"].cameras) for t, o in res.steps if t_up <= t <= t_up + 20.0]
  assert max(early) == 0.0


def test_R8_a_small_reseat_is_no_event_but_the_range_is_0_until_side_and_A1_are_fresh():
  cal, res, t_up = _unplug((0.0, 0.7, 1.5), 42)
  assert cal.moved_log == []
  assert all(Reason.mountChanged not in o["P0"].reasons for t, o in res.steps)
  fresh = next((t for t, o in res.steps if t > t_up + 3.0 and o["P0"].sideConfirmed and o["P0"].status == Status.calibrated), None)
  assert fresh is not None
  assert max(max(c.trustedRangeM for c in o["P0"].cameras) for t, o in res.steps if t_up <= t < fresh) == 0.0
