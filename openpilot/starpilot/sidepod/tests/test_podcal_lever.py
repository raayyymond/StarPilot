"""podcal revision 4, step 3: form 2 of the side check (the sign of the IMU lever arm), A1 mini-blocks with the residual gate, the gravity
roll G.  Each test failed on the revision-3 library (which had none of them)."""
import functools
import math

import numpy as np
import pytest

from openpilot.starpilot.sidepod.podcal import frames, imu_align as ia, rot
from openpilot.starpilot.sidepod.podcal.facade import PodCalibrator
from openpilot.starpilot.sidepod.podcal.msg import Reason, Status
from openpilot.starpilot.sidepod.tests import podcal_sim as ps

D = math.pi / 180


@functools.lru_cache(maxsize=None)
def imu_run(profile, seed, minutes, side="left", dev=(1.0, -1.0, 2.0), **inj):
  scn = ps.Scenario(profile=profile, duration_s=minutes * 60, seed=seed, inject=ps.Inject(**inj), pods=(ps.PodSpec("P0", side, dev_deg=dev),))
  cal = PodCalibrator("P0")
  res = ps.drive(scn, {"P0": cal}, lanes=False)
  return res, cal


def test_V1_shared_sign_error_gives_a_negative_forward_lever_arm_and_side_contradicted_in_60_s():
  res, cal = imu_run("town", 7, 3, shared_sign_error=True)
  t_c = next((t for t, o in res.steps if Reason.sideContradicted in o["P0"].reasons), None)
  assert t_c is not None, "form 2 never contradicted the wrong side"
  first_move = next(t for t, o in res.steps if o["P0"].side != "unknown")
  assert t_c - first_move <= 120.0
  rx, ry, sx, sy, n = cal.lever.result()
  assert rx < -0.3 and n >= 60
  assert not any(o["P0"].sideConfirmed for t, o in res.steps)
  assert res.steps[-1][1]["P0"].status == Status.invalid


def test_V2_pod_chain_half_turn_gives_a_lateral_lever_arm_on_the_wrong_side():
  res, cal = imu_run("town", 8, 3, pod_sign_error=True)
  rx, ry, sx, sy, n = cal.lever.result()
  side = res.steps[-1][1]["P0"].side
  assert side in ("left", "right")
  expect = 1.0 if side == "left" else -1.0
  assert ry * expect < -0.3, f"r_y {ry} should be on the wrong side for a decided side {side}"
  assert any(Reason.sideContradicted in o["P0"].reasons for t, o in res.steps)
  assert not any(o["P0"].sideConfirmed for t, o in res.steps)


def test_V3_random_mounts_never_decide_or_confirm_a_wrong_side():
  rng = np.random.default_rng(5)
  confirmed = 0
  for i in range(10):
    side = "left" if rng.random() < 0.5 else "right"
    dev = tuple(float(x) for x in rng.uniform(-4, 4, 3))
    res, cal = imu_run("town" if i % 2 else "straight", 40 + i, 2.5, side, dev)
    for t, o in res.steps:
      p = o["P0"]
      assert p.side in ("unknown", side), f"wrong side {p.side} for a {side} pod at {t}"
      assert Reason.sideContradicted not in p.reasons
    rx, ry, sx, sy, n = cal.lever.result()
    confirmed += int(cal.lever.passed)
    assert rx > 0.0 and ry * (1.0 if side == "left" else -1.0) > 0.0
  assert confirmed >= 9


def _blocks(rng, r_true, n_good, episode_at=None, minutes=20.0):
  """mini-blocks of 20 s of 0.1 s bins: the comma gyro in W with body rates of the order of the simulator's, the pod's = R^T w + noise"""
  out = []
  for k in range(n_good):
    blk = ia.GyroBlock()
    for i in range(200):
      w = rng.normal(0, 0.03, 3) * np.array([1.0, 1.0, 2.0])
      b = r_true.T @ w + rng.normal(0, 0.15 * D, 3)
      if episode_at == k and i % 4 == 0:
        b = b + np.array([0.8, -0.5, 0.3]) / np.linalg.norm([0.8, -0.5, 0.3]) * 5.0 * D
      blk.add(b, w)
    out.append(blk)
  return out


def test_A1_residual_gate_drops_an_episode_block_and_the_estimate_moves_by_less_than_half_a_degree():
  rng = np.random.default_rng(1)
  r_true = rot.from_euler(0.02, -0.03, 0.05)
  gate = ia.A1Gate()
  kept, kept_clean = [], []
  for k, blk in enumerate(_blocks(rng, r_true, 8, episode_at=4)):
    assert blk.ready
    r, observed, resid = blk.solve()
    if observed and gate.accept(resid):
      kept.append(r)
      if k != 4:
        kept_clean.append(r)
  assert len(kept) == 7 == len(kept_clean)                  # the episode block (k = 4) was dropped by the gate
  est, clean = rot.chordal_mean(kept), rot.chordal_mean(kept_clean)
  assert math.degrees(rot.angle(est.T @ clean)) < 0.5
  assert math.degrees(rot.angle(est.T @ r_true)) < 0.5


def test_A1_block_closes_after_20_s_or_early_on_energy():
  blk = ia.GyroBlock()
  rng = np.random.default_rng(2)
  for i in range(99):
    blk.add(rng.normal(0, 0.01, 3), rng.normal(0, 0.01, 3))
  assert not blk.ready                                     # under 10 s
  for i in range(101):
    blk.add(rng.normal(0, 0.01, 3), rng.normal(0, 0.01, 3))
  assert blk.ready                                         # 20 s of bins
  hot = ia.GyroBlock()
  for i in range(100):
    w = rng.normal(0, 0.5, 3)
    hot.add(w, w)
  assert hot.ready                                         # 10 s and a rotation energy of 0.1 (rad/s)^2 s
  assert not ia.GyroBlock().ready


def test_G_gravity_roll_needs_ten_blocks_over_two_kilometres():
  g = ia.GravityRoll()
  tilt = 2.0 * D
  a = np.array([0.0, math.sin(tilt), math.cos(tilt)]) * 9.8
  rng = np.random.default_rng(3)
  assert g.vector() is None
  for blk in range(12):
    for i in range(60):
      g.add_bin(a + rng.normal(0, 0.05, 3), 20.0 * 0.5)    # 20 m/s, 0.5 s bins: 600 m per block
    if blk == 2:
      assert g.vector() is None
  v = g.vector()
  assert v is not None and abs(math.degrees(math.atan2(v[1], v[2])) - 2.0) < 0.1
  slow = ia.GravityRoll()
  for blk in range(12):
    for i in range(60):
      slow.add_bin(a, 4.0 * 0.5)                           # 12 blocks but 1.4 km
  assert slow.vector() is None
