"""podcal against the simulator: the shared sign error, knocks, yaw-only re-mounts, two pods.  Seeded, 8 min per drive."""
import functools

import numpy as np
import pytest

from openpilot.starpilot.sidepod.podcal.facade import PodCalibrator
from openpilot.starpilot.sidepod.tests import podcal_sim as ps

KNOCK_T, REMOUNT4_T, REMOUNT10_T = 250.0, 330.0, 420.0


@functools.lru_cache(maxsize=None)
def sign_error():
  inj = ps.Inject(shared_sign_error=True)
  scn = ps.Scenario(profile="town", duration_s=480, seed=6, inject=inj, pods=(ps.PodSpec("P0", "left", dev_deg=(1.0, -1.0, 2.0)),))
  res = ps.drive(scn, {"P0": PodCalibrator("P0")})
  return res, ps.trace(res, "P0")


@functools.lru_cache(maxsize=None)
def mounts():
  inj = ps.Inject(knocks=((KNOCK_T, (0.0, 0.7, 0.0)),), remounts=((REMOUNT4_T, 4.0), (REMOUNT10_T, 10.0)))
  scn = ps.Scenario(profile="straight", duration_s=480, seed=1, inject=inj, pods=(ps.PodSpec("P0", "right", dev_deg=(2.0, -3.0, -4.0)),))
  res = ps.drive(scn, {"P0": PodCalibrator("P0")})
  return res, ps.trace(res, "P0", stride=1)


@functools.lru_cache(maxsize=None)
def two_pods():
  scn = ps.Scenario(profile="town", duration_s=360, seed=7, pods=(ps.PodSpec("P0", "left", dev_deg=(1.0, 2.0, 3.0)), ps.PodSpec("P1", "right", dev_deg=(-1.0, -2.0, -3.0))))
  res = ps.drive(scn, {"P0": PodCalibrator("P0", slot=0), "P1": PodCalibrator("P1", slot=1)})
  return res


def test_shared_sign_error_is_never_confirmed():
  """both pods flipped consistently with the comma's world: only the correlation check can see it.  Must end NOT confirmed, range 0"""
  res, rows = sign_error()
  seen = set()
  for t, p, err, _ in rows:
    seen.update(r.name for r in p.reasons)
    assert not p.sideConfirmed and all(c.trustedRangeM == 0 for c in p.cameras) and p.status.name != "calibrated"
  p = res.steps[-1][1]["P0"]
  print(f"\nsign error: final status {p.status.name} side {p.side} confirmed {p.sideConfirmed}; reasons seen {sorted(seen)}")
  assert p.side in ("unknown", "left", "right")


@pytest.mark.xfail(strict=True, reason="FINDING: the 0.7 deg knock is applied (error < 0.45 deg, event raised) 2.7 s after it, the design says 2 s: the 2 s "
                   "gravity window must fill with quiet steady bins after the knock and the 2 s hold starts after that (see the report)")
def test_knock_is_applied_within_2_s_and_raises_a_mount_event():
  res, rows = mounts()
  events0 = [p for t, p, _, _ in rows if t < KNOCK_T][-1].mountEvents
  t_ok = next((t for t, p, e, _ in rows if t >= KNOCK_T and p.mountEvents > events0 and abs(e[1]) < 0.45), None)
  print(f"\nknock 0.7 deg at {KNOCK_T}: applied and event raised after {None if t_ok is None else round(t_ok - KNOCK_T, 2)} s")
  assert t_ok is not None and t_ok - KNOCK_T <= 2.0


@pytest.mark.parametrize("t_r,yaw", [(REMOUNT4_T, 4.0), (REMOUNT10_T, 10.0)])
def test_yaw_remount_never_trusted_with_the_old_yaw(t_r, yaw):
  res, rows = mounts()
  window = [(t, p, e, at) for t, p, e, at in rows if t_r <= t <= t_r + 100.0]
  assert window
  worst = 0.0
  for t, p, e, at in window:
    rng = max(c.trustedRangeM for c in p.cameras)
    worst = max(worst, rng)
    if yaw >= 10.0:
      assert rng == 0.0 or abs(e[2]) < 3.0 * np.degrees(p.rpyStd[2])
    assert abs(e[2]) <= 3.0 * np.degrees(p.rpyStd[2]) or rng == 0.0
    if rng > 0:
      assert at[0][0] <= 2.4 and at[0][1] <= 1.0
  print(f"\nremount {yaw} deg at {t_r}: largest range shown in the next 100 s {worst} m")
  if yaw < 10.0:
    assert worst <= 6.0


def test_no_event_before_the_first_knock():
  _, rows = mounts()
  assert all(p.mountEvents == 0 for t, p, _, _ in rows if t < KNOCK_T)


def test_two_pods_decide_opposite_sides_without_conflict():
  res = two_pods()
  for t, out in res.steps:
    a, b = out["P0"], out["P1"]
    assert a.side in ("unknown", "left") and b.side in ("unknown", "right")
    for p in (a, b):
      assert "sideConflict" not in [r.name for r in p.reasons]
  a, b = res.steps[-1][1]["P0"], res.steps[-1][1]["P1"]
  print(f"\ntwo pods: {a.side}/{b.side} confirmed {a.sideConfirmed}/{b.sideConfirmed} status {a.status.name}/{b.status.name} progress {a.progress}/{b.progress}")
  assert a.side == "left" and b.side == "right"
