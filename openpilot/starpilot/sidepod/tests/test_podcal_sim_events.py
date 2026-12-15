"""podcal against the simulator: the shared sign error, knocks, removals, two pods.  Seeded, 8 min per drive.  Revision 4: a knock is
applied and never an event; a yaw slide needs a removal (an outage at a stop) and is then a "moved" event; no event at all without a removal."""
import functools

import numpy as np
import pytest

from openpilot.starpilot.sidepod.podcal.facade import PodCalibrator
from openpilot.starpilot.sidepod.tests import podcal_sim as ps

KNOCK_T = ps.steady_moments(ps.Scenario(profile="straight", duration_s=480, seed=1), start=240.0)[0]
SLIDE_T = 330.0


@functools.lru_cache(maxsize=None)
def sign_error():
  inj = ps.Inject(shared_sign_error=True)
  scn = ps.Scenario(profile="town", duration_s=480, seed=6, inject=inj, pods=(ps.PodSpec("P0", "left", dev_deg=(1.0, -1.0, 2.0)),))
  cal = PodCalibrator("P0")
  res = ps.drive(scn, {"P0": cal})
  return res, ps.trace(res, "P0")


@functools.lru_cache(maxsize=None)
def knock_run():
  inj = ps.Inject(knocks=((KNOCK_T, (0.0, 0.7, 0.0)),))
  scn = ps.Scenario(profile="straight", duration_s=480, seed=1, inject=inj, pods=(ps.PodSpec("P0", "right", dev_deg=(2.0, -3.0, -4.0)),))
  cal = PodCalibrator("P0")
  res = ps.drive(scn, {"P0": cal})
  return cal, res, ps.trace(res, "P0", stride=1)


@functools.lru_cache(maxsize=None)
def slide_run():
  inj = ps.Inject(removals=(ps.Removal(SLIDE_T, "slide", dur_s=20.0, dev_deg=(0.0, 0.0, 10.0)),))
  scn = ps.Scenario(profile="straight", duration_s=560, seed=1, inject=inj, pods=(ps.PodSpec("P0", "right", dev_deg=(2.0, -3.0, -4.0)),))
  cal = PodCalibrator("P0")
  res = ps.drive(scn, {"P0": cal})
  return cal, res, ps.trace(res, "P0", stride=1)


@functools.lru_cache(maxsize=None)
def two_pods():
  scn = ps.Scenario(profile="town", duration_s=360, seed=7, pods=(ps.PodSpec("P0", "left", dev_deg=(1.0, 2.0, 3.0)), ps.PodSpec("P1", "right", dev_deg=(-1.0, -2.0, -3.0))))
  res = ps.drive(scn, {"P0": PodCalibrator("P0", slot=0), "P1": PodCalibrator("P1", slot=1)})
  return res


def test_shared_sign_error_is_never_confirmed_and_is_contradicted_within_120_s():
  """both pods flipped consistently with the comma's world: only the correlation check can see it.  Must end NOT confirmed, range 0"""
  res, rows = sign_error()
  seen, t_first_move, t_contra = set(), None, None
  for t, p, err, _ in rows:
    seen.update(r.name for r in p.reasons)
    assert not p.sideConfirmed and all(c.trustedRangeM == 0 for c in p.cameras) and p.status.name != "calibrated"
    if t_first_move is None and p.side != "unknown":
      t_first_move = t
    if t_contra is None and "sideContradicted" in [r.name for r in p.reasons]:
      t_contra = t
  p = res.steps[-1][1]["P0"]
  print(f"\nsign error: final status {p.status.name} side {p.side} confirmed {p.sideConfirmed}; reasons seen {sorted(seen)}; contradicted at {t_contra}")
  assert p.side in ("unknown", "left", "right")
  assert t_contra is not None and t_contra - t_first_move <= 120.0


def test_knock_is_applied_within_3_s_and_is_never_a_moved_event():
  cal, res, rows = knock_run()
  t_ok = next((t for t, p, e, _ in rows if t >= KNOCK_T and abs(e[1]) < 0.45), None)
  print(f"\nknock 0.7 deg at {KNOCK_T}: applied after {None if t_ok is None else round(t_ok - KNOCK_T, 2)} s")
  assert t_ok is not None and t_ok - KNOCK_T <= 3.0
  assert cal.moved_log == [] and all(p.mountEvents == 0 for t, p, _, _ in rows)


def test_no_event_at_all_without_a_removal():
  cal, _, rows = knock_run()
  assert cal.moved_log == [] and all(p.mountEvents == 0 and "mountChanged" not in [r.name for r in p.reasons] for t, p, _, _ in rows)


def test_a_10_deg_yaw_slide_is_no_event_and_never_trusted_with_the_old_yaw():
  """design 7.3 revision 4.1: a yaw-only slide while unplugged raises nothing; range 0 at the link-up, the stored heading is never reused"""
  cal, res, rows = slide_run()
  assert cal.moved_log == [], cal.moved_log
  window = [(t, p, e, at) for t, p, e, at in rows if SLIDE_T <= t <= SLIDE_T + 200.0]
  assert window
  worst = 0.0
  for t, p, e, at in window:
    rng = max(c.trustedRangeM for c in p.cameras)
    worst = max(worst, rng) if t > SLIDE_T + 32.0 else worst
    assert rng == 0.0 or abs(e[2]) <= 3.0 * np.degrees(p.rpyStd[2]), (t, rng, e, np.degrees(p.rpyStd))
    if rng > 0:
      assert at[0][0] <= 2.4 and at[0][1] <= 1.0
  print(f"\nslide 10 deg at {SLIDE_T}: moved {cal.moved_log}, largest range shown in the next 200 s {worst} m")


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


from pytest import mark as _mark  # noqa: E402

pytestmark = _mark.montecarlo
