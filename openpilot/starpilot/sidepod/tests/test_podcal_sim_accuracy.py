"""podcal against the adversarial simulator (design 10.1): accuracy of A1 / A2 / B, honesty of the published sigmas, trustedRangeM,
side, time to confirmation, determinism.  Two drives (a right pod on a straight road with corners, a left pod that reverses out
first), 10 min each, seeded; the numbers they reach are printed with `pytest -s` and listed in the report.

Seeds are few because every file must run in about 2 minutes on one core; more seeds: `python podcal_sim.py PROFILE MINUTES SEED`
(prints the 4 Hz output of one drive) in a loop of your own."""
import functools

import numpy as np
import pytest

from openpilot.starpilot.sidepod.podcal.facade import PodCalibrator
from openpilot.starpilot.sidepod.tests import podcal_sim as ps

RUNS = {
  "right": dict(profile="straight", seed=1, side="right", dev=(2.0, -3.0, 4.0), minutes=10),
  "left_reverse": dict(profile="reverse_first", seed=2, side="left", dev=(-1.5, 2.5, -3.0), minutes=10),
}


@functools.lru_cache(maxsize=None)
def run(name):
  r = RUNS[name]
  scn = ps.Scenario(profile=r["profile"], duration_s=r["minutes"] * 60, seed=r["seed"], pods=(ps.PodSpec("P0", r["side"], dev_deg=r["dev"]),))
  res = ps.drive(scn, {"P0": PodCalibrator("P0")})
  return res, ps.summary(res, "P0"), ps.trace(res, "P0")


@pytest.mark.parametrize("name", RUNS)
def test_side_and_status(name):
  res, s, _ = run(name)
  print(f"\n{name}: status {s['status']} side {s['side']} confirmed {s['confirmed']} progress {s['progress']} "
        f"t_side {s['t_side']} t_full {s['t_full']} t_cal {s['t_cal']}")
  assert s["side"] == RUNS[name]["side"] and s["confirmed"] and s["status"] == "calibrated"
  if name == "right":
    assert s["progress"] == 100                  # (after a mount event the counts restart: 'left_reverse' reports its own, see the report)
  # the side was never published wrong, and never confirmed before a check (form 1 or form 2) had passed
  for t, p, _, _ in run(name)[2]:
    assert p.side in ("unknown", RUNS[name]["side"])
    if p.sideConfirmed:
      row = next(r for r in p.requirements if r.kind.name == "sideCheck")
      assert row.have >= row.need, (t, row)


@pytest.mark.parametrize("name", RUNS)
def test_accuracy_against_design(name):
  """design 10.1: accuracy is judged against the PUBLISHED sigma (the old bar of twice the floor is gone): every axis within 3 sigma at
  the end, and within 2 sigma on at least two of the three"""
  _, s, _ = run(name)
  e = np.abs(s["err"])
  print(f"\n{name}: final error roll/pitch/yaw {np.round(s['err'], 2)} deg, published sigma {np.round(s['sigma'], 2)} deg")
  assert (e <= 3.0 * s["sigma"]).all() and int((e <= 2.0 * s["sigma"]).sum()) >= 2


def test_sigma_covers_actual_error():
  """|error| <= 3 sigma on every axis, at every sample after the pod first reported `calibrated` (all drives pooled)"""
  n = bad = 0
  for name in RUNS:
    _, s, rows = run(name)
    for t, p, err, _ in rows:
      if p.status.name != "calibrated":
        continue
      sig = np.degrees(np.array(p.rpyStd))
      n += 3
      bad += int((np.abs(err) > 3 * sig).sum())
  print(f"\nsigma coverage: {n - bad}/{n} axis samples within 3 sigma")
  assert n > 300 and bad / n <= 0.01


def test_published_sigma_is_honest_without_evidence():
  """before any attitude evidence, or without a side, the published sigma is 'anything' and trustedRangeM is 0"""
  for name in RUNS:
    for t, p, err, _ in run(name)[2]:
      if p.side == "unknown":
        assert min(p.rpyStd) >= 3.0 and all(c.trustedRangeM == 0 for c in p.cameras)


def test_range_never_exceeds_what_the_error_supports():
  """at every sample, the true position error at the published range stays inside TWICE the bar (1.2 fore-aft / 0.5 sideways, 1 sigma)"""
  worst = [0.0, 0.0]
  n = 0
  for name in RUNS:
    for t, p, err, at in run(name)[2]:
      for c, (fa, sd) in zip(p.cameras, at):
        if c.trustedRangeM > 0:
          n += 1
          worst = [max(worst[0], fa), max(worst[1], sd)]
          assert c.trustedRangeM <= 15.0 and p.status.name == "calibrated" and p.sideConfirmed
  print(f"\nrange samples {n}: worst true error at the published range: fore-aft {worst[0]:.2f} m, sideways {worst[1]:.2f} m")
  assert n > 0 and worst[0] <= 2 * 1.2 and worst[1] <= 2 * 0.5


def test_range_follows_the_ceiling_and_never_returns_to_zero():
  """design 2.2: the ceiling starts at 0 and rises at 0.05 m/s from the moment the side is decided; the published range is min(computed,
  ceiling) once calibrated and confirmed (it may open at the ceiling), rises at most that fast afterwards, and never returns to zero"""
  for name in RUNS:
    _, s, rows = run(name)
    t_side = next(t for t, p, _, _ in rows if p.side != "unknown")
    prev, above, top = None, False, 0.0
    for t, p, _, _ in rows:
      r = max(c.trustedRangeM for c in p.cameras)
      assert r == 0.0 if t < t_side else r <= 0.05 * (t - t_side) + 0.5, (name, t, r)
      if prev is not None and prev[1] > 0:
        # a measured step or a tilt seen but not applied yet lowers the published range for a while (design 7.3) while the CEILING does not follow it
        # down (revision 4.4, E2): the range returns to what it was, to the highest value it has shown (the ceiling), not only to the highest of the
        # last 15 s; otherwise it rises at 0.05 m/s at most
        assert r - prev[1] <= 0.05 * (t - prev[0]) + 1e-6 or r <= top + 1e-6, (name, t, r, prev)
      top = max(top, r)
      above |= r > 0
      assert not (above and r == 0.0), (name, t)
      prev = (t, r)


def test_deterministic():
  def one():
    scn = ps.Scenario(profile="town", duration_s=90, seed=11, pods=(ps.PodSpec("P0", "left", dev_deg=(1.0, 1.0, 1.0)),))
    res = ps.drive(scn, {"P0": PodCalibrator("P0")})
    return [(t, o["P0"].status, o["P0"].rpy, o["P0"].progress) for t, o in res.steps]
  assert one() == one()


from pytest import mark as _mark  # noqa: E402

pytestmark = _mark.montecarlo
