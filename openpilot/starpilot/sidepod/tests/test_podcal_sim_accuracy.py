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
  # the side was never published wrong, and never confirmed before the correlation evidence existed
  for t, p, _, _ in run(name)[2]:
    assert p.side in ("unknown", RUNS[name]["side"])
    if p.sideConfirmed:
      assert t >= 60.0 and p.progress >= 0


@pytest.mark.parametrize("name", RUNS)
def test_accuracy_against_design(name):
  """design 3 (A1 roll / pitch 0.7-0.9, heading ~1 deg; B pitch 0.5, yaw 0.6): twice the published floor is the pass bar here"""
  _, s, _ = run(name)
  e = np.abs(s["err"])
  print(f"\n{name}: final error roll/pitch/yaw {np.round(s['err'], 2)} deg, published sigma {np.round(s['sigma'], 2)} deg")
  assert e[0] < 2.0 and e[1] < 1.5 and e[2] < 1.5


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


def test_range_rises_slowly():
  for name in RUNS:
    prev = None
    for t, p, _, _ in run(name)[2]:
      r = max(c.trustedRangeM for c in p.cameras)
      if prev is not None:
        assert r - prev[1] <= 0.5 * (t - prev[0]) / 10.0 + 1e-6
      prev = (t, r)


def test_deterministic():
  def one():
    scn = ps.Scenario(profile="town", duration_s=90, seed=11, pods=(ps.PodSpec("P0", "left", dev_deg=(1.0, 1.0, 1.0)),))
    res = ps.drive(scn, {"P0": PodCalibrator("P0")})
    return [(t, o["P0"].status, o["P0"].rpy, o["P0"].progress) for t, o in res.steps]
  assert one() == one()
