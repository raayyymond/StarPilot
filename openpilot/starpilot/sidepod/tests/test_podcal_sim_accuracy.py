"""podcal against the adversarial simulator (design 10.1): accuracy of A1 / A2 / B, honesty of the published sigmas, trustedRangeM,
side, time to confirmation, determinism.  Two drives (a right pod on a straight road with corners, a left pod that reverses out
first), 10 min each, seeded; the numbers they reach are printed with `pytest -s` and listed in the report.

Seeds are few because every file must run in about 2 minutes on one core; more seeds: `python podcal_sim.py PROFILE MINUTES SEED`
(prints the 4 Hz output of one drive) in a loop of your own."""
import copy
import functools

import numpy as np
import pytest

from openpilot.starpilot.sidepod.podcal.facade import W3_STALE_S, PodCalibrator
from openpilot.starpilot.sidepod.tests import podcal_sim as ps

RUNS = {
  "right": dict(profile="straight", seed=1, side="right", dev=(2.0, -3.0, 4.0), minutes=10),
  "left_reverse": dict(profile="reverse_first", seed=2, side="left", dev=(-1.5, 2.5, -3.0), minutes=10),
}


@functools.lru_cache(maxsize=None)
def run(name):
  r = RUNS[name]
  scn = ps.Scenario(profile=r["profile"], duration_s=r["minutes"] * 60, seed=r["seed"], pods=(ps.PodSpec("P0", r["side"], dev_deg=r["dev"]),))
  cal = PodCalibrator("P0")
  flags = []                                                     # [4.5 F3] per message: is a transient open (sourcesDisagree, a pending tilt, a slew residual)?
  stale, unwatched = [], []                                      # per message: does the age limit (W3) hold the range at 0?  the range without the watches

  def step(t):
    free = None
    if cal.fusion.watch_phi > 0 or cal.w3_s >= W3_STALE_S:       # the same state with the knock watches zeroed
      c = copy.deepcopy(cal)
      c.w1_phi = c.w2_phi = c.fusion.watch_phi = c.w3_s = 0.0
      c.est_dirty = True
      free = max(x.trustedRangeM for x in PodCalibrator.step(c, t).cameras)
    out = PodCalibrator.step(cal, t)
    unwatched.append(max(x.trustedRangeM for x in out.cameras) if free is None else free)
    return out

  def hook(t, out):
    flags.append(_transient(cal, out["P0"]))
    stale.append(cal.w3_s >= W3_STALE_S)

  cal.step = step
  res = ps.drive(scn, {"P0": cal}, step_hook=hook)
  TRANSIENT[name], STALE[name], UNWATCHED[name] = flags, stale, unwatched
  return res, ps.summary(res, "P0"), ps.trace(res, "P0")


TRANSIENT, STALE, UNWATCHED = {}, {}, {}


def _transient(cal, p):
  from openpilot.starpilot.sidepod.podcal import rot
  est = cal.est
  resid = est is not None and est.r_vb is not None and getattr(cal, "r_pub", None) is not None and rot.angle(est.r_vb @ cal.r_pub.T) > 1e-6
  return any(r.name == "sourcesDisagree" for r in p.reasons) or cal.fusion.pending_tilt > 0 or bool(resid)


def rise_violations(msgs):
  """[4.5 F3] the rise rule of the range: msgs = [(t, range m, transient)].  A rise faster than 0.05 m/s is allowed only in the first message after a transient
  ends and only up to `ref` + 0.05 m/s x the transient's duration, `ref` = the range published in the last message before the transient began"""
  bad, prev, ref, t_start = [], None, None, None
  for t, r, tr in msgs:
    if prev is not None:
      pt, pr, ptr = prev
      if tr and not ptr:
        ref, t_start = pr, pt                                    # a transient begins: the range before it
      if pr > 0 and r - pr > 0.05 * (t - pt) + 1e-6:
        if not (ptr and not tr and ref is not None and r <= ref + 0.05 * (t - t_start) + 1e-6):
          bad.append((t, r, pr, ref))
    prev = (t, r, tr)
  return bad


def test_the_rise_rule_is_red_on_a_return_to_a_range_the_ceiling_has_left():
  """a range of 8.0 m, the ceiling lowered to 6.5 m, a 10 s disagreement, then 8.0 m in one message: not allowed (the old rule, back to the highest range ever shown, passed it)"""
  msgs = [(0.25 * i, 8.0, False) for i in range(8)] + [(2.0 + 0.25 * i, 6.5, False) for i in range(4)]
  msgs += [(3.0 + 0.25 * i, 6.5, True) for i in range(40)] + [(13.0, 8.0, False)]
  assert rise_violations(msgs) == [(13.0, 8.0, 6.5, 6.5)]
  ok = [(0.25 * i, 8.0, False) for i in range(8)] + [(2.0 + 0.25 * i, 5.0, True) for i in range(40)] + [(12.0, 8.0, False)]
  assert rise_violations(ok) == []                               # back to the range published before the transient began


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
  ceiling) once calibrated and confirmed (it may open at the ceiling), rises at most that fast afterwards, and never returns to zero.
  [4.5 F3] the rise rule: faster than 0.05 m/s only in the first message after a transient (sourcesDisagree, a pending tilt, a slew residual) ends and only up
  to the range published before the transient began plus 0.05 m/s times its duration.
  Knock watches: they may only lower the range, so the published range is never above the range of the same state with the watches zeroed, and the rise
  rule is judged on THAT range (a W1 / W2 dip may end at once).  Decision W3 = 30 s: the range MAY be 0 after 30 s of moving time without a W2 window"""
  for name in RUNS:
    res, s, rows = run(name)
    t_side = next(t for t, p, _, _ in rows if p.side != "unknown")
    for t, p, _, _ in rows:
      r = max(c.trustedRangeM for c in p.cameras)
      assert r == 0.0 if t < t_side else r <= 0.05 * (t - t_side) + 0.5, (name, t, r)
    msgs = [(t, max(c.trustedRangeM for c in out["P0"].cameras), fl) for (t, out), fl in zip(res.steps, TRANSIENT[name])]
    assert len(msgs) == len(TRANSIENT[name]) == len(UNWATCHED[name])
    above_free = [(t, r, f) for (t, r, _), f in zip(msgs, UNWATCHED[name]) if r > f + 1e-9]
    assert not above_free, (name, above_free[:5])
    bad = rise_violations([(t, f, fl) for (t, _, fl), f in zip(msgs, UNWATCHED[name])])
    print(f"\n{name}: rise-rule violations {len(bad)} {bad[:5]}")
    assert not bad, (name, bad[:5])
    above = False
    for (t, r, _), stale in zip(msgs, STALE[name]):
      above |= r > 0
      assert not (above and r == 0.0 and not stale), (name, t)     # the one exception, by decision: the age limit W3


def test_deterministic():
  def one():
    scn = ps.Scenario(profile="town", duration_s=90, seed=11, pods=(ps.PodSpec("P0", "left", dev_deg=(1.0, 1.0, 1.0)),))
    res = ps.drive(scn, {"P0": PodCalibrator("P0")})
    return [(t, o["P0"].status, o["P0"].rpy, o["P0"].progress) for t, o in res.steps]
  assert one() == one()


from pytest import mark as _mark  # noqa: E402

pytestmark = _mark.montecarlo
