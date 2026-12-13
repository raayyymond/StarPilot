"""podcal against the simulator: what each drive profile can and cannot give (progress counts move only under qualifying conditions,
`waitingFor` names the missing evidence, no false mount event in a clean drive).  8 min per drive, seeded."""
import functools

import pytest

from openpilot.starpilot.sidepod.podcal.facade import PodCalibrator
from openpilot.starpilot.sidepod.tests import podcal_sim as ps

RUNS = {
  "motorway": dict(profile="motorway", seed=3, side="right", dev=(1.0, 2.0, -3.0), inject=ps.Inject()),
  "unmarked": dict(profile="unmarked", seed=4, side="left", dev=(-1.0, -2.0, 3.0), inject=ps.Inject()),
  # clean: grade, cross slope and crown, no tapers / merges (tapers are a separate, reported finding)
  "town_clean": dict(profile="town", seed=5, side="left", dev=(1.5, -2.0, 2.0), inject=ps.Inject(taper_share=0.0)),
}


@functools.lru_cache(maxsize=None)
def run(name):
  r = RUNS[name]
  scn = ps.Scenario(profile=r["profile"], duration_s=480, seed=r["seed"], inject=r["inject"], pods=(ps.PodSpec("P0", r["side"], dev_deg=r["dev"]),))
  res = ps.drive(scn, {"P0": PodCalibrator("P0")})
  return res, ps.summary(res, "P0"), ps.trace(res, "P0")


def counts(res):
  p = res.steps[-1][1]["P0"]
  return {r.kind.name: (r.have, r.need) for r in p.requirements}, p


@pytest.mark.xfail(strict=True, reason="FINDING: lane changes (peak lateral acceleration ~1 m/s^2 every 35-60 s) complete 2+ heading blocks on a "
                   "motorway-only drive: A2 accepts one-axis (lateral) excitation; the design expects 'never' (see the report)")
def test_motorway_never_completes_heading_events():
  res, s, rows = run("motorway")
  c, p = counts(res)
  print(f"\nmotorway: requirements {c}, waiting {s['waiting']}, reasons {s['reasons']}, status {s['status']}")
  assert c["headingEvents"][0] < c["headingEvents"][1] and "headingEvents" in s["waiting"]
  assert s["progress"] < 100 and s["status"] != "calibrated"
  assert all(cam.trustedRangeM == 0 for t, pp, _, _ in rows for cam in pp.cameras)


def test_unmarked_road_never_completes_lane_direction():
  res, s, rows = run("unmarked")
  c, p = counts(res)
  print(f"\nunmarked: requirements {c}, waiting {s['waiting']}, reasons {s['reasons']}, status {s['status']}")
  assert c["laneFront"][0] == 0 and c["laneRear"][0] == 0
  assert "laneFront" in s["waiting"] and "laneRear" in s["waiting"] and "needLaneLines" in s["reasons"]
  assert all(cam.trustedRangeM == 0 for t, pp, _, _ in rows for cam in pp.cameras)       # no lane direction, no zone range (default)


def test_clean_town_drive_has_no_false_mount_event_and_right_side():
  res, s, rows = run("town_clean")
  print(f"\ntown_clean: events {s['events']} status {s['status']} side {s['side']} t_side {s['t_side']} progress {s['progress']} "
        f"waiting {s['waiting']} err {s['err'].round(2)} sigma {s['sigma'].round(2)}")
  assert s["events"] == 0
  assert all(pp.side in ("unknown", "left") for t, pp, _, _ in rows)
  assert s["side"] == "left" and s["confirmed"]


def test_progress_is_monotone_without_events_and_sigma_covers():
  _, s, rows = run("town_clean")
  prog = [p.progress for t, p, _, _ in rows]
  assert all(b >= a - 1 for a, b in zip(prog, prog[1:], strict=False)) or s["events"] > 0
  n = bad = 0
  for t, p, err, _ in rows:
    if p.status.name in ("calibrated", "calibrating") and p.side != "unknown" and p.sideConfirmed:
      n += 3
      bad += int(sum(abs(e) > 3 * sg for e, sg in zip(err, [x * 180 / 3.14159265 for x in p.rpyStd], strict=True)))
  print(f"\ntown_clean sigma coverage {n - bad}/{n}")
  assert bad <= max(1, int(0.01 * n))
