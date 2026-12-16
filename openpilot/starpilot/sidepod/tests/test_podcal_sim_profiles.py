"""podcal against the simulator: what each drive profile can and cannot give (progress counts move only under qualifying conditions,
`waitingFor` names the missing evidence, no false moved event in a clean drive).  8 min per drive, seeded.  Revision 4: every run uses the
acceptance defaults of the simulator (tapers 12 %, vertical curvature 3e-4, grade, cross slope) - none is weakened per test."""
import functools

from openpilot.starpilot.sidepod.podcal.facade import PodCalibrator
from openpilot.starpilot.sidepod.tests import podcal_sim as ps

RUNS = {
  "motorway": dict(profile="motorway", seed=3, side="right", dev=(1.0, 2.0, -3.0)),
  "unmarked": dict(profile="unmarked", seed=4, side="left", dev=(-1.0, -2.0, 3.0)),
  "town_default": dict(profile="town", seed=5, side="left", dev=(1.5, -2.0, 2.0)),
}


@functools.lru_cache(maxsize=None)
def run(name):
  r = RUNS[name]
  scn = ps.Scenario(profile=r["profile"], duration_s=480, seed=r["seed"], pods=(ps.PodSpec("P0", r["side"], dev_deg=r["dev"]),))
  cal = PodCalibrator("P0")
  res = ps.drive(scn, {"P0": cal})
  return res, ps.summary(res, "P0"), ps.trace(res, "P0"), cal


def counts(res):
  p = res.steps[-1][1]["P0"]
  return {(r.kind.name, r.group): (r.have, r.need) for r in p.requirements}, p


def test_motorway_completes_heading_events_and_calibrates():
  """lane changes at about 1 m/s^2 supply the excitation of one axis, which a planar heading needs (design 9: 'A2 slowly')"""
  res, s, rows, cal = run("motorway")
  c, p = counts(res)
  print(f"\nmotorway: requirements {c}, waiting {s['waiting']}, reasons {s['reasons']}, status {s['status']} t_cal {s['t_cal']}")
  assert c[("headingEvents", 0)][0] >= c[("headingEvents", 0)][1]
  assert s["status"] == "calibrated" and s["progress"] == 100 and s["confirmed"] and s["side"] == "right"
  assert cal.moved_log == []


def test_unmarked_road_has_no_lane_pairs_but_calibrates_from_the_imu_alone():
  res, s, rows, cal = run("unmarked")
  c, p = counts(res)
  print(f"\nunmarked: requirements {c}, waiting {s['waiting']}, reasons {s['reasons']}, status {s['status']} ranges {s['ranges']}")
  assert c[("lanePairs", 1)][0] == 0 and "needLaneLines" in s["reasons"]
  assert p.refinement < 100                                                  # the pairs are the refinement
  assert all(cam.trustedRangeM <= 8.0 for t, pp, _, _ in rows for cam in pp.cameras)       # without lane direction the range stays shorter
  assert cal.moved_log == []


def test_default_town_drive_has_no_moved_event_and_right_side():
  res, s, rows, cal = run("town_default")
  print(f"\ntown_default: events {s['events']} status {s['status']} side {s['side']} t_side {s['t_side']} t_cal {s['t_cal']} progress {s['progress']} "
        f"waiting {s['waiting']} err {s['err'].round(2)} sigma {s['sigma'].round(2)}")
  assert s["events"] == 0 and cal.moved_log == []
  assert all(pp.side in ("unknown", "left") for t, pp, _, _ in rows)
  assert s["side"] == "left" and s["confirmed"]


def test_progress_is_monotone_without_moved_events_and_sigma_covers():
  _, s, rows, cal = run("town_default")
  prog = [p.progress for t, p, _, _ in rows]
  assert all(b >= a - 1 for a, b in zip(prog, prog[1:], strict=False)) or cal.moved_log
  n = bad = 0
  for t, p, err, _ in rows:
    if p.status.name == "calibrated":
      n += 3
      bad += int(sum(abs(e) > 3 * sg for e, sg in zip(err, [x * 180 / 3.14159265 for x in p.rpyStd], strict=True)))
  print(f"\ntown_default sigma coverage {n - bad}/{n}")
  assert n > 300 and bad <= max(1, int(0.01 * n))


from pytest import mark as _mark  # noqa: E402

pytestmark = _mark.montecarlo
