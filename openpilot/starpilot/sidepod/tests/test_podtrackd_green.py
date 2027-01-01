"""The pod icon is GREEN only while this side can check lane-change clearance NOW (owner 2026-12-15: "going from yellow to green means we have enough
range to check lane change clearance"): the trusted range of its cameras covers the whole zone (`zone.rangeCoversZone`, the one condition `free` needs
on range grounds, `podtrackd._range_covers`).  The real daemon, the real cores, the display function of the pod icon.  While the range is still short
`occupied` is still published (a car inside the range), but the icon stays YELLOW ("range building"); no flicker when a car enters or leaves meanwhile."""
# ruff: noqa: C408
import math

import pytest

from openpilot.starpilot.sidepod import calibration_display as D, sight
from openpilot.starpilot.sidepod.tests import handover_rig as H
from openpilot.starpilot.sidepod.tests import test_calibration_display as CD
from openpilot.starpilot.sidepod.tests import test_podtrackd_util as U
from openpilot.starpilot.sidepod.tests import test_track_scene as S
from openpilot.starpilot.sidepod.tests.test_podtrackd_handover import COMBOS, SEC, STAND_L, at

T0 = U.T0
CAR_X, CAR_Y = STAND_L.x if hasattr(STAND_L, "x") else -1.0, 3.2


def probe():
  """-> (a trusted range that is short of the zone but reaches the car standing in it, the largest reach the zone needs, at the rig's mounting)"""
  for t in [2.0 + 0.25 * i for i in range(60)]:
    d = H.make_daemon("python", False)
    d.on_pod_calibration(H.cal_message([H.true_pod("left", "LSER", trusted=t)]), T0)
    specs = [sp for sp in d.snap.cams.values() if sp.side == "left"]
    if specs and all(sp.usable for sp in specs) and not d._range_covers("left") and not d._beyond_range(-1.0, 3.2, specs):
      return t, max(sp.reach_m for sp in specs)
  raise AssertionError("no range that is short of the zone yet reaches the car")


def icon(rec):
  """the colour and row of the left icon for one publication (link and calibration messages of a healthy pair)"""
  n = rec["t"]
  link = CD.link_message([CD.link_pod("left", 0), CD.link_pod("right", 1)])
  cal = CD.cal_message([CD.cal_pod("left", 0), CD.cal_pod("right", 1)])
  pair = D.sides(True, D.Observed(link, n), D.Observed(cal, n), D.Observed(rec["tracks_msg"], n), n)
  return pair[0].colour, pair[0].row


def collapse(seq):
  out = []
  for x in seq:
    if not out or out[-1] != x:
      out.append(x)
  return out


@pytest.mark.parametrize("core,pf", COMBOS)
def test_yellow_until_the_range_covers_the_zone_then_green_in_one_transition_whatever_the_cars_do(core, pf, monkeypatch):
  # this is about the range: the scene's cars blink out of existence in the zone, which the view monitor would rightly hold against `free`
  # (test_view_monitor.py)
  monkeypatch.setattr(sight, "VANISH_UNSEEN_NS", 0)
  short, reach = probe()
  d = H.make_daemon(core, pf)
  s = H.Session(d, [])
  s.pods[0] = H.true_pod("left", "LSER", trusted=short)
  car = lambda ss, cars: setattr(ss, "dets", H.dets_fn(cars, ss.true))      # noqa: E731
  s.events[at(3.0)] = lambda ss: car(ss, [STAND_L])                         # a car enters the short range ...
  s.events[at(7.0)] = lambda ss: car(ss, [])                                # ... and leaves it
  rate, grow_from = 0.5, 8.5                                                # m/s (ten times the real 0.05 m/s: the test would take minutes)
  steps = int(math.ceil((reach - short) / (rate * 0.25))) + 2
  for k in range(1, steps + 1):
    s.events[at(grow_from + 0.25 * k)] = lambda ss, v=min(short + rate * 0.25 * k, 15.0): ss.pods.__setitem__(0, H.true_pod("left", "LSER", trusted=v))
  t_cover = grow_from + 0.25 * steps
  s.events[at(t_cover + 1.5)] = lambda ss: car(ss, [STAND_L])               # in the covered state: a car enters ...
  s.events[at(t_cover + 4.5)] = lambda ss: car(ss, [])                      # ... and leaves
  s.run(T0, t_cover + 8.0)
  recs = [r for r in s.rec if r["t"] > T0 + at(1.0)]
  short_phase = [r for r in recs if not r["cover"][0]]
  assert short_phase and any(r["left"] == ("occupied", "none") for r in short_phase)          # occupied IS published while the range is short ...
  assert all(icon(r)[0] == D.YELLOW for r in short_phase)                                       # ... and the icon is never green then (before the fix: green)
  assert any(icon(r) == (D.YELLOW, 20) for r in short_phase if r["left"][0] == "occupied")      # "range building"
  covered = [r for r in recs if r["cover"][0]]
  assert covered and all(r["t"] >= short_phase[-1]["t"] for r in covered)                      # the range only grows: one switch of the fact
  seq = collapse([icon(r)[0] for r in recs])
  assert seq == [D.YELLOW, D.GREEN], seq                                                          # ONE transition, no flicker, entering and leaving cars included
  assert all(icon(r)[0] == D.GREEN for r in covered if r["t"] > T0 + at(t_cover + 1.0))          # green through the car in the covered zone (occupied) and after (free)
  states = {r["left"][0] for r in covered if r["t"] > T0 + at(t_cover + 1.0) and r["left"] != ("unknown", "unconfirmed")}   # the guard's hold: green, tile unavailable
  assert states == {"free", "occupied"}, states
  print(f"[{core}-{'frame' if pf else 'cycle'}] short range {short:.2f} m, zone needs {reach:.2f} m: yellow ({len(short_phase)} publications, occupied while short) -> green once, "
        f"{sum(1 for r in recs if r['t'] > T0 + at(t_cover + 1.0))} publications green through the car entering and leaving")


def test_the_one_condition_is_shared_by_free_and_the_published_fact():
  d = H.make_daemon("python", False)
  short, reach = probe()
  for trusted in (short, reach - 0.01, reach + 0.01, 15.0):
    d.on_pod_calibration(H.cal_message([H.true_pod("left", "LSER", trusted=trusted)]), T0)
    fact = d._range_covers("left")
    specs = [sp for sp in d.snap.cams.values() if sp.side == "left" and sp.usable]
    assert fact == (bool(specs) and all(sp.trusted is None or sp.reach_m <= sp.trusted for sp in specs))
    zo = type("Z", (), {"occupying_ids": []})()
    assert (d._trust_gate("left", "free", zo, None, T0 + 10 * SEC) is None) == fact           # `free` is withheld for the same fact the icon reads
