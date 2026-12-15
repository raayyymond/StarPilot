"""The zone of the ego car (design 8.3, "Defect to fix in C5 (frame origin)"; owner 2026-12-15: the zone is the car's BODY boundary, not an axle).

Before: `ZoneConfig` defaults were symmetric +-2.6 m (research frame, lidar roof centre) while the tracker's frame has its origin on the rear-axle
centre.  So the zone stopped 1.0 m short of the front bumper and reached 1.55 m too far behind, and `_reach` / `_range_covers` asked a rear camera for
8.85 m instead of 7.55 m.  Now ONE definition (`podcal.car.zone_config`: body edges of the car + their sigmas, one body-to-frame transform) feeds the
zone verdict, the reach / coverage of the snapshot, the range condition, the lane strip and the inspector's debug view; both cores take it live
(`set_zone`); `carParams` selects the car, the generic car until then."""
import copy
import math

import pytest

from openpilot.starpilot.sidepod import calsnap
from openpilot.starpilot.sidepod.podcal import car
from openpilot.starpilot.sidepod.podinspect import commands as inspect_commands
from openpilot.starpilot.sidepod.tests import handover_rig as H
from openpilot.starpilot.sidepod.tests import podcalibd_util as PU
from openpilot.starpilot.sidepod.tests import test_podtrackd_util as U
from openpilot.starpilot.sidepod.tests import test_track_replay_exact as RE
from openpilot.starpilot.sidepod.tests import test_track_zone_free as ZF
from openpilot.starpilot.sidepod.tests import test_track_frame_comp as FC
from openpilot.starpilot.sidepod.tests import test_track_timing_requirements as R
from openpilot.starpilot.sidepod.tests import test_track_invariance as I
from openpilot.starpilot.sidepod.tests.test_podtrackd_handover import COMBOS, STAND_L, at
from openpilot.starpilot.sidepod.track import PodTracker, TrackerConfig
from openpilot.starpilot.sidepod.track.zone import BSZ_BEHIND_M, ZoneConfig

T0 = U.T0

# Two real cars, approximate public figures (wheelbase, overall length, front overhang, body width without mirrors).  TEST INPUTS only: nothing
# of this is shipped in car_mount.json (the owner's table is his to fill).
CORolla = ("TOYOTA COROLLA 2020 (test)", 2.70, 0.93, 4.63 - 2.70 - 0.93, 1.78)
F150 = ("FORD F-150 2021 (test)", 3.68, 0.95, 5.89 - 3.68 - 0.95, 2.03)


def table():
  doc = {"generic": {"frontEdgeFromFrontAxleM": 0.90, "frontEdgeStdM": 0.12, "rearEdgeFromRearAxleM": 1.05, "rearEdgeStdM": 0.15,
                     "bodyWidthAtPodM": 1.84, "bodyWidthStdM": 0.12, "source": "test", "version": 1}}
  for fp, _wb, front, rear, width in (CORolla, F150):
    doc[fp] = {"frontEdgeFromFrontAxleM": front, "rearEdgeFromRearAxleM": rear, "bodyWidthAtPodM": width, "source": "test", "version": 1}
  return car.parse(doc)


def zone_of(fp, wb):
  return car.zone_config(car.priors(table(), fp, wb))


# ---------------------------------------------------------------------------------------------------------------- the corners
def test_generic_car_zone_corners_are_the_bodys_in_the_rear_axle_frame():
  x0, x1, (y0, y1) = zone_of("", 2.7).bsz(1)
  assert x1 == pytest.approx(2.7 + 0.90 + 0.12)                  # front body edge + its sigma (the old zone stopped at 2.6: 1.0 m short of the bumper)
  assert x0 == pytest.approx(-(1.05 + 0.15) - BSZ_BEHIND_M)      # rear body edge + its sigma, then the open padding behind it (old: -5.6)
  assert (y0, y1) == pytest.approx((0.92 - 0.06 + 0.5, 0.92 - 0.06 + 3.0 + 0.12))      # inner edge toward the car, outer edge unchanged at the lane edge


@pytest.mark.parametrize("fp,wb,front,rear,width", [CORolla, F150], ids=["corolla", "f150"])
def test_listed_cars_zone_corners(fp, wb, front, rear, width):
  x0, x1, (y0, y1) = zone_of(fp, wb).bsz(1)
  assert x1 == pytest.approx(wb + front + 0.03)
  assert x0 == pytest.approx(-(rear + 0.03) - BSZ_BEHIND_M)
  assert (y0, y1) == pytest.approx((width / 2 - 0.03 + 0.5, width / 2 + 0.03 + 3.0))
  rx0, rx1, (ry0, ry1) = zone_of(fp, wb).bsz(-1)
  assert (rx0, rx1, ry0, ry1) == pytest.approx((x0, x1, -y1, -y0))      # the right side is the mirror image


@pytest.mark.parametrize("fp,wb", [("", 2.7), (CORolla[0], CORolla[1]), (F150[0], F150[1])])
def test_the_zone_is_defined_by_the_body_so_a_new_origin_is_one_transform(fp, wb):
  """the zone's length is a property of the BODY (length + the two paddings + the open rear padding), whatever frame it is written in."""
  p = car.priors(table(), fp, wb)
  z = car.zone_config(p)
  x0, x1, _ = z.bsz(1)
  assert x1 - x0 == pytest.approx(p.rear_edge_m + p.wheelbase_m + p.front_edge_m + p.rear_std_m + p.front_std_m + BSZ_BEHIND_M)


def test_the_open_rear_padding_is_one_named_constant():
  assert ZoneConfig().bsz_behind == BSZ_BEHIND_M == 3.0          # today's value, NOT decided by the owner (6.7 m or 7.4 m of fore-aft reach behind the lens)


def test_the_inspectors_debug_view_reports_the_same_zone():
  g = inspect_commands.ZONE_GEOMETRY
  z = zone_of("", 2.7)
  assert (g["ego_front"], g["ego_rear"], g["ego_half_width"], g["lat_max"], g["bsz_behind"]) == pytest.approx(
    (z.ego_front, z.ego_rear, z.ego_half_width, z.lat_max, z.bsz_behind))


# ---------------------------------------------------------------------------------------------------------------- reach per camera
def expected_reach(spec, zone):
  x0, x1, (ya, yb) = zone.bsz(1 if spec.side == "left" else -1)
  y0, y1 = min(ya, yb), max(ya, yb)
  lo, hi = (max(x0, spec.xy[0]), x1) if spec.forward else (x0, min(x1, spec.xy[0]))
  if lo > hi:
    return 0.0
  return max(math.hypot(x - spec.xy[0], y - spec.xy[1]) for x in (lo, hi) for y in (y0, y1))


def test_reach_of_the_generic_pod_at_the_comma_prior_position_before_and_after():
  """the pod at the prior (front axle 2.70 m, 0.92 m out), the cameras' roles by yaw: the rear camera's reach was 8.85 m, now 7.55 m; the front
  camera, which needed nothing before (zone ended 0.1 m behind the pod), now covers the 1.02 m of bumper ahead of the pod."""
  new, old = zone_of("", 2.7), ZoneConfig()
  rear_new = max(math.hypot(2.70 - x, y - 0.92) for x in [new.bsz(1)[0]] for y in new.bsz(1)[2])
  rear_old = max(math.hypot(2.70 - x, y - 0.92) for x in [old.bsz(1)[0]] for y in old.bsz(1)[2])
  assert (round(rear_old, 2), round(rear_new, 2)) == (8.85, 7.55)
  fwd = lambda z: calsnap._reach(z.bsz(1)[:2] + (min(z.bsz(1)[2]), max(z.bsz(1)[2])), True, (2.70, 0.92))      # noqa: E731
  assert fwd(old) == 0.0 and round(fwd(new), 2) == 3.23


@pytest.mark.parametrize("core,pf", COMBOS[:1])
def test_the_daemons_snapshot_uses_the_cars_zone_for_reach_and_coverage(core, pf):
  d = H.make_daemon(core, pf)
  d.on_pod_calibration(H.cal_message([H.true_pod("left", "LSER", trusted=15.0)]), T0)
  specs = [sp for sp in d.snap.cams.values() if sp.side == "left"]
  assert specs and d.snap.zone == d.zone_wanted == d.config.zone       # ONE zone: the daemon's, the snapshot's, the core's start value
  assert d.zone_wanted.bsz(1) == zone_of("", 2.7).bsz(1)               # the generic car until carParams
  for sp in specs:
    assert sp.reach_m == pytest.approx(expected_reach(sp, d.zone_wanted))
  legacy = H.make_daemon(core, pf)
  legacy.config.zone = ZoneConfig()
  legacy.zone_wanted = legacy.config.zone
  legacy.on_pod_calibration(H.cal_message([H.true_pod("left", "LSER", trusted=15.0)]), T0)
  for sp in legacy.snap.cams.values():
    assert sp.reach_m == pytest.approx(expected_reach(sp, ZoneConfig()))
  assert any(abs(a.reach_m - b.reach_m) > 0.3 for a, b in zip(d.snap.cams.values(), legacy.snap.cams.values(), strict=True))


# ---------------------------------------------------------------------------------------------------------------- carParams, live
@pytest.mark.parametrize("core,pf", COMBOS)
def test_car_params_change_the_zone_live_in_the_one_core_without_a_rebuild(core, pf):
  d = H.make_daemon(core, pf)
  d.car_table = table()
  s = H.Session(d, [])
  s.pods[0] = H.true_pod("left", "LSER", trusted=15.0)
  seen = {}

  def params(ss):
    seen["core"], seen["seq"] = d.core, d.snap.seq
    d.on_car_params(PU.car_params_msg(F150[0], F150[1]), T0 + at(2.0))
  s.events[at(2.0)] = params
  s.run(T0, 4.0)
  assert d.core is seen["core"] and d.core is not None                    # the core is not rebuilt
  want = zone_of(F150[0], F150[1])
  assert d.zone_wanted == want and d.snap.zone == want and d.applied_zone == want and d.core.cfg.zone == want
  assert d.snap.seq > seen["seq"]
  for sp in d.snap.cams.values():
    if sp.side == "left":
      assert sp.reach_m == pytest.approx(expected_reach(sp, want))
  d.on_car_params(PU.car_params_msg(F150[0], F150[1]), T0)                  # the same message again: nothing changes
  assert d.snap.zone == want


def test_car_params_with_a_garbage_wheelbase_give_the_generic_zone_with_its_wider_sigma():
  d = H.make_daemon("python", False)
  d.on_car_params(PU.car_params_msg("UNKNOWN", float("nan")), T0)
  p = car.priors(car.load(), "UNKNOWN", float("nan"))
  assert d.zone_wanted == car.zone_config(p)
  assert d.zone_wanted.ego_front == pytest.approx(2.7 + 0.90 + 0.12)


# ---------------------------------------------------------------------------------------------------------------- both cores
def run_stream(core, new_zone=None, at_index=None):
  tr = R.make(core)
  for k in range(ZF.N_CYC):
    tr.add_ego(I.ego_for(k))
  ev = RE.with_ticks(RE.jitter(ZF.scene_frames(), 1))
  rows = []
  for i, (kind, a, f) in enumerate(ev):
    if new_zone is not None and i == at_index:
      tr.set_zone(new_zone)
    if kind == "f":
      r = tr.frame(f, a)
      rows.append(("f", f.cam, r.accepted, r.oos, FC.zone_key(r.zone)))
    else:
      rows.append(("t", tuple((s, FC.zone_key(z), ch) for s, z, ch in tr.tick(a))))
  return tr, rows


@pytest.mark.skipif(len(FC.CORES) < 2, reason="no native core")
def test_set_zone_mid_stream_gives_the_same_verdicts_in_both_cores_including_replays():
  new = zone_of("", 2.7)
  ev = RE.with_ticks(RE.jitter(ZF.scene_frames(), 1))
  k0 = next(i for i, (kind, a, _f) in enumerate(ev) if a > 2.5)
  tp, py = run_stream("python", new, k0)
  tn, nat = run_stream("native", new, k0)
  assert tp.oos_frames > 20 and tn.oos_frames > 20                       # the stream contains replays, some of them across the change
  assert py == nat
  _, plain = run_stream("python")
  assert py[:k0] == plain[:k0] and py != plain                           # nothing before the change moves; the verdicts after it do
  assert tp.cfg.zone == new == tn.cfg.zone


@pytest.mark.parametrize("core", FC.CORES)
def test_set_zone_refuses_a_non_finite_value_and_keeps_the_zone(core):
  tr = R.make(core)
  before = copy.copy(tr.cfg.zone)
  bad = ZoneConfig(ego_front=float("nan"))
  with pytest.raises(ValueError):
    tr.set_zone(bad)
  assert tr.cfg.zone == before


def test_the_lane_strip_is_judged_over_the_zones_own_extent():
  import numpy as np
  from openpilot.starpilot.sidepod.track import lanes
  st = [(-8.0, 1.0, 5.0), (-4.0, 1.0, 5.0), (0.0, 1.0, 5.0), (4.0, 1.0, 5.0)]
  rect = lambda cx: np.array([[cx - .5, 2.8], [cx + .5, 2.8], [cx + .5, 3.2], [cx - .5, 3.2]])      # noqa: E731
  z = zone_of("", 2.7)
  x0, x1 = z.bsz(1)[:2]
  assert lanes.in_strip(rect(3.2), 1, st, x0, x1) and not lanes.in_strip(rect(3.2), 1, st)           # in front of the pod, inside the car's front edge: now seen
  assert not lanes.in_strip(rect(-5.0), 1, st, x0, x1) and lanes.in_strip(rect(-5.0), 1, st)         # behind the zone's rear limit: no longer counted
