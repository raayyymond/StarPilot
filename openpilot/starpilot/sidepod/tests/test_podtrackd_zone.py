"""The zone of the ego car (design 8.3, "Defect to fix in C5 (frame origin)"; owner 2026-12-15: the zone is the car's BODY boundary, not an axle).

Before: `ZoneConfig` defaults were symmetric +-2.6 m (research frame, lidar roof centre) while the tracker's frame has its origin on the rear-axle
centre.  So the zone stopped 1.0 m short of the front bumper and reached 1.55 m too far behind, and `_reach` / `_range_covers` asked a rear camera for
8.85 m instead of 7.55 m.  Now ONE definition (`podcal.car.zone_config`: body edges of the car + their sigmas, one body-to-frame transform) feeds the
zone verdict, the reach / coverage of the snapshot, the range condition, the lane strip and the inspector's debug view; both cores take it live
(`set_zone`); `carParams` selects the car, the generic car until then."""
import copy
import dataclasses
import numpy as np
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
  z = zone_of("", float("nan"))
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
  assert d.zone_wanted.bsz(1) == zone_of("", float("nan")).bsz(1)     # the generic car, wheelbase unknown (padded long), until carParams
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
  assert d.zone_wanted.ego_front == pytest.approx(2.7 + 0.90 + 0.12 + car.GENERIC_WHEELBASE_STD_M)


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


# ================================================================================================ review fix 1: the car before / without carParams
GENERIC_PAD = car.GENERIC_WHEELBASE_STD_M


def test_no_car_parameters_yet_the_zone_is_padded_long_by_the_unknown_wheelbase():
  """carParams is published every 50 s: until it (or the persisted value) arrives the wheelbase is unknown, so the front edge errs long."""
  d = H.make_daemon("python", False)
  assert d.zone_wanted.ego_front == pytest.approx(2.7 + 0.90 + 0.12 + GENERIC_PAD)
  assert d.zone_wanted.ego_rear == pytest.approx(-1.20)                         # only the front depends on the wheelbase


@pytest.mark.parametrize("wb", [float("nan"), float("inf"), 0.0, -2.7, 1.0, 9.0])
def test_a_garbage_wheelbase_gives_the_padded_zone(wb):
  z = car.zone_config(car.priors(car.load(), "SOME CAR", wb))
  assert z.ego_front == pytest.approx(2.7 + 0.90 + 0.12 + GENERIC_PAD)
  good = car.zone_config(car.priors(car.load(), "SOME CAR", 2.7))
  assert good.ego_front == pytest.approx(2.7 + 0.90 + 0.12)                     # a known wheelbase is not padded


class FakeParams:
  """a read-only stand-in for the stock Params: `put` and friends must never be called"""
  def __init__(self, raw=None, boom=False):
    self.raw, self.boom, self.calls = raw, boom, []

  def get(self, key, *a, **k):
    self.calls.append(("get", key))
    if self.boom:
      raise RuntimeError("params unavailable")
    return self.raw

  def __getattr__(self, name):
    if name.startswith(("put", "remove", "delete", "clear")):
      raise AssertionError(f"the pod must never write the stock Params ({name})")
    raise AttributeError(name)


def persisted(fp, wb):
  """what the stock system stores under CarParamsPersistent: the verified cache envelope of a CarParams"""
  from opendbc.car.structs import car as car_structs
  from openpilot.starpilot.schema_cache import put_cache

  class Store:
    def put(self, key, value, block=False):
      self.value = value
  m = car_structs.CarParams.new_message()
  m.carFingerprint, m.wheelbase = fp, wb
  s = Store()
  put_cache(s, "CarParamsPersistent", m)
  return s.value


@pytest.mark.parametrize("core,pf", COMBOS[:1])
def test_a_long_wheelbase_car_from_the_persisted_value_has_its_own_zone_from_the_first_frame(core, pf):
  d = H.make_daemon(core, pf)
  d.car_table = table()
  p = FakeParams(persisted(F150[0], F150[1]))
  d.load_persisted_car(p)
  assert p.calls == [("get", "CarParamsPersistent")]
  want = zone_of(F150[0], F150[1])
  assert dataclasses.astuple(d.zone_wanted) == pytest.approx(dataclasses.astuple(want), abs=1e-5) and want.ego_front == pytest.approx(3.68 + 0.95 + 0.03)      # 4.66 m, not 3.72
  s = H.Session(d, [])
  s.pods[0] = H.true_pod("left", "LSER", trusted=15.0)
  s.run(T0, 1.0)
  assert dataclasses.astuple(d.core.cfg.zone) == pytest.approx(dataclasses.astuple(want), abs=1e-5)                          # the core's FIRST zone is already the car's


@pytest.mark.parametrize("raw,boom", [(None, False), (b"", False), (b"\x00garbage", False), (None, True)])
def test_unreadable_persisted_car_parameters_keep_the_padded_generic_zone(raw, boom):
  d = H.make_daemon("python", False)
  before = d.zone_wanted
  d.load_persisted_car(FakeParams(raw, boom))
  assert d.zone_wanted == before and d.zone_wanted.ego_front == pytest.approx(2.7 + 0.90 + 0.12 + GENERIC_PAD)


def test_a_persisted_car_with_a_garbage_wheelbase_is_padded_and_the_message_later_replaces_it():
  d = H.make_daemon("python", False)
  d.car_table = table()
  d.load_persisted_car(FakeParams(persisted(F150[0], float("nan"))))
  assert d.zone_wanted.ego_front == pytest.approx(3.68 * 0 + 2.7 + 0.95 + 0.03 + GENERIC_PAD)    # garbage wheelbase: generic 2.7 + the car's own edge + padding
  d.on_car_params(PU.car_params_msg(F150[0], F150[1]), T0)                                      # the message arrives mid-stream
  assert d.zone_wanted == zone_of(F150[0], F150[1])


# ================================================================================================ review fix 2: other cars by their rectangle
ZONE_BOX = zone_of("", 2.7).bsz(1)
ZB = (ZONE_BOX[0], ZONE_BOX[1], ZONE_BOX[2][0], ZONE_BOX[2][1])
SEMI_L, SEMI_W = 16.5, 2.55


def semi(front_inside=0.15, shift=0.0):
  """a rectangle track (L 16.5 m) whose front is `front_inside` m inside the zone's rear edge (centre 8.1 m behind it for 0.15), `shift` m further back"""
  cx = ZB[0] + front_inside - SEMI_L / 2 - shift
  return dict(rect=np.array([cx, 2.7, 0.0, SEMI_L, SEMI_W, 0.0, 0.0]), rect_P=np.diag([0.04, 0.04, 1e-4]), P2=np.zeros((2, 2)), x=np.array([cx, 2.7, 0.0, 0.0]),
              yaw=None, cls=1, id=7, p_exist=1.0)


def native_p(o, zone=ZB):
  import ctypes as C
  from openpilot.starpilot.sidepod.track import native as N
  x = np.zeros(33)
  x[0] = o["rect"] is not None
  if o["rect"] is not None:
    x[1:8] = o["rect"]
    x[8:17] = np.asarray(o["rect_P"]).ravel()
  x[17:21] = np.asarray(o["P2"]).ravel()
  x[21:25] = o["x"]
  x[27] = o["cls"]
  x[28:33] = (*zone, 1.0)
  out = np.zeros(1)
  N.lib().pt_test_p_overlap(x.ctypes.data_as(C.POINTER(C.c_double)), out.ctypes.data_as(C.POINTER(C.c_double)))
  return float(out[0])


def py_p(o, zone=ZB):
  from openpilot.starpilot.sidepod.track import zone as ZN
  return ZN.p_overlap(o, zone, 1.0)


@pytest.mark.parametrize("core", FC.CORES)
def test_a_long_vehicle_whose_front_is_inside_the_zone_is_not_rejected_by_its_centre(core):
  f = py_p if core == "python" else native_p
  assert ZB[0] - semi()["rect"][0] == pytest.approx(8.1)    # centre 8.1 m behind the zone edge ...
  assert f(semi()) >= 0.3                                  # ... front 0.15 m inside: occupied by the rule p >= 0.3 (the old 8 m reject gave 0)
  assert f(semi(front_inside=-1.5)) == 0.0                 # 1.5 m further back it really is out (a 16.5 m body swings 0.2 m per degree of heading noise)
  assert f(semi(shift=40.0)) == 0.0                        # far away: still the cheap reject


@pytest.mark.parametrize("core", FC.CORES)
def test_a_point_state_truck_with_a_wide_position_uncertainty_is_not_rejected_beyond_8_m(core):
  o = dict(rect=None, rect_P=None, P2=np.diag([25.0, 0.01]), x=np.array([ZB[0] - 8.6, 2.7, 0.0, 0.0]), yaw=None, cls=1, id=3, p_exist=1.0)
  f = py_p if core == "python" else native_p
  assert 0.0 < f(o) < 0.5                                  # some samples of its own covariance reach the zone
  far = dict(o, x=np.array([ZB[0] - 40.0, 2.7, 0.0, 0.0]))
  assert f(far) == 0.0


@pytest.mark.skipif(len(FC.CORES) < 2, reason="no native core")
@pytest.mark.parametrize("inside,shift,P", [(0.15, 0.0, 0.04), (-0.4, 0.0, 0.04), (0.0, 30.0, 0.04), (-1.0, 0.0, 4.0), (-6.0, 0.0, 400.0)])
def test_both_cores_agree_on_the_long_vehicle_cases(inside, shift, P):
  o = semi(inside, shift)
  o["rect_P"] = np.diag([P, P, 1e-4])
  assert py_p(o) == pytest.approx(native_p(o), abs=1e-12)
