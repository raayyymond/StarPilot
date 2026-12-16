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
  own = zone_of(F150[0], F150[1])
  want = car.zone_envelope(own, zone_of("", float("nan")))      # until the live message: the stored car widened by the padded generic zone (it may be the old car)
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
  assert d.zone_wanted.ego_front == pytest.approx(2.7 + 0.90 + 0.12 + GENERIC_PAD)    # garbage wheelbase: 2.7 + the edge + padding; the envelope with the generic zone is the wider (0.90 + 0.12 > 0.95 + 0.03)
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
  from openpilot.starpilot.sidepod.tests.native_api import require_test_api
  require_test_api('pt_test_p_overlap')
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


# ================================================================================================ review: a broken covariance is never rejected as "far"
def rect_o(cx, P, cls=0, L=4.6, W=1.9, cy=2.7):
  return dict(rect=np.array([cx, cy, 0.0, L, W, 0.0, 0.0]), rect_P=np.array(P, float), P2=np.zeros((2, 2)), x=np.array([cx, cy, 0.0, 0.0]), yaw=None, cls=cls, id=5, p_exist=1.0)


BROKEN = {
  "negative_x": np.diag([-1.0, 0.04, 1e-4]), "negative_y": np.diag([0.04, -1.0, 1e-4]), "both_negative": np.diag([-1.0, -1.0, 1e-4]),
  "nan": np.diag([np.nan, 0.04, 1e-4]), "inf": np.diag([np.inf, 0.04, 1e-4]), "huge": np.diag([1e18, 1e18, 1e-4]),
  # the sampling cannot be done for these (no Cholesky factor, or not a covariance at all): never a "free" from them
  "offdiag_indefinite": np.array([[0.01, 1.0, 0.0], [1.0, 0.01, 0.0], [0.0, 0.0, 1e-3]]),
  "asymmetric_01": np.array([[0.01, 1.0, 0.0], [0.0, 0.01, 0.0], [0.0, 0.0, 1e-3]]),
  "asymmetric_10": np.array([[0.01, 0.0, 0.0], [1.0, 0.01, 0.0], [0.0, 0.0, 1e-3]]),
  "heading_variance_negative": np.diag([0.09, 0.09, -1.0]),
  "off_diagonal_nan_only": np.array([[0.09, np.nan, 0.0], [np.nan, 0.09, 0.0], [0.0, 0.0, 1e-3]]),
  "huge_1e6": np.diag([1e6, 0.09, 1e-3]),
}


@pytest.mark.parametrize("core", FC.CORES)
@pytest.mark.parametrize("name", sorted(BROKEN))
def test_a_broken_covariance_counts_as_overlapping_when_near_and_is_not_rejected_by_a_shrunken_reach(core, name):
  f = py_p if core == "python" else native_p
  assert f(rect_o(ZB[0] - 5.0, BROKEN[name])) == 1.0          # 5 m behind the zone: inside the old 8 m, so occupied (before the first review fix: a clamped bound read 0 = free)
  assert f(rect_o(ZB[0] - 30.0, BROKEN[name])) == 0.0         # far away stays rejected, as before


@pytest.mark.skipif(len(FC.CORES) < 2, reason="no native core")
@pytest.mark.parametrize("name", sorted(BROKEN))
def test_both_cores_agree_on_broken_covariances(name):
  for behind in (2.0, 5.0, 7.9, 8.5, 12.0, 30.0):
    o = rect_o(ZB[0] - behind, BROKEN[name])
    assert py_p(o) == native_p(o), (name, behind)


# a singular covariance or a heading variance of 0 is valid after the floor: the result must equal the sampling without any reject
VALID_AFTER_FLOOR = {
  "singular": np.array([[0.04, 0.04, 0.0], [0.04, 0.04, 0.0], [0.0, 0.0, 1e-4]]),
  "heading_variance_zero": np.diag([0.04, 0.04, 0.0]),
}


@pytest.mark.parametrize("core", FC.CORES)
@pytest.mark.parametrize("name", sorted(VALID_AFTER_FLOOR))
@pytest.mark.parametrize("behind", [-0.2, 0.0, 0.3, 2.0, 5.0, 30.0])
def test_a_singular_covariance_or_zero_heading_variance_is_sampled_as_before(core, name, behind):
  f = py_p if core == "python" else native_p
  o = rect_o(ZB[0] - behind, VALID_AFTER_FLOOR[name])
  assert f(o) == pytest.approx(reference_p(o), abs=1e-12)


def reference_p(o, zone=ZB):
  """the sampling of zone.p_overlap WITHOUT any quick reject (what the reject must never change for a valid covariance)"""
  from openpilot.starpilot.sidepod.track import zone as ZN
  from openpilot.starpilot.sidepod.track.geometry import overlap_axis_rect, rect_poly, rect_state
  s, has = rect_state(o)
  P = np.array(o["rect_P"], float) if has and o.get("rect_P") is not None else np.zeros((3, 3))
  if not (has and o.get("rect_P") is not None):
    P[:2, :2] = np.array(o["P2"], float)
  P = P + np.diag([0.1 ** 2, 0.1 ** 2, math.radians(1.0) ** 2])
  Lc = np.linalg.cholesky(P)
  hit = 0
  for z in ZN.Z_TABLE:
    d = Lc @ z
    if overlap_axis_rect(rect_poly(s[:2] + d[:2], s[2] + d[2], s[4], s[3]), *zone):
      hit += 1
  return hit / len(ZN.Z_TABLE)


@pytest.mark.parametrize("core", FC.CORES)
def test_the_quick_reject_changes_nothing_for_valid_covariances(core):
  """random tracks around the zone (centres out to 40 m, lengths 1-22 m, sigmas up to 6 m): the result equals the sampling without any reject"""
  rng = np.random.default_rng(7)
  f = py_p if core == "python" else native_p
  zero = nonzero = 0
  for _ in range(600):
    L = float(rng.uniform(1.0, 22.0))
    W = float(rng.uniform(0.5, 2.8))
    cx = float(rng.uniform(ZB[0] - 40.0, ZB[1] + 40.0))
    cy = float(rng.uniform(-6.0, 10.0))
    sig = float(rng.choice([0.05, 0.3, 1.0, 3.0, 6.0]))
    rect = bool(rng.integers(2))
    P = np.diag([sig ** 2, (sig * float(rng.uniform(0.2, 1.0))) ** 2, 1e-3])
    o = dict(rect=np.array([cx, cy, float(rng.uniform(-3, 3)), L, W, 0.0, 0.0]) if rect else None, rect_P=P if rect else None, P2=P[:2, :2].copy(),
             x=np.array([cx, cy, 0.0, 0.0]), yaw=None, cls=int(rng.integers(0, 2)), id=1, p_exist=1.0)
    ref = reference_p(o)
    got = f(o)
    assert got == pytest.approx(ref, abs=1e-12), (core, o)
    zero += ref == 0.0
    nonzero += ref > 0.0
  assert zero > 50 and nonzero > 50                            # the sample covers both sides of the reject


# ================================================================================================ review: a stale persisted car, and the zone source
def envelope_of(a, b):
  oa, ob = a.ego_half_width + a.lat_max, b.ego_half_width + b.lat_max
  hw = min(a.ego_half_width, b.ego_half_width)
  return dict(ego_front=max(a.ego_front, b.ego_front), ego_rear=min(a.ego_rear, b.ego_rear), ego_half_width=hw, lat_max=max(oa, ob) - hw)


def assert_zone(z, want):
  for k, v in want.items():
    assert getattr(z, k) == pytest.approx(v, abs=1e-5), (k, getattr(z, k), v)


def padded_generic():
  return zone_of("", float("nan"))


def daemon_with_table():
  d = H.make_daemon("python", False)
  d.car_table = table()
  return d


def source_of(d, t=T0):
  return str(d.build(t).podTracks.health.zoneSource)


def test_no_persisted_car_is_the_padded_generic_zone_until_the_live_message():
  d = daemon_with_table()
  assert source_of(d) == "genericPadded" and d.zone_source == "genericPadded"
  assert_zone(d.zone_wanted, dataclasses.asdict(padded_generic()))
  d.on_car_params(PU.car_params_msg(CORolla[0], CORolla[1]), T0)
  assert source_of(d) == "live" and d.zone_wanted == zone_of(CORolla[0], CORolla[1])


def test_persisted_short_car_then_live_long_car_the_front_is_never_short_in_between():
  d = daemon_with_table()
  d.load_persisted_car(FakeParams(persisted(CORolla[0], CORolla[1])))
  env = envelope_of(zone_of(CORolla[0], CORolla[1]), padded_generic())
  assert_zone(d.zone_wanted, env)
  assert d.zone_wanted.ego_front >= padded_generic().ego_front - 1e-9      # the old car's short front edge never stands alone
  assert source_of(d) == "persisted"
  d.on_car_params(PU.car_params_msg(F150[0], F150[1]), T0)
  assert d.zone_wanted == zone_of(F150[0], F150[1]) and source_of(d) == "live"


def test_persisted_long_car_then_live_short_car_the_live_car_alone_decides():
  d = daemon_with_table()
  d.load_persisted_car(FakeParams(persisted(F150[0], F150[1])))
  assert_zone(d.zone_wanted, envelope_of(zone_of(F150[0], F150[1]), padded_generic()))
  assert d.zone_wanted.ego_front >= zone_of(F150[0], F150[1]).ego_front - 1e-5
  d.on_car_params(PU.car_params_msg(CORolla[0], CORolla[1]), T0)
  assert d.zone_wanted == zone_of(CORolla[0], CORolla[1]) and d.zone_wanted.ego_front < 4.0       # shorter than the envelope it replaced


def test_the_live_message_of_the_persisted_car_still_ends_the_envelope():
  d = daemon_with_table()
  d.load_persisted_car(FakeParams(persisted(CORolla[0], CORolla[1])))
  d.on_car_params(PU.car_params_msg(CORolla[0], CORolla[1]), T0)           # the same car: the key is the same, the source still becomes live
  assert d.zone_wanted == zone_of(CORolla[0], CORolla[1]) and source_of(d) == "live"


def test_unreadable_persisted_car_is_counted_and_published():
  d = daemon_with_table()
  d.load_persisted_car(FakeParams(b"\x00garbage"))
  d.load_persisted_car(FakeParams(None, boom=True))
  assert d.persisted_car_unreadable == 2
  assert int(d.build(T0).podTracks.health.persistedCarUnreadable) == 2 and source_of(d) == "genericPadded"
  d.load_persisted_car(FakeParams(None))                                   # nothing persisted (new install) is not an error
  assert d.persisted_car_unreadable == 2


def test_the_zone_source_is_in_the_pod_log_only_at_start_and_on_every_change():
  import logging
  lines = []

  class H_(logging.Handler):
    def emit(self, record):
      lines.append(record.getMessage())
  h = H_()
  lg = logging.getLogger("podlog")
  lg.addHandler(h)
  try:
    d = H.make_daemon("python", False)
    d.car_table = table()
    d.load_persisted_car(FakeParams(persisted(F150[0], F150[1])))
    d.on_car_params(PU.car_params_msg(CORolla[0], CORolla[1]), T0)
    d.on_car_params(PU.car_params_msg(CORolla[0], CORolla[1]), T0)         # no change: no line
  finally:
    lg.removeHandler(h)
  zl = [x for x in lines if x.startswith("zone: ")]
  assert len(zl) == 3, zl                                                  # start-up, persisted, live
  assert "car=unknown" in zl[0] and "wheelbase=unknown" in zl[0] and "padded yes" in zl[0] and "genericPadded" in zl[0]
  assert F150[0] in zl[1] and "wheelbase=3.68" in zl[1] and "persisted" in zl[1]
  assert CORolla[0] in zl[2] and "wheelbase=2.7" in zl[2] and "padded no" in zl[2] and "live" in zl[2]
  assert f"front edge {zone_of(CORolla[0], CORolla[1]).ego_front:.2f} m" in zl[2]


def test_an_unset_zone_source_never_reads_live():
  """review item 3: enum value 0 is `unknown`; a message in which nothing set the field must not claim live data."""
  from openpilot.starpilot.sidepod.tests import test_calibration_display as CD
  assert str(CD.tracks_message().health.zoneSource) == "unknown"


@pytest.mark.parametrize("wb", [float("nan"), 0.0, 9.0, -2.0])
def test_a_live_message_with_an_unusable_wheelbase_reads_generic_padded_not_live(wb):
  d = daemon_with_table()
  d.on_car_params(PU.car_params_msg(CORolla[0], wb), T0)
  assert d.zone_source == "genericPadded" and source_of(d) == "genericPadded"
  d.on_car_params(PU.car_params_msg(CORolla[0], wb), T0)                    # the same garbage again: still not live
  assert source_of(d) == "genericPadded"
  d.load_persisted_car(FakeParams(persisted(F150[0], F150[1])))              # a live message was seen: the stored car stays history
  assert source_of(d) == "genericPadded" and d.zone_wanted == zone_of(CORolla[0], wb)
  d.on_car_params(PU.car_params_msg(CORolla[0], CORolla[1]), T0)             # a usable one arrives: now it is live
  assert source_of(d) == "live" and d.zone_wanted == zone_of(CORolla[0], CORolla[1])


@pytest.mark.parametrize("src,text", [("unknown", None), ("live", None), ("persisted", "stored car zone"), ("genericPadded", "generic car zone")])
def test_the_debug_line_of_a_working_pod_names_a_zone_not_from_the_live_car(src, text):
  from openpilot.starpilot.sidepod import calibration_display as D
  from openpilot.starpilot.sidepod.tests import test_calibration_display as CD
  tr = CD.tracks_message()
  tr.health.zoneSource = src
  n = CD.NOW
  pair = D.sides(True, D.Observed(CD.link_message([CD.link_pod("left", 0), CD.link_pod("right", 1)]), n),
                 D.Observed(CD.cal_message([CD.cal_pod("left", 0), CD.cal_pod("right", 1)]), n), D.Observed(tr, n), n)
  assert pair[0].colour == D.GREEN and pair[0].row == 19 and pair[0].text == text      # the colour never changes: only the line


# ================================================================================================ review item 4: a mid-drive switch of the zone
def switch_run(core, pf, switch_s=None, live_from_start=False, run_s=11.0):
  """a car in the left zone that leaves through the rear; the zone comes from a stored F-150 (the outer envelope) and the live Corolla message switches it
  at `switch_s` (None: no switch, `live_from_start`: the live car alone from the beginning).  Returns the list of (seconds after T0, left state)."""
  from openpilot.starpilot.sidepod.tests import test_track_scene as S
  d = H.make_daemon(core, pf)
  d.car_table = table()
  s = H.Session(d, [S.Car(0.0, 3.2, -0.8, -0.5)])
  s.pods[0] = H.true_pod("left", "LSER", trusted=15.0)
  if live_from_start:
    d.on_car_params(PU.car_params_msg(CORolla[0], CORolla[1]), T0)
  else:
    d.load_persisted_car(FakeParams(persisted(F150[0], F150[1])))
  if switch_s is not None:
    s.events[at(switch_s)] = lambda ss: d.on_car_params(PU.car_params_msg(CORolla[0], CORolla[1]), T0 + at(switch_s))
  s.run(T0, run_s)
  return d, [((r["t"] - T0) / 1e9, r["left"]) for r in s.rec]


def first_free(rec):
  return next((t for t, z in rec if z[0] == "free"), None)


@pytest.mark.parametrize("core,pf", COMBOS)
def test_a_mid_drive_switch_from_the_envelope_zone_to_the_live_zone_leaves_no_glitch_and_keeps_the_hold(core, pf):
  d, ctl = switch_run(core, pf, live_from_start=True)
  t_free = first_free(ctl)
  assert t_free is not None and 3.5 < t_free < 10.0, t_free                  # the car does leave, late enough to switch while it is inside
  assert all(z == ("occupied", "none") for t, z in ctl if 2.0 <= t < t_free - 0.25)
  for switch_s in (3.0, t_free - 0.2):                                       # (a) the car is deep inside; (b) it has just left: inside the 0.3 s hold
    d, rec = switch_run(core, pf, switch_s=switch_s)
    assert d.zone_source == "live" and d.zone_wanted == zone_of(CORolla[0], CORolla[1])
    before_free = [(t, z) for t, z in rec if 2.0 <= t < (first_free(rec) or 99.0)]
    assert all(z == ("occupied", "none") for t, z in before_free), [x for x in before_free if x[1] != ("occupied", "none")][:5]      # no unknown / free glitch frame
    f = first_free(rec)
    assert f is not None
    if switch_s == 3.0:
      assert f == pytest.approx(t_free, abs=0.051), (f, t_free)             # the hold is kept across the switch: free at the same time as without it
    else:
      assert t_free - 0.051 <= f <= t_free + 0.6, (f, t_free)               # never before the live zone's own verdict, and the hold is not restarted twice
    assert all(z[0] == "free" for t, z in rec if t >= f + 0.1)
