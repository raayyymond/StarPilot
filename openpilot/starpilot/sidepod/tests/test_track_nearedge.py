"""The near-edge signal beside us (track/nearedge.py, native nearedge.cpp): every rule of rule C, every state, both sides, both cores.
All body and camera numbers here are made up."""
import ctypes as C
import math
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.starpilot.sidepod.tests import test_track_parity as TP
from openpilot.starpilot.sidepod.tests.native_api import needs_test_api, require_test_api
from openpilot.starpilot.sidepod.track import (CameraCalib, CameraFrame, EgoSample, LaneLine, Measurements, PodTracker, TrackerConfig)
from openpilot.starpilot.sidepod.track import nearedge as NE
from openpilot.starpilot.sidepod.track.zone import ZoneConfig

try:
  from openpilot.starpilot.sidepod.track import native as N
  N.lib()
  NATIVE = N.has_near()
except ImportError:
  NATIVE = False

needs_native = pytest.mark.skipif(not NATIVE, reason='libpodtrack.so with the near-edge signal not built')
REAR, FRONT, HW, LENS = -1.2, 3.6, 1.0, 1.0      # made up: body, half width, lens height (m)
ZONE = ZoneConfig(ego_front=FRONT, ego_rear=REAR, ego_half_width=HW)
XS = np.arange(-20.0, 40.1, 1.0)


class NativeNear:
  """nearedge.NearEdges' interface over the native core's own state (the test ABI)."""
  def __init__(self):
    require_test_api('pt_test_near_picture', 'pt_test_near_eval')
    self.tr = N.NativePodTracker(TrackerConfig(frame_dt=None, plane_mode='calib'), [])
    self.L = N.lib()
    self.out = {s: NE.NearEdgeOut() for s in ('left', 'right')}

  @staticmethod
  def _d(a):
    return np.ascontiguousarray(a, dtype=np.float64).ctypes.data_as(C.POINTER(C.c_double))

  def add_picture(self, t, side, pts):
    require_test_api('pt_test_near_picture')
    p = np.ascontiguousarray(pts, dtype=np.float64).reshape(-1, 2)
    assert self.L.pt_test_near_picture(C.c_void_p(self.tr._h), C.c_double(t), C.c_int(side), self._d(p), C.c_int(len(p))) == 1

  def evaluate(self, t, T, em, zone, lens):
    require_test_api('pt_test_near_eval')
    ns = 0 if em is None else len(em.XS)
    z = np.zeros(1) if em is None else None
    arrs = [z] * 5 if em is None else [em.XS, em.y['EL'], em.var['EL'], em.y['ER'], em.var['ER']]
    keep = [np.ascontiguousarray(a, dtype=np.float64) for a in arrs]
    T9 = None if T is None else np.ascontiguousarray(T, dtype=np.float64)
    body = np.array([zone.ego_rear, zone.ego_front, zone.ego_half_width])
    h = np.array([lens.get(1, 0.0), lens.get(-1, 0.0)])
    has = (C.c_int * 2)(1 in lens, -1 in lens)
    rc = self.L.pt_test_near_eval(C.c_void_p(self.tr._h), C.c_double(t), None if T9 is None else self._d(T9), C.c_int(ns),
                                  *[self._d(a) for a in keep], self._d(body), self._d(h), has)
    assert rc == 1
    no = N.NearOutC()
    assert self.L.pt_get_near(C.c_void_p(self.tr._h), C.byref(no)) == 0
    self.out = {}
    for zi, name in enumerate(('left', 'right')):
      e = no.side[zi]
      self.out[name] = NE.NearEdgeOut(bool(e.valid), NE.REASONS[e.reason], NE.SOURCES[e.source], e.id, e.pictures, e.dist, e.sigma,
                                      e.x_from, e.x_to, e.age)
    return self.out


@pytest.fixture(params=['python', pytest.param('native', marks=needs_test_api('pt_test_near_eval'))])
def make(request):
  return NE.NearEdges if request.param == 'python' else NativeNear


# ======================================================================== the rules, on a hand-made edge slot
def slot(left=2.5, right=-2.5, stations=(-1.0, 4.0), var=0.01):
  """an edge state with the given lateral position (scalar or f(x)) on the stations of `stations`, unknown elsewhere."""
  known = (XS >= stations[0]) & (XS <= stations[1])
  y, v = {}, {}
  for key, val in (('EL', left), ('ER', right)):
    f = val if callable(val) else (lambda x, q=val: np.full(len(x), q, float))
    y[key] = f(XS)
    v[key] = np.where(known, var, 25.0)
  return SimpleNamespace(XS=XS, y=y, var=v)


def along(y, x0=-1.0, x1=3.0):
  x = np.arange(x0, x1 + 1e-9, 0.5)
  return np.c_[x, np.full(len(x), y)]


def run(make, em, pictures=(('left', 2.5),), n=15, dt=0.1, near=None, zone=ZONE, lens=None, pose=None, t0=100.0):
  """n evaluations, one picture per listed (side, y) before each -> (NearEdges, the outputs of every step)."""
  near = near or make()
  outs = []
  for i in range(n):
    t = t0 + i * dt
    T = np.eye(3) if pose is None else pose(t)
    for side, y in pictures:
      pts = along(y) if y is not None else np.zeros((0, 2))
      near.add_picture(t, 1 if side == 'left' else -1, pts @ T[:2, :2].T + T[:2, 2])
    outs.append(near.evaluate(t, T, em, zone, lens or {1: LENS, -1: LENS}))
  return near, outs


def test_a_steady_supported_edge_is_published_with_its_distance_from_the_body_side(make):
  _, outs = run(make, slot(2.5))
  o = outs[-1]['left']
  assert (o.valid, o.reason, o.source) == (True, 'none', 'trackedEdge')
  assert o.dist == pytest.approx(1.5) and (o.x_from, o.x_to) == (-1.0, 3.0) and o.age == pytest.approx(0.0)
  assert 0.12 <= o.sigma < 0.2 and o.id >= 1 and o.pictures >= 8
  assert (outs[-1]['right'].valid, outs[-1]['right'].reason, outs[-1]['right'].dist) == (False, 'noData', 0.0)      # no picture of that side


def test_the_distance_is_that_of_the_nearest_station_and_of_the_cars_own_width(make):
  _, outs = run(make, slot(lambda x: 2.5 + 0.1 * x), pictures=(('left', None),))
  assert outs[-1]['left'].reason == 'support'
  near, outs = make(), []
  for i in range(15):
    x = np.arange(-1.0, 3.01, 0.5)
    near.add_picture(100 + 0.1 * i, 1, np.c_[x, 2.5 + 0.1 * x])
    outs.append(near.evaluate(100 + 0.1 * i, np.eye(3), slot(lambda x: 2.5 + 0.1 * x), ZoneConfig(ego_front=FRONT, ego_rear=REAR, ego_half_width=1.1),
                              {1: LENS}))
  assert outs[-1]['left'].dist == pytest.approx(2.4 - 1.1)


def test_mirrored_right_side(make):
  _, outs = run(make, slot(right=-2.5), pictures=(('right', -2.5),))
  o = outs[-1]['right']
  assert o.valid and o.dist == pytest.approx(1.5) and (o.x_from, o.x_to) == (-1.0, 3.0)
  assert not outs[-1]['left'].valid and outs[-1]['left'].reason == 'noData'
  both = run(make, slot(2.5, -3.5), pictures=(('left', 2.5), ('right', -3.5)))[1][-1]
  assert both['left'].dist == pytest.approx(1.5) and both['right'].dist == pytest.approx(2.5) and both['left'].id != both['right'].id


@pytest.mark.parametrize('em,reason', [
  (slot(stations=(0.0, 1.0)), 'noStations'),                               # two stations beside us
  (slot(stations=(10.0, 20.0)), 'noStations'),                             # an edge far ahead says nothing beside us
  (slot(lambda x: np.where(x == 2.0, np.nan, 2.5), stations=(0.0, 2.0)), 'noStations'),
  (slot(lambda x: 2.5 + 0.25 * x), 'spread'),                              # 1 m over the body
  (slot(1.19), 'tooNear'),                                                   # 0.19 m
  (slot(0.0), 'tooNear'),                                                    # under our own car
  (slot(-2.5), 'tooNear'),                                                  # the left slot on the right of us
  (slot(7.01), 'tooFar'),                                                   # 6.01 m
  (slot(1.0e5), 'tooFar'),                                                  # a runaway line value
  (slot(var=0.09), 'noStations'),
])
def test_shape_rules(make, em, reason):
  _, outs = run(make, em)
  o = outs[-1]['left']
  assert (o.valid, o.reason, o.dist, o.sigma, o.x_from, o.x_to, o.age, o.id) == (False, reason, 0.0, 0.0, 0.0, 0.0, 0.0, 0)


def test_isolated_stations_do_not_count(make):
  em = slot()
  em.var['EL'] = np.where(np.isin(XS, [-1.0, 1.0, 3.0]), 0.01, 25.0)
  assert run(make, em)[1][-1]['left'].reason == 'noStations'


def test_held_for_half_a_second_and_started_again_after_every_break(make):
  near, outs = run(make, slot(), n=15)
  assert [o['left'].reason for o in outs[:5]] == ['hold'] * 5 and outs[7]['left'].valid       # 8 pictures from the 8th step
  assert outs[5]['left'].reason == 'support'
  near.evaluate(101.5, np.eye(3), slot(stations=(0.0, 1.0)), ZONE, {1: LENS})                # one failed step
  _, again = run(make, slot(), n=15, near=near, t0=101.6)
  assert [o['left'].reason for o in again[:5]] == ['hold'] * 5 and again[5]['left'].valid
  _, later = run(make, slot(), n=15, near=near, t0=110.0)                                          # a hole in time
  assert later[0]['left'].reason == 'hold'


def test_eight_pictures_of_the_last_three_seconds_must_show_an_edge_on_the_stretch(make):
  def support(pictures):
    near, _ = run(make, slot(), pictures=(), n=10, t0=99.0)          # the hold alone (noData without pictures)
    out = None
    for i in range(10):
      t = 100.0 + 0.1 * i
      near.add_picture(t, 1, pictures(i))
      out = near.evaluate(t, np.eye(3), slot(), ZONE, {1: LENS})
    return out['left']
  nothing = np.zeros((0, 2))
  assert support(lambda i: along(2.5) if i < 8 else nothing).valid
  seven = support(lambda i: along(2.5) if i < 7 else nothing)
  assert (seven.reason, seven.pictures) == ('support', 7)
  assert support(lambda i: along(2.74)).valid                                    # within 0.25 m
  assert support(lambda i: along(2.76)).reason == 'support'
  assert support(lambda i: along(2.5)[:1]).reason == 'support'                  # one point is not enough
  assert support(lambda i: along(2.5, 6.0, 9.0)).reason == 'support'            # the right offset, but not beside us


def test_old_support_expires_and_the_age_grows(make):
  near, outs = run(make, slot(), n=12)
  steps = []
  for i in range(1, 45):
    t = 101.1 + 0.1 * i
    near.add_picture(t, 1, np.zeros((0, 2)))                    # the camera looks and sees no edge
    steps.append(near.evaluate(t, np.eye(3), slot(), ZONE, {1: LENS})['left'])
  assert steps[9].valid and steps[9].age == pytest.approx(1.0)
  assert steps[-1].reason == 'support' and steps[-1].pictures < 8
  assert max(s.age for s in steps) < 3.0


def test_stored_points_stay_on_the_road_while_we_move(make):
  def pose(t):
    return np.array([[1.0, 0.0, 10.0 * (t - 100.0)], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
  near = make()
  for i in range(8):                                                             # seen 6 .. 16 m ahead at 10 m/s: beside us later
    t = 100.0 + 0.1 * i
    x = np.arange(6.0, 16.01, 0.5) - 10.0 * (t - 100.0)
    T = pose(t)
    near.add_picture(t, 1, np.c_[x, np.full(len(x), 2.5)] @ T[:2, :2].T + T[:2, 2])
  outs = []
  for i in range(8, 17):
    t = 100.0 + 0.1 * i
    near.add_picture(t, 1, np.zeros((0, 2)))
    outs.append(near.evaluate(t, pose(t), slot(), ZONE, {1: LENS})['left'])
  assert outs[-1].valid and outs[-1].pictures == 8


def test_no_data(make):
  near, _ = run(make, slot(), n=12)
  t = 101.2
  assert near.evaluate(t, None, slot(), ZONE, {1: LENS})['left'].reason == 'noData'
  assert near.evaluate(t, np.eye(3), None, ZONE, {1: LENS})['left'].reason == 'noData'
  assert near.evaluate(t, np.eye(3), slot(), ZONE, {})['left'].reason == 'noData'
  assert near.evaluate(102.0, np.eye(3), slot(), ZONE, {1: LENS})['left'].reason == 'noData'       # cameras silent for 0.9 s
  assert make().out['left'] == NE.NearEdgeOut() and NE.NearEdgeOut().reason == 'noData'


def test_the_id_changes_with_another_edge(make):
  near, outs = run(make, slot(2.5))
  first = outs[-1]['left'].id
  assert outs[-2]['left'].id == first
  _, jump = run(make, slot(4.0), pictures=(('left', 4.0),), near=near, t0=101.5)
  assert jump[-1]['left'].id not in (0, first)


@pytest.mark.parametrize('change', [dict(dist=float('nan')), dict(dist=-0.1), dict(dist=6.5), dict(sigma=float('inf')), dict(sigma=-1.0),
                                    dict(x_from=-2.0), dict(x_to=5.0), dict(age=-0.1), dict(x_from=2.0, x_to=1.0)])
def test_an_impossible_value_is_never_published(change):
  good = NE.NearEdgeOut(True, 'none', 'trackedEdge', 1, 9, 1.5, 0.15, -1.0, 3.0, 0.1)
  assert NE.sanitize(good, REAR, FRONT) is good
  bad = NE.sanitize(NE.replace(good, **change), REAR, FRONT)
  assert (bad.valid, bad.reason, bad.dist, bad.id) == (False, 'badValue', 0.0, 0)


def fed(make, both=(2.5, 3.5), n=15):
  """an edge state plus pictures that support BOTH offsets in `both`, so the slot can move between them without losing support."""
  near = make()
  pts = np.r_[along(both[0]), along(both[1])]

  def step(t, em):
    near.add_picture(t, 1, pts)
    return near.evaluate(t, np.eye(3), em, ZONE, {1: LENS})['left']
  out = [step(100.0 + 0.1 * i, slot(both[0])) for i in range(n)]
  assert out[-1].valid
  return step, out[-1], 100.0 + 0.1 * (n - 1)


def test_a_jump_of_more_than_0p8_m_is_another_edge_a_smaller_one_is_not(make):
  step, first, t = fed(make)
  jumped = step(t + 0.1, slot(3.5))
  assert jumped.valid and jumped.dist == pytest.approx(2.5) and jumped.id == first.id + 1
  step, first, t = fed(make, both=(2.5, 3.2))
  moved = step(t + 0.1, slot(3.2))
  assert moved.valid and moved.id == first.id


@pytest.mark.parametrize('silent,new', [(2, False), (6, True)])
def test_the_same_distance_after_more_than_a_second_without_a_value_is_another_edge(make, silent, new):
  step, first, t = fed(make)
  for i in range(1, silent + 1):
    assert not step(t + 0.1 * i, slot(stations=(0.0, 1.0))).valid
  back = [step(t + 0.1 * (silent + i), slot(2.5)) for i in range(1, 8)]
  got = next(o for o in back if o.valid)
  gap = 0.1 * (silent + 1 + back.index(got))
  assert (gap > 1.0) == new and (got.id != first.id) == new


def test_a_hole_in_time_starts_the_hold_again_although_the_support_is_still_there(make):
  step, _, t = fed(make)
  assert step(t + 0.3, slot(2.5)).valid
  o = step(t + 0.75, slot(2.5))                        # 0.45 s without an evaluation
  assert (o.valid, o.reason) == (False, 'hold')


def test_a_value_that_cannot_be_true_is_withheld_by_the_core_itself(make):
  _, outs = run(make, slot(), lens={1: 1.0e5, -1: LENS})           # an absurd lens height makes sigma absurd
  o = outs[-1]['left']
  assert (o.valid, o.reason, o.dist, o.sigma) == (False, 'badValue', 0.0, 0.0)


# ======================================================================== through the two cores
def camera(name, sd, group):
  """a wide pinhole camera LENS m up on side `sd`, looking sideways and 35 degrees down (0.3 .. 10 m out is in the picture)."""
  p = math.radians(35.0)
  f = np.array([0.0, sd * math.cos(p), -math.sin(p)])          # optical axis
  r = np.array([sd * 1.0, 0.0, 0.0])                           # image right
  d = np.cross(f, r)                                           # image down
  T = np.c_[np.column_stack([r, d, f]), [0.8, sd * 1.02, LENS]]
  K = np.array([[300.0, 0.0, 640.0], [0.0, 300.0, 500.0], [0.0, 0.0, 1.0]])
  n = T[:, :3].T @ np.array([0.0, 0.0, -1.0])
  return CameraCalib(name, K, T, 1280, 720, n, LENS, None, group=group)


def edge_line(cal, y, x0=-4.0, x1=7.0, kind=1):
  R, p = cal.T_cam_to_vehicle[:, :3], cal.T_cam_to_vehicle[:, 3]
  pts = []
  for x in np.arange(x0, x1 + 1e-9, 0.25):
    q = R.T @ (np.array([x, y, 0.0]) - p)
    if q[2] > 0.3:
      u, v = (cal.K @ (q / q[2]))[:2]
      if 0 <= u < 1280 and 272 <= v < 720:
        pts.append((u, v))
  assert len(pts) > 5
  return LaneLine(kind, 0.9, np.array(pts, float))


def config():
  c = TrackerConfig(frame_dt=None, plane_mode='calib')
  c.zone = ZoneConfig(ego_front=FRONT, ego_rear=REAR, ego_half_width=HW)
  return c


def scene(i, cams, offsets, kind=1):
  """cycle i: one picture per camera with an edge `offsets[side]` m from the body side (None: no line in the picture)."""
  t = 100.0 + 0.1 * i
  frames = []
  for k, (cal, sd) in enumerate(zip(cams, (1, -1), strict=True)):
    off = offsets.get(sd)
    lanes = [] if off is None else [edge_line(cal, sd * (HW + off), kind=kind)]
    frames.append(CameraFrame(cal.name, t - 0.02 + 0.005 * k, [], lanes))
  return t, Measurements(frames, None, {}), [EgoSample(t - 0.05, 0.0, 0.0), EgoSample(t, 0.0, 0.0)]


CAMS = [camera('l0', 1, 0), camera('r0', -1, 1)]


def steps(cls, offsets, n=20, kind=1):
  tr = cls(config(), CAMS)
  return tr, [tr.step(*scene(i, CAMS, offsets, kind)) for i in range(n)]


def test_core_publishes_both_sides_and_only_road_edges_count():
  _, outs = steps(PodTracker, {1: 1.5, -1: 2.6})
  o = outs[-1].near
  assert o['left'].valid and o['left'].dist == pytest.approx(1.5, abs=0.02)
  assert o['right'].valid and o['right'].dist == pytest.approx(2.6, abs=0.02)
  assert not any(v.valid for v in outs[3].near.values())
  _, outs = steps(PodTracker, {1: 1.5, -1: 2.6}, kind=0)          # painted lines
  assert all(not v.valid for out in outs for v in out.near.values())


def test_core_without_an_edge_in_the_pictures_is_not_known_never_zero():
  _, outs = steps(PodTracker, {1: None, -1: None})
  assert {(v.valid, v.reason, v.dist) for v in outs[-1].near.values()} == {(False, 'noStations', 0.0)}


def test_core_one_pod_and_a_removed_camera():
  tr = PodTracker(config(), CAMS[:1])
  out = None
  for i in range(20):
    t, meas, ego = scene(i, CAMS, {1: 1.5, -1: None})
    out = tr.step(t, Measurements(meas.frames[:1], None, {}), ego)
  assert out.near['left'].valid and out.near['right'].reason == 'noData'
  tr.remove_camera('l0')
  t = 102.0
  out = tr.step(t, Measurements([], None, {}), [EgoSample(t, 0.0, 0.0)])
  assert out.near['left'].reason == 'noData'


def test_the_signal_changes_no_zone_track_or_line():
  a = steps(PodTracker, {1: 0.5, -1: 0.5})[1]
  tr = PodTracker(config(), CAMS)
  tr.near.evaluate = lambda *args: tr.near.out                  # the signal switched off
  b = [tr.step(*scene(i, CAMS, {1: 0.5, -1: 0.5})) for i in range(20)]
  assert a[-1].near['left'].valid and not b[-1].near['left'].valid
  for x, y in zip(a, b, strict=True):
    assert x.zones == y.zones
    for p, q in zip(x.lanes + x.edges, y.lanes + y.edges, strict=True):
      np.testing.assert_array_equal(p.y, q.y)


def same(a, b):
  for side in ('left', 'right'):
    x, y = a[side], b[side]
    assert (x.valid, x.reason, x.source, x.id, x.pictures) == (y.valid, y.reason, y.source, y.id, y.pictures), side
    np.testing.assert_allclose([x.dist, x.sigma, x.x_from, x.x_to, x.age], [y.dist, y.sigma, y.x_from, y.x_to, y.age], rtol=1e-9, atol=1e-9)


@needs_native
@pytest.mark.parametrize('offsets', [{1: 1.5, -1: 2.6}, {1: 0.4, -1: None}, {1: 7.0, -1: 0.4}])
def test_native_parity_cycle_path(offsets):
  py, nat = steps(PodTracker, offsets, n=25)[1], steps(N.NativePodTracker, offsets, n=25)[1]
  for p, q in zip(py, nat, strict=True):
    same(p.near, q.near)


@needs_native
def test_native_parity_per_frame_path_with_a_late_frame():
  def drive(cls):
    tr, got = cls(config(), CAMS), []
    frames = []
    for i in range(30):
      _, meas, ego = scene(i, CAMS, {1: 1.5, -1: 2.6})
      frames += [(f, ego) for f in meas.frames]
    frames[20], frames[21] = frames[21], frames[20]                  # out of order: applied by replay
    for f, ego in frames:
      tr.add_ego(ego)
      tr.frame(f, now=f.t + 0.02)
      tr.tick(f.t + 0.02)
      out = tr.snapshot()
      if out is not None:
        got.append(out.near)
    return tr, got
  py, a = drive(PodTracker)
  nat, b = drive(N.NativePodTracker)
  assert py.oos_frames == nat.oos_frames > 0 and len(a) == len(b)
  assert a[-1]['left'].valid and a[-1]['right'].valid
  for x, y in zip(a, b, strict=True):
    same(x, y)


@needs_native
def test_native_parity_on_the_parity_fixture():
  F = TP.load_fixture()
  cams = TP.make_calibs(F)
  valid, total, seq, py, nat, fed = 0, 0, None, None, None, -np.inf
  for ci in range(len(F['c_t'])):
    if int(F['c_seq'][ci]) != seq:
      seq, fed = int(F['c_seq'][ci]), -np.inf
      py, nat = PodTracker(TP.research_config(), cams), N.NativePodTracker(TP.research_config(), cams)
    t = float(F['c_t'][ci])
    ego = TP.ego_samples(F, seq, fed, t + 0.15)
    fed = max([fed] + [s.t for s in ego])
    a, b = py.step(t, TP.cycle_measurements(F, ci), ego), nat.step(t, TP.cycle_measurements(F, ci), ego)
    same(a.near, b.near)
    total += 1
    valid += a.near['left'].valid
  assert total > 200
  print('fixture: valid left in', valid, 'of', total)


# ======================================================================== the daemon's message
def published(near_of, zones=None):
  """the message a warmed-up daemon builds when its core reports `near_of` (side -> NearEdgeOut)."""
  from openpilot.starpilot.sidepod.tests import test_podtrackd_daemon as TD
  from openpilot.starpilot.sidepod.tests import test_podtrackd_util as U

  class Core(U.FakeCore):
    def step(self, t, meas, ego):
      out = super().step(t, meas, ego)
      out.near = near_of
      return out

  def factory(config, calibs, which=None):
    return Core(config, calibs, zones=zones), 'python'
  d = U.new_daemon(core_factory=factory)
  t = TD.warm(d)
  return d.build(t).podTracks


def test_message_carries_the_values_and_an_old_or_empty_message_reads_not_known():
  from openpilot.cereal import messaging
  empty = messaging.new_message('podTracks').podTracks
  assert (empty.nearEdgeLeft.valid, str(empty.nearEdgeLeft.reason), str(empty.nearEdgeLeft.source)) == (False, 'noData', 'none')
  p = published({'left': NE.NearEdgeOut(True, 'none', 'trackedEdge', 5, 12, 1.5, 0.2, -1.0, 3.0, 0.1),
                 'right': NE.NearEdgeOut(False, 'spread', 'none')})
  o = p.nearEdgeLeft
  assert (o.valid, str(o.reason), str(o.source), o.id, o.pictures) == (True, 'none', 'trackedEdge', 5, 12)
  np.testing.assert_allclose([o.dist, o.sigma, o.xFrom, o.xTo], [1.5, 0.2, -1.0, 3.0], rtol=1e-6)
  assert o.age >= 0.1 - 1e-6
  r = p.nearEdgeRight
  assert (r.valid, str(r.reason), r.dist, r.xFrom, r.id) == (False, 'spread', 0.0, 0.0, 0)


def test_message_withholds_an_impossible_value_and_a_core_without_the_signal_reads_not_known():
  p = published({'left': NE.NearEdgeOut(True, 'none', 'trackedEdge', 5, 12, float('nan'), 0.2, -1.0, 3.0, 0.1)})
  assert (p.nearEdgeLeft.valid, str(p.nearEdgeLeft.reason), p.nearEdgeLeft.dist) == (False, 'badValue', 0.0)
  assert (p.nearEdgeRight.valid, str(p.nearEdgeRight.reason)) == (False, 'noData')
  p = published({})
  assert (p.nearEdgeLeft.valid, str(p.nearEdgeLeft.reason)) == (False, 'noData')


def test_the_message_zone_does_not_depend_on_the_edge():
  near = NE.NearEdgeOut(True, 'none', 'trackedEdge', 5, 12, 0.3, 0.2, -1.0, 3.0, 0.1)
  a, b = published({'left': near, 'right': near}), published({})
  assert (str(a.left.state), str(a.right.state)) == (str(b.left.state), str(b.right.state)) == ('free', 'free')


@needs_native
def test_native_parity_a_camera_change_forgets_the_pictures_and_the_hold():
  def drive(cls):
    tr, got = cls(config(), CAMS), []
    for i in range(30):
      if i == 20:
        tr.remove_camera('l0')                  # the pod was re-seated: what the old mounting saw no longer counts
        tr.set_camera(CAMS[0])
      got.append(tr.step(*scene(i, CAMS, {1: 1.5, -1: 2.6})).near)
    return got
  a, b = drive(PodTracker), drive(N.NativePodTracker)
  assert a[19]['left'].valid and not any(o['left'].valid for o in a[20:25]) and a[-1]['left'].valid
  for x, y in zip(a, b, strict=True):
    same(x, y)


# ======================================================================== a failure of the signal never reaches anything else
def poisoned():
  """core outputs that cannot be published: each makes the filling of the message fail."""
  good = NE.NearEdgeOut(True, 'none', 'trackedEdge', 5, 12, 1.5, 0.2, -1.0, 3.0, 0.1)
  return [NE.replace(good, dist=None), NE.replace(good, id=-1), NE.replace(good, pictures=70000),
          NE.replace(good, valid=False, reason='noSuchWord'), object()]


def rest(p):
  """everything of the message that the near-edge signal must not touch."""
  d = p.to_dict()
  assert {'left', 'right', 'nearEdgeLeft', 'nearEdgeRight'} <= set(d)
  for k in ('cycleMs', 'processMsP50', 'processMsP99', 'calibrationTimeNs'):     # clock readings: differ between any two runs
    d['health'].pop(k)
  return repr({k: v for k, v in d.items() if not k.startswith('nearEdge')})       # as text: stations without a line are NaN


@pytest.mark.parametrize('sides', [('left',), ('right',), ('left', 'right')])
@pytest.mark.parametrize('k', range(5))
def test_a_failure_while_filling_one_side_withholds_only_that_side(sides, k):
  good = NE.NearEdgeOut(True, 'none', 'trackedEdge', 5, 12, 1.5, 0.2, -1.0, 3.0, 0.1)
  zones = {'left': 'occupied', 'right': 'free'}
  near = {s: poisoned()[k] if s in sides else good for s in ('left', 'right')}
  p, want = published(near, zones), published({'left': good, 'right': good}, zones)
  unchanged = rest(p) == rest(want)
  assert unchanged and (str(p.left.state), str(p.right.state)) == ('occupied', 'free')
  for side, o in (('left', p.nearEdgeLeft), ('right', p.nearEdgeRight)):
    if side in sides:
      assert (o.valid, str(o.reason), str(o.source), o.dist, o.sigma, o.xFrom, o.xTo, o.age, o.id, o.pictures) == \
             (False, 'badValue', 'none', 0.0, 0.0, 0.0, 0.0, 0.0, 0, 0)
    else:
      assert o.valid and o.dist == pytest.approx(1.5)


def test_a_withheld_value_is_logged_once_per_interval(monkeypatch):
  from openpilot.starpilot.sidepod.podlog import log as podlog_module
  from openpilot.starpilot.sidepod.tests import test_podtrackd_util as U
  lines, now = [], [10**12]
  monkeypatch.setattr(podlog_module.podlog, 'warning', lines.append)
  d = U.new_daemon()
  d.clock = lambda: now[0]
  for _ in range(50):
    d._note_near('left')
  now[0] += 61 * 10**9
  d._note_near('right')
  assert len(lines) == 2 and d.near_errors == 51


@pytest.mark.parametrize('broken', [('left',), ('right',), ('left', 'right'), ('evaluate',), ('add_picture',)])
def test_a_failure_inside_the_python_core_leaves_zones_tracks_and_lines(monkeypatch, broken):
  want = steps(PodTracker, {1: 1.5, -1: 2.6})[1]
  orig = NE.NearEdges._side

  def boom(*args, **kwargs):
    raise ZeroDivisionError('injected')

  def side(self, t, Tend, em, zone, lens_h, sd, key):
    if ('left' if sd > 0 else 'right') in broken:
      boom()
    return orig(self, t, Tend, em, zone, lens_h, sd, key)
  monkeypatch.setattr(NE.NearEdges, '_side', side)
  for name in ('evaluate', 'add_picture'):
    if name in broken:
      monkeypatch.setattr(NE.NearEdges, name, boom)
  got = steps(PodTracker, {1: 1.5, -1: 2.6})[1]
  for x, y in zip(want, got, strict=True):
    assert x.zones == y.zones and x.tracks == y.tracks
    for p, q in zip(x.lanes + x.edges, y.lanes + y.edges, strict=True):
      np.testing.assert_array_equal(p.y, q.y)
  for name in ('left', 'right'):
    if name in broken or 'evaluate' in broken:
      assert (got[-1].near[name].valid, got[-1].near[name].reason) == (False, 'badValue')
    elif 'add_picture' not in broken:
      assert got[-1].near[name].valid


@needs_native
@pytest.mark.parametrize('broken', [(0,), (1,), (0, 1)])
def test_a_value_the_binding_cannot_read_withholds_only_that_side(monkeypatch, broken):
  offsets = {1: 1.5, -1: 7.5}                                    # left publishes code 'none', right code 'tooFar'
  want = steps(N.NativePodTracker, offsets)[1]
  assert want[-1].near['left'].reason == 'none' and want[-1].near['right'].reason == 'tooFar'
  codes = [NE.REASONS.index('none'), NE.REASONS.index('tooFar')]

  class Table:
    def __getitem__(self, i):
      if i in [codes[k] for k in broken]:
        raise IndexError('injected')
      return NE.REASONS[i]
  monkeypatch.setattr(N, 'NEAR_REASONS', Table())
  got = steps(N.NativePodTracker, offsets)[1]
  for x, y in zip(want, got, strict=True):
    assert x.zones == y.zones and x.tracks == y.tracks
    for p, q in zip(x.lanes + x.edges, y.lanes + y.edges, strict=True):
      np.testing.assert_array_equal(p.y, q.y)
  for k, name in enumerate(('left', 'right')):
    assert got[-1].near[name].reason == ('badValue' if k in broken else want[-1].near[name].reason)
