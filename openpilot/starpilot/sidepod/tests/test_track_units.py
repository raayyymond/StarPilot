"""Unit tests of the geometry helpers, the ego integration, the zone rule and the lane state of the extracted tracker."""
# ruff: noqa: C408  (dict(...) calls kept as in the research code)
import math

import numpy as np

from openpilot.starpilot.sidepod.track import CameraCalib, EgoSample, Measurements, PodTracker, TrackerConfig, kp_box
from openpilot.starpilot.sidepod.track.ego import EgoTrack
from openpilot.starpilot.sidepod.track.geometry import overlap_axis_rect, point_state, rect_corners, rect_gap, rect_state, wrap
from openpilot.starpilot.sidepod.track.lanes import KEYS, NOMINAL, LaneMapState, MapR
from openpilot.starpilot.sidepod.track.zone import Z_TABLE, SideZone, ZoneConfig, p_overlap


def test_wrap():
  assert abs(wrap(3 * math.pi) - math.pi) < 1e-12 or abs(wrap(3 * math.pi) + math.pi) < 1e-12
  assert abs(wrap(0.3 + 2 * math.pi) - 0.3) < 1e-12


def test_rect_corners_orientation():
  c = rect_corners(np.array([10.0, 2.0]), 0.0, 2.0, 4.0)       # width 2, length 4, heading +x
  assert np.allclose(c, [[12, 3], [12, 1], [8, 1], [8, 3]])     # FL FR RR RL
  c = rect_corners(np.array([0.0, 0.0]), math.pi / 2, 2.0, 4.0)  # heading +y
  assert np.allclose(c[0], [-1, 2], atol=1e-12)


def test_rect_gap():
  d, q = rect_gap(np.array([10.0, 0.0]), 0.0, 2.0, 4.0)
  assert abs(d - 8.0) < 1e-12 and np.allclose(q, [8.0, 0.0])
  d, q = rect_gap(np.array([0.5, 0.2]), 0.0, 2.0, 4.0)           # origin inside: the nearest point is the origin itself
  assert d == 0.0 and np.allclose(q, [0.0, 0.0])
  d, q = rect_gap(np.array([5.0, 5.0]), math.pi / 2, 2.0, 4.0)    # long axis along y: x half-extent 1, y half-extent 2
  assert abs(d - math.hypot(4.0, 3.0)) < 1e-12


def test_overlap_axis_rect():
  zone = (-3.0, 2.6, 1.5, 4.0)
  inside = rect_corners(np.array([0.0, 2.5]), 0.1, 1.9, 4.6)
  assert overlap_axis_rect(inside, *zone)
  far = rect_corners(np.array([20.0, 2.5]), 0.0, 1.9, 4.6)
  assert not overlap_axis_rect(far, *zone)
  touching_corner = rect_corners(np.array([5.0, 0.0]), math.pi / 4, 1.0, 1.0)
  assert not overlap_axis_rect(touching_corner, *zone)


def test_rect_state_and_point_state():
  o = dict(cls=0, x=np.array([10.0, 0.0, 5.0, 0.0]), yaw=None, rect=None)
  s, has = rect_state(o)
  assert not has and abs(s[2]) < 1e-12
  s, hd = point_state(o)
  assert hd and abs(s[2]) < 1e-12 and s[3] > 3.0           # heading from the velocity above 2 m/s, class-median length
  o['rect'] = np.array([11.0, 1.0, 0.3, 4.4, 1.8, 0.0, 6.0])
  s, has = rect_state(o)
  assert has and np.allclose(s, [11.0, 1.0, 0.3, 4.4, 1.8])


def test_zone_table_is_the_research_stream():
  assert np.array_equal(Z_TABLE, np.random.default_rng(0).normal(size=(48, 3)))


def test_zone_geometry():
  z = ZoneConfig()
  assert z.bsz(1) == (-5.6, 2.6, (1.5, 4.0))
  x0, x1, (y0, y1) = z.bsz(-1)
  assert (x0, x1, y0, y1) == (-5.6, 2.6, -4.0, -1.5)


def test_p_overlap_limits():
  zone = (-5.6, 2.6, 1.5, 4.0)
  car = dict(id=1, cls=0, x=np.array([-1.0, 2.8, 0.0, 0.0]), yaw=0.0, rect=np.array([-1.0, 2.8, 0.0, 4.5, 1.8, 0.0, 0.0]),
             rect_P=np.diag([0.01, 0.01, 1e-4]), P2=np.eye(2) * 0.01, p_exist=1.0)
  assert p_overlap(car, zone, 1.0) == 1.0
  car['rect'] = np.array([-1.0, 12.0, 0.0, 4.5, 1.8, 0.0, 0.0])
  assert p_overlap(car, zone, 1.0) == 0.0


def test_zone_hold_and_warmup():
  zs = SideZone(1, ZoneConfig())
  car_in = [dict(id=1, cls=0, x=np.array([-1.0, 2.8, 0.0, 0.0]), yaw=0.0, rect=np.array([-1.0, 2.8, 0.0, 4.5, 1.8, 0.0, 0.0]),
                 rect_P=np.diag([0.01, 0.01, 1e-4]), P2=np.eye(2) * 0.01, p_exist=1.0)]
  r = zs.update(0.2, 0.0, car_in)
  assert r['state'] == 'unknown' and r['unknown_reason'] == 'warmup'
  r = zs.update(1.0, 0.0, car_in)
  assert r['state'] == 'occupied'
  assert zs.update(1.3, 0.0, [])['state'] == 'occupied'           # held 0.3 s
  assert zs.update(1.4, 0.0, [])['state'] == 'free'
  assert zs.update(1.5, 0.0, [], unknown_reason='pod_stale')['state'] == 'unknown'


def test_kp_box():
  kp = np.array([[100.0, 300, 1], [200, 300, 1], [200, 250, 1], [100, 250, 1], [150, 275, 1]])
  b = kp_box(kp)
  assert b == [100.0, 250.0 - 0.6 * 100.0, 200.0, 300.0]
  b = kp_box(np.array([[-5.0, 10, 1], [1400.0, 800, 1]] * 2 + [[0, 0, 1]]))
  assert b[0] == 0.0 and b[2] == 1279.0 and b[3] == 719.0


def test_ego_dead_reckoning_arc():
  e = EgoTrack()
  v, w = 10.0, 0.2
  e.add([EgoSample(0.01 * i, speed=v, yaw_rate=w) for i in range(201)])        # 2 s at 100 Hz
  m = e.motion(0.0, 2.0)
  assert abs(m.dpsi - w * 2.0) < 1e-9
  s, dpsi = v * 2.0, w * 2.0                       # kalman.EgoMotion.from_can_imu: the path length along the mid-heading
  assert abs(m.dx - s * math.cos(dpsi / 2)) < 1e-6 and abs(m.dy - s * math.sin(dpsi / 2)) < 1e-6
  T = e.T(2.0)
  assert abs(math.atan2(T[1, 0], T[0, 0]) - w * 2.0) < 1e-9


def test_ego_pose_path_matches_interpolation():
  e = EgoTrack()
  e.add([EgoSample(t, pose=(5.0 * t, 0.0, 0.1 * t)) for t in (0.0, 0.1, 0.2, 0.3)])
  T = e.T(0.15)
  assert np.allclose(T[:2, 2], [0.75, 0.0]) and abs(math.atan2(T[1, 0], T[0, 0]) - 0.015) < 1e-12
  m = e.motion(0.1, 0.2)
  assert abs(m.dpsi - 0.01) < 1e-12 and abs(m.dt - 0.1) < 1e-12


def test_lane_map_state_equals_mapr_legacy():
  rng = np.random.default_rng(3)
  a = LaneMapState()
  b = MapR(KEYS, NOMINAL, confirm=0, q_miss=0.0, lane_change=False, spacing=4.0, carry='linear')
  for _ in range(15):
    mv = (float(rng.uniform(0.5, 2.0)), float(rng.normal(0, 0.05)), float(rng.normal(0, 0.01)))
    a.predict(*mv)
    b.predict(*mv)
    for key, y0 in (('L1', 1.7), ('R1', -1.7), ('L2', 5.0)):
      xs = np.arange(-8.0, 12.0, 2.0)
      ys = y0 + rng.normal(0, 0.05, len(xs))
      sg = np.full(len(xs), 0.15)
      assert a.update(key, xs, ys, sg) == b.update(key, xs, ys, sg)
    b.end_frame(None)
  for k in KEYS:
    assert np.allclose(a.y[k], b.y[k]) and np.allclose(a.var[k], b.var[k])


def test_calib_derived_plane():
  # camera 1.5 m above ground at the vehicle origin, looking forward (x), slightly down
  R = np.array([[0, 0, 1.0], [-1, 0, 0], [0, -1, 0]])        # camera x right -> vehicle -y, y down -> -z, z forward -> +x
  c = CameraCalib('t', np.array([[600.0, 0, 640], [0, 600, 360], [0, 0, 1]]), np.c_[R, [0.0, 0.0, 1.5]])
  assert abs(c.plane_h - 1.5) < 1e-12
  assert np.allclose(c.plane_n, [0, 1, 0])                    # down in the camera frame (y down)


def test_empty_step_is_unknown_not_crash():
  c = CameraCalib('t', np.array([[600.0, 0, 640], [0, 600, 360], [0, 0, 1]]), np.c_[np.eye(3), [0.0, 0.0, 1.5]])
  tr = PodTracker(TrackerConfig(), [c])
  out = tr.step(1.0, Measurements(), [])
  assert out.tracks == [] and out.zones['left'].state == 'unknown' and out.zones['right'].state == 'unknown'
  out = tr.step(1.1, Measurements(), [EgoSample(1.0, speed=0.0), EgoSample(1.1, speed=0.0)])
  assert out.health.n_frames == 0


def test_box_velocity_weight_is_half_for_any_gap():
  """docs/POD_TRACKER_TIMING.md B: the image-box velocity is blended 0.5 / 0.5 at every hit of the same camera, whatever the gap (0.05 .. 0.3 s)."""
  from openpilot.starpilot.sidepod.track.kalman import EgoMotion
  from openpilot.starpilot.sidepod.track.tracker import Tracker

  def meas(box):
    z = np.array([20.0, 3.0])
    return dict(zv=z, Rv=np.eye(2) * 0.1, hb=np.zeros(2), Rtot=np.eye(2) * 0.1, score=0.9, cls=0, box=list(box), cam="c", kind="rect", yaw_v=None)

  for gap in (0.05, 0.1, 0.2, 0.3):
    tk = Tracker()
    t = 1.0
    tk.predict(t, EgoMotion(0.0, 0.0, 0.0, 0.0, speed=0.0, yaw_rate=0.0))
    tk.update([meas([100, 100, 200, 200])], "c")
    boxes = [[100, 100, 200, 200], [110, 100, 210, 200], [130, 100, 230, 200]]
    for i, b in enumerate(boxes[1:], 1):
      t += 0.1 if i == 1 else gap
      tk.predict(t, EgoMotion(0.1 if i == 1 else gap, 0.0, 0.0, 0.0, speed=0.0, yaw_rate=0.0))
      tk.update([meas(b)], "c")
    old_v = 10.0 / 0.1            # first difference (no previous velocity: taken as is)
    new_v = 20.0 / gap
    got = tk.tracks[0].boxes["c"][2][0]
    assert abs(got - (0.5 * new_v + 0.5 * old_v)) < 1e-9, (gap, got)


def _two_duplicates(groups):
  """two tracks that agree exactly, both last updated by camera 'a' (never updated by the same image)."""
  from openpilot.starpilot.sidepod.track.kalman import EgoMotion
  from openpilot.starpilot.sidepod.track.tracker import Params, Track, Tracker
  tk = Tracker()
  tk.groups = groups
  tk.predict(1.0, EgoMotion(0.0, 0.0, 0.0, 0.0, speed=0.0, yaw_rate=0.0))
  m = dict(zv=np.array([6.0, 3.0]), Rv=np.eye(2) * 0.1, hb=np.zeros(2), Rtot=np.eye(2) * 0.1, score=0.9, cls=0, box=[1, 1, 2, 2], cam="a", kind="rect",
           yaw_v=None)
  tk.tracks = [Track(1, m, 1.0, np.zeros(2), Params()), Track(2, m, 1.0, np.zeros(2), Params())]
  return tk


def test_merge_is_examined_only_by_images_of_the_group_of_the_pair():
  """docs/POD_TRACKER_TIMING.md D: an image of a group that observes neither track neither starts, completes nor breaks a merge hold."""
  tk = _two_duplicates({"a": 0, "b": 1})
  tk._merge("b")
  assert all(not t.merge_t for t in tk.tracks)                       # no start from the other pod's image
  tk._merge("a")
  assert tk.tracks[0].merge_t == {2: 1.0}                            # the pod that observes them starts the hold
  tk.t = 1.05
  tk._merge("b")
  assert len(tk.tracks) == 2                                          # and the other pod cannot complete it ...
  tk._merge("a")
  assert len(tk.tracks) == 1                                          # ... its own image does
  # one group (research, replay): every image examines every pair, as before
  tk = _two_duplicates({"a": 0, "b": 0})
  tk._merge("b")
  assert tk.tracks[0].merge_t == {2: 1.0}
  tk.t = 1.05
  tk._merge("b")
  assert len(tk.tracks) == 1
  tk = _two_duplicates({})
  tk._merge("zz")
  assert tk.tracks[0].merge_t == {2: 1.0}


def test_a_merge_keeps_the_newer_last_seen_time():
  """the zone counts "unseen" from the last detection: the older track that survives a merge takes the newer sighting over."""
  tk = _two_duplicates({})
  keep, gone = tk.tracks
  gone.t_first, gone.t_update = 1.05, 1.9                           # the younger track was seen last
  keep.t_update = 1.2
  tk._merge("a")
  tk.t = 1.05
  tk._merge("a")
  assert tk.tracks == [keep] and keep.t_merged == 1.9 and keep.t_update == 1.2
