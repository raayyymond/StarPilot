"""Tests of the fixes F1-F10 of the independent review of the reference tracker (e2e-review/trk-ref-review/REVIEW.md), and one test for
every rule that review broke without any test noticing."""
import math

import numpy as np
import pytest

from openpilot.starpilot.sidepod import ownmask as OM
from openpilot.starpilot.sidepod.track.world import NearEdge, Picture, WorldConfig
from openpilot.starpilot.sidepod.track.world import filters as F
from openpilot.starpilot.sidepod.track.world.tracker import OWN, PARTIAL, Track
from openpilot.starpilot.sidepod.track.world.zone import SideZone, ZoneTrack, cells
from openpilot.starpilot.sidepod.track.zone import ZoneConfig
from openpilot.starpilot.sidepod.tests.world_util import LENS, ZCFG, World, box, moving, open_rays, standing, view_fn

ON = WorldConfig(no_lane=True)


def slot(dist, sigma=0.05, valid=True):
  return NearEdge(valid, dist, sigma, -1.0, 3.7, 0.0, source="slot")


def state(a):
  return (a.state, a.cause)


def beside(T=2.0, v=0.0, cfg=None, x=1.0, y=3.2):
  """a world with one car standing beside us, confirmed and held."""
  w = World(v=v, cfg=cfg)
  w.run(T, {"a": standing(x, y)})
  assert w.trk.answers["left"].state == "occupied" and w.trk.zones["left"].latch
  return w


def inject(w, x, y, cam="front", score=0.9):
  """a confirmed track made directly from one box."""
  pic = w.picture(w.t, cam, {"a": standing(x, y)}, a=dict(score=score))
  O = np.array(pic.origin) + np.array(w.pose(w.t)[:2])
  boxes = w.trk._boxes(pic, 0.0)
  w.trk.t = w.t
  w.trk.pose = pic.pose
  w.trk._birth(boxes[0], pic, O, 0.0)
  k = w.trk.tracks[-1]
  k.conf, k.l = True, 4.0
  return k


# ------------------------------------------------------------ F1: still detected, centre on our body
@pytest.mark.parametrize("rays", [False, True], ids=["no open road seen", "open road seen"])
def test_f1_car_with_its_centre_on_our_body_keeps_its_hold(rays):
  w = beside()
  out = w.run(20.0, {"a": standing(1.0, 3.2)}, a=dict(own=PARTIAL), rays=rays)
  assert {a.state for _, a in out} == {"occupied"}
  assert {tv.id for tv in w.trk.publish()} >= set(w.trk.published["left"].ids) != set()


def test_f1_released_once_the_partial_boxes_stop():
  w = beside()
  w.run(3.0, {"a": standing(1.0, 3.2)}, a=dict(own=PARTIAL))
  assert w.run(2.0, {}, rays=True)[-1][1].state == "free"


def test_f1_partial_box_never_latches_an_unknown_vehicle():
  w = World(v=0.0)
  out = w.run(3.0, {"a": standing(1.0, 3.2)}, a=dict(own=PARTIAL))
  assert not w.trk.tracks and not w.trk.zones["left"].latch and all(a.state != "occupied" for _, a in out)


# ------------------------------------------------------------ F2: time
def test_f2_one_picture_far_ahead_does_not_stop_the_tracker():
  w = beside(T=1.0)
  assert not w.trk.frame(w.picture(6.0, "front", {}))
  got = [w.trk.frame(w.picture(1.0 + 0.05 * i, "rear", {"a": standing(1.0, 3.2)})) for i in range(20)]
  assert all(got) and "restart" not in w.trk.stats


def test_f2_clock_stepped_back_is_running_again_within_a_second():
  w = beside(T=3.0)
  got = [w.trk.frame(w.picture(2.0 + 0.05 * i, "rear", {"a": standing(1.0, 3.2)})) for i in range(30)]
  assert got[-1] and got.index(True) * 0.05 <= 1.0 and w.trk.stats["restart"] == 1
  assert w.trk.answers["left"].state == "occupied"              # the hold survives the restart


def test_f2_a_real_gap_restarts_on_the_second_picture():
  w = beside(T=1.0)
  got = [w.trk.frame(w.picture(9.0 + 0.05 * i, "rear", {})) for i in range(3)]
  assert got == [False, True, True] and not w.trk.tracks and w.trk.stats["restart"] == 1
  assert state(w.trk.answers["left"]) == ("unknown", "warmup")


def test_f2_future_picture_against_the_arrival_time():
  w = World()
  assert not w.trk.frame(w.picture(1.0, "front", {}), now=0.9) and w.trk.t is None
  assert w.trk.frame(w.picture(1.0, "front", {}), now=1.0)
  assert not w.trk.frame(w.picture(float("nan"), "front", {}))


def test_f2_reset_forgets_everything_but_the_numbers():
  w = beside()
  nid = w.trk.next_id
  w.trk.reset()
  assert not w.trk.tracks and w.trk.t is None and not w.trk.zones["left"].latch and w.trk.next_id == nid and w.trk.publish() == []


# ------------------------------------------------------------ F3: two pods
def test_f3_the_other_pods_pictures_do_not_wipe_an_edge():
  w = World(v=5.0, sides=("left", "right"), cfg=ON)
  answers, valid = [], []
  for i in range(160):
    s = "left" if i % 2 else "right"
    view = "front" if i % 4 < 2 else "rear"
    lx, ly, _ = LENS[(s, view)]
    t = i * 0.0125
    w.trk.frame(Picture(t, (s, view), (lx, ly), w.pose(t), 5.0, [], view_fn((s, view)), open_rays((s, view)), None, {s: slot(1.2)}))
    if i > 100:
      answers.append(state(w.trk.answers["left"]))
      valid.append(w.trk.edges["left"].valid and w.trk.edges["right"].valid)
  assert set(answers) == {("occupied", "noLane")} and all(valid)


def test_f3_an_edge_with_no_news_ages_out():
  w = World(v=5.0, cfg=ON)
  w.run(1.0, {}, edges={"left": slot(1.2)})
  w.run(0.1, {})
  assert w.trk.edges["left"].valid and w.trk.edges["left"].age > 0.05
  w.run(0.3, {})
  assert not w.trk.edges["left"].valid


# ------------------------------------------------------------ F4: held vehicles are published
def test_f4_held_car_is_published_as_coasting():
  w = beside()
  for _ in range(60):
    w.run(0.1, {})
    out = {tv.id: tv for tv in w.trk.publish()}
    ids = w.trk.published["left"].ids
    assert ids and set(ids) <= set(out) and all(out[i].state == "coasting" for i in ids if out[i].seen_by == ())
  assert w.trk.published["left"].cause == "hold"


def test_f4_held_car_whose_track_is_gone_is_still_published():
  w = beside()
  w.trk.tracks[0].xS[:] = np.nan
  w.run(0.3, {})
  (tv,) = w.trk.publish()
  assert not w.trk.tracks and tv.state == "coasting" and (tv.id,) == w.trk.published["left"].ids and abs(tv.y - 3.2) < 0.5


# ------------------------------------------------------------ F5: noLane
def test_f5_no_lane_is_off_by_default():
  w = World(v=5.0)
  out = w.run(3.0, {}, rays=True, edges={"left": slot(0.7)})
  assert all(a.cause != "noLane" for _, a in out) and w.trk.edges["left"].valid


@pytest.mark.parametrize("dist,sigma,T,want", [(0.7, 0.05, 0.5, False), (0.7, 0.05, 1.3, True), (2.0, 0.6, 2.0, False), (1.9, 0.11, 2.0, False),
                                              (1.9, 0.09, 2.0, True)])
def test_f5_switched_on_needs_two_sigma_and_one_second(dist, sigma, T, want):
  w = World(v=5.0, cfg=ON)
  out = w.run(T, {}, rays=True, edges={"left": slot(dist, sigma)})
  assert any(a.cause == "noLane" for _, a in out) == want


def test_f5_a_short_drop_restarts_the_second():
  z = SideZone(1, ZCFG, ON)
  t, hits = 0.0, []
  for i in range(60):
    hits.append(z.step(t, [], slot(0.7) if i % 8 else slot(0.7, valid=False)).cause == "noLane")
    t += 0.1
  assert not any(hits)


def near_row_view(z, t):
  """rays that stop just behind the nearest row of cells."""
  d = z.cells[z.cells[:, 1] < 0.93 + 1.0] - np.array([2.5, 0.93])
  z.add_view(t, (2.5, 0.93), np.arctan2(d[:, 1], d[:, 0]), np.hypot(d[:, 0], d[:, 1]) + 0.35)


@pytest.mark.parametrize("on", [False, True])
def test_f5_a_false_edge_never_releases_a_held_car(on):
  z = SideZone(1, ZCFG, WorldConfig(no_lane=on))
  z.t0 = -10.0
  z.step(0.0, [ZoneTrack(1, 0, 1.0, 2.8, 0.0, 4.6, 1.85, np.eye(3) * 0.01, 0.0)])
  for i in range(1, 80):
    near_row_view(z, 0.1 * i)
    a = z.step(0.1 * i, [], slot(0.9, 0.0))      # everything behind the near row is "behind the edge"
    assert z.latch and a.state == "occupied", i


# ------------------------------------------------------------ F6: bounded memory
def test_f6_pair_maps_hold_live_ids_only():
  w = World(v=0.0)
  lead = inject(w, 12.0, 4.0)
  biggest = 0
  for i in range(1000):                          # a thousand numbers come and go beside one that stays
    k = inject(w, 4.0 + (i % 5), 9.0 + (i % 3))
    for name in ("ov", "twin", "distinct"):
      getattr(lead, name)[k.id] = 1
    k.l = -10.0
    w.run(0.025, {"a": standing(12.0, 4.0)})
    live = {t.id for t in w.trk.tracks}
    assert lead.id in live and set(lead.ov) <= live and set(lead.twin) <= live and set(lead.distinct) <= live
    biggest = max(biggest, len(lead.ov), len(lead.twin), len(lead.distinct), len(w.trk.tracks))
  assert w.trk.next_id > 1000 and biggest < 10


def test_f6_exclusion_timer_is_cleared_when_the_pair_moves_apart():
  w = World(v=0.0)
  a, b = inject(w, 5.0, 4.0), inject(w, 7.0, 4.0)
  w.trk._exclude()
  assert a.ov or b.ov
  b.xS[:2] += [20.0, 0.0]
  b.xM[:2] += [20.0, 0.0]
  w.trk._exclude()
  assert not a.ov and not b.ov


# ------------------------------------------------------------ F7: reference time, car, cameras, probability
def test_f7_zone_answer_is_for_the_reference_time():
  w = World(v=10.0)
  f = moving(-22.0, 3.2, 20.0)
  t = 0.0
  while f(t)[0] - 10.0 * t + 2.3 < ZCFG.ego_rear - 3.0 - 1.2:          # nose still 1.2 m behind the zone
    w.run(0.025, {"a": f}, rays=True)
    t = w.t
  assert w.trk.answers["left"].state != "occupied"
  t_ref = w.trk.t + 0.16
  w.trk.publish(t_ref, w.pose(t_ref))
  assert state(w.trk.published["left"]) == ("occupied", "vehicle") and w.trk.answers["left"].state != "occupied"
  assert not w.trk.zones["left"].latch                                # output only


def test_f7_set_zone_moves_the_zone():
  w = beside()
  w.trk.set_zone(ZoneConfig(ego_front=3.8, ego_rear=-1.1, ego_half_width=3.9))     # a much wider car: the other one is inside our lane, not beside
  assert np.allclose(w.trk.zones["left"].cells[:, 1].min(), 3.9 + 0.85)
  w.trk.set_zone(ZCFG)
  assert np.allclose(w.trk.zones["left"].cells, cells(ZCFG, 1))
  with pytest.raises(ValueError):
    w.trk.set_zone(ZoneConfig(ego_front=float("nan")))
  assert w.trk.zone_cfg == ZCFG


def test_f7_probability():
  w = beside()
  assert 0.8 < w.trk.answers["left"].probability <= 1.0
  assert World().run(1.0, {}, rays=True)[-1][1].probability == 0.0
  w.run(2.0, {})
  assert w.trk.answers["left"].cause == "hold" and w.trk.answers["left"].probability >= w.trk.cfg.p_on


def test_f7_removed_camera_no_longer_counts_as_evidence():
  w = World(v=0.0)
  w.run(1.0, {}, rays=True)
  assert w.trk.zones["left"].seen_share(w.trk.t, None) == 1.0
  for cam in (("left", "front"), ("left", "rear")):
    w.trk.remove_camera(cam)
  assert w.trk.zones["left"].seen_share(w.trk.t, None) == 0.0


def test_f7_calibration_change_touches_only_the_tracks_of_that_camera():
  w = World(v=0.0)
  a, b = inject(w, 12.0, 4.0, "front"), inject(w, -6.0, 4.0, "rear")
  before_a, before_b = a.PS.copy(), b.PS.copy()
  w.trk.set_camera(("left", "front"))
  assert not np.allclose(a.PS, before_a) and np.allclose(b.PS, before_b)
  assert a.xS[2] == 0.0 and a.PS[0, 2] == 0.0 and a.PS[0, 0] > before_a[0, 0]
  w.trk.set_camera(("left", "front"), "reseat")
  assert ("left", "front") not in a.last_cam_t


# ------------------------------------------------------------ F8: left and right
def mirrored_outline():
  poly = ((0.0, 700.0), (900.0, 650.0), (1403.0, 1079.0), (0.0, 1079.0))
  left = OM.OutlineView("left", "front", 1920, 1080, (poly,))
  right = OM.OutlineView("right", "front", 1920, 1080, (tuple((1919.0 - u, v) for u, v in poly),))
  return OM.BodyMask(left), OM.BodyMask(right)


def test_f8_body_lookup_of_a_mirrored_pixel():
  left, right = mirrored_outline()
  rng = np.random.default_rng(1)
  pts = np.c_[rng.uniform(0, 1919, 4000), rng.uniform(0, 1079, 4000)]
  pts = np.r_[pts, np.c_[np.arange(0, 1919, 1.0), np.full(1919, 860.0)]]
  assert [left.on_body(u, v) for u, v in pts] == [right.on_body(1919.0 - u, v) for u, v in pts]


def test_f8_seen_beyond_samples_of_a_box_are_mirrored():
  got = {}
  for side, s in (("left", 1), ("right", -1)):
    w = World(side)
    z = w.trk.zones[side]
    keep = []
    z.add_view = lambda t, origin, az, rng, cam=None, keep=keep: keep.append(np.array(az))
    w.run(0.025, {"a": standing(9.0, s * 6.0)})
    got[side] = np.sort(s * keep[0])
  assert len(got["left"]) > 3 and len(got["left"]) == len(got["right"]) and np.allclose(got["left"], got["right"], atol=1e-9)


def test_f8_mirrored_scene_with_partial_boxes_and_edges():
  res = {}
  for side, s in (("left", 1), ("right", -1)):
    w = World(side, cfg=ON)
    cars = {"a": standing(18.0, s * 3.5), "b": moving(-8.0, s * 3.2, 13.0)}
    ans = w.run(1.5, cars, rays=True) + w.run(1.5, cars, b=dict(own=PARTIAL), edges={side: slot(1.0)})
    res[side] = [(a.state, a.cause, round(a.share, 9), round(a.probability, 6)) for _, a in ans]
  assert res["left"] == res["right"]


# ------------------------------------------------------------ F9: the rules no test protected
def test_invalid_edge_is_not_an_edge():
  w = World(v=5.0, cfg=ON)
  out = w.run(2.5, {}, rays=True, edges={"left": slot(1.0, valid=False)})
  assert all(a.cause != "noLane" and not a.narrow for _, a in out)
  assert SideZone(1, ZCFG, ON).drivable(slot(0.3, valid=False)).all()


def test_edge_sigma_keeps_cells_in():
  z = SideZone(1, ZCFG, WorldConfig())
  assert z.drivable(slot(1.0, 0.0)).sum() < z.drivable(slot(1.0, 0.5)).sum()


def test_length_is_range_evidence_when_the_direction_says_nothing():
  w = World(v=0.0)
  w.run(3.0, {"a": standing(2.5, 9.0)}, a=dict(factor=0.7))
  (k,) = w.trk.tracks
  assert k.xS[2] < -0.15 and k.xS[1] > 8.0     # the range was read short (6.7 m to the side); the car's length says so


def test_own_box_is_not_a_sighting():
  w = beside()
  k = w.trk.tracks[0]
  seen = k.t_seen
  w.run(0.5, {"a": standing(1.0, 3.2)}, a=dict(own=OWN))
  assert k.t_seen == seen and k.t_body == -math.inf


def test_two_tracks_cannot_share_road():
  w = World(v=0.0)
  inject(w, 5.0, 4.0)
  inject(w, 7.0, 4.0)
  w.run(1.0, {})
  assert len(w.trk.tracks) == 1


def test_twins_are_merged():
  w = World(v=0.0, cfg=WorldConfig(excl_overlap=2.0))              # (sharing road switched off: only the twin rule is left)
  inject(w, 2.5, 8.0)
  inject(w, 2.5, 11.0)
  assert len(w.trk.tracks) == 2
  w.run(0.6, {"a": standing(2.5, 9.4)})
  assert len(w.trk.tracks) == 1


def test_a_box_outside_the_gate_is_reattached():
  w = World(v=0.0, cfg=WorldConfig(gate=1e-12))                  # nothing pairs: only re-attach is left
  k = inject(w, 6.0, 4.0)
  w.run(0.5, {"a": standing(6.0, 4.0)}, a=dict(factor=1.2))
  assert k.t_seen > 0.4 and w.trk.stats["reattached"] > 5


def test_merge_is_told_to_the_zone():
  w = beside()
  k = w.trk.tracks[0]
  keep = inject(w, 12.0, 4.0)
  w.trk._merge(keep, k)
  assert list(w.trk.zones["left"].latch) == [keep.id]


def test_position_uncertainty_reaches_the_zone():
  def answer(var):
    z = SideZone(1, ZCFG, WorldConfig())
    z.t0 = -10.0
    y = ZCFG.ego_half_width + 3.0 + 1.85 / 2 + 0.25                  # 0.25 m clear of the zone's outer border
    return z.step(0.0, [ZoneTrack(1, 0, 1.0, y, 0.0, 4.6, 1.85, np.diag([var, var, 1e-4]), 0.0)]).state
  assert answer(1e-4) != "occupied" and answer(1.0) == "occupied"


def test_standing_row_gives_the_heading():
  w = World(v=0.0)
  ks = [inject(w, x, 8.0) for x in (0.0, 4.0, 8.0)]
  for k in ks:
    k.h, k.n_shape = 0.5, 5
  w.trk.still_since, w.trk.t = 0.0, 10.0
  assert w.trk._row(ks[0]) == pytest.approx(0.5)


def test_outlier_keeps_the_uncertainty():
  def after(az, gate):
    x, P = np.array([10.0, 0.0, 0.0]), np.eye(3)
    n = F.innovation(x, P, 2, az, math.log(10.0), 0.02, 0.1, (0.0, 0.0))
    F.update(x, P, n, gate)
    return np.trace(P)
  assert after(0.8, 14.0) > after(0.8, 1e12) + 0.01


def test_hidden_behind_a_nearer_car_is_not_a_miss():
  w = World(v=0.0)
  near, far = inject(w, 2.5, 5.0), inject(w, 2.5, 12.0)
  pic = w.picture(0.0, "front", {})
  pic.view = lambda az, r: 0.75
  O = np.array(pic.origin)
  l = far.l
  w.trk._miss(far, pic, O, 0.0)
  assert far.occluded and not far.in_view and l - far.l < 0.05 and not near.occluded


def test_weak_boxes_away_from_the_zone_confirm_more_slowly():
  w = World(v=0.0)
  k = inject(w, 20.0, 9.0)
  k.conf, k.score_mean, k.l, k.hits = False, 0.3, 2.5, 3
  w.trk._confirm(k)
  assert not k.conf
  k.hits = 4
  w.trk._confirm(k)
  assert k.conf


def test_a_box_seen_beyond_counts_only_up_to_its_near_side():
  w = World()
  z = w.trk.zones["left"]
  keep = []
  z.add_view = lambda t, origin, az, rng, cam=None: keep.append(np.array(rng))
  pic = w.picture(0.0, "front", {"a": standing(9.0, 6.0)})
  w.trk.frame(pic)
  assert len(keep[0]) and keep[0].max() == pytest.approx(min(pic.boxes[0].pt_R[:4]))


def test_late_picture_is_compared_with_the_state_moved_back():
  x = np.array([10.0, 0.0, 10.0, 0.0, 0.0])
  n = F.innovation(x, np.eye(5), 4, 0.0, math.log(9.0), 0.02, 0.1, (0.0, 0.0), 0.1)
  assert np.allclose(n.y, 0.0, atol=1e-9) and n.H[1, 2] == pytest.approx(-0.1 / 9.0)


def test_a_published_id_list_covers_the_zone_ids_in_a_busy_scene():
  w = World()
  cars = {"a": moving(-8.0, 3.2, 12.0), "b": standing(30.0, 4.0), "c": moving(5.0, 3.4, 9.0)}
  for i in range(80):
    w.run(0.05, cars if i % 17 < 12 else {})
    out = {tv.id for tv in w.trk.publish()}
    assert set(w.trk.published["left"].ids) <= out
