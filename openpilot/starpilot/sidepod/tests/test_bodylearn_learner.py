"""The own-body outline learner on synthetic scenes.

These tests show the mechanism on made-up scenes; they say nothing about the thresholds on real roads."""
import copy
from dataclasses import replace
from functools import lru_cache

import numpy as np
import pytest

from openpilot.starpilot.sidepod import calibration, ownmask
from openpilot.starpilot.sidepod.bodylearn.cut import LineCut, allowed_mask, cut_mask
from openpilot.starpilot.sidepod.bodylearn.learner import Gate, Learner, Prior, edge_map, outward_bump, path, picture_evidence, region
from openpilot.starpilot.sidepod.bodylearn.params import PARAMS
from openpilot.starpilot.sidepod.tests import bodylearn_scene as S

FULL = 120       # pictures at 15 m each: enough road, stretches and two good judgements


def learner(scene, params=PARAMS):
  return Learner(Prior(scene.model, scene.side, params), params)


@lru_cache(maxsize=None)
def learned(role="front", side="left"):
  """a finished drive; callers that go on driving take a copy."""
  scene = S.Scene(role, side)
  drive = S.Drive(learner(scene))
  drive.run(scene, FULL)
  return scene, drive


def resumed(role="front", side="left"):
  scene, drive = learned(role, side)
  return scene, copy.deepcopy(drive)


@pytest.mark.parametrize("role,side", [("front", "left"), ("rear", "left"), ("front", "right"), ("rear", "right")])
def test_01_learns_the_true_edge(role, side):
  scene, drive = learned(role, side)
  lr = drive.learner
  assert lr.state == "learned" and lr.progress == 100 and "learned" in drive.events
  assert len(lr.columns) == 270 and all(type(c) is int and 0 <= c < 480 for c in lr.columns)
  assert error_of(lr, scene) <= 12


def error_of(lr, scene):
  return S.error_px(lr.columns, scene, lr.prior)


def test_01b_the_line_used_covers_no_more_than_either_half():
  for role in ("front", "rear"):
    _, drive = resumed(role)
    lr = drive.learner
    n = sum(lr.n)
    T = (lr.n[0] * lr.halves[0] + lr.n[1] * lr.halves[1]) / n
    for maps in (lr.halves[0], lr.halves[1], T):
      b = path(maps, lr.prior)[0]
      assert np.all(lr.candidate >= b) if lr.prior.car_right else np.all(lr.candidate <= b)


def test_02_the_right_side_is_the_exact_mirror_of_the_left():
  for role in ("front", "rear"):
    scene, drive = learned(role, "left")
    other = S.Drive(learner(S.Scene(role, "right")))
    for i in range(FULL):
      e = other.learner.picture(float(i), 15.0, scene.picture(i, 15.0 * i)[:, ::-1].copy())
      if e:
        other.events.append(e)
    assert other.events == drive.events
    assert np.array_equal(479 - np.array(other.learner.columns), drive.learner.columns)


def test_02c_mirrored_pictures_give_exactly_mirrored_evidence():
  scene = S.Scene()
  left, right = Prior(scene.model, "left"), Prior(S.model("front", "right"), "right")
  for i in range(8):                                          # the noise floor is taken from the same cells on both sides
    g = scene.picture(i, 15.0 * i)
    a, b = picture_evidence(g, left), picture_evidence(g[:, ::-1].copy(), right)
    assert np.array_equal(b[:, :, ::-1] * np.array([1.0, 1.0, -1.0], np.float32)[:, None, None], a), i


def test_02b_front_comes_from_the_rotation_not_the_camera_number():
  p = Prior(S.model("front", "left", cam=1), "left")
  assert p.front and p.car_right
  q = Prior(S.model("rear", "left", cam=0), "left")
  assert not q.front and not q.car_right
  # sides: outward is towards +y on a left pod and towards -y on a right one
  for side in ("left", "right"):
    prior = Prior(S.model("front", side), side)
    road = prior.el < -5
    assert prior.a[road][:].max() > 10 and prior.car_right == (side == "left")
    col = np.where(prior.car_right, 5, 474)
    assert prior.a[200, col] > 10           # far from our car in the picture: well outside the plane


@pytest.mark.parametrize("role", ["front", "rear"])
def test_03_road_mirrored_in_the_paint(role):
  scene = S.Scene(role, mirrored=True)
  drive = S.Drive(learner(scene))
  drive.run(scene, FULL)
  assert drive.learner.state == "learned" and error_of(drive.learner, scene) <= 12


def test_04_night_learns_or_stays_dark_never_wrong():
  scene = S.Scene(night=True)
  drive = S.Drive(learner(scene))
  drive.run(scene, FULL + 40)
  lr = drive.learner
  if lr.state == "learned":
    assert error_of(lr, scene) <= 16
  else:
    assert lr.columns is None


def test_05_standing_and_crawling_count_nothing():
  scene = S.Scene()
  for speed in (0.0, 2.5):
    drive = S.Drive(learner(scene))
    drive.run(scene, 60, speed=speed)
    assert drive.learner.k == 0 and drive.learner.state == "learning" and drive.learner.progress == 0 and not drive.events


def test_06_too_little_road_or_one_stretch_is_not_learned():
  scene = S.Scene()
  # short stretches, so that only the metres are missing: about 950 m, pictures enough for two judgements
  short = S.Drive(learner(scene, replace(PARAMS, stretch_m=200.0)), speed=10.0)
  short.run(scene, 95)
  assert short.learner.state == "learning" and short.learner.columns is None and short.learner.progress < 100
  one = S.Drive(learner(scene, replace(PARAMS, stretch_m=1e9)))
  one.run(scene, FULL)
  assert one.learner.state == "learning" and one.learner.latest.stretches == 1


def test_06b_halves_that_disagree_are_not_learned():
  a, b = S.Scene(), S.Scene(turn=4.0)
  drive = S.Drive(learner(a))
  for block in range(8):
    drive.run(a if block % 2 == 0 else b, 20)
  assert drive.learner.state == "learning" and drive.learner.latest.half90 > PARAMS.half_p90_px


def drive_with(**kw):
  scene = S.Scene(**kw)
  drive = S.Drive(learner(scene))
  drive.run(scene, FULL)
  return scene, drive.learner


def cut_of(lr, columns=None):
  columns = lr.candidate if columns is None else columns
  return cut_mask(np.asarray(columns), lr_model, "left", S.HALF_WIDTH, 0.0)


lr_model = S.model("front", "left")


@pytest.mark.parametrize("gap", [0.3])
def test_07_an_object_close_beside_us_is_never_cut(gap):
  scene, lr = drive_with(box=gap)
  assert scene.box.sum() > 200
  everything = np.zeros(270, int)                            # as wrong as a line can be
  for columns in (lr.candidate, everything):
    assert not (cut_of(lr, columns) & scene.box).any()


@pytest.mark.parametrize("gap", [0.2, 0.3])
def test_08_a_curb_close_beside_us_is_never_cut(gap):
  scene, lr = drive_with(curb=gap)
  m = scene.model
  for columns in (lr.candidate, np.zeros(270, int)):
    mask = cut_of(lr, columns)
    cut = LineCut(np.asarray(columns), m, "left", S.HALF_WIDTH, S.ENDS, (0.0, 0.0, 0.0))
    assert np.array_equal(cut.mask, mask)
    R, p = m.rotation(), np.array(m.position)
    seen = 0
    for x in np.arange(0.0, 25.0, 0.25):
      ray = R.T @ (np.array([p[0] + x, S.HALF_WIDTH + gap, 0.0]) - p)
      if ray[2] <= 0.05:
        continue
      u, v = m.ray_to_pixel(ray / np.linalg.norm(ray))
      seen += ownmask.mask_cell(u, v, 1920, 1080, mask.shape) is not None
      assert not cut._on_body(u, v), x
    assert seen > 20


def test_09_large_fixed_dirt_stays_inside_the_limits():
  scene, lr = drive_with(dirt=6)
  mask = cut_of(lr)
  assert not (mask & ~allowed_mask(scene.model, "left", S.HALF_WIDTH, 0.0)).any()
  prior = lr.prior
  assert not (mask & (prior.a > 1.0)).any() and not (mask & (prior.el > -2.0) & (prior.a > 0)).any()


@pytest.mark.parametrize("role", ["front", "rear"])
def test_10_19_a_pod_turned_after_learning_is_rejected(role):
  _, drive = resumed(role)
  lr = drive.learner
  turned = S.Scene(role, turn=4.0)
  lr.pause(True)                                              # the pod turns between two blocks
  lr.pause(False)
  start = drive.travel
  seen = []
  while "rejected" not in seen and drive.travel - start < 2000.0:
    seen += drive.run(turned, 1)
  assert "rejected" in seen, seen                             # within 2 km of driving at the learned spacing
  assert 3 <= len([e for e in seen if e != "dark"]) <= 4
  assert lr.state == "rejected" and lr.columns is None and lr.line is None and lr.progress < 100
  drive.run(turned, 40)
  assert lr.state in ("learning", "learned")
  assert lr.latest.metres < 2000.0                            # the road before the rejection does not count again


def test_11_dark_blocks_change_nothing():
  _, drive = resumed()
  lr = drive.learner
  lr.pause(True)                                              # drop the pictures of the unfinished block
  lr.pause(False)
  columns, evidence, n = lr.columns, lr.latest, list(lr.n)
  events = drive.run(None, 140, picture=np.full((270, 480), 40, np.uint8))        # 2 km of nothing to see
  assert events and set(events) == {"dark"}
  assert lr.columns == columns and lr.latest == evidence and lr.n == n and lr.state == "learned"


def test_12_pause_changes_nothing_and_resumes():
  scene = S.Scene()
  drive = S.Drive(learner(scene))
  drive.run(scene, 50)
  lr = drive.learner
  n, metres, state = list(lr.n), lr.metres, lr.state
  lr.pause(True)
  assert lr.k == 0                                            # the unfinished block is dropped
  assert drive.run(scene, 60) == [] and lr.k == 0 and lr.n == n and lr.metres == metres and lr.state == state
  lr.pause(False)
  drive.run(scene, 20)
  assert sum(lr.n) == sum(n) + 20 and lr.metres - metres <= 20 * 15.0 + 30.0


def test_13_deterministic():
  scene, drive = learned()
  again = S.Drive(learner(scene))
  again.run(scene, FULL)
  assert again.events == drive.events and again.learner.columns == drive.learner.columns and again.learner.evidence == drive.learner.evidence


def test_14_random_pictures():
  scene = S.Scene()
  drive = S.Drive(learner(scene))
  rng = np.random.default_rng(3)
  for _ in range(FULL):
    drive.run(scene, 1, picture=rng.integers(0, 256, (270, 480), dtype=np.uint8))
  lr = drive.learner
  if lr.state == "learned":
    assert not (cut_of(lr, lr.columns) & (lr.prior.a > 1.0)).any()
  else:
    assert lr.columns is None
  for wrong in (np.zeros((270, 480), np.float32), np.zeros((270, 479), np.uint8), None):
    with pytest.raises(ValueError):
      lr.picture(1e6, 15.0, wrong)


def test_15_brightness_scale_does_not_matter():
  scene = S.Scene()
  prior = Prior(scene.model, "left")
  g = scene.picture(0, 0.0).astype(np.float32)
  base = picture_evidence(g, prior)
  assert base.max() > 0.5
  for factor in (0.25, 4.0):
    assert np.allclose(picture_evidence(g * factor, prior), base, atol=1e-3, rtol=0)


def test_15b_the_noise_floor_is_that_of_the_open_road_side():
  scene = S.Scene()
  prior = Prior(scene.model, "left")
  g = scene.picture(0, 0.0)
  other = g.copy()
  rng = np.random.default_rng(5)
  other[:, 380:] = rng.integers(0, 256, other[:, 380:].shape)           # loud on our car's side of the picture only
  assert np.allclose(picture_evidence(g, prior)[:, :, :370], picture_evidence(other, prior)[:, :, :370], atol=1e-6, rtol=0)


def test_16_paint_contrast_that_changes_sign_still_learns():
  scene, lr = drive_with(alternate=True)
  assert lr.state == "learned" and error_of(lr, scene) <= 12


def test_17_edges_that_keep_changing_direction_count_for_nothing():
  # strong by the difference of the two directions (0.3) but only 0.3 of all edge energy points one way
  T = np.array([[[0.65]], [[0.35]], [[0.0]]], np.float32)
  assert edge_map(T)[0].max() == 0.0
  steady = np.array([[[0.65]], [[0.05]], [[0.0]]], np.float32)
  assert edge_map(steady)[0].max() > 0.9


def flat_prior():
  """a made-up angle field: 0.1 degree a column, the car on the right, everything below the horizon."""
  prior = copy.copy(Prior(S.model(), "left"))
  prior.a = np.tile((240 - np.arange(480)) * 0.1, (270, 1))
  prior.el = np.full((270, 480), -20.0)
  prior.rim = np.zeros((270, 480), bool)
  return prior


def test_18_outward_bump():
  prior = flat_prior()
  plane = np.full(270, 240)
  assert outward_bump(plane, prior) == 0.0
  for row in (70, 150, 250):
    for h in (1.5, 2.5):
      b = plane.copy()
      b[row:row + 8] -= int(round(h * 10))
      assert outward_bump(b, prior) == pytest.approx(h)
  step = plane.copy()
  step[150:] -= 30
  assert outward_bump(step, prior) == 0.0
  real = Prior(S.model(), "left")
  assert outward_bump(np.clip(np.round(real.plane).astype(int), 0, 479), real) < 0.6


@pytest.mark.parametrize("h,state", [(1.5, "learned"), (3.0, "learning")])
def test_18b_a_local_bump_stops_learning(h, state):
  scene, lr = drive_with(bump=(150, 160, h))
  assert lr.state == state, (lr.bump, lr.latest)
  assert lr.bump == pytest.approx(h, abs=0.9)


def gate_pictures(gate, learned_, metres, start, speed=5.0, dt=0.1):
  """-> (distances of the accepted pictures, the time afterwards)."""
  got, t = [], start
  for _ in range(int(metres / (speed * dt))):
    if gate.accept(t, speed, learned_) is not None:
      got.append(gate.d)
    t += dt
  return got, t


def test_19_spacing():
  gate = Gate()
  got, t = gate_pictures(gate, False, 500.0, 0.0)
  assert np.allclose(np.diff(got), 8.0, atol=0.51)
  got, t = gate_pictures(gate, True, 400.0, t)               # learned, but still in the first kilometre
  assert np.allclose(np.diff(got), 8.0, atol=0.51)
  gate_pictures_, t = gate_pictures(gate, True, 200.0, t)
  got, t = gate_pictures(gate, True, 600.0, t)
  assert np.allclose(np.diff(got), 30.0, atol=0.51)
  gate.hurry()
  got, t = gate_pictures(gate, True, 900.0, t)
  assert np.allclose(np.diff(got), 8.0, atol=0.51)
  gate_pictures_, t = gate_pictures(gate, True, 200.0, t)
  got, t = gate_pictures(gate, True, 300.0, t)
  assert np.allclose(np.diff(got), 30.0, atol=0.51)


def test_19b_knock_reaches_the_gate_and_bad_clocks_count_no_road():
  _, drive = resumed()
  lr = drive.learner
  lr.knock()
  assert lr.gate.fast_until == lr.gate.d + PARAMS.fast_m
  d = lr.gate.d
  g = np.zeros((270, 480), np.uint8)
  for t, speed in ((lr.gate.t - 100.0, 15.0), (float("nan"), 15.0), (lr.gate.t + 1, float("nan")), (lr.gate.t + 1, float("inf")), (lr.gate.t + 1, -1.0)):
    assert lr.picture(t, speed, g) is None
  assert lr.gate.d == d


def test_19c_stretches_end_at_a_stop_and_after_400_m():
  gate = Gate()
  assert gate.accept(0.0, 10.0, False) == 1
  assert gate.accept(1.0, 10.0, False) == 1
  gate.accept(2.0, 0.0, False)
  assert gate.accept(3.0, 10.0, False) == 2
  t, stretch = 3.0, 2
  for _ in range(41):
    t += 1.0
    stretch = gate.accept(t, 10.0, False)
  assert stretch == 3


def test_19d_a_long_gap_in_time_counts_as_one_step_at_most():
  gate = Gate()
  gate.accept(0.0, 10.0, False)
  gate.accept(100.0, 10.0, False)
  assert gate.d == 10.0 * PARAMS.max_step_s


def test_20_gives_up_after_twenty_kilometres_without_learning():
  scene = S.Scene(turn=6.0)                              # the told yaw is far wrong: the line is seen, and it does not fit
  drive = S.Drive(learner(scene), speed=50.0)
  drive.run(scene, 380)
  assert drive.learner.state == "learning"
  drive.run(scene, 40)
  assert drive.learner.state == "gaveUp" and drive.learner.columns is None
  drive.learner.reset("redo")
  assert drive.learner.state == "learning" and drive.learner.gate.d == 0.0


def test_20b_dark_road_does_not_count_towards_giving_up_and_daylight_still_teaches():
  scene = S.Scene()
  drive = S.Drive(learner(scene), speed=30.0)
  drive.run(None, 400, picture=np.zeros((270, 480), np.uint8))          # 12 km of black pictures
  lr = drive.learner
  assert lr.state == "learning" and lr.road <= PARAMS.step_m * PARAMS.block * 10 and "dark" in drive.events
  drive.run(scene, FULL)
  assert lr.state == "learned"


def test_20e_giving_up_takes_twenty_kilometres():
  assert PARAMS.give_up_m == 20000.0


def test_20d_an_unjudged_block_does_not_give_up():
  lr = learner(S.Scene())
  lr.road = lr.block_from = PARAMS.give_up_m - 100.0
  drive = S.Drive(lr, speed=30.0)
  drive.run(None, PARAMS.block - 1, picture=np.zeros((270, 480), np.uint8))
  assert lr.state == "learning" and lr.road > PARAMS.give_up_m
  drive.run(None, 1, picture=np.zeros((270, 480), np.uint8))
  assert lr.state == "learning" and lr.road == PARAMS.give_up_m - 100.0


def test_20c_the_road_towards_giving_up_is_that_of_judged_blocks_and_is_kept():
  scene = S.Scene(turn=6.0)
  drive = S.Drive(learner(scene), speed=20.0)
  drive.run(scene, 50)                                    # two blocks and a half
  lr = drive.learner
  assert lr.block_from == pytest.approx(780.0) and lr.road > lr.block_from
  other = learner(scene)
  other.load(lr.dump())
  assert other.road == other.block_from == pytest.approx(lr.block_from)


# ------------------------------------------------------------------------------------- each condition of the gate, on both sides of its number
# The maps are written directly: a clean edge along a chosen line in a chosen share of the road rows, so that every number can be approached.
PLANE = 260                  # column of the body plane in the made-up angle field, 0.1 degree a column, our car to the right
LINE = 280                   # 2 degrees inside the plane


def field(front=True):
  prior = flat_prior()
  prior.a = np.tile((PLANE - np.arange(480)) * 0.1, (270, 1))
  prior.plane = np.full(270, float(PLANE))
  prior.front = front
  return prior


def maps(column=LINE, visible=1.0, strength=1.0):
  """averaged maps with one upright edge at `column` in the first `visible` share of the road rows."""
  T = np.zeros((3, 270, 480), np.float32)
  T[0, 61:61 + int(round(visible * 209)), column] = strength
  return T


def judge(lr, T, times=1):
  lr.halves[0], lr.halves[1] = T, T
  lr.n, lr.metres, lr.stretches = [60, 60], 1500.0, {1, 2, 3, 4}
  for _ in range(times):
    lr._judge()
  return lr


def fresh(front=True):
  return Learner(field(front))


def test_35_the_edge_must_be_visible_along_the_line():
  poor, enough = judge(fresh(), maps(visible=0.30), 3), judge(fresh(), maps(visible=0.40), 2)
  assert poor.latest.support == pytest.approx(0.30, abs=0.02) and poor.state == "learning" and poor.columns is None
  assert enough.latest.support == pytest.approx(0.40, abs=0.02) and enough.state == "learned"


def test_36_a_line_that_covers_too_much_is_not_learned():
  much, fine = judge(fresh(), maps(255), 3), judge(fresh(), maps(270), 2)
  assert much.latest.share > PARAMS.max_share and much.state == "learning" and much.latest.support > 0.9
  assert fine.latest.share < PARAMS.max_share and fine.state == "learned"


@pytest.mark.parametrize("column,fits", [(285, True), (295, True), (310, False)])
def test_37_the_front_line_must_lie_near_the_plane(column, fits):
  lr = judge(fresh(), maps(column), 3)
  assert (lr.state == "learned") == fits, (lr.fit, lr.latest)
  assert lr.fit == pytest.approx((PLANE - column) * 0.1, abs=0.15)
  assert judge(fresh(front=False), maps(column), 2).state == "learned"          # the rear camera has no such check


def test_37b_the_front_check_looks_farther_out_than_the_search():
  """a second edge beyond the search limit: the line in use has full support, only the wide search sees that it is not the outermost."""
  prior = field()
  prior.a = np.tile((PLANE - np.arange(480)) * 0.1, (270, 1)) + 1.0             # plane at column 270: the line has room on the world side
  prior.plane = np.full(270, PLANE + 10.0)
  params = replace(PARAMS, max_share=1.0)                                      # the share check is out of the way
  alone, beyond = judge(Learner(prior, params), maps(265), 2), judge(Learner(prior, params), maps(265) + maps(255), 3)
  assert alone.state == "learned" and alone.fit == pytest.approx(0.5, abs=0.15)
  assert beyond.fit == pytest.approx(1.5, abs=0.15) and beyond.latest.support > 0.9
  assert beyond.state == "learning" and beyond.columns is None


def test_37c_a_scene_with_the_told_yaw_far_wrong():
  """3 degrees is inside what the three error ceilings together can do: learned, and the line is where the body is.  6 degrees is refused"""
  scene3, lr3 = drive_with(turn=3.0)
  assert lr3.state == "learned" and error_of(lr3, scene3) <= 12
  right, wrong = drive_with(turn=0.0)[1], drive_with(turn=6.0)[1]
  assert right.state == "learned" and wrong.state == "learning" and wrong.columns is None
  assert wrong.fit < PARAMS.front_fit_min_deg < right.fit and wrong.latest.support > 0.9 and wrong.latest.half90 <= PARAMS.half_p90_px


def test_38_two_good_judgements_in_a_row():
  lr = judge(fresh(), maps())
  assert lr.state == "learning" and lr.columns is None and lr.candidate is not None
  assert judge(lr, maps()).state == "learned"
  again = judge(judge(judge(fresh(), maps()), maps(visible=0.3)), maps())
  assert again.state == "learning"                                             # the bad one in between starts the count again


def test_39_leaving_learned_after_three_bad_judgements():
  lr = judge(fresh(), maps(), 2)
  line = lr.columns
  weak = maps(285, visible=0.3)
  judge(lr, weak, 2)
  assert lr.state == "learned" and lr.columns == line and lr.used.support > 0.9          # a bad judgement moves nothing
  judge(lr, maps(285))
  assert lr.state == "learned" and lr.columns != line and lr.columns[200] == 285         # a good one is followed
  judge(lr, weak, 2)
  assert lr.state == "learned"                                                           # and starts the bad count again
  judge(lr, weak)
  assert lr.state == "learning" and lr.columns is None and lr.line is not None


def test_39b_an_old_line_on_the_lens_rim_has_no_support():
  lr = fresh()
  line = np.full(270, LINE)
  assert lr._along(maps(), line) > 0.9
  lr.prior.rim = lr.prior.rim.copy()
  lr.prior.rim[:, LINE - 2:LINE + 3] = True                   # every cell that is looked at for this line
  assert lr._along(maps(), line) == 0.0


def test_40_old_pictures_fade_at_the_cap():
  lr = fresh()
  for _ in range(30):
    lr._fold(maps(), 20, {1}, 100.0)
  assert lr.n == [150, 150]
  lr._fold(np.zeros_like(maps()), 20, {1}, 100.0)
  assert lr.n == [150, 150] and float(lr.halves[0][0, 100, LINE]) == pytest.approx(130 / 150, abs=1e-4)


def test_41_no_row_of_the_region_reaches_past_the_search_limit():
  """an angle field where the cheapest path lies behind cells beyond the limit: the penalty of those cells is then never paid."""
  prior = field()
  prior.a[:, :200], prior.a[:, 200:240], prior.a[:, 240:] = 0.0, 5.0, -1.0
  b, _ = path(maps(100), prior)
  assert not (region(b, True, 480) & (prior.a > PARAMS.search_deg))[61:].any()


def block(lr, T):
  lr.cur, lr.k, lr.cur_stretches = T.copy(), 20, {9}
  return lr._block()


def learned_field():
  lr = judge(fresh(), maps(), 2)
  assert lr.state == "learned"
  return lr


@pytest.mark.parametrize("new,old,counted", [
  ((270, 1.0), 0.2, True),                      # 40 px off and the old edge nearly gone
  ((270, 1.0), 0.0, True),
  ((270, 1.0), 1.0, False),                     # the old edge is still there
  ((275, 1.0), 0.0, False),                     # 20 px is not far enough
  ((272, 1.0), 0.0, True),                      # 32 px is
  ((270, 0.37), 0.0, False),                    # too little of the new edge to speak against anything
  ((270, 0.45), 0.0, True),
])
def test_42_what_contradicts_the_line_in_use(new, old, counted):
  lr = learned_field()
  T = maps(new[0], visible=new[1]) + maps(LINE, visible=new[1] * old)
  block(lr, T)
  assert len(lr.off) == int(counted), (lr.off and len(lr.off), lr.latest)


@pytest.mark.parametrize("old,counted", [(0.4, True), (0.6, False)])
def test_42b_less_than_half_the_old_support(old, counted):
  lr = learned_field()
  block(lr, maps(270) + maps(LINE, visible=old))
  assert len(lr.off) == int(counted)


def test_43_covered_and_noisy_scenes():
  """half of the rows hidden behind something flat and three times the noise: learned, from far less evidence.  Three quarters: nothing."""
  some, most = drive_with(role="rear", cover=0.5, noise=6.0)[1], drive_with(role="rear", cover=0.75, noise=6.0)[1]
  assert some.state == "learned" and PARAMS.support < some.latest.support < 0.7, some.latest
  assert most.state == "learning" and most.columns is None, most.latest


def halves_apart(cells):
  """two halves that agree but for 19 rows (under a tenth of them), there `cells` cells apart."""
  other = maps()
  other[0, 180:199] = 0
  other[0, 180:199, LINE + cells] = 1.0
  lr = fresh()
  lr.halves[0], lr.halves[1] = maps(), other
  lr.n, lr.metres, lr.stretches = [60, 60], 1500.0, {1, 2, 3, 4}
  lr._judge()
  lr._judge()
  return lr


def test_44_the_largest_difference_of_the_halves():
  near, far = halves_apart(11), halves_apart(13)                 # 44 px and 52 px
  assert near.latest.halfMax == 44.0 and near.state == "learned"
  assert far.latest.halfMax == 52.0 and far.latest.half90 <= PARAMS.half_p90_px and far.state == "learning"


@pytest.mark.parametrize("each,learns", [(29, False), (30, True)])
def test_45_sixty_pictures(each, learns):
  lr = fresh()
  lr.halves[0], lr.halves[1] = maps(), maps()
  lr.n, lr.metres, lr.stretches = [each, each], 1500.0, {1, 2, 3, 4}
  lr._judge()
  lr._judge()
  assert (lr.state == "learned") == learns, lr.latest


def test_46_contradictions_must_be_in_a_row():
  lr = learned_field()
  against = maps(270)
  block(lr, against)
  block(lr, against)
  assert len(lr.off) == 2
  block(lr, maps())                                              # one block that fits
  assert lr.off == []
  block(lr, against)
  assert len(lr.off) == 1 and lr.state == "learned"


def test_47_a_learner_that_once_learned_never_gives_up():
  lr = learned_field()
  g = np.zeros((270, 480), np.uint8)
  lr.road = lr.block_from = PARAMS.give_up_m + 1.0
  lr.picture(1.0, 15.0, g)
  assert lr.state == "learned"
  lr.state = "learning"                                          # lost again
  lr.picture(2.0, 15.0, g)
  assert lr.state == "learning"


def test_48_pictures_are_0_9_s_apart_also_when_fast():
  got, _ = gate_pictures(Gate(), False, 2000.0, 0.0, speed=50.0)
  assert len(got) > 20 and np.diff(got).min() >= 45.0 - 1e-6     # 8 m of road would pass after 0.16 s


def test_49_cells_the_lens_model_cannot_describe_are_rim():
  m = S.model()
  m.lens = calibration.Lens(560.0, 560.0, 959.5, 539.5, (-0.1, 0.0, 0.0, 0.0), 80.0)     # no angle for the far corners
  prior = Prior(m, "left")
  assert prior.bad.sum() > 100 and prior.rim[prior.bad].all()


def test_49b_edges_on_the_lens_rim_are_no_evidence():
  prior = field()
  edge = maps(262)
  assert path(edge, prior)[1][61:].min() > 0.9
  prior.rim = prior.rim.copy()
  prior.rim[:, 255:270] = True
  assert path(edge, prior)[1].max() == 0.0
