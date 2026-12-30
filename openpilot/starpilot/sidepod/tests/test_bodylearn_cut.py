"""What a learned outline may cut: the two limits, the margin inside them, line points only."""
from dataclasses import replace
import math

import numpy as np
import pytest

from openpilot.starpilot.sidepod import calibration, ownmask
from openpilot.starpilot.sidepod.bodylearn.cut import LineCut, UnlimitedOutline, allowed_mask, cut_mask, grow, rounded_error, to_polygon
from openpilot.starpilot.sidepod.bodylearn.learner import Prior, geometry, region
from openpilot.starpilot.sidepod.bodylearn.params import PARAMS
from openpilot.starpilot.sidepod.tests import bodylearn_scene as S

HALF = S.HALF_WIDTH
MOST = max(PARAMS.gate_roll_std_deg, PARAMS.gate_yaw_std_deg)      # the largest stated error the cut takes


def test_42b_the_largest_error_comes_from_roll_or_yaw_whichever_is_larger():
  for name in ("gate_roll_std_deg", "gate_yaw_std_deg"):
    assert rounded_error(MOST + 1.0, replace(PARAMS, **{name: MOST + 1.0})) == pytest.approx(MOST + 1.0, abs=0.1), name


def test_42_the_cut_takes_the_error_the_gates_let_through():
  wider = replace(PARAMS, gate_roll_std_deg=MOST + 1.0)
  assert rounded_error(MOST + 1.0, wider) == pytest.approx(MOST + 1.0, abs=0.1)
  with pytest.raises(ValueError):
    rounded_error(MOST + 1.0)


def independent(model, side, half, error, cells):
  """one cell at a time, from the camera model and `ownmask.road_point` alone; -> the cells that break a limit."""
  R, p = model.rotation(), np.array(model.position, float)
  sign = 1.0 if side == "left" else -1.0
  e = math.radians(error)
  wrong = []
  for i, j in cells:
    u, v = (j + 0.5) * 4 - 0.5, (i + 0.5) * 4 - 0.5
    ray, _ = model.pixel_to_ray(u, v)
    d = R @ ray
    a = math.degrees(math.asin(max(-1.0, min(1.0, sign * d[1]))))
    el = math.degrees(math.asin(max(-1.0, min(1.0, d[2]))))
    out_a = a > 1e-9
    if out_a and not (el < -2.0 + 1e-9 and a <= max(0.0, 1.0 - error) + 1e-9):
      wrong.append((i, j, "angle", a, el))
      continue
    g = ownmask.road_point(model, R, p, u, v)
    if g is None:                                            # at most 0.7 degree below the horizon, or above: only the car side of the plane
      continue
    dist = math.hypot(g[0] - p[0], g[1] - p[1], p[2])
    outside = sign * g[1] - half
    if outside > max(0.0, 0.10 - dist * math.sin(e)) + 1e-6:
      wrong.append((i, j, "metres", outside, dist))
  return wrong


def some(mask, rng, n=1500):
  """cells of a mask: a random sample, and all of the outermost per row."""
  i, j = np.nonzero(mask)
  k = rng.choice(len(i), min(n, len(i)), replace=False)
  cells = list(zip(i[k], j[k], strict=True))
  for r in range(mask.shape[0]):
    c = np.flatnonzero(mask[r])
    if len(c):
      cells += [(r, c[0]), (r, c[-1])]
  return cells


def test_20_no_allowed_cell_is_beyond_a_limit():
  rng = np.random.default_rng(11)
  for k in range(16):
    side = ("left", "right")[k % 2]
    role = ("front", "rear")[(k // 2) % 2]
    error = (0.0, 0.3, 0.75, 1.0, 1.3, 0.0, 0.5, 0.9)[k % 8]
    m = S.model(role, side, yaw=(45.0 if role == "front" else 135.0) + rng.uniform(-10, 10), pitch=rng.uniform(20, 40), roll=rng.uniform(-10, 10),
                height=rng.uniform(0.7, 1.2), lateral=HALF + rng.uniform(-0.05, 0.2))
    mask = allowed_mask(m, side, HALF, error)
    assert mask.sum() > 3000
    assert independent(m, side, HALF, rounded_error(error), some(mask, rng)) == [], (side, role, error)


@pytest.mark.parametrize("out", [0.0, 0.05, 0.10, 0.11, 0.15, 0.20])
def test_20b_a_lens_standing_out_of_our_side(out):
  """the body plane goes through the lens: the metre limit holds on the car side of the plane as well."""
  rng = np.random.default_rng(2)
  for side in ("left", "right"):
    m = S.model("front", side, lateral=HALF + out)
    mask = allowed_mask(m, side, HALF, 0.0)
    assert independent(m, side, HALF, 0.0, some(mask, rng)) == []
    prior = Prior(m, side)
    inside = (prior.a <= 0) & (prior.a > -3) & (prior.el < -5)
    if out > 0.10:
      assert (inside & ~mask).sum() > 100
    # a curb 0.25 m from our side, whatever the line says
    cut = LineCut(cut_mask(np.full(270, 0 if side == "left" else 479), m, side, HALF, 0.0), m, side, HALF)
    for u, v in road_line(m, side, 0.25, "front"):
      assert not cut._on_body(u, v)


def test_21_a_larger_error_never_allows_more():
  for side, role in (("left", "front"), ("right", "rear")):
    m = S.model(role, side)
    last = None
    for error in (0.0, 0.05, 0.1, 0.4, 0.9, 1.0, 1.2, 1.5):
      mask = allowed_mask(m, side, HALF, error)
      if last is not None:
        assert not (mask & ~last).any(), error
      last = mask
  prior = Prior(S.model(), "left")
  for error in (1.0, 1.5):                                   # outward cutting is nothing from 1 degree of error on
    assert not (allowed_mask(S.model(), "left", HALF, error) & (prior.a > 0)).any()
  assert (allowed_mask(S.model(), "left", HALF, 0.0) & (prior.a > 0.5)).any()


def test_21b_the_error_is_rounded_up():
  assert rounded_error(0.0) == 0.0 and rounded_error(0.01) == pytest.approx(0.1) and rounded_error(0.3) == pytest.approx(0.3)
  assert rounded_error(1.01) == pytest.approx(1.1) and rounded_error(1.5) == pytest.approx(1.5)
  m = S.model()
  assert np.array_equal(allowed_mask(m, "left", HALF, 0.41), allowed_mask(m, "left", HALF, 0.5))


def road_line(model, side, gap, role):
  """sensor pixels of the points 0..25 m along our car on a line `gap` m outside our side."""
  R, p = model.rotation(), np.array(model.position, float)
  sign = 1.0 if side == "left" else -1.0
  out = []
  for x in np.arange(0.0, 25.0, 0.25):
    ray = R.T @ (np.array([p[0] + (x if role == "front" else -x), sign * (HALF + gap), 0.0]) - p)
    if ray[2] <= 0.05:
      continue
    u, v = model.ray_to_pixel(ray / np.linalg.norm(ray))
    if -0.5 <= u <= model.width - 0.5 and 0 <= v < model.height:
      out.append((u, v))
  return out


@pytest.mark.parametrize("side,role", [("left", "front"), ("left", "rear"), ("right", "front"), ("right", "rear")])
def test_22_the_worst_possible_line_never_cuts_a_curb(side, role):
  m = S.model(role, side)
  everything = np.full(270, 0 if (role == "front") == (side == "left") else 479)
  cut = LineCut(cut_mask(everything, m, side, HALF, 0.0), m, side, HALF)
  for gap in (0.2, 0.3, 0.5):
    points = road_line(m, side, gap, role)
    assert len(points) > 30 and not any(cut._on_body(u, v) for u, v in points), gap


def smooth_columns(car_right):
  r = np.arange(270)
  c = np.round(330 + 25 * np.sin(r / 60.0) + r * 0.1).astype(int)
  return c if car_right else 479 - c


@pytest.mark.parametrize("car_right", [True, False])
def test_23_grown_mask_against_the_polygon_mask(car_right):
  c = smooth_columns(car_right)
  grown = grow(region(c, car_right, 480), PARAMS.margin_px)
  view = ownmask.OutlineView("left", "front", 1920, 1080, (to_polygon(c, car_right).corners,))
  poly = ownmask.BodyMask(view, PARAMS.margin_px, False).mask
  assert (grown != poly).sum() <= 0.001 * grown.size, (grown != poly).sum()


def test_23c_the_margin_is_every_shift_of_at_most_12_px():
  one = np.zeros((9, 9), bool)
  one[4, 4] = True
  grown = grow(one, PARAMS.margin_px)
  assert PARAMS.margin_px == 12.0 and grown.sum() == 29 and grown[4, 7] and not grown[4, 8] and grown[6, 6] and not grown[6, 7]
  corner = np.zeros((9, 9), bool)
  corner[0, 0] = True
  assert not grow(corner, PARAMS.margin_px)[:, 5:].any()      # nothing wraps around the picture


def test_23b_the_margin_lies_inside_the_limits():
  m = S.model()
  c = np.full(270, 360)
  mask = cut_mask(c, m, "left", HALF, 0.0)
  assert not (mask & ~allowed_mask(m, "left", HALF, 0.0)).any()
  assert (mask & ~region(c, True, 480)).any()                # the margin is there


def test_24_pieces_as_the_own_car_filter():
  c = smooth_columns(True)
  view = ownmask.OutlineView("left", "front", 1920, 1080, (to_polygon(c, True).corners,))
  m = S.model()
  own = ownmask.OwnCarFilter(view, m, None)
  cut = LineCut(own.line_body.mask, m, "left", HALF)
  rng = np.random.default_rng(4)
  for _ in range(50):
    n = int(rng.integers(0, 40))
    us, vs = rng.uniform(-20, 1940, n), rng.uniform(-20, 1100, n)
    a, b = cut.cut(us, vs, 0.0).pieces, own.line(us, vs)
    assert len(a) == len(b) and all(np.array_equal(x, y) for x, y in zip(a, b, strict=True))
  assert not hasattr(LineCut, "box") and not hasattr(LineCut, "ignores") and not hasattr(LineCut, "evidence_against_free")


def test_25_polygon():
  zigzag = np.array([300 if r % 2 else 340 for r in range(270)])
  for c, car_right in ((zigzag, True), (479 - zigzag, False)):
    poly = to_polygon(c, car_right).corners
    assert 3 <= len(poly) <= 256
    doc = {"version": 1, "outlines": [{"side": "left", "view": "front", "width": 1920, "height": 1080, "polygons": [[list(p) for p in poly]]}]}
    assert ownmask.parse_outlines(doc).view("left", "front") is not None
  for car_right in (True, False):
    c = smooth_columns(car_right)
    view = ownmask.OutlineView("left", "front", 1920, 1080, (to_polygon(c, car_right).corners,))
    mask = ownmask.BodyMask(view, 0.0, False).mask
    first = mask.argmax(1) if car_right else 479 - mask[:, ::-1].argmax(1)
    assert np.abs(first - c).max() <= 1


def outside_of(cut, us, vs, *error):
  """the two near-edge parts of one call."""
  got = cut.cut(us, vs, *error)
  return got.outside, got.near_edge_unknown


def test_26_cut_outside_lists_only_points_outside_our_side():
  m = S.model()
  cut = LineCut(np.ones((270, 480), bool), m, "left", HALF)
  outside, inside = road_line(m, "left", 0.3, "front")[:10], road_line(m, "left", -0.3, "front")[:10]
  us, vs = zip(*(outside + inside), strict=True)
  assert outside_of(cut, us, vs, 0.0) == (list(range(len(outside))), True)
  assert outside_of(LineCut(np.zeros((270, 480), bool), m, "left", HALF), us, vs, 0.0) == ([], False)
  # with a stated angle error a point computed just inside may be a curb outside
  near = road_line(m, "left", -0.05, "front")[16:28]
  us, vs = zip(*near, strict=True)
  assert outside_of(cut, us, vs, 0.0) == ([], False) and outside_of(cut, us, vs, 1.0) == (list(range(len(near))), True)


def test_26b_cut_outside_without_a_usable_error_knows_nothing():
  m = S.model()
  cut = LineCut(np.ones((270, 480), bool), m, "left", HALF)
  us, vs = zip(*road_line(m, "left", -0.3, "front")[:10], strict=True)
  none = LineCut(np.zeros((270, 480), bool), m, "left", HALF)
  for error in (None, float("nan"), float("inf"), -0.1, MOST + 0.01, "1"):
    assert outside_of(cut, us, vs, error) == (list(range(10)), True), error
    assert outside_of(none, us, vs, error) == ([], True), error
    assert [list(x) for x in none.cut(us, vs, error).pieces] == [list(range(10))]
  with pytest.raises(TypeError):
    cut.cut(us, vs)
  near = road_line(m, "left", -0.0005, "front")[16:28]            # the error is rounded up, as in the mask
  us, vs = zip(*near, strict=True)
  assert cut.cut(us, vs, 0.0001).outside == cut.cut(us, vs, 0.1).outside != cut.cut(us, vs, 0.0).outside


def test_26c_one_call_gives_the_pieces_and_the_near_edge_flag():
  """there is no way to the pieces without the flag."""
  m = S.model()
  mask = np.zeros((270, 480), bool)
  points = road_line(m, "left", 0.3, "front")[:12]
  us, vs = zip(*points, strict=True)
  mask[ownmask.mask_cell(us[5], vs[5], 1920, 1080, mask.shape)] = True
  cut = LineCut(mask, m, "left", HALF)
  pieces, unknown, outside = cut.cut(us, vs, 0.0)                  # all three, or the unpacking fails
  off = [i for i, (u, v) in enumerate(points) if not cut._on_body(u, v)]
  assert [int(i) for x in pieces for i in x] == off and 5 not in off and len(pieces) == 2
  assert unknown is True and 5 in outside and len(outside) == len(points) - len(off)
  assert bool(cut.cut((), (), 0.0))                                 # never false as a value
  again = cut.cut(iter(us), iter(vs), 0.0)                          # points that can be read only once
  assert again.outside == outside and [list(x) for x in again.pieces] == [list(x) for x in pieces]
  assert [n for n in dir(cut) if not n.startswith("_") and callable(getattr(cut, n)) and n != "model"] == ["cut"]


def test_40_the_unlimited_outline_is_not_a_polygon_to_a_filter():
  outline = to_polygon(smooth_columns(True), True)
  assert isinstance(outline, UnlimitedOutline) and not isinstance(outline, (list, tuple))
  with pytest.raises(TypeError):
    len(outline)
  with pytest.raises(TypeError):
    iter(outline)
  doc = {"version": 1, "outlines": [{"side": "left", "view": "front", "width": 1920, "height": 1080, "polygons": [outline]}]}
  with pytest.raises(ValueError):
    ownmask.load_outlines(doc)
  with pytest.raises(TypeError):
    ownmask.OwnCarFilter(ownmask.OutlineView("left", "front", 1920, 1080, (outline,)), S.model(), None)
  with pytest.raises(TypeError):
    ownmask.BodyMask(ownmask.OutlineView("left", "front", 1920, 1080, (outline,)))


def test_41_the_wider_gates_add_no_cell():
  for side, role in (("left", "front"), ("right", "rear")):
    m = S.model(role, side)
    at_one = allowed_mask(m, side, HALF, 1.0)
    for error in (PARAMS.gate_yaw_std_deg, PARAMS.gate_roll_std_deg):
      assert not (allowed_mask(m, side, HALF, error) & ~at_one).any()
  assert PARAMS.limit_deg == 1.0 and PARAMS.limit_m == 0.10


def test_20c_cells_without_a_ray_are_never_allowed():
  m = S.model()
  m.lens = calibration.Lens(560.0, 560.0, 959.5, 539.5, (-0.1, 0.0, 0.0, 0.0), 80.0)      # no angle for the far corners
  _, _, bad, _ = geometry(m, "left")
  assert bad.sum() > 100 and not (allowed_mask(m, "left", HALF, 0.0) & bad).any()


def test_27_bad_inputs():
  m = S.model()
  c = np.full(270, 300)
  for columns in (c[:269], c.astype(float), np.full(270, 480), np.full(270, -1), np.zeros((270, 2), int), None):
    with pytest.raises(ValueError):
      cut_mask(columns, m, "left", HALF, 0.0)
  for error in (float("nan"), float("inf"), -0.1, MOST + 0.01):
    with pytest.raises(ValueError):
      cut_mask(c, m, "left", HALF, error)
  for bad in ({"side": "up"}, {"half_width": 0.0}, {"half_width": float("nan")}):
    with pytest.raises(ValueError):
      cut_mask(c, m, bad.get("side", "left"), bad.get("half_width", HALF), 0.0)
  with pytest.raises(ValueError):
    LineCut(np.zeros((269, 480), bool), m, "left", HALF)
  with pytest.raises(ValueError):
    cut_mask(c, S.model(height=-1.0), "left", HALF, 0.0)
  with pytest.raises(ValueError):
    to_polygon(np.full(270, 481), True)


def test_320_rows():
  """the grid comes from the camera model."""
  scene = S.Scene(lines=1280)
  from openpilot.starpilot.sidepod.bodylearn.learner import Learner
  lr = Learner(Prior(scene.model, "left"))
  drive = S.Drive(lr)
  drive.run(scene, 120)
  assert lr.state == "learned" and len(lr.columns) == 320 and S.error_px(lr.columns, scene, lr.prior) <= 12
  with pytest.raises(ValueError):
    lr.picture(1e6, 15.0, np.zeros((270, 480), np.uint8))
  mask = cut_mask(np.array(lr.columns), scene.model, "left", HALF, 0.0)
  assert mask.shape == (320, 480) and mask.any()
  cut = LineCut(mask, scene.model, "left", HALF)
  assert cut._on_body(1900.0, 1000.0) and len(to_polygon(np.array(lr.columns), True).corners) <= 256
  with pytest.raises(ValueError):
    cut_mask(np.full(270, 300), scene.model, "left", HALF, 0.0)
