"""What a learned outline may cut: the two limits, the margin inside them, line points only."""
from dataclasses import replace
import math

import numpy as np
import pytest

from openpilot.starpilot.sidepod import calibration, ownmask
from openpilot.starpilot.sidepod.bodylearn.cut import (LineCut, UnlimitedOutline, allowed_mask, cut_mask, grow, ray_error_deg, rounded_error,
                                                       stated_errors, to_polygon)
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


def rpy(e):
  return (e, e, e)


def worst_columns(model, side):
  """the worst possible stored line: everything is body."""
  front = bool(np.asarray(model.rotation(), float)[0, 2] > 0)
  return np.full(model.height // 4, 0 if front == (side == "left") else 479)


def with_mask(mask, model, side, e=0.0):
  """a cut whose mask is set by the test."""
  cut = LineCut(worst_columns(model, side), model, side, HALF, S.ENDS, rpy(e))
  cut.mask = mask.copy()
  return cut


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
    cut = LineCut(np.full(270, 0 if side == "left" else 479), m, side, HALF, S.ENDS, rpy(0.0))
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
  cut = LineCut(worst_columns(m, side), m, side, HALF, S.ENDS, rpy(0.0))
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
  cut = with_mask(own.line_body.mask, m, "left")
  rng = np.random.default_rng(4)
  for _ in range(50):
    n = int(rng.integers(0, 40))
    us, vs = rng.uniform(-20, 1940, n), rng.uniform(-20, 1100, n)
    a, b = cut.cut(us, vs, rpy(0.0)).pieces, own.line(us, vs)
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
  ones, zeros = np.ones((270, 480), bool), np.zeros((270, 480), bool)
  cut = with_mask(ones, m, "left")
  outside, inside = road_line(m, "left", 0.3, "front")[:10], road_line(m, "left", -0.3, "front")[:10]
  us, vs = zip(*(outside + inside), strict=True)
  assert outside_of(cut, us, vs, rpy(0.0)) == (list(range(len(outside))), True)
  assert outside_of(with_mask(zeros, m, "left"), us, vs, rpy(0.0)) == ([], False)
  # with a stated angle error a point computed just inside may be a curb outside
  near = road_line(m, "left", -0.05, "front")[16:28]
  us, vs = zip(*near, strict=True)
  assert outside_of(cut, us, vs, rpy(0.0)) == ([], False)
  assert outside_of(with_mask(ones, m, "left", 1.0), us, vs, rpy(1.0)) == (list(range(len(near))), True)


def test_26b_a_cut_without_the_masks_error_removes_nothing():
  m = S.model()
  us, vs = zip(*road_line(m, "left", -0.3, "front")[:10], strict=True)
  cut = with_mask(np.ones((270, 480), bool), m, "left", 1.0)
  assert cut.cut(us, vs, rpy(1.0)).pieces == []                                  # it cuts them all when the errors fit
  wrong = [None, 1.0, "1", (1.0, 1.0), np.array([1.0, 1.0, 1.0]), (np.float64(1.0), 1.0, 1.0), (True, 1.0, 1.0), (1.0, float("nan"), 1.0),
           (1.0, 1.0, float("inf")), (-0.1, 1.0, 1.0), (PARAMS.gate_roll_std_deg + 0.01, 1.0, 1.0), (1.0, PARAMS.gate_pitch_std_deg + 0.01, 1.0),
           (1.0, 1.0, PARAMS.gate_yaw_std_deg + 0.01), rpy(0.8), rpy(1.11), (1.0, 1.0, 1.2), (1.2, 1.0, 1.0)]
  for error in wrong:
    got = cut.cut(us, vs, error)
    assert got.refused is True and got.near_edge_unknown is True and got.outside == got.beside == got.above == [], error
    assert [list(x) for x in got.pieces] == [list(range(10))], error
    none = cut.cut((), (), error)
    assert none.refused is True and none.near_edge_unknown is True
  same = cut.cut(us, vs, (0.95, 1.3, 1.0))                                      # the same rounded error; pitch does not enter the mask
  assert same.pieces == [] and same.refused is False
  assert cut.cut(us, vs, rpy(1.0)).refused is False and cut.cut((), (), rpy(1.0)).refused is False
  with pytest.raises(TypeError):
    cut.cut(us, vs)
  with pytest.raises(ValueError):
    cut.cut(us, vs[:-1], None)
  for error in wrong[:13]:
    with pytest.raises(ValueError):
      LineCut(worst_columns(m, "left"), m, "left", HALF, S.ENDS, error)
  built = LineCut(worst_columns(m, "left"), m, "left", HALF, S.ENDS, (0.3, 2.0, 0.7))
  assert np.array_equal(built.mask, cut_mask(worst_columns(m, "left"), m, "left", HALF, 0.7))


def test_26d_the_errors_are_rounded_up_and_each_has_its_own_gate():
  assert stated_errors((0.01, 0.0, 0.3)) == pytest.approx((0.1, 0.0, 0.3))
  assert stated_errors([2.25, 2.25, 2.0]) == pytest.approx((2.3, 2.3, 2.0))
  assert stated_errors((2.0, 2.0, 2.01)) is None


def test_26e_the_ray_error_counts_all_three_angles():
  assert ray_error_deg((0.0, 0.0, 0.0), 30.0) == 0.0
  for one in ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)):
    assert ray_error_deg(one, 30.0) == pytest.approx(1.0)
  assert ray_error_deg((1.0, 1.0, 1.0), 0.0) == pytest.approx(math.sqrt(3.0 + 2.0 * math.sin(math.radians(1.0))))
  assert ray_error_deg((2.0, 0.0, 2.0), 30.0) == pytest.approx(math.sqrt(12.0)) == ray_error_deg((2.0, 0.0, 2.0), -30.0)
  # it is a bound: turn the three angles of real models by the full errors, every sign, and no ray moves farther
  for pitch in (0.0, 15.0, 30.0, 45.0):
    told = S.model(yaw=50.0, pitch=pitch, roll=7.0)
    for sr in (-1, 1):
      for sp in (-1, 1):
        for sy in (-1, 1):
          true = S.model(yaw=50.0 + 2.0 * sy, pitch=pitch + 2.25 * sp, roll=7.0 + 2.25 * sr)
          turn = math.degrees(math.acos((np.trace(told.rotation().T @ true.rotation()) - 1.0) / 2.0))
          assert turn <= ray_error_deg((2.25, 2.25, 2.0), pitch) + 1e-9, (pitch, sr, sp, sy)


def test_26f_the_flag_is_about_the_ray_not_its_azimuth():
  """a steep ray near the car: its angle to the plane through our side decides, which is much less than its turn on the ground."""
  m = S.model(pitch=45.0, lateral=HALF)                      # the lens on our side line: the plane is the upright one through the lens
  R, p = m.rotation(), np.array(m.position, float)
  e = 1.0
  off = ray_error_deg(rpy(e), 45.0)
  cut = with_mask(np.ones((270, 480), bool), m, "left", e)
  for share, listed in ((0.9, True), (1.1, False)):
    inward, down = math.radians(share * off), math.radians(70.0)
    d = np.array([math.cos(down) * math.cos(inward), -math.sin(inward), -math.sin(down) * math.cos(inward)])
    u, v = m.ray_to_pixel(R.T @ d)
    assert 0 <= u < 1920 and 0 <= v < 1080
    assert bool(cut.cut((u,), (v,), rpy(e)).outside) is listed, share
  assert p[1] == HALF


def test_26g_above_the_horizon():
  """a point computed above the horizon can be road within the error: listed.  Well above it, or well inside our side, it cannot."""
  m = S.model(pitch=30.0, yaw=60.0)
  R = m.rotation()
  cut = with_mask(np.ones((270, 480), bool), m, "left", 1.0)
  off = ray_error_deg(rpy(1.0), 30.0)
  for up, out, listed in ((0.5 * off, 5.0, True), (0.9 * off, 0.0, True), (1.2 * off, 5.0, False), (0.0, -2.0 * off, False), (-10.0, 5.0, True)):
    el, a = math.radians(up), math.radians(out)
    d = np.array([math.cos(el) * math.cos(a), math.cos(el) * math.sin(a), math.sin(el)])
    u, v = m.ray_to_pixel(R.T @ d)
    assert 0 <= u < 1920 and 0 <= v < 1080, (up, out)
    assert bool(cut.cut((u,), (v,), rpy(1.0)).outside) is listed, (up, out)


def test_26c_one_call_gives_the_pieces_and_the_near_edge_flag():
  """there is no way to the pieces without the flag."""
  m = S.model()
  mask = np.zeros((270, 480), bool)
  points = road_line(m, "left", 0.3, "front")[:12]
  us, vs = zip(*points, strict=True)
  mask[ownmask.mask_cell(us[5], vs[5], 1920, 1080, mask.shape)] = True
  cut = with_mask(mask, m, "left")
  pieces, unknown, outside, beside, above, refused = cut.cut(us, vs, rpy(0.0))   # all six, or the unpacking fails
  assert refused is False
  off = [i for i, (u, v) in enumerate(points) if not cut._on_body(u, v)]
  assert [int(i) for x in pieces for i in x] == off and 5 not in off and len(pieces) == 2
  assert unknown is True and 5 in outside and len(outside) == len(points) - len(off)
  assert bool(cut.cut((), (), rpy(0.0)))                            # never false as a value
  again = cut.cut(iter(us), iter(vs), rpy(0.0))                     # points that can be read only once
  assert again.outside == outside and [list(x) for x in again.pieces] == [list(x) for x in pieces]
  assert [n for n in dir(cut) if not n.startswith("_") and callable(getattr(cut, n)) and n != "model"] == ["cut"]


def pixel(m, x, y):
  """the sensor pixel of the road point (x, y)."""
  ray = m.rotation().T @ (np.array([x, y, 0.0]) - np.array(m.position, float))
  return m.ray_to_pixel(ray / np.linalg.norm(ray))


def counts(got):
  return len(got.outside), len(got.beside), len(got.above)


def test_44_the_counts_are_those_of_the_line_given():
  """0, 1, 2 and many listed points, a line wholly inside, one ahead of our car, one above the horizon: every line its own numbers, and any
  listed point anywhere is the flag."""
  m = S.model()
  cut = with_mask(np.ones((270, 480), bool), m, "left", 0.5)
  rear, front = S.ENDS
  assert rear < m.position[0] < front - 1.0
  near, far = m.position[0] + 1.0, front + 3.0                 # beside our car, ahead of it
  out, inside = HALF + 0.3, HALF - 0.2
  up = math.radians(0.2)                                       # just above the horizon, outward
  horizon = m.ray_to_pixel(m.rotation().T @ np.array([math.cos(up) * math.cos(1.0), math.cos(up) * math.sin(1.0), math.sin(up)]))
  lines = {"inside": [pixel(m, x, inside) for x in np.linspace(near, far, 9)],
           "one": [pixel(m, near, out), *(pixel(m, x, inside) for x in (near, far))],
           "two": [pixel(m, near, inside), pixel(m, near, out), pixel(m, near + 0.5, out)],
           "many": [pixel(m, x, out) for x in np.linspace(near, front - 0.01, 12)],
           "ahead": [pixel(m, x, out) for x in np.linspace(front + 0.01, far, 7)],
           "across the front end": [pixel(m, x, out) for x in (front - 0.05, front - 0.01, front + 0.01, front + 0.05)],
           "above": [horizon] * 3, "nothing": []}
  want = {"inside": (0, 0, 0), "one": (1, 1, 0), "two": (2, 2, 0), "many": (12, 12, 0), "ahead": (7, 0, 0),
          "across the front end": (4, 2, 0), "above": (3, 0, 3), "nothing": (0, 0, 0)}
  total, flags = 0, []
  for name, points in [*lines.items(), *reversed(lines.items())]:          # in both orders: nothing is carried from line to line
    assert all(0 <= u < 1920 and 0 <= v < 1080 for u, v in points), name
    us, vs = zip(*points, strict=True) if points else ((), ())
    got = cut.cut(us, vs, rpy(0.5))
    assert counts(got) == want[name], name
    assert got.refused is False, name                                       # also with points listed
    assert got.near_edge_unknown is (len(got.outside) > 0), name
    total += len(got.outside)
    flags.append(got.near_edge_unknown)
  assert total == 2 * sum(w[0] for w in want.values()) and any(flags) is (total > 0)


def test_44b_the_rear_end_and_the_ends_given():
  m = S.model("rear", yaw=120.0)
  rear, front = S.ENDS
  points = [pixel(m, x, HALF + 0.3) for x in (rear + 0.05, rear - 0.05)]
  us, vs = zip(*points, strict=True)
  assert with_mask(np.ones((270, 480), bool), m, "left").cut(us, vs, rpy(0.0)).beside == [0]
  for ends in (None, (1.0,), (1.0, 1.0), (4.0, -1.0), (-1.0, float("inf")), (float("nan"), 4.0), np.array([-1.0, 4.0]), (-1.0, "4"),
               (np.float64(-1.0), 4.0), (-1.0, 4.0, 5.0)):
    with pytest.raises(ValueError):
      LineCut(worst_columns(m, "left"), m, "left", HALF, ends, rpy(0.0))


CEILINGS = (PARAMS.gate_roll_std_deg, PARAMS.gate_pitch_std_deg, PARAMS.gate_yaw_std_deg)


def made_up_mounting(rng):
  """-> (side, role, the model as told, the model as it really is, stated errors).  Mounted up to 15 degrees (and one) off nominal on each
  angle; the real angles differ from the told ones by at most the stated errors, on all three at once, often by exactly them."""
  side, role = ("left", "right")[rng.integers(2)], ("front", "rear")[rng.integers(2)]
  off = lambda: float(rng.choice([-15, -10, -5, 0, 5, 10, 15]) + rng.uniform(-1, 1))
  yaw, pitch, roll = (45.0 if role == "front" else 135.0) + off(), 30.0 + off(), off()
  height, lateral = float(rng.uniform(0.7, 1.2)), float(HALF + rng.uniform(-0.05, 0.15))
  std = CEILINGS if rng.random() < 0.5 else tuple(float(rng.uniform(0, c)) for c in CEILINGS)
  signs = rng.choice([-1.0, 1.0], 3) if rng.random() < 0.6 else rng.uniform(-1, 1, 3)
  er, ep, ey = (float(s) * x for s, x in zip(signs, std, strict=True))
  told = S.model(role, side, yaw=yaw, pitch=pitch, roll=roll, height=height, lateral=lateral)
  true = S.model(role, side, yaw=yaw + ey, pitch=pitch + ep, roll=roll + er, height=height, lateral=lateral)
  return side, role, told, true, std


def real_curb(true, side, role, gap, ahead):
  """sensor pixels at which the camera really sees the road points `gap` m outside our side, `ahead` m ahead of the lens (behind for the
  rear camera)."""
  R, p = true.rotation(), np.array(true.position, float)
  sign, way = 1.0 if side == "left" else -1.0, 1.0 if role == "front" else -1.0
  world = np.c_[p[0] + way * ahead, np.full(len(ahead), sign * (HALF + gap)), np.zeros(len(ahead))] - p
  rays = (world / np.linalg.norm(world, axis=1)[:, None]) @ R
  out = []
  for ray in rays:
    if ray[2] <= 0.1:                                          # beyond the lens model
      continue
    u, v = true.ray_to_pixel(ray)
    if -0.5 <= u <= true.width - 0.5 and -0.5 <= v <= true.height - 0.5:
      out.append((u, v))
  return out


AHEAD = np.geomspace(1.0, 30.0, 45)


def test_43_no_real_curb_point_is_cut_without_being_listed():
  """made-up mountings, seeded; the worst stored line; curbs 0.05 to 0.30 m beside us, 1 to 30 m away."""
  rng = np.random.default_rng(20301)
  cut_points = curbs = 0
  for n in range(120):
    side, role, told, true, std = made_up_mounting(rng)
    cut = LineCut(worst_columns(told, side), told, side, HALF, S.ENDS, std)
    for gap in (0.05, float(rng.uniform(0.05, 0.30)), 0.30):
      points = real_curb(true, side, role, gap, AHEAD)
      if not points:
        continue
      us, vs = zip(*points, strict=True)
      got = cut.cut(us, vs, std)
      gone = [i for i, (u, v) in enumerate(points) if cut._on_body(u, v)]
      assert set(gone) <= set(got.outside), (n, side, role, std, gap)
      assert got.near_edge_unknown is bool(got.outside) and (got.near_edge_unknown or not gone)
      assert len(got.outside) > 0 or not gone                                  # the count of THIS line
      assert set(got.beside) | set(got.above) <= set(got.outside) and not set(got.beside) & set(got.above)
      cut_points += len(gone)
      curbs += bool(gone)
  assert cut_points > 300 and curbs > 40, (cut_points, curbs)          # the case that is tested does happen


def test_43b_the_flag_is_not_always_on():
  """body points farther inside than any stated error reaches raise nothing, also at the ceilings."""
  for side, role in (("left", "front"), ("right", "rear")):
    m = S.model(role, side)
    prior = Prior(m, side)
    cut = LineCut(worst_columns(m, side), m, side, HALF, S.ENDS, CEILINGS)
    deep = np.argwhere(cut.mask & (prior.a < -8.0))
    near = np.argwhere(cut.mask & (prior.a > -1.0) & (prior.el < -5.0))
    assert len(deep) > 1000 and len(near) > 10
    for cells, listed in ((deep[::37], False), (near, True)):
      us, vs = (cells[:, 1] + 0.5) * 4 - 0.5, (cells[:, 0] + 0.5) * 4 - 0.5
      got = cut.cut(us, vs, CEILINGS)
      assert bool(got.outside) is listed and got.near_edge_unknown is listed, (side, role, listed)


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
    LineCut(np.full(269, 300), m, "left", HALF, S.ENDS, rpy(0.0))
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
  cut = LineCut(np.array(lr.columns), scene.model, "left", HALF, S.ENDS, rpy(0.0))
  assert cut._on_body(1900.0, 1000.0) and len(to_polygon(np.array(lr.columns), True).corners) <= 256
  with pytest.raises(ValueError):
    cut_mask(np.full(270, 300), scene.model, "left", HALF, 0.0)
