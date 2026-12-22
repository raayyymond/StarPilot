"""Birds-eye projection math and scene building, without a GL context."""
import ctypes
import math
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.selfdrive.ui.onroad import birds_eye_math as bem

RECT = SimpleNamespace(x=100.0, y=50.0, width=520.0, height=650.0)


STREAM = SimpleNamespace(x=0.0, y=0.0, width=1280.0, height=720.0)


def _row(x, cfg=bem.DEFAULT_CONFIG, z=0.0) -> float:
  return float(bem.car_to_widget(np.array([[x, 0.0, z]]), STREAM, cfg)[0, 1])


def test_the_camera_is_fixed_above_and_behind_the_car_with_the_horizon_in_view():
  cfg = bem.DEFAULT_CONFIG
  view = bem.view_params(STREAM, cfg)
  assert view.position == (-20.0, 0.0, 9.5)
  assert view.focal == pytest.approx(360 / math.tan(math.radians(cfg.fov / 2)))
  pts = bem.car_to_widget(np.array([[cfg.x_min, 0.0]]), RECT, cfg)
  assert pts[0] == pytest.approx([RECT.x + RECT.width / 2, RECT.y + RECT.height], abs=1e-3), 'x_min is the bottom edge'
  assert cfg.x_min == view.x_min == pytest.approx(-6.4, abs=0.1), 'the rear bumper (-3.1 m) is inside it'
  horizon = _row(1e7)
  assert 0.05 * STREAM.height < horizon < 0.15 * STREAM.height, 'the horizon is a little below the top edge'
  assert horizon < _row(bem.FOG_END) < _row(50.0) < _row(0.0), 'so all of the road is in view at every speed'
  assert float(bem.meters_per_pixel(30.0, view)) == pytest.approx(1 / float(bem.scale_at(30.0, view)))
  # scale_at and depth_scale_at are the pixel derivatives of the projection.
  wide = bem.car_to_widget(np.array([[30.0, 0.0], [30.0, 1.0], [31.0, 0.0]]), STREAM, cfg, view).astype(np.float64)
  assert wide[1, 0] - wide[0, 0] == pytest.approx(float(bem.scale_at(30.0, view)), rel=1e-4)
  assert wide[0, 1] - wide[2, 1] == pytest.approx(float(bem.depth_scale_at(30.5, view)), rel=1e-2)
  assert wide[0, 1] == pytest.approx(wide[1, 1]), 'no roll: a sideways step stays on its pixel row'
  assert _row(30.0, z=1.5) < _row(30.0), 'a point above the road is drawn higher than the road under it'


def test_pulling_back_shows_more_road_behind_the_car_at_the_same_angle():
  cfg = bem.DEFAULT_CONFIG
  back = bem.BirdsEyeConfig(pull_back=12.0)
  assert back.x_min == pytest.approx(cfg.x_min - 12.0) and back.x_min < -3.1 - 15.0, '15 m behind the rear bumper'
  assert _row(back.x_min, back) == pytest.approx(STREAM.height, abs=1e-3)
  assert _row(1e7, back) == pytest.approx(_row(1e7), abs=0.01), 'the horizon does not move'
  assert bem.sample_grid(back)[0] < back.x_min, 'the lines still run off the bottom edge'


def test_fog_is_clear_near_the_car_and_total_at_its_end():
  xs = np.linspace(-10, 200, 400)
  f = bem.fog(xs)
  assert (f[xs <= bem.FOG_START] == 1).all() and (f[xs >= bem.FOG_END] == 0).all()
  assert (np.diff(f) <= 0).all() and float(np.abs(np.diff(f)).max()) < 0.02, 'gradual, no visible edge'


def test_line_rows_dissolve_into_the_fog_or_at_the_end_of_the_line():
  grid = bem.sample_grid()
  xs, _, valid, alpha = bem.line_rows(grid, np.zeros(grid.size), math.inf, -6.4)
  assert xs[-1] == bem.FOG_END and valid.all() and alpha == pytest.approx(bem.fog(xs)), 'data past the fog: only the fog ends it'
  assert (np.diff(xs) > 0).all() and np.abs(np.diff(alpha)).max() < 0.04
  xs, _, _, alpha = bem.line_rows(grid, np.zeros(grid.size), 30.0, -6.4)
  assert xs[-1] == 30.0 and alpha[-1] == 0.0 and alpha[0] == 1.0, 'a line that stops in clear air fades out there'
  assert np.abs(np.diff(alpha)).max() < 0.13


def test_straight_lines_stay_straight_and_farther_is_higher():
  cfg = bem.BirdsEyeConfig()
  # A straight diagonal on the ground stays collinear on screen (the ground maps through a homography).
  xs = np.linspace(0, 70, 8)
  pts = bem.car_to_widget(np.stack((xs, 0.1 * xs - 3), axis=1), RECT, cfg).astype(np.float64)
  a, b = pts[0], pts[-1]
  cross = (b[0] - a[0]) * (pts[:, 1] - a[1]) - (b[1] - a[1]) * (pts[:, 0] - a[0])
  assert np.abs(cross).max() / np.linalg.norm(b - a) < 0.5
  ys = bem.car_to_widget(np.stack((np.linspace(-6, 90, 50), np.zeros(50)), axis=1), RECT, cfg)[:, 1]
  assert np.all(np.diff(ys) < 0)
  # A lane keeps its side and converges toward the centre with distance.
  lane = bem.car_to_widget(np.array([[0.0, 1.8], [40.0, 1.8], [80.0, 1.8]]), RECT, cfg)[:, 0] - (RECT.x + RECT.width / 2)
  assert lane[0] > lane[1] > lane[2] > 0


def test_right_is_positive_and_scale_follows_the_rect_height():
  cfg = bem.BirdsEyeConfig()
  pts = bem.car_to_widget(np.array([[0.0, -2.0], [0.0, 2.0]]), RECT, cfg)
  assert pts[0, 0] < RECT.x + RECT.width / 2 < pts[1, 0]
  small = bem.view_params(SimpleNamespace(x=0, y=0, width=900, height=510), cfg)
  tall = bem.view_params(SimpleNamespace(x=0, y=0, width=900, height=1020), cfg)
  wide = bem.view_params(SimpleNamespace(x=0, y=0, width=1800, height=1020), cfg)
  assert float(bem.scale_at(20.0, tall)) == pytest.approx(2 * float(bem.scale_at(20.0, small)))
  assert float(bem.scale_at(20.0, wide)) == pytest.approx(float(bem.scale_at(20.0, tall))), 'a wider rect shows more road, not a larger one'
  assert wide.position == tall.position == small.position, 'the camera depends on the config, not on the rect'


def test_points_behind_the_camera_stay_finite():
  cfg = bem.BirdsEyeConfig()
  pts = bem.car_to_widget(np.array([[-500.0, 1.0], [-25.0, 0.0]]), RECT, cfg)
  assert np.isfinite(pts).all()


def test_resample_line_extends_back_and_marks_missing():
  grid = bem.sample_grid()
  ys = bem.resample_line([0, 10, 20], [1, 2, 3], grid)
  assert ys[grid < 0] == pytest.approx(1.0)
  assert np.isnan(ys[grid > 20]).all()
  assert bem.lateral_at(grid, ys, 15.0) == pytest.approx(2.5)
  stopped = bem.resample_line([0, 0, 0], [0, 0, 0], grid)
  assert np.isnan(stopped).all()


def test_sample_grid_is_increasing_and_spans_the_range():
  cfg = bem.BirdsEyeConfig()
  grid = bem.sample_grid(cfg)
  assert grid[0] < cfg.x_min and grid[-1] == bem.FOG_END
  assert np.all(np.diff(grid) > 0)
  assert np.diff(grid)[0] < np.diff(grid)[-2], 'coarser far away'


def test_ribbon_shape_and_left_first():
  centre = np.array([[100.0, 500.0], [100.0, 400.0], [100.0, 300.0]])
  poly = bem.ribbon(centre, 5.0)
  assert poly.shape == (6, 2)
  assert np.allclose(poly[:3, 0], 95.0), 'first chain is screen-left for an upward line'
  assert np.allclose(poly[3:, 0], 105.0)
  assert np.allclose(poly[3:, 1], [300, 400, 500])


def test_valid_runs():
  assert bem.valid_runs(np.array([False, True, True, False, True])) == [(1, 3), (4, 5)]
  assert bem.valid_runs(np.array([], dtype=bool)) == []


def test_lead_colour_shifts_to_red_with_ttc():
  assert bem.lead_color(40, 1.0) == bem.NEUTRAL_LEAD
  assert bem.lead_color(40, -5.0) == bem.NEUTRAL_LEAD  # 8 s
  amber = bem.lead_color(30, -10.0)  # 3 s
  assert amber == bem.CAUTION_LEAD
  assert bem.lead_color(10, -10.0) == bem.ALERT_LEAD  # 1 s
  assert bem.lead_color(3.0, 0.0) == bem.ALERT_LEAD, 'very close is red even when not closing'
  mid = bem.lead_color(30, -6.0)  # 5 s, between neutral and amber
  assert mid not in (bem.NEUTRAL_LEAD, bem.CAUTION_LEAD)
  assert bem.CAUTION_LEAD[2] < mid[2] < bem.NEUTRAL_LEAD[2]
  assert bem.time_to_collision(20, 0.0) == math.inf
  assert bem.time_to_collision(20, -4.0) == pytest.approx(5.0)


def test_labels_and_wheel_angle():
  assert bem.distance_label(32.4) == '32 m'
  assert bem.distance_label(10, metric=False) == '11 yd'
  assert bem.ego_wheel_angle(90.0) < 0 < bem.ego_wheel_angle(-90.0), 'left steering turns the glyph wheels left'
  assert abs(bem.ego_wheel_angle(1e4)) == pytest.approx(math.radians(35))
  assert bem.ego_wheel_angle(float('nan')) == 0.0


def test_car_outline_is_convex_and_rotates():
  hull = bem.car_outline(10.0, 0.0, 0.0)
  assert hull[:, 0].max() == pytest.approx(12.3) and hull[:, 1].max() == pytest.approx(0.95)
  turned = bem.car_outline(10.0, 0.0, math.pi / 2)
  assert turned[:, 1].max() == pytest.approx(2.3)


def test_smooth_blends_and_accepts_new_shapes():
  a = np.array([0.0, 0.0, np.nan])
  b = np.array([1.0, 2.0, 3.0])
  out = bem.smooth(a, b, 0.5)
  assert out == pytest.approx([0.5, 1.0, 3.0])
  assert bem.smooth(None, b, 0.5) == pytest.approx(b)
  assert bem.smooth(np.zeros(2), b, 0.5) == pytest.approx(b)


def _xyz(xs, ys):
  return SimpleNamespace(x=list(xs), y=list(ys), z=[0.0] * len(xs))


def _model(lead_prob=0.0, path_y=0.0):
  xs = np.linspace(0, 120, 33)
  return SimpleNamespace(position=_xyz(xs, np.full(33, path_y)), acceleration=SimpleNamespace(x=[0.0] * 33),
                         laneLines=[_xyz(xs, np.full(33, off)) for off in (-5.4, -1.8, 1.8, 5.4)], laneLineProbs=[.5, .9, .9, .5],
                         roadEdges=[_xyz(xs, np.full(33, off)) for off in (-7, 7)], roadEdgeStds=[.2, .3],
                         leadsV3=[SimpleNamespace(prob=lead_prob, x=[31.5], y=[0.2], v=[20.0])])


def test_scene_keeps_last_good_frame_and_merges_leads():
  # The renderer module imports raylib but needs no window for ingest().
  from openpilot.selfdrive.ui.onroad.birds_eye_renderer import BirdsEyeRenderer, scene_leads
  radar = SimpleNamespace(leadOne=SimpleNamespace(present=True, dRel=30.0, yRel=-0.3, vRel=-2.0),
                          leadTwo=SimpleNamespace(present=False, dRel=0.0, yRel=0.0, vRel=0.0))
  leads = scene_leads(radar, _model(lead_prob=0.9))
  assert len(leads) == 1 and leads[0].radar and leads[0].y == pytest.approx(0.3), 'radar yRel is left-positive'
  leads = scene_leads(None, _model(lead_prob=0.9))
  assert len(leads) == 1 and not leads[0].radar and leads[0].d_rel == pytest.approx(30.0)
  assert scene_leads(None, _model(lead_prob=0.2)) == []

  view = BirdsEyeRenderer(text=object())
  view.ingest(_model(), radar, SimpleNamespace(steeringAngleDeg=5.0, leftBlinker=True, rightBlinker=False), engaged=True)
  assert view.scene.valid and view.scene.engaged and view.scene.left_blinker
  before = view.scene.lanes[1].copy()
  view.ingest(None, None, None)
  assert np.array_equal(view.scene.lanes[1], before, equal_nan=True), 'no model keeps the last good road'
  view.ingest(_model(path_y=1.0), radar, None)
  path = view.scene.path[np.isfinite(view.scene.path)]
  assert 0.0 < path[0] < 1.0, 'a new frame is blended in, not jumped to'


class _SM(dict):
  def __init__(self, services, frame, updated):
    super().__init__(services)
    self.valid = dict.fromkeys(services, True)
    self.recv_frame = dict.fromkeys(services, frame)
    self.updated = dict.fromkeys(services, updated)


def test_poll_accepts_only_fresh_model():
  from openpilot.selfdrive.ui.onroad.birds_eye_renderer import BirdsEyeRenderer
  radar = SimpleNamespace(leadOne=SimpleNamespace(present=False, dRel=0, yRel=0, vRel=0), leadTwo=SimpleNamespace(present=False, dRel=0, yRel=0, vRel=0))
  services = {'modelV2': _model(), 'radarState': radar, 'carState': SimpleNamespace(steeringAngleDeg=0.0, leftBlinker=False, rightBlinker=False),
              'selfdriveState': SimpleNamespace(enabled=True, experimentalMode=False), 'longitudinalPlan': SimpleNamespace(allowThrottle=False)}
  view = BirdsEyeRenderer(text=object())
  view.poll(_SM(services, frame=5, updated=True), started_frame=10)
  assert not view.scene.valid, 'data from before this drive is ignored'
  view.poll(_SM(services, frame=12, updated=True), started_frame=10)
  assert view.scene.valid and view.scene.engaged and not view.scene.allow_throttle


def test_ribbon_sides_matches_ribbon_on_each_run():
  rng = np.random.default_rng(0)
  centre = np.cumsum(rng.normal(size=(12, 2)), axis=0) * 10
  half = rng.uniform(1, 4, size=12)
  valid = np.array([True] * 5 + [False] + [True] * 2 + [False] + [True] * 3)
  left, right = bem.ribbon_sides(centre, half, valid)
  for start, end in bem.valid_runs(valid):
    poly = bem.ribbon(centre[start:end], half[start:end])
    n = end - start
    assert left[start:end] == pytest.approx(poly[:n], abs=1e-3)
    assert right[start:end] == pytest.approx(poly[n:][::-1], abs=1e-3)
  stacked_left, _ = bem.ribbon_sides(np.stack((centre, centre)), np.stack((half, half)), np.stack((valid, valid)))
  assert stacked_left[1] == pytest.approx(left), 'leading axes are independent ribbons'


def test_hls_to_rgb_matches_colorsys():
  import colorsys
  rng = np.random.default_rng(1)
  hue, light, sat = rng.uniform(0, 1, 50), rng.uniform(0, 1, 50), np.concatenate((rng.uniform(0, 1, 49), [0.0]))
  expected = np.array([colorsys.hls_to_rgb(*v) for v in zip(hue, light, sat, strict=True)])
  assert bem.hls_to_rgb(hue, light, sat) == pytest.approx(expected)


def _renderer_with_scene():
  from openpilot.selfdrive.ui.onroad.birds_eye_renderer import BirdsEyeRenderer
  view = BirdsEyeRenderer(text=SimpleNamespace(measure=lambda text, size: (10.0, 10.0), draw=lambda *args: None))
  radar = SimpleNamespace(leadOne=SimpleNamespace(present=True, dRel=30.0, yRel=0.0, vRel=-2.0),
                          leadTwo=SimpleNamespace(present=False, dRel=0.0, yRel=0.0, vRel=0.0))
  view.ingest(_model(), radar, SimpleNamespace(steeringAngleDeg=5.0, leftBlinker=False, rightBlinker=False), engaged=True)
  return view, radar


def _layers(view, rect=RECT):
  """(road, path) draws for the current scene, as draw() would fetch them."""
  reference = view._reference(rect.height)
  return view._road_draw(view.scene, reference), view._path_draw(view.scene, reference)


def _op_points(op) -> np.ndarray:
  """The (n, 2) points a DrawTriangleStrip/Fan op passes to C."""
  pointer = op[1]  # a ctypes view of the point array, or an address inside a shared one
  address = pointer if isinstance(pointer, int) else ctypes.addressof(pointer)
  return np.ctypeslib.as_array((ctypes.c_float * (2 * op[2])).from_address(address)).reshape(-1, 2).copy()


def _draw_ops(ops):
  """The C draw ops of an op list (without the trailing buffer keep-alive entry)."""
  from openpilot.selfdrive.ui.onroad import birds_eye_renderer as ber
  return [op for op in ops if op[0] is not ber._keep]


def test_scene_geometry_is_cached_until_an_input_changes():
  from openpilot.selfdrive.ui.onroad import birds_eye_renderer as ber
  view, radar = _renderer_with_scene()
  (road, path) = first = _layers(view)
  assert road.road and road.lines and path.strips, 'road, lines and path all produce ops'
  lines = _draw_ops(road.lines)
  assert all(op[0] is ber._raw.DrawTriangleStrip for op in lines), 'strips, not per-vertex quads'
  assert len(lines) + len(_draw_ops(road.road)) + len(_draw_ops(path.strips)) <= 220, 'the fog stays a couple of hundred C calls'
  assert not hasattr(view, '_overlay') and not hasattr(bem, 'overlay_bands'), 'no gradient is laid over the road'
  assert _layers(view)[0] is first[0] and _layers(view)[1] is first[1], 'an unchanged scene replays the cached ops'
  view.ingest(None, radar, None)
  assert _layers(view)[0] is first[0], 'leads and car state alone keep the road'
  moved = SimpleNamespace(x=40.0, y=10.0, width=900.0, height=RECT.height)
  assert _layers(view, moved)[0] is first[0], 'the ops are in meters: where the rect is and how wide does not matter'
  view.opacity = 0.5
  assert _layers(view)[0] is not first[0], 'opacity is part of the key'
  again = _layers(view)[0]
  assert _layers(view, SimpleNamespace(x=0.0, y=0.0, width=300.0, height=400.0))[0] is not again, 'so is the height (minimum widths)'
  again = _layers(view)
  view.ingest(_model(path_y=0.5), radar, None)
  assert _layers(view)[0] is not again[0] and _layers(view)[1] is not again[1], 'a new model frame rebuilds'
  again = _layers(view)[0]
  view.road_style = {'laneLines': '#FF8800C0'}
  assert _layers(view)[0] is not again, 'so does a lane color setting'


def test_one_strip_per_ribbon_run_and_per_vertex_only_for_row_colour_modes():
  view, _ = _renderer_with_scene()
  lane = view.scene.lanes[0].copy()
  lane[(view.scene.grid > 8) & (view.scene.grid < 16)] = np.nan  # a gap splits the line
  view.scene.lanes = [lane, *view.scene.lanes[1:]]
  whole = len(_draw_ops(_layers(_renderer_with_scene()[0])[0].lines))
  road, path = _layers(view)
  assert len(_draw_ops(road.lines)) == whole + 1, 'the line with a gap is one strip more'
  assert path.strips and not path.quads, 'a single-colour path is strips'
  assert len(_draw_ops(path.strips)) <= 30, 'the stepped fade stays a few dozen calls'
  view.ingest(None, None, None, experimental=True)
  view.scene.path_accel = np.full(view.scene.grid.size, 1.0)
  _, path = _layers(view)
  assert path.quads and not path.strips, 'the experimental accel tint keeps per-vertex colours'
  assert len(path.quads) % 6 == 0


def _fan_colors(ops):
  return [(op[3].r, op[3].g, op[3].b, op[3].a) for op in _draw_ops(ops)]


def _drawn_faces(ops, car, mesh) -> set:
  """The mesh face indices one car's op list draws, read back from each fan's place in the shared point buffer."""
  base = ops[-1][1].ctypes.data
  return {mesh.starts.index((op[1] - base) // 8 - car * mesh.index.size) for op in _draw_ops(ops)}


def test_car_bodies_draw_only_the_faces_that_look_toward_the_camera():
  from openpilot.selfdrive.ui.onroad import birds_eye_renderer as ber
  stream = SimpleNamespace(x=0.0, y=0.0, width=1280.0, height=720.0)
  view = bem.view_params(stream, bem.DEFAULT_CONFIG)
  mesh = ber._car_mesh(ber.LEAD_LENGTH, ber.LEAD_WIDTH)
  assert mesh.vertices[:, 0].min() == pytest.approx(-2.31) and mesh.vertices[:, 0].max() == pytest.approx(2.3), '4.6 m plus the lights'
  assert np.ptp(mesh.vertices[:, 1]) == pytest.approx(1.9) and mesh.vertices[:, 2].max() == ber.ROOF_HEIGHT
  assert np.allclose(np.linalg.norm(mesh.normals, axis=1), 1.0)
  up = mesh.normals[:, 2] > 0.99
  assert up.sum() == 2 and [mesh.parts[i] for i in np.flatnonzero(up)] == [ber.BODY, ber.BODY], 'the deck and the roof face up'
  body, glass, light = ((200, 100, 50), 255), ((10, 20, 30), 255), ((250, 0, 0), 255)
  cars, screens = ber.BirdsEyeRenderer._cars(view, [(40.0, 0.0, 0.0), (40.0, -9.0, 0.0), (40.0, 9.0, 0.0)], mesh, [(body, glass, light)] * 3)
  assert screens.shape == (3, mesh.vertices.shape[0], 2)
  ahead, left, right = (_draw_ops(ops) for ops in cars)
  assert all(op[0] is ber._raw.DrawTriangleFan for op in ahead)
  assert len(ahead) < len(mesh.parts), 'the front of a car ahead is not drawn'
  assert _fan_colors(ahead).count((250, 0, 0, 255)) == 2, 'both tail lights, unshaded'
  left_wall, right_wall, front_wall = 1, 5, 7  # hull edges: the two flanks and the nose
  faces = [_drawn_faces(ops, car, mesh) for car, ops in enumerate(cars)]
  assert not faces[0] & {left_wall, right_wall, front_wall}, 'dead ahead: neither flank, and never the nose'
  assert right_wall in faces[1] and left_wall not in faces[1], 'a car to the left shows its right flank'
  assert left_wall in faces[2] and right_wall not in faces[2], 'and one to the right its left flank'
  assert len(left) == len(right)
  shades = {color for color in _fan_colors(ahead) if color[2] != 0 and color[0] > color[1] > color[2] and color[0] > 100}
  assert len(shades) >= 2, 'faces are shaded by their normals: the roof is brighter than the rear'
  # Hidden parts: a palette alpha of zero drops that part's faces.
  cars, _ = ber.BirdsEyeRenderer._cars(view, [(40.0, 0.0, 0.0)], mesh, [(body, (glass[0], 0), light)])
  assert len(_draw_ops(cars[0])) < len(ahead)


def test_the_ego_tail_lights_follow_braking(monkeypatch):
  from openpilot.selfdrive.ui.onroad import birds_eye_renderer as ber
  view, _ = _renderer_with_scene()
  drawn = []
  monkeypatch.setattr(ber, '_run', lambda ops: drawn.append(_fan_colors(ops)))
  camera = bem.view_params(RECT, view.config)
  view._ego(view.scene, camera)
  assert (*ber.EGO_LIGHT, 255) in drawn[-1] and (*ber.EGO_BRAKE, 255) not in drawn[-1]
  car = SimpleNamespace(steeringAngleDeg=0.0, leftBlinker=False, rightBlinker=False, vEgo=20.0, aEgo=-0.4, brakePressed=True)
  view.ingest(None, None, car)
  view._ego(view.scene, camera)
  assert drawn[-1].count((*ber.EGO_BRAKE, 255)) == 2, 'the brake pedal lights them'
  car.brakePressed, car.aEgo = False, ber.BRAKE_LIGHT_ACCEL - 0.5
  view.ingest(None, None, car)
  assert view.scene.braking, 'so does a firm deceleration without the pedal (openpilot braking)'
  car.aEgo = 0.0
  view.ingest(None, None, car)
  assert not view.scene.braking


def _text_recorder():
  drawn = []
  return SimpleNamespace(measure=lambda text, size: (0.5 * size * len(text), size), draw=lambda text, size, *a: drawn.append((text, size))), drawn


def test_label_font_is_about_twice_the_first_version():
  from openpilot.selfdrive.ui.onroad.birds_eye_renderer import BirdsEyeRenderer
  view = BirdsEyeRenderer(text=object())
  stream = SimpleNamespace(x=0.0, y=0.0, width=1280.0, height=720.0)
  old = max(15.0, min(26.0, stream.height * 0.026))
  assert view._font_size(stream) == pytest.approx(2 * old, rel=0.05)
  assert view._font_size(SimpleNamespace(height=200.0)) >= 30.0
  assert view._font_size(SimpleNamespace(height=4000.0)) <= 54.0
  assert view._font_size(stream) == bem.label_font_size(stream.height)


def test_ego_lane_lines_follow_the_lateral_state():
  from openpilot.selfdrive.ui.onroad import birds_eye_renderer as ber
  from openpilot.starpilot.lateral.lane_feedback import BLUE
  assert ber.LANE_CENTERING_LANE == BLUE
  view, radar = _renderer_with_scene()

  def colors():
    lanes = view._line_styles(view.scene)[len(view.scene.edges):]
    return [line[3] for line in lanes]

  idle = colors()
  assert ber.LAT_ACTIVE_LANE not in idle and BLUE not in idle
  first = _layers(view)[0]
  view.ingest(None, radar, None, lat_active=True)
  assert colors()[1:3] == [ber.LAT_ACTIVE_LANE] * 2, 'the ego lane own lines turn green'
  assert colors()[0] == idle[0] and colors()[3] == idle[3], 'the outer lines keep their color'
  green = _layers(view)[0]
  assert green is not first, 'the lateral state is part of the scene cache key'
  assert _layers(view)[0] is green, 'and an unchanged state still replays the cache'
  view.ingest(None, radar, None, lane_centering_direction=-1)
  assert colors()[1:3] == [BLUE, ber.LAT_ACTIVE_LANE], 'only the left line, the side being corrected toward, is blue'
  left = _layers(view)[0]
  assert left is not green, 'the direction is part of the scene cache key'
  view.ingest(None, radar, None, lane_centering_direction=1)
  assert colors()[1:3] == [ber.LAT_ACTIVE_LANE, BLUE], 'then only the right line'
  assert _layers(view)[0] is not left
  view.ingest(None, radar, None, lat_active=False)
  assert colors() == idle, 'centering without lateral control is not shown'


def _lateral_sm(frame, lat_active, applied, now_ns, fresh_ns=None):
  services = {'modelV2': _model(), 'carControl': SimpleNamespace(latActive=lat_active),
              'starpilotLateralState': SimpleNamespace(laneCentering=SimpleNamespace(
                version=1, lateralActive=lat_active, requestedCorrection=applied, appliedCorrection=applied,
                modelMonoTime=now_ns - 1000, carControlMonoTime=now_ns - 1000, reason='ok'))}
  sm = _SM(services, frame=frame, updated=True)
  sm.alive = dict.fromkeys(services, True)
  sm.logMonoTime = dict.fromkeys(services, now_ns - 1000 if fresh_ns is None else fresh_ns)
  return sm


def test_poll_reads_lateral_active_and_lane_centering():
  from openpilot.selfdrive.ui.onroad.birds_eye_renderer import BirdsEyeRenderer
  now = 10_000_000_000
  view = BirdsEyeRenderer(text=object())
  view.clock_ns = lambda: now
  view.poll(_lateral_sm(12, True, 0.0, now), started_frame=10)
  assert view.scene.lat_active and view.scene.lane_centering_direction == 0, 'active with no applied correction is green'
  view.poll(_lateral_sm(12, True, 0.001, now), started_frame=10)
  assert view.scene.lat_active and view.scene.lane_centering_direction == 1
  view.poll(_lateral_sm(12, True, -0.001, now), started_frame=10)
  assert view.scene.lat_active and view.scene.lane_centering_direction == -1, 'the sign is carried, not just on/off'
  view.poll(_lateral_sm(12, True, 0.001, now, fresh_ns=now - 1_000_000_000), started_frame=10)
  assert view.scene.lat_active and view.scene.lane_centering_direction == 0, 'a stale lane-centering message is not blue'
  view.poll(_lateral_sm(12, False, 0.0, now), started_frame=10)
  assert not view.scene.lat_active and view.scene.lane_centering_direction == 0
  view.poll(_SM({'carControl': SimpleNamespace(latActive=True)}, frame=12, updated=True), started_frame=10)
  assert view.scene.lat_active and view.scene.lane_centering_direction == 0, 'a SubMaster without the fork service is green only'


def test_distance_rungs_are_gone():
  from openpilot.selfdrive.ui.onroad.birds_eye_renderer import BirdsEyeRenderer
  assert not hasattr(BirdsEyeRenderer, '_ticks')


def test_cars_are_true_to_scale_and_the_drawn_gap_is_the_printed_gap():
  from openpilot.selfdrive.ui.onroad import birds_eye_renderer as ber
  cfg = bem.DEFAULT_CONFIG
  stream = SimpleNamespace(x=0.0, y=0.0, width=1280.0, height=720.0)
  view = bem.view_params(stream, cfg)
  front = ber.EGO_FRONT
  # The printed number is radar dRel unchanged.
  radar = SimpleNamespace(leadOne=SimpleNamespace(present=True, dRel=30.0, yRel=0.0, vRel=0.0),
                          leadTwo=SimpleNamespace(present=False, dRel=0.0, yRel=0.0, vRel=0.0))
  lead = ber.scene_leads(radar, None)[0]
  assert lead.d_rel == 30.0
  assert bem.distance_label(lead.d_rel) == '30 m' and bem.distance_label(lead.d_rel, metric=False) == '33 yd'
  assert bem.distance_label(91.44, metric=False) == '100 yd'
  # Lead and ego bodies: 4.6 x 1.9 m on the road, the lead's rear bumper at dRel ahead of the ego's front bumper.
  assert (ber.EGO_LENGTH, ber.EGO_WIDTH, ber.LEAD_LENGTH, ber.LEAD_WIDTH) == (4.6, 1.9, 4.6, 1.9)
  renderer = ber.BirdsEyeRenderer(text=object())
  renderer.scene.leads = [lead]
  (_, pose), = renderer._lead_poses(renderer.scene, view)
  mesh = ber._car_mesh(ber.LEAD_LENGTH, ber.LEAD_WIDTH)
  hull = mesh.vertices[:8]
  assert pose[0] + hull[:, 0].min() == pytest.approx(front + 30.0), 'the body starts exactly the printed gap ahead'
  _, screens = renderer._cars(view, [pose], mesh, [(((1, 1, 1), 1),) * 3])
  expected = bem.car_to_widget(mesh.vertices + (pose[0], pose[1], 0.0), stream, cfg, view)
  assert screens[0] == pytest.approx(expected, abs=1e-3), 'the body is the mesh at its pose, through the camera'
  lane = bem.car_to_widget(np.array([[pose[0], -1.85], [pose[0], 1.85]]), stream, cfg, view)[:, 0]
  body = bem.car_to_widget(np.array([[pose[0], -0.95], [pose[0], 0.95]]), stream, cfg, view)[:, 0]
  assert np.ptp(lane) / np.ptp(body) == pytest.approx(3.7 / 1.9, rel=1e-3), 'a lane is ~2 car widths'
  # A 60 m lead's whole body and the whole ego fit on the stream frame.
  far = bem.car_to_widget(np.array([[60.0 + front + ber.LEAD_LENGTH, 0.0, ber.ROOF_HEIGHT], [front - ber.EGO_LENGTH, 0.0, 0.0]]), stream, cfg, view)
  assert far[0, 1] > 0 and far[1, 1] < stream.height


def test_lead_heading_follows_the_lanes_not_the_planned_path():
  from openpilot.selfdrive.ui.onroad.birds_eye_renderer import BirdsEyeRenderer
  xs = np.linspace(0, 120, 33)
  model = _model()
  model.position = _xyz(xs, 0.004 * xs ** 2)  # the plan curves right (steering), the road is straight
  view = BirdsEyeRenderer(text=object())
  view.ingest(model, None, None)
  assert view._heading_at(view.scene, 30.0) > 0.1, 'the path heading bends with the plan'
  assert view._road_heading(view.scene, 30.0) == pytest.approx(0.0, abs=1e-9), 'the lead follows the road'
  bent = _model()
  bent.laneLines = [_xyz(xs, 0.1 * xs + off) for off in (-5.4, -1.8, 1.8, 5.4)]
  bent.roadEdges = [_xyz(xs, np.full(33, off)) for off in (-7, 7)]
  view = BirdsEyeRenderer(text=object())
  view.ingest(bent, None, None)
  assert view._road_heading(view.scene, 30.0) == pytest.approx(math.atan(0.1))
  profiles = view._road_profiles(view.scene)
  assert view._road_profiles(view.scene) is profiles, 'cached per model frame'
  # Unconfident ego lane lines fall back to the road edges, then to the path.
  bent.laneLineProbs = [0.9, 0.1, 0.1, 0.9]
  view = BirdsEyeRenderer(text=object())
  view.ingest(bent, None, None)
  assert view._road_heading(view.scene, 30.0) == pytest.approx(0.0, abs=1e-9), 'edges are straight here'
  bent.roadEdges = []
  model.laneLineProbs, model.roadEdges, model.position = [0.0] * 4, [], _xyz(xs, 0.1 * xs)
  view = BirdsEyeRenderer(text=object())
  view.ingest(model, None, None)
  assert view._road_heading(view.scene, 30.0) == pytest.approx(math.atan(0.1), abs=1e-6), 'path only without lanes/edges'


def test_the_view_does_not_depend_on_speed_or_leads():
  view, radar = _renderer_with_scene()
  first, reference = view._views(RECT)
  assert view._views(RECT)[0] is first, 'the camera is built once'
  radar.leadOne.dRel = 110.0
  view.ingest(None, radar, SimpleNamespace(steeringAngleDeg=0.0, leftBlinker=False, rightBlinker=False, vEgo=35.0))
  assert view._views(RECT) == (first, reference)


def test_far_lead_is_drawn_at_once_and_darkened_by_the_fog(monkeypatch):
  from openpilot.selfdrive.ui.onroad import birds_eye_renderer as ber
  view = ber.BirdsEyeRenderer(text=object())
  monkeypatch.setattr(ber, '_run', lambda *a: None)
  monkeypatch.setattr(view, '_lead_label', lambda *a: None)
  seen = {}

  def cars(_view, poses, _mesh, palettes):
    seen.update({round(pose[0]): palette for pose, palette in zip(poses, palettes, strict=True)})
    return [[]] * len(poses), np.zeros((len(poses), 32, 2))
  monkeypatch.setattr(view, '_cars', cars)
  view.scene.leads = [ber.BirdsEyeLead(d, 0.0, 0.0) for d in (20.0, 80.0, 120.0, 160.0)]
  view._leads(view.scene, RECT, bem.view_params(RECT))
  near, mid, far = (seen[round(d + ber.EGO_FRONT + ber.LEAD_LENGTH / 2)] for d in (20.0, 80.0, 120.0))
  assert near[0][0] == pytest.approx(bem.NEUTRAL_LEAD) and near[0][0][0] > mid[0][0][0] > far[0][0][0]
  assert far[0][0] == pytest.approx([c * ber.LEAD_FOG_FLOOR for c in bem.NEUTRAL_LEAD]), 'a tracked lead never vanishes'
  assert {part[1] for part in far} == {255.0}, 'darkened, not see-through'
  assert len(seen) == 3, 'beyond the fog nothing is drawn'


def test_only_the_fog_ends_the_road_and_the_path_ends_at_the_plan_or_the_lead():
  from openpilot.selfdrive.ui.onroad import birds_eye_renderer as ber
  model = _model()
  model.position = _xyz(np.linspace(0, 40, 33), np.zeros(33))  # a slow plan: the camera draws 40 m
  assert ber.camera_draw_distance(model) == 40.0
  model.position = _xyz(np.linspace(0, 3, 33), np.zeros(33))
  assert ber.camera_draw_distance(model) == ber.MIN_DRAW_DISTANCE
  assert ber.camera_path_end(None, 80.0) == 80.0
  assert ber.camera_path_end(30.0, 80.0) == pytest.approx(50.0), 'lead_d = 60, minus min(21, 10)'
  assert ber.camera_path_end(10.0, 80.0) == pytest.approx(13.0), 'lead_d = 20, minus 7'
  assert ber.camera_path_end(60.0, 80.0) == 80.0
  view, radar = _renderer_with_scene()  # the plan reaches 120 m, a radar lead at 30 m
  assert view.scene.draw_distance == ber.MAX_DRAW_DISTANCE and view.scene.lead_one_d == 30.0
  short = _model()
  short.position = _xyz(np.linspace(0, 40, 33), np.zeros(33))
  view.ingest(short, radar, None)
  assert view.scene.draw_distance == 40.0
  road, path = _layers(view)
  assert path.end is not None and path.end[0] == pytest.approx(30.0 + 1.5 - 1.0), 'a lead ends the path'
  assert _draw_ops(path.strips)[-1][3].a > 195, 'at its bumper, not faded'
  radar.leadOne.present = False
  short.leadsV3 = []
  view.ingest(short, radar, None)
  path = _layers(view)[1]
  assert path.end[0] == pytest.approx(40.0, abs=1.5) and _draw_ops(path.strips)[-1][3].a < 20, 'a plan that ends in clear air fades out'
  ops = _draw_ops(road.lines)
  assert max(_op_points(op)[:, 0].max() for op in ops) > 100.0, 'the lines go on to the end of their data (120 m) at any speed'


def test_the_second_lead_entry_is_not_drawn_over_the_first():
  # 2026-12-21: without a radar leadTwo is leadOne again, 1-2 m off, in every one of 12,163 logged frames.
  from openpilot.selfdrive.ui.onroad.birds_eye_renderer import scene_leads
  lead = lambda d, y: SimpleNamespace(present=True, dRel=d, yRel=y, vRel=0.0)  # noqa: E731
  assert [o.d_rel for o in scene_leads(SimpleNamespace(leadOne=lead(20.0, 0.2), leadTwo=lead(21.7, 0.3)), None)] == [20.0]
  assert len(scene_leads(SimpleNamespace(leadOne=lead(20.0, 0.0), leadTwo=lead(45.0, 0.0)), None)) == 2, 'a car further on is'
  assert len(scene_leads(SimpleNamespace(leadOne=lead(20.0, 0.0), leadTwo=lead(21.0, 3.6)), None)) == 2, 'and one beside it'


# leadOne.dRel around a lead leaving the lane (route c4 segment 113, 2026-12): the reported relative speed stays
# under 1.2 m/s while the distance slides from 21 to 79 m.
SLIDE = [19.2, 20.2, 20.2, 20.7, 20.9, 20.9, 21.9, 21.1, 20.9, 22.1, 22.3, 24.1, 25.2, 27.6, 28.9, 32.8, 35.7, 40.8, 41.8, 45.5, 41.8, 45.9,
         50.4, 51.7, 51.3, 54.7, 58, 58, 55, 63, 64, 64, 67, 71]


def _track(distances, v, y=0.0):
  tracker = bem.LeadTracker()
  return np.array([tracker.update(d, y, v, 10 + 0.05 * i)[0] for i, d in enumerate(distances)])


def test_a_new_lead_jumps_into_place_instead_of_sliding():
  drawn = _track(SLIDE, 0.9)
  steps = np.diff(drawn)
  jump = int(np.argmax(steps))
  assert steps[jump] > 25.0 and (np.delete(steps, jump) < 2.5).all(), 'one jump, no glide'
  assert (drawn[:jump + 1] < 28.0).all() and (drawn[jump + 1:] > 50.0).all(), 'never drawn between the two cars'


def test_a_clean_switch_and_a_cut_in_are_shown_quickly():
  drawn = _track([60.0] * 10 + [25.0] * 10, 0.0)
  assert drawn[9] == pytest.approx(60.0) and drawn[13] == 25.0, 'four agreeing distances (0.15 s after the first) settle it'
  sliding = _track([60.0] * 10 + list(np.linspace(55, 5, 21)), 0.0)
  held = int(np.argmin(np.diff(sliding)))
  assert held - 9 <= 9, 'a nearer car is never hidden for more than HOLD_CLOSER'


def test_an_ordinary_lead_is_followed_and_steadied():
  rng = np.random.default_rng(3)
  true = 50.0 - 6.0 * 0.05 * np.arange(120)
  raw = true + rng.normal(0, 0.6, true.size)
  drawn = _track(raw, -6.0)
  assert np.abs(drawn - true).max() < 2.0, 'closing at 6 m/s is motion, not a new lead'
  assert np.abs(np.diff(drawn)).mean() < np.abs(np.diff(raw)).mean()
  tracker = bem.LeadTracker()
  tracker.update(30.0, 0.0, -5.0, 1.0)
  assert tracker.update(30.0, 0.0, -5.0, 1.02) == (30.0, 0.0), 'a repeated measurement moves nothing'


def test_the_renderer_draws_the_tracked_lead():
  from openpilot.selfdrive.ui.onroad.birds_eye_renderer import BirdsEyeRenderer
  view = BirdsEyeRenderer(text=object())
  now = [1.0]
  view.clock = lambda: now[0]
  lead = SimpleNamespace(present=True, dRel=20.0, yRel=0.0, vRel=0.0)
  radar = SimpleNamespace(leadOne=lead, leadTwo=SimpleNamespace(present=False, dRel=0.0, yRel=0.0, vRel=0.0))
  view.ingest(None, radar, None)
  lead.dRel = 40.0
  now[0] += 0.05
  view.ingest(None, radar, None)
  assert view.scene.leads[0].d_rel == view.scene.lead_one_d == 20.0, 'held until the new distance settles; the path end with it'
  lead.present = False
  view.ingest(None, radar, None)
  assert view.scene.leads == [] and view.scene.lead_one_d is None
  lead.present, lead.dRel = True, 70.0
  view.ingest(None, radar, None)
  assert view.scene.leads[0].d_rel == 70.0, 'a lead after none is drawn where it is'


def test_ego_lane_lines_are_at_least_three_pixels_zoomed_out():
  from openpilot.selfdrive.ui.onroad import birds_eye_renderer as ber
  view, _ = _renderer_with_scene()
  styles = view._line_styles(view.scene)
  edges, lanes = styles[:len(view.scene.edges)], styles[len(view.scene.edges):]
  assert all(line[2] == ber.EDGE_MIN_PX == 3.5 for line in edges)
  assert all(line[2] == ber.LANE_MIN_PX == 3.0 for line in lanes)
  assert not hasattr(view, '_blinkers') and not hasattr(ber, 'TRIANGLE_LAYOUT'), 'the HUD owns the blinker arrow'


def test_radar_lead_lateral_is_radard_yrel_only():
  from openpilot.selfdrive.ui.onroad.birds_eye_renderer import scene_leads
  radar = SimpleNamespace(leadOne=SimpleNamespace(present=True, dRel=30.0, yRel=0.0, vRel=0.0),
                          leadTwo=SimpleNamespace(present=False, dRel=0.0, yRel=0.0, vRel=0.0))
  model = _model(lead_prob=0.9)
  model.leadsV3[0].y = [2.5]
  assert scene_leads(radar, model)[0].y == 0.0, 'the model never overrides the fused lead'
  radar.leadOne.yRel = -6.0
  assert scene_leads(radar, model)[0].y == 6.0, 'a lead two lanes over is not clamped'


def test_lead_smoothing_follows_a_lane_change():
  from openpilot.selfdrive.ui.onroad.birds_eye_renderer import BirdsEyeLead, BirdsEyeRenderer
  leads = [BirdsEyeLead(30.0, 0.0, 0.0)]
  for _ in range(10):  # 0.5 s at 20 Hz after a 1.2 m step
    leads = BirdsEyeRenderer._smooth_leads(leads, [BirdsEyeLead(30.0, 1.2, 0.0)])
  assert leads[0].y == pytest.approx(1.2, abs=0.01), 'lateral motion is tracked, nothing clamps y'
  jumped = BirdsEyeRenderer._smooth_leads(leads, [BirdsEyeLead(30.0, 4.9, 0.0)])
  assert jumped[0].y == 4.9, 'a whole-lane jump is taken directly, not held back'


def test_lead_body_is_drawn_at_its_own_lateral_position(monkeypatch):
  from openpilot.selfdrive.ui.onroad import birds_eye_renderer as ber
  view, radar = _renderer_with_scene()
  poses = []
  monkeypatch.setattr(view, '_cars', lambda v, p, *a: poses.extend(p) or ([[]] * len(p), np.zeros((len(p), 32, 2))))
  monkeypatch.setattr(ber, '_run', lambda *a: None)
  monkeypatch.setattr(ber.rl, 'draw_rectangle_rounded', lambda *a: None)
  monkeypatch.setattr(ber.rl, 'draw_rectangle_rounded_lines_ex', lambda *a: None)
  for y_rel in (0.0, -3.0):  # the label filter follows the body; it never moves the body
    radar.leadOne.yRel = y_rel
    view.scene.leads = ber.scene_leads(radar, None)
    view._leads(view.scene, RECT, bem.view_params(RECT, view.config))
  assert [p[1] for p in poses] == [0.0, 3.0]


def test_label_position_is_filtered_and_whole_pixels():
  from openpilot.selfdrive.ui.onroad.birds_eye_renderer import BirdsEyeRenderer
  view = BirdsEyeRenderer(text=object())
  x, y = view._label_position([], 100.4, 200.6)
  assert (x, y) == (100.0, 201.0)
  prev, view._labels = view._labels, []
  x, y = view._label_position(prev, 110.4, 200.6)
  assert (x, y) == (105.0, 201.0), 'half way toward the glyph'
  prev, view._labels = view._labels, []
  assert view._label_position(prev, 400.0, 200.0) == (400.0, 200.0), 'a side flip snaps'


def test_a_turned_car_body_is_rigid_on_the_road():
  # 2026-11-09: on a curve the flat lead glyph was drawn as a parallelogram, because the old view was wider sideways
  # than forward. The body is now turned in meters on the road and only then goes through the camera.
  from openpilot.selfdrive.ui.onroad import birds_eye_renderer as ber
  stream = SimpleNamespace(x=0.0, y=0.0, width=1280.0, height=720.0)
  view = bem.view_params(stream, bem.DEFAULT_CONFIG)
  mesh = ber._car_mesh(ber.LEAD_LENGTH, ber.LEAD_WIDTH)
  heading = math.radians(20.0)
  palette = [(((1, 1, 1), 1),) * 3]
  turned = ber.BirdsEyeRenderer._cars(view, [(40.0, 1.0, heading)], mesh, palette)[1][0]
  world = mesh.vertices.copy()
  world[:, :2] = bem.rotate_offsets(mesh.vertices[:, :2], 40.0, 1.0, heading)
  assert turned == pytest.approx(bem.car_to_widget(world, stream, view=view), abs=1e-3)
  sides = lambda quad: [float(np.linalg.norm(quad[i] - quad[(i + 1) % 4])) for i in range(4)]  # noqa: E731
  roof = [20, 21, 22, 23]
  assert sides(world[roof]) == pytest.approx(sides(mesh.vertices[roof])), 'same size as when it points straight ahead'
  nose = world[[0, 7], :2].mean(axis=0) - world[:8, :2].mean(axis=0)
  assert nose == pytest.approx(2.3 * np.array([math.cos(heading), math.sin(heading)])), 'its nose points along the heading'
