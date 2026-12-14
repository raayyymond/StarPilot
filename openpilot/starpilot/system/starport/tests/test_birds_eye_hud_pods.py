"""Side-pod status on the birds-eye HUD of StarPort: every sim scene by recorded draw calls."""
from collections import defaultdict

import pytest

from openpilot.starpilot.sidepod import calibration_display as D
from openpilot.starpilot.system.starport import birds_eye_hud as hud_module
from openpilot.starpilot.system.starport.birds_eye_hud import BirdsEyeHud, pod_geometry, torque_geometry
from openpilot.starpilot.ui.torque_feedback import TorqueFeedback
from openpilot.tools.simhil import pods

SCENES = sorted(pods.SCENES)
TIMES = {"calibrating_done": (3.0, 6.0, 9.0), "moved": (3.0, 8.0, 16.0), "zone_unknown": (3.0, 9.0), "stale": (3.0, 6.5, 13.0)}
CANVASES = [(1860, 1080), (2480, 1080), (1860, 1395)]       # logical canvases of 720p, a wide head unit and 4:3


class FakeRl:
  def __init__(self):
    self.calls = []

  Color = staticmethod(lambda *v: v)
  Rectangle = staticmethod(lambda *v: v)
  Vector2 = staticmethod(lambda *v: v)

  def __getattr__(self, name):
    if name.startswith("draw_"):
      return lambda *args: self.calls.append((name, *args))
    raise AttributeError(name)


class FakeText:
  def __init__(self):
    self.drawn = []

  def measure(self, text, size):
    return len(text) * size * 0.5, size

  def draw(self, text, size, x, y, color):
    self.drawn.append((text, size, x, y))


class FakeSM:
  """No service seen: the HUD draws only what the pod source gives it."""

  def __init__(self):
    self.seen = defaultdict(bool)

  def __getitem__(self, name):
    raise KeyError(name)


def sides_of(name, t):
  scene = pods.SCENES[name](t)
  messages = pods.messages_at(name, t)
  stamp = max((m.logMonoTime for m in messages.values()), default=1)
  observed = {k: D.Observed(getattr(m, k), m.logMonoTime) for k, m in messages.items()}
  return D.sides(scene.enabled, observed.get("podLinkState"), observed.get("podCalibration"), observed.get("podTracks"), stamp)


def make(sides, with_pods=True):
  rl, text = FakeRl(), FakeText()
  sm = FakeSM()
  view = BirdsEyeHud(rl, text, lambda: (sm, None), feedback=lambda s, cp: TorqueFeedback(), clock=lambda: 0.0,
                     pods=(lambda s, now_ns: sides) if with_pods else None)
  return view, rl, text


def render(sides, canvas=(1860, 1080), with_pods=True):
  view, rl, text = make(sides, with_pods)
  view.render(*canvas)
  return rl, text


def words(text):
  return [t for t, *_ in text.drawn]


def icon_fills(rl):
  names = {rgb: name for name, rgb in hud_module.POD_PALETTE.items()}
  return [names[call[-1][:3]] for call in rl.calls if call[0] == "draw_rectangle_rounded" and call[-1][:3] in names and call[2] == 0.3]


@pytest.mark.parametrize("name", SCENES)
def test_every_scene_draws_what_the_table_says(name):
  for t in TIMES.get(name, (3.0,)):
    sides = sides_of(name, t)
    rl, text = render(sides)
    if not sides:
      assert icon_fills(rl) == []
      continue
    assert icon_fills(rl) == [s.colour for s in sides]
    expected_numbers = [f"{s.percent}%" for s in sides if s.percent is not None]
    expected_lines = [D.present(s, "starport").line for s in sides if D.present(s, "starport").line]
    drawn = words(text)
    numbers = [w for w in drawn if w.endswith("%")]
    assert numbers == expected_numbers
    pod_lines = [w for w in drawn if w.startswith("POD ") or w == "Pod moved"]
    assert sorted(pod_lines) == sorted(expected_lines)
    assert len(pod_lines) <= 2 and len([w for w in pod_lines if w.startswith("POD L")]) <= 1


def test_without_the_feature_nothing_is_drawn_and_the_frame_is_unchanged():
  base_rl, base_text = render((), with_pods=False)
  off_rl, off_text = render(())
  assert off_rl.calls == base_rl.calls and off_text.drawn == base_text.drawn
  with_pods_rl, with_pods_text = render(sides_of("working", 3.0))
  extra = len(with_pods_rl.calls) - len(base_rl.calls)
  assert extra > 0 and with_pods_text.drawn == base_text.drawn         # green alone adds drawing, but no text


def test_moved_draws_pod_moved_exactly_once_and_only_for_moved():
  _, text = render(sides_of("moved", 8.0))
  assert words(text).count("Pod moved") == 1 and [w for w in words(text) if w.endswith("%")]
  for name in ("redo", "fault", "degraded", "mixed", "working"):
    assert "Pod moved" not in words(render(sides_of(name, 3.0))[1])
  for t in (3.0, 16.0):
    assert "Pod moved" not in words(render(sides_of("moved", t))[1])


def test_gray_yellow_red_have_their_marks_and_green_has_none():
  def kinds(sides):
    rl, _ = render(sides)
    return [c for c in rl.calls if c[0] == "draw_circle_v"]
  # a mark adds a dark disc and a white ring; the gray slash adds white lines
  green = len(kinds(sides_of("working", 3.0)))
  assert len(kinds(sides_of("gray", 3.0))) > green and len(kinds(sides_of("fault", 3.0))) > green and len(kinds(sides_of("degraded", 3.0))) > green


@pytest.mark.parametrize("canvas", CANVASES)
@pytest.mark.parametrize("name", ["moved", "fault", "degraded", "calibrating_done"])
def test_geometry_clear_of_the_torque_bar_and_inside_the_view(canvas, name):
  width, height = canvas
  g, t = pod_geometry(width, height), torque_geometry(width, height)
  assert g.bottom == t.bottom and g.right <= width
  for t_ in TIMES.get(name, (3.0,)):
    rl, text = render(sides_of(name, t_), canvas)
    for call in rl.calls:                       # an icon never overlaps the torque bar's span
      if call[0] == "draw_rectangle_rounded" and call[2] == 0.3:
        assert call[1][0] + call[1][2] <= t.left or call[1][0] >= t.right, call
    for string, size, x, y in text.drawn:
      if string.endswith("%"):
        assert x + len(string) * size * 0.5 <= t.left or x >= t.right, string
      w = len(string) * size * 0.5
      assert 0 <= x and x + w <= width and 0 <= y
      if string.startswith("POD") or string == "Pod moved":
        assert w <= g.room + 1e-6                                               # shrunk to fit half the view


def test_right_line_is_one_row_higher_and_aligned_to_its_edge():
  _, text = render(sides_of("degraded", 3.0))
  lines = {t: (size, x, y) for t, size, x, y in text.drawn if t.startswith("POD")}
  (ls, lx, ly), (rs, rx, ry) = lines["POD L: range reduced"], lines["POD R: cam rear down"]
  g = pod_geometry(1860, 1080)
  assert lx == round(g.left) and ry < ly
  assert rx + len("POD R: cam rear down") * rs * 0.5 == pytest.approx(g.right, abs=1)


def test_frame_cost_with_pods_is_small():
  import time
  sides = sides_of("moved", 8.0)
  view, _, _ = make(sides)
  start = time.perf_counter()
  for _ in range(200):
    view.rl.calls.clear()
    view.render(1860, 1080)
  assert (time.perf_counter() - start) / 200 < 0.005
