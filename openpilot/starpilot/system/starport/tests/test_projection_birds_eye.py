"""The birds-eye view follows the AA layout: built only when enabled, drawn as a panel or instead of the camera, toggled by a tap."""
import copy
import unittest
from types import SimpleNamespace

from openpilot.starpilot.system.starport import projection_onroad as projection
from openpilot.starpilot.system.starport.birds_eye_hud import HUD_WIDGETS, widget_sizes
from openpilot.starpilot.system.starport.projection_layout import default_layout_for_viewport
from openpilot.starpilot.system.starport.tests import test_projection_onroad_boundary as boundary

VIEWPORT = (2880, 1080)


class FakeBirdsEye:
  instances: list = []

  def __init__(self, *, text, source):
    self.text, self.source = text, source
    self.rendered = []
    self.panel = self.opacity = self.parent_clip = None
    FakeBirdsEye.instances.append(self)

  def render(self, rect):
    self.rendered.append((rect, self.panel, self.opacity, self.parent_clip))


class FakeHud:
  instances: list = []

  def __init__(self, text, source):
    self.text, self.source = text, source
    self.drawn = []
    self.closed = False
    self.metric = None
    FakeHud.instances.append(self)

  def render_widget(self, key, rect, width, height):
    self.drawn.append((key, rect, width, height))

  def close(self):
    self.closed = True


class TestProjectionBirdsEye(unittest.TestCase):
  def setUp(self):
    FakeBirdsEye.instances = []
    FakeHud.instances = []

  def native(self, *, with_birds_eye=True):
    native, events = boundary.TestProjectionOnroad().dependencies()
    if with_birds_eye:
      native.birds_eye = FakeBirdsEye
      native.birds_eye_text = lambda fonts: ('text', fonts)
    return native, events

  def layout(self, **placement):
    document = default_layout_for_viewport(VIEWPORT)
    document['widgets']['birds_eye'].update(placement)
    return document

  def view(self, native, layout):
    view = projection.ProjectionOnroad(dependencies=native, viewport=VIEWPORT, customization=layout)
    self.addCleanup(view.close)
    return view

  def state(self):
    return SimpleNamespace(customization={'roadColors': {'large': {'pathMode': 'color'}}}, appearance=None)

  def test_disabled_builds_nothing_and_older_dependencies_work(self):
    native, _ = self.native()
    view = self.view(native, self.layout(enabled=False))
    self.assertIsNone(view.birds_eye)
    self.assertIsNone(view.birds_eye_display())
    native, _ = self.native(with_birds_eye=False)
    view = self.view(native, self.layout())
    self.assertIsNone(view.birds_eye)

  def test_overlay_draws_at_placement_above_camera(self):
    native, events = self.native()
    layout = self.layout()
    view = self.view(native, layout)
    self.assertEqual(view.onroad.birds_eye_layer, view._birds_eye_layer)
    renderer = FakeBirdsEye.instances[0]
    self.assertEqual(renderer.text[0], 'text')
    self.assertEqual(renderer.source(), (native.ui_state.sm, native.ui_state.started_frame))
    placed = layout['widgets']['birds_eye']
    content = (30, 30, 2820, 1020)
    camera_state = self.state()
    camera_state.appearance = SimpleNamespace(camera_view=None, show_lead_indicator=False, lead_info_mode=0, lead_info_metric=None)
    camera_state.reverse_driver_camera = False
    camera_state.lead_indicator_source_fresh, camera_state.lateral_active, camera_state.force_stop = False, False, False
    view.camera.stream_type = 'road'
    view._camera_layer(content, camera_state)
    self.assertIn('camera_render', events, 'the camera still draws under a panel')
    self.assertEqual(renderer.rendered, [])
    view._birds_eye_layer(content, self.state())
    self.assertEqual(renderer.rendered, [((placed['x'], placed['y'], placed['width'], placed['height']), True, 0.9, content)])
    self.assertEqual(renderer.road_style, {'pathMode': 'color'})

  def test_full_replaces_the_camera(self):
    native, events = self.native()
    view = self.view(native, self.layout(display='full'))
    renderer = FakeBirdsEye.instances[0]
    content = (30, 30, 2820, 1020)
    view.camera_stream = 'stale'
    view._camera_layer(content, self.state())
    self.assertNotIn('camera_render', events)
    self.assertIsNone(view.camera_stream, 'no camera frame is drawn, so none is paced')
    self.assertEqual(renderer.rendered, [(content, False, 1.0, content)])
    view._birds_eye_layer(content, self.state())
    self.assertEqual(len(renderer.rendered), 1, 'the panel layer stays empty in full mode')

  def tap(self, view, x, y, *, dx=0):
    view.handle_touches([SimpleNamespace(kind='down', x=x / VIEWPORT[0], y=y / VIEWPORT[1]),
                         SimpleNamespace(kind='up', x=(x + dx) / VIEWPORT[0], y=y / VIEWPORT[1])])

  def exit_view(self, **placement):
    native, _ = self.native()
    view = self.view(native, self.layout(**placement))
    focus = []
    view.native_focus = lambda: focus.append(True)
    native.ui_state.started = True
    view.render()
    return view, focus, view.exit.document_placement(view.customization)

  def test_near_miss_on_exit_activates_it_and_never_toggles_the_view(self):
    view, focus, exit_at = self.exit_view(display='full')
    self.tap(view, exit_at['x'] - 1.7, exit_at['y'] + 1)
    self.assertEqual(focus, [True])
    self.assertEqual(view.birds_eye_display(), 'full', 'the exit tap did not toggle the view')
    # A press the exit rejects (too much drift) still must not start in the slop region.
    self.tap(view, exit_at['x'] - 10, exit_at['y'] + 48, dx=60)
    self.assertEqual(view.birds_eye_display(), 'full')
    self.assertIsNone(view._birds_eye_press)

  def test_drifting_exit_tap_still_exits(self):
    view, focus, exit_at = self.exit_view(display='full')
    self.tap(view, exit_at['x'] + 48, exit_at['y'] + 48, dx=-25)
    self.assertEqual(focus, [True])
    self.assertEqual(view.birds_eye_display(), 'full')

  def test_tap_away_from_exit_still_toggles_and_focus_loss_restores_configured_display(self):
    view, focus, exit_at = self.exit_view(display='full')
    self.tap(view, 1500, 500)
    self.assertEqual(view.birds_eye_display(), 'overlay')
    view.reset_transient_state()
    self.assertEqual(view.birds_eye_display(), 'full', 'a new visit shows the configured display')
    self.tap(view, 1500, 500)
    self.assertEqual(view.birds_eye_display(), 'overlay')
    self.tap(view, exit_at['x'] + 48, exit_at['y'] + 48)
    self.assertEqual(view.birds_eye_display(), 'full', 'activating exit resets the display')

  def test_tap_toggles_display_for_this_connection_only(self):
    native, _ = self.native()
    layout = self.layout()
    saved = copy.deepcopy(layout)
    view = self.view(native, layout)
    native.ui_state.started = True
    view.render()
    placed = layout['widgets']['birds_eye']
    inside = (placed['x'] + 100, placed['y'] + 100)
    self.tap(view, 20 + 500, 500)
    self.assertEqual(view.birds_eye_display(), 'overlay', 'a tap elsewhere does nothing')
    self.tap(view, *inside, dx=80)
    self.assertEqual(view.birds_eye_display(), 'overlay', 'a drag is not a tap')
    self.tap(view, *inside)
    self.assertEqual(view.birds_eye_display(), 'full')
    self.tap(view, 500, 500)
    self.assertEqual(view.birds_eye_display(), 'overlay', 'in full mode the whole frame switches back')
    self.assertEqual(layout, saved, 'the saved layout is never written from the car screen')
    self.tap(view, *inside)
    view.apply_layout(copy.deepcopy(saved))
    self.assertEqual(view.birds_eye_display(), 'overlay', 'a newly saved layout wins over an earlier tap')

  def test_tap_is_ignored_offroad(self):
    native, _ = self.native()
    layout = self.layout()
    view = self.view(native, layout)
    placed = layout['widgets']['birds_eye']
    self.tap(view, placed['x'] + 50, placed['y'] + 50)
    self.assertEqual(view.birds_eye_display(), 'overlay')

  def test_turned_on_later_builds_on_apply(self):
    native, _ = self.native()
    view = self.view(native, self.layout(enabled=False))
    self.assertIsNone(view.birds_eye)
    view.apply_layout(self.layout())
    self.assertIsNotNone(view.birds_eye)
    self.assertEqual(view.birds_eye_display(), 'overlay')

  def test_full_display_is_edge_to_edge(self):
    native, _ = self.native()
    view = self.view(native, self.layout(display='full'))
    self.assertTrue(view.onroad.full_bleed(), 'no border, glow or scrim around the full-screen view')
    self.assertEqual(view._birds_eye_rect(), (0, 0, *VIEWPORT))
    view.apply_layout(self.layout())
    self.assertFalse(view.onroad.full_bleed())
    view.apply_layout(self.layout(enabled=False))
    self.assertFalse(view.onroad.full_bleed())

  def test_hud_widgets_build_only_when_enabled_and_draw_at_their_placement(self):
    native, _ = self.native()
    native.birds_eye_hud = FakeHud
    view = self.view(native, self.layout())
    self.assertIsNone(view.hud, 'no HUD widget enabled: nothing is built')
    self.assertFalse(getattr(view.onroad, 'hud_layers', None))
    layout = self.layout()
    layout['widgets']['render_speed']['enabled'] = True
    layout['widgets']['render_speed'].update(x=400, y=200)
    view.apply_layout(layout)
    hud = FakeHud.instances[0]
    self.assertIs(view.hud, hud)
    self.assertIs(hud.text, FakeBirdsEye.instances[0].text, 'one bitmap text for the view and the HUD')
    self.assertEqual(hud.source(), (native.ui_state.sm, None))
    self.assertEqual(set(view.onroad.hud_layers), set(HUD_WIDGETS))
    state = SimpleNamespace(customization={'layouts': {'large': layout['widgets']}})
    for key in HUD_WIDGETS:
      view.onroad.hud_layers[key](None, state)
    width, height = widget_sizes(*VIEWPORT)['render_speed']
    self.assertEqual(hud.drawn, [('render_speed', (400, 200, width, height), *VIEWPORT)], 'disabled pieces draw nothing')
    self.assertIs(hud.metric, True)
    view.apply_layout(self.layout())
    self.assertIs(view.hud, hud, 'built once per connection')
    view.close()
    self.assertTrue(hud.closed)

  def test_now_playing_takes_its_taps_before_the_full_screen_view(self):
    native, _ = self.native()
    view = self.view(native, self.layout(display='full'))
    calls = []
    view._now_playing_touch = lambda kind, x, y: calls.append(('music', kind)) or True
    view._birds_eye_touch = lambda kind, x, y: calls.append(('view', kind)) or True
    native.ui_state.started = True
    self.tap(view, 500, 500)
    self.assertEqual(calls, [('music', 'down'), ('music', 'up')])


if __name__ == '__main__':
  unittest.main()
