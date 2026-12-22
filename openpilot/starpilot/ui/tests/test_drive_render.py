"""The "Comma Screen" choice: its saved field, the 3D drive render on the comma 3 / 3X and the hidden screen."""
from collections import namedtuple
from dataclasses import replace
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

import pytest

from openpilot.starpilot.ui import drive_render, onroad, onroad_drive_render
from openpilot.starpilot.ui.onroad_customization import default_document, fit_to_road, validate_document
from openpilot.starpilot.ui.developer_preview import OnroadVisualPreview
from openpilot.starpilot.ui.onroad_state import AlertSize, OnroadAlert, OnroadState, SpeedLimitObservation
from openpilot.starpilot.ui.presentation import Profile


Rect = namedtuple('Rect', 'x y width height')


def state(choice=None, **changes):
  document = default_document()
  if choice is not None:
    document[drive_render.FIELD] = choice
  return OnroadState(True, True, 20, 80, SpeedLimitObservation(), alert=OnroadAlert('Take Control', 'x', AlertSize.MID),
                     customization=document, **changes)


def view(profile=Profile.LARGE, *, ready=True, projection=None):
  view = object.__new__(onroad.OnroadView)
  view.fonts = NS(profile=profile)
  view.projection_viewport = projection
  view.camera_layer = Mock()
  view.alert = Mock()
  view.streaming_blackout = Mock(return_value=False)
  view.drive_render = Mock()
  view.drive_render.ready.return_value = ready
  view._large, view._compact = Mock(), Mock()
  return view


def test_default_is_normal_and_absent_from_the_default_document():
  assert drive_render.DEFAULT == drive_render.NORMAL
  assert drive_render.FIELD not in default_document()
  assert drive_render.normalize(default_document().get(drive_render.FIELD)) == 'normal'
  for bad in (None, '', 'Off', 'camera', 1, True, ['device']):
    assert drive_render.normalize(bad) == 'normal'


def test_legacy_values_map_to_the_new_choices():
  # "starport" put the render on the car screen; that is a StarPort layout preset now, so the comma shows normal.
  assert drive_render.normalize('off') == drive_render.normalize('starport') == 'normal'
  assert drive_render.normalize('device') == 'render'
  for value in drive_render.VALUES:
    assert drive_render.normalize(value) == value


def test_render_only_acts_on_the_large_profile_and_hidden_everywhere():
  assert drive_render.effective('render', True) == drive_render.effective('device', True) == 'render'
  assert drive_render.effective('render', False) == drive_render.effective('device', False) == 'normal'
  for large in (True, False):
    assert drive_render.effective('hidden', large) == 'hidden'
    assert drive_render.effective('normal', large) == drive_render.effective('starport', large) == 'normal'
  assert drive_render.choices(True) == ('normal', 'on', 'render', 'hidden')
  assert drive_render.choices(False) == ('normal', 'on', 'hidden')
  assert '3D Render' in drive_render.description(True) and '3D Render' not in drive_render.description(False)
  assert all('Always On stays on' in drive_render.description(large) for large in (True, False))
  assert drive_render.LABEL == 'Comma Screen'
  assert drive_render.LABELS == {'normal': 'Auto', 'on': 'Always On', 'render': '3D Render', 'hidden': 'Hidden'}
  for large in (True, False):
    assert drive_render.effective('on', large) == 'on'


@pytest.mark.parametrize('choice', drive_render.STORED)
def test_document_keeps_a_valid_choice(choice):
  document = default_document()
  document[drive_render.FIELD] = choice
  validated = validate_document(document)
  assert validated[drive_render.FIELD] == choice
  assert fit_to_road(validated, 1560)[drive_render.FIELD] == choice


@pytest.mark.parametrize('bad', ['', 'Off', 'camera', 'Hidden', None, True, 1, ['device']])
def test_document_rejects_an_unknown_choice(bad):
  document = default_document()
  document[drive_render.FIELD] = bad
  with pytest.raises(ValueError, match='comma display'):
    validate_document(document)


def test_read_needs_only_the_param_path(tmp_path):
  import json
  path = tmp_path / 'OnroadCustomizations'
  params = NS(get_param_path=lambda key: str(path))
  assert drive_render.read(params) == 'normal'
  for choice in drive_render.STORED:
    path.write_text(json.dumps({**default_document(), drive_render.FIELD: choice}))
    assert drive_render.read(params) == drive_render.normalize(choice)
  path.write_text(json.dumps({**default_document(), drive_render.FIELD: 'camera'}))
  assert drive_render.read(params) == 'normal'
  path.write_text('{broken')
  assert drive_render.read(params) == 'normal'


@pytest.mark.parametrize('choice', ['render', 'device'])
def test_large_render_choice_draws_the_render_with_alerts_and_no_camera(choice):
  v, current = view(), state(choice)
  with patch.object(onroad, 'rl') as rl, patch.object(onroad, 'clip'), patch.object(onroad, 'render_live_sidebar'), \
       patch.object(onroad, 'render_large_half_borders') as borders, patch.object(onroad, 'axis_status_color', return_value='edge'):
    rl.Rectangle = Rect
    v.render(current)
  v.camera_layer.assert_not_called()
  v._large.assert_not_called()
  v._compact.assert_not_called()
  content = (30, 30, current.viewport_width - 60, 1020)
  v.drive_render.render.assert_called_once_with(content, current)
  v.alert.render.assert_called_once_with(content, current.alert)
  assert rl.draw_rectangle_rounded_lines_ex.call_args.args == (content, 0.12, 10, 30, 'edge')
  borders.assert_called_once()


@pytest.mark.parametrize('choice', [None, 'normal', 'off', 'starport', 'camera'])
def test_other_choices_keep_the_camera_composition(choice):
  v = view()
  v.render(state(choice))
  v._large.assert_called_once()
  v.drive_render.render.assert_not_called()
  v.drive_render.ready.assert_not_called()


def test_compact_profile_ignores_a_saved_device_choice():
  v = view(Profile.COMPACT)
  v.render(state('device'))
  v._compact.assert_called_once()
  v.drive_render.render.assert_not_called()


def test_projection_preview_reverse_camera_and_failed_build_keep_the_camera():
  for v, current in ((view(projection=(1860, 1080)), state('device')),
                     (view(), state('device', visual_preview=OnroadVisualPreview(layout_sample=True))),
                     (view(), state('device', reverse_driver_camera=True)),
                     (view(ready=False), state('device'))):
    assert not v.drive_render_active(current)
    v.render(current)
    v._large.assert_called_once()
    v.drive_render.render.assert_not_called()
  unset = view()
  del unset.drive_render
  assert not unset.drive_render_active(state('device'))


def test_streaming_blackout_still_wins():
  v = view()
  v.streaming_blackout = Mock(return_value=True)
  with patch.object(onroad, 'rl'), patch.object(onroad, 'clip'):
    v.render(state('device'))
  v.drive_render.render.assert_not_called()
  v.alert.render.assert_called_once()


def test_layer_builds_once_places_the_view_and_hud_and_closes():
  render_view, hud = Mock(), Mock()
  hud.render_rect.return_value = (60, 0, 1740, 1020)
  factory = Mock(return_value=(render_view, hud))
  ui = NS(has_longitudinal_control=False)
  layer = onroad_drive_render.DriveRenderLayer('fonts', ui, factory=factory)
  factory.assert_not_called()
  assert layer.ready() and layer.ready()
  factory.assert_called_once_with('fonts', ui)
  current = state('device', metric=False)
  current.customization['roadColors']['large'] = {'path': '#11223344'}
  with patch.object(onroad_drive_render, 'rl') as rl:
    rl.Rectangle = lambda *values: values
    content = NS(x=30, y=30, width=1800, height=1020)
    layer.render(content, current)
  hud.render_rect.assert_called_once_with(1800, 1020)
  render_view.render.assert_called_once_with((90, 30, 1740, 1020))
  assert (render_view.panel, render_view.opacity, render_view.metric, render_view.long_control) == (False, 1.0, False, False)
  assert render_view.road_style == {'path': '#11223344'} and render_view.parent_clip is content
  rl.rl_translatef.assert_called_once_with(30, 30, 0)
  hud.render.assert_called_once_with(1800, 1020)
  assert hud.metric is False
  rl.rl_pop_matrix.assert_called_once()
  layer.close()
  hud.close.assert_called_once()
  assert layer.view is None


def test_layer_remembers_a_failed_build():
  factory = Mock(side_effect=OSError('no native library'))
  layer = onroad_drive_render.DriveRenderLayer('fonts', NS(), factory=factory)
  with patch('openpilot.common.swaglog.cloudlog'):
    assert not layer.ready() and not layer.ready()
  factory.assert_called_once()
  layer.close()


def test_native_large_session_wires_the_layer_and_closes_pip_for_it():
  from pathlib import Path
  source = Path(onroad.__file__).with_name('runtime_app.py').read_text()
  assert 'self.view.onroad.drive_render = DriveRenderLayer(self.fonts, ui_state)' in source
  assert 'self._drive_render_active(snapshot.onroad)' in source
  session = NS(view=NS(onroad=view()))
  from openpilot.starpilot.ui.runtime_app import StarShellSession
  assert StarShellSession._drive_render_active(session, state('device')) is True
  assert StarShellSession._drive_render_active(session, replace(state('device'), reverse_driver_camera=True)) is False
  assert StarShellSession._drive_render_active(NS(view=NS()), state('device')) is False


@pytest.mark.parametrize('profile', [Profile.COMPACT, Profile.LARGE])
def test_hidden_draws_black_and_only_the_alert_on_every_profile(profile):
  v, current = view(profile), state('hidden')
  assert v.display_hidden(current)
  with patch.object(onroad, 'rl') as rl, patch.object(onroad, 'clip'):
    v.render(current)
  v.camera_layer.assert_not_called()
  v._large.assert_not_called()
  v._compact.assert_not_called()
  v.drive_render.render.assert_not_called()
  v.alert.render.assert_called_once()
  assert (rl.draw_rectangle.call_args or rl.draw_rectangle_rec.call_args).args[-1] is rl.BLACK


def test_hidden_never_blanks_the_projection_a_preview_or_the_reverse_camera():
  for v, current in ((view(projection=(1860, 1080)), state('hidden')),
                     (view(), state('hidden', visual_preview=OnroadVisualPreview(layout_sample=True))),
                     (view(Profile.COMPACT), state('hidden', reverse_driver_camera=True))):
    assert not v.display_hidden(current)
    v.render(current)
    (v._large if v.fonts.profile == Profile.LARGE else v._compact).assert_called_once()
    v.alert.render.assert_not_called()


def test_runtime_closes_pip_while_hidden():
  import ast
  from pathlib import Path
  source = Path(onroad.__file__).with_name('runtime_app.py').read_text()
  ast.parse(source)
  assert 'self._display_hidden(snapshot.onroad) or self._drive_render_active(snapshot.onroad)' in source
