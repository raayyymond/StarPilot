"""StarPort's car screen no longer follows the comma's "Comma display while driving" choice: it always composes from
its own layout, and the legacy stream_content (config or ./aapreview --stream-content) is only reported."""
import ast
import json
from pathlib import Path

import pytest

from openpilot.starpilot.system.starport import current_car_ui, projection_onroad
from openpilot.starpilot.system.starport import identity as identity_store
from openpilot.starpilot.system.starport.render_profile import RenderSummary


def test_the_session_reads_no_comma_display_choice():
  source = Path(current_car_ui.__file__).read_text()
  ast.parse(source)
  assert not hasattr(current_car_ui, 'saved_stream_content')
  assert 'drive_render' not in source


def test_every_frame_may_be_camera_paced():
  """Pacing follows the camera the frame actually drew (layout.camera_stream), not a configured content."""
  source = Path(current_car_ui.__file__).read_text()
  assert '    camera_pacer = CameraPacer()\n' in source
  assert 'camera_paced = layout.camera_stream is not None and camera_pacer is not None' in source


@pytest.mark.parametrize('override', [None, 'birds_eye', 'full'])
def test_legacy_content_is_only_reported(override):
  source = Path(current_car_ui.__file__).read_text()
  start = source.index('    stream_content = stream_content or config["stream_content"]\n')
  block = source[start:source.index('\n', start)].strip()
  scope = {'stream_content': override, 'config': {'stream_content': 'birds_eye'}}
  exec(block, scope)
  assert scope['stream_content'] == (override or 'birds_eye')
  assert set(projection_onroad.CONTENTS) == {'birds_eye', 'full'}


def test_preview_passes_the_content_override_to_the_renderer():
  from openpilot.tools.starport import preview
  assert preview.parse_args([]).stream_content is None
  assert preview.parse_args(['--stream-content', 'full']).stream_content == 'full'
  assert preview.renderer_command('f', 't', 'c', 'full')[-2:] == ['--stream-content', 'full']
  assert '--stream-content' not in preview.renderer_command('f', 't', 'c')


def test_stream_content_config_defaults_and_validation(tmp_path):
  path = tmp_path / 'config.json'
  assert identity_store.load_config(path)['stream_content'] == 'birds_eye'
  path.write_text(json.dumps({'config_version': identity_store.CONFIG_VERSION, 'stream_content': 'full'}))
  assert identity_store.load_config(path)['stream_content'] == 'full'
  for bad in ('camera', '', 3, None):
    path.write_text(json.dumps({'config_version': identity_store.CONFIG_VERSION, 'stream_content': bad}))
    assert identity_store.load_config(path)['stream_content'] == 'birds_eye'


def test_render_summary_reports_phases_drops_content_and_pacing():
  summary = RenderSummary(0.0, interval=1.0, content='birds_eye')
  for began in (0.0, 0.5):
    summary.add('update', 0.001)
    summary.add('prepare', 0.0005)
    summary.add('draw', 0.010)
    summary.add('submit', 0.002)
    summary.add('readback_wait', 0.004)
    assert summary.frame_done(began, began + 0.02) is None
  summary.drop()
  report = summary.frame_done(0.98, 1.0, camera_paced=True)
  assert report == {'event': 'render_stats', 'fps': 3.0, 'frame_ms': 20.0, 'update_ms': 0.67, 'prepare_ms': 0.33,
                    'draw_ms': 6.67, 'submit_ms': 1.33, 'readback_wait_ms': 2.67, 'dropped': 1,
                    'content': 'birds_eye', 'paced': 'interval'}
  for began in (1.0, 1.5):
    summary.frame_done(began, began + 0.01, camera_paced=True)
  report = summary.frame_done(1.99, 2.0, camera_paced=True)
  assert report['paced'] == 'camera' and report['dropped'] == 0 and report['draw_ms'] == 0.0
