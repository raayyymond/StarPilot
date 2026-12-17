"""Galaxy endpoints of the side-pod inspector (`/api/sidepod/...`).

Thin adapters: every JSON answer is the document the CLI prints for the same command and arguments
(`starpilot/sidepod/podinspect/commands.py`), the picture is the CLI's frame decoded to JPEG. Local connections with a
Galaxy session only, like the route and replay endpoints. The log root is the device's (`LOG_ROOT`), never a request
parameter. One request runs at a time: the inspector's caches are not shared between threads.
A request does the same bounded work whatever the disk holds: `routes?health=1` analyses at most HEALTH_BUDGET routes that are not cached yet.
"""
import re
import threading
import time
from urllib.parse import parse_qs, urlsplit

from openpilot.starpilot.sidepod import calibration_display as display

from openpilot.starpilot.sidepod.podinspect import commands as C
from openpilot.starpilot.sidepod.podinspect.store import ALLOW_PATHS, InspectError

PREFIX = '/api/sidepod/'
ROUTE = re.compile(r'[A-Za-z0-9_.-]+(--[A-Za-z0-9_.-]+)*(/[0-9]+(:[0-9]*)?)?\Z')
NAME = re.compile(r'[A-Za-z]{1,16}\Z')
OVERLAYS = {'dets', 'lanes', 'tracks'}
_LOCK = threading.Lock()
HEALTH_BUDGET = 3     # routes analysed per `routes?health=1` request; the rest report health_pending and fill in on later requests
STATUS = {'route_not_found': 404, 'no_logs': 404, 'no_frames': 404, 'no_video': 404, 'no_root': 404, 'no_pod_data': 404, 'pod_tree_mismatch': 409,
          'no_video_decoder': 501}


class BadRequest(Exception):
  pass


def video_decoder():
  """-> (available, plain-language note).  A picture is decoded by ffmpeg (HEVC, the fork's FrameReader) or by PyAV (any other codec); the comma has
  neither (no PyAV), so pictures are shown on the PC copy of the recording.  Everything else on the page (health, sync, plots, top-down view) needs no decoder."""
  import importlib.util
  import shutil
  if shutil.which('ffmpeg') or importlib.util.find_spec('av') is not None:
    return True, ''
  return False, ('Camera pictures cannot be shown on this device: it has no video decoder (no ffmpeg, no PyAV). '
                 'Copy the recording to a PC and open this page there to see the pictures. Health, timing, plots and the top-down view work here.')


# --- calibration card (design 4): the live status document and the redo request --------------------------------------
RESET_KEY = 'SidePodCalibrationReset'
SERIAL = re.compile(r'[A-Za-z0-9_-]{1,32}\Z')
_LIVE = None
_LIVE_LOCK = threading.Lock()


class _Live:
  """The Galaxy process's own view of the three pod services and the saved preference. READS pod messages only."""

  def __init__(self):
    from openpilot.common.params import Params
    import cereal.messaging as messaging
    self.params = Params()
    self.sm = messaging.SubMaster(['podLinkState', 'podCalibration', 'podTracks'])
    self.source = display.LiveSource(self.params)


def live():
  global _LIVE
  with _LIVE_LOCK:
    if _LIVE is None:
      _LIVE = _Live()
    return _LIVE


def calibration_document(now_ns=None):
  """The document `calibration_display.document` builds for the 3X rows, from the live messages; `enabled` false while the feature is off."""
  now_ns = time.monotonic_ns() if now_ns is None else now_ns
  source = live()
  with _LIVE_LOCK:
    source.sm.update(0)
    link, calibration, tracks = display.read_sm(source.sm, now_ns)
    enabled = source.source.enabled(now_ns)
  return display.document(enabled, link, calibration, tracks, now_ns)


def new_generation():
  return f'{time.time_ns() // 1_000_000:x}'


def request_redo(pod, now_ns=None):
  """Write `<generation>:<serial or all>` to the reset key. -> (status, body)."""
  if type(pod) is not str or not (pod == 'all' or SERIAL.fullmatch(pod)):
    return 400, {'error': 'Invalid pod', 'code': 'bad_request'}
  document = calibration_document(now_ns)
  if not document['enabled']:
    return 409, {'error': 'Side pods are turned off', 'code': 'disabled'}
  if pod != 'all' and document['live'] and pod not in {p['serial'] for p in document['pods']}:
    return 404, {'error': 'That pod is not connected', 'code': 'unknown_pod'}
  generation = new_generation()
  try:
    live().params.put(RESET_KEY, f'{generation}:{pod}')
  except (OSError, KeyError, TypeError, ValueError):
    return 503, {'error': 'The request could not be saved', 'code': 'unavailable'}
  return 200, {'generation': generation, 'live': document['live']}


def post(handler, path, payload):
  """POST /api/sidepod/calibration/redo with {"pod": "<serial>" | "all"}; the caller has parsed the JSON body."""
  if not handler.direct_local():
    handler.json(403, {'error': 'Side pods require a local Galaxy connection', 'code': 'local_only'})
    return
  if not handler.require_session():
    return
  if path != PREFIX + 'calibration/redo' or type(payload) is not dict or set(payload) != {'pod'}:
    handler.json(400, {'error': 'Invalid request', 'code': 'bad_request'})
    return
  try:
    status, body = request_redo(payload['pod'])
  except Exception:   # noqa: BLE001 - no pod service must not take the server's thread down
    status, body = 503, {'error': 'The request could not be saved', 'code': 'unavailable'}
  handler.json(status, body)


def _arg(q, name, kind=str, default=None, minimum=None, maximum=None):
  values = q.get(name)
  if not values:
    return default
  try:
    value = kind(values[0])
  except ValueError as error:
    raise BadRequest(f'Invalid {name}') from error
  if kind is float and value != value:
    raise BadRequest(f'Invalid {name}')
  if (minimum is not None and value < minimum) or (maximum is not None and value > maximum):
    raise BadRequest(f'Invalid {name}')
  return value


def _route(q):
  route = _arg(q, 'route')
  if route is None or not ROUTE.fullmatch(route) or '..' in route:
    raise BadRequest('Invalid route')
  return route


def _name(q, key):
  value = _arg(q, key)
  if value is not None and not NAME.fullmatch(value):
    raise BadRequest(f'Invalid {key}')
  return value


def answer(name, q):
  """-> (JSON document, None) or (None, (content type, bytes)). Raises BadRequest / InspectError."""
  limit = _arg(q, 'limit', int, C.DEFAULT_LIMIT, 0, 100000)
  if name == 'capabilities':
    ok, note = video_decoder()
    return {'video_decode': ok, 'video_note': note}, None
  if name == 'routes':
    route = _arg(q, 'route')
    if route is not None and not ROUTE.fullmatch(route):
      raise BadRequest('Invalid route')
    return C.cmd_routes(None, route, _arg(q, 'health', int, 0) == 1, _arg(q, 'limit', int, 20, 0, 1000), _arg(q, 'all', int, 0) == 1,
                        health_budget=HEALTH_BUDGET), None
  if name == 'summary':
    return C.cmd_summary(_route(q), None, limit), None
  if name == 'streams':
    return C.cmd_streams(_route(q), None, _arg(q, 'pod', int, None, 0, 1), _name(q, 'cam'), _name(q, 'stream'), limit,
                         _arg(q, 'series', int, 0, 0, 500)), None
  if name == 'sync':
    return C.cmd_sync(_route(q), None, _arg(q, 'window', float, 10.0, 1.0, 120.0), limit), None
  if name == 'tracks':
    return C.cmd_tracks(_route(q), None, _arg(q, 't0', float), _arg(q, 't1', float), _name(q, 'side'), limit, _arg(q, 'lanes', int, 0) == 1), None
  if name == 'export':
    return C.cmd_export(_route(q), None, limit), None
  if name == 'frame/info':
    return C.cmd_frame_info(_route(q), _name(q, 'cam'), _arg(q, 't', float, 0.0), None), None
  if name == 'frame.jpg':
    ok, note = video_decoder()
    if not ok:
      raise InspectError('no_video_decoder', note)
    overlay = [o for o in (_arg(q, 'overlay', str, 'dets,lanes')).split(',') if o in OVERLAYS]
    doc = C.cmd_frame(_route(q), _name(q, 'cam'), _arg(q, 't', float, 0.0), None, overlay, None, _arg(q, 'width', int, None, 16, 4096), None, 'jpg')
    return None, ('image/jpeg', doc['_image'])
  raise BadRequest('Unknown request')


def get(handler, path):
  """Handle one GET under /api/sidepod/; the caller has not answered yet."""
  if not handler.direct_local():
    handler.json(403, {'error': 'Side pods require a local Galaxy connection', 'code': 'local_only'})
    return
  if not handler.require_session():
    return
  if path == PREFIX + 'calibration':
    try:
      handler.json(200, calibration_document())
    except Exception:   # noqa: BLE001
      handler.json(503, {'error': 'The side-pod status is not available', 'code': 'unavailable'})
    return
  query = parse_qs(urlsplit(handler.path).query, keep_blank_values=False)
  try:
    with _LOCK:
      token = ALLOW_PATHS.set(False)      # a request names routes under the device's log root, never a filesystem path
      try:
        document, picture = answer(path[len(PREFIX):], query)
      finally:
        ALLOW_PATHS.reset(token)
  except BadRequest as error:
    handler.json(400, {'error': str(error), 'code': 'bad_request'})
    return
  except InspectError as error:
    handler.json(STATUS.get(error.code, 400), {'error': error.message, 'code': error.code})
    return
  except Exception:   # noqa: BLE001 - a damaged recording must not take the server's thread down
    handler.json(500, {'error': 'The side-pod data could not be read', 'code': 'internal'})
    return
  if document is not None:
    document.pop('_image', None)
    handler.json(200, document)
  else:
    handler.respond(200, picture[1], picture[0])
