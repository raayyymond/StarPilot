"""Galaxy endpoints of the side-pod inspector (`/api/sidepod/...`).

Thin adapters: every JSON answer is the document the CLI prints for the same command and arguments
(`starpilot/sidepod/podinspect/commands.py`), the picture is the CLI's frame decoded to JPEG. Local connections with a
Galaxy session only, like the route and replay endpoints. The log root is the device's (`LOG_ROOT`), never a request
parameter. One request runs at a time: the inspector's caches are not shared between threads.
A request does the same bounded work whatever the disk holds: `routes?health=1` analyses at most HEALTH_BUDGET routes that are not cached yet.
"""
import re
import threading
from urllib.parse import parse_qs, urlsplit

from openpilot.starpilot.sidepod.podinspect import commands as C
from openpilot.starpilot.sidepod.podinspect.store import ALLOW_PATHS, InspectError

PREFIX = '/api/sidepod/'
ROUTE = re.compile(r'[A-Za-z0-9_.-]+(--[A-Za-z0-9_.-]+)*(/[0-9]+(:[0-9]*)?)?\Z')
NAME = re.compile(r'[A-Za-z]{1,16}\Z')
OVERLAYS = {'dets', 'lanes', 'tracks'}
_LOCK = threading.Lock()
HEALTH_BUDGET = 3     # routes analysed per `routes?health=1` request; the rest report health_pending and fill in on later requests
STATUS = {'route_not_found': 404, 'no_logs': 404, 'no_frames': 404, 'no_video': 404, 'no_root': 404, 'no_pod_data': 404, 'pod_tree_mismatch': 409}


class BadRequest(Exception):
  pass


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
