"""The Galaxy endpoints return what the CLI returns (same documents, same bytes), refuse bad input and bad callers."""
import json

import pytest

from openpilot.starpilot.galaxy import sidepod_http as H
from openpilot.starpilot.sidepod.podinspect import commands as C
from openpilot.starpilot.sidepod.podinspect import store
from openpilot.starpilot.sidepod.tests.make_fake_route import make_fake_route, pod_root_env  # noqa: F401


@pytest.fixture(scope="module")
def fake(tmp_path_factory, pod_root_env):
  return make_fake_route(tmp_path_factory.mktemp("http") / "root", n_segments=2, segment_s=6.0)


@pytest.fixture(autouse=True)
def device_root(fake, monkeypatch):
  monkeypatch.setattr(store.Paths, "log_root", lambda: fake.root)


def same(a, b):
  assert json.dumps(a, sort_keys=True, allow_nan=False) == json.dumps(b, sort_keys=True, allow_nan=False)


def test_endpoints_return_the_cli_documents(fake):
  r = fake.route
  same(H.answer("routes", {})[0], C.cmd_routes(None, None, False, 20, False))
  same(H.answer("routes", {"route": [r], "health": ["1"]})[0], C.cmd_routes(None, r, True, 20, False))
  same(H.answer("summary", {"route": [r]})[0], C.cmd_summary(r, None))
  same(H.answer("streams", {"route": [r], "pod": ["0"], "cam": ["lf"], "series": ["20"]})[0], C.cmd_streams(r, None, 0, "lf", None, C.DEFAULT_LIMIT, 20))
  same(H.answer("sync", {"route": [r]})[0], C.cmd_sync(r, None))
  same(H.answer("tracks", {"route": [r], "t0": ["3"], "t1": ["3.2"], "lanes": ["1"]})[0], C.cmd_tracks(r, None, 3.0, 3.2, None, C.DEFAULT_LIMIT, True))
  same(H.answer("frame/info", {"route": [r], "cam": ["rr"], "t": ["4"]})[0], C.cmd_frame_info(r, "rr", 4.0))
  same(H.answer("export", {"route": [r], "limit": ["7"]})[0], C.cmd_export(r, None, 7))


def test_picture_is_the_cli_frame_as_jpeg(fake):
  from io import BytesIO

  from PIL import Image
  doc, (ctype, data) = H.answer("frame.jpg", {"route": [fake.route], "cam": ["lf"], "t": ["3"], "width": ["200"]})
  assert doc is None and ctype == "image/jpeg"
  img = Image.open(BytesIO(data))
  assert img.format == "JPEG" and img.size[0] == 200


@pytest.mark.parametrize("name,query", [
  ("summary", {}), ("summary", {"route": ["../etc"]}), ("summary", {"route": ["a b"]}), ("summary", {"route": ["x/../../y"]}),
  ("frame.jpg", {"route": ["r--0"], "cam": ["lf;rm"], "t": ["1"]}), ("frame.jpg", {"route": ["r--0"], "cam": ["lf"], "t": ["nan"]}),
  ("frame.jpg", {"route": ["r--0"], "cam": ["lf"], "t": ["1"], "width": ["99999"]}), ("streams", {"route": ["r--0"], "series": ["-1"]}),
  ("nonsense", {}),
])
def test_bad_requests_are_refused(name, query):
  with pytest.raises(H.BadRequest):
    H.answer(name, query)


class Handler:
  def __init__(self, path, local=True, session=True):
    self.path, self.local, self.session, self.sent = path, local, session, None

  def direct_local(self):
    return self.local

  def require_session(self):
    if not self.session:
      self.sent = (401, None)
    return self.session

  def json(self, status, body):
    self.sent = (status, body)

  def respond(self, status, body, ctype):
    self.sent = (status, body, ctype)


def test_get_requires_local_connection_and_session(fake):
  path = H.PREFIX + "summary"
  h = Handler(path + "?route=" + fake.route, local=False)
  H.get(h, path)
  assert h.sent[0] == 403
  h = Handler(path + "?route=" + fake.route, session=False)
  H.get(h, path)
  assert h.sent == (401, None)
  h = Handler(path + "?route=" + fake.route)
  H.get(h, path)
  assert h.sent[0] == 200
  same(h.sent[1], C.cmd_summary(fake.route, None))


def test_get_maps_errors_to_statuses(fake):
  path = H.PREFIX + "summary"
  h = Handler(path + "?route=nope--0")
  H.get(h, path)
  assert h.sent[0] == 404 and h.sent[1]["code"] == "route_not_found"
  h = Handler(path + "?route=..%2Fx")
  H.get(h, path)
  assert h.sent[0] == 400
  h = Handler(H.PREFIX + "frame.jpg?route=" + fake.route + "&cam=lf&t=2&width=120")
  H.get(h, H.PREFIX + "frame.jpg")
  assert h.sent[0] == 200 and h.sent[2] == "image/jpeg"
