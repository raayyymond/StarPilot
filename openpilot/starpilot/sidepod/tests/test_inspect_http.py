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


# --- calibration card: GET document and the redo request ---------------------------------------------------------------
from openpilot.starpilot.sidepod import calibration_display as D  # noqa: E402
from openpilot.tools.simhil import pods as sim_pods  # noqa: E402


class FakeParams:
  def __init__(self):
    self.values = {}

  def put(self, key, value):
    self.values[key] = value


class FakeSource:
  def __init__(self, scene, t, enabled=True):
    messages = sim_pods.messages_at(scene, t)
    self.stamp = max(m.logMonoTime for m in messages.values())
    self.messages, self.enabled_flag, self.params = messages, enabled, FakeParams()


@pytest.fixture
def live(monkeypatch):
  def install(scene, t=3.0, enabled=True):
    source = FakeSource(scene, t, enabled)
    sm = type("SM", (), {})()
    sm.seen = {k: True for k in source.messages}
    sm.alive = {}
    sm.valid = {}
    sm.logMonoTime = {k: m.logMonoTime for k, m in source.messages.items()}
    sm.update = lambda timeout=0: None
    sm.__class__.__getitem__ = lambda self, name: getattr(source.messages[name], name)
    holder = type("Live", (), {})()
    holder.params, holder.sm = source.params, sm
    holder.source = type("Src", (), {"enabled": lambda self, now: source.enabled_flag})()
    monkeypatch.setattr(H, "live", lambda: holder)
    monkeypatch.setattr(H.time, "monotonic_ns", lambda: source.stamp + 100_000_000)
    return source
  return install


def test_calibration_document_is_the_display_document(live):
  live("working")
  doc = H.calibration_document()
  assert doc["enabled"] and doc["live"] and {p["side"] for p in doc["pods"]} == {"left", "right"}
  assert all(p["colour"] == D.GREEN for p in doc["pods"])


def test_calibration_get_needs_local_and_session(live):
  live("working")
  path = H.PREFIX + "calibration"
  h = Handler(path, local=False)
  H.get(h, path)
  assert h.sent[0] == 403
  h = Handler(path, session=False)
  H.get(h, path)
  assert h.sent == (401, None)
  h = Handler(path)
  H.get(h, path)
  assert h.sent[0] == 200 and h.sent[1]["enabled"]


def test_redo_writes_exactly_the_reset_key(live):
  source = live("working")
  serial = H.calibration_document()["pods"][0]["serial"]
  h = Handler(H.PREFIX + "calibration/redo")
  H.post(h, H.PREFIX + "calibration/redo", {"pod": serial})
  assert h.sent[0] == 200
  assert list(source.params.values) == ["SidePodCalibrationReset"]
  generation, target = source.params.values["SidePodCalibrationReset"].split(":")
  assert target == serial and generation == h.sent[1]["generation"] and generation
  h = Handler(H.PREFIX + "calibration/redo")
  H.post(h, H.PREFIX + "calibration/redo", {"pod": "all"})
  assert h.sent[0] == 200 and source.params.values["SidePodCalibrationReset"].endswith(":all")


@pytest.mark.parametrize("payload", [{}, {"pod": 1}, {"pod": "a:b"}, {"pod": ""}, {"pod": "x" * 40}, {"pod": "all", "extra": 1}, [], "all"])
def test_redo_refuses_bad_bodies_and_writes_nothing(live, payload):
  source = live("working")
  h = Handler(H.PREFIX + "calibration/redo")
  H.post(h, H.PREFIX + "calibration/redo", payload)
  assert h.sent[0] == 400 and source.params.values == {}


def test_redo_refused_when_not_local_without_session_unknown_pod_or_feature_off(live):
  source = live("working")
  path = H.PREFIX + "calibration/redo"
  h = Handler(path, local=False)
  H.post(h, path, {"pod": "all"})
  assert h.sent[0] == 403
  h = Handler(path, session=False)
  H.post(h, path, {"pod": "all"})
  assert h.sent == (401, None)
  h = Handler(path)
  H.post(h, path, {"pod": "NOSUCHPOD"})
  assert h.sent[0] == 404
  off = live("working", enabled=False)
  h = Handler(path)
  H.post(h, path, {"pod": "all"})
  assert h.sent[0] == 409 and off.params.values == {} and source.params.values == {}


def test_server_routes_the_redo_post_with_the_other_guards():
  import pathlib
  text = pathlib.Path(H.__file__).with_name("server.py").read_text()
  assert text.count("/api/sidepod/calibration/redo") >= 2 and "'/api/sidepod/'" in text
  assert "sidepod_http.post(self, path, payload)" in text
