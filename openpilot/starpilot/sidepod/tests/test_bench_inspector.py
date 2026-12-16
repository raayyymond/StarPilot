"""tools/bench_inspector.py: the Galaxy page `#/sidepod` served from a side folder, on a chosen port, against a chosen pod log root, on generated data;
nothing outside the three folders given is written; without a video decoder the page and the API say so plainly."""
import http.client
import json
import os
import threading

import pytest

from openpilot.starpilot.galaxy import sidepod_http
from openpilot.starpilot.sidepod import release
from openpilot.starpilot.sidepod.tests.make_fake_route import make_fake_route, pod_root_env  # noqa: F401
from openpilot.starpilot.sidepod.tools import bench_inspector as B


@pytest.fixture(scope="module")
def fake(tmp_path_factory, pod_root_env):
  return make_fake_route(tmp_path_factory.mktemp("bench_insp") / "root", n_segments=2, segment_s=6.0)


PRIVATE = {"OPENPILOT_PREFIX": "bench"}


def test_refusals(fake, tmp_path, monkeypatch):
  state = str(tmp_path / "state")
  monkeypatch.setenv("OPENPILOT_PREFIX", "bench")
  assert B.refusal(fake.pod_root, fake.root, state, device=False, env=PRIVATE) is None
  for env in ({}, {"OPENPILOT_PREFIX": ""}, {"OPENPILOT_PREFIX": " "}, {"OPENPILOT_PREFIX": "a/b"}):          # the stock bus has no prefix
    assert "OPENPILOT_PREFIX" in B.refusal(fake.pod_root, fake.root, state, device=False, env=env)
  assert "not a folder" in B.refusal(str(tmp_path / "nope"), fake.root, state, device=False, env=PRIVATE)
  assert "different folders" in B.refusal(fake.root, fake.root, state, device=False, env=PRIVATE)
  # on the device everything must lie in the side folder
  assert "outside /data/sidepod-wt" in B.refusal(fake.pod_root, fake.root, state, device=True, env=PRIVATE)
  # a release build refuses
  (tmp_path / release.RELEASE_FILE).write_text("{}")
  monkeypatch.setattr(release, "DEFAULT_ROOT", tmp_path)
  assert "release" in B.refusal(fake.pod_root, fake.root, state, device=False, env=PRIVATE)
  assert B.main(["--port", "0", "--pod-root", fake.pod_root, "--log-root", fake.root, "--state-dir", state]) == 2


def _serve(fake, tmp_path, monkeypatch):
  for k in ("POD_LOG_ROOT", "LOG_ROOT", "PARAMS_ROOT"):
    monkeypatch.setenv(k, "x")           # so that the test's teardown restores what B.make() sets
  server, pw_file = B.make(fake.pod_root, fake.root, str(tmp_path / "state"), 0)
  threading.Thread(target=server.serve_forever, kwargs={"poll_interval": .01}, daemon=True).start()
  return server, pw_file


def _request(server, method, path, cookie="", body=None):
  conn = http.client.HTTPConnection("127.0.0.1", server.server_port, timeout=20)
  headers = {"Cookie": cookie} if cookie else {}
  if method == "POST":
    headers.update({"Content-Type": "application/json", "Origin": f"http://127.0.0.1:{server.server_port}"})
  try:
    conn.request(method, path, json.dumps(body) if body is not None else None, headers)
    r = conn.getresponse()
    return r.status, r.read(), dict(r.getheaders())
  finally:
    conn.close()


def test_the_page_is_served_from_the_chosen_roots_and_touches_nothing_else(fake, tmp_path, monkeypatch):
  home = tmp_path / "home"
  home.mkdir()
  params = tmp_path / "params"
  params.mkdir()
  monkeypatch.setenv("HOME", str(home))
  monkeypatch.setenv("PARAMS_ROOT", str(params))
  server, pw_file = _serve(fake, tmp_path, monkeypatch)
  try:
    assert oct(os.stat(pw_file).st_mode & 0o777) == "0o600"
    password = open(pw_file).read().strip()
    assert _request(server, "GET", "/api/sidepod/routes")[0] == 401             # no session yet
    status, page, _ = _request(server, "GET", "/")
    assert status == 200 and b"<html" in page.lower()
    status, _, headers = _request(server, "POST", "/api/auth/login", body={"password": password})
    assert status == 200
    cookie = headers["Set-Cookie"].split(";", 1)[0]
    status, body, _ = _request(server, "GET", "/api/sidepod/routes", cookie)
    assert status == 200 and fake.route in {r["route"] for r in json.loads(body)["routes"]}
    status, body, _ = _request(server, "GET", f"/api/sidepod/summary?route={fake.route}", cookie)
    assert status == 200 and json.loads(body)["route"] == fake.route
    # the roots were taken from the arguments
    assert os.environ["POD_LOG_ROOT"] == os.path.realpath(fake.pod_root) and os.environ["LOG_ROOT"] == os.path.realpath(fake.root)
    assert os.environ["PARAMS_ROOT"] == os.path.join(os.path.realpath(tmp_path / "state"), "params")      # never the device's parameter store
  finally:
    server.shutdown()
    server.server_close()
  # nothing was written to the process's home or to the parameter store; the state folder holds only the access record and the password
  assert [str(p.relative_to(tmp_path)) for p in [*home.rglob("*"), *params.rglob("*")]] == []
  held = set(os.listdir(tmp_path / "state"))
  assert {"access", B.PASSWORD_FILE} <= held <= {"access", "pairing", "params", B.PASSWORD_FILE}


def test_without_a_video_decoder_the_api_and_the_page_say_so(fake, tmp_path, monkeypatch):
  note = "Camera pictures cannot be shown on this device: test"
  monkeypatch.setattr(sidepod_http, "video_decoder", lambda: (False, note))
  server, pw_file = _serve(fake, tmp_path, monkeypatch)
  try:
    _, _, headers = _request(server, "POST", "/api/auth/login", body={"password": open(pw_file).read().strip()})
    cookie = headers["Set-Cookie"].split(";", 1)[0]
    status, body, _ = _request(server, "GET", "/api/sidepod/capabilities", cookie)
    assert status == 200 and json.loads(body) == {"video_decode": False, "video_note": note}
    status, body, _ = _request(server, "GET", f"/api/sidepod/frame.jpg?route={fake.route}&cam=lf&t=3", cookie)
    assert status == 501 and json.loads(body)["code"] == "no_video_decoder" and json.loads(body)["error"] == note
    status, _, _ = _request(server, "GET", f"/api/sidepod/frame/info?route={fake.route}&cam=lf&t=3", cookie)
    assert status == 200                                                          # nothing is decoded for the frame info
  finally:
    server.shutdown()
    server.server_close()


def test_the_page_shows_the_decoder_note():
  js = open(os.path.join(os.path.dirname(sidepod_http.__file__), "web/js/sidepod.js")).read()
  assert 'get("capabilities"' in js and "video.video_decode" in js and "{{ video.video_note }}" in js


def test_the_decoder_check_answers_with_a_plain_note_when_neither_exists(monkeypatch):
  import shutil
  monkeypatch.setattr(shutil, "which", lambda name: None)
  import importlib.util
  monkeypatch.setattr(importlib.util, "find_spec", lambda name, *a: None)
  ok, note = sidepod_http.video_decoder()
  assert not ok and "PC" in note and "no ffmpeg" in note


def test_it_opens_no_subscriber_on_a_stock_service(fake, tmp_path, monkeypatch):
  """make_server builds EvidenceSource (ten stock services) unless it is parked; this tool must never subscribe to a stock service, before or while serving"""
  from openpilot.cereal import messaging as m2
  from openpilot.starpilot.galaxy import evidence
  opened = []

  def record(orig):
    def wrapper(services, *a, **k):
      opened.extend([services] if isinstance(services, str) else list(services))
      return orig(services, *a, **k)
    return wrapper
  for mod in (m2,):
    for fn in ("SubMaster", "sub_sock"):
      monkeypatch.setattr(mod, fn, record(getattr(mod, fn)))

  def refuse(*a, **k):
    raise AssertionError("EvidenceSource was built")
  monkeypatch.setattr(evidence, "EvidenceSource", refuse)
  server, pw_file = _serve(fake, tmp_path, monkeypatch)
  try:
    _, _, headers = _request(server, "POST", "/api/auth/login", body={"password": open(pw_file).read().strip()})
    cookie = headers["Set-Cookie"].split(";", 1)[0]
    for path in ("/", "/api/sidepod/routes", "/api/sidepod/calibration", "/api/auth/session"):
      _request(server, "GET", path, cookie)
  finally:
    server.shutdown()
    server.server_close()
  assert all(n.startswith("pod") for n in opened), f"stock services subscribed: {[n for n in opened if not n.startswith('pod')]}"


def _server_routes():
  """every path literal of the server's own routing code (`path == '/x'`, `startswith('/x')`, tuples of them)"""
  import re
  text = open(os.path.join(os.path.dirname(sidepod_http.__file__), "server.py")).read()
  lit = set(re.findall(r"'(/[A-Za-z0-9_./-]*)'", text))
  return sorted(p for p in lit if p != "/" and len(p) > 1)


def test_only_the_inspector_is_served_every_other_route_is_404(fake, tmp_path, monkeypatch):
  routes = _server_routes()
  assert len(routes) > 100 and "/api/sidepod/" in routes, "the route scan is broken"
  allowed = lambda method, p: B.route_allowed(method, p, __import__("openpilot.starpilot.galaxy.server", fromlist=["WEB"]).WEB)
  server, pw_file = _serve(fake, tmp_path, monkeypatch)
  try:
    _, _, headers = _request(server, "POST", "/api/auth/login", body={"password": open(pw_file).read().strip()})
    cookie = headers["Set-Cookie"].split(";", 1)[0]
    refused = 0
    for p in routes:
      for method in ("GET", "POST"):
        for path in {p, p.rstrip("/") + "/x"}:
          if allowed(method, path):
            continue
          status, _, _ = _request(server, method, path, cookie, body={} if method == "POST" else None)
          assert status == 404, (method, path, status)
          refused += 1
    assert refused > 300
    for method in ("DELETE", "PUT", "PATCH"):
      assert _request(server, method, "/api/sidepod/routes", cookie)[0] == 404
    # what the inspector needs still works
    assert _request(server, "GET", "/", cookie)[0] == 200
    assert _request(server, "GET", "/api/sidepod/capabilities", cookie)[0] == 200
    assert _request(server, "GET", "/js/sidepod.js", cookie)[0] == 200
    assert _request(server, "GET", "/api/auth/session", cookie)[0] == 200
    assert _request(server, "GET", "/js/../server.py", cookie)[0] == 404
  finally:
    server.shutdown()
    server.server_close()


def test_the_route_filter_by_rule(tmp_path):
  web = tmp_path
  (web / "js").mkdir()
  (web / "js" / "a.js").write_text("x")
  ok = lambda m, p: B.route_allowed(m, p, web)
  assert ok("GET", "/") and ok("GET", "/js/a.js") and ok("GET", "/api/sidepod/routes") and ok("POST", "/api/sidepod/calibration/redo")
  assert ok("POST", "/api/auth/login") and ok("GET", "/api/auth/session")
  assert not ok("GET", "/js/missing.js") and not ok("GET", "/api/software/update") and not ok("POST", "/api/hotspot")
  assert not ok("DELETE", "/api/sidepod/routes") and not ok("GET", "/api/sidepod") and not ok("GET", "/../etc/passwd")
