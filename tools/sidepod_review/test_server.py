"""Server, actions and command line of the review tool, on a synthetic recording (tests/make_fake_route.py).

  pytest -p no:cacheprovider tools/sidepod_review/test_server.py
"""
import http.client
import json
import os
import re
import shutil
import subprocess
import sys
import threading
import time

import pytest

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import actions
import server
from openpilot.starpilot.sidepod.tests import make_fake_route as fake


@pytest.fixture(scope="module")
def world(tmp_path_factory):
  root = tmp_path_factory.mktemp("review")
  drive = root / "drive"
  route = fake.make_fake_route(str(drive / "stock"), pod_root=str(drive / "pod"), n_segments=2, segment_s=6.0, defects=False)
  web = root / "web"
  web.mkdir()
  (web / "index.html").write_text("<p>page</p>")
  (root / "secret.txt").write_text("SECRET")
  os.symlink(root / "secret.txt", web / "link.txt")
  old = dict(os.environ)
  os.environ.update(REVIEW_HOME=str(root / "home"), REVIEW_EXPORT_DIR=str(root / "exports"), REVIEW_DEFAULT_FOLDER=str(drive))
  acts = actions.Actions()
  s = server.Server(acts, port=0, web=str(web))
  threading.Thread(target=s.serve_forever, daemon=True).start()
  yield type("World", (), {"root": root, "drive": drive, "route": route, "server": s, "actions": acts, "port": s.server_address[1]})
  s.shutdown()
  s.server_close()
  os.environ.clear()
  os.environ.update(old)


def call(world, path, body=None, headers=None, method=None, host=None, raw=False):
  c = http.client.HTTPConnection("127.0.0.1", world.port, timeout=60)
  h = dict(headers or {})
  data = None
  if body is not None:
    data = json.dumps(body).encode()
    h.setdefault("Content-Type", "application/json")
  c.putrequest(method or ("GET" if body is None else "POST"), path, skip_host=True, skip_accept_encoding=True)
  c.putheader("Host", host or f"127.0.0.1:{world.port}")
  for k, v in h.items():
    c.putheader(k, v)
  if data is not None:
    c.putheader("Content-Length", str(len(data)))
  c.endheaders(data)
  r = c.getresponse()
  out = r.read()
  c.close()
  return r.status, out if raw or r.headers["Content-Type"] != "application/json" else json.loads(out)


def wait(world, jid, seconds=120):
  end = time.monotonic() + seconds
  while time.monotonic() < end:
    _, job = call(world, f"/api/job/{jid}")
    if job["state"] not in ("queued", "running"):
      return job
    time.sleep(0.1)
  raise AssertionError("job did not end")


@pytest.fixture(scope="module")
def rid(world):
  _, r = call(world, "/api/recordings")
  assert len(r["recordings"]) == 1
  rid = r["recordings"][0]["id"]
  assert call(world, f"/api/rec/{rid}/index")[0] == 409
  _, j = call(world, "/api/open", {"id": rid})
  job = wait(world, j["job"])
  assert job["state"] == "done", job
  assert job["result"]["rec"] == rid
  return rid


def test_binds_to_loopback_only(world):
  assert world.server.server_address[0] == "127.0.0.1"


def test_host_origin_and_content_type(world):
  assert call(world, "/api/status")[0] == 200
  assert call(world, "/api/status", host=f"localhost:{world.port}")[0] == 200
  assert call(world, "/api/status", host="evil.example")[0] == 403
  assert call(world, "/api/status", host=f"127.0.0.1:{world.port + 1}")[0] == 403
  assert call(world, "/api/status", headers={"Origin": "http://evil.example"})[0] == 403
  assert call(world, "/api/status", headers={"Origin": "null"})[0] == 403
  assert call(world, "/api/open", method="POST", headers={"Content-Type": "text/plain"})[0] == 415


def test_static_files_and_traversal(world):
  assert call(world, "/")[1] == b"<p>page</p>"
  bad = ["/../secret.txt", "/%2e%2e/secret.txt", "/..%2fsecret.txt", "/%2e%2e%2fsecret.txt", "/link.txt", "//etc/passwd",
         "/%2fetc%2fpasswd", "/a/../../secret.txt", "/..%5csecret.txt", "/%00", "/web/../../server.py"]
  for path in bad:
    status, body = call(world, path, raw=True)
    assert status == 404, (path, status)
    assert b"SECRET" not in body and b"root:" not in body


def test_index_and_moments(world, rid):
  _, idx = call(world, f"/api/rec/{rid}/index")
  assert set(idx["cameras"]) == {"front", "rear"} and len(idx["moments"]) > 200
  assert {"det", "tracks", "pictures"} <= {x["name"] for x in idx["layers"]}
  _, m = call(world, f"/api/rec/{rid}/moments?from=40&n=3")
  assert [x["i"] for x in m["moments"]] == [40, 41, 42]
  assert any(x["layers"]["det"].get("front") for x in call(world, f"/api/rec/{rid}/moments?from=0&n=100")[1]["moments"])
  assert call(world, f"/api/rec/{rid}/moments?n=1000")[0] == 400
  assert call(world, f"/api/rec/{rid}/moments?run=..%2F..%2Fx")[0] == 404
  _, s = call(world, f"/api/rec/{rid}/strip?name=speed")
  assert s["series"][0]["t"]
  assert call(world, f"/api/rec/{rid}/strip?name=../x")[0] == 404


def test_video_bytes_and_picture_identity(world, rid):
  _, idx = call(world, f"/api/rec/{rid}/index")
  pics = idx["cameras"]["front"]["pictures"]
  i = 37
  t, seg, off, ln, fid, key = pics[i]
  status, body = call(world, f"/api/rec/{rid}/video?cam=front&seg={seg}&offset={off}&length={ln}", raw=True)
  path = world.drive / "pod" / f"{world.route.route}--{seg}" / "pod_lf.hevc"
  assert status == 200 and body == path.read_bytes()[off:off + ln]
  for i in (0, 37, 119, 130, len(pics) - 1):
    rgb = world.actions.opened[rid][1].frame_rgb("front", i)
    assert fake.read_barcode(rgb)[-1] == pics[i][4], (i, fake.read_barcode(rgb))
  status, jpg = call(world, f"/api/rec/{rid}/frame.jpg?cam=front&i=37&w=320", raw=True)
  assert status == 200 and jpg[:2] == b"\xff\xd8"


def test_video_refuses_bad_requests(world, rid):
  base = f"/api/rec/{rid}/video?"
  for q in ("cam=../x&seg=0&offset=0&length=10", "cam=front&seg=9&offset=0&length=10", "cam=front&seg=..&offset=0&length=10",
            "cam=front&seg=0&offset=-1&length=10", "cam=front&seg=0&offset=0&length=0", "cam=front&seg=0&offset=0&length=99999999",
            "cam=front&seg=0&offset=99999999&length=10"):
    assert call(world, base + q, raw=True)[0] in (400, 404, 416), q
  assert call(world, "/api/rec/..%2f..%2fetc/video?cam=front&seg=0&offset=0&length=1")[0] in (404, 409)
  assert call(world, f"/api/rec/{rid}/frame.jpg?cam=front&i=-1")[0] == 404


def test_video_symlink_out_of_the_folder_is_refused(world, rid):
  path = world.drive / "pod" / f"{world.route.route}--0" / "pod_lf.hevc"
  keep = world.root / "keep.hevc"
  shutil.move(path, keep)
  os.symlink(world.root / "secret.txt", path)
  try:
    assert call(world, f"/api/rec/{rid}/video?cam=front&seg=0&offset=0&length=4", raw=True)[0] == 403
  finally:
    os.remove(path)
    shutil.move(keep, path)


def test_export_job(world, rid):
  import av
  before = sorted(p.name for p in world.drive.rglob("*"))
  _, j = call(world, f"/api/rec/{rid}/export", {"t0": 2, "t1": 3, "fps": 10, "layers": ["pictures", "det", "tracks", "grid"]})
  job = wait(world, j["job"])
  assert job["state"] == "done", job
  name = job["result"]["name"]
  assert re.fullmatch(r"review_\d\d-[A-Za-z]+-\d{4}_no-tracker_2-3s\.mp4|review_\d\d-[A-Za-z]+-\d{4}_[A-Za-z0-9-]+_2-3s\.mp4", name), name
  with av.open(job["result"]["path"]) as c:
    assert sum(1 for _ in c.decode(video=0)) == 10
    assert not set(c.metadata) - {"major_brand", "minor_version", "compatible_brands", "encoder"}
  assert [p.name for p in (world.root / "exports").iterdir()] == [name]
  assert sorted(p.name for p in world.drive.rglob("*")) == before      # nothing written into the recording
  for body in ({"t0": 3, "t1": 2}, {"t0": 0, "t1": 1, "fps": 7}, {"t0": 0, "t1": 1, "layers": ["x"]}):
    assert call(world, f"/api/rec/{rid}/export", body)[0] == 400
  assert call(world, "/api/reveal", {"name": "../secret.txt"})[0] == 404


def test_cancel_leaves_nothing(world, rid):
  _, j = call(world, f"/api/rec/{rid}/export", {"t0": 0, "t1": 12, "fps": 20})
  end = time.monotonic() + 60
  while call(world, f"/api/job/{j['job']}")[1]["done"] == 0 and time.monotonic() < end:
    time.sleep(0.05)
  call(world, f"/api/job/{j['job']}/cancel", {})
  job = wait(world, j["job"])
  assert job["state"] == "cancelled", job
  assert not [p for p in (world.root / "exports").iterdir() if "0-12" in p.name]


def test_folders(world):
  assert call(world, "/api/folders", {"path": str(world.root / "web")})[0] == 400
  assert call(world, "/api/folders", {"path": str(world.drive)})[1]["folders"] == [str(world.drive)]
  assert actions.linux_path("C:\\Users\\a\\x") == "/mnt/c/Users/a/x"


def cli(world, *args):
  p = subprocess.run([sys.executable, os.path.join(HERE, "cli.py"), *args, "--json"], capture_output=True, text=True,
                     env=world.actions.env(), timeout=300)
  return p.returncode, json.loads(p.stdout) if p.stdout.strip() else None, p.stderr


def test_command_line(world, rid, tmp_path):
  code, r, err = cli(world, "list")
  assert code == 0 and r["recordings"][0]["id"] == rid, err
  code, r, err = cli(world, "open", rid)
  assert code in (0, 1) and r["rec"] == rid, err
  code, r, err = cli(world, "data", str(world.drive), "--t", "4")
  assert code == 0 and abs(r["t"] - 4) < 0.1, err
  code, r, err = cli(world, "frame", rid, "--t", "4", "--out", str(tmp_path / "a.png"))
  assert code == 0 and (tmp_path / "a.png").stat().st_size > 1000, err
  code, r, err = cli(world, "events", rid)
  assert code in (0, 1) and isinstance(r["events"], list), err
  code, r, err = cli(world, "strip", rid, "speed")
  assert code == 0 and r["strips"][0]["name"] == "speed", err
  code, r, err = cli(world, "export", rid, "--t0", "1", "--t1", "1.5", "--fps", "10", "--out", str(tmp_path / "c.mp4"))
  assert code == 0 and (tmp_path / "c.mp4").is_file(), err
  code, r, err = cli(world, "export", rid, "--t0", "1", "--t1", "1.5", "--out", str(world.drive / "c.mp4"))
  assert code == 2 and "recording folder" in r["error"] and not (world.drive / "c.mp4").exists()
  assert cli(world, "data", "nothing", "--t", "0")[0] == 2


def test_tracker_run(world, rid):
  """a replay job, its run in the moments, and the lead comparison, on G2's synthetic drive (logs only: no video)."""
  from test_replay import CAL_DOC, write_drive
  from test_replay import SWAPPED
  folder = write_drive(world.root / "drive_replay", numbers=(0,), speed=2.0)
  _, r = call(world, "/api/folders", {"path": str(folder)})
  other = next(x["id"] for x in r["recordings"] if x["path"] == str(folder))
  try:
    cache = world.actions.cache_dir(world.actions._entry(other))
    os.makedirs(cache, exist_ok=True)
    with open(os.path.join(cache, "profile.json"), "w") as f:
      json.dump(dict(SWAPPED, calibration="cal.json"), f)
    with open(os.path.join(cache, "cal.json"), "w") as f:
      json.dump(CAL_DOC, f)
    _, j = call(world, "/api/open", {"id": other})
    assert wait(world, j["job"])["state"] == "done"
    assert call(world, f"/api/rec/{other}/replay", {"calibration": "/etc/passwd"})[0] == 404
    _, j = call(world, f"/api/rec/{other}/replay", {})
    job = wait(world, j["job"], 300)
    assert job["state"] == "done", job
    key = job["result"]["run"]
    _, idx = call(world, f"/api/rec/{other}/index")
    assert key in [r["key"] for r in idx["runs"]] and idx["run"] == key and idx["can_compute"] == ""
    _, m = call(world, f"/api/rec/{other}/moments?from=0&n=100&run={key}")
    assert m["run"] == key
    assert any(x["layers"]["tracks"]["top"] for x in m["moments"])
    assert call(world, f"/api/rec/{other}/lead?run={key}")[0] == 200
    for name in idx["strips"]:
      assert call(world, f"/api/rec/{other}/strip?name={name}&run={key}")[0] == 200, name
    code, r, err = cli(world, "runs", other)
    assert code == 0 and key in [x["key"] for x in r["runs"]], err
    code, r, err = cli(world, "replay", other, "--comma-lanes", "off")
    assert code == 0 and r["run"] != key, err
  finally:
    call(world, "/api/folders/remove", {"path": str(folder)})


def test_a_second_server_on_a_busy_port_fails_cleanly(world):
  with pytest.raises(OSError):
    server.Server(world.actions, port=world.port, web=str(world.root / "web"))
