"""The parts joined, on a synthetic recording: setting a recording up, privacy of what leaves the tool, damaged recordings, export sizes, raw steps.

  pytest -p no:cacheprovider tools/sidepod_review/test_join.py
"""
import json
import os
import re
import shutil
import sys

import numpy as np
import pytest
import zstandard

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import actions
import layers
import profile_setup
import replay
from actions import ReviewError
from openpilot.cereal import log
from openpilot.starpilot.sidepod.tests import make_fake_route as fake

VIN, DONGLE = "000TESTVEH0000001", "d0ngle1dmarker00"          # made up: no maker code starts with 000
LAT, LON = -48.876543, -123.393210                               # open sea
LENS = {"fx": 430.0, "fy": 431.5, "cx": 935.0, "cy": 565.0, "k": [0.04, 0.012, -0.006, 0.0011]}    # an invented lens


def add_identity(path):
  """VIN, dongle id and a position into a stock log, as a real one has them."""
  with open(path, "rb") as f:
    data = zstandard.ZstdDecompressor().stream_reader(f.read(), read_across_frames=True).read()
  first = next(iter(log.Event.read_multiple_bytes(data))).logMonoTime
  extra = b""
  for which in ("initData", "carParams", "gpsLocationExternal"):
    m = log.Event.new_message(logMonoTime=first + 1000)
    body = m.init(which)
    if which == "initData":
      body.dongleId = DONGLE
    elif which == "carParams":
      body.carVin = VIN
      body.wheelbase = 2.70
    else:
      body.latitude, body.longitude = LAT, LON
    extra += m.to_bytes()
  with open(path, "wb") as f:
    f.write(zstandard.ZstdCompressor().compress(data + extra))


def setup_values(folder):
  for view, fx in (("front", 430.0), ("rear", 436.0)):
    with open(folder / f"lens_{view}.json", "w") as f:
      json.dump({**LENS, "fx": fx, "width": 1920, "height": 1080, "model": "KB4"}, f)
  return {"side": "left", "front_camera": 0, "lens_front": str(folder / "lens_front.json"), "lens_rear": str(folder / "lens_rear.json"),
          "lens_height": 1.10, "lens_side": 1.05, "lens_back": 1.75}


@pytest.fixture(scope="module")
def world(tmp_path_factory):
  root = tmp_path_factory.mktemp("join")
  drive = root / "drive"
  route = fake.make_fake_route(str(drive / "stock"), pod_root=str(drive / "pod"), n_segments=3, segment_s=6.0, defects=False)
  for p in (drive / "stock").glob("*/rlog.zst"):
    add_identity(p)
  old = dict(os.environ)
  os.environ.update(REVIEW_HOME=str(root / "home"), REVIEW_EXPORT_DIR=str(root / "exports"), REVIEW_DEFAULT_FOLDER=str(drive))
  acts = actions.Actions()
  rid = acts.recordings()["recordings"][0]["id"]
  yield type("World", (), {"root": root, "drive": drive, "route": route.route, "actions": acts, "rid": rid})
  os.environ.clear()
  os.environ.update(old)


def test_set_up_says_what_is_missing_then_makes_the_tracker_computable(world):
  a, rid = world.actions, world.rid
  before = a.profile(rid)
  assert not before["present"] and "which side of the car the pod is on" in before["missing"] and "the front camera's lens file" in before["missing"]
  idx = a.index(rid)
  assert idx["can_compute"] == "no calibration file" and idx["profile"]["missing"]
  with pytest.raises(ReviewError, match="lens height"):
    a.set_profile(rid, {**setup_values(world.root), "lens_height": 9})
  with pytest.raises(ReviewError, match="same"):
    a.set_profile(rid, {**setup_values(world.root), "lens_rear": str(world.root / "lens_front.json")})
  with pytest.raises(ReviewError, match="not fit a left-hand pod"):
    a.set_profile(rid, {**setup_values(world.root), "angles_front": [135, 30, 0], "angles_rear": [45, 30, 0]})
  assert not a.profile(rid)["present"]                        # nothing was saved by a refused one
  after = a.set_profile(rid, setup_values(world.root))
  assert after["present"] and after["missing"] == []
  assert a.index(rid)["can_compute"] == ""
  cache = a.cache_dir(a._entry(rid))
  assert {"profile.json", "cal_profile.json", "lens_front.json", "lens_rear.json"} <= set(os.listdir(cache))
  # saving what the form shows changes nothing
  with open(os.path.join(cache, "cal_profile.json")) as f:
    first = json.load(f)
  a.set_profile(rid, {})
  with open(os.path.join(cache, "cal_profile.json")) as f:
    assert json.load(f) == first
  # the other camera as front: the recorded names swap, nothing else
  a.set_profile(rid, {"front_camera": 1})
  with open(os.path.join(cache, "profile.json")) as f:
    assert json.load(f)["cameras"]["lr"]["looks"] == "front"
  a.set_profile(rid, {"front_camera": 0})


def test_the_next_recording_is_prefilled_from_the_last_one(world, tmp_path):
  d = tmp_path / "new"
  assert profile_setup.status(d, world.actions.home)["from"] == "the last recording you set up"
  assert profile_setup.status(d, str(tmp_path / "empty"))["from"].startswith("defaults")
  import replay
  out = profile_setup.save({}, d, world.actions.home, replay.pod_serials(str(world.drive)))
  assert out["present"]


def test_tracker_runs_with_the_saved_calibration(world):
  a, rid = world.actions, world.rid
  a.set_profile(rid, setup_values(world.root))
  run = a.replay(rid)["run"]
  stats = a.runs(rid)[0]["stats"]
  # the calibration carries the recording's pod serial: with any other the tracker refuses every picture of that pod
  assert stats["steps"] > 50 and stats["frames_used"] > 0         # (the fake drive also has a right pod, which stays refused)
  assert [r["key"] for r in a.runs(rid)] == [run]
  other = a.replay(rid, comma_lanes=False)["run"]
  assert other != run and {r["key"] for r in a.runs(rid)} == {run, other}


def test_raw_steps_switches_the_time_shift_off():
  step = dict(t=10.0, v=20.0, turn=0.0, tr=[(1, 5.0, 3.0, 0.0, 4.6, 1.9, 0.0, 0.9, 0, "x", ("l0",))], zone={})
  shifted = layers.step_at(None, [step], 10.05)
  raw = layers.step_at(None, [step], 10.05, raw=True)
  assert shifted["tr"][0][1] == pytest.approx(4.0) and shifted["shift"][0] == pytest.approx(0.05)     # parked car, us at 20 m/s
  assert raw["tr"][0][1] == 5.0 and raw["shift"][0] == 0.0


def test_a_calibration_of_another_pod_is_refused(world, tmp_path):
  a, rid = world.actions, world.rid
  values = setup_values(tmp_path)
  with open(tmp_path / "lens_front.json") as f:
    lens = json.load(f)
  with open(tmp_path / "lens_front.json", "w") as f:
    json.dump({**lens, "serial": "ffffffffffffffff"}, f)
  with pytest.raises(ReviewError, match="another pod"):
    a.set_profile(rid, values)


@pytest.mark.parametrize("size,w,h", [("1080p", 1920, 1080), ("720p", 1280, 720)])
def test_export_carries_no_position_or_identity(world, size, w, h):
  import av
  a, rid = world.actions, world.rid
  a.set_profile(rid, setup_values(world.root))
  r = a.export(rid, 1, 4, layer_set=[x["name"] for x in a.layer_list()], size=size)
  assert re.fullmatch(r"review_\d\d-[A-Za-z]+-\d{4}_[A-Za-z0-9-]+_1-4s(_720p)?(_\d+)?\.mp4", os.path.basename(r["path"])), r["path"]
  with av.open(r["path"]) as c:
    v = c.streams.video[0]
    assert (v.width, v.height) == (w, h) and not c.streams.audio
    frames = [f.pts for f in c.decode(video=0)]
    assert len(frames) == 60 and frames == sorted(frames)
    assert abs(float(c.duration) / av.time_base - 3.0) < 0.1
    assert not set(c.metadata) - {"major_brand", "minor_version", "compatible_brands", "encoder"}
    assert not set(v.metadata) - {"language", "handler_name", "vendor_id", "encoder"}
  with open(r["path"], "rb") as f:
    data = f.read()
  with open(os.path.join(a.cache_dir(a._entry(rid)), "cal_profile.json")) as f:
    serial = json.load(f)["serial"]
  for marker in (VIN, DONGLE, serial, world.route, "48.8765", "123.3932", *[str(x) for x in (world.drive, world.root)]):
    assert marker.encode() not in data, marker
  # nothing drawn says it either, and no drawing list holds it
  said = json.dumps([a.moments(rid, i, 1)["moments"] for i in range(0, 300, 29)])
  for marker in (VIN, DONGLE, serial, world.route, "48.8765", "123.3932"):
    assert marker not in said
  with pytest.raises(ReviewError, match="size"):
    a.export(rid, 1, 2, size="4k")


def test_damaged_and_partial_recording_opens(world, tmp_path):
  import shutil
  d = tmp_path / "damaged"
  shutil.copytree(world.drive, d)
  seg = lambda side, n: d / side / f"{world.route}--{n}"
  video = seg("pod", 1) / "pod_lf.hevc"
  os.truncate(video, os.path.getsize(video) * 2 // 5)               # video shorter than the log says
  podlog = next(seg("pod", 2).glob("podlog*"))
  os.truncate(podlog, os.path.getsize(podlog) // 2)                 # log cut off
  os.remove(seg("pod", 2) / "pod_lr.hevc")                          # a camera file missing
  os.remove(seg("stock", 0) / "rlog.zst")                           # no stock log for a minute
  a = actions.Actions(home=str(tmp_path / "home"), export_dir=str(tmp_path / "out"), default_folder=str(d))
  rid = a.recordings()["recordings"][0]["id"]
  a.open(rid)
  a.set_profile(rid, setup_values(tmp_path))
  idx = a.index(rid)
  assert idx["moments"] and idx["can_compute"] == ""
  run = a.replay(rid)["run"]
  pics = idx["cameras"]["front"]["pictures"]
  cut = [i for i, p in enumerate(pics) if p[1] == 1]
  good = a.frame_jpg(rid, "front", cut[0])
  assert good[:2] == b"\xff\xd8"
  with pytest.raises(ReviewError, match="damaged or missing"):
    a.frame_jpg(rid, "front", cut[-1])
  out = a.frame_png(rid, pics[cut[-1]][0], None, run, str(tmp_path / "cut.png"))
  assert os.path.getsize(out["path"]) > 10000
  times = [m[0] for m in idx["moments"]]
  r = a.export(rid, times[-1] - 8, times[-1], run=run, fps=10)         # through the damaged minutes
  assert os.path.getsize(r["path"]) > 10000
  a.strip(rid, "speed")


def test_a_picture_of_a_run_of_another_setup_says_so(world, tmp_path, monkeypatch):
  import paint
  a, rid = world.actions, world.rid
  a.set_profile(rid, setup_values(world.root))
  run = a.replay(rid)["run"]
  seen = []
  compose = paint.compose
  monkeypatch.setattr(paint, "compose", lambda *args: seen.append(args[4]) or compose(*args))
  a.frame_png(rid, 4, None, run, str(tmp_path / "a.png"))
  a.set_profile(rid, {"lens_side": 1.2})
  a.frame_png(rid, 4, None, run, str(tmp_path / "b.png"))
  a.export(rid, 1, 1.2, run=run, fps=10, out=str(tmp_path / "c.mp4"))
  a.set_profile(rid, setup_values(world.root))
  assert seen[0] == "" and set(seen[1:]) == {"other set-up"} and len(seen) > 2


def rewrite_log(path, change):
  """change(list of events) -> bytes to put after the log's own."""
  with open(path, "rb") as f:
    data = zstandard.ZstdDecompressor().stream_reader(f.read(), read_across_frames=True).read()
  data += change(list(log.Event.read_multiple_bytes(data)))
  with open(path, "wb") as f:
    f.write(zstandard.ZstdCompressor().compress(data))


def test_pod_data_that_starts_late_has_one_time_base(world, tmp_path):
  """minute 0 has stock logs only, and minute 1's pod log names one picture of minute 0's (deleted) video."""
  d = tmp_path / "late"
  shutil.copytree(world.drive, d)
  shutil.rmtree(d / "pod" / f"{world.route}--0")
  seg1 = d / "pod" / f"{world.route}--1"
  marked = {}

  def stray(events):
    m = next(e for e in events if e.which() == "podEncodeIdx" and e.podEncodeIdx.written and e.podEncodeIdx.cam == 0).as_builder()
    m.podEncodeIdx.segmentNum, m.podEncodeIdx.frameId = 0, 4000000
    m.podEncodeIdx.midExposureNs -= 20_000_000
    return m.to_bytes()

  def bookmark(events):
    marked["ns"] = next(e.logMonoTime for e in events if e.which() == "carState") + 2_000_000_000
    m = log.Event.new_message(logMonoTime=marked["ns"])
    m.init("userBookmark")
    alert = log.Event.new_message(logMonoTime=marked["ns"])
    one = alert.init("onroadEvents", 1)[0]
    one.name, one.userDisable = "pedalPressed", True
    return m.to_bytes() + alert.to_bytes()

  def early(events):
    m = log.Event.new_message(logMonoTime=events[0].logMonoTime)
    m.init("userBookmark")
    return m.to_bytes()

  rewrite_log(next(seg1.glob("podlog*")), stray)
  rewrite_log(d / "stock" / f"{world.route}--1" / "rlog.zst", bookmark)
  rewrite_log(d / "stock" / f"{world.route}--0" / "rlog.zst", early)
  a = actions.Actions(home=str(tmp_path / "home"), export_dir=str(tmp_path / "out"), default_folder=str(d))
  rid = a.recordings()["recordings"][0]["id"]
  a.open(rid)
  a.set_profile(rid, setup_values(tmp_path))
  run = a.replay(rid)["run"]
  e, rec, _ = a._need(rid)
  t0 = rec.core["t0_ns"] * 1e-9
  first_stock = next(m.logMonoTime for m in replay.read(str(d / "stock" / f"{world.route}--0" / "rlog.zst")))
  assert t0 - first_stock * 1e-9 > 4                                 # time zero really is not where the stock logs start

  # the event list: a mark in the stock log lands on the video moment of its own time
  events = a.index(rid)["events"]
  at = marked["ns"] * 1e-9 - t0
  assert [x["t"] for x in events if x["kind"] == "bookmark"] == [0.0, pytest.approx(at, abs=0.002)]
  assert "before the video starts" in next(x for x in events if x["kind"] == "bookmark")["text"]
  assert all(x["t"] is None or x["t"] >= 0 for x in events)
  # the page writes "<kind>: <text>", so the text does not repeat the kind
  assert [x["text"] for x in events if x["kind"] == "comma"] == ["pedalPressed (userDisable)"]
  # the graphs count from the same zero: their samples sit where the video's own speed table has them
  speed = a.strip(rid, "speed")["series"][0]
  drawn = [t for t, v in zip(speed["t"], speed["v"]) if v is not None]
  assert drawn == pytest.approx(rec.car[:, 0] - t0, abs=0.002) and drawn[0] < -4     # minute 0's samples lie before the video
  zone = a.strip(rid, "zone", run=run)["series"][0]
  assert zone["t"][0] > -0.2 and zone["t"][-1] < rec.core["duration_s"] + 0.2

  # the stray picture is left out: the first picture of each camera decodes
  for view in ("front", "rear"):
    pics = rec.core["cameras"][view]["pictures"]
    assert all(p[1] >= 1 for p in pics) and a.frame_jpg(rid, view, 0)[:2] == b"\xff\xd8"


def test_export_name_says_recording_and_run_and_nothing_else(world):
  part = actions.file_name_part
  assert part("5 Jan 0900") == "5-Jan-0900"
  assert part("trial b3, angles from trial b, comma lanes on") == "trial-b3-angles-from-trial-b-comma-lanes-on"
  assert part(f"{world.route} {DONGLE} {VIN} {LAT} {LON} 0123456789abcdef x/y\\z:*?") == "x-y-z"
  a, rid = world.actions, world.rid
  a.set_profile(rid, setup_values(world.root))
  run = a.replay(rid)["run"]
  name = a.export(rid, 2, 2.5, run=run, fps=10)["name"]
  assert re.fullmatch(r"review_\d\d-[A-Za-z]+-\d{4}_cal-profile-comma-lanes-on_2-2s\.mp4", name), name
