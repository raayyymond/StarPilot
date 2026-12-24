"""record.py, layers.py and paint.py on synthetic recordings (tests/make_fake_route.py).

  pytest -p no:cacheprovider tools/sidepod_review/test_layers.py
"""
import glob
import json
import os
import shutil
import sys
from types import SimpleNamespace as NS

import numpy as np
import pytest

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import layers
import paint
import record
from openpilot.cereal import messaging
from openpilot.starpilot.sidepod.tests import make_fake_route as fake

ALL = {x["name"] for x in layers.LAYERS}


def calibration_doc():
  cams = []
  for cam, yaw, roll in ((0, 60.0, -4.0), (1, 118.0, 6.0)):
    cams.append({"cam": cam, "width": 1920, "height": 1080,
                 "lens": {"fx": 720.0, "fy": 720.0, "cx": 940.0, "cy": 525.0, "k": [-0.03, 0.01, -0.002, 0.0002], "maxFieldDeg": 65.0},
                 "virtual": {"hfovDeg": 130.0},
                 "extrinsics": {"position": [1.90, 1.00, 1.05], "yawDeg": yaw, "pitchDownDeg": 27.0, "rollDeg": roll},
                 "imuToCamera": [1, 0, 0, 0, 1, 0, 0, 0, 1]})
  return {"version": 1, "serial": "0000000000000000", "provenance": "nominal", "cameras": cams}


def write_profile(cache, front="lf", calibrated=True):
  rear = "lr" if front == "lf" else "lf"
  os.makedirs(cache, exist_ok=True)
  with open(os.path.join(cache, "cal_fixed.json"), "w") as f:
    json.dump(calibration_doc(), f)
  with open(os.path.join(cache, "profile.json"), "w") as f:
    json.dump({"side": "left", "note": "synthetic", "calibration": "cal_fixed.json" if calibrated else None,
               "cameras": {front: {"looks": "front", "cal": 0, "circle": None}, rear: {"looks": "rear", "cal": 1, "circle": None}}}, f)


def make_drive(root, **kw):
  kw.setdefault("n_segments", 2)
  kw.setdefault("segment_s", 6.0)
  kw.setdefault("defects", False)
  return fake.make_fake_route(str(root / "stock"), pod_root=str(root / "pod"), **kw)


def open_drive(drive, cache):
  route = sorted(os.listdir(drive / "pod"))[0].rsplit("--", 1)[0]
  return record.open_recording(str(drive), route, str(cache))


@pytest.fixture(scope="module")
def world(tmp_path_factory):
  root = tmp_path_factory.mktemp("g1")
  make_drive(root / "drive")
  write_profile(str(root / "cache"))
  return NS(root=root, drive=root / "drive", rec=open_drive(root / "drive", root / "cache"))


def test_pictures_and_outputs_carry_the_asked_frame(world):
  rec, rng = world.rec, np.random.default_rng(1)
  picks = list(rng.choice(len(rec.core["moments"]), 50, replace=False))
  seen = 0
  for i in picks + [0, len(rec.core["moments"]) - 1]:
    m = layers.moments(rec, int(i), 1)[0]
    for view in ("front", "rear"):
      info = m["info"][view]
      if info:
        got = fake.read_barcode(rec.frame_rgb(view, info["i"]))
        assert got[-1] == info["frame_id"], (view, i, got)
        seen += 1
  assert seen > 60


def test_stepping_backwards_and_scaled(world):
  rec = world.rec
  for i in (40, 39, 38, 80, 20, 21):
    assert fake.read_barcode(rec.frame_rgb("front", i))[-1] == rec.core["cameras"]["front"]["pictures"][i][4]
  assert rec.frame_rgb("front", 30, (960, 540)).shape == (540, 960, 3)


def test_commands_have_the_contract_shape(world):
  sizes = {"line": 6, "polygon": 6, "circle": 6, "text": 7, "gap": 1}
  steps = [dict(t=world.rec.t0 + 3.0, v=20.0, turn=0.0, zone={"left": ("occupied", 0.9)}, lanes=[([1.75] * 61, [True] * 61)], edges=[],
                tr=[(7, -6.0, 3.5, 0.0, 4.5, 1.8, 19.0, 0.9, 0, "confirmed", ("l1",), 0.3, 0.2)])]
  i = next(i for i, x in enumerate(world.rec.core["moments"]) if abs(x[0] - 3.0) < 0.03)
  m = layers.moments(world.rec, i, 1, steps)[0]
  n = 0
  for panes in m["layers"].values():
    for cmds in panes.values():
      for c in cmds:
        assert len(c) == sizes[c[0]], c
        n += 1
  assert n > 40 and m["info"]["zone"] == "occupied" and "track:7" in m["refs"]
  assert m["layers"]["img_tracks"]["rear"] and m["layers"]["tracker_lanes"]["top"]
  assert m["messages"]["top"] is None
  assert layers.moments(world.rec, i, 1)[0]["messages"]["top"] == "no tracker output"
  json.dumps(m)


def test_parked_car_stays_put_between_tracker_steps():
  # our car at 18 m/s, a car parked at world x = 30: the tracker saw it at t = 10
  steps = [dict(t=10.0, v=18.0, turn=0.0, tr=[(1, 30.0, 3.0, 0.0, 4.5, 1.8, 0.0, 1.0, 0, "confirmed", ())])]
  for dt in (-0.05, 0.0, 0.03, 0.07):
    x = layers.step_at(NS(), steps, 10.0 + dt)["tr"][0][1]
    assert abs(x + 18.0 * dt - 30.0) < 0.1
  assert layers.step_at(NS(), steps, 10.2) is None


def _lead_recording(radar):
  d_rel = 20.0
  model = (0.9, d_rel + layers.RADAR_TO_CAMERA, -0.5, 10.0)          # model x, y (right positive)
  msgs = {"mdl": (100.0, None, None, None, None, None, model), "radar": (100.0, [(1, d_rel, 0.5, 10.0, 0.9, radar)]), "points": None}
  return NS(t0=0.0, side="left", comma_x=1.4, comma_x_source="assumed", ego_front=3.60, ego_rear=-1.00, ego_half=0.90, own_car_box=(0, 0, 0),
            models={}, message=lambda kind, t, limit=0.1: msgs[kind], ego=lambda at: (15.0, 0.0))


def test_model_lead_and_its_radarstate_copy_are_one_position():
  d = layers.moment_data(_lead_recording(False), 100.0)
  (mx, my, *_), (sx, sy, *_) = d["model_leads"][0], d["state_leads"][0]
  assert abs(mx - sx) < 1e-6 and abs(my - sy) < 1e-6
  assert abs(mx - (1.4 + 20.0 + 1.52)) < 1e-6
  assert "copy of model lead" in d["state_leads"][0][3]


def test_radar_sourced_lead_is_from_the_front_bumper():
  d = layers.moment_data(_lead_recording(True), 100.0)
  assert abs(d["state_leads"][0][0] - (3.60 + 20.0)) < 1e-6


def test_exchanged_profile_exchanges_the_panes_and_nothing_else(world, tmp_path):
  write_profile(str(tmp_path), front="lr", calibrated=False)
  other = open_drive(world.drive, tmp_path)
  a, b = world.rec.core["cameras"], other.core["cameras"]
  assert a["front"]["pictures"] == b["rear"]["pictures"] and a["rear"]["pictures"] == b["front"]["pictures"]
  for i in (10, 60):
    assert world.rec.outputs("front", i) == other.outputs("rear", i)


def _moments_work(rec):
  n = len(rec.core["moments"])
  for start in range(0, n, max(n // 6, 1)):
    for m in layers.moments(rec, start, 3):
      for view in ("front", "rear"):
        if m["info"][view]:
          rec.frame_rgb(view, m["info"][view]["i"])
  paint.render(rec, n // 2, ALL)


@pytest.mark.parametrize("damage", ["missing minute", "missing camera", "cut log", "cut video", "flipped bytes", "no stock", "no calibration"])
def test_damaged_recordings_open(tmp_path, damage):
  drive = tmp_path / "drive"
  make_drive(drive, n_segments=3, segment_s=4.0)
  write_profile(str(tmp_path / "cache"), calibrated=damage != "no calibration")
  pods = sorted(glob.glob(str(drive / "pod" / "*--*")))
  if damage == "missing minute":
    shutil.rmtree(pods[1])
  elif damage == "missing camera":
    os.remove(os.path.join(pods[1], "pod_lr.hevc"))
  elif damage in ("cut log", "cut video"):
    path = os.path.join(pods[1], "podlog.zst" if damage == "cut log" else "pod_lf.hevc")
    os.truncate(path, os.path.getsize(path) // 2)
  elif damage == "flipped bytes":
    path = os.path.join(pods[1], "pod_lf.hevc")
    data = bytearray(open(path, "rb").read())
    data[len(data) // 3:len(data) // 3 + 4000] = b"\xff" * 4000
    open(path, "wb").write(data)
  elif damage == "no stock":
    shutil.rmtree(drive / "stock")
  rec = open_drive(drive, tmp_path / "cache")
  _moments_work(rec)
  if damage == "no stock":
    assert any("no stock logs" in n for n in rec.core["notes"])
  if damage == "no calibration":
    assert any("no calibration" in n for n in rec.core["notes"])
  if damage == "missing minute":
    assert rec.core["missing"]
  if damage in ("missing camera", "cut video"):
    view = "rear" if damage == "missing camera" else "front"
    bad = [i for i, p in enumerate(rec.core["cameras"][view]["pictures"]) if p[1] == 1]
    assert bad and rec.frame_rgb(view, bad[-1]) is None
  assert rec.frame_rgb("front", 0) is not None


def test_cache_is_rebuilt_when_half_written(tmp_path):
  make_drive(tmp_path / "drive")
  write_profile(str(tmp_path / "cache"))
  first = open_drive(tmp_path / "drive", tmp_path / "cache").core
  head = tmp_path / "cache" / "g1" / "head_0.pkl"
  head.write_bytes(head.read_bytes()[:50])
  assert open_drive(tmp_path / "drive", tmp_path / "cache").core == first


def test_no_identity_in_drawing_lists_or_video(tmp_path):
  import zstandard as zstd
  drive = tmp_path / "drive"
  make_drive(drive)
  markers = ["MARKERDONGLE1234", "MARKERVIN12345678", "MARKERSERIAL99"]
  msgs = []
  a = messaging.new_message("initData")
  a.initData.dongleId = markers[0]
  a.initData.deviceType = "tici"
  b = messaging.new_message("carParams")
  b.carParams.carVin = markers[1]
  c = messaging.new_message("gpsLocationExternal")
  c.gpsLocationExternal.latitude = 12.3456789
  c.gpsLocationExternal.longitude = 98.7654321
  for m in (a, b, c):
    msgs.append(m.to_bytes())
  for seg in glob.glob(str(drive / "stock" / "*--*")):
    path = os.path.join(seg, "rlog.zst")
    raw = zstd.ZstdDecompressor().stream_reader(open(path, "rb").read(), read_across_frames=True).read()
    open(path, "wb").write(zstd.ZstdCompressor().compress(raw + b"".join(msgs)))
  write_profile(str(tmp_path / "cache"))
  rec = open_drive(drive, tmp_path / "cache")
  text = json.dumps([rec.core, layers.moments(rec, 0, 100), layers.moments(rec, 100, 100)])
  out = tmp_path / "out.mp4"
  done = []
  paint.export(rec, 2.0, 3.0, ALL, None, str(out), 20, progress=lambda f, s: done.append(f))
  import av
  with av.open(str(out)) as v:
    meta = dict(v.metadata)
    frames = [f for f in v.decode(video=0)]
  assert len(frames) == 20 and (frames[0].width, frames[0].height) == (1920, 1080) and done[-1] == 1.0
  assert set(meta) <= {"major_brand", "minor_version", "compatible_brands", "encoder"}
  blob = out.read_bytes()
  route = os.listdir(drive / "pod")[0].rsplit("--", 1)[0]
  for s in markers + ["12.3456", "98.7654", route]:
    assert s not in text and s.encode() not in blob, s


def test_export_can_be_cancelled(world, tmp_path):
  with pytest.raises(record.Cancelled):
    paint.export(world.rec, 1.0, 3.0, ALL, None, str(tmp_path / "x.mp4"), 10, cancel=lambda: True)
  assert type(record.Cancelled()).__name__ == "Cancelled"


def test_the_top_view_can_look_further_out():
  near, far = layers.TopView(), layers.TopView(3)
  assert (round(near.x_hi), round(near.x_lo), round(near.y_hi), round(near.y_lo)) == (30, -20, 15, -8)
  assert (round(far.x_hi), round(far.x_lo), round(far.y_hi)) == (90, -60, 45)
  assert far.px(0.0, 0.0) == near.px(0.0, 0.0)                        # our car keeps its place
  x, y = far.px(60.0, 10.0)
  assert 0 < x < far.w and 0 < y < far.h and not near.inside(60.0, 10.0)
  c = layers.Canvas()
  layers.layer_grid(c, {}, far)
  texts = [k[3] for k in c.cmds if k[0] == "text"]
  assert "90 m" in texts and "-60 m" in texts and "10 m" in texts
  assert all(0 <= v <= 1080 for k in c.cmds if k[0] == "line" for v in k[1][1::2])
