"""Tests of replay.py on a synthetic drive (also the generator of that drive for test_runs.py and test_strips.py).

  pytest tools/review/test_replay.py        SIDEPOD_REVIEW_DRIVE=<folder> adds the determinism run on a real recording.
"""
import hashlib
import json
import math
import os
import pickle
import subprocess
import sys

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import numpy as np
import pytest
import zstandard

import replay
import runs
from openpilot.cereal import messaging
from openpilot.starpilot.sidepod import calibration
from openpilot.starpilot.sidepod.tests import test_podtrackd_util as U

MS = 1_000_000
T0 = U.T0
ROUTE = "00000001--abcdef0123"
W, L = 1.93, 4.62          # the tracker's car size prior
TEMPLATE = [(1, 1), (1, -1), (-1, -1), (-1, 1), (0, 0)]          # FL FR RR RL C, (front, left) half units
CAL_DOC = U.example_document("LSER", "left")
CAL = calibration.parse(CAL_DOC)
# recorded camera 0 (pod_lf) looks REARWARD and recorded camera 1 looks FORWARD (the names as recorded may be exchanged)
SWAPPED = dict(replay.default_profile(), note="", cameras={"lf": {"looks": "rear", "cal": 1, "circle": None},
                                                            "lr": {"looks": "front", "cal": 0, "circle": None}})
PLAIN = replay.default_profile()


def wire(profile, out_cam):
  mapping = replay.camera_map(profile)[0]
  return next(w for w, o in mapping.items() if o == out_cam)


def pixels(model, x, y):
  """keypoints of a car on the ground, standing at (x, y) heading forward, in the sensor pixels of this camera; visibility."""
  R, pos = model.rotation(), np.array(model.position)
  kx, ky, vis = [], [], []
  for f, s in TEMPLATE:
    ray = R.T @ (np.array([x + f * L / 2, y + s * W / 2, 0.0]) - pos)
    u, v = model.ray_to_pixel(ray / np.linalg.norm(ray))
    seen = math.atan2(math.hypot(ray[0], ray[1]), ray[2]) < math.radians(model.lens.max_field_deg) and 0 <= u < 1920 and 0 <= v < 1080
    kx.append(float(u) if seen else 960.0)
    ky.append(float(v) if seen else 540.0)
    vis.append(1.0 if seen else 0.0)
  return kx, ky, vis


def events(out_cam, car_x, car_y, speed, seconds=3.0, profile=SWAPPED, start=0.0):
  """a standing car seen by one camera while we drive straight at `speed`; messages carry the RECORDED camera id."""
  t0 = T0 + int(start * 1e9)
  ev = []
  for i in range(int(seconds * 100)):
    t = t0 + i * 10 * MS
    cs = messaging.new_message("carState")
    cs.logMonoTime = t
    cs.carState.vEgo, cs.carState.standstill = speed, speed == 0.0
    ev.append((t, "carState", cs))
    if i % 50 == 0:
      link = U.link_msg([dict(serial=CAL.serial)])
      link.logMonoTime = t
      ev.append((t, "podLinkState", link))
    if i % 5 == 0:
      mid = t - 40 * MS
      x = car_x - speed * (mid - t0) * 1e-9
      kx, ky, vis = pixels(CAL.cameras[out_cam], x, car_y)
      m = U.det_msg("left", wire(profile, out_cam), i, mid, [("car", 0.9, kx, ky, vis)])
      m.logMonoTime = t
      ev.append((t, "podDetections", m))
  return sorted(ev, key=lambda e: e[0])


def zst(msgs):
  return zstandard.ZstdCompressor().compress(b"".join(m.to_bytes() for m in msgs))


def stock_messages(t, i, speed, lead_x):
  """the comma's side of one 10 ms step: lead, radarState, IMU, one alert and one bookmark."""
  out = []
  if i % 5 == 0:
    m = messaging.new_message("modelV2")
    lead = m.modelV2.init("leadsV3", 1)[0]
    lead.prob, lead.x, lead.y, lead.v = 0.9, [lead_x], [-4.0], [speed]
    r = messaging.new_message("radarState")
    one = r.radarState.leadOne
    one.present, one.modelProb, one.dRel, one.yRel, one.vLead = True, 0.9, lead_x - 1.52, 4.0, speed
    out += [m, r]
  g = messaging.new_message("gyroscope")
  g.gyroscope.init("gyroUncalibrated").v = [0.1, 0.0, 0.0]
  a = messaging.new_message("accelerometer")
  a.accelerometer.init("acceleration").v = [9.81, 0.0, 0.0]
  out += [g, a]
  if i == 100:
    o = messaging.new_message("onroadEvents", 1)
    o.onroadEvents[0].name, o.onroadEvents[0].warning = "doorOpen", True
    b = messaging.new_message("userBookmark")
    out += [o, b]
  for m in out:
    m.logMonoTime = t
  return out


def write_drive(folder, numbers=(0, 1, 3), seconds=3.0, speed=0.0, profile=SWAPPED, lead_x=6.0, cars=(8.0, 4.0)):
  """pod/ + stock/ with one short minute per number (60 s apart), the standing car in the front camera."""
  for n in numbers:
    pod, stock = [], []
    for t, w, m in events(0, *cars, speed, seconds, profile, start=60.0 * n):
      (stock if w == "carState" else pod).append(m)
    for i in range(int(seconds * 100)):
      t = T0 + int(60e9 * n) + i * 10 * MS
      stock += stock_messages(t, i, speed, lead_x)
      if i % 5 == 0:
        f = messaging.new_message("podFrame")
        b = f.podFrame
        b.side, b.cam, b.midExposureValid, b.midExposureNs, b.exposureUs, b.gain = "left", 1, True, t - 40 * MS, 5000, 2.0
        imu = U.imu_msg("left", [t - 2 * MS, t - MS], [(0.0, 0.0, 9.81)] * 2)
        imu.podImu.gyro = [0.0, 0.0, 0.2] * 2
        f.logMonoTime = imu.logMonoTime = t
        pod += [f, imu]
    pod.sort(key=lambda m: m.logMonoTime)
    stock.sort(key=lambda m: m.logMonoTime)
    for sub, name, msgs in (("pod", "podlog.0.zst", pod), ("stock", "rlog.zst", stock)):
      d = os.path.join(folder, sub, f"{ROUTE}--{n}")
      os.makedirs(d, exist_ok=True)
      with open(os.path.join(d, name), "wb") as f:
        f.write(zst(msgs))
  return str(folder)


def test_standing_car():
  worst = 0.0
  for out_cam, x, y, speed in [(0, 8.0, 4.0, 0.0), (1, -4.0, 4.0, 0.0), (0, 6.0, 4.0, 0.0), (0, 14.0, 4.0, 2.0), (1, -2.0, 4.0, 2.0)]:
    steps, stats = replay.run(events(out_cam, x, y, speed, 1.5 if speed else 3.0), CAL, SWAPPED)
    assert stats["core_resets"] == 0 and stats["malformed"] == 0, stats
    last = steps[-1]
    assert len(last["tr"]) == 1, (out_cam, x, y, speed, last["tr"], stats)
    q = dict(zip(stats["track_fields"], last["tr"][0], strict=True))
    assert q["seen_by"] == (f"l{out_cam}",)                       # seen by the camera of the OUTPUT id
    true_x = x - speed * (last["t"] - T0 * 1e-9)
    err = math.hypot(q["x"] - true_x, q["y"] - y)
    assert (q["x"] > 0) == (true_x > 0), "front / rear mirrored"
    assert last["turn"] is not None and last["v"] == pytest.approx(speed)
    assert sum(len(s["tid_new"]) for s in steps) == stats["distinct_tracks"] == 1
    worst = max(worst, err)
  assert worst < 0.2, worst


def test_recorded_gyroscope_gives_the_turn_rate():
  """the daemon reads the recorded gyroscope message itself: a standstill (bias), then a left turn."""
  bias, rate = 0.01, 0.2
  ev = []
  for i in range(900):
    t = T0 + i * 10 * MS
    turning = i >= 600
    cs = messaging.new_message("carState")
    cs.carState.vEgo, cs.carState.standstill = 5.0 if turning else 0.0, not turning
    g = messaging.new_message("gyroscope")
    g.gyroscope.init("gyroUncalibrated").v = [bias + (rate if turning else 0.0), 0.0, 0.0]      # sensor x is the car's up axis
    g.gyroscope.timestamp = t
    cs.logMonoTime = g.logMonoTime = t
    ev += [(t, "gyroscope", g), (t, "carState", cs)]
    if i % 50 == 0:
      link = U.link_msg([dict(serial=CAL.serial)])
      link.logMonoTime = t
      ev.append((t, "podLinkState", link))
    if i % 5 == 0:
      mid = t - 40 * MS
      kx, ky, vis = pixels(CAL.cameras[0], 8.0, 4.0)
      m = U.det_msg("left", wire(SWAPPED, 0), i, mid, [("car", 0.9, kx, ky, vis)])
      m.logMonoTime = t
      ev.append((t, "podDetections", m))
  steps, stats = replay.run(ev, CAL, SWAPPED)
  assert stats["malformed"] == 0 and stats["ego_refused"] == 0 and not [k for k in stats["counts"] if k.startswith("adapt error")], stats
  assert steps and not [s for s in steps if s["why"] == "fault" or "fault" in [z[0] for z in s["zone"].values()]], stats["why"]
  late = [s["turn"] for s in steps if s["t"] > (T0 + 650 * 10 * MS) * 1e-9]
  assert late and late == pytest.approx([rate] * len(late), abs=1e-4)


def test_mirror_guard():
  """exchanged camera names with the exchanged profile give the identical output."""
  a, _ = replay.run(events(0, 8.0, 4.0, 2.0, 2.0, SWAPPED), CAL, SWAPPED)
  b, _ = replay.run(events(0, 8.0, 4.0, 2.0, 2.0, PLAIN), CAL, PLAIN)
  assert [(s["t"], s["tr"], s["zone"]) for s in a] == [(s["t"], s["tr"], s["zone"]) for s in b]


def test_profile_and_boxes():
  assert replay.own_car_box(PLAIN["car"]) == (-1.0, 3.6, 0.9)
  with pytest.raises(ValueError):
    replay.camera_map(dict(PLAIN, side="right"))

  class D:
    def __init__(self, x, y):
      self.kpX, self.kpY = [0, 0, 0, 0, x], [0, 0, 0, 0, y]
  circle = (950.0, 560.0, 780.0)          # an invented image circle
  assert replay.in_dark_edge(D(100, 1000), circle) and not replay.in_dark_edge(D(960, 540), circle)


def test_missing_minute_and_cut_log(tmp_path):
  folder = write_drive(tmp_path, speed=2.0)
  cut = tmp_path / "pod" / f"{ROUTE}--1" / "podlog.0.zst"
  cut.write_bytes(cut.read_bytes()[:-200])
  rec = replay.find_recording(folder)
  assert rec.route == ROUTE and rec.missing["segments"] == [2]
  seen = []
  steps, stats = replay.run_replay(rec, dict(profile=SWAPPED, calibration=CAL_DOC), progress=lambda f, text: seen.append(f))
  assert stats["segments"] == [0, 1, 3] and stats["segments_skipped"] == [2] and steps and seen[-1] == 1.0
  os.remove(tmp_path / "stock" / f"{ROUTE}--3" / "rlog.zst")
  _, stats = replay.run_replay(folder, dict(profile=SWAPPED, calibration=CAL_DOC))
  assert stats["segments"] == [0, 1] and stats["segments_skipped"] == [3, 2]


def test_refusals_and_cancel(tmp_path):
  folder = write_drive(tmp_path, numbers=(0,))
  with pytest.raises(ValueError):
    replay.run_replay(folder, dict(profile=SWAPPED))
  with pytest.raises(replay.Cancelled):
    replay.run_replay(folder, dict(profile=SWAPPED, calibration=CAL_DOC), cancel=lambda: True)
  with pytest.raises(ValueError):
    replay.find_recording(tmp_path / "nothing")


SCRIPT = """
import hashlib, pickle, sys
sys.path.insert(0, sys.argv[1])
import replay, runs
rec = replay.find_recording(sys.argv[2])
s = runs.make_settings(rec, calibration=sys.argv[3])
s["segments"] = [int(sys.argv[4])]
steps = replay.run_replay(rec, s)[0]
# value by value: which equal strings or numbers one object share is not part of the output
print(hashlib.sha256(b"".join(k.encode() + pickle.dumps(v, protocol=4) for step in steps for k, v in step.items())).hexdigest())
"""


def test_deterministic(tmp_path):
  """the same minute gives the same values under two hash seeds (a real recording when SIDEPOD_REVIEW_DRIVE is set)."""
  drive, cal, segment = os.environ.get("SIDEPOD_REVIEW_DRIVE"), os.environ.get("SIDEPOD_REVIEW_CAL"), "7"
  if not (drive and cal):
    drive, segment, cal = write_drive(tmp_path / "d", numbers=(0,), speed=2.0, profile=PLAIN), "0", str(tmp_path / "cal.json")
    with open(cal, "w") as f:
      json.dump(CAL_DOC, f)
  digests = []
  for seed in ("1", "2"):
    out = subprocess.run([sys.executable, "-B", "-c", SCRIPT, HERE, drive, cal, segment], check=True, capture_output=True, text=True,
                         env=dict(os.environ, PYTHONHASHSEED=seed))
    digests.append(out.stdout.split()[-1])
  assert digests[0] == digests[1]


def test_removed_tracks_are_kept_apart(monkeypatch):
  """what the own-car filter and the covariance check take out stays in the step, outside "tr"."""
  wide = dict(SWAPPED, car=dict(SWAPPED["car"], wheelbase=10.0, length=14.0, width=12.0))       # the standing car is "inside" us
  steps, stats = replay.run(events(0, 8.0, 4.0, 0.0), CAL, wide)
  last = steps[-1]
  assert last["tr"] == [] and len(last["tr_removed"]) == 1 and last["tr_dropped"] == [], stats
  q = dict(zip(stats["track_fields"], last["tr_removed"][0], strict=True))
  assert math.hypot(q["x"] - 8.0, q["y"] - 4.0) < 0.2
  monkeypatch.setattr(replay.podtrackd, "valid_covariance", lambda c: False)
  steps, stats = replay.run(events(0, 8.0, 4.0, 0.0), CAL, SWAPPED)
  assert any(len(s["tr_dropped"]) == 1 and not s["tr"] for s in steps), stats["counts"]


def test_the_lens_edge_rule_is_off_unless_asked_for():
  """the live tracker has no such rule: a box at the rim of the lens must reach the tracker in a default replay."""
  rim = {n: dict(c, circle=[960.0, 540.0, 10.0]) for n, c in SWAPPED["cameras"].items()}       # everything is "at the rim"
  profile = dict(SWAPPED, cameras=rim)
  ev = events(0, 8.0, 4.0, 0.0, profile=profile)
  steps, stats = replay.run(ev, CAL, profile)
  assert not stats["edge_mask"] and not [k for k in stats["counts"] if k.startswith("edge-masked")]
  assert any(s["tr"] for s in steps)
  steps, stats = replay.run(ev, CAL, profile, edge_mask=True)
  assert [k for k in stats["counts"] if k.startswith("edge-masked")] and not any(s["tr"] for s in steps)
  assert runs.label(dict(settings=dict(comma_lanes=True, edge_mask=True, own_car=True, own_mask=True))).endswith("lens-edge boxes dropped")
