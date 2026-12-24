"""Is the overlay in the right place at the right time?  Every expected number here is written out by hand or was computed outside the
tool (the fisheye formula on its own), on a small synthetic recording whose left, right, front, rear and every picture differ.

  pytest -p no:cacheprovider tools/sidepod_review/test_overlay.py
"""
import json
import math
import os
import subprocess
import sys

import numpy as np
import pytest
import zstandard
from PIL import Image, ImageDraw

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import layers
import paint
import record
import replay
import strips
from openpilot.cereal import messaging
from openpilot.starpilot.sidepod import calibration

# an invented lens (off-centre principal point) and an invented mounting of a left pod's two cameras
LENS = {"fx": 430.0, "fy": 431.5, "cx": 935.0, "cy": 565.0, "k": [0.04, 0.012, -0.006, 0.0011], "maxFieldDeg": 65.0}
POSE = {"front": (0, 60.0, -4.0), "rear": (1, 118.0, 6.0)}
# vehicle point (x forward, y left, z up) -> pixel of the 960 x 540 pane
PIXELS = {"front": {(10, 4, 0): (624.61, 235.23), (8, 1.5, 0): (681.56, 270.07), (5, 6, 1.4): (482.69, 167.44)},
          "rear": {(-8, 4, 0): (286.24, 243.97), (-10, 1.5, 0): (228.07, 265.93), (-1, 6, 1.4): (447.05, 167.95)}}


def camera(cam, yaw, roll, pitch=27.0, position=(1.90, 1.00, 1.05)):
  return {"cam": cam, "width": 1920, "height": 1080, "lens": LENS, "virtual": {"hfovDeg": 130.0},
          "extrinsics": {"position": list(position), "yawDeg": yaw, "pitchDownDeg": pitch, "rollDeg": roll},
          "imuToCamera": [1, 0, 0, 0, 1, 0, 0, 0, 1]}


CAL = {"version": 1, "serial": "0000000000000000", "provenance": "nominal",
       "cameras": [camera(*POSE["front"]), camera(*POSE["rear"])]}


def near(a, b, tol=0.15):
  return math.hypot(a[0] - b[0], a[1] - b[1]) <= tol


# ---- projection and top view ----------------------------------------------------------------------------------

@pytest.mark.parametrize("view", ["front", "rear"])
def test_projection_of_known_points(view):
  model = calibration.parse(CAL).cameras[POSE[view][0]]
  cam = layers.CamView(model, 960, 540)
  for point, pixel in PIXELS[view].items():
    got = cam.point(*point)
    assert near(got, pixel, 0.02), (view, point, got, pixel)


def test_projection_by_hand():
  """a level camera looking straight left, a point 45 degrees towards the front of its axis: theta = pi/4,
  theta_d = theta (1 + 0.04 t^2 + 0.012 t^4 - 0.006 t^6 + 0.0011 t^8) = 0.807382, u = 935 + 430 theta_d = 1282.17, v = cy = 565.
  The pane is half the sensor's size."""
  model = calibration.parse(dict(CAL, cameras=[camera(0, 90.0, 0.0, 0.0, (2.0, 1.0, 1.0)), camera(*POSE["rear"])])).cameras[0]
  got = layers.CamView(model, 960, 540).point(4.0, 3.0, 1.0)
  assert near(got, (641.09, 282.50), 0.02), got


def test_top_view_axes():
  """21.6 pixels a metre, our rear axle at (324, 648): left is left, ahead is up."""
  top = layers.TopView()
  assert near(top.px(0, 0), (324.0, 648.0))
  assert near(top.px(0, 5), (216.0, 648.0))          # 5 m to the left
  assert near(top.px(5, 0), (324.0, 540.0))          # 5 m ahead


# ---- a recording with known times and asymmetric content --------------------------------------------------------

T0 = 1_000 * 10**9                       # the first pod event, boot clock ns
S = 10**6                                # 1 ms
ROUTE = "00000003--0123456789"
FRONT_T = [1.0 + 0.05 * k for k in range(10)]                 # seconds since time zero
REAR_T = [t - 0.012 for t in FRONT_T]


def at(seconds):
  return T0 + round(seconds * 1000) * S


def front_centre(k):
  return (1300.0 + 20 * k, 700.0 + 6 * k)          # sensor pixels of 1920 x 1080


def rear_centre(k):
  return (400.0 - 20 * k, 820.0 + 4 * k)


LANE_XS, LANE_YS = (200.0, 400.0, 700.0), (900.0, 700.0, 640.0)      # one raw lane line, left of the picture's middle


def message(which, t_ns, *size):
  m = messaging.new_message(which, *size)
  m.logMonoTime = t_ns
  return m


def pod_log():
  out = [message("podEncodeIdx", T0)]                           # not written: only sets time zero
  for cam, times, first_id, centre in ((0, FRONT_T, 100, front_centre), (1, REAR_T, 500, rear_centre)):
    for k, t in enumerate(times):
      m = message("podEncodeIdx", at(t) + 40 * S)
      b = m.podEncodeIdx
      b.side, b.cam, b.frameId, b.written, b.midExposureValid, b.midExposureNs = "left", cam, first_id + k, True, True, at(t)
      d = message("podDetections", at(t) + 60 * S)
      b = d.podDetections
      b.side, b.cam, b.frameId = "left", cam, first_id + k
      one = b.init("detections", 1)[0]
      u, v = centre(k)
      one.score, one.cls = 0.9, "car"
      one.kpX, one.kpY = [u - 90, u + 50, u + 130, u - 40, u], [v + 40, v + 60, v - 30, v - 45, v]
      lanes = message("podLanes", at(t) + 60 * S)
      b = lanes.podLanes
      b.side, b.cam, b.frameId = "left", cam, first_id + k
      line = b.init("lines", 1)[0]
      line.kind, line.score, line.xs, line.ys = "lane", 0.9, list(LANE_XS), list(LANE_YS)
      out += [m, d, lanes]
  return out


def stock_log():
  out = []
  for i in range(300):
    m = message("carState", T0 + i * 10 * S)
    m.carState.vEgo = 10.0
    g = message("gyroscope", T0 + i * 10 * S)
    g.gyroscope.init("gyroUncalibrated").v = [0.2, 0.0, 0.0]      # sensor x is the car's up axis: turning left, 0.2 rad/s
    out += [m, g]
  for k in range(12):
    logged = at(1.055 + 0.05 * k)                  # the model describes the picture 55 ms before it is logged
    m = message("modelV2", logged)
    d = m.modelV2
    d.timestampEof = at(1.0 + 0.05 * k)
    lanes = d.init("laneLines", 4)
    for line, y in zip(lanes, (-6.0, -2.0, 2.0, 6.0)):     # model frame: y to the right
      line.x, line.y = [0.0, 10.0, 20.0, 30.0], [y] * 4
    d.laneLineProbs = [0.0, 0.9, 0.0, 0.0]
    edges = d.init("roadEdges", 2)
    for line, y in zip(edges, (-9.0, 7.0)):
      line.x, line.y = [0.0, 10.0, 20.0, 30.0], [y] * 4
    d.roadEdgeStds = [10.0, 1.0]
    lead = d.init("leadsV3", 1)[0]
    lead.prob, lead.x, lead.y, lead.v = 0.9, [20.0], [-3.0], [0.0]
    r = message("radarState", logged + 3 * S)
    r.radarState.mdMonoTime = logged
    one = r.radarState.leadOne
    one.present, one.modelProb, one.dRel, one.yRel, one.vLead = True, 0.9, 18.48, 3.0, 0.0
    out += [m, r]
  r = message("radarState", at(2.9))               # its model message is not in the log: dated by the usual 55 ms
  r.radarState.mdMonoTime = at(2.895)
  one = r.radarState.leadOne
  one.present, one.modelProb, one.dRel, one.yRel, one.vLead = True, 0.9, 30.0, 0.0, 0.0
  out.append(r)
  return sorted(out, key=lambda m: m.logMonoTime)


@pytest.fixture(scope="module")
def rec(tmp_path_factory):
  root = tmp_path_factory.mktemp("overlay")
  for sub, name, msgs in (("pod", "podlog.0.zst", pod_log()), ("stock", "rlog.zst", stock_log())):
    d = root / "drive" / sub / f"{ROUTE}--0"
    d.mkdir(parents=True)
    (d / name).write_bytes(zstandard.ZstdCompressor().compress(b"".join(m.to_bytes() for m in msgs)))
  cache = root / "cache"
  cache.mkdir()
  (cache / "cal.json").write_text(json.dumps(CAL))
  (cache / "profile.json").write_text(json.dumps({"side": "left", "note": "synthetic", "calibration": "cal.json",
      "cameras": {"lf": {"looks": "front", "cal": 0, "circle": None}, "lr": {"looks": "rear", "cal": 1, "circle": None}}}))
  return record.open_recording(str(root / "drive"), ROUTE, str(cache))


def moment_at(rec, t, steps=None):
  i = min(range(len(rec.core["moments"])), key=lambda i: abs(rec.core["moments"][i][0] - t))
  assert abs(rec.core["moments"][i][0] - t) < 1e-3
  return layers.moments(rec, i, 1, steps)[0]


def test_picture_times_are_mid_exposure_since_time_zero(rec):
  cams = rec.core["cameras"]
  assert [p[0] for p in cams["front"]["pictures"]] == pytest.approx(FRONT_T, abs=1e-4)
  assert [p[0] for p in cams["rear"]["pictures"]] == pytest.approx(REAR_T, abs=1e-4)


@pytest.mark.parametrize("k", [0, 3, 7, 9])
def test_detection_is_where_the_log_says_for_that_picture(rec, k):
  m = moment_at(rec, FRONT_T[k])
  for view, centre, first_id in (("front", front_centre, 100), ("rear", rear_centre, 500)):
    assert m["info"][view]["frame_id"] == first_id + k
    u, v = centre(k)
    dots = [c[1:3] for c in m["layers"]["det"][view] if c[0] == "circle"]
    assert len(dots) == 1 and near(dots[0], (u / 2, v / 2)), (view, k, dots)
    box = [c[1] for c in m["layers"]["det"][view] if c[0] == "line"][0]
    assert near(box[:2], ((u - 90) / 2, (v + 40) / 2)) and near(box[4:6], ((u + 130) / 2, (v - 30) / 2))


def test_comma_lanes_and_lead_are_dated_by_their_picture(rec):
  d = strips.data(rec.folder, cache=rec.cache)
  zero = T0 * 1e-9
  eof = [1.0 + 0.05 * k for k in range(12)]
  assert list(d["model"][:, 0] - zero) == pytest.approx(eof, abs=1e-6)
  assert list(d["leadOne"][:, 0] - zero) == pytest.approx(eof + [2.84], abs=1e-6)
  for kind in ("mdl", "radar"):
    assert rec.message(kind, zero + 1.0)[0] - zero == pytest.approx(1.0, abs=1e-6)
  assert rec.message("radar", zero + 2.84)[0] - zero == pytest.approx(2.84, abs=1e-6)
  # at that picture nothing is left to shift: model x 20 behind a camera 1.4 m ahead of the axle, 3 m to our left
  lead = moment_at(rec, 1.0)["refs"]["lead:model"]
  assert lead["distance_m"] == pytest.approx(21.4 - 3.60, abs=0.01) and lead["side_m"] == pytest.approx(3.0)


def test_top_view_of_left_and_right(rec):
  m = moment_at(rec, 1.0)
  lines = {c[2]: c[1] for c in m["layers"]["comma_lanes"]["top"]}
  assert set(lines[layers.C_COMMA][0::2]) == {280.8}            # the one trusted lane, 2 m to our left
  assert set(lines[layers.C_COMMA_EDGE][0::2]) == {475.2}       # the one trusted edge, 7 m to our right
  xs = [x for c in m["layers"]["comma_lead"]["top"] if c[0] == "line" for x in c[1][0::2]]
  assert xs and max(xs) < 324


def step(t):
  car = lambda tid, x, y: (tid, x, y, 0.0, 4.6, 1.9, 0.0, 0.9, 0, "confirmed", ("l0",), 0.3, 0.2)
  return dict(t=t, v=0.0, turn=0.0, zone={}, tr=[car(7, 10.0, 4.0)], tr_removed=[car(8, 2.0, 0.5)], tr_dropped=[car(9, -8.0, 3.0)],
              lanes=[([4.0] * 61, [True] * 61)], edges=[])


def test_tracker_output_lands_on_the_right_pixels(rec):
  m = moment_at(rec, 1.0, [step(T0 * 1e-9 + 1.0)])
  box = next(c[1] for c in m["layers"]["tracks"]["top"] if c[0] == "line" and c[-1] == "track:7")
  mid = lambda v: (min(v) + max(v)) / 2
  assert near((mid(box[0::2]), mid(box[1::2])), (237.6, 432.0))           # 10 m ahead, 4 m left
  # a tracker lane 4 m to the left runs through the pixel of (10, 4) in front and of (-8, 4) behind
  for view, point in (("front", (10, 4, 0)), ("rear", (-8, 4, 0))):
    points = [p for c in m["layers"]["img_tracker_lanes"][view] for p in zip(c[1][0::2], c[1][1::2])]
    assert any(near(p, PIXELS[view][point]) for p in points), view


def test_removed_tracks_are_drawn_in_their_own_layer(rec):
  m = moment_at(rec, 1.0, [step(T0 * 1e-9 + 1.0)])
  drawn = {c[-1] for c in m["layers"]["filtered"]["top"]}
  assert drawn == {"track:8", "track:9"}
  assert not any(c[-1] in drawn for c in m["layers"]["tracks"]["top"])
  assert any(c[-1] == "track:9" for c in m["layers"]["filtered"]["rear"])
  assert m["refs"]["track:8"]["removed"] == "filtered" and m["refs"]["track:9"]["removed"] == "bad covariance"


def test_raw_lane_line_is_drawn_where_the_log_says(rec):
  m = moment_at(rec, FRONT_T[3])
  for view in ("front", "rear"):
    line = next(c[1] for c in m["layers"]["lane_model"][view] if c[0] == "line")
    assert line == pytest.approx([100.0, 450.0, 200.0, 350.0, 350.0, 320.0]), view


def test_tracker_output_comes_from_the_step_at_that_time(rec):
  t = T0 * 1e-9
  steps = [dict(step(t + 1.0 + d), tr=[(7, x, 4.0, 0.0, 4.6, 1.9, 0.0, 0.9, 0, "confirmed", ("l0",), 0.3, 0.2)])
           for d, x in ((-0.05, 8.0), (0.0, 10.0), (0.05, 12.0))]
  box = next(c[1] for c in moment_at(rec, 1.0, steps)["layers"]["tracks"]["top"] if c[0] == "line" and c[-1] == "track:7")
  assert (min(box[1::2]) + max(box[1::2])) / 2 == pytest.approx(432.0, abs=0.2)


def test_removed_tracks_are_moved_to_the_picture_time(rec):
  """a step 50 ms before the picture, our car standing in it, both removed cars at 10 m/s ahead: each is 0.5 m further on."""
  car = lambda tid, x, y: (tid, x, y, 0.0, 4.6, 1.9, 10.0, 0.9, 0, "confirmed", ("l0",), 0.3, 0.2)
  s = dict(step(T0 * 1e-9 + 0.95), tr=[], tr_removed=[car(8, 2.0, 0.5)], tr_dropped=[car(9, -8.0, 3.0)])
  m = moment_at(rec, 1.0, [s])
  for tid, ahead in ((8, 2.5), (9, -7.5)):
    box = next(c[1] for c in m["layers"]["filtered"]["top"] if c[0] == "line" and c[-1] == f"track:{tid}")
    assert (min(box[1::2]) + max(box[1::2])) / 2 == pytest.approx((30 - ahead) * 21.6, abs=0.2), tid


def test_comma_data_is_moved_forward_in_time_and_with_our_turn(rec):
  """20 ms after the model's picture, at 10 m/s, turning left 0.2 rad/s.  Lead (21.4 ahead, 3 left): x + (-10 + 0.2*3)*0.02 = 21.212,
  y - 0.2*21.4*0.02 = 2.914.  Lane point (11.4 ahead, 2 left): (11.208, 1.954) -> top pixel (281.8, 405.9)."""
  d = layers.moment_data(rec, 1.02)
  for ref in ("lead:model", "lead:state1"):
    assert d["refs"][ref]["distance_m"] == pytest.approx(21.212 - 3.60, abs=0.011), ref
    assert d["refs"][ref]["side_m"] == pytest.approx(2.914, abs=0.011), ref
  c = layers.Canvas()
  layers.layer_comma_lanes(c, d, layers.TopView())
  lane = next(x[1] for x in c.cmds if x[2] == layers.C_COMMA)
  assert lane[2:4] == pytest.approx([281.8, 405.9], abs=0.11)


@pytest.mark.parametrize("k", [0, 3, 7])
def test_export_shows_the_picture_the_overlay_belongs_to(rec, monkeypatch, k):
  shade = lambda view, i: 10 + 20 * i + (5 if view == "rear" else 0)
  monkeypatch.setattr(rec, "frame_rgb", lambda view, i, size=None: np.full((540, 960, 3), shade(view, i), np.uint8))
  i = next(i for i, m in enumerate(rec.core["moments"]) if m[1] == k)
  img = paint.render(rec, i, {"pictures"})
  for view, y in (("front", 270), ("rear", 810)):
    assert img.getpixel((paint.TOP_W + 480, y))[0] == paint._GAMMA[shade(view, k)], view


# ---- the exported side column ---------------------------------------------------------------------------------

class Texts:
  def __init__(self):
    self.draw = ImageDraw.Draw(Image.new("RGB", (463, 1080)))
    self.said = []

  def text(self, xy, text, **kw):
    self.said.append(text)

  def __getattr__(self, name):
    return getattr(self.draw, name)


@pytest.mark.parametrize("legend", [True, False])
def test_warnings_stay_without_the_legend(rec, legend):
  names = {x["name"] for x in layers.LAYERS} - (set() if legend else {"legend"})
  t = Texts()
  paint.side_column(t, rec, moment_at(rec, 1.0), names, comma_input=True, stale="other set-up")
  said = " ".join(t.said)
  assert ("comma lane" in t.said) == legend
  assert "comma camera 1.4 m: assumed" in said and "proves nothing" in said and "OTHER SET-UP" in said


def test_zone_strip_and_event_follow_the_pods_side(rec, monkeypatch):
  monkeypatch.setattr(strips.runs, "load_profile", lambda *a: {"side": "right"})
  steps = [dict(t=T0 * 1e-9 + 1.0, zone={"right": ("occupied", 0.9)})]
  got = strips.strip("zone", rec.folder, cache=rec.cache, steps=steps)
  assert got["title"] == "right zone" and got["series"][0]["v"] == [0.9]
  assert [e["text"] for e in strips.events(rec.folder, cache=rec.cache, steps=steps) if e["kind"] == "zone"] == ["right zone becomes occupied"]


# ---- what decides a tracker run -------------------------------------------------------------------------------

SCRIPT = """
import os, sys
sys.path.insert(0, sys.argv[1])
import replay
replay.run_replay(sys.argv[2], dict(profile=replay.default_profile(), calibration=sys.argv[3]))
base = os.path.dirname(replay.podtrackd.__file__)
for m in list(sys.modules.values()):
  f = getattr(m, "__file__", None)
  if f and f.startswith(base + os.sep) and f.endswith(".py"):
    print(os.path.relpath(f, base))
"""


def test_source_hash_covers_what_the_tracker_loads(tmp_path):
  from test_replay import CAL_DOC, write_drive
  folder = write_drive(tmp_path / "d", numbers=(0,), seconds=1.0, profile=replay.default_profile())
  (tmp_path / "cal.json").write_text(json.dumps(CAL_DOC))
  out = subprocess.run([sys.executable, "-B", "-c", SCRIPT, HERE, folder, str(tmp_path / "cal.json")], check=True, capture_output=True, text=True)
  loaded = {p for p in out.stdout.split()
            if not p.startswith("tests") and os.path.basename(p) not in ("__init__.py", "release.py")
            and p != "podlog/log.py"}           # not the release switch or the log writer
  assert "limits.py" in loaded
  missed = sorted(p for p in loaded if not any(p == s or p.startswith(s + os.sep) for s in replay.SOURCES))
  assert not missed, missed
