"""Our own car from the outline of each (side, view): verdicts, the handle, real cars beside us, left / right mirror, cut lines (ownmask.py v2)."""
import ast
import json
import os
from pathlib import Path
import subprocess
import sys

import numpy as np
import pytest

from openpilot.starpilot.sidepod import calibration, ownmask as OM, podtrackd
from openpilot.starpilot.sidepod.tests import test_podtrackd_util as U
from openpilot.starpilot.sidepod.tests.test_ownmask import CAR, H, PERSON, W, box, document, mirrored, side_daemon

EXAMPLE = Path(__file__).resolve().parents[1] / "examples" / "body_outlines_synthetic.json"
FOOT = OM.Footprint(-1.13, 3.77, 0.93)


def outlines():
  return OM.load_outlines(EXAMPLE)


def mirrored_outline_doc():
  """the right pod by configuration only: the same shapes mirrored left-right."""
  doc = json.loads(EXAMPLE.read_text())
  for o in doc["outlines"]:
    o["side"] = "right"
    o["polygons"] = [[[W - 1 - u, v] for u, v in p] for p in o["polygons"]]
    if "handle" in o:
      u0, v0, u1, v1 = o["handle"]["box"]
      o["handle"]["box"] = [W - 1 - u1, v0, W - 1 - u0, v1]
  return doc


def filt(view, side="left", footprint=FOOT):
  doc = document() if side == "left" else mirrored(document())
  model = calibration.parse(doc).cameras[0 if view == "front" else 1]
  o = outlines() if side == "left" else OM.load_outlines(mirrored_outline_doc())
  return OM.OwnCarFilter(o.view(side, view), model, footprint)


def kp(centre, corners=None, half=(30, 4)):
  """5 keypoints: corners around the centre unless given."""
  u, v = centre
  pts = corners or [(u + a * half[0], v + b * half[1]) for a, b in ((1, 1), (1, -1), (-1, -1), (-1, 1))]
  return [float(p[0]) for p in pts] + [float(u)], [float(p[1]) for p in pts] + [float(v)]


def level(f, centre, cls=CAR, t=0.0, speed=10.0, yaw=0.0, **kw):
  return f.box(t, cls, *kp(centre, **kw), speed, yaw)


def mir(p, side):
  return p if side == "left" else (W - 1 - p[0], p[1])


@pytest.mark.parametrize("side", ["left", "right"])
def test_body_partial_and_clear(side):
  f = filt("rear", side, footprint=None)
  inside, outside = mir((1300, 950), side), mir((900, 500), side)
  v = level(f, inside)
  assert (v.level, v.reason) == (OM.OWN, "body")                       # centre and all corners on our door
  assert level(f, outside).level == OM.CLEAR
  corners = [mir(p, side) for p in ((400, 700), (400, 500), (600, 500), (600, 700))]
  v = f.box(0.0, CAR, *kp(inside, corners=corners), 10.0, 0.0)          # centre on the body, corners off it: a car partly hidden
  assert v.level == OM.PARTIAL
  three = [mir(p, side) for p in ((1200, 900), (1300, 850), (1400, 900), (1800, 600))]
  assert f.box(0.0, CAR, *kp(outside, corners=three), 10.0, 0.0).level == OM.OWN      # 3 corners on our car
  assert f.box(0.0, PERSON, *kp(inside, corners=corners), 10.0, 0.0).level == OM.OWN  # persons: the centre decides


HANDLE_AT = (1460, 250)          # the made-up door handle of the example outline (on its body)
BESIDE_IT = (1520, 250)          # in the handle region, just off the body: only the handle rule can drop a box here


def feed(f, side, centre, half, seconds, t0=0.0, step=0.1):
  """the same box every `step` s -> [(seconds since t0, reason)]."""
  return [(i * step, level(f, mir(centre, side), half=half, t=t0 + i * step).reason) for i in range(int(seconds / step) + 1)]


@pytest.mark.parametrize("side", ["left", "right"])
def test_a_handle_box_never_reaches_the_tracker(side):
  f = filt("rear", side, footprint=None)
  got = [level(f, mir(HANDLE_AT, side), half=(8, 2), t=i * 0.1) for i in range(100)]
  assert {v.level for v in got} == {OM.OWN}
  assert {v.reason for v in got[:10]} == {"body"} and {v.reason for v in got[11:]} == {"handle"}


@pytest.mark.parametrize("side", ["left", "right"])
def test_the_handle_rule_needs_one_second_in_one_place(side):
  f = filt("rear", side, footprint=None)
  for t, reason in feed(f, side, BESIDE_IT, (10, 2), 3.0):
    assert reason == ("handle" if t >= OM.HANDLE_STILL_S - 1e-6 else ""), t
  # a break longer than HANDLE_GAP_S starts again
  assert level(f, mir(BESIDE_IT, side), half=(10, 2), t=4.5).reason == ""


@pytest.mark.parametrize("side", ["left", "right"])
def test_a_box_that_moves_or_reaches_out_of_the_region_is_not_the_handle(side):
  f = filt("rear", side, footprint=None)
  for i in range(60):                                  # drifts 20 px/s: never 1 s within 8 px of one place
    assert level(f, mir((1520, 200 + i), side), half=(6, 2), t=i * 0.05).level == OM.CLEAR
  f = filt("rear", side, footprint=None)
  assert {r for _, r in feed(f, side, BESIDE_IT, (60, 6), 3.0)} == {""}        # standing still, but wider than the region


@pytest.mark.parametrize("side", ["left", "right"])
def test_a_follower_passing_the_region_reaches_the_tracker(side):
  f = filt("rear", side, footprint=None)
  got = [level(f, mir((1600 - 3 * i, 250), side), half=(26, 8), t=i * 0.05) for i in range(28)]     # centre 1600 -> 1519, 60 px/s
  assert {v.level for v in got} == {OM.CLEAR}


def test_the_region_grows_the_outline_for_lines_only():
  f = filt("rear", footprint=None)
  assert level(f, BESIDE_IT, half=(40, 20)).level == OM.CLEAR
  assert not f.body.on_body(*BESIDE_IT) and f.line_body.on_body(*BESIDE_IT)


# Made-up followers just beside the handle that reach out of its region: none may be taken for our car (OWN).  5 keypoints, rear picture.
FOLLOWERS = {
  "wide follower": ([1600, 1520, 1510, 1590, 1550], [260, 260, 240, 240, 250]),
  "low follower": ([1560, 1490, 1500, 1550, 1525], [255, 255, 245, 245, 250]),
}


@pytest.mark.parametrize("name", sorted(FOLLOWERS))
@pytest.mark.parametrize("side", ["left", "right"])
def test_followers_beside_the_handle_are_clear_however_long_they_keep_their_place(side, name):
  f = filt("rear", side, footprint=None)
  kx, ky = FOLLOWERS[name]
  if side == "right":
    kx = [W - 1 - u for u in kx]
  assert {f.box(i * 0.1, CAR, kx, ky).level for i in range(200)} == {OM.CLEAR}


@pytest.mark.parametrize("view,x,y", [("front", 4.5, 2.9), ("front", 2.0, 2.9), ("rear", 0.5, 2.9), ("rear", -0.5, 2.6),
                                       ("rear", 1.0, 2.4), ("rear", -14.0, 0.0), ("rear", -26.0, 0.0), ("rear", -38.0, 0.0)])
@pytest.mark.parametrize("side", ["left", "right"])
def test_a_car_beside_or_behind_us_is_not_ours(side, view, x, y):
  """beside the rear door and the front wing, and followers 14 to 38 m back in our own lane."""
  f = filt(view, side)
  o = OM.build(f.model, np.c_[f.R, f.p], side, FOOT.x_front, FOOT.x_rear)
  kx, ky = box(o, x, y, sign=1.0 if side == "left" else -1.0)
  assert {f.box(i * 0.1, CAR, kx, ky).level for i in range(100)} == {OM.CLEAR}


@pytest.mark.parametrize("side", ["left", "right"])
def test_a_car_whose_box_centre_is_on_our_body_stays_a_vehicle(side):
  """a parked car with its box centre on our body, at least 2 corners off it, unmoving for 20 s -> PARTIAL, never OWN.
  (The old tracker on this branch is not given PARTIAL boxes: PodTrackDaemon.core_takes_partial is False.)"""
  f = filt("rear", side, footprint=None)
  corners = [mir(p, side) for p in ((700, 900), (700, 600), (500, 600), (500, 900))]
  got = {f.box(i * 0.1, CAR, *kp(mir((1300, 950), side), corners=corners)).level for i in range(200)}
  assert got == {OM.PARTIAL}


def test_outline_is_grown_at_the_handle_only():
  o = outlines().view("left", "rear")
  grown = OM.BodyMask(o)
  plain = OM.BodyMask(OM.OutlineView(o.side, o.view, o.width, o.height, o.polygons))
  extra = np.argwhere(grown.mask & ~plain.mask)
  assert len(extra) and (plain.mask & ~grown.mask).sum() == 0
  cu, cv = (o.handle.box[0] + o.handle.box[2]) / 2, (o.handle.box[1] + o.handle.box[3]) / 2
  assert np.hypot(extra[:, 1] * 4 + 1.5 - cu, extra[:, 0] * 4 + 1.5 - cv).max() <= o.handle.grow_radius


def test_tail_light_glow_is_inside_our_car():
  """a wide box on the road just off our rear wheel whose road point lies within our footprint."""
  f = filt("rear")
  g = np.array([1.0, 1.0, 0.0])
  d = f.R.T @ (g - f.p)
  u, v = f.model.ray_to_pixel(d / np.linalg.norm(d))
  got = level(f, (u, v), half=(130, 35))
  assert got.level == OM.OWN and got.reason in ("inside", "body")
  far = f.R.T @ (np.array([-12.0, 2.8, 0.0]) - f.p)
  assert level(f, f.model.ray_to_pixel(far / np.linalg.norm(far))).level == OM.CLEAR


@pytest.mark.parametrize("side", ["left", "right"])
def test_lines_are_cut_where_they_enter_our_body(side):
  f = filt("rear", side)
  pts = [mir((u, 950), side) for u in (200, 400, 600, 1300, 1400, 700, 500)]
  pieces = f.line([p[0] for p in pts], [p[1] for p in pts])
  assert [list(p) for p in pieces] == [[0, 1, 2], [5, 6]]


def test_line_margin():
  o = outlines().view("left", "rear")
  wide, thin = OM.BodyMask(o, 12.0), OM.BodyMask(o)
  assert wide.mask.sum() > thin.mask.sum() and not (thin.mask & ~wide.mask).any()


def test_outline_file_is_strict():
  good = json.loads(EXAMPLE.read_text())
  for bad in ({**good, "version": 2}, {**good, "extra": 1}, {"version": 1, "outlines": good["outlines"] * 2},
              {"version": 1, "outlines": [{**good["outlines"][0], "polygons": [[[0, 0], [1, float("nan")], [2, 2]]]}]}):
    with pytest.raises(ValueError):
      OM.parse_outlines(bad)
  assert outlines().view("right", "rear") is None


def one_view(polygons=None, handle=None, **kw):
  """the example's left rear view alone, with parts replaced."""
  o = json.loads(EXAMPLE.read_text())["outlines"][1]
  o.update(kw)
  if polygons is not None:
    o["polygons"] = polygons
  if handle is not None:
    o["handle"] = {**o["handle"], **handle}
  return {"version": 1, "outlines": [o]}


WHOLE = [[[0, 0], [W, 0], [W, H], [0, H]]]
HOSTILE = {
  "huge integer": json.dumps(one_view(polygons=[[[0, 0], [1, 7], [2, 2]]])).replace("7]", "1" + "0" * 400 + "]"),
  "integer too long to parse": '{"version": ' + "1" * 5000 + "}",
  "deep nesting": "[" * 60000,
  "deep nesting, closed": "[" * 30000 + "]" * 30000,
  "deep objects": '{"a":' * 12000,
  "truncated": EXAMPLE.read_text()[:100],
  "empty": "",
  "not utf-8": b"\xff\xfe\x00garbage",
  "too large": " " * (OM.MAX_OUTLINE_BYTES + 1),
  "a number": "3",
  "outlines of numbers": '{"version": 1, "outlines": [5]}',
  "polygons not a list": json.dumps(one_view(polygons=5)),
  "handle not an object": json.dumps(one_view(width=1920) | {"outlines": [{**one_view()["outlines"][0], "handle": 5}]}),
  "too many corners": json.dumps(one_view(polygons=[[[i % 50, i % 7] for i in range(200)]] * 3)),
  "whole picture": json.dumps(one_view(polygons=WHOLE)),
  "small outline grown over the picture": json.dumps(one_view(handle={"growPx": 1e5, "growRadius": 1e5, "box": [959, 539, 961, 541]})),
  "handle region over the picture": json.dumps(one_view(handle={"box": [0, 0, W, H], "maxWidth": W, "growRadius": 0})),
}


class Lines:
  def __init__(self):
    self.got = []

  def info(self, msg, *a):
    self.got.append(("info", msg % a if a else msg))

  def warning(self, msg, *a):
    self.got.append(("warning", msg % a if a else msg))


@pytest.fixture
def log(monkeypatch):
  from openpilot.starpilot.sidepod.podlog import log as podlog_module
  lines = Lines()
  monkeypatch.setattr(podlog_module, "podlog", lines)
  return lines


@pytest.mark.parametrize("name", sorted(HOSTILE))
def test_a_hostile_outline_file_is_refused_and_the_daemon_goes_on(tmp_path, log, name):
  raw = HOSTILE[name]
  path = tmp_path / OM.OUTLINE_FILE
  path.write_bytes(raw if isinstance(raw, bytes) else raw.encode())
  with pytest.raises(ValueError):
    OM.load_outlines(path)
  assert podtrackd.load_body_outlines(str(tmp_path)) is None
  assert len(log.got) == 1 and log.got[0][0] == "warning" and "none (file refused" in log.got[0][1] and len(log.got[0][1]) < 250


def test_an_outline_path_that_is_no_file_is_refused(tmp_path, log):
  (tmp_path / OM.OUTLINE_FILE).mkdir()
  assert podtrackd.load_body_outlines(str(tmp_path)) is None
  (tmp_path / OM.OUTLINE_FILE).rmdir()
  os.mkfifo(tmp_path / OM.OUTLINE_FILE)                  # opening it would block for ever
  try:
    assert podtrackd.load_body_outlines(str(tmp_path)) is None
  finally:
    (tmp_path / OM.OUTLINE_FILE).unlink()                # pytest keeps its temp folders: a pipe left there would hang whoever reads them
  assert [k for k, _ in log.got] == ["warning", "warning"]


def test_the_start_log_says_which_outline_is_active(tmp_path, log):
  assert podtrackd.load_body_outlines(str(tmp_path)) is None
  (tmp_path / OM.OUTLINE_FILE).write_text(EXAMPLE.read_text())
  assert set(podtrackd.load_body_outlines(str(tmp_path)).views) == {("left", "front"), ("left", "rear")}
  (tmp_path / OM.OUTLINE_FILE).write_text('{"version": 1, "outlines": []}')
  podtrackd.load_body_outlines(str(tmp_path))
  assert [m.split("outline: ")[1] for _, m in log.got] == ["none (no file)", "active for left front, left rear", "none (file lists no view)"]


def test_the_share_limits():
  """half the picture for the outline as grown for lines, 5 % for the handle region."""
  OM.parse_outlines(one_view(polygons=[[[0, 0], [W * 0.45, 0], [W * 0.45, H], [0, H]]]))
  with pytest.raises(ValueError, match="covers 5"):
    OM.parse_outlines(one_view(polygons=[[[0, 0], [W * 0.55, 0], [W * 0.55, H], [0, H]]]))
  OM.parse_outlines(one_view(handle={"box": [1000, 200, 1280, 390]}))         # 360 x 270 px with growPx: 4.7 % of the picture
  with pytest.raises(ValueError, match="handle region"):
    OM.parse_outlines(one_view(handle={"box": [1000, 200, 1320, 410]}))


# ---------------------------------------------------------------- through the daemon: side, partly hidden boxes, cut lines
def both_sides():
  return OM.parse_outlines({"version": 1, "outlines": json.loads(EXAMPLE.read_text())["outlines"] + mirrored_outline_doc()["outlines"]})


def rear_frame(side, boxes=(), lines=None, partial=False):
  """one rear-camera frame through `_measurements` -> (the frame given to the core, the daemon)."""
  d, _ = side_daemon(side, body_outlines=both_sides())
  d.on_link_state(U.link_msg([{"serial": "LSER"}] if side == "left" else [{"serial": "ZZZ"}, {"serial": "LSER"}]), U.T0)
  d.applied = dict(d.snap.cams)
  d.core_takes_partial = partial
  det = U.det_msg(side, 1, 1, U.T0, [("car", 0.9, kx, ky, [1.0] * 5) for kx, ky in boxes])
  pf = podtrackd.Pending((int(side == "right"), 1, 1), side, 1, U.T0, U.T0, det=det.podDetections)
  if lines is not None:
    pf.lane = U.lane_msg(side, 1, 1, U.T0, lines).podLanes
  meas, used = d._measurements(podtrackd.Cycle(0, 0, [pf]))
  assert len(used) == 1 and d.own_cars[f"{side[0]}1"][2].outline.side == side
  return meas.frames[0], d


def mirrored_kp(boxes, side):
  return boxes if side == "left" else [([W - 1 - u for u in kx], ky) for kx, ky in boxes]


@pytest.mark.parametrize("side", ["left", "right"])
def test_daemon_uses_the_outline_of_this_side(side):
  on_door, behind = kp((1300, 950)), kp((700, 450))         # on the left door / a car behind us; mirrored for the right pod
  frame, d = rear_frame(side, mirrored_kp([on_door, behind], side))
  assert len(frame.detections) == 1 and sum(d.counters.own_car_ignored) == 1
  kept = d.snap.cams[f"{side[0]}1"].model.convert_detection(CAR, 0.9, *mirrored_kp([behind], side)[0], [1.0] * 5)
  assert np.allclose(frame.detections[0].kp, kept.kp)


@pytest.mark.parametrize("side", ["left", "right"])
def test_daemon_holds_partly_hidden_boxes_back_from_todays_tracker(side):
  corners = [(700, 900), (700, 600), (500, 600), (500, 900)]
  boxes = mirrored_kp([kp((1300, 950), corners=corners)], side)
  frame, d = rear_frame(side, boxes)
  assert not frame.detections and sum(d.counters.own_car_ignored) == 1
  frame, d = rear_frame(side, boxes, partial=True)                     # control: it is PARTIAL, not OWN
  assert [x.own for x in frame.detections] == [OM.PARTIAL] and sum(d.counters.own_car_ignored) == 0
  assert podtrackd.PodTrackDaemon().core_takes_partial is False


@pytest.mark.parametrize("side", ["left", "right"])
def test_daemon_cuts_lines_at_our_body(side):
  us = [600, 700, 800, 850, 1200, 1300, 1400, 850, 800, 700]
  if side == "right":
    us = [W - 1 - u for u in us]
  vs = [950.0] * len(us)
  frame, d = rear_frame(side, lines=[("lane", 0.9, [float(u) for u in us], vs)])
  convert = d.snap.cams[f"{side[0]}1"].model.convert_line
  want = [p for i in (slice(0, 4), slice(7, 10)) for p in convert(0, 0.9, [float(u) for u in us[i]], vs[i])]
  assert len(want) == 2 and len(frame.lanes) == 2
  for a, b in zip(frame.lanes, want, strict=True):
    assert np.allclose(a.pts, b.pts)


def test_wrong_picture_size_is_refused():
  o = outlines().view("left", "rear")
  model = calibration.parse(document()).cameras[1]
  with pytest.raises(ValueError):
    OM.OwnCarFilter(OM.OutlineView(o.side, o.view, 1280, 720, o.polygons), model, FOOT)
  assert W == 1920 and H == 1080


# ---------------------------------------------------------------- a mirrored (right pod) scene gives the mirrored answer exactly
def quarter(rng, lo, hi, n):
  """quarter pixels, so that W - 1 - u is exact and cell borders (4 k - 0.5) are hit."""
  return rng.integers(int(lo * 4), int(hi * 4), n) / 4.0


@pytest.mark.parametrize("view", ["front", "rear"])
def test_masks_and_lookups_are_mirror_images(view):
  left, right = filt(view, "left"), filt(view, "right")
  for name in ("body", "line_body"):
    a, b = getattr(left, name), getattr(right, name)
    assert np.array_equal(a.mask, b.mask[:, ::-1]), name
  rng = np.random.default_rng(1)
  borders = [4 * k - 0.5 for k in range(0, 481, 1)]
  us = [*borders, *quarter(rng, -3, W + 2, 4000), -0.5, W - 0.5]
  vs = [*quarter(rng, -3, H + 2, len(us) - 2), 350.0, 900.0]
  v1l, v1r = (OM.build(f.model, np.c_[f.R, f.p], s, FOOT.x_front, FOOT.x_rear) for f, s in ((left, "left"), (right, "right")))
  for u, v in zip(us, vs, strict=True):
    m = W - 1 - u
    assert left.body.on_body(u, v) == right.body.on_body(m, v), (u, v)
    assert left.line_body.on_body(u, v) == right.line_body.on_body(m, v), (u, v)
    assert v1l.on_car(u, v) == v1r.on_car(m, v), (u, v)


@pytest.mark.parametrize("view", ["front", "rear"])
def test_a_mirrored_scene_gets_the_mirrored_verdicts(view):
  left, right = filt(view, "left"), filt(view, "right")
  rng = np.random.default_rng(2)
  reasons = set()
  t = 0.0
  for n in range(3000):
    if n % 3:
      u, v = float(quarter(rng, 1300, 1700, 1)[0]), float(quarter(rng, 150, 350, 1)[0])      # near the handle
      w, h = float(quarter(rng, 2, 60, 1)[0]), float(quarter(rng, 1, 20, 1)[0])
    else:
      u, v = float(quarter(rng, 0, W, 1)[0]), float(quarter(rng, 0, H, 1)[0])
      w, h = float(quarter(rng, 4, 400, 1)[0]), float(quarter(rng, 2, 200, 1)[0])
    if n % 7 == 1:
      u, v, w, h = 1520.0, 250.0, 9.0, 2.0                                                  # keeps its place: the handle rule
    kx, ky = [u + w, u + w, u - w, u - w, u], [v + h, v - h, v - h, v + h, v]
    mkx = [W - 1 - kx[i] for i in (1, 0, 3, 2, 4)]
    mky = [ky[i] for i in (1, 0, 3, 2, 4)]
    t += 0.05
    cls = CAR if n % 11 else PERSON
    a, b = left.box(t, cls, kx, ky), right.box(t, cls, mkx, mky)
    assert a == b, (n, u, v, w, h, a, b)
    reasons.add(a.reason)
    us, vs = quarter(rng, 0, W - 1, 20).tolist(), quarter(rng, 0, H - 1, 20).tolist()
    assert [list(p) for p in left.line(us, vs)] == [list(p) for p in right.line([W - 1 - x for x in us], vs)]
  assert reasons >= {"", "body", "partial"} and (view == "front" or "handle" in reasons)


# ---------------------------------------------------------------- the new tracker's measurement model is not part of today's path
def test_todays_tracker_never_loads_the_measurement_model():
  """track/measure.py is for the new tracker only (it made today's filter worse).  Fresh interpreter: import the daemon and today's
  tracker cores, run the own-car filter with an outline, and look at what got loaded."""
  code = """
import sys
from openpilot.starpilot.sidepod import podtrackd, ownmask
from openpilot.starpilot.sidepod.track import pod_tracker, native
ownmask.load_outlines(sys.argv[1])
core = podtrackd.PodTrackDaemon()
print(sorted(m for m in sys.modules if m.startswith("openpilot.starpilot.sidepod")))
"""
  r = subprocess.run([sys.executable, "-c", code, str(EXAMPLE)], capture_output=True, text=True, timeout=120)
  assert r.returncode == 0, r.stderr
  loaded = r.stdout.strip().splitlines()[-1]
  assert "sidepod.podtrackd" in loaded and "sidepod.track.measure'" not in loaded


def test_no_module_of_todays_tracker_imports_the_measurement_model():
  root = EXAMPLE.parents[1]
  users = []
  for path in root.rglob("*.py"):
    rel = path.relative_to(root)
    if rel.parts[0] in ("tests",) or rel.as_posix() == "track/measure.py" or "world" in rel.parts:       # world/: the new tracker
      continue
    for node in ast.walk(ast.parse(path.read_text())):
      names = []
      if isinstance(node, ast.Import):
        names = [a.name for a in node.names]
      elif isinstance(node, ast.ImportFrom):
        names = [f"{node.module or ''}.{a.name}" for a in node.names] + [node.module or ""]
      if any(n == "measure" or n.endswith(".measure") for n in names):
        users.append(rel.as_posix())
  assert not users
