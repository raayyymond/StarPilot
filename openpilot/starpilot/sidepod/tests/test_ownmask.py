"""Boxes on our own car are ignored (ownmask.py, design owncar-mask version 1)."""
import json
import sys
import time
from types import ModuleType, SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.starpilot.sidepod import calibration, calsnap, ownmask, podtrackd
from openpilot.starpilot.sidepod.preferences import PodEntry, Preferences
from openpilot.starpilot.sidepod.tests import handover_rig as HR
from openpilot.starpilot.sidepod.tests import test_podtrackd_util as U
from openpilot.starpilot.sidepod.track.zone import ZoneConfig

W, H = 1920, 1080
FRONT_X = 3.77
REAR_X = -1.13
LENS_Y = 0.92
CAR, PERSON = podtrackd.CLASSES["car"], podtrackd.CLASSES["pedestrian"]


def document(serial="LSER"):
  """a left pod like the recorded car's: two fisheye cameras on the body side."""
  lens = {"fx": 563.6, "fy": 563.3, "cx": 1012.1, "cy": 535.7, "k": [0.093, -0.0055, -0.0011, 0.0007], "maxFieldDeg": 65.0}
  cams = []
  for cam, yaw, roll in ((0, 45.0, 11.0), (1, 130.0, -10.0)):
    cams.append({"cam": cam, "width": W, "height": H, "lens": dict(lens), "virtual": {"hfovDeg": 130.0},
                 "extrinsics": {"position": [2.5, LENS_Y, 0.87], "yawDeg": yaw, "pitchDownDeg": 19.0, "rollDeg": roll}})
  return {"version": 1, "serial": serial, "provenance": "nominal", "cameras": cams}


def mirrored(doc):
  """the right pod: y, yaw and roll change sign, and the lens centre is mirrored."""
  doc = U.mirror(json.loads(json.dumps(doc)))
  for c in doc["cameras"]:
    c["extrinsics"]["rollDeg"] = -c["extrinsics"]["rollDeg"]
    c["lens"]["cx"] = W - 1 - c["lens"]["cx"]
  return doc


def own(cam, side="left", bumper=True):
  doc = document()
  m = calibration.parse(doc if side == "left" else mirrored(doc)).cameras[cam]
  T = np.c_[m.rotation(), np.array(m.position)]
  return ownmask.build(m, T, side, FRONT_X if bumper else None, REAR_X if bumper else None)


def pixel(o, x, y, z=0.0):
  """the sensor pixel that sees the vehicle-frame point."""
  d = o.R.T @ (np.array([x, y, z]) - o.p)
  return o.model.ray_to_pixel(d / np.linalg.norm(d))


def box(o, x, y, length=4.5, width=1.8, sign=1.0, noise=None):
  """5 keypoints of a car footprint centred at (x, sign * y), heading along the road."""
  pts = [(x + a * length / 2, sign * y + b * width / 2) for a, b in ((1, 1), (1, -1), (-1, -1), (-1, 1))] + [(x, sign * y)]  # FL FR RR RL
  if noise is not None:
    pts = [(px + noise[i, 0], py + noise[i, 1]) for i, (px, py) in enumerate(pts)]
  uv = [pixel(o, px, py) for px, py in pts]
  return [float(u) for u, _ in uv], [float(v) for _, v in uv]


@pytest.mark.parametrize("side", ["left", "right"])
def test_box_clearly_beside_us_is_kept(side):
  sign = 1.0 if side == "left" else -1.0
  for cam, x in ((0, 4.5), (1, 0.0)):
    o = own(cam, side)
    assert not o.ignores(CAR, *box(o, x, 2.9, sign=sign))


@pytest.mark.parametrize("side", ["left", "right"])
def test_false_side_boxes_are_ignored(side):
  """the design's false alarms: centred 0 .. 0.5 m outside our side with the near corners on our car."""
  sign = 1.0 if side == "left" else -1.0
  o = own(1, side)
  for off in (0.05, 0.2, 0.4):
    kx, ky = box(o, 0.5, LENS_Y + off, length=2.0, width=1.2, sign=sign)
    assert not o.on_car(kx[4], ky[4])      # by the centre alone it would be kept
    assert o.ignores(CAR, kx, ky)
    assert o.ignores(podtrackd.CLASSES["largeVehicle"], kx, ky)
    for cls in (PERSON, podtrackd.CLASSES["rider"], podtrackd.CLASSES["parkedTwoWheeler"]):
      assert not o.ignores(cls, kx, ky)    # persons and two-wheelers: only by the centre


def test_centre_on_our_car_ignores_every_class():
  o = own(1)
  kx, ky = box(o, 0.5, LENS_Y - 0.3, length=0.6, width=0.6)
  assert all(o.ignores(cls, kx, ky) for cls in podtrackd.CLASSES.values())


def test_one_corner_is_not_enough():
  o = own(1)
  on, off = pixel(o, 0.5, LENS_Y - 0.3), pixel(o, 0.5, LENS_Y + 1.0)
  kp = [on, off, off, off, off]
  assert not o.ignores(CAR, [p[0] for p in kp], [p[1] for p in kp])
  kp[1] = on
  assert o.ignores(CAR, [p[0] for p in kp], [p[1] for p in kp])


def test_car_beside_us_with_corner_errors_is_never_ignored():
  """design: simulated car at a 0.4 m gap with 0.15 m corner error."""
  rng = np.random.default_rng(1)
  o = own(1)
  for _ in range(300):
    kx, ky = box(o, rng.uniform(-0.8, 1.0), 0.93 + 0.4 + 0.9, noise=rng.normal(0, 0.15, (5, 2)))
    assert not o.ignores(CAR, kx, ky)


def test_traffic_ahead_seen_over_the_bonnet_is_kept():
  o, free = own(0), own(0, bumper=False)
  kx, ky = box(o, 14.0, 0.0)                      # our own lane, ahead: behind the body plane
  assert free.ignores(CAR, kx, ky) and not o.ignores(CAR, kx, ky)
  kx, ky = box(o, 3.0, LENS_Y - 0.4, length=0.8, width=0.6)      # beside the bonnet, not ahead of the bumper
  assert o.ignores(CAR, kx, ky)


def test_right_pod_is_the_mirror_image():
  for cam in (0, 1):
    left, right = own(cam, "left"), own(cam, "right")
    assert 0.05 < left.mask.mean() < 0.95
    assert np.mean(right.mask != left.mask[:, ::-1]) < 1e-3


def test_mask_follows_the_exact_plane_and_its_outline():
  o = own(1)
  rng = np.random.default_rng(2)
  for u, v in rng.uniform((300, 100), (1600, 1000), (300, 2)):
    ray, _ = o.model.pixel_to_ray(u, v)
    y = float((o.R @ ray)[1])
    if abs(y) > 0.02:                              # farther from the edge than a mask pixel
      assert o.on_car(u, v) == (y < 0)
  assert o.outline()
  for u, v in o.outline()[0]:
    ray, _ = o.model.pixel_to_ray(u, v)
    assert abs(float((o.R @ ray)[1])) < 1e-6
  assert own(0).bumper_line() and o.bumper_line() and not own(1, bumper=False).bumper_line()


def test_malformed_arrays_and_points_outside_the_picture():
  o = own(1)
  assert not o.ignores(CAR, [1.0] * 4, [1.0] * 4)
  assert not o.on_car(float("nan"), 10.0) and not o.on_car(-5.0, 500.0) and not o.on_car(W, 500.0)


def test_rule_cost_per_box():
  o = own(1)
  kx, ky = box(o, 0.0, 2.9)
  t0 = time.perf_counter()
  for _ in range(2000):
    o.ignores(CAR, kx, ky)
  assert (time.perf_counter() - t0) / 2000 < 1e-4


# ---- through the daemon ------------------------------------------------------------------------------------------------

def daemon(**kw):
  cal = calibration.parse(document())
  p = Preferences(enabled=True, pods=(("LSER", PodEntry("left", "LSER.json")),))
  d = podtrackd.PodTrackDaemon(p, lambda name, serial: cal, core="python", clock=lambda: U.T0, **kw)
  d.on_link_state(U.link_msg([{"serial": "LSER"}]), U.T0)
  d.applied = dict(d.snap.cams)                    # what _sync_core would have set
  return d


def frame_dets(d, dets, cam=1):
  """the detections the daemon gives the core for one frame."""
  m = U.det_msg("left", cam, 1, U.T0, [(cls, 0.9, kx, ky, [1.0] * 5) for cls, (kx, ky) in dets])
  pf = podtrackd.Pending((0, cam, 1), "left", cam, U.T0, U.T0, det=m.podDetections)
  meas, used = d._measurements(podtrackd.Cycle(0, 0, [pf]))
  assert len(used) == 1
  return meas.frames[0].detections


def two_boxes():
  o = own(1)
  return [("car", box(o, 0.5, LENS_Y + 0.2, length=2.0, width=1.2)), ("car", box(o, 0.0, 2.9))]


def test_daemon_ignores_and_counts():
  """fails when the rule is removed from the daemon."""
  d = daemon()
  assert len(frame_dets(d, two_boxes())) == 1
  assert d.counters.own_car_ignored == [0, 1, 0, 0]
  assert list(d.build(U.T0).podTracks.health.ownCarIgnoredByCamera) == [0, 1, 0, 0]


def test_daemon_switch_off():
  d = daemon(own_car_mask=False)
  assert len(frame_dets(d, two_boxes())) == 2
  assert d.counters.own_car_ignored == [0] * 4


def test_no_usable_calibration_no_outline():
  d = daemon()
  spec = d.snap.cams["l1"]
  assert ownmask.for_camera(spec, d.snap.zone) is not None
  unusable = calsnap.dataclasses.replace(spec, usable=False)      # what "pod moved" (recalibrating) and every other untrusted status give
  assert ownmask.for_camera(unusable, d.snap.zone) is None and ownmask.for_camera(None, d.snap.zone) is None
  assert d.snap.cams["l0"].forward and ownmask.for_camera(d.snap.cams["l0"], ZoneConfig(ego_front=FRONT_X)).front_bumper_x == FRONT_X
  assert ownmask.for_camera(spec, d.snap.zone).front_bumper_x is None
  assert ownmask.for_camera(spec, d.snap.zone).rear_bumper_x == d.snap.zone.ego_rear
  assert ownmask.for_camera(d.snap.cams["l0"], d.snap.zone).rear_bumper_x is None


def test_outline_built_once_per_calibration():
  d = daemon()
  frame_dets(d, two_boxes())
  first = d.own_cars["l1"][2]
  frame_dets(d, two_boxes())
  assert d.own_cars["l1"][2] is first
  d.on_car_params(type("M", (), {"carParams": type("C", (), {"carFingerprint": "x", "wheelbase": 2.9})()})(), U.T0)
  frame_dets(d, two_boxes())
  assert d.own_cars["l1"][2] is not first


# ---- traffic behind us (the rear limit) ----------------------------------------------------------------------------------

def car_params(d, t=U.T0):
  d.on_car_params(NS(carParams=NS(carFingerprint="x", wheelbase=2.83)), t)


def side_daemon(side, **kw):
  cal = calibration.parse(document() if side == "left" else mirrored(document()))
  p = Preferences(enabled=True, pods=(("LSER", PodEntry(side, "LSER.json")),))
  clk = [U.T0]
  d = podtrackd.PodTrackDaemon(p, lambda name, serial: cal, core="python", clock=lambda: clk[0], **kw)
  car_params(d)
  return d, clk


def distance_scaled(o, scale):
  """`box`, with every road point at `scale` of its true distance from the lens (the drift study: the detector reads about 0.76)."""
  def f(x, y, sign):
    pts = [(x + a * 2.25, sign * y + b * 0.9) for a, b in ((1, 1), (1, -1), (-1, -1), (-1, 1))] + [(x, sign * y)]  # FL FR RR RL
    uv = [pixel(o, *(o.p[:2] + (np.array(q) - o.p[:2]) * scale)) for q in pts]
    return [float(u) for u, _ in uv], [float(v) for _, v in uv]
  return f


def run_behind(side, path, scale, mask, secs=5.0):
  """the whole daemon; a 4.5 m car seen by the rear camera at path(t) = (x, y outward). -> (zone states per tick, ignored boxes, daemon)"""
  d, clk = side_daemon(side, own_car_mask=mask)
  sign = 1.0 if side == "left" else -1.0
  o = own(1, side)
  draw, rng = distance_scaled(o, scale), np.random.default_rng(3)
  states = []

  def dets(c, mid):
    if c[1] != 1:
      return []
    kx, ky = draw(*path((mid - U.T0) * 1e-9), sign)
    kx, ky = [u + rng.normal(0, 1.0) for u in kx], [v + rng.normal(0, 1.0) for v in ky]
    return [("car", 0.9, kx, ky, [1.0] * 5)]

  def tick(t):
    clk[0] = t
    if d.output is not None:
      states.append((round((t - U.T0) * 1e-9, 3), str(d.output.zones[side].state)))

  U.feed_stream(d, U.T0, U.T0 + int(secs * 1e9), cameras=((side, 0), (side, 1)), link_pods=[{"serial": "LSER"}, {"serial": "ZZZ"}] if side == "left"
                else [{"serial": "ZZZ"}, {"serial": "LSER"}], dets=dets, on_tick=tick)
  return states, sum(d.counters.own_car_ignored), d


@pytest.mark.parametrize("side", ["left", "right"])
@pytest.mark.parametrize("scale", [1.0, 0.77])
def test_car_behind_us_is_never_ignored(side, scale):
  sign = 1.0 if side == "left" else -1.0
  o, unlimited = own(1, side), own(1, side, bumper=False)
  for y in (0.0, 1.0, 1.3, 1.6):
    kx, ky = distance_scaled(o, scale)(-3.8, y, sign)
    assert not o.ignores(CAR, kx, ky) and not o.ignores(PERSON, kx, ky)
    if y <= 1.0:
      assert unlimited.ignores(CAR, kx, ky)        # control: the body plane alone hides it


@pytest.mark.parametrize("side", ["left", "right"])
@pytest.mark.parametrize("scale", [1.0, 0.77])
@pytest.mark.parametrize("y", [1.0, 1.3, 1.6])
def test_car_behind_us_is_reported_as_without_the_rule(side, scale, y):
  on, ignored, _ = run_behind(side, lambda t: (-3.8, y), scale, True)
  off, _, _ = run_behind(side, lambda t: (-3.8, y), scale, False)
  assert ignored == 0 and on == off
  if scale == 1.0:
    assert sum(s == "occupied" for t, s in on if t > 2.0) > 0.5 * sum(t > 2.0 for t, _ in on)


@pytest.mark.parametrize("side", ["left", "right"])
@pytest.mark.parametrize("scale", [1.0, 0.77])
def test_car_pulling_out_from_behind_is_reported_as_early(side, scale):
  def path(t):
    return -3.8, min(3.5, max(0.0, (t - 1.0) * 0.875))
  on, ignored, _ = run_behind(side, path, scale, True)
  off, _, _ = run_behind(side, path, scale, False)
  first = next(t for t, s in off if s == "occupied")
  assert ignored == 0 and next(t for t, s in on if s == "occupied") == first


# ---- live calibration, the per-frame path, the switch of main() ---------------------------------------------------------

def pod_record(status, turn_deg=0.0, mount_events=0):
  cal = calibration.parse(document())
  a = np.radians(turn_deg)
  rz = np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1.0]])
  return {"serial": "LSER", "status": status, "side": "left", "confirmed": True, "mount_events": mount_events, "position": cal.cameras[1].position,
          "cams": {c: (rz @ m.rotation(), 15.0) for c, m in cal.cameras.items()}}


def side_box(c, mid):
  if c[1] != 1:
    return []
  kx, ky = box(own(1), 0.5, LENS_Y + 0.2, length=2.0, width=1.2)
  return [("car", 0.9, kx, ky, [1.0] * 5)]


def feed_calibrated(d, clk, t0, secs, record):
  last = [None]

  def tick(t):
    clk[0] = t
    if last[0] is None or t - last[0] >= 250 * U.MS:
      d.on_pod_calibration(HR.cal_message([record]), t)
      last[0] = t

  d.on_pod_calibration(HR.cal_message([record]), t0)
  return U.feed_stream(d, t0, t0 + int(secs * 1e9), cameras=(("left", 0), ("left", 1)), link_pods=[{"serial": "LSER"}], dets=side_box, on_tick=tick)


def test_pod_moved_and_new_calibration_by_message():
  d, clk = side_daemon("left")
  t = feed_calibrated(d, clk, U.T0, 1.0, pod_record("calibrated"))
  first, before = d.own_cars["l1"][2], sum(d.counters.own_car_ignored)
  assert first is not None and before > 5
  t = feed_calibrated(d, clk, t, 0.5, pod_record("recalibrating", mount_events=1))       # "pod moved"
  moved, refused = sum(d.counters.own_car_ignored), d.counters.refused_uncalibrated
  t = feed_calibrated(d, clk, t, 0.5, pod_record("recalibrating", mount_events=1))
  assert sum(d.counters.own_car_ignored) == moved and d.counters.refused_uncalibrated > refused
  assert ownmask.for_camera(d.snap.cams["l1"], d.snap.zone) is None
  feed_calibrated(d, clk, t, 1.0, pod_record("calibrated", turn_deg=10.0, mount_events=1))
  assert sum(d.counters.own_car_ignored) > moved
  new = d.own_cars["l1"][2]
  assert new is not first and np.any(new.mask != first.mask)


@pytest.mark.parametrize("per_frame", [False, True])
def test_rule_on_both_paths(per_frame):
  def run(mask):
    d, clk = side_daemon("left", per_frame=per_frame, own_car_mask=mask)
    tracks = []

    def tick(t):
      clk[0] = t
      if d.output is not None:
        tracks.append(len(d.output.tracks))

    U.feed_stream(d, U.T0, U.T0 + 2_000 * U.MS, cameras=(("left", 0), ("left", 1)), link_pods=[{"serial": "LSER"}], dets=side_box, on_tick=tick)
    return d, max(tracks)

  d, tracks = run(True)
  assert sum(d.counters.own_car_ignored) > 10 and tracks == 0 and d.counters.used > 0
  d, tracks = run(False)
  assert sum(d.counters.own_car_ignored) == 0 and tracks > 0


class _Stop(Exception):
  pass


@pytest.mark.parametrize("env,expect", [(None, True), ("1", True), ("0", False)])
def test_main_wires_the_switch(monkeypatch, env, expect):
  class Seen(podtrackd.PodTrackDaemon):
    def load_persisted_car(self, params, now_ns=None):
      raise _Stop(self.own_car_mask)

  params = ModuleType("openpilot.common.params")
  params.Params = lambda *a: None
  monkeypatch.setitem(sys.modules, "openpilot.common.params", params)
  monkeypatch.setattr(podtrackd, "PodTrackDaemon", Seen)
  monkeypatch.delenv("PODTRACKD_PER_FRAME", raising=False)
  if env is None:
    monkeypatch.delenv(podtrackd.OWNCAR_ENV, raising=False)
  else:
    monkeypatch.setenv(podtrackd.OWNCAR_ENV, env)
  with pytest.raises(_Stop) as e:
    podtrackd.main()
  assert e.value.args[0] is expect
