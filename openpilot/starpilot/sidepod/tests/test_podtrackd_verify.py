"""Findings of the adversarial verification of podtrackd (5c9e360801), one test (or more) each; each says what the code did before.
Rule: occupied may block a lane change; free / unknown never permit one; stale, faulty, malformed or untrusted data is unknown,
never a held free and never a fabricated occupied; the daemon must not crash on bad input."""
# ruff: noqa: C408
import json
import math

import numpy as np
import pytest

from openpilot.cereal import messaging
from openpilot.starpilot.sidepod import blindspot, calibration, podtrackd
from openpilot.starpilot.sidepod.preferences import PodEntry, Preferences
from openpilot.starpilot.sidepod.tests.test_podtrackd_util import (MS, T0, FakeCore, car_det, car_msg, det_msg, example_calibration,
                                                                   example_document, fake_factory, feed_stream, gyro_msg, imu_msg, lane_msg,
                                                                   link_msg, new_daemon, prefs, prime_bias, zone)
from openpilot.starpilot.sidepod.track import EgoSample
from openpilot.starpilot.sidepod.track.types import SideZoneOut
from openpilot.starpilot.sidepod.track.views import CamView, make_fov_fn


# ---------------------------------------------------------------- helpers
def native_available():
  try:
    from openpilot.starpilot.sidepod.track.native import NativePodTracker  # noqa: F401
    return True
  except Exception:
    return False


CORES = ["python", pytest.param("native", marks=pytest.mark.skipif(not native_available(), reason="libpodtrack.so not built"))]


def real_daemon(which, **kw):
  return new_daemon(core_factory=lambda cfg, cal, w=None: podtrackd.make_core(cfg, cal, which), **kw)


def _pix(cm, P):
  pc = cm.rotation().T @ (np.array(P, float) - np.array(cm.position))
  return None if pc[2] <= 0 else cm.ray_to_pixel(pc / np.linalg.norm(pc))


def car_beside_left():
  """a car in the left blind-spot zone, as camera 1 of the left pod sees it: {cam: detection tuple}."""
  cal = example_calibration("LSER")
  corners = [(-1.0, 2.6, 0), (-1.0, 4.4, 0), (-5.6, 4.4, 0), (-5.6, 2.6, 0), (-3.3, 3.5, 0)]
  dets = {}
  for cam in (0, 1):
    pts = [_pix(cal.cameras[cam], P) for P in corners]
    if all(p is not None and cal.cameras[cam].to_virtual(*p) is not None for p in pts):
      dets[cam] = ("car", 0.9, [float(p[0]) for p in pts], [float(p[1]) for p in pts], [1.0] * 5)
  assert dets
  return dets


def beside(c, mid, dets=None):
  dets = dets or car_beside_left()
  return [dets[c[1]]] if c[0] == "left" and c[1] in dets else []


def warmed_real_daemon(which):
  d = real_daemon(which)
  prime_bias(d, end_ns=T0 - 10 * MS)
  t = feed_stream(d, T0, T0 + 3000 * MS, dets=beside)
  assert zone(d.build(t), "left") == ("occupied", "none") and zone(d.build(t), "right")[0] == "free"
  return d, t


# ================================================================ 1: non-finite / absurd values never reach a core
@pytest.mark.parametrize("which", CORES)
@pytest.mark.parametrize("field,value", [("yaw_rate", float("nan")), ("yaw_rate", float("inf")), ("yaw_rate", 50.0)])
def test_nonfinite_or_absurd_car_state_is_refused_and_never_fabricates_occupied(which, field, value):
  # before: yawRate NaN / inf with the NATIVE core gave tracks at (nan, nan) and BOTH zones occupied with p = 1.0, coreErrors 0
  d, t = warmed_real_daemon(which)
  t = feed_stream(d, t, t + 2000 * MS, dets=beside, **{field: value})
  m = d.build(t)
  assert d.counters.ego_refused > 0 and d.counters.core_errors == 0
  assert zone(m, "left")[0] == "unknown" and zone(m, "right")[0] == "unknown"       # no usable ego: unknown, never occupied / free
  assert all(math.isfinite(x) for tr in m.podTracks.tracks for x in (tr.x, tr.y, tr.heading, *tr.covariance))
  assert m.podTracks.health.egoRefused == d.counters.ego_refused


def test_absurd_speed_is_refused():
  d = new_daemon()
  for v in (float("nan"), float("inf"), -float("inf"), 100.5, -1e9):
    d.on_car_state(car_msg(T0, v=v), T0)
  assert d.ego == [] and d.car_ns is None and d.counters.ego_refused == 5
  d.on_car_state(car_msg(T0, v=99.0, yaw_rate=9.9), T0)                    # the stated bounds: |vEgo| <= 100 m/s, |yawRate| <= 10 rad/s
  assert len(d.ego) == 1


def test_nonfinite_or_absurd_gyroscope_is_refused():
  d = new_daemon()
  for v in ((float("nan"), 0, 0), (0, float("inf"), 0), (0, 0, 36.0)):
    d.on_gyro(gyro_msg(*v, t_ns=T0), T0)
  assert d.gyro_ns is None and d.counters.ego_refused == 3


def _bad_cov(kind):
  """-> (cov 3x3, point_cov 4x4) of a published track: the 1e18 / indefinite covariance a rectangle filter started from a singular fit had
  (finite, so the finiteness check passed it and the zone code then read a car in the zone as absent), and other invalid ones."""
  cov, pcov = np.eye(3), np.eye(4)
  if kind == "cov_indefinite_huge":
    cov = np.array([[1.4e18, 1.4e18 + 1e3, 0.0], [1.4e18 + 1e3, 1.4e18, 0.0], [0.0, 0.0, 6.25]])
  elif kind == "cov_negative_eig":
    cov = np.diag([1.0, -0.5, 0.01])
  elif kind == "cov_huge_pd":
    cov = np.diag([1.4e18, 1.4e18, 6.25])
  elif kind == "cov_pos_var_over_bound":
    cov = np.diag([200.0 ** 2 * 1.01, 1.0, 0.01])
  elif kind == "cov_asymmetric":
    cov = np.array([[1.0, 0.5, 0.0], [-0.5, 1.0, 0.0], [0.0, 0.0, 0.01]])
  elif kind == "point_cov_negative_eig":
    pcov = np.diag([1.0, 1.0, -1.0, 1.0])
  elif kind == "point_cov_huge":
    pcov = np.diag([1e9, 1.0, 1.0, 1.0])
  return cov, pcov


BAD_COV = ["cov_indefinite_huge", "cov_negative_eig", "cov_huge_pd", "cov_pos_var_over_bound", "cov_asymmetric", "point_cov_negative_eig",
           "point_cov_huge"]


@pytest.mark.parametrize("bad", ["track_nan", "track_inf_cov", "zone_p_high", "zone_p_nan", "exist_high", "lane_nan", *BAD_COV])
def test_a_core_output_with_nonfinite_or_out_of_range_values_is_never_published(bad):
  # before: whatever the core returned was published (tracks at NaN, a zone probability of 1.5; a track covariance of 1.4e18 or one that
  # is not positive semi-definite: finite, so it passed)
  from openpilot.starpilot.sidepod.track.types import TrackOut

  class BadCore(FakeCore):
    broken = False

    def step(self, t, meas, ego):
      out = super().step(t, meas, ego)
      if BadCore.broken:
        cov3, p = _bad_cov(bad)
        nan, p = float("nan"), (np.full((4, 4), math.inf) if bad == "track_inf_cov" else p)
        tr = TrackOut(1, 0, {0: 1.0}, "confirmed", 1.5 if bad == "exist_high" else 0.9, nan if bad == "track_nan" else 1.0, 3.0, 0.0, 4.0, 1.8,
                      0.0, cov3, np.ones(4), p, (1.0, 3.0), True, False, True, False, (), 5, 5, 0, 5,
                      None)
        out.tracks = [tr]
        if bad == "zone_p_high":
          out.zones["left"] = SideZoneOut("left", "occupied", 1.5, True, (1,), None, "lane", False)
        if bad == "zone_p_nan":
          out.zones["right"] = SideZoneOut("right", "free", float("nan"), False, (), None, "lane", False)
        if bad == "lane_nan":
          out.lanes[0].y = np.full(len(out.lanes[0].y), float("nan"))
      return out

  d = new_daemon(core_factory=lambda cfg, cal, w=None: (BadCore(cfg, cal), "python"))
  t = feed_stream(d, T0, T0 + 1500 * MS, dets=lambda c, mid: [car_det()])
  assert zone(d.build(t), "left")[0] == "free"
  first_core = d.core
  BadCore.broken = True
  try:
    t = feed_stream(d, t, t + 400 * MS, dets=lambda c, mid: [car_det()])
    m = d.build(t)
    assert zone(m, "left") == ("unknown", "fault") and zone(m, "right") == ("unknown", "fault")
    assert len(m.podTracks.tracks) == 0 and m.podTracks.health.coreErrors >= 1 and not m.valid
    assert d.core is not first_core                                                   # the core was reset (a new one is built)
  finally:
    BadCore.broken = False
  t = feed_stream(d, t, t + 3000 * MS, dets=lambda c, mid: [car_det()])           # a healthy core again: warm-up, then free
  m = d.build(t)
  assert zone(m, "left")[0] == "free" and m.valid


def test_native_binding_refuses_nonfinite_inputs():
  if not native_available():
    pytest.skip("libpodtrack.so not built")
  from openpilot.starpilot.sidepod.track import CameraFrame, Detection, LaneLine, Measurements, TrackerConfig
  from openpilot.starpilot.sidepod.track.native import NativePodTracker
  cal = example_calibration("LSER")
  core = NativePodTracker(TrackerConfig(), list(cal.calibs("left").values()))
  det = Detection(0, 0.9, np.array([[100.0 + 10 * i, 100.0, 1.0] for i in range(5)]))
  ok = Measurements([CameraFrame("l0", 10.0, [det], [])])
  ego = [EgoSample(10.0, 5.0, 0.0)]
  core.step(10.1, ok, ego)                                                             # sane input passes
  nan = float("nan")
  nan_det = Detection(0, 0.9, np.array([[nan, 100.0, 1.0]] * 5))
  cases = [(10.2, ok, [EgoSample(10.2, 5.0, nan)]), (10.2, ok, [EgoSample(10.2, math.inf, 0.0)]), (nan, ok, ego),
           (10.2, Measurements([CameraFrame("l0", nan, [det], [])]), ego), (10.2, Measurements([CameraFrame("l0", 10.2, [nan_det], [])]), ego),
           (10.2, Measurements([CameraFrame("l0", 10.2, [det], [LaneLine(0, 0.9, np.array([[1.0, nan], [2.0, 3.0]]))])]), ego),
           (10.2, Measurements([CameraFrame("l0", 10.2, [det], [], gravity_cam=np.array([nan, 0.0, 1.0]))]), ego)]
  for t, meas, e in cases:
    with pytest.raises(ValueError, match="non-finite"):
      core.step(t, meas, e)


# ================================================================ 2: nothing a message or a file contains can crash the daemon
def raw_link(**changes):
  m = link_msg([dict(serial="LSER"), dict(serial="RSER")])
  for k, v in changes.items():
    setattr(m.podLinkState.pods[0], k, v)
  return messaging.log_from_bytes(m.to_bytes())


def test_unknown_enum_values_on_the_wire_do_not_crash_the_handlers():
  # before: str() of an enum value the schema does not know raises 'Member was null' in on_link_state, _accept and on_imu (main loop crash)
  d = new_daemon()
  bad_link = raw_link(state=200)
  with pytest.raises(RuntimeError):
    str(bad_link.podLinkState.pods[0].state)                               # the premise: this really raises on this build
  d.dispatch("podLinkState", bad_link, T0)
  assert d.link["LSER"]["state"] == podtrackd.STATE_FAULT and d.counters.malformed >= 1      # that pod reads faulted, the other is fine
  d.dispatch("podLinkState", link_msg([dict(serial="LSER"), dict(serial="RSER")]), T0)
  before = d.counters.malformed
  for field, value in (("side", 9), ("syncState", 9)):
    m = det_msg("left", 0, 1, T0, [car_det()])
    setattr(m.podDetections, field, value)
    d.dispatch("podDetections", messaging.log_from_bytes(m.to_bytes()), T0)
  m = det_msg("left", 0, 2, T0, [car_det()])
  m.podDetections.detections[0].cls = 99
  d.dispatch("podDetections", messaging.log_from_bytes(m.to_bytes()), T0)          # accepted; the unknown class is found when the frame is built
  m = lane_msg("left", 0, 3, T0, [(0, 0.9, [1.0, 2.0], [1.0, 2.0])])
  m.podLanes.side = 9
  d.dispatch("podLanes", messaging.log_from_bytes(m.to_bytes()), T0)
  m = imu_msg("left", [T0], [(0.0, 0.0, 9.8)])
  m.podImu.side = 9
  d.dispatch("podImu", messaging.log_from_bytes(m.to_bytes()), T0)
  m = imu_msg("left", [T0], [(0.0, 0.0, 9.8)])
  m.podImu.syncState = 9
  d.dispatch("podImu", messaging.log_from_bytes(m.to_bytes()), T0)
  e = messaging.new_message("extrinsicsCalibration")
  e.extrinsicsCalibration.calStatus = 9
  d.dispatch("extrinsicsCalibration", messaging.log_from_bytes(e.to_bytes()), T0)
  assert d.counters.malformed >= before + 5                                           # all counted, none raised
  d.build(T0)


def test_an_unknown_class_or_line_kind_drops_the_frame_as_malformed_not_as_a_car():
  d = new_daemon()
  d.on_link_state(link_msg([dict(serial="LSER"), dict(serial="RSER")]), T0)
  m = det_msg("left", 0, 1, T0, [car_det()])
  m.podDetections.detections[0].cls = 99
  d.on_detections(messaging.log_from_bytes(m.to_bytes()), T0)
  # restated for POD_TRACKER_TIMING.md A.3: every window closes on the clock, so ticks 200 ms apart without the worker in between are
  # a stalled loop and the oldest cycle (this frame's) would be dropped as overload; the worker runs after each tick
  d.tick(T0 + 200 * MS)
  while d.process_one():
    pass
  d.tick(T0 + 400 * MS)
  while d.process_one():
    pass
  assert d.counters.malformed >= 1 and d.counters.used == 0


def test_a_handler_that_raises_is_counted_and_the_loop_continues(monkeypatch):
  d = new_daemon()
  t = feed_stream(d, T0, T0 + 1500 * MS, dets=lambda c, mid: [car_det()])
  assert zone(d.build(t), "left")[0] == "free"
  monkeypatch.setattr(d, "on_gyro", lambda msg, now: (_ for _ in ()).throw(KeyError("boom")))
  n = d.counters.malformed
  d.dispatch("gyroscope", gyro_msg(0, 0, 0, t_ns=t), t)
  m = d.build(t + 10 * MS)
  assert d.counters.malformed == n + 1 and m.podTracks.health.malformedItems == n + 1
  assert zone(m, "left") == ("unknown", "fault") and zone(m, "right") == ("unknown", "fault") and not m.valid    # affected sides unknown for that cycle
  monkeypatch.undo()
  t = feed_stream(d, t, t + 1500 * MS, dets=lambda c, mid: [car_det()])
  assert zone(d.build(t), "left")[0] == "free" and d.build(t).valid                  # and it recovers


def test_build_safe_never_raises(monkeypatch):
  d = new_daemon()
  monkeypatch.setattr(d, "build", lambda now, msg=None: (_ for _ in ()).throw(RuntimeError("boom")))
  m = d.build_safe(T0)
  assert zone(m, "left") == ("unknown", "fault") and zone(m, "right") == ("unknown", "fault") and not m.valid


def write_cal(tmp_path, name, raw):
  (tmp_path / name).write_bytes(raw if isinstance(raw, bytes) else raw.encode())


def hostile_files():
  doc = example_document("LSER", provenance="measured")
  bigint = json.dumps(doc).replace('"fx": 543.0', '"fx": 1' + "0" * 400, 1)
  return {"bigint.json": bigint, "deep.json": "[" * 30000 + "]" * 30000, "deepdict.json": '{"a":' * 40 + "1" + "}" * 40,
          "huge.json": " " * 70000 + json.dumps(doc), "utf8.json": b"\xff\xfe\x00bad", "nan.json": json.dumps(doc).replace("543.0", "NaN", 1),
          "empty.json": "", "string.json": '"x"', "bigexp.json": json.dumps(doc).replace("543.0", "1e999", 1)}


@pytest.mark.parametrize("name", sorted(hostile_files()))
def test_hostile_calibration_file_is_no_calibration_and_never_crashes_the_daemon(tmp_path, name):
  # before: an integer field with 400 digits (OverflowError) or a 30,000-deep array (RecursionError) crashed load, the constructor
  # and the 1 s reload: crash loop
  write_cal(tmp_path, name, hostile_files()[name])
  assert calibration.load(name, "LSER", str(tmp_path)) is None
  pr = Preferences(enabled=True, pods=(("LSER", PodEntry("left", name)), ("RSER", PodEntry("right", name))))
  d = podtrackd.PodTrackDaemon(pr, directory=str(tmp_path), core_factory=fake_factory())      # the constructor cannot raise
  d.reload_calibrations()
  d.on_link_state(link_msg([dict(serial="LSER"), dict(serial="RSER")]), T0)
  m = d.build(T0)
  assert zone(m, "left") == ("unknown", "uncalibrated") and zone(m, "right") == ("unknown", "uncalibrated")


def test_a_loader_or_preferences_that_raise_cannot_crash_the_constructor_or_the_reload():
  def boom(name, serial):
    raise OverflowError("boom")
  d = podtrackd.PodTrackDaemon(prefs(), boom, core_factory=fake_factory())
  d.on_link_state(link_msg([dict(serial="LSER"), dict(serial="RSER")]), T0)
  assert zone(d.build(T0), "left") == ("unknown", "uncalibrated")

  class BadPrefs:
    @property
    def pods(self):
      raise RuntimeError("boom")

  d2 = podtrackd.PodTrackDaemon(BadPrefs(), core_factory=fake_factory())
  assert d2.cals == {}
  d.poll_preferences(lambda: (_ for _ in ()).throw(RuntimeError("preferences unreadable")))        # the poll survives, counts, keeps the configuration
  assert d.counters.malformed == 1


def test_calibration_depth_and_size_caps(tmp_path):
  doc = example_document("LSER", provenance="measured")
  write_cal(tmp_path, "ok.json", json.dumps(doc))
  assert calibration.load("ok.json", "LSER", str(tmp_path)) is not None
  assert calibration._depth_ok(b'{"s": "[[[[[[[[[[[[[[[[[[[[[[[[ \\" ]]]]", "a": [1]}') and not calibration._depth_ok(b"[" * 17)


# ================================================================ 3: values outside their defined ranges make the item malformed
KP = ([700.0, 760.0, 760.0, 700.0, 730.0], [500.0, 500.0, 440.0, 440.0, 470.0], [1.0] * 5)


@pytest.mark.parametrize("score,kx,ky,vis", [
  (-5.0, KP[0], KP[1], KP[2]), (1.5, KP[0], KP[1], KP[2]), (float("nan"), KP[0], KP[1], KP[2]), (0.9, KP[0], KP[1], [1e30] * 5),
  (0.9, KP[0], KP[1], [-0.1] * 5), (0.9, [1e9] * 5, KP[1], KP[2]), (0.9, KP[0], [float("nan")] * 5, KP[2]), (0.9, [-700.0] * 5, KP[1], KP[2])])
def test_out_of_range_detection_values_are_malformed(score, kx, ky, vis):
  m = example_calibration("LSER").cameras[1]
  assert m.convert_detection(0, score, kx, ky, vis) is None and m.stats.malformed == 1 and m.stats.detections_dropped == 0
  assert m.convert_detection(0, 0.9, *KP) is not None and m.stats.malformed == 1


@pytest.mark.parametrize("score,xs,ys", [(-1.0, [600, 700], [500, 500]), (2.0, [600, 700], [500, 500]), (0.9, [1e9, 700], [500, 500]),
                                         (0.9, [600, 700], [float("inf"), 500]), (0.9, [600.0] * 1025, [500.0] * 1025)])
def test_out_of_range_line_values_are_malformed(score, xs, ys):
  m = example_calibration("LSER").cameras[1]
  assert m.convert_line(0, score, xs, ys) == [] and m.stats.malformed == 1


def test_too_many_detections_make_the_frame_malformed():
  d = new_daemon()
  d.on_link_state(link_msg([dict(serial="LSER"), dict(serial="RSER")]), T0)
  d.on_detections(det_msg("left", 0, 1, T0, [car_det()] * (calibration.MAX_DETECTIONS + 1)), T0)
  # restated for POD_TRACKER_TIMING.md A.3 (was tick(T0 + 400 ms), then + 600 ms): the frame's window closes at T0 + 200 ms; a first
  # tick 400 ms later closes three windows at once (a stalled loop) and the oldest, this frame's, would be dropped as overload
  d.tick(T0 + 200 * MS)
  while d.process_one():
    pass
  d.tick(T0 + 400 * MS)
  while d.process_one():
    pass
  assert d.counters.malformed >= 1 and d.counters.used == 0


@pytest.mark.parametrize("which", CORES)
def test_a_negative_score_cannot_turn_an_occupied_zone_free(which):
  # before: score -5 on the same detection turned the occupied zone 'free' on both cores
  d, t = warmed_real_daemon(which)
  bad = {k: ("car", -5.0, *v[2:]) for k, v in car_beside_left().items()}
  t = feed_stream(d, t, t + 1500 * MS, dets=lambda c, mid: beside(c, mid, bad))
  m = d.build(t)
  assert zone(m, "left")[0] == "unknown" and d.counters.malformed > 0 and m.podTracks.health.malformedItems > 0


def test_a_modelv2_with_bad_lane_values_is_dropped_and_counted():
  d = new_daemon()
  mm = messaging.new_message("modelV2")
  for ln in mm.modelV2.init("laneLines", 4):
    ln.x, ln.y = [float(i) for i in range(33)], [float("nan")] * 33
  mm.modelV2.laneLineProbs, mm.modelV2.laneLineStds = [0.9] * 4, [0.1] * 4
  mm.logMonoTime = T0
  d.on_model(mm)
  assert d.model is None and d.counters.malformed == 1
  for ln in mm.modelV2.laneLines:
    ln.y = [1.0] * 33
  mm.modelV2.laneLineProbs = [0.9, 0.9, 0.9, 7.0]
  d.on_model(mm)
  assert d.model is None and d.counters.malformed == 2
  mm.modelV2.laneLineProbs = [0.9] * 4
  d.on_model(mm)
  assert d.model is not None and d.counters.malformed == 2


@pytest.mark.parametrize("which", CORES)
def test_nan_model_lanes_do_not_fabricate_zones(which):
  d, t = warmed_real_daemon(which)
  mm = messaging.new_message("modelV2")
  for ln in mm.modelV2.init("laneLines", 4):
    ln.x, ln.y = [float(i) for i in range(33)], [float("nan")] * 33
  mm.modelV2.laneLineProbs, mm.modelV2.laneLineStds = [0.9] * 4, [0.1] * 4

  def tick(tt):
    mm.logMonoTime = tt
    d.on_model(mm)
  t = feed_stream(d, t, t + 1500 * MS, dets=beside, on_tick=tick)
  m = d.build(t)
  assert zone(m, "left") == ("occupied", "none") and zone(m, "right")[0] == "free" and d.counters.core_errors == 0


# ================================================================ 4: gyro trust
def test_a_gyroscope_without_a_bias_estimate_is_not_trusted():
  # before: after a restart while driving the gyro was trusted with bias 0: a 0.10 rad/s offset went into the core as a turn
  d = new_daemon()
  t = T0
  for _ in range(300):
    d.on_gyro(gyro_msg(0.0, 0.0, -0.10, t), t)                         # the gyro reads 0.10 rad/s left; the car says it drives straight
    d.on_car_state(car_msg(t, v=20.0, yaw_rate=0.002), t)
    t += 10 * MS
  assert d.bias is None and d.ego[-1].yaw_rate == pytest.approx(0.002)
  assert d.build(t).podTracks.health.yawSource == podtrackd.YAW_CAR


def run_standstill(d, t, seconds, gyro_yaw, car_yaw=0.0, standstill=True):
  end = t + int(seconds * 1e9)
  next_g = t
  while t < end:
    if t >= next_g:
      d.on_gyro(gyro_msg(0.0, 0.0, -gyro_yaw, t), t)
      next_g += 9_615_385
    if t % (10 * MS) == 0:
      d.on_car_state(car_msg(t, v=0.0, yaw_rate=car_yaw, standstill=standstill), t)
    t += MS
  return t


def test_slow_rotation_at_standstill_is_not_absorbed_into_the_bias():
  # before: 0.045 rad/s for 60 s (ferry, turntable) was absorbed up to the 0.02 clamp and the gyro stayed trusted
  d = new_daemon()
  t = run_standstill(d, T0 - 5_000_000_000, 3.0, 0.0)                    # a good bias window (bias ~ 0)
  assert d.gyro_trusted and abs(d.bias) < 1e-4
  t = run_standstill(d, T0, 60.0, 0.045)
  assert not d.gyro_trusted and abs(d.bias) <= 0.005          # stopped at the drift envelope (3 mrad/s + 1.5 mrad/s per minute), not at the 0.02 clamp
  t = run_standstill(d, t, 1.0, 0.045)
  d.on_car_state(car_msg(t, v=10.0, yaw_rate=0.01), t)
  assert d.ego[-1].yaw_rate == pytest.approx(0.01) and d.build(t).podTracks.health.yawSource == podtrackd.YAW_CAR


def test_a_running_bias_that_reaches_the_clamp_makes_the_gyro_untrusted():
  d = new_daemon()
  run_standstill(d, T0 - 5_000_000_000, 3.0, 0.019)
  assert d.gyro_trusted
  run_standstill(d, T0, 30.0, 0.030)                                    # pushes past the clamp (and the drift envelope)
  assert not d.gyro_trusted and abs(d.bias) <= podtrackd.BIAS_MAX + 1e-9


def test_standstill_samples_while_the_car_reports_turning_are_not_bias():
  d = new_daemon()
  t = run_standstill(d, T0, 10.0, 0.01, car_yaw=0.05)                    # the car's own yaw rate says it rotates: not a standstill window
  assert d.bias is None and not d.gyro_trusted
  t = run_standstill(d, t, 3.0, 0.01, car_yaw=0.0)
  assert d.bias == pytest.approx(0.01, abs=1e-6) and d.gyro_trusted


def test_trust_returns_only_through_a_consistent_standstill_window():
  d = new_daemon()
  t = run_standstill(d, T0 - 5_000_000_000, 3.0, 0.0)
  t = run_standstill(d, T0, 30.0, 0.045)
  assert not d.gyro_trusted
  t = run_standstill(d, t, 1.5, 0.0)                                     # fewer than BIAS_N consistent samples: still untrusted
  assert not d.gyro_trusted
  t = run_standstill(d, t, 3.0, 0.0)                                     # a full window within the envelope of the last accepted one
  assert d.gyro_trusted and abs(d.bias) < 1e-3
  t = run_standstill(d, t, 5.0, 0.015)                                   # 0.015 away: absorbed only up to the envelope, then no trust
  assert not d.gyro_trusted and abs(d.bias) < 0.005


# ================================================================ 5: the `valid` flag of podTracks
def test_podtracks_valid_means_the_daemon_is_healthy_not_that_zones_are_known():
  # before: valid was never set (always False)
  d = new_daemon()
  t = feed_stream(d, T0, T0 + 1500 * MS, dets=lambda c, mid: [car_det()])
  m = d.build(t)
  assert zone(m, "left")[0] == "free" and m.valid
  m = d.build(t + 5_000 * MS)                                            # nothing arrives any more: sides unknown (stale), the daemon is fine
  assert zone(m, "left")[0] == "unknown" and m.valid
  d.faulted = True                                                       # the last cycle failed
  assert not d.build(t).valid
  d.faulted = False
  d.worker = type("Dead", (), {"is_alive": lambda self: False})()
  assert not d.build(t).valid


def test_the_lane_change_hook_does_not_read_the_valid_flag():
  # modeld lists podTracks in ignore_valid (own freshness test) and blindspot.py reads zone states only: setting `valid` changes nothing there
  for valid in (False, True):
    m = messaging.new_message("podTracks")
    m.valid = valid
    m.podTracks.left.state, m.podTracks.left.calibrationMeasured = "occupied", True
    m.podTracks.right.reason = "disconnected"                             # no pod on the right
    assert blindspot.pod_zone_blocks(m.podTracks, 1_000_000, 1_000_000) == (True, False)


# ================================================================ 6: the serial of the frame must be the one configured for the side
def test_a_frame_from_another_pods_slot_is_refused_and_counted():
  # before: the side came from the message and `pod` was never compared with the serial of that side's calibration
  d = new_daemon()
  d.on_link_state(link_msg([dict(serial="LSER"), dict(serial="RSER")]), T0)
  ok = det_msg("left", 0, 1, T0, [car_det()])
  d.on_detections(ok, T0)
  assert len(d.pending) == 1 and d.counters.refused_uncalibrated == 0
  swapped = det_msg("left", 0, 2, T0, [car_det()])
  swapped.podDetections.pod = 1                                          # slot 1 is RSER: its frame claims to be the left pod
  d.on_detections(swapped, T0)
  assert len(d.pending) == 1 and d.counters.refused_uncalibrated == 1
  unknown_slot = det_msg("left", 0, 3, T0, [car_det()])
  unknown_slot.podDetections.pod = 5                                     # a slot podLinkState does not list proves nothing
  d.on_detections(unknown_slot, T0)
  assert len(d.pending) == 1 and d.counters.refused_uncalibrated == 2
  d.on_link_state(link_msg([dict(serial="RSER"), dict(serial="LSER")]), T0 + MS)    # slots exchanged: now slot 1 is the left pod
  d.on_detections(swapped, T0 + MS)
  assert len(d.pending) == 2


# ================================================================ 7: the declared field of view is the measurable one
def views_of(model, name="l0"):
  c = model.calib(name)
  return CamView.at_cycle_end(c.K, c.T_cam_to_vehicle, np.eye(3), c.plane_h, c.width, c.height, c.ego_mask_row), c


def test_the_cores_fov_margins_are_the_ones_the_adapter_assumes():
  K = np.array([[1.0, 0, 0], [0, 1.0, 0], [0, 0, 1.0]])           # camera frame = vehicle frame, ground point (x, y) projects to (x, y) at Z = 1
  v = CamView(K, np.eye(3), np.zeros(3), 1.0, 1280, 720, None)
  fov = make_fov_fn([v])
  mx, mb = calibration.FOV_MARGIN_X, calibration.FOV_MARGIN_BOTTOM
  assert fov((-mx + 0.5, 10.0)) and not fov((-mx - 0.5, 10.0)) and fov((1280 + mx - 0.5, 10.0)) and not fov((1280 + mx + 0.5, 10.0))
  assert fov((10.0, 0.5)) and not fov((10.0, -0.5)) and fov((10.0, 720 + mb - 0.5)) and not fov((10.0, 720 + mb + 0.5))


@pytest.mark.parametrize("cam", [0, 1])
def test_a_ground_point_beyond_maxfielddeg_is_out_of_view_for_the_core(cam):
  # before: the corners of the virtual image (6.4 %, plus the core's 100 / 40 px margins) lay beyond maxFieldDeg = 50, where points are
  # dropped, yet counted as in view: a car sitting there decayed as 'looked at and not seen' (the zone could read free)
  cal = example_calibration("LSER")
  m = cal.cameras[cam]
  v, c = views_of(m, f"l{cam}")
  fov = make_fov_fn([v])
  limit = m.lens.max_field_deg
  worst, n_in, n_out = 0.0, 0, 0
  for x in np.arange(-12.0, 20.0, 0.1):
    for y in np.arange(0.6, 14.0, 0.1):
      p = (float(x), float(y))
      if not fov(p):
        n_out += 1
        continue
      n_in += 1
      P = v.to_cam(p)
      worst = max(worst, math.degrees(math.atan2(math.hypot(P[0], P[1]), P[2])))
  assert n_in > 500 and n_out > 500
  assert worst <= limit + 0.01, f"a point {worst:.2f} deg off axis counts as in view (limit {limit})"


def test_a_car_in_the_corner_of_the_old_virtual_image_is_out_of_view():
  # centre of a car at the old corner: 51-52 degrees off the axis of camera 0, in the old virtual image (f = 537) and so in the old fov test
  cal = example_calibration("LSER")
  v, _ = views_of(cal.cameras[0], "l0")
  fov = make_fov_fn([v])
  for p in ((2.5, 3.0), (2.5, 3.5), (2.5, 3.75), (2.4, 4.2)):
    P = v.to_cam(p)
    assert math.degrees(math.atan2(math.hypot(P[0], P[1]), P[2])) > cal.cameras[0].lens.max_field_deg      # no measurement can arrive there
    assert not fov(p)
  m = cal.cameras[0]
  assert m.effective_hfov_deg < m.hfov_deg and m.virtual_f > (m.width / 2) / math.tan(math.radians(m.hfov_deg) / 2)


def test_the_virtual_image_still_covers_the_calibrated_pixels_it_accepts():
  m = example_calibration("LSER").cameras[1]
  for u, v in ((640, 360), (800, 330), (500, 400), (640, 200)):
    p = m.to_virtual(u, v)
    assert p is not None and np.allclose(m.from_virtual(*p), (u, v), atol=1e-6)


def test_valid_covariance_accepts_what_a_healthy_filter_publishes_and_refuses_the_rest():
  ok = podtrackd.valid_covariance
  assert ok(np.eye(3)) and ok(np.zeros((3, 3))) and ok(np.pad(np.eye(2) * 0.25, ((0, 1), (0, 1))))      # a point track: zero heading row
  assert ok(np.diag([200.0 ** 2, 200.0 ** 2, 1.0]))                                                       # exactly the bound
  assert ok(np.array([[1.0, 1.0], [1.0, 1.0 - 1e-12]]))                                                   # rank-one up to rounding: PSD within tolerance
  assert ok(np.array([[1e4, 1e4 - 1e-9], [1e4 - 1e-9, 1e4]]))                                             # singular, rounding-sized negative eigenvalue
  assert not ok(np.diag([200.0 ** 2 * (1 + 1e-9), 1.0]))                                                  # just over the bound
  assert not ok(np.array([[1.0, 2.0], [2.0, 1.0]]))                                                       # indefinite (eigenvalues 3, -1)
  assert not ok(np.array([[1.0, 0.0], [1e-3, 1.0]]))                                                      # asymmetric
  assert not ok(np.full((2, 2), np.nan)) and not ok(np.eye(3)[:2]) and not ok(np.ones(3)) and not ok(np.eye(1))
