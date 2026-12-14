"""Findings of the independent safety review of podtrackd, one test (or more) each.  Each test says what the code did before.
Rule: occupied may block a lane change; free / unknown never permit one; stale or untrusted data is unknown, never a held free."""
# ruff: noqa: C408
import threading
import time

import numpy as np
import pytest

from openpilot.cereal import messaging
from openpilot.starpilot.sidepod import calibration, podtrackd
from openpilot.starpilot.sidepod.preferences import PodEntry, Preferences
from openpilot.starpilot.sidepod.tests.test_podtrackd_ego_gravity import drive_gyro
from openpilot.starpilot.sidepod.tests.test_podtrackd_util import (MS, T0, FakeCore, car_det, car_msg, det_msg, example_document, fake_factory,
                                                                   feed_stream, gyro_msg, lane_msg, link_msg, new_daemon, prefs, zone)

OFF = 5_000_000_000      # CLOCK_BOOTTIME - CLOCK_MONOTONIC of the tests: the cereal Python clock is 5 s behind the boot clock
DET = lambda c, mid: [car_det()]   # noqa: E731


def docs():
  return {"LSER.json": example_document("LSER", "left", "measured"), "RSER.json": example_document("RSER", "right", "measured")}


def doc_loader(documents):
  def load(name, serial):
    doc = documents.get(name)
    return None if doc is None else calibration.parse({**doc, "serial": serial})
  return load


def daemon_with(documents, prefs_=None, **kw):
  d = new_daemon(prefs=prefs_ or prefs(), **kw)
  d.load_calibration = doc_loader(documents)
  d.set_preferences(d.prefs)
  return d


def warm(d, t0=T0, seconds=1.5, **kw):
  return feed_stream(d, t0, t0 + int(seconds * 1e9), dets=DET, **kw)


def model_msg(t_ns):
  m = messaging.new_message("modelV2")
  m.logMonoTime = t_ns
  for ln in m.modelV2.init("laneLines", 4):
    ln.x, ln.y = [0.0, 10.0], [1.0, 1.0]
  m.modelV2.laneLineProbs, m.modelV2.laneLineStds = [0.5] * 4, [0.1] * 4
  return m


# ================================================================ C1: the core follows the calibrations and the sides
def l0_extrinsics(core):
  return next(c.T_cam_to_vehicle for c in core.calibs if c.name == "l0")


def test_core_is_never_rebuilt_a_big_calibration_file_edit_is_a_reseat():
  # H4: the old behaviour (`_drop_core` on any change) is gone: ONE core, the edited camera is told `reseat`, the side is unknown until it re-proved itself
  FakeCore.instances.clear()
  documents = docs()
  d = daemon_with(documents)
  t = warm(d)
  assert zone(d.build(t), "left")[0] == "free" and len(FakeCore.instances) == 1
  old = l0_extrinsics(FakeCore.instances[0])
  d.reload_calibrations()                                   # nothing changed: nothing told to the core
  n_calls = len(FakeCore.instances[0].cal_calls)
  assert d.core is FakeCore.instances[0] and d.gen == 0
  documents["LSER.json"]["cameras"][0]["extrinsics"]["yawDeg"] = 52.0
  d.reload_calibrations()
  assert d.core is FakeCore.instances[0] and d.ready_since["left"] is None
  assert zone(d.build(t), "left")[0] == "unknown"             # no free from the old geometry for even one publish
  t = feed_stream(d, t, t + 300 * MS, dets=DET)
  core = FakeCore.instances[0]
  assert len(FakeCore.instances) == 1 and core.cal_calls[n_calls:] == [("set", "l0", "reseat")] and not np.allclose(l0_extrinsics(core), old)
  assert zone(d.build(t), "left")[0] == "unknown"             # warming up again
  t = feed_stream(d, t, t + 1200 * MS, dets=DET)
  assert zone(d.build(t), "left")[0] == "free" and d.gen == 0


def test_the_preferences_naming_another_file_or_serial_never_rebuild_the_core():
  FakeCore.instances.clear()
  documents = {**docs(), "other.json": example_document("L2SER", "left", "measured")}
  documents["other.json"]["cameras"][1]["extrinsics"]["yawDeg"] = 140.0
  d = daemon_with(documents)
  t = warm(d)
  assert len(FakeCore.instances) == 1
  same = Preferences(enabled=True, pods=tuple(sorted(d.prefs.pods)))
  d.set_preferences(same)
  assert d.core is FakeCore.instances[0]                      # identical effective configuration: kept
  d.set_preferences(Preferences(enabled=True, pods=(("L2SER", PodEntry("left", "other.json")), ("RSER", PodEntry("right", "RSER.json")))))
  assert d.core is FakeCore.instances[0] and zone(d.build(t), "left")[1] != "none"
  d.on_link_state(link_msg([dict(serial="L2SER"), dict(serial="RSER")]), t)
  t = feed_stream(d, t, t + 300 * MS, dets=DET, link_pods=[dict(serial="L2SER"), dict(serial="RSER")])
  assert len(FakeCore.instances) == 1
  assert ("set", "l1", "reseat") in FakeCore.instances[0].cal_calls[4:]      # the other serial's other mounting of camera 1: a re-seat, in the same core


def test_swapping_the_pods_between_the_sides_cannot_keep_the_old_geometry():
  FakeCore.instances.clear()
  d = daemon_with(docs())
  t = warm(d)
  swapped = Preferences(enabled=True, pods=(("LSER", PodEntry("right", "LSER.json")), ("RSER", PodEntry("left", "RSER.json"))))
  d.set_preferences(swapped)
  assert d.core is FakeCore.instances[0]
  m = d.build(t)
  assert zone(m, "left") == ("unknown", "uncalibrated") and zone(m, "right") == ("unknown", "uncalibrated")   # left geometry under right
  assert m.podTracks.health.rejectedCalibrationMask == 0b11


def test_a_result_computed_while_a_newer_calibration_arrived_is_published():
  # H4 (hand-over 4.3, point 4): a calibration never clears the output; the result of the cycle in flight is valid for its own cycle
  documents = docs()
  d = daemon_with(documents)
  release = threading.Event()
  cores = []

  class Slow(FakeCore):
    def step(self, t, meas, ego):
      release.wait(5.0)
      return super().step(t, meas, ego)

  def make(config, calibs, which=None):
    cores.append(Slow(config, calibs))
    return cores[-1], "python"
  d.make_core = make
  t = feed_stream(d, T0, T0 + 400 * MS, dets=DET, process=False)
  th = threading.Thread(target=d.process_one)
  th.start()
  time.sleep(0.2)
  documents["LSER.json"]["cameras"][0]["extrinsics"]["yawDeg"] = 52.0
  d.reload_calibrations()
  release.set()
  th.join(5.0)
  assert d.output is not None and d.counters.cycles == 1 and d.gen == 0
  assert zone(d.build(t), "left")[0] == "unknown"            # but the re-seated side never reads free from the result of the old seat
  while d.process_one():
    pass
  assert ("set", "l0", "reseat") in cores[0].cal_calls                      # applied before the next step


# ================================================================ M1: nothing dies silently
def test_malformed_detection_drops_the_frame_and_the_daemon_keeps_running():
  # before: 5 kpX and 4 kpY raised ValueError (zip strict) in process_one: worker thread dead, "stale" forever, core_errors 0
  bad = ("car", 0.9, [700.0] * 5, [500.0] * 4, [1.0] * 5)
  d = new_daemon()
  t = feed_stream(d, T0, T0 + 2000 * MS, dets=lambda c, mid: [bad] if c == ("left", 0) and T0 + 700 * MS <= mid < T0 + 780 * MS else [car_det()])
  assert d.counters.malformed >= 1 and d.counters.core_errors == 0
  m = d.build(t)
  assert zone(m, "left")[0] == "free" and m.podTracks.health.malformedItems == d.counters.malformed
  # a malformed frame is no evidence: it must not have gone to the core as "this camera saw nothing"
  core = FakeCore.instances[-1]
  assert sum(len(c[1]) for c in core.calls) == d.counters.used


def test_exception_while_building_measurements_is_counted_and_fails_both_sides_to_unknown():
  d = new_daemon()
  t = warm(d)
  assert zone(d.build(t), "left")[0] == "free"
  real = d._measurements

  def boom(cyc):
    raise RuntimeError("boom")
  d._measurements = boom
  t = feed_stream(d, t, t + 200 * MS, dets=DET)               # before: the exception left process_one (outside its try) and killed the worker
  m = d.build(t)
  assert d.counters.core_errors > 0
  assert zone(m, "left") == ("unknown", "fault") and zone(m, "right") == ("unknown", "fault")
  assert m.podTracks.health.coreErrors == d.counters.core_errors
  d._measurements = real
  t = feed_stream(d, t, t + 400 * MS, dets=DET)
  assert zone(d.build(t), "left")[0] == "unknown"             # recovered, but warming up first
  t = feed_stream(d, t, t + 1200 * MS, dets=DET)
  assert zone(d.build(t), "left")[0] == "free"


def test_core_factory_exception_is_a_fault_not_a_dead_worker():
  def broken(config, calibs, which=None):
    raise OSError("library")
  d = new_daemon(core_factory=broken)
  t = warm(d)
  assert d.counters.core_errors > 0 and zone(d.build(t), "left")[0] == "unknown"


def test_worker_loop_survives_any_exception_and_counts_it():
  d = new_daemon()
  real, calls = d.process_one, []

  def flaky():
    calls.append(1)
    if len(calls) <= 3:
      raise RuntimeError("bug")
    return real()
  d.process_one = flaky
  stop = threading.Event()
  th = threading.Thread(target=podtrackd._worker, args=(d, stop), daemon=True)
  th.start()
  deadline = time.monotonic() + 10
  while len(calls) < 8 and time.monotonic() < deadline:
    time.sleep(0.01)
  assert th.is_alive() and d.counters.worker_errors == 3       # before: the first exception ended the thread
  m = d.build(T0)
  assert m.podTracks.health.workerErrors == 3 and zone(m, "left")[0] == "unknown"
  stop.set()
  th.join(2.0)


def test_a_dead_worker_thread_is_seen_and_both_sides_are_unknown():
  d = new_daemon()
  t = warm(d)
  assert zone(d.build(t), "left")[0] == "free" and not d.worker_dead()
  th = threading.Thread(target=lambda: None)
  th.start()
  th.join()
  d.worker = th
  m = d.build(t)
  assert d.worker_dead() and zone(m, "left") == ("unknown", "fault") and zone(m, "right") == ("unknown", "fault")


# ================================================================ M2: one time base, sources on different clocks
def test_offset_is_sampled_from_the_two_clocks():
  boot, mono = [T0 + 7 * MS], [T0 + 7 * MS - OFF]
  d = new_daemon(clock=lambda: boot[0], mono_clock=lambda: mono[0])
  d.refresh_clock_offset()
  assert d.mono_offset_ns == OFF


def test_car_state_is_converted_once_to_the_boot_clock():
  d = new_daemon()
  d.mono_offset_ns = OFF
  d.on_car_state(car_msg(T0 - OFF), T0 + 4 * MS)                 # stamped 5 s "earlier" by the monotonic clock of its publisher
  assert d.car_ns == T0 and d.ego[-1].t == pytest.approx(T0 * 1e-9)       # before: the monotonic stamp was used as is
  assert d.counters.ego_refused == 0


def test_a_wrong_offset_makes_the_ego_input_unavailable_not_late():
  d = new_daemon()
  d.mono_offset_ns = 0                                           # the conversion is broken / never done
  d.on_car_state(car_msg(T0 - OFF), T0)
  assert d.ego == [] and d.car_ns is None and d.counters.ego_refused == 1
  d.on_gyro(gyro_msg(0, 0, 0.1, T0 - OFF), T0)
  assert d.gyro_ns is None and d.counters.ego_refused == 2


def test_stream_with_sources_on_different_clocks_has_ego_on_the_measurement_clock():
  # the car stream is stamped on a clock 5 s behind the pod times; before: no free (car looked 5 s stale: 'ego') and ego times 5 s off
  FakeCore.instances.clear()
  d = new_daemon()
  d.mono_offset_ns = OFF
  t = feed_stream(d, T0, T0 + 1700 * MS, dets=DET, mono_offset_ns=OFF)
  assert zone(d.build(t), "left")[0] == "free"
  core = FakeCore.instances[-1]
  assert core.ego_t and min(core.ego_t) >= T0 * 1e-9 - 1e-6 and max(core.ego_t) <= t * 1e-9
  assert max(c[0] for c in core.calls) - max(core.ego_t) < 0.2    # ego samples reach the cycles' own times


def test_gyroscope_uses_its_event_time_when_plausible():
  d = new_daemon()
  d.mono_offset_ns = OFF
  # the message was published 250 ms after the interrupt that read the sensor: the sensor time is what counts
  d.on_gyro(gyro_msg(0, 0, -0.3, t_ns=T0 - OFF, event_ns=T0 - OFF - 250 * MS), T0)
  assert d.gyro_ns == T0 - 250 * MS
  d.on_car_state(car_msg(T0, v=10.0, yaw_rate=0.07), T0)         # logMonoTime of this one is T0 mono -> T0 + OFF boot: refused
  assert d.ego == []
  d.on_car_state(car_msg(T0 - OFF, v=10.0, yaw_rate=0.07), T0)
  assert d.ego[-1].yaw_rate == pytest.approx(0.07)                 # the gyro sample is 250 ms old: car yaw rate (source 2)
  d.on_gyro(gyro_msg(0, 0, -0.3, t_ns=T0 + 20 * MS - OFF, event_ns=0), T0 + 20 * MS)   # implausible event time: logMonoTime is used
  assert d.gyro_ns == T0 + 20 * MS


def test_model_age_is_measured_on_the_boot_clock():
  d = new_daemon()
  d.mono_offset_ns = OFF
  d.on_model(model_msg(T0 - OFF - 100 * MS))                      # 100 ms old at T0
  assert d.model[0] == T0 - 100 * MS                              # before: age 5.1 s against the boot clock: always stale


# ================================================================ M3: per-camera freshness
def test_one_dead_camera_makes_its_side_unknown():
  # before: left stayed 'free' with the left rear camera silent for 2 s (a side counted as fresh when any camera was)
  d = new_daemon()
  t = warm(d)
  assert zone(d.build(t), "left")[0] == "free"
  t = feed_stream(d, t, t + 2000 * MS, dets=DET, cameras=(("left", 0), ("right", 0), ("right", 1)))
  m = d.build(t)
  assert zone(m, "left") == ("unknown", "stale") and zone(m, "right")[0] == "free"
  assert m.podTracks.health.staleCameraMask == 0b0010 and m.podTracks.health.leftAgeMs < 300   # the side as a whole still has data
  assert d.stale_cameras("left", t) == [1] and d.stale_cameras("right", t) == []


def test_camera_that_returns_goes_through_warmup_before_the_side_is_free_again():
  d = new_daemon()
  t = warm(d)
  t = feed_stream(d, t, t + 600 * MS, dets=DET, cameras=(("left", 0), ("right", 0), ("right", 1)))
  assert zone(d.build(t), "left")[1] == "stale"
  t = feed_stream(d, t, t + 150 * MS, dets=DET)
  assert zone(d.build(t), "left")[0] == "unknown"
  t = feed_stream(d, t, t + 1200 * MS, dets=DET)
  assert zone(d.build(t), "left")[0] == "free"


def test_a_pod_calibrated_with_one_camera_needs_only_that_camera():
  documents = docs()
  documents["LSER.json"]["cameras"] = documents["LSER.json"]["cameras"][:1]
  d = daemon_with(documents)
  t = feed_stream(d, T0, T0 + 2000 * MS, dets=DET, cameras=(("left", 0), ("right", 0), ("right", 1)))
  m = d.build(t)
  assert zone(m, "left")[0] == "free" and m.podTracks.health.staleCameraMask == 0
  t = feed_stream(d, t, t + 1000 * MS, dets=DET, cameras=(("right", 0), ("right", 1)))      # its only camera goes silent
  assert zone(d.build(t), "left") == ("unknown", "stale")


# ================================================================ M4: gyro bias
def test_first_standstill_outlier_cannot_become_the_bias():
  # before: the first standstill sample became the bias unconditionally; 0.3 rad/s then locked it (later samples were > 0.05 away)
  d = new_daemon()
  d.on_car_state(car_msg(T0, v=0.0, standstill=True), T0)
  d.on_gyro(gyro_msg(0, 0, -0.3, T0 + MS), T0 + MS)
  t = drive_gyro(d, T0 + 2 * MS, 20.0, 0.0, standstill=True)
  assert abs(d.bias) < 1e-3 and not d.gyro_untrusted


def test_bias_is_clamped_and_a_gyro_beyond_the_clamp_is_not_trusted():
  d = new_daemon()
  t = drive_gyro(d, T0, 10.0, -0.10, standstill=True)             # 0.10 rad/s at rest: not a bias
  assert d.bias is None and d.gyro_untrusted
  t = drive_gyro(d, t, 1.0, -0.10 - 0.05, standstill=False, v=10.0, yaw_rate=0.05)
  assert d.ego[-1].yaw_rate == pytest.approx(0.05) and d.build(t).podTracks.health.yawSource == 2    # carState, not the doubtful gyro
  t = drive_gyro(d, t, 10.0, -0.01, standstill=True)              # a sane sensor again: bias found, gyro trusted
  assert abs(d.bias - 0.01) < 1e-3 and not d.gyro_untrusted
  for _ in range(5):                                              # a running bias never leaves +-BIAS_MAX
    t = drive_gyro(d, t, 20.0, -0.04, standstill=True)
    assert abs(d.bias) <= podtrackd.BIAS_MAX + 1e-12


def test_car_yaw_rate_that_is_exactly_zero_while_driving_is_a_missing_ego_input():
  # no gyroscope, a car port whose yawRate is always 0: before: both sides free with a wrong (zero) yaw rate
  d = new_daemon()
  t = feed_stream(d, T0, T0 + 1700 * MS, dets=DET, yaw_rate=0.0)
  assert zone(d.build(t), "left")[0] == "free"                     # not yet: 1.7 s < 2 s
  t = feed_stream(d, t, t + 1500 * MS, dets=DET, yaw_rate=0.0)
  m = d.build(t)
  assert zone(m, "left") == ("unknown", "ego") and zone(m, "right") == ("unknown", "ego")
  t = feed_stream(d, t, t + 400 * MS, dets=DET, yaw_rate=0.004)    # a real value (noise) arrives
  assert zone(d.build(t), "left")[1] != "ego"


# ================================================================ M6: side and provenance in the daemon
def test_left_geometry_under_a_right_entry_is_uncalibrated_and_never_tracked():
  FakeCore.instances.clear()
  documents = docs()
  documents["RSER.json"] = example_document("RSER", "left", "measured")          # the wrong file: left mount
  d = daemon_with(documents)
  t = warm(d)
  m = d.build(t)
  assert zone(m, "right") == ("unknown", "uncalibrated") and zone(m, "left")[0] == "free"
  assert m.podTracks.health.rejectedCalibrationMask == 0b10
  assert all(c.startswith("l") for c in FakeCore.instances[-1].cams) and d.counters.refused_uncalibrated > 0
  assert m.podTracks.health.refusedUncalibrated == d.counters.refused_uncalibrated      # also published now (before: never)


@pytest.mark.parametrize("provenance,measured", [("measured", True), ("nominal", False), ("example", False)])
def test_only_a_measured_calibration_marks_the_zone_usable_for_the_hook(provenance, measured):
  documents = {"LSER.json": example_document("LSER", "left", provenance), "RSER.json": example_document("RSER", "right", "measured")}
  d = daemon_with(documents)
  t = warm(d)
  m = d.build(t)
  assert zone(m, "left")[0] == "free"                                              # still computed and published for inspection
  assert m.podTracks.left.calibrationMeasured is measured and m.podTracks.right.calibrationMeasured is True
  assert m.podTracks.health.nonMeasuredMask == (0 if measured else 0b01)


def test_example_calibration_file_is_never_loaded_by_the_daemon(tmp_path):
  import json
  for serial, side in (("LSER", "left"), ("RSER", "right")):
    (tmp_path / f"{serial}.json").write_text(json.dumps(example_document(serial, side, "example")))
  d = podtrackd.PodTrackDaemon(prefs(), core_factory=fake_factory(), directory=str(tmp_path))
  t = warm(d)
  m = d.build(t)
  assert zone(m, "left") == ("unknown", "uncalibrated") and zone(m, "right") == ("unknown", "uncalibrated")
  for serial, side in (("LSER", "left"), ("RSER", "right")):
    (tmp_path / f"{serial}.json").write_text(json.dumps(example_document(serial, side, "measured")))
  d.reload_calibrations()                                          # edited in place: picked up at the next poll
  t = warm(d, t0=t + 100 * MS)
  assert zone(d.build(t), "left")[0] in ("free", "unknown") and d.cals["left"][1] is not None


# ================================================================ minor
def test_detection_only_frame_passes_lanes_as_none_not_as_no_lines():
  # before: [] (the core reads [] as 'this camera saw no lane lines')
  FakeCore.instances.clear()
  d = new_daemon()
  warm(d, seconds=0.8, lanes=False)
  assert FakeCore.instances[-1].lanes_none and all(none for _, none in FakeCore.instances[-1].lanes_none)
  FakeCore.instances.clear()
  d = new_daemon()
  warm(d, seconds=0.8)
  assert FakeCore.instances[-1].lanes_none and not any(none for _, none in FakeCore.instances[-1].lanes_none)


def test_frame_without_its_detection_part_is_no_evidence():
  FakeCore.instances.clear()
  d = new_daemon()
  now = T0 + 5_000 * MS
  d.on_link_state(link_msg([dict(serial="LSER"), dict(serial="RSER")]), now)
  d.on_lanes(lane_msg("left", 0, 1, now - 20 * MS), now - 10 * MS)         # the detection part never arrives
  # restated for POD_TRACKER_TIMING.md A.3 (was tick(now + 300 ms)): its window [now - 100, now) closes at now + 100 ms; one tick
  # 300 ms later would close three windows at once, i.e. a stalled loop, and the oldest (this one) would be dropped as overload
  d.tick(now + 100 * MS)
  assert d.process_one() is True
  assert d.counters.incomplete_frames == 1 and d.counters.used == 0 and d.counters.dropped_cycles == 1
  assert not FakeCore.instances or not FakeCore.instances[-1].calls


def test_dropped_and_skipped_frames_are_all_counted():
  d = new_daemon()
  healthy_t = feed_stream(d, T0, T0 + 600 * MS, dets=DET, process=False)
  n_cycles, base = len(d.cycles), d.counters.dropped_cycles      # (the backlog limit already dropped the oldest ones, counted)
  assert n_cycles > 0
  d.cals = {"left": ("LSER", None), "right": ("RSER", None)}           # calibration vanished after the frames were accepted
  while d.process_one():
    pass
  assert d.counters.dropped_cycles == base + n_cycles                    # before: a cycle dropped for want of a core was not counted
  d2 = new_daemon()
  feed_stream(d2, T0, T0 + 600 * MS, dets=DET, process=False)
  total = sum(len(c.frames) for c in d2.cycles)
  d2.cals["left"][1].cameras.pop(1)                                      # the left rear camera disappears from the calibration
  while d2.process_one():
    pass
  assert d2.counters.refused_uncalibrated > 0
  assert d2.counters.used + d2.counters.refused_uncalibrated + d2.counters.incomplete_frames == total   # before: `used` counted the skipped frames
  assert d2.build(healthy_t).podTracks.health.refusedUncalibrated == d2.counters.refused_uncalibrated
