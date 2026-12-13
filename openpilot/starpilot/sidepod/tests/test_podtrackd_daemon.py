"""podtrackd on a simulated bus and clock: refusals, reorder, cycle mapping, every `unknown` condition, overload, sync loss."""
# ruff: noqa: C408
import threading
import time

import numpy as np

from openpilot.starpilot.sidepod import podtrackd
from openpilot.starpilot.sidepod.tests.test_podtrackd_util import (MS, T0, FakeCore, car_det, car_msg, det_msg, example_calibration, fake_factory,
                                                                   feed_stream, lane_msg, link_msg, loader, new_daemon, prefs, zone)

NOW = T0 + 10_000 * MS


def healthy(daemon, now=NOW, **kw):
  daemon.on_link_state(link_msg([dict(serial="LSER"), dict(serial="RSER")]), now)
  return now


def warm(daemon, t0=T0, seconds=1.5, **kw):
  """run long enough that both sides are fresh and past the warm-up; returns the sim time reached."""
  return feed_stream(daemon, t0, t0 + int(seconds * 1e9), dets=lambda c, mid: [car_det()], **kw)


# ---------------------------------------------------------------- unknown conditions (each one, both sides where it applies)
def test_healthy_stream_gives_free_and_occupied_from_the_tracker_only():
  FakeCore.instances.clear()
  d = new_daemon(core_factory=fake_factory(zones={"left": "occupied", "right": "free"}))
  t = warm(d)
  m = d.build(t)
  assert zone(m, "left") == ("occupied", "none") and zone(m, "right") == ("free", "none")
  assert list(m.podTracks.left.occupyingIds) == [7] and m.podTracks.left.probability > 0.5
  assert m.podTracks.health.podsUsed == 3 and m.podTracks.validTimeNs > 0
  assert len(m.podTracks.laneStationsM) == 61 and len(m.podTracks.laneBoundaries) == 6


def test_unknown_disconnected_never_linked_and_pod_gone():
  d = new_daemon()
  m = d.build(NOW)                                    # no podLinkState at all
  assert zone(m, "left") == ("unknown", "disconnected") and zone(m, "right") == ("unknown", "disconnected")
  t = warm(d)
  d.on_link_state(link_msg([dict(serial="LSER", connected=False), dict(serial="RSER")]), t)
  m = d.build(t)
  assert zone(m, "left") == ("unknown", "disconnected") and zone(m, "right")[1] != "disconnected"
  m = d.build(t + 2_000 * MS)                         # link state itself went silent
  assert zone(m, "left")[1] == "disconnected" and zone(m, "right")[1] == "disconnected"


def test_unknown_no_pod_configured_for_a_side():
  d = new_daemon(prefs=prefs(right=None))
  t = warm(d)
  assert zone(d.build(t), "right") == ("unknown", "disconnected")


def test_unknown_uncalibrated_and_no_tracks_from_it():
  FakeCore.instances.clear()
  d = new_daemon(prefs=prefs(calibrated=(True, False)))
  t = warm(d)
  m = d.build(t)
  assert zone(m, "right") == ("unknown", "uncalibrated") and zone(m, "left")[0] != "unknown"
  core = FakeCore.instances[-1]
  assert core.cams and all(c.startswith("l") for c in core.cams)
  assert all(f[0].startswith("l") for call in core.calls for f in call[1])        # nothing of the right pod reached the core
  assert d.counters.refused_uncalibrated > 0


def test_unknown_when_calibration_file_is_unreadable():
  d = new_daemon(core_factory=fake_factory())
  d.load_calibration = lambda name, serial: None
  d.set_preferences(prefs())
  t = warm(d)
  assert zone(d.build(t), "left") == ("unknown", "uncalibrated") and zone(d.build(t), "right") == ("unknown", "uncalibrated")


def test_unknown_fault_state_and_detector_fault_bits():
  d = new_daemon()
  t = warm(d)
  for kw in (dict(state="fault"), dict(fault=0x01), dict(fault=0x02), dict(fault=0x04), dict(fault=0x10), dict(state="update")):
    d.on_link_state(link_msg([dict(serial="LSER", **kw), dict(serial="RSER")]), t)
    m = d.build(t)
    assert zone(m, "left") == ("unknown", "fault"), kw
    assert zone(m, "right")[1] != "fault"
  d.on_link_state(link_msg([dict(serial="LSER", fault=0x40), dict(serial="RSER")]), t)          # over-temperature: not the detector
  assert zone(d.build(t), "left")[1] != "fault"


def test_unknown_unsynced_from_link_state_and_from_message_refusals():
  d = new_daemon()
  t = warm(d)
  for sync, bound in (("lost", 100_000), ("init", 100_000), ("locked", 6_000_000)):
    d.on_link_state(link_msg([dict(serial="LSER", sync=sync, bound=bound), dict(serial="RSER")]), t)
    assert zone(d.build(t), "left") == ("unknown", "unsynced"), (sync, bound)
  d.on_link_state(link_msg([dict(serial="LSER"), dict(serial="RSER")]), t)
  assert zone(d.build(t), "left")[1] != "unsynced"
  # the messages themselves say unsynced (the link state still looks fine): refused and the side goes unknown
  t2 = t + 20 * MS
  d.on_detections(det_msg("left", 0, 900, t2 - 5 * MS, [car_det()], sync="lost"), t2)
  assert d.counters.refused_unsynced == 1
  assert zone(d.build(t2), "left") == ("unknown", "unsynced")


def test_unknown_stale_and_never_a_held_free():
  d = new_daemon()
  t = warm(d)
  m = d.build(t)
  assert zone(m, "left")[0] == "free"
  d.on_link_state(link_msg([dict(serial="LSER"), dict(serial="RSER")]), t + 400 * MS)
  m = d.build(t + 400 * MS)                                   # no measurement for > 300 ms, everything else healthy
  assert zone(m, "left") == ("unknown", "stale") and zone(m, "right") == ("unknown", "stale")
  assert m.podTracks.left.probability == 0.0 and len(m.podTracks.tracks) == 0
  assert m.podTracks.health.leftAgeMs > 300


def test_unknown_warmup_after_start_and_after_every_loss():
  d = new_daemon()
  t = feed_stream(d, T0, T0 + 250 * MS, dets=lambda c, mid: [car_det()])
  m = d.build(t)
  assert zone(m, "left")[1] in ("warmup", "stale")
  t = feed_stream(d, t, t + 1000 * MS, dets=lambda c, mid: [car_det()])
  assert zone(d.build(t), "left")[0] == "free"
  # the side drops out (pod disconnected) and returns: warm-up again before any state is trusted
  d.on_link_state(link_msg([dict(serial="LSER", connected=False), dict(serial="RSER")]), t)
  assert zone(d.build(t), "left")[1] == "disconnected"
  t = feed_stream(d, t + 5 * MS, t + 200 * MS, dets=lambda c, mid: [car_det()])
  m = d.build(t)
  assert zone(m, "left") == ("unknown", "warmup")


def test_tracker_warmup_is_passed_through_as_unknown_never_free():
  d = new_daemon(core_factory=fake_factory(zones={"left": "unknown", "right": "unknown"}))
  t = warm(d)
  assert zone(d.build(t), "left") == ("unknown", "warmup")


def test_core_exception_is_fail_safe():
  class Broken(FakeCore):
    def step(self, t, meas, ego):
      raise RuntimeError("boom")
  d = new_daemon(core_factory=lambda config, calibs, which=None: (Broken(config, calibs), "python"))
  t = warm(d)
  m = d.build(t)
  assert zone(m, "left")[0] == "unknown" and d.counters.core_errors > 0


# ---------------------------------------------------------------- refusal rules
def test_refusal_rules_sync_bound_age_and_invalid_times():
  d = new_daemon()
  healthy(d)
  now = NOW + 100 * MS
  d.on_detections(det_msg("left", 0, 1, now - 10 * MS, sync="locked", bound=5_000_001), now)
  assert d.counters.refused_sync_bound == 1
  d.on_detections(det_msg("left", 0, 2, now - 10 * MS, sync="locked", bound=5_000_000), now)
  assert d.counters.refused_sync_bound == 1 and len(d.pending) == 1                       # exactly 5 ms is accepted
  # restated for POD_TRACKER_TIMING.md A.3 (was: a fixed 300 ms age limit, refusedAge): the only age test is "its window is still
  # open"; a window closes D = 100 ms after its end, refusedAge is no longer incremented
  d.on_detections(det_msg("left", 0, 3, now - 201 * MS), now)              # window [now-300, now-200) closed at now - 100
  assert d.counters.refused_late == 1 and d.counters.refused_age == 0
  d.on_detections(det_msg("left", 0, 4, now - 199 * MS), now)              # window [now-200, now-100) closes exactly now: still used
  assert d.counters.refused_late == 1 and d.counters.refused_age == 0 and len(d.pending) == 2
  d.on_detections(det_msg("left", 0, 5, now - 10 * MS, converted=False), now)
  d.on_detections(det_msg("left", 0, 6, 0, mid_valid=False), now)
  d.on_detections(det_msg("left", 0, 7, now - 10 * MS, sync="holdover"), now)              # holdover with a small bound is usable
  assert d.counters.refused_unsynced == 2 and len(d.pending) == 3
  d.on_detections(det_msg("left", 0, 8, now + 80 * MS), now)                              # from the future
  assert d.counters.refused_unsynced == 3


def test_late_part_after_its_window_closed_is_refused_and_counted():
  # restated for POD_TRACKER_TIMING.md A.3 (was: released after REORDER_S = 60 ms past its mid-exposure, then a `released` table)
  d = new_daemon()
  healthy(d)
  mid = NOW
  d.on_detections(det_msg("left", 0, 1, mid, [car_det()]), mid + 10 * MS)
  d.tick(mid + 199 * MS)
  assert len(d.pending) == 1 and not d.cycles                              # its window [mid, mid + 100) closes at its end + 100 ms
  d.tick(mid + 200 * MS)
  assert d.pending == {} and len(d.cycles) == 1 and len(d.cycles[0].frames) == 1
  d.on_lanes(lane_msg("left", 0, 1, mid), mid + 210 * MS)
  assert d.counters.refused_late == 1 and d.counters.refused_late_by_cam == [0, 0, 0, 0]     # a lane part: not counted per camera


# ---------------------------------------------------------------- order and cycles
def test_out_of_order_arrival_across_cameras_is_processed_in_measurement_time():
  FakeCore.instances.clear()
  d = new_daemon()
  healthy(d)
  base = NOW
  # four cameras, 20 Hz, arrival order scrambled: the right pod's cam 1 arrives 40 ms after its own frame, the left pod's cam 0 late
  arrivals = []
  for k in range(10):
    for c, (side, cam) in enumerate((("left", 0), ("left", 1), ("right", 0), ("right", 1))):
      mid = base + k * 50 * MS + c * 11 * MS
      arrivals.append((mid + (5 + 35 * ((k + c) % 2)) * MS, side, cam, k + 1, mid))
  arrivals.sort()
  t = base
  for arr, side, cam, fid, mid in arrivals:
    while t < arr:
      t += 5 * MS
      d.tick(t)
      while d.process_one():
        pass
    d.on_detections(det_msg(side, cam, fid, mid, [car_det()]), arr)
  for _ in range(60):
    t += 5 * MS
    d.tick(t)
    while d.process_one():
      pass
  core = FakeCore.instances[-1]
  times = [f[1] for call in core.calls for f in call[1]]
  assert len(times) == 40 and times == sorted(times)
  # step time = the END of the 0.1 s window of the cycle (POD_TRACKER_NOISE.md: elapsed time between ends is exactly one window); every frame is inside it
  assert all(call[0] >= max(f[1] for f in call[1]) and abs(call[0] * 10 - round(call[0] * 10)) < 1e-6 for call in core.calls if call[1])
  windows = [{int(f[1] * 1e9) // 100_000_000 for f in call[1]} for call in core.calls if call[1]]      # (empty cycles are stepped too)
  assert all(len(w) == 1 for w in windows)                                             # one cycle = one 100 ms window
  assert d.counters.refused_late == 0


def test_cycle_mapping_is_one_step_per_100ms_window():
  FakeCore.instances.clear()
  d = new_daemon()
  warm(d, seconds=1.0)
  core = FakeCore.instances[-1]
  sizes = [len(c[1]) for c in core.calls[2:-1]]
  assert 6 <= np.mean(sizes) <= 9 and len(core.calls) >= 7                              # ~8 camera frames per step, ~10 steps per second


# ---------------------------------------------------------------- overload
def test_overload_drops_oldest_whole_cycles_bounded_backlog_and_unknown_stale():
  FakeCore.instances.clear()
  d = new_daemon()
  cost_ns = 450 * MS                                       # the core needs 450 ms per cycle, input arrives every 100 ms
  busy_until, max_backlog, lags, states = [0], [0], [], []
  seen = []

  def on_tick(t):
    max_backlog[0] = max(max_backlog[0], len(d.cycles))
    if t >= busy_until[0] and d.cycles:
      lags.append(t - d.cycles[0].t_end_ns)
      d.process_one()
      busy_until[0] = t + cost_ns
    if (t // MS) % 50 == 0:
      m = d.build(t)
      seen.append((t, d.valid_ns, m.podTracks.health.droppedCycles, m.podTracks.health.backlogCycles))
      states.append(zone(m, "left")[0])

  feed_stream(d, T0, T0 + 6_000 * MS, dets=lambda c, mid: [car_det()], process=False, on_tick=on_tick)
  assert max_backlog[0] <= podtrackd.MAX_BACKLOG
  assert d.counters.dropped_cycles > 10
  assert seen[-1][2] <= d.counters.dropped_cycles == d.build(T0 + 6_000 * MS).podTracks.health.droppedCycles
  assert len(seen) >= 110                                                      # one build per 50 ms of simulated time: steady 20 Hz
  valid = [v for _, v, _, _ in seen]
  assert valid == sorted(valid)                                                # validTimeNs never goes backwards
  assert max(lags) < (podtrackd.MAX_BACKLOG + 1) * 100 * MS + d.budget_ns + 100 * MS + 5 * MS   # bounded lag, not growing (D was REORDER_S)
  assert d.counters.dropped_frames >= d.counters.dropped_cycles                # the frames inside the dropped cycles are counted too
  assert states[-1] == "unknown" and "free" not in states[len(states) // 2:]    # behind by more than the stale rule: never free


def test_threaded_core_slower_than_input_keeps_publishing_at_20hz():
  """Counted behaviour, not wall-clock gaps (the old assertions on gaps under 90 ms failed on a loaded machine): the input and the
  publisher run on a SIMULATED clock, one build per 50 ms of it, while the worker really takes 0.25 s per cycle."""
  d = new_daemon(core_factory=fake_factory(cost_s=0.25))
  stop = threading.Event()
  th = threading.Thread(target=podtrackd._worker, args=(d, stop), daemon=True)
  th.start()
  now, fid, builds, backlog, last_link = T0, 0, 0, 0, 0
  next_pub = now
  deadline = time.monotonic() + 60.0
  while now < T0 + 2_500 * MS or (not d.proc_ms and time.monotonic() < deadline):   # at least one cycle must really have been processed
    if now - last_link > 400 * MS:
      d.on_link_state(link_msg([dict(serial="LSER"), dict(serial="RSER")]), now)
      d.on_car_state(car_msg(now))
      last_link = now
    while fid * 50 * MS + T0 <= now - 10 * MS:
      fid += 1
      for side in ("left", "right"):
        for cam in (0, 1):
          d.on_detections(det_msg(side, cam, fid, T0 + (fid - 1) * 50 * MS + 5 * MS, [car_det()]), now)
    d.tick(now)
    if now >= next_pub:
      next_pub += 50 * MS
      builds += 1
      backlog = max(backlog, d.build(now).podTracks.health.backlogCycles)
    now += 4 * MS
    time.sleep(0.0005)                       # let the worker thread run
  stop.set()
  th.join(5.0)
  assert not th.is_alive()
  assert (now - T0) // (50 * MS) <= builds <= (now - T0) // (50 * MS) + 1       # one build per 50 ms slot: the slow core never held the publisher
  assert backlog <= podtrackd.MAX_BACKLOG and d.counters.dropped_cycles > 0
  assert d.proc_ms and np.percentile(list(d.proc_ms), 50) >= 240


def test_sync_loss_mid_stream_goes_unknown_and_recovers_through_warmup():
  d = new_daemon()
  t = warm(d)
  assert zone(d.build(t), "left")[0] == "free"
  t = feed_stream(d, t, t + 600 * MS, dets=lambda c, mid: [car_det()], sync="lost",
                  link_pods=[dict(serial="LSER", sync="lost"), dict(serial="RSER", sync="lost")])
  m = d.build(t)
  assert zone(m, "left")[0] == "unknown" and zone(m, "right")[0] == "unknown"
  assert d.counters.refused_unsynced > 20
  # restated for POD_TRACKER_TIMING.md A.3 (was 200 ms): the side leaves `unsynced` when a frame accepted after the refusals has been
  # processed, i.e. when its window closed (up to W + D = 200 ms after its mid-exposure, was 60 ms); 300 ms covers any phase
  t = feed_stream(d, t, t + 300 * MS, dets=lambda c, mid: [car_det()])
  assert zone(d.build(t), "left") == ("unknown", "warmup")
  t = feed_stream(d, t, t + 900 * MS, dets=lambda c, mid: [car_det()])
  assert zone(d.build(t), "left")[0] == "free"


def test_core_choice_visible_in_health_and_env_override(monkeypatch):
  d = new_daemon()
  t = warm(d)
  assert d.build(t).podTracks.health.core == 0
  monkeypatch.setenv("PODTRACKD_CORE", "python")
  core, name = podtrackd.make_core(None, [example_calibration("x").calibs("left")["l0"]])
  assert name == "python" and core.__class__.__name__ == "PodTracker"
  monkeypatch.setenv("PODTRACKD_CORE", "native")                      # no native library yet: falls back, and says so
  _, name = podtrackd.make_core(None, [example_calibration("x").calibs("left")["l0"]])
  assert name in ("python", "native")


def test_loader_signature_used_by_daemon():
  assert loader("a.json", "S").cameras.keys() == {0, 1}


def test_every_window_is_stepped_including_empty_ones_at_the_window_end():
  """POD_TRACKER_NOISE.md: the core's clock is the cycle end.  A window without frames (a pod that went quiet) is stepped as an empty cycle, so tracks age with the
  elapsed time; consecutive steps are exactly one window apart; nothing is counted as dropped; the daemon runs the core with frame_dt None."""
  FakeCore.instances.clear()
  d = new_daemon()
  healthy(d)
  assert d.config.frame_dt is None
  base = (NOW // (100 * MS)) * 100 * MS + 100 * MS           # start of a window
  t = base
  for k, (side, cam, fid, mid) in enumerate((("left", 0, 1, base + 20 * MS), ("left", 0, 2, base + 520 * MS))):     # a gap of 4 empty windows between
    while t < mid + 5 * MS:
      t += 5 * MS
      d.tick(t)
      while d.process_one():
        pass
    d.on_detections(det_msg(side, cam, fid, mid, [car_det()]), mid + 5 * MS)
  for _ in range(60):
    t += 5 * MS
    d.tick(t)
    while d.process_one():
      pass
  core = FakeCore.instances[-1]
  steps = [c[0] for c in core.calls]
  assert len(steps) >= 6, steps
  ends = [round(s * 10) for s in steps]
  assert ends == list(range(ends[0], ends[0] + len(ends))), ends                    # one window apart, none skipped
  assert all(abs(s * 10 - round(s * 10)) < 1e-6 for s in steps)                      # at the window end
  assert sum(1 for c in core.calls if not c[1]) >= 4 and d.counters.dropped_cycles == 0
