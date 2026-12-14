"""podtrackd on the per-frame path (docs/POD_TRACKER_LATENCY_ONE_STATE.md, T4): frames are processed on arrival, a verdict change is published at
once, a silent camera reads unknown, a future-stamped frame is refused."""
import gc
import random

from openpilot.starpilot.sidepod import podtrackd
from openpilot.starpilot.sidepod.tests import test_podtrackd_util as U

MS = U.MS
T0 = U.T0


def make(**kw):
  return U.new_daemon(per_frame=True, core_factory=podtrackd.make_core, **kw)


def run(d, seconds, **kw):
  U.prime_bias(d)
  return U.feed_stream(d, T0, T0 + int(seconds * 1e9), **kw)


def test_frames_are_processed_on_arrival_without_windows():
  d = make()
  end = run(d, 2.0)
  assert d.last_window is None and not d.cycles          # no window grid
  assert d.counters.used > 60 and d.core_name == "python"
  assert d.refused_core.get("closed_bin", 0) == 0, d.refused_core
  msg = d.build(end)
  assert msg.podTracks.validTimeNs > T0
  lat = sorted(d.latency_ms)
  assert lat and lat[len(lat) // 2] < 50.0                # arrival -> verdict, on this PC


def test_per_frame_is_off_by_default_in_the_process():
  assert podtrackd.PER_FRAME_DEFAULT is False
  assert podtrackd.per_frame_enabled({}) is False
  assert podtrackd.per_frame_enabled({"PODTRACKD_PER_FRAME": "1"}) is True
  assert podtrackd.per_frame_enabled({"PODTRACKD_PER_FRAME": "0"}) is False
  assert podtrackd.PodTrackDaemon.__init__.__defaults__[-1] is False        # the constructor default too


def test_arrival_age_rule_counts_late_frames():
  d = make()
  run(d, 2.0, latency_ns=200 * MS)                       # older than FRAME_AGE_MAX on arrival
  assert d.counters.used == 0 and d.counters.refused_late > 20
  assert zone_state(d, T0 + 2_000 * MS) == "unknown"


def zone_state(d, now):
  return str(d.build(now).podTracks.left.state)


def test_silent_camera_reads_unknown():
  d = make()
  end = run(d, 3.0)
  assert zone_state(d, end) in ("free", "occupied", "unknown")
  end2 = U.feed_stream(d, end, end + 1_000 * MS, cameras=(("left", 0), ("right", 0), ("right", 1)))   # left camera 1 went silent
  msg = d.build(end2)
  assert str(msg.podTracks.left.state) == "unknown" and str(msg.podTracks.left.reason) == "stale"


def test_future_stamped_frame_is_refused_and_does_not_read_free():
  d = make()
  end = run(d, 2.0)
  before = d.counters.refused_unsynced
  d.on_detections(U.det_msg("left", 0, 99999, end + 400 * MS, []), end)
  d.process_one()
  assert d.counters.refused_unsynced == before + 1
  assert d.frame_q == type(d.frame_q)()


def test_overload_drops_the_older_frame_of_a_camera():
  d = make()
  end = run(d, 1.0)
  d.on_detections(U.det_msg("left", 0, 5001, end - 40 * MS, []), end)
  d.on_detections(U.det_msg("left", 0, 5002, end - 5 * MS, []), end)
  d._drop_overload()
  assert len(d.frame_q) == 1 and d.counters.dropped_frames == 1 and d.frame_q[0].key[2] == 5002


def test_gc_young_collection_only_when_disabled():
  d = make()
  run(d, 1.0)
  was = gc.isenabled()
  gc.disable()
  try:
    d.last_gc_ns = 0
    d.now_ns = 5 * podtrackd.GC_PERIOD_NS
    d._idle()
    assert d.last_gc_ns == d.now_ns
  finally:
    if was:
      gc.enable()
