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
  assert d.counters.used > 60 and d.core_name in ("python", "native")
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


# ------------------------------------------------------------------------------------------------ T-L2 .. T-L15 of the design table (daemon level)
import pytest  # noqa: E402


@pytest.mark.parametrize("latency_ms", [40, 62, 66, 90, 140])
def test_t_l2_every_frame_is_processed_in_the_pass_it_arrives(latency_ms):
  d = make()
  handed = []
  real = d.on_detections
  d.on_detections = lambda msg, now: (handed.append(1), real(msg, now))[1]
  run(d, 2.0, latency_ns=latency_ms * MS)
  assert not d.frame_q                                    # nothing waits for a window
  assert len(handed) > 60 and d.counters.used >= len(handed) - 4, (len(handed), d.counters.used, dict(d.refused_core))
  assert not d.refused_core
  lat = sorted(d.latency_ms)
  assert lat[len(lat) // 2] < 50.0                        # receive -> verdict (this PC; the comma is measured separately)


def test_t_l2_no_dependence_on_the_phase_of_a_pod():
  used = []
  for ph in (0, 13, 29, 41):
    d = make()
    run(d, 2.0, phases_ns={("right", 0): ph * MS, ("right", 1): (ph + 11) * MS})
    used.append(d.counters.used)
  assert max(used) - min(used) <= 3, used


@pytest.mark.parametrize("lost", [1, 2, 5, 7])
def test_t_l6_lost_frames_of_one_camera(lost):
  d = make()
  end = run(d, 3.0)
  assert zone_state(d, end) in ("free", "occupied")
  seen = []
  n = [0]
  last_ok = [end]

  def keep(c, fid, mid):
    if c != ("left", 0):
      return True
    n[0] += 1
    if 0 < n[0] <= lost:
      return False
    return True

  def on_tick(t):
    m = d.build(t)
    seen.append((t, str(m.podTracks.left.state), str(m.podTracks.left.reason)))

  arrivals = []
  real = d.on_detections
  d.on_detections = lambda msg, now: (arrivals.append((now, str(msg.podDetections.side), int(msg.podDetections.cam))), real(msg, now))[1]
  U.feed_stream(d, end, end + 1_500 * MS, keep=keep, on_tick=on_tick)
  unknown = [(t, r) for t, s, r in seen if s == "unknown"]
  # the arrival of the last frame of left 0 before the loss = the last one of the quiet run: (lost + 1) frame periods before the first one that came back
  last_arrival = min(a for a, side, cam in arrivals if (side, cam) == ("left", 0)) - (lost + 1) * 50 * MS
  if lost <= 4:
    assert not unknown, unknown[:3]                      # four lost messages are tolerated (podtrackd.SILENT_NS, on arrival)
  else:
    print("T-L6", lost, "first unknown", (unknown[0][0] - end) / MS if unknown else None, "ms after the end of the quiet run; reasons", sorted({r for _, r in unknown}))
    assert unknown and unknown[0][1] == "stale"
    assert unknown[0][0] - last_arrival >= podtrackd.SILENT_NS      # never before the arrival limit
    assert unknown[0][0] - last_arrival <= podtrackd.SILENT_NS + 20 * MS
  assert seen[-1][1] in ("free", "occupied")             # the camera returned
  assert all(s != "free" for t, s, r in seen if r == "stale")


def test_t_l8_overload_keeps_one_frame_per_camera_and_recovers():
  d = make()
  end = run(d, 1.5)
  mono = []

  def on_tick(t):
    keys = [(p.side, p.cam) for p in d.frame_q]
    assert len(keys) == len(set(keys)) or t < end
    t_prev = getattr(d.core, "t_prev", None)
    if t_prev is not None:
      mono.append(t_prev)

  real_drop = d._drop_overload

  def checked_drop():
    real_drop()
    keys = [(p.side, p.cam) for p in d.frame_q]
    assert len(keys) == len(set(keys)), keys                         # never two frames of one camera in the queue when one is taken

  d._drop_overload = checked_drop
  used0 = d.counters.used
  end2 = U.feed_stream(d, end, end + 2_000 * MS, stall=(end + 200 * MS, end + 1_200 * MS), on_tick=on_tick)
  assert d.counters.dropped_frames > 0
  assert all(b >= a - 1e-9 for a, b in zip(mono, mono[1:]))        # the core's time stays monotone
  assert d.counters.used > used0 + 20                              # recovery without restart
  assert zone_state(d, end2) in ("free", "occupied")


def test_t_l9_a_core_fault_reads_unknown_never_free():
  shared = {"n": 0}

  class Boom:
    def __init__(self, inner):
      self.inner = inner

    def __getattr__(self, k):
      return getattr(self.inner, k)

    def frame(self, f, now=None):
      shared["n"] += 1
      if shared["n"] > 40:
        raise RuntimeError("core failure")
      return self.inner.frame(f, now)

  def factory(config, calibs, which=None):
    core, name = podtrackd.make_core(config, calibs, which)
    return Boom(core), name

  d = U.new_daemon(per_frame=True, core_factory=factory)
  end = run(d, 3.0)
  msg = d.build(end)
  for side in ("left", "right"):
    assert U.zone(msg, side) == ("unknown", "fault")


def test_t_l9_unknown_without_link_and_without_car_state():
  d = make()
  end = run(d, 2.5)
  assert zone_state(d, end) in ("free", "occupied")
  end2 = U.feed_stream(d, end, end + 2_000 * MS, link_every_ns=10**12, link_pods=[])
  assert U.zone(d.build(end2), "left")[0] == "unknown"
  d2 = make()
  end = run(d2, 2.5)
  end2 = U.feed_stream(d2, end, end + 1_000 * MS, car=False)
  assert U.zone(d2.build(end2), "left") == ("unknown", "ego")


def test_t_l15_collections_while_a_frame_is_processed():
  """the daemon main()'s setting (gc.freeze + gc.disable, one young collection per second in the idle part) against the default collector: the
  number of collections that start while a frame is processed, and the longest collection (printed)."""
  import time
  counts = {}
  for mode in ("default", "frozen"):
    d = make()
    inside, outside, flag, dur, t0 = [0], [0], [False], [], [0.0]

    def cb(phase, info):
      if phase == "start":
        t0[0] = time.perf_counter()
        (inside if flag[0] else outside)[0] += 1
      else:
        dur.append(time.perf_counter() - t0[0])

    was = gc.isenabled()
    real_frame = d._process_frame
    d._process_frame = lambda: (flag.__setitem__(0, True), real_frame(), flag.__setitem__(0, False))[1]
    real_idle = d._idle
    d._idle = lambda: (flag.__setitem__(0, False), real_idle())[1]
    if mode == "frozen":
      gc.collect()
      gc.freeze()
      gc.disable()
    gc.callbacks.append(cb)
    try:
      run(d, 6.0)
    finally:
      gc.callbacks.remove(cb)
      if mode == "frozen":
        gc.unfreeze()
      if was:
        gc.enable()
    counts[mode] = (inside[0], outside[0], max(dur, default=0.0) * 1e3, d.counters.used)
    print(f"T-L15 {mode}: collections while a frame is processed {inside[0]}, elsewhere {outside[0]}, longest collection {counts[mode][2]:.2f} ms, frames {d.counters.used}")
  assert counts["frozen"][0] == 0
