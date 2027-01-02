"""podtrackd with delay compensation: the per-frame mode (reference time = the newest accepted frame's arrival stamp + T_PROC, the snapshot predicted
on copies in the core) and the Python core against the native core with compensation on, in both modes (one short scene, the published message
compared field by field)."""
from collections import deque

import numpy as np
import pytest

from openpilot.starpilot.sidepod import podtrackd
from openpilot.starpilot.sidepod.tests import test_podtrackd_util as U
from openpilot.starpilot.sidepod.tests.test_podtrackd_daemon import car_det

MS = U.MS
T0 = U.T0
T_PROC_NS = podtrackd.T_PROC_NS


def core_of(which):
  def make(config, calibs, which_=None):
    return podtrackd.make_core(config, calibs, which)
  return make


def native_ok():
  try:
    from openpilot.starpilot.sidepod.track import native as N
    return N.NativePodTracker.has_timing() and N.has_comp()
  except Exception:
    return False


def stream(per_frame, compensate, which="auto", seconds=2.5, latency_ms=60):
  d = U.new_daemon(per_frame=per_frame, core_factory=core_of(which), compensate=compensate)
  U.prime_bias(d)
  end = U.feed_stream(d, T0, T0 + int(seconds * 1e9), step_ns=MS, latency_ns=latency_ms * MS, dets=lambda c, mid: [car_det()])
  return d, end


def test_per_frame_message_carries_both_times_and_the_comp():
  d, end = stream(True, True)
  m = d.build(end).podTracks
  assert d.rx_last_ns and m.measTimeNs > 0 and m.validTimeNs >= m.measTimeNs
  assert m.validTimeNs - d.rx_last_ns == T_PROC_NS or m.validTimeNs == d.valid_ref_ns          # newest accepted arrival + T_PROC (never back)
  assert 0 <= m.validTimeNs - m.measTimeNs <= int(0.16 * 1e9) + 1
  # the box of every camera of this stream lies inside both zones and no track is confirmed: neither side may read `free` (the core's raw-box
  # guard), and an unknown zone carries no verdict time.  The verdict time of a known zone: the next test
  assert all((str(z.state), str(z.reason), z.verdictTimeNs) == ("unknown", "unconfirmed", 0) for z in (m.left, m.right))


def test_per_frame_known_zone_carries_the_time_of_the_message():
  d = U.new_daemon(per_frame=True, core_factory=core_of("auto"), compensate=True)
  U.prime_bias(d)
  end = U.feed_stream(d, T0, T0 + int(2.5e9), step_ns=MS, latency_ns=60 * MS, dets=lambda c, mid: [])
  m = d.build(end).podTracks
  assert all(str(z.state) == "free" and z.verdictTimeNs == m.validTimeNs for z in (m.left, m.right))


def test_per_frame_rx_to_ready_counts_snapshots_with_new_frames_only():
  """procRxMsP99's samples (rx_proc_ms): one per snapshot that holds a frame not yet published, none for the idle-tick snapshots after the frames
  stop (those appended the age of the last frame, 20, 40, ... ms: the device run's p99 318 ms while the health field said 17.9)."""
  sim = [T0]
  d = U.new_daemon(per_frame=True, core_factory=core_of("auto"), compensate=True, clock=lambda: sim[0])     # the daemon's clock = the simulated one
  U.prime_bias(d)
  d.rx_proc_ms = deque(maxlen=100_000)                     # the test counts every sample (the daemon keeps the last 100)
  end = U.feed_stream(d, T0, T0 + int(2.5e9), step_ns=MS, latency_ns=60 * MS, dets=lambda c, mid: [car_det()], on_tick=lambda t: sim.__setitem__(0, t))
  before = list(d.rx_proc_ms)
  assert before and max(before) < 25.0, before            # while frames flow: arrival -> snapshot within the 20 ms snapshot gap (+ a step)
  for k in range(1, 41):                                   # 400 ms with no frame: the worker idles, ticks the core and snapshots every 20 ms
    t = end + k * 10 * MS
    sim[0] = t
    d.tick(t)
    while d.process_one():
      pass
  new = list(d.rx_proc_ms)[len(before):]
  assert len(new) <= 1 and all(v < 25.0 for v in new), new   # at most the snapshot of the frames of the last 20 ms, nothing for the idle ones


def test_per_frame_off_is_what_it_was():
  d, end = stream(True, False)
  m = d.build(end).podTracks
  assert m.measTimeNs == 0 and all(len(t.comp) == 0 for t in m.tracks)
  assert m.validTimeNs == d.valid_ns


def test_per_frame_compensation_does_not_change_the_cores_state():
  """the same stream with and without compensation: the plain snapshot of the core (its stored state) is identical, and so are the stored verdicts."""
  rows = []                                          # (the detections of this stream confirm no track; the scene-based tests below carry tracks)
  for comp in (False, True):
    d, end = stream(True, comp, seconds=2.0)
    for _ in range(5):
      d.build(end)                                   # publications (compensated ones set a reference each time)
    o = d.core.snapshot()
    rows.append(([(t.id, t.state, t.x, t.y, t.heading, t.speed, tuple(t.point)) for t in o.tracks],
                 {k: (v.state, v.unknown_reason, v.p_occupied) for k, v in d.core.zone_last.items()}, d.counters.used))
  assert rows[0] == rows[1]


def message_fields(msg):
  m = msg.podTracks
  zs = [(str(z.state), str(z.reason), z.probability, tuple(z.occupyingIds), z.verdictTimeNs) for z in (m.left, m.right)]
  tr = [(t.id, t.existence, t.x, t.y, t.heading, t.length, t.width, t.speed, t.flags, t.seenByMask, tuple(t.comp)) for t in m.tracks]
  return m.validTimeNs, m.measTimeNs, zs, tr


@pytest.mark.skipif(not native_ok(), reason="native library with the per-frame and compensation entry points not built")
@pytest.mark.parametrize("per_frame", [False, True])
def test_native_and_python_daemons_publish_the_same_compensated_message(per_frame):
  out = {}
  for which in ("python", "native"):
    d, end = stream(per_frame, True, which, seconds=2.2)
    assert d.core_name == which and d.compensate
    out[which] = message_fields(d.build(end))
  a, b = out["python"], out["native"]
  assert a[0] == b[0] and a[1] == b[1]                                  # reference and measurement times: identical
  assert a[2][0][:4] == b[2][0][:4] and a[2][1][:4] == b[2][1][:4]       # zone state, reason, probability, ids
  assert [t[0] for t in a[3]] == [t[0] for t in b[3]]
  for ta, tb in zip(a[3], b[3], strict=True):
    assert ta[8:10] == tb[8:10] and len(ta[10]) == len(tb[10]) == 3
    assert np.allclose(np.array(ta[1:8] + ta[10], float), np.array(tb[1:8] + tb[10], float), rtol=1e-4, atol=1e-5), (ta, tb)


# ------------------------------------------------------------------------------------------ tracks: the daemon's per-frame output on the scene
def scene_output(which, order="jitter"):
  """a daemon (per-frame, compensating) whose core is fed the scene frames directly (the message ingest of this module's streams confirms no track):
  -> (daemon, its per_frame_output after the stream, the reference time it asked for)."""
  from openpilot.starpilot.sidepod.tests import test_track_frame_parity as FPAR
  from openpilot.starpilot.sidepod.tests import test_track_invariance as I
  d = U.new_daemon(per_frame=True, core_factory=core_of(which), compensate=True)
  core = FPAR.make(which)
  for k in range(FPAR.N_CYC):
    core.add_ego(I.ego_for(k))
  d.core, d.core_name = core, which
  for a, f in FPAR.ordering(order, FPAR.frames())[:420]:
    r = core.frame(f, a)
    core.tick(a)
    if r.accepted:
      d.rx_last_ns = max(d.rx_last_ns, int(round(a * 1e9)))
  d.valid_ns = int(round(core.t_prev * 1e9))
  return d, d.per_frame_output(), d.rx_last_ns


def test_the_per_frame_output_is_predicted_to_arrival_plus_t_proc():
  d, out, rx = scene_output("python")
  assert out.t_ref is not None and out.tracks
  lead = out.lead_s
  assert abs(out.t_ref - (out.t + lead)) < 1e-9
  assert d.valid_ref_ns == int(round(out.t_ref * 1e9)) and d.valid_ref_ns >= d.valid_ns
  assert abs((rx + T_PROC_NS) * 1e-9 - out.t_ref) < 1e-6 or lead >= 0.16 - 1e-9
  assert any(t.comp is not None and (abs(t.comp[0]) + abs(t.comp[1])) > 1e-4 for t in out.tracks) or lead == 0.0
  # the daemon's stored verdicts are the core's own when it does not compensate; a compensated snapshot carries its own
  assert out.zones and all(z.state in ("free", "occupied", "unknown") for z in out.zones.values())


@pytest.mark.skipif(not native_ok(), reason="native library with the per-frame and compensation entry points not built")
@pytest.mark.parametrize("order", ["strict", "jitter", "burst"])
def test_native_and_python_daemons_agree_on_the_per_frame_output_with_tracks(order):
  _, a, _ = scene_output("python", order)
  _, b, _ = scene_output("native", order)
  assert a.t_ref is not None and b.t_ref is not None and abs(a.t_ref - b.t_ref) < 1e-9 and abs(a.lead_s - b.lead_s) < 1e-9
  assert [t.id for t in a.tracks] == [t.id for t in b.tracks] and len(a.tracks) > 0
  assert {k: (v.state, v.unknown_reason, tuple(v.occupying_ids)) for k, v in a.zones.items()} == {k: (v.state, v.unknown_reason, tuple(v.occupying_ids)) for k, v in b.zones.items()}
  for ta, tb in zip(a.tracks, b.tracks, strict=True):
    assert (ta.state, ta.cls, ta.has_rect, ta.rect_withheld, ta.comp is None) == (tb.state, tb.cls, tb.has_rect, tb.rect_withheld, tb.comp is None)
    fa = np.array([ta.x, ta.y, ta.heading, ta.speed, ta.p_exist, *(ta.comp or ())], float)
    fb = np.array([tb.x, tb.y, tb.heading, tb.speed, tb.p_exist, *(tb.comp or ())], float)
    assert np.allclose(fa, fb, rtol=1e-6, atol=1e-7), (ta.id, fa, fb)
