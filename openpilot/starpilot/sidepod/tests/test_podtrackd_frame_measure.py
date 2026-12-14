"""MEASUREMENT of podtrackd on the per-frame path (run with -s): four cameras at 20 Hz, the frame orderings of the reviewer's oos_sim.py (per-camera latency
quantiles 62-65 ms, exposure of the two pods, a random phase of the right pod, +80 ppm clock drift of the right pod, optional extra lag of the left pod).
Receive-to-publish = wall time from the hand-over of a frame to the daemon until its core pass AND the building of the publish message are done (this
PC, native core; the comma is slower and is measured separately).  The asserts are loose sanity limits."""
import gc
import time

import numpy as np
import pytest

from openpilot.starpilot.sidepod import podtrackd
from openpilot.starpilot.sidepod.tests import test_podtrackd_util as U

MS = U.MS
T0 = U.T0
Q = {0: (62.0, 62.7, 63.3), 1: (63.1, 64.5, 65.6)}
CASES = [("equal exposure 8 / 8", 8.0, 8.0, 0.0), ("left 49.7 / right 1 (designer case)", 49.7, 1.0, 0.0), ("left 49.7 / right 1, left latency +10 ms", 49.7, 1.0, 10.0)]


def lat_fn(rng, cam, exp_ms, extra_ms):
  p50, p95, p99 = Q[cam]

  def f(c, mid_ns):
    u = rng.random()
    lat = np.interp(u, [0, .5, .95, .99, 1], [p50 - (p95 - p50), p50, p95, p99, p99 + 2 * (p99 - p95)])
    return int((lat + extra_ms + rng.uniform(0.3, 2.0) - 11.7 + exp_ms / 2) * MS)
  return f


@pytest.mark.parametrize("name,exp_l,exp_r,extra", CASES)
def test_measure_receive_to_publish(name, exp_l, exp_r, extra):
  rng = np.random.default_rng(7)
  d = U.new_daemon(per_frame=True, core_factory=podtrackd.make_core)
  U.prime_bias(d)
  stamp, lat, lat_gc = {}, [], []
  gc_hit = [0, 0]

  def on_gc(phase, info):
    if phase == 'start':
      gc_hit[0] += 1
      gc_hit[1] = max(gc_hit[1], info['generation'])
  gc.callbacks.append(on_gc)
  real_det = d.on_detections

  def det(msg, now):
    real_det(msg, now)
    t = time.perf_counter()
    for p in d.frame_q:
      stamp.setdefault(p.key, t)
  d.on_detections = det
  real_proc = d._process_frame

  def proc():
    head = d.frame_q[0].key if d.frame_q else None
    g0 = gc_hit[0]
    r = real_proc()
    if head is not None:
      d.build(d.now_ns)
      v_ = (time.perf_counter() - stamp.pop(head, time.perf_counter())) * 1e3
      lat.append(v_)
      if gc_hit[0] != g0:
        lat_gc.append(v_)
    return r
  d._process_frame = proc
  cams = (("left", 0), ("left", 1), ("right", 0), ("right", 1))
  latency = {c: lat_fn(rng, c[1], exp_l if c[0] == "left" else exp_r, extra if c[0] == "left" else 0.0) for c in cams}
  ph = float(rng.random() * 50)
  phases = {("left", 0): 0, ("left", 1): 25 * MS, ("right", 0): int(ph * MS), ("right", 1): int((ph + 25) * MS)}
  end = U.feed_stream(d, T0, T0 + 60_000 * MS, latency_ns=latency, phases_ns=phases, drift_ppm={("right", 0): 80.0, ("right", 1): 80.0})
  gc.callbacks.remove(on_gc)
  core = d.core
  v = np.array(lat)
  pm = np.array(d.proc_ms)
  print(f"MEASURE daemon [{name}] core {d.core_name}: {len(v)} frames, receive-to-publish p50 {np.percentile(v, 50):.3f} ms p99 {np.percentile(v, 99):.3f} ms "
        f"max {v.max():.3f} ms; core pass mean {pm.mean():.3f} p99 {np.percentile(pm, 99):.3f} max {pm.max():.3f} ms; used {d.counters.used}, "
        f"out of sequence {getattr(core, 'oos_frames', None)}, refused by core {dict(d.refused_core)}, late {d.counters.refused_late}, "
        f"gc collections during frames {len(lat_gc)} (their max {max(lat_gc, default=0.0):.1f} ms; without them the max is {max([x for x in lat if x not in lat_gc], default=0.0):.3f} ms), "
        f"replay {getattr(core, 'replay', None)}, unsynced {d.counters.refused_unsynced}, dropped {d.counters.dropped_frames}, core refusals {({k: x for k, x in core.refused_by.items() if x})}")
  assert d.counters.used > 0.95 * len(v) and np.percentile(v, 99) < 100.0
  assert core.refused_by.get("closed_bin", 0) == 0
