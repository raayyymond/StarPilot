"""The publish path and the consumer limit (review rti1 findings 7, 9 and the publish-path part of the other answers).

 * the consumer's freshness limit (`blindspot.VERDICT_MAX_NS`) is the daemon's own `valid_age_max_ns` for the same latency budget (no 400 ms vs 450 ms gap);
 * `build()` releases the daemon lock before it fills tracks and lanes (the worker is not blocked by the message build);
 * the health percentiles are recomputed at most once per HEALTH_PERIOD_NS and the photon P99 once per camera, not on every publication;
 * a generation-1 garbage cycle is collected by the idle part while the collector is disabled (it was never collected)."""
import gc
import importlib
import weakref

import numpy as np

from openpilot.starpilot.sidepod import blindspot, limits, podtrackd
from openpilot.starpilot.sidepod.tests import test_podtrackd_util as U

MS = U.MS
T0 = U.T0


def make(**kw):
  return U.new_daemon(per_frame=True, core_factory=podtrackd.make_core, **kw)


def run(d, seconds, **kw):
  U.prime_bias(d)
  return U.feed_stream(d, T0, T0 + int(seconds * 1e9), **kw)


def test_the_consumer_limit_is_the_daemons_own_for_every_budget(monkeypatch):
  try:
    for ms in ("60", "100", "150", "250"):
      monkeypatch.setenv(podtrackd.LATENCY_BUDGET_ENV, ms)
      importlib.reload(blindspot)
      d = U.new_daemon(latency_budget_ms=float(ms))
      assert blindspot.VERDICT_MAX_NS == d.valid_age_max_ns + limits.VERDICT_SLACK_NS      # never below the daemon's own limit
    monkeypatch.delenv(podtrackd.LATENCY_BUDGET_ENV)
    importlib.reload(blindspot)
    assert blindspot.VERDICT_MAX_NS == 400 * MS and U.new_daemon().valid_age_max_ns == 300 * MS        # the default consumer limit is unchanged
  finally:
    monkeypatch.undo()
    importlib.reload(blindspot)


def test_build_fills_tracks_and_lanes_after_the_lock_is_released():
  d = make()
  end = run(d, 2.0)
  held = []
  real_t, real_l = d._fill_tracks, d._fill_lanes
  d._fill_tracks = lambda *a, **k: (held.append(("tracks", d.lock._is_owned())), real_t(*a, **k))[1]
  d._fill_lanes = lambda *a, **k: (held.append(("lanes", d.lock._is_owned())), real_l(*a, **k))[1]
  d.build(end)
  assert [h[0] for h in held] == ["lanes"] or [h[0] for h in held] == ["tracks", "lanes"]
  assert held and not any(owned for _, owned in held), held


def test_health_percentiles_are_recomputed_at_1_hz_not_per_publication(monkeypatch):
  d = make()
  end = run(d, 2.0)
  calls = []
  real = np.percentile
  monkeypatch.setattr(podtrackd.np, "percentile", lambda *a, **k: (calls.append(1), real(*a, **k))[1])
  d.build(end)
  first = len(calls)
  assert 0 < first <= 4 + 3, first                          # photon (one call per camera, P50 and P99 together) + rx-to-ready + process
  calls.clear()
  for k in range(1, 15):                                    # 14 further publications within the next second
    d.build(end + k * 50 * MS)
  assert len(calls) <= first, (len(calls), first)           # at most one more round (the second after the first)
  calls.clear()
  m1 = d.build(end + 3000 * MS).podTracks.health
  assert len(calls) == first                                # a round per second
  assert m1.photonToRxMsP99[0] >= 0.0


def test_generation_1_garbage_is_collected_in_the_idle_part():
  d = make()
  run(d, 1.0)
  was = gc.isenabled()
  gc.collect()
  gc.disable()
  try:
    class Node:
      pass

    def cycle():
      a, b = Node(), Node()
      a.b, b.a = b, a
      return a

    keep = [cycle()]
    ref = weakref.ref(keep[0])
    gc.collect(0)                                            # the survivor moves to generation 1
    assert any(o is keep[0] for o in gc.get_objects(generation=1))
    keep.clear()                                             # now unreachable garbage in generation 1: a young collection does not free it
    gc.collect(0)
    assert ref() is not None
    d.last_gc_ns = d.last_gc1_ns = 0
    d.now_ns = 20 * podtrackd.GC1_PERIOD_NS
    d._idle()
    assert ref() is None and d.last_gc1_ns == d.now_ns
  finally:
    if was:
      gc.enable()
