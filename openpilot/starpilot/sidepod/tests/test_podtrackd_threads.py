"""podtrackd per-frame mode: ONE thread uses the core (review rti1 finding 1).

The worker thread feeds `core.add_ego` / `core.frame` / `core.tick`; the publishing thread calls `build()`.  The core is not thread safe (the Python
compensated snapshot swaps `tracker.tracks` for predicted copies for a moment; the native library shares `outs`, `out` and `ring` between `pt_frame`
and `pt_snapshot`).  Structure under test: the worker takes the (compensated) snapshot itself right after its frames and hands the publishing thread
an immutable output; `build()` never touches the core.

 * `test_only_the_worker_thread_touches_the_core`: both cores, a recording proxy: every core call of a per-frame run with a publisher thread building
   in between comes from the worker thread.
 * `test_a_snapshot_on_the_publishing_thread_cannot_change_the_stored_state`: the Python core; the review's race made deterministic: the publisher is
   paused INSIDE the core's snapshot (tracks swapped) while the worker processes frames; the stored states and every verdict equal a run without a
   publisher.
 * `test_build_publishes_what_the_worker_snapshotted`: the message of `build()` equals the worker's output (no core access)."""
import threading

import pytest

from openpilot.starpilot.sidepod import podtrackd
from openpilot.starpilot.sidepod.tests import test_podtrackd_util as U
from openpilot.starpilot.sidepod.tests import test_track_frame_comp as FC
from openpilot.starpilot.sidepod.tests import test_track_frame_parity as FPAR
from openpilot.starpilot.sidepod.tests import test_track_invariance as I
from openpilot.starpilot.sidepod.tests import test_track_replay_exact as RE
from openpilot.starpilot.sidepod.tests import test_track_scene as S
from openpilot.starpilot.sidepod.track import PodTracker
from openpilot.starpilot.sidepod.track.rect_tracker import RectTracker
from openpilot.starpilot.sidepod.track.types import Measurements

CORES = FC.CORES
N_FRAMES = 300


class Proxy:
  """forwards everything to the core and records the thread of every method call."""

  def __init__(self, core):
    object.__setattr__(self, "_core", core)
    object.__setattr__(self, "calls", [])

  def __getattr__(self, name):
    v = getattr(self._core, name)
    if not callable(v):
      return v

    def call(*a, **k):
      self.calls.append((name, threading.get_ident()))
      return v(*a, **k)
    return call


def make_daemon(core_name, proxied=False, wrap=None):
  """a per-frame, compensating daemon whose core is the scene core (the ingest is replaced: a Pending frame is looked up in `scene`)."""
  core = FPAR.make(core_name)
  for k in range(FPAR.N_CYC):
    core.add_ego(I.ego_for(k))
  holder = wrap(core) if wrap else (Proxy(core) if proxied else core)
  d = U.new_daemon(per_frame=True, compensate=True, core_factory=lambda config, calibs, which=None: (holder, core_name))
  scene = {}

  def measurements(cyc):
    pf = cyc.frames[0]
    return Measurements([scene[pf.key]], None), [pf]
  d._measurements = measurements
  return d, core, holder, scene


def feed(d, scene, a, f, i):
  ns = int(round(a * 1e9))
  pf = podtrackd.Pending((0, i, i), "left" if S.SIDE_OF[f.cam] == "left" else "right", int(f.cam[1]), int(round(f.t * 1e9)), ns)
  scene[pf.key] = f
  d.tick(ns)
  d.frame_q.append(pf)
  while d.process_one():
    pass
  return ns


def zones_of(core):
  return {k: FC.zone_key(v) for k, v in core.zone_last.items()}


def run(core_name, publisher, order="jitter", n=N_FRAMES, race_at=()):
  """publisher: None (no publication at all), "thread" (a publisher thread builds after every 7th pass) or "proxy" (the same, the core recorded).
  race_at: frame indexes at which the publisher is started WHILE the worker is inside `core.frame` (just before the tracker predicts) and held inside
  the core's snapshot (tracks swapped for predicted copies) until the frame is done: the review's race, made deterministic.
  -> (daemon, core, proxy, per-pass verdict log)."""
  d, core, holder, scene = make_daemon(core_name, proxied=publisher == "proxy")
  ev = FPAR.ordering(order, FPAR.frames())[:n]
  log = []
  entered, resume = threading.Event(), threading.Event()
  pub = {"th": None, "armed": False}
  orig_tracks, orig_predict = PodTracker._tracks_of, RectTracker.predict

  def hooked_tracks(self, items, t_start):
    if threading.get_ident() == pub.get("ident"):
      entered.set()
      resume.wait(10.0)
    return orig_tracks(self, items, t_start)

  def hooked_predict(self, *a, **k):
    if pub["armed"]:
      pub["armed"] = False
      entered.clear()
      resume.clear()
      th = threading.Thread(target=lambda: (pub.__setitem__("ident", threading.get_ident()), d.build(cur_ns[0])))
      pub["th"] = th
      th.start()
      entered.wait(0.3)               # the unfixed structure: the publisher is now inside the snapshot, tracks swapped
    return orig_predict(self, *a, **k)
  def hooked_update(self, *a, **k):
    r = orig_update(self, *a, **k)
    if pub["th"] is not None:           # the frame's update is done (on the swapped tracks, when the structure is the unfixed one): the publisher goes on
      resume.set()
      pub["th"].join()
      pub["th"] = None
    return r
  cur_ns = [0]
  orig_update = RectTracker.update
  PodTracker._tracks_of, RectTracker.predict, RectTracker.update = hooked_tracks, hooked_predict, hooked_update
  try:
    for i, (a, f) in enumerate(ev):
      cur_ns[0] = int(round(a * 1e9))
      pub["armed"] = bool(publisher) and i in race_at and d.rx_last_ns > 0
      ns = feed(d, scene, a, f, i)
      if pub["th"] is not None:
        resume.set()
        pub["th"].join()
        pub["th"] = None
      log.append(zones_of(core))
      if publisher and i > 60 and i % 7 == 0 and d.rx_last_ns:
        th = threading.Thread(target=lambda ns=ns: d.build(ns))
        th.start()
        th.join()
  finally:
    PodTracker._tracks_of, RectTracker.predict, RectTracker.update = orig_tracks, orig_predict, orig_update
  return d, core, holder, log


@pytest.mark.parametrize("core", CORES)
def test_only_the_worker_thread_touches_the_core(core):
  d, _, proxy, _ = run(core, "proxy")
  assert d.counters.used > 100 and any(n == "snapshot" for n, _ in proxy.calls)
  threads = {t for _, t in proxy.calls}
  assert threads == {threading.get_ident()}, sorted({(n, t) for n, t in proxy.calls if t != threading.get_ident()})[:6]


def test_a_snapshot_on_the_publishing_thread_cannot_change_the_stored_state():
  """the same event stream with and without a publisher held inside the snapshot: identical verdict log and stored state."""
  _, c0, _, log0 = run("python", None)
  d1, c1, _, log1 = run("python", "thread", race_at=(70, 90, 110, 130, 150, 170, 190))
  assert d1.counters.used > 100
  assert log0 == log1
  RE.assert_same(RE.state_of(c0), RE.state_of(c1), "stored state with a publisher held inside the snapshot", tol=0.0)
  assert zones_of(c0) == zones_of(c1)


def test_build_publishes_what_the_worker_snapshotted():
  d, core, _, _ = run("python", None)
  assert d.output is not None
  out = d.output
  m = d.build(int(round(d.rx_last_ns)) + 1)
  assert d.output is out                                  # build() did not recompute from the core
  assert m.podTracks.validTimeNs == d.valid_ref_ns
