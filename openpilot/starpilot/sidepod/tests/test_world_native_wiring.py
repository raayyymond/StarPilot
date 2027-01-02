"""The native pipe behind the SidepodTracker switch: old (default) / shadow / new, what happens when the C++ library cannot be used or fails, the shadow
record, and the calls the pipe makes on the C interface.  Owner: package 7.

The switch tests drive the whole daemon with a made-up new tracker whose answers differ from the old tracker's in every cycle, so they do not depend on
the tracker halves.  The whole-run comparisons with the Python reference expect failure while those halves are still skeletons."""
from dataclasses import replace
import ctypes as C
import gzip
import json
from pathlib import Path
import time
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.starpilot.sidepod import calibration, calsnap, ownmask as OM, podtrackd
from openpilot.starpilot.sidepod.tests import test_podtrackd_util as U
from openpilot.starpilot.sidepod.tests import world_compare as WC
from openpilot.starpilot.sidepod.tests import world_scenes as S
from openpilot.starpilot.sidepod.tests.test_owncar_filter import EXAMPLE, mirrored_outline_doc, outlines
from openpilot.starpilot.sidepod.tests.test_ownmask import W, document, mirrored
from openpilot.starpilot.sidepod.tests.test_world_wiring import left_car
from openpilot.starpilot.sidepod.track import native as core
from openpilot.starpilot.sidepod.track.ego import EgoSample
from openpilot.starpilot.sidepod.track.nearedge import NearEdgeOut
from openpilot.starpilot.sidepod.track.native import world as N
from openpilot.starpilot.sidepod.track.world import wiring
from openpilot.starpilot.sidepod.track.world.rules import ZoneRules
from openpilot.starpilot.sidepod.track.world.tracker import TrackView
from openpilot.starpilot.sidepod.track.world.zone import ZoneAnswer

SRC = Path(N.__file__).parent / "src"
SKELETON = any("SKELETON" in (SRC / f).read_text() for f in ("world_step.cpp", "world_life.cpp"))
MADE_UP_ID = 4242


def fake_cycle(self, frames, specs, zone, outlines, ego, edges, t_ref):
  """a new tracker that always says: one car, the left side occupied by it."""
  view = TrackView(MADE_UP_ID, 0, -5.0, 3.0, 0.0, 4.5, 1.8, 2.0, 0.9, "confirmed", (("left", "rear"),), np.eye(3))
  return [view], {"left": ZoneAnswer("occupied", "vehicle", False, 0.5, (MADE_UP_ID,), 0.9)}, ("left",)


def raw(msg, t):
  """the bytes of the message, without what is read from the wall clock."""
  msg.logMonoTime = t
  h = msg.podTracks.health
  h.cycleMs = h.processMsP50 = h.processMsP99 = 0.0
  h.calibrationTimeNs = 0
  return msg.to_bytes()


def run(mode, T_ns=1_500 * U.MS, spy=None, **kw):
  """the daemon on a car seen by the rear camera -> (daemon, [message bytes], [message])."""
  # today's real tracker as the old one (the stand-in core of the daemon tests never has a track)
  d = U.new_daemon(prefs=U.prefs(right=None), own_car_mask=True, core_factory=lambda cfg, cal, which=None: podtrackd.make_core(cfg, cal, "native"))
  d.load_calibration = lambda name, serial: calibration.parse(document(serial))
  d.reload_calibrations()
  d.body_outlines = outlines()
  if mode == "shadow":
    kw.setdefault("isolate", False)       # in process: these tests reach into the shadow (the child process has its own file)
  d.set_tracker_mode(mode, **kw)
  if spy is not None:
    spy(d)
  car, out, msgs = left_car(), [], []

  def tick(t):
    if t % (50 * U.MS) == 0:
      m = d.build(t)
      out.append(raw(m, t))
      msgs.append(m)

  U.feed_stream(d, U.T0, U.T0 + T_ns, cameras=(("left", 0), ("left", 1)), link_pods=[dict(serial="LSER")], yaw_rate=0.0,
                dets=lambda c, mid: [car] if c[1] == 1 else [], on_tick=tick)
  if d.world is not None:
    if d.world.thread is not None:
      d.world.idle.wait(5.0)
    d.world.close()
  return d, out, msgs


def watch(pairs):
  """spy: keep (what the old core gave, what is to be published) of every cycle."""
  def install(d):
    apply = d.world.apply

    def wrapped(old, *a):
      got = apply(old, *a)
      pairs.append((old, got))
      return got

    d.world.apply = wrapped
  return install


def boom(*a, **k):
  raise RuntimeError("boom")


# ---------------------------------------------------------------- old
def test_old_is_the_default_and_loads_nothing(monkeypatch):
  monkeypatch.setattr(N, "load", boom)
  monkeypatch.setattr(wiring.WorldPipe, "__init__", boom)
  for mode in ("old", "", "OLD", "something"):
    d = U.new_daemon()
    d.set_tracker_mode(mode)
    assert d.world is None


# ---------------------------------------------------------------- shadow: the old output, byte for byte
@pytest.mark.parametrize("threaded", [False, True])
def test_shadow_publishes_the_old_output_object_every_cycle(monkeypatch, threaded):
  _, old, _ = run("old")
  monkeypatch.setattr(wiring.WorldPipe, "cycle", fake_cycle)
  pairs = []
  d, shadow, msgs = run("shadow", threaded=threaded, spy=watch(pairs))
  assert len(pairs) > 8 and all(o is got for o, got in pairs)
  assert len(shadow) == len(old) > 20 and shadow == old
  assert d.world.last is not None and d.world.last["n_new"] == 1 and d.world.errors == 0         # the new one did run beside it
  assert not any(MADE_UP_ID in [t.id for t in m.podTracks.tracks] for m in msgs)


def test_two_old_runs_give_the_same_bytes_and_they_carry_a_track():
  """else the byte comparisons above would prove nothing."""
  _, a, msgs = run("old")
  assert a == run("old")[1]
  assert sum(len(m.podTracks.tracks) > 0 for m in msgs) > 8


@pytest.mark.parametrize("fault", [RuntimeError("boom"), N.NativeWorldFailed("frame: the native tracker failed (-3)"), ValueError("set_zone"),
                                   MemoryError()], ids=lambda e: type(e).__name__)
def test_a_failing_shadow_never_touches_the_output(monkeypatch, fault):
  _, old, _ = run("old")

  def cycle(self, *a):
    raise fault

  monkeypatch.setattr(wiring.WorldPipe, "cycle", cycle)
  d, shadow, _ = run("shadow")
  assert shadow == old and d.world.errors > 0 and d.counters.core_errors == 0


def test_a_slow_shadow_never_delays_the_output(monkeypatch):
  def cycle(self, *a):
    time.sleep(0.4)
    return fake_cycle(self, *a)

  monkeypatch.setattr(wiring.WorldPipe, "cycle", cycle)
  took = []

  def spy(d):
    apply = d.world.apply

    def timed(*a):
      t = time.perf_counter()
      got = apply(*a)
      took.append(time.perf_counter() - t)
      return got

    d.world.apply = timed

  _, old, _ = run("old")
  d, shadow, _ = run("shadow", spy=spy)
  assert shadow == old and len(took) > 8 and max(took) < 0.2 and d.world.dropped > 0


def test_a_shadow_over_its_time_budget_stops_after_the_picture_and_the_output_is_old(monkeypatch):
  _, old, _ = run("old")

  def spy(d):
    ticks = iter(range(10**6))
    d.world.pipe.clock = lambda: float(next(ticks))        # every look at the clock is a second later

  d, shadow, _ = run("shadow", threaded=False, pipe="python", spy=spy)
  assert shadow == old and d.world.pipe.overruns > 0 and d.world.errors == 0


# ---------------------------------------------------------------- new
def test_new_publishes_the_new_tracker(monkeypatch):
  monkeypatch.setattr(wiring.WorldPipe, "cycle", fake_cycle)
  d, _, msgs = run("new")
  p = msgs[-1].podTracks
  assert str(p.left.state) == "occupied" and list(p.left.occupyingIds) == [MADE_UP_ID] and [t.id for t in p.tracks] == [MADE_UP_ID]
  assert d.counters.core_errors == 0 and d.world.record is None


@pytest.mark.parametrize("mode", ["new", "shadow"])
def test_the_near_edge_signal_of_the_old_core_passes_through_the_switch(monkeypatch, mode):
  """there is one near-edge signal, the old core's: the new tracker neither computes a second one nor drops it."""
  given = dict(left=NearEdgeOut(valid=True, dist=1.5, sigma=0.2, x_from=0.0, x_to=2.0, age=0.1, id=7, source="trackedEdge", reason="none", pictures=12))
  monkeypatch.setattr(wiring.WorldPipe, "cycle", fake_cycle)
  seen = []

  def spy(d):
    apply = d.world.apply

    def wrapped(old, *a):
      old = replace(old, near=dict(given))
      got = apply(old, *a)
      seen.append(got.near)
      return got

    d.world.apply = wrapped

  _, _, msgs = run(mode, spy=spy)
  assert seen and all(n == given for n in seen)
  o = msgs[-1].podTracks.nearEdgeLeft
  assert o.valid and str(o.reason) == "none" and str(o.source) == "trackedEdge" and (o.id, o.pictures) == (7, 12)
  assert (round(o.dist, 3), round(o.sigma, 3), round(o.xFrom, 3), round(o.xTo, 3)) == (1.5, 0.2, 0.0, 2.0)


def test_new_carries_no_evidence_as_the_reason_and_loses_the_cause(monkeypatch):
  def cycle(self, *a):
    return [], {"left": ZoneAnswer("unknown", "noEvidence", True, 0.1, (), 0.0)}, ("left",)

  monkeypatch.setattr(wiring.WorldPipe, "cycle", cycle)
  _, _, msgs = run("new")
  z = msgs[-1].podTracks.left
  assert str(z.state) == "occupied" and str(z.reason) == "noEvidence"


def test_new_with_a_failed_tracker_reads_unknown_and_restarts_both(monkeypatch):
  def cycle(self, *a):
    raise N.NativeWorldFailed("publish: the native tracker failed (-3)")

  monkeypatch.setattr(wiring.WorldPipe, "cycle", cycle)
  resets = []
  d, _, msgs = run("new", spy=lambda d: setattr(d.world, "reset", lambda: resets.append(1)))
  assert d.counters.core_errors > 0 and len(resets) > 0
  assert all(str(m.podTracks.left.state) == "unknown" and not list(m.podTracks.tracks) for m in msgs[-5:])


def test_new_has_no_time_budget():
  d = U.new_daemon()
  d.set_tracker_mode("new", pipe=None)
  assert d.world.pipe.budget_s is None
  d.set_tracker_mode("shadow", isolate=False)
  assert d.world.pipe.budget_s == wiring.SHADOW_BUDGET_S
  d.world.close()


# ---------------------------------------------------------------- no usable C++ library
def missing(monkeypatch, tmp_path):
  def find():
    raise core.NativeTrackerUnavailable("libpodtrack.so not found")
  monkeypatch.setattr(core, "_lib", None)
  monkeypatch.setattr(core, "_find_lib", find)


def wrong_processor(monkeypatch, tmp_path):
  other = 0xB7 if N.platform.machine() == "x86_64" else 0x3E
  p = tmp_path / "libpodtrack.so"
  p.write_bytes(b"\x7fELF\x02\x01\x01" + bytes(9) + b"\x03\x00" + other.to_bytes(2, "little") + bytes(64))
  monkeypatch.setattr(core, "_lib", None)
  monkeypatch.setattr(core, "_find_lib", lambda: p)


def stale(monkeypatch, tmp_path):
  monkeypatch.setattr(core, "_lib", object())
  monkeypatch.setattr(core, "lib", lambda: object())                 # no pw_abi


def bad_config(monkeypatch, tmp_path):
  from openpilot.starpilot.sidepod.track.world.config import WorldConfig
  monkeypatch.setattr(wiring, "WorldConfig", lambda: WorldConfig(cells_along=12))


@pytest.mark.parametrize("mode", ["new", "shadow"])
@pytest.mark.parametrize("why", [missing, wrong_processor, stale, bad_config])
def test_without_a_usable_library_shadow_publishes_the_old_output_and_new_publishes_unknown_and_it_is_logged_once(monkeypatch, tmp_path, mode, why):
  why(monkeypatch, tmp_path)
  _, old, _ = run("old")          # with the same library trouble: today's tracker may be on its own Python fallback then
  for name in ("cycle", "_build_front", "_new_tracker"):
    monkeypatch.setattr(wiring.WorldPipe, name, boom)                # the Python reference never stands in
  monkeypatch.setattr(wiring, "WorldTracker", boom)
  log, pairs = [], []

  def spy(d):
    assert d.world.pipe is None and d.world.thread is None
    d.world.log = log.append
    watch(pairs)(d)

  from openpilot.starpilot.sidepod.podlog.log import podlog
  monkeypatch.setattr(podlog, "info", log.append)                    # the line of the constructor
  d, out, msgs = run(mode, spy=spy, record_dir=str(tmp_path / "rec"))
  assert len(pairs) > 8 and d.counters.core_errors == 0
  if mode == "shadow":
    assert out == old and all(o is got for o, got in pairs)
  else:
    assert {str(m.podTracks.left.state) for m in msgs} == {"unknown"} and not any(len(m.podTracks.tracks) for m in msgs)
  said = [line for line in log if "tracker" in line]
  assert len(said) == 1 and ("old tracker's output is published" if mode == "shadow" else "published as unknown") in said[0], log
  assert not (tmp_path / "rec").exists()


def test_the_wrong_processor_message_says_which(monkeypatch, tmp_path):
  wrong_processor(monkeypatch, tmp_path)
  with pytest.raises(N.NativeWorldUnavailable, match="built for (aarch64|x86_64), this machine is"):
    N.load()


# ---------------------------------------------------------------- the shadow record
def read_record(folder):
  out = []
  for p in sorted(Path(folder).glob("shadow_*.jsonl.gz")):
    with gzip.open(p, "rt") as f:
      out += [json.loads(line) for line in f]
  return out


def test_shadow_records_both_answers_and_positions(monkeypatch, tmp_path):
  monkeypatch.setattr(wiring.WorldPipe, "cycle", fake_cycle)
  pairs = []
  d, _, _ = run("shadow", threaded=False, spy=watch(pairs), record_dir=str(tmp_path))
  got = read_record(tmp_path)
  assert len(got) == len(pairs) > 8
  r, old = got[-1], pairs[-1][0]
  assert r["t"] == round(old.t_ref if old.t_ref is not None else r["t"], 4)
  assert r["new"]["zones"]["left"] == ["occupied", "vehicle", 0, [MADE_UP_ID], 0.5, 0.9, ""]
  assert r["new"]["tracks"] == [[MADE_UP_ID, 0, -5.0, 3.0, 0.0, 4.5, 1.8, 2.0, 0.9, 1, 1]]
  assert r["old"]["zones"]["left"][0] == old.zones["left"].state
  assert [[k[0] for k in line["old"]["tracks"]] for line in got] == [[k.id for k in o.tracks] for o, _ in pairs]
  assert any(line["old"]["tracks"] for line in got)                    # else the positions of the old tracker are not proven recorded
  assert r["old"]["tracks"][0][2] == round(old.tracks[0].x, 3)
  assert r["err"] == 0 and r["over"] == 0 and "drop" in r


def test_shadow_records_a_failure(monkeypatch, tmp_path):
  monkeypatch.setattr(wiring.WorldPipe, "cycle", boom)
  run("shadow", threaded=False, record_dir=str(tmp_path))
  assert read_record(tmp_path)[-1]["fail"] == "RuntimeError: boom"


def test_a_record_that_cannot_be_made_is_not_a_tracker_error(monkeypatch, tmp_path):
  monkeypatch.setattr(wiring.WorldPipe, "cycle", fake_cycle)
  monkeypatch.setattr(wiring, "record_of", boom)
  resets = []
  d, _, _ = run("shadow", threaded=False, record_dir=str(tmp_path),
                spy=lambda d: monkeypatch.setattr(d.world.pipe, "reset", lambda: resets.append(1)))
  assert d.world.errors == 0 and not resets and d.world.record.dead and d.world.last is not None


def test_shadow_record_goes_to_the_pod_log_folder(monkeypatch, tmp_path):
  monkeypatch.setenv("POD_LOG_ROOT", str(tmp_path))
  monkeypatch.setattr(wiring.WorldPipe, "cycle", fake_cycle)
  run("shadow", threaded=False)
  assert read_record(tmp_path / "log")


def test_shadow_record_keeps_to_its_size(monkeypatch, tmp_path):
  monkeypatch.setattr(wiring, "RECORD_FILE_BYTES", 2000)
  monkeypatch.setattr(wiring, "RECORD_TOTAL_BYTES", 5000)
  rec = wiring.ShadowRecorder(str(tmp_path))
  rng = np.random.default_rng(1)
  for i in range(200):
    rec.add(dict(t=i, x=rng.random(20).tolist()))
    rec.flush()
  files = list(tmp_path.glob("shadow_*.jsonl.gz"))
  assert 2 <= len(files) and sum(p.stat().st_size for p in files) <= 5000 and max(p.stat().st_size for p in files) <= 2000
  assert [r["t"] for r in read_record(tmp_path) if r["t"] == 199]        # the newest is kept
  second = wiring.ShadowRecorder(str(tmp_path))                           # a new start never appends to an old file
  before = {p: p.stat().st_size for p in tmp_path.glob("shadow_*.jsonl.gz")}
  second.add(dict(t=1000))
  second.flush()
  assert second.path not in map(str, before)


def test_shadow_record_stops_after_a_write_error_and_says_so_once(tmp_path):
  (tmp_path / "f").write_text("a file, not a folder")
  log = []
  rec = wiring.ShadowRecorder(str(tmp_path / "f"), log.append)
  for i in range(3):
    rec.add(dict(t=i))
    rec.flush()
  assert rec.dead and len(log) == 1


def test_shadow_record_is_not_written_to_a_full_disk(monkeypatch, tmp_path):
  monkeypatch.setattr(wiring, "RECORD_MIN_FREE", 1 << 62)
  rec = wiring.ShadowRecorder(str(tmp_path))
  rec.add(dict(t=1))
  rec.flush()
  assert not list(tmp_path.iterdir()) and not rec.dead


# ---------------------------------------------------------------- the calls of the native pipe on the C interface
class Spy:
  """the library, with every pw_* call noted; `answer` replaces the return value of a function."""

  def __init__(self, lib):
    self.lib, self.calls, self.answer = lib, [], {}

  def __getattr__(self, name):
    f = getattr(self.lib, name)
    if not name.startswith("pw_") or name.startswith(("pw_config", "pw_rules")):
      return f

    def call(*a):
      got = f(*a)
      note = [name]
      if name == "pw_set_camera":
        c = a[1]._obj
        note += [c.side, c.view, a[2]]
      elif name == "pw_remove_camera":
        note += [a[1], a[2]]
      elif name == "pw_create_rules":
        note += [a[1]]
      elif name == "pw_frame":
        p = a[1]._obj
        note += [p.side, p.view, p.n_dets, p.n_lines, p.edge[0].kind, p.edge[1].kind]
      self.calls.append(tuple(note))
      return self.answer.get(name, got)

    return call

  def taken(self):
    got, self.calls = self.calls, []
    return got


def cycles_of(name="edge"):
  """the arguments of cycle() for every step of a scene, as world_compare makes them."""
  seen = []

  class Keep:
    def cycle(self, *a):
      seen.append(a)

    def reset(self):
      pass

  list(WC.run(S.scene(name), Keep()))
  return seen


def spied():
  pipe = N.NativeWorldPipe()
  pipe.lib = spy = Spy(pipe.lib)
  return pipe, spy


def frames_of(calls):
  return [c for c in calls if c[0] == "pw_frame"]


def test_the_pipe_makes_one_handle_loads_its_cameras_and_gives_every_picture():
  pipe, spy = spied()
  steps = cycles_of("edge")
  for args in steps[:30]:
    pipe.cycle(*args)
  calls = spy.taken()
  assert calls[:3] == [("pw_create_rules", 1), ("pw_set_camera", 0, 0, N.REFINE), ("pw_set_camera", 0, 1, N.REFINE)]
  assert not [c for c in calls[3:] if c[0] in ("pw_create_rules", "pw_set_camera", "pw_set_zone")]
  want = sum(len(a[0]) for a in steps[:30])
  assert len(frames_of(calls)) == want
  assert {c[2] for c in frames_of(calls)} == {0, 1} and any(c[3] for c in frames_of(calls)) and any(c[4] for c in frames_of(calls))
  assert any(c[5] == N.EDGE_SLOT for c in frames_of(calls)) and all(c[6] == N.EDGE_NONE for c in frames_of(calls))


def test_pipe_rebuilds_as_the_reference_does():
  pipe, spy = spied()
  frames, specs, zone, outl, ego, edges, t_ref = cycles_of("pass")[0]

  def cycle(specs=specs, zone=zone, outl=outl):
    pipe.cycle(frames, specs, zone, outl, ego, edges, t_ref)
    return [c for c in spy.taken() if c[0] not in ("pw_frame", "pw_publish")]

  assert [c[0] for c in cycle()] == ["pw_create_rules", "pw_set_camera", "pw_set_camera"]
  assert cycle() == []
  moved = dict(specs)
  moved[("left", 0)] = WC._spec("left", 0, specs[("left", 0)].model, 1)
  assert cycle(specs=moved) == [("pw_set_camera", 0, 0, N.RESEAT), ("pw_set_camera", 0, 1, N.RESEAT)]
  rear_only = {k: v for k, v in moved.items() if k[1] == 1}
  assert cycle(specs=rear_only) == [("pw_set_camera", 0, 0, N.RESEAT), ("pw_remove_camera", 0, 0), ("pw_set_camera", 0, 1, N.RESEAT)]
  wider = S.zone_of(S.header(zone=dict(S.ZONE, ego_half_width=1.0)))
  assert cycle(specs=rear_only, zone=wider) == [("pw_set_camera", 0, 1, N.RESEAT), ("pw_set_zone",)]
  pipe.reset()
  assert spy.taken() == [("pw_destroy",)]
  assert [c[0] for c in cycle()] == ["pw_create_rules", "pw_set_camera", "pw_set_camera"]


def test_pipe_makes_a_new_handle_when_the_set_of_pods_changes():
  pipe, spy = spied()
  frames, specs, zone, outl, ego, edges, t_ref = cycles_of("both_pods")[0]
  pipe.cycle(frames, {k: v for k, v in specs.items() if k[0] == "left"}, zone, outl, ego, edges, t_ref)
  assert spy.taken()[0] == ("pw_create_rules", 1)
  pipe.cycle(frames, specs, zone, outl, ego, edges, t_ref)
  calls = [c for c in spy.taken() if c[0] not in ("pw_frame", "pw_publish")]
  assert calls == [("pw_create_rules", 3), *[("pw_set_camera", s, v, N.REFINE) for s in (0, 1) for v in (0, 1)], ("pw_destroy",)]


def test_pipe_without_an_outline_does_not_run():
  pipe, spy = spied()
  frames, specs, zone, outl, ego, edges, t_ref = cycles_of("pass")[0]
  none = type(outl)()
  assert pipe.cycle(frames, specs, zone, none, ego, edges, t_ref) is None
  assert pipe.cycle(frames, specs, zone, None, ego, edges, t_ref) is None and spy.taken() == []


@pytest.mark.parametrize("rc,error", [(N.ERR_INTERNAL, N.NativeWorldFailed), (N.ERR_ARG, ValueError), (N.ERR_RANGE, ValueError)])
def test_an_error_code_of_the_library_is_an_exception(rc, error):
  pipe, spy = spied()
  spy.answer["pw_frame"] = rc
  with pytest.raises(error):
    pipe.cycle(*cycles_of("pass")[0])


def test_a_failed_native_tracker_in_shadow_leaves_the_output_alone():
  _, old, _ = run("old")

  def spy(d):
    d.world.pipe.lib = s = Spy(d.world.pipe.lib)
    s.answer["pw_frame"] = N.ERR_INTERNAL

  d, shadow, _ = run("shadow", spy=spy)
  assert shadow == old and d.world.errors > 0 and d.counters.core_errors == 0


def test_a_counter_reset_is_the_references():
  """reset() forgets the counters, as the Python reference's does."""
  pipe, _ = spied()
  pipe.cycle(*cycles_of("pass")[0])
  pipe.reset()
  pipe.cycle(*cycles_of("pass")[0])
  assert set(pipe.trk.stats().values()) == {0}


# ---------------------------------------------------------------- whole runs against the reference (need the tracker halves)
@pytest.mark.xfail(SKELETON, reason="world_step.cpp / world_life.cpp are skeletons (packages 4 and 5)", strict=True)
@pytest.mark.parametrize("scene", ["pass", "edge", "camera_removed", "recalibrate", "set_zone", "reset", "clock", "on_body", "right_pod", "both_pods"])
@pytest.mark.parametrize("rules", [ZoneRules.as_ported(), ZoneRules()], ids=["as_ported", "default"])
def test_the_native_pipe_gives_the_references_answers(scene, rules):
  rep = WC.compare_stream(lambda: S.scene(scene), wiring.WorldPipe(rules=rules), N.NativeWorldPipe(rules=rules), mode="exact")
  assert rep.ok, str(rep)


# ---------------------------------------------------------------- no outline, an outline for a part of the car only, a full list
def run_two_pods(mode, doc, T_ns=1_500 * U.MS, record_dir=None):
  """both pods, a car beside each (seen by that side's rear camera), the body outline `doc` (None: no file)."""
  d = U.new_daemon(prefs=U.prefs(), own_car_mask=True, core_factory=lambda cfg, cal, which=None: podtrackd.make_core(cfg, cal, "native"))
  d.load_calibration = lambda name, serial: calibration.parse(document(serial) if serial == "LSER" else mirrored(document(serial)))
  d.reload_calibrations()
  d.body_outlines = None if doc is None else OM.load_outlines(doc)
  log = []
  d.set_tracker_mode(mode, **(dict(isolate=False, threaded=False, record_dir=record_dir) if mode == "shadow" else {}))
  if d.world is not None:
    d.world.log = log.append
  kx, ky = left_car()[2:4]
  cars = {"left": left_car(), "right": ("car", 0.9, [W - 1 - kx[i] for i in (1, 0, 3, 2, 4)], [ky[i] for i in (1, 0, 3, 2, 4)], [1.0] * 5)}
  out, msgs = [], []

  def tick(t):
    if t % (50 * U.MS) == 0:
      m = d.build(t)
      out.append(raw(m, t))
      msgs.append(m)

  U.feed_stream(d, U.T0, U.T0 + T_ns, yaw_rate=0.0, dets=lambda c, mid: [cars[c[0]]] if c[1] == 1 else [], on_tick=tick)
  if d.world is not None:
    d.world.close()
  return d, out, msgs, log


def both_sides():
  doc = json.loads(EXAMPLE.read_text())
  return dict(doc, outlines=doc["outlines"] + mirrored_outline_doc()["outlines"])


def only(**want):
  return dict(both_sides(), outlines=[o for o in both_sides()["outlines"] if all(o[k] == v for k, v in want.items())])


def not_running(log):
  return [x for x in log if "not running" in x]


PARTS = [pytest.param(None, "no outline: not running", set(), id="no file"),
         pytest.param(only(side="left"), "no outline: not running (right)", {"left"}, id="one side only"),
         pytest.param(dict(both_sides(), outlines=both_sides()["outlines"][:-1]), "no outline: not running (right)", {"left"}, id="one view missing"),
         pytest.param(only(view="front"), "no outline: not running (left, right)", set(), id="no rear views")]


def test_with_both_outlines_both_sides_run(tmp_path):
  """else the tests below would prove nothing."""
  _, old, msgs, _ = run_two_pods("old", None)
  d, new, msgs, log = run_two_pods("new", both_sides())
  assert d.world.pipe.why is None and not not_running(log) and d.world.pipe.trk.sides == ("left", "right") and new != old
  run_two_pods("shadow", both_sides(), record_dir=str(tmp_path))
  lines = read_record(tmp_path)
  assert lines and "status" not in lines[-1] and set(lines[-1]["new"]["zones"]) == {"left", "right"}


@pytest.mark.parametrize("doc,why,ran", PARTS)
def test_new_without_an_outline_for_a_side_publishes_that_side_as_unknown_and_says_so(doc, why, ran):
  _, _, was, _ = run_two_pods("old", doc)
  d, _, msgs, log = run_two_pods("new", doc)
  assert d.counters.core_errors == 0 and len(was) == len(msgs)
  for side in ("left", "right"):
    states = {str(getattr(m.podTracks, side).state) for m in msgs}
    assert (states != {"unknown"}) if side in ran else (states == {"unknown"}), (side, states)     # never the old tracker's answer
  assert len(not_running(log)) == 1 and why in not_running(log)[0] and "published as unknown" in not_running(log)[0], log


@pytest.mark.parametrize("doc,why,ran", PARTS)
def test_shadow_without_an_outline_for_a_side_records_why_and_answers_only_the_sides_that_ran(tmp_path, doc, why, ran):
  _, old, _, _ = run_two_pods("old", doc)
  d, shadow, _, log = run_two_pods("shadow", doc, record_dir=str(tmp_path))
  lines = read_record(tmp_path)
  assert shadow == old and d.world.errors == 0 and len(lines) > 8
  assert all(x["status"] == why for x in lines), {x.get("status") for x in lines}
  assert all(set((x["new"] or {}).get("zones", {})) <= ran for x in lines)
  assert (not ran) == all(x["new"] is None for x in lines)
  assert len(not_running(log)) == 1 and why in not_running(log)[0], log


def test_the_switch_runs_the_cpp_only_with_rules_the_cpp_has():
  """`new` runs the strict set, as the reference's default; as_ported stays available.  A set with a rule the C++ does not have (the two distances of the
  own-car filter) gives no tracker, never a silent downgrade."""
  assert ZoneRules() != ZoneRules.as_ported()
  for rules, want in ((None, ZoneRules()), (ZoneRules(), ZoneRules()), (ZoneRules.as_ported(), ZoneRules.as_ported()),
                      (replace(ZoneRules(), free_dwell_s=0.1), replace(ZoneRules(), free_dwell_s=0.1))):
    w = wiring.Wiring("new", rules=rules)
    assert isinstance(w.pipe, N.NativeWorldPipe) and w.pipe.rules == want
  for name, value in (("inside_margin", 0.3), ("box_clear_margin", 1.5)):
    rules, log = replace(ZoneRules(), **{name: value}), []
    w = wiring.Wiring("new", log=log.append, rules=rules)
    assert w.pipe is None and len(log) == 1 and "safety rules" in log[0] and name in log[0] and "published as unknown" in log[0]
    with pytest.raises(N.NativeWorldUnavailable, match="safety rules"):
      N.NativeWorldPipe(rules=rules)


def test_the_not_running_line_is_logged_once_a_minute():
  log = []
  w = wiring.Wiring("shadow", log=log.append, threaded=False)
  specs = {("left", 0): SimpleNamespace(key=1)}
  for t in (100.0, 100.1, 130.0, 159.9, 160.0, 161.0):
    w._cycle(([], specs, object(), None, [EgoSample(t, speed=1.0, yaw_rate=0.0)], {}, t))
  assert len(not_running(log)) == 2, log


def test_a_full_list_of_128_tracks_in_new_mode_is_published_with_the_zone_answer(monkeypatch):
  views = [TrackView(1000 + i, 0, -30.0 + 0.4 * i, 3.0, 0.0, 4.5, 1.8, 0.0, 0.9, "confirmed", (("left", "rear"),), np.eye(3)) for i in range(128)]

  def cycle(self, *a):
    return views, {"left": ZoneAnswer("occupied", "vehicle", False, 0.5, (views[-1].id,), 0.9)}, ("left",)

  monkeypatch.setattr(wiring.WorldPipe, "cycle", cycle)
  d, _, msgs = run("new")
  p = msgs[-1].podTracks
  assert len(p.tracks) == 128 and str(p.left.state) == "occupied" and list(p.left.occupyingIds) == [1127] and p.tracks[127].id == 1127
  assert d.counters.core_errors == 0 and d.counters.worker_errors == 0 and msgs[-1].valid


# ---------------------------------------------------------------- which camera is which, and which road edge a picture gets
def swapped(serial):
  """the same pod with its cameras wired the other way round: wire camera 0 looks rearwards, camera 1 forwards (a right pod is wired so)."""
  doc = document(serial)
  for c in doc["cameras"]:
    c["cam"] = 1 - c["cam"]
  return doc


@pytest.mark.parametrize("mode", ["new", "shadow"])
def test_the_new_path_takes_front_and_rear_from_the_calibration_not_from_the_wire_number(tmp_path, mode):
  """today's tracker's only source (calsnap CamSpec.forward, from the camera's rotation in force).  A car behind us, seen by the rear-looking
  camera; in the second run the pod calibration says it is wire camera 0 that looks rearwards (as on a right pod)."""
  got = {}
  cal = calibration.parse(document())
  # the outline of the FRONT view covers where the rear camera sees the car: whoever takes that camera for the front one loses it
  kx, ky = left_car()[2:4]
  body = json.loads(EXAMPLE.read_text())
  u0, u1, v0, v1 = min(kx) - 5, max(kx) + 5, min(ky) - 5, max(ky) + 5
  next(o for o in body["outlines"] if o["view"] == "front")["polygons"].append([[u0, v0], [u1, v0], [u1, v1], [u0, v1]])
  for name, cam in (("normal", 1), ("swapped", 0)):
    d = U.new_daemon(prefs=U.prefs(right=None), own_car_mask=True, core_factory=lambda c, cal, which=None: podtrackd.make_core(c, cal, "native"))
    d.load_calibration = lambda n, serial: calibration.parse(document(serial))
    d.reload_calibrations()
    d.body_outlines = OM.load_outlines(body)
    if name == "swapped":
      cams = {k: (tuple(cal.cameras[1 - k].rotation().ravel()), 100.0, 0) for k in (0, 1)}
      d.pcal["LSER"] = calsnap.PodRec("LSER", "calibrated", "left", True, 1, tuple(cal.cameras[0].position), cams, U.T0 + 10**11)
      d._rekey(U.T0)
    d.set_tracker_mode(mode, **(dict(isolate=False, threaded=False, record_dir=str(tmp_path / name)) if mode == "shadow" else {}))
    car, msgs = left_car(), []
    U.feed_stream(d, U.T0, U.T0 + 1_500 * U.MS, cameras=(("left", 0), ("left", 1)), link_pods=[dict(serial="LSER")], yaw_rate=0.0,
                  dets=lambda c, mid, cam=cam, car=car: [car] if c[1] == cam else [],
                  on_tick=lambda t, d=d, msgs=msgs: msgs.append(d.build(t)) if t % (50 * U.MS) == 0 else None)
    d.world.close()
    if mode == "new":
      p = msgs[-1].podTracks
      got[name] = (str(p.left.state), [(round(o.x, 6), round(o.y, 6)) for o in p.tracks], [o.seenByMask for o in p.tracks])
    else:
      new = read_record(tmp_path / name)[-1]["new"]
      got[name] = (new["zones"]["left"][0], [t[2:4] for t in new["tracks"]], None)
  assert got["normal"][0] == got["swapped"][0] == "occupied", got
  assert len(got["normal"][1]) == 1 and np.allclose(got["swapped"][1], got["normal"][1], atol=0.05), got      # the two cameras expose 11 ms apart
  if mode == "new":
    assert got["normal"][2] == [2] and got["swapped"][2] == [1]          # the published camera bit is the wire camera: l1, then l0


def test_every_picture_of_a_cycle_gets_the_road_edge_of_that_cycles_old_output(monkeypatch):
  """the old core has stepped on the cycle before the new tracker runs: its edge slot then is the newest there is, for every picture of the cycle
  (not the slot of the cycle before, as a replay that feeds picture by picture would have it)."""
  seen, cycles = [], []

  class Spy:
    def __init__(self, zone, sides, *a, **k):
      self.sides, self.t, self.published = sides, None, {}

    def frame(self, pic):
      self.t = pic.t
      seen.append(pic.edges)

    def publish(self, t_ref, pose):
      return []

  monkeypatch.setattr(wiring.WorldPipe, "_new_tracker", lambda self, zone, sides: Spy(zone, sides))
  pipe = wiring.WorldPipe()
  w = wiring.Wiring("new", pipe=pipe)

  def spy(d):
    apply = d.world.apply

    def wrapped(old, *a):
      before = len(seen)
      edges = [b for b in old.edges if b.key == "EL"]
      got = apply(old, *a)
      cycles.append((edges, seen[before:]))
      return got

    d.world.apply = wrapped

  d, _, _ = run("new", spy=lambda d: (setattr(d, "world", w), spy(d)))
  assert sum(len(p) >= 2 for _, p in cycles) > 4
  for edges, pictures in cycles:
    for got in pictures:
      assert set(got) == ({"left"} if edges else set())
      if edges:
        assert np.array_equal(got["left"][1], np.array(edges[0].y), equal_nan=True)


def test_shadow_with_a_failing_input_step_publishes_the_old_bytes():
  _, old, _ = run("old")

  def spy(d):
    def boom(*a):
      raise RuntimeError("no inputs")
    d._world_inputs = boom

  d, out, _ = run("shadow", spy=spy)
  assert out == old and d.world.errors > 0 and d.counters.core_errors == 0


def test_the_unknown_reason_numbers_are_fixed():
  """the numbers go over the wire and are read by other programs: a number is never moved or used again."""
  from openpilot.cereal import custom
  zone = custom.PodTracks.Zone
  assert dict(zone.UnknownReason.schema.enumerants) == dict(none=0, disconnected=1, stale=2, unsynced=3, uncalibrated=4, fault=5, warmup=6,
                                                         ego=7, hidden=8, occluded=9, noEvidence=10, noView=11, unconfirmed=12)
  assert dict(zone.Sight.schema.enumerants) == {"none": 0, "alive": 1, "assumed": 2}
  assert dict(zone.State.schema.enumerants) == dict(unknown=0, free=1, occupied=2)
