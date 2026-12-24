"""The shadow in its own process (track/world/shadow_proc.py): a crash, a hang or a slow new tracker never changes or delays today's output."""
import os
import sys
import time

import pytest

from openpilot.starpilot.sidepod.tests import test_world_native_wiring as NW
from openpilot.starpilot.sidepod.track.world import shadow_proc as SP
from openpilot.starpilot.sidepod.track.world.wiring import Wiring, make_wiring

# a child whose new tracker does `body` instead of a cycle.  prctl: no core dump of the deliberate crash
BROKEN = """import ctypes, os, sys, time
ctypes.CDLL(None).prctl(4, 0)
from openpilot.starpilot.sidepod.track.native.world import NativeWorldPipe
from openpilot.starpilot.sidepod.track.world import shadow_proc
def cycle(self, *a):
  {body}
NativeWorldPipe.cycle = cycle
sys.exit(shadow_proc.main())
"""


def lockstep(log, took=None, wait=True):
  """spy for NW.run: keep the log, time apply(), and let the child answer each cycle before the next one is fed."""
  def install(d):
    w = d.world
    assert isinstance(w, SP.IsolatedShadow)
    w.log = log.append
    apply = w.apply

    def wrapped(old, *a):
      t = time.perf_counter()
      got = apply(old, *a)
      if took is not None:
        took.append(time.perf_counter() - t)
      assert got is old
      if wait:
        assert w.wait_idle(30.0)
      return got

    w.apply = wrapped
  return install


def off_lines(log):
  return [x for x in log if "shadow is off" in x]


def test_the_products_shadow_runs_in_a_child_and_tests_can_keep_it_in_process():
  w = make_wiring("shadow")
  assert isinstance(w, SP.IsolatedShadow) and w.proc.pid != os.getpid()
  w.close()
  assert w.proc.returncode == 0 and not w.dead
  for kw in (dict(mode="new"), dict(mode="shadow", threaded=False), dict(mode="shadow", isolate=False)):
    w = make_wiring(kw.pop("mode"), **kw)
    assert isinstance(w, Wiring)
    w.close()
  with pytest.raises(ValueError):
    make_wiring("new", isolate=True)


def test_child_shadow_publishes_the_old_bytes_and_records_what_the_in_process_shadow_records(tmp_path):
  _, old, _ = NW.run("old")
  log = []
  d, out, _ = NW.run("shadow", isolate=True, record_dir=str(tmp_path / "child"), spy=lockstep(log))
  assert out == old and d.world.errors == 0 and not off_lines(log) and d.world.done > 8
  NW.run("shadow", threaded=False, record_dir=str(tmp_path / "in"))
  a, b = NW.read_record(tmp_path / "child"), NW.read_record(tmp_path / "in")
  assert len(a) > 8 and a == b and any(line["new"] and line["new"]["tracks"] for line in a)


@pytest.mark.parametrize("body,sign", [("ctypes.string_at(0)", "SIGSEGV"), ("os.abort()", "SIGABRT"), ("os._exit(7)", "exit status 7")])
def test_a_crash_of_the_new_tracker_leaves_the_output_alone(monkeypatch, body, sign):
  _, old, _ = NW.run("old")
  monkeypatch.setattr(SP, "CHILD", [sys.executable, "-c", BROKEN.format(body=body)])
  log = []
  d, out, _ = NW.run("shadow", isolate=True, spy=lockstep(log))
  assert out == old and d.counters.core_errors == 0
  assert d.world.dead and len(off_lines(log)) == 1 and sign in off_lines(log)[0], log
  assert d.world.proc.poll() is not None


def test_a_hung_new_tracker_is_killed_and_the_output_is_old(monkeypatch):
  _, old, _ = NW.run("old")
  monkeypatch.setattr(SP, "CHILD", [sys.executable, "-c", BROKEN.format(body="time.sleep(1000)")])
  monkeypatch.setattr(SP, "HANG_S", 2.0)
  log, took = [], []

  def spy(d):
    d.world.hang_s = 2.0
    lockstep(log, took, wait=False)(d)
    apply = d.world.apply

    def slow_feed(old_out, *a):        # the made-up drive runs faster than real time: give the watchdog its seconds
      time.sleep(0.4)
      return apply(old_out, *a)

    d.world.apply = slow_feed

  monkeypatch.setattr(SP, "CLOSE_S", 0.5)
  d, out, _ = NW.run("shadow", isolate=True, spy=spy)
  assert out == old and max(took) < 0.1
  assert d.world.dead and len(off_lines(log)) == 1 and "did not answer" in off_lines(log)[0], log
  d.world.proc.wait(5.0)


def test_a_slow_new_tracker_never_delays_the_caller(monkeypatch):
  _, old, _ = NW.run("old")
  monkeypatch.setattr(SP, "CHILD", [sys.executable, "-c", BROKEN.format(body="time.sleep(0.3)")])
  monkeypatch.setattr(SP, "CLOSE_S", 0.5)
  log, took = [], []
  d, out, _ = NW.run("shadow", isolate=True, spy=lockstep(log, took, wait=False))
  assert out == old and len(took) > 8 and max(took) < 0.1 and d.world.dropped > 0


def test_a_child_that_cannot_be_started_is_said_once(monkeypatch):
  _, old, _ = NW.run("old")
  monkeypatch.setattr(SP, "CHILD", ["/no/such/python"])
  d, out, _ = NW.run("shadow", isolate=True)
  assert out == old and d.world.dead and d.world.errors == 1


def reset_at(n_th, then=None):
  """spy: the daemon drops its core before the n-th cycle."""
  def install(d):
    if then is not None:
      then(d)
    apply, n = d.world.apply, []

    def with_reset(old, *a):
      n.append(1)
      if len(n) == n_th:
        d.world.reset()
      return apply(old, *a)

    d.world.apply = with_reset
  return install


def test_reset_reaches_the_child(tmp_path):
  NW.run("shadow", isolate=True, record_dir=str(tmp_path / "child"), spy=reset_at(8, lockstep([])))
  NW.run("shadow", threaded=False, record_dir=str(tmp_path / "in"), spy=reset_at(8))
  NW.run("shadow", threaded=False, record_dir=str(tmp_path / "none"))
  a, b, without = (NW.read_record(tmp_path / k) for k in ("child", "in", "none"))
  assert a == b and a != without      # the restart shows in the new tracker's answers, the same way in both
