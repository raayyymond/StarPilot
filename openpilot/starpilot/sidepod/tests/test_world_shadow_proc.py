"""The shadow in its own process (track/world/shadow_proc.py): a crash, a hang or a slow new tracker never changes or delays today's output."""
import os
import pickle
import signal
import subprocess
import sys
import time
from types import SimpleNamespace

import pytest

from openpilot.starpilot.sidepod.tests import test_world_native_wiring as NW
from openpilot.starpilot.sidepod.track.world import shadow_proc as SP, wiring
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


def no_budget(monkeypatch):
  """the record comparisons need both shadows to see every picture: on a loaded machine the 50 ms budget would cut a cycle short in one of them."""
  monkeypatch.setattr(wiring, "SHADOW_BUDGET_S", 1e9)
  patch = "__import__('openpilot.starpilot.sidepod.track.world.wiring', fromlist=['x']).__dict__.update(SHADOW_BUDGET_S=1e9) or runpy.run_module("
  monkeypatch.setattr(SP, "CHILD", [*SP.CHILD[:2], SP.CHILD[2].replace("runpy.run_module(", patch)])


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


def test_child_shadow_publishes_the_old_bytes_and_records_what_the_in_process_shadow_records(monkeypatch, tmp_path):
  no_budget(monkeypatch)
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


def test_reset_reaches_the_child(monkeypatch, tmp_path):
  no_budget(monkeypatch)
  NW.run("shadow", isolate=True, record_dir=str(tmp_path / "child"), spy=reset_at(8, lockstep([])))
  NW.run("shadow", threaded=False, record_dir=str(tmp_path / "in"), spy=reset_at(8))
  NW.run("shadow", threaded=False, record_dir=str(tmp_path / "none"))
  a, b, without = (NW.read_record(tmp_path / k) for k in ("child", "in", "none"))
  assert a == b and a != without      # the restart shows in the new tracker's answers, the same way in both


# ---------------------------------------------------------------- the child never outlives podtrackd
# The real podtrackd.main() in an interpreter of its own (sockets replaced, one made-up cycle handed to the shadow every 0.1 s), then stopped.
# After main has ended that interpreter stays alive, so a stop path that forgets the child is seen: the parent-death signal cannot hide it.
BODIES = {"hung": BROKEN.format(body="time.sleep(1000)"), "busy": BROKEN.format(body="while True: pass"),
          # the product's own start line, stuck before the module's imports
          "stuck at start": SP.CHILD[2].replace("runpy.run_module(", "__import__('time').sleep(1000) or runpy.run_module(")}


def podtrackd_with_a_broken_shadow(kind, how):
  from openpilot.cereal import messaging
  from openpilot.starpilot.sidepod import podtrackd, supervisor
  signal.signal(signal.SIGINT, signal.default_int_handler)
  SP.CHILD = [sys.executable, "-c", BODIES[kind]]

  class PubMaster:
    def __init__(self, services):
      pass

    def send(self, service, message):
      pass

  messaging.sub_sock = lambda service, **kw: service
  messaging.drain_sock = lambda s: []
  messaging.PubMaster = PubMaster
  tick, sent = podtrackd.PodTrackDaemon.safe_tick, [0.0, 0]
  old = SimpleNamespace(tracks=[], zones={}, edges=[], t_ref=None)

  def safe_tick(self, now):
    tick(self, now)
    if time.monotonic() - sent[0] > 0.1:
      sent[0], sent[1] = time.monotonic(), sent[1] + 1
      self.world.apply(old, [], {}, None, None, [], sent[1] * 0.1)
      if sent[1] == 3:
        print("child", self.world.proc.pid, flush=True)
      if sent[1] == 8 and how == "error":
        raise KeyError("the main loop fails")

  podtrackd.PodTrackDaemon.safe_tick = safe_tick
  try:
    supervisor.pod_launcher("openpilot.starpilot.sidepod.entry_podtrackd", "podtrackd")
  except KeyError:
    pass
  print("ended", flush=True)
  time.sleep(60)


def running(pid):
  try:
    with open(f"/proc/{pid}/stat") as f:
      return f.read().rsplit(")", 1)[1].split()[0] not in "ZX"
  except OSError:
    return False


def gone_within(pid, seconds):
  end = time.monotonic() + seconds
  while running(pid):
    if time.monotonic() > end:
      return False
    time.sleep(0.02)
  return True


@pytest.mark.parametrize("kind,how", [(k, h) for k in ("hung", "busy", "stuck at start", "stopped") for h in ("SIGKILL", "SIGTERM")]
                         + [("busy", "SIGINT"), ("hung", "error")])
def test_the_shadow_child_never_outlives_podtrackd(tmp_path, kind, how):
  code = ("from openpilot.starpilot.sidepod.tests.test_world_shadow_proc import podtrackd_with_a_broken_shadow as run; "
          f"run({'hung' if kind == 'stopped' else kind!r}, {how!r})")
  env = {**os.environ, "SIDEPOD_PROC": "1", "PODTRACKD_TRACKER": "shadow", "POD_LOG_ROOT": str(tmp_path / "podlog")}
  parent = subprocess.Popen([sys.executable, "-c", code], env=env, stdout=subprocess.PIPE, stderr=open(tmp_path / "parent.err", "w"), text=True)
  child = None
  try:
    line = parent.stdout.readline().split()
    assert line and line[0] == "child", (tmp_path / "parent.err").read_text()[-3000:]
    child = int(line[1])
    time.sleep(1.0)                       # it is inside its broken cycle now
    assert running(child)
    if kind == "stopped":
      os.kill(child, signal.SIGSTOP)
    if how != "error":
      os.kill(parent.pid, getattr(signal, how))
    if how == "SIGKILL":
      parent.wait(10.0)
    else:
      assert parent.stdout.readline().strip() == "ended"
      assert parent.poll() is None        # still alive: the child went because main ended it
    assert gone_within(child, 3.0), f"the {kind} child is still running after {how}"
  finally:
    parent.kill()
    parent.wait(10.0)
    if child is not None and running(child):
      os.kill(child, signal.SIGKILL)


# The real podtrackd.main() in an interpreter that imports nothing of the new tracker itself: the sockets are replaced, the first tick reports what
# main() has set up and ends it.
MAIN_REPORT = """
import subprocess, sys
from openpilot.cereal import messaging
from openpilot.starpilot.sidepod import podtrackd, supervisor
started, popen = [], subprocess.Popen.__init__

def counted(self, *a, **kw):
  started.append(a[0] if a else kw.get("args"))
  popen(self, *a, **kw)

class PubMaster:
  def __init__(self, services):
    pass

  def send(self, service, message):
    pass

def safe_tick(self, now):
  world = "none" if self.world is None else self.world.mode
  loaded = sorted(m.rsplit(".", 1)[-1] for m in sys.modules if m.endswith((".world.wiring", ".world.shadow_proc", ".native.world")))
  children = sum("shadow_proc" in str(c) for c in started)
  print("REPORT", world, ",".join(loaded) or "none", children, flush=True)
  raise KeyError("done")

subprocess.Popen.__init__ = counted
messaging.sub_sock = lambda service, **kw: service
messaging.drain_sock = lambda s: []
messaging.PubMaster = PubMaster
podtrackd.PodTrackDaemon.safe_tick = safe_tick
try:
  supervisor.pod_launcher("openpilot.starpilot.sidepod.entry_podtrackd", "podtrackd")
except KeyError:
  pass
"""


def main_report(tmp_path, mode):
  env = {k: v for k, v in os.environ.items() if k != "PODTRACKD_TRACKER"}
  env.update(SIDEPOD_PROC="1", POD_LOG_ROOT=str(tmp_path / "podlog"))
  if mode is not None:
    env["PODTRACKD_TRACKER"] = mode
  p = subprocess.run([sys.executable, "-c", MAIN_REPORT], env=env, capture_output=True, text=True, timeout=60)
  lines = [x.split()[1:] for x in p.stdout.splitlines() if x.startswith("REPORT ")]
  assert len(lines) == 1, (p.returncode, p.stdout[-2000:], p.stderr[-2000:])
  return lines[0]


def test_main_without_the_switch_makes_no_new_tracker_and_no_child(tmp_path):
  assert main_report(tmp_path, None) == ["none", "none", "0"]


def test_main_with_the_switch_set_is_seen_by_the_same_report(tmp_path):
  assert main_report(tmp_path, "shadow")[0] == "shadow"     # the check above can fail


def test_the_childs_loop_stops_when_its_parent_is_not_the_one_that_configured_it(tmp_path):
  """the second net under the parent-death signal: messages still in the pipe are not worked on for a parent that is gone."""
  def framed(message):
    data = pickle.dumps(message)
    return SP.HEAD.pack(len(data)) + data

  cycle = ("cycle", ([], {}, None, [], {}, 0.1), SimpleNamespace(tracks=[], zones={}), 0)
  for parent, answered in ((os.getpid(), 1), (os.getpid() + 10**7, 0)):
    out = subprocess.run(SP.CHILD, input=framed(("config", None, str(tmp_path), parent)) + framed(cycle), capture_output=True, timeout=60)
    assert out.returncode == 0 and out.stdout.count(b"A\n") == answered, out.stderr[-2000:]
