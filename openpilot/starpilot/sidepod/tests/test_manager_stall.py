"""`manager_tick` runs inside the stock manager's loop: whatever it has to do, it never waits. openpilot raises `commIssue` (and disengages) after
5 s without `managerState`, so a supervisor that is slow or unwilling to stop must be handled across ticks."""
import json
import os
import signal
import stat
import subprocess
import sys
import threading
import time
from pathlib import Path

import pytest

from openpilot.common import pod_isolation
from openpilot.starpilot.sidepod import preferences, stock_api

PREFS = {"version": 1, "enabled": True, "mode": "active", "video": "record", "codec": "h265", "ml": True, "imu": True, "linkBudgetKbps": 120000,
         "blockLaneChange": False, "asymmetryNs": 0, "pods": {}}
TICK_BOUND_S = 0.5                                  # far above a fork + exec, far below the 5 s of the manager's alive limit
# a supervisor that will not die by SIGINT (it says when its handler is in place)
STUBBORN = "import pathlib, signal, sys, time; signal.signal(signal.SIGINT, signal.SIG_IGN); pathlib.Path(sys.argv[1]).touch(); time.sleep(120)"


class FakeParams:
  def __init__(self, path):
    self.path = path

  def get_param_path(self, key):
    return str(self.path)


class Rig:
  def __init__(self, tmp_path, monkeypatch):
    self.tmp = tmp_path
    self.params = FakeParams(tmp_path / "SidePodPreferences")
    self.children: list[subprocess.Popen] = []
    self.ticks: list[float] = []
    real = subprocess.Popen

    def popen(argv, **kwargs):
      assert not [c for c in self.children if c.poll() is None], "a new supervisor while the old one lives"
      ready = tmp_path / f"ready{len(self.children)}"
      self.children.append(real([sys.executable, "-c", STUBBORN, str(ready)], start_new_session=True))
      return self.children[-1]

    monkeypatch.setenv("POD_LOG_ROOT", str(tmp_path / "podlog"))
    popen.__wrapped__ = real
    monkeypatch.setattr(stock_api.subprocess, "Popen", popen)
    monkeypatch.setattr(stock_api, "_state", {"proc": None, "died_at": -1e9, "stop_at": None, "blindspot": None})

  def put(self, enabled=True):
    self.params.path.write_text(json.dumps({**PREFS, "enabled": enabled}))

  def tick(self):
    t0 = time.monotonic()
    stock_api.manager_tick(False, self.params)
    self.ticks.append(time.monotonic() - t0)

  def wait_ready(self):
    ready = self.tmp / f"ready{len(self.children) - 1}"
    end = time.monotonic() + 20
    while not ready.exists():
      assert time.monotonic() < end, "the stand-in supervisor did not come up"
      time.sleep(0.01)

  def close(self):
    for c in self.children:
      if c.poll() is None:
        c.kill()
      c.wait()


@pytest.fixture
def rig(tmp_path, monkeypatch):
  r = Rig(tmp_path, monkeypatch)
  yield r
  r.close()


def test_a_stop_by_setting_never_blocks_the_tick_and_still_ends_in_sigkill(rig, monkeypatch):
  monkeypatch.setattr(stock_api, "STOP_TIMEOUT_S", 2.0)
  rig.put(True)
  rig.tick()
  rig.wait_ready()
  child = rig.children[0]
  rig.put(False)
  t0 = time.monotonic()
  while child.poll() is None:
    rig.tick()
    assert rig.ticks[-1] < TICK_BOUND_S, f"the manager loop was held for {rig.ticks[-1]:.2f} s"
    assert time.monotonic() - t0 < 10, "the supervisor was never killed"
    time.sleep(0.05)
  assert child.returncode == -signal.SIGKILL
  assert time.monotonic() - t0 >= 2.0, "killed before the supervisor's time to stop its children was over"
  rig.tick()                                       # still off: nothing is started
  assert len(rig.children) == 1 and max(rig.ticks) < TICK_BOUND_S


def test_toggling_every_tick_never_blocks_and_never_runs_two_supervisors(rig, monkeypatch):
  monkeypatch.setattr(stock_api, "STOP_TIMEOUT_S", 0.5)
  t0, on = time.monotonic(), True
  while time.monotonic() - t0 < 6:
    rig.put(on)
    rig.tick()                                     # the Popen stand-in asserts "one at a time"
    on = not on
    time.sleep(0.1)
  assert max(rig.ticks) < TICK_BOUND_S, f"longest tick {max(rig.ticks):.2f} s"
  assert len(rig.children) > 1, "it was stopped and started again"
  rig.put(True)
  end = time.monotonic() + 5
  n = len(rig.children)
  while rig.children[-1].poll() is not None or (stock_api._state["stop_at"] is not None):
    rig.tick()
    assert time.monotonic() < end, f"not running again after the toggling ({len(rig.children) - n} starts)"
    time.sleep(0.05)


def test_manager_shutdown_still_waits_for_the_supervisor(rig, monkeypatch):
  """`manager_stop` (the manager is leaving: nothing to hold up) keeps the blocking stop, also when a tick had already asked."""
  monkeypatch.setattr(stock_api, "STOP_TIMEOUT_S", 1.0)
  rig.put(True)
  rig.tick()
  rig.wait_ready()
  rig.put(False)
  rig.tick()
  stock_api.manager_stop()
  assert rig.children[0].poll() == -signal.SIGKILL


@pytest.mark.parametrize("fault", ["unreadable", "invalid", "oversize", "empty"])
def test_a_bad_document_never_stops_the_supervisor(rig, fault):
  rig.put(True)
  rig.tick()
  rig.wait_ready()
  path = rig.params.path
  if fault == "unreadable":
    path.unlink()
    os.mkdir(path)                                 # not a regular file: cannot be read
  else:
    path.write_bytes({"invalid": b'{"version": 1, "enabled": false}', "oversize": b"x" * 9000, "empty": b""}[fault])
  for _ in range(10):
    rig.tick()
    time.sleep(0.02)
  assert rig.children[0].poll() is None and len(rig.children) == 1 and stock_api._state["stop_at"] is None
  assert stock_api.prefs_enabled(rig.params), "StarPort / Jetlink must not take the port either"
  assert max(rig.ticks) < TICK_BOUND_S


@pytest.mark.parametrize("document", ["valid", "invalid"])
@pytest.mark.parametrize("what", ["pipe", "link to a pipe", "pipe as the temporary file"])
def test_a_pipe_or_link_at_the_last_good_copy_never_blocks_the_tick(rig, monkeypatch, what, document):
  """A valid document makes the tick compare and write the copy, an invalid one (nothing held in memory) makes it read the copy."""
  if document == "invalid" and what == "pipe as the temporary file":
    pytest.skip("nothing is written for a bad document without a copy")
  monkeypatch.setattr(preferences, "_held", {})
  copy = Path(pod_isolation.pod_root()) / preferences.LAST_GOOD_NAME
  copy.parent.mkdir(parents=True)
  pipe = copy.parent / "elsewhere" if what == "link to a pipe" else Path(f"{copy}.tmp") if what.endswith("temporary file") else copy
  os.mkfifo(pipe)
  if what == "link to a pipe":
    copy.symlink_to(pipe)
  if document == "valid":
    rig.put(True)
  else:
    rig.params.path.write_bytes(b"{")
  t = threading.Thread(target=rig.tick, daemon=True)
  t.start()
  t.join(3)
  blocked = t.is_alive()
  if blocked:                                      # let the stuck tick go, so that the test ends
    fd = os.open(pipe, os.O_RDWR | os.O_NONBLOCK)
    time.sleep(0.2)
    os.close(fd)
    t.join(10)
  assert not blocked, "the manager tick blocked on the copy"
  assert rig.ticks[-1] < TICK_BOUND_S
  if document == "valid":
    assert stat.S_ISREG(os.lstat(copy).st_mode) and preferences.decode(copy.read_bytes()).enabled, "the pipe / link is replaced by the copy"
  else:
    assert not rig.children, "nothing that is not a regular file is believed"


# a supervisor with a child of its own (as podlinkd is), which it leaves behind when it dies
PARENT = ("import pathlib, subprocess, sys, time; c = subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(120)']); "
          "p = pathlib.Path(sys.argv[1]); p.with_suffix('.tmp').write_text(str(c.pid)); p.with_suffix('.tmp').rename(p); time.sleep(120)")


def _alive(pid):
  try:
    with open(f"/proc/{pid}/stat") as f:
      return f.read().rsplit(")", 1)[1].split()[0] not in ("Z", "X")
  except FileNotFoundError:
    return False


def _with_supervisor(rig, argv, **kwargs):
  """A real child in the supervisor's place."""
  proc = subprocess.Popen.__wrapped__(argv, **kwargs)
  rig.children.append(proc)
  stock_api._state["proc"] = proc
  return proc


@pytest.fixture
def signals(rig, monkeypatch):
  """Every group signal the tick sends (and it is still sent)."""
  sent, real = [], os.killpg

  def killpg(pgid, sig):
    sent.append((pgid, sig))
    real(pgid, sig)

  monkeypatch.setattr(stock_api.os, "killpg", killpg)
  return sent


@pytest.mark.parametrize("preference", [True, False])
@pytest.mark.parametrize("stopping", [False, True])
def test_a_supervisor_that_died_leaves_no_orphan(rig, signals, preference, stopping):
  ready = rig.tmp / "grandchild"
  proc = _with_supervisor(rig, [sys.executable, "-c", PARENT, str(ready)], start_new_session=True)
  end = time.monotonic() + 20
  while not ready.exists():
    assert time.monotonic() < end, "the stand-in supervisor did not come up"
    time.sleep(0.01)
  grandchild = int(ready.read_text())
  try:
    proc_group = os.getpgid(grandchild)
    assert proc_group == proc.pid != os.getpgrp()
    proc.kill()
    os.waitid(os.P_PID, proc.pid, os.WEXITED | os.WNOWAIT)        # it is dead and not yet reaped: the tick finds it like that
    assert _alive(grandchild)
    if stopping:
      stock_api._state["stop_at"] = time.monotonic()
    stock_api._state["died_at"] = time.monotonic()                # within the restart delay: nothing new is started here
    rig.put(preference)
    rig.tick()
    end = time.monotonic() + 5
    while _alive(grandchild):
      assert time.monotonic() < end, "the orphan still runs"
      time.sleep(0.01)
    assert signals == [(proc.pid, signal.SIGKILL)]
    assert stock_api._state["proc"] is None and proc.returncode == -signal.SIGKILL
    rig.tick()
    assert len(signals) == 1, "signalled once, never again after the reap"
  finally:
    if _alive(grandchild):
      os.kill(grandchild, signal.SIGKILL)


@pytest.mark.parametrize("case", ["not the leader of a group of its own", "already reaped", "reaped behind Popen's back"])
def test_the_tick_never_signals_a_group_that_is_not_the_supervisors(rig, signals, case):
  """Its own child only, while unreaped: else the number may be the manager's group, or by now anybody's."""
  proc = _with_supervisor(rig, [sys.executable, "-c", "pass"], start_new_session=case != "not the leader of a group of its own")
  if case == "already reaped":
    proc.wait()
  elif case == "reaped behind Popen's back":
    os.waitpid(proc.pid, 0)
  else:
    os.waitid(os.P_PID, proc.pid, os.WEXITED | os.WNOWAIT)
  rig.put(False)
  rig.tick()
  assert signals == [] and stock_api._state["proc"] is None
