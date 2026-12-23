"""Stopping the pod daemons: the supervisor's signal (SIGINT, SIGTERM) only sets a flag that the main loop reads.

A signal that RAISES inside a capnp read that is itself raising crashes pycapnp 2.1.0 (null pointer, exit -11; it took podtrackd down at the end
of a drive).  Here each daemon runs its real `main()` under the supervisor's launcher with a read that always fails, and is stopped 200 times.
"""
import json
import multiprocessing
import os
import random
import signal
import subprocess
import sys
import time

import pytest

STOPS = 200
BURST = 200                 # failing reads per loop pass: nearly all of the daemon's time is inside one
DAEMONS = {"podtrackd": "openpilot.starpilot.sidepod.entry_podtrackd", "podcalibd": "openpilot.starpilot.sidepod.entry_podcalibd",
           "podlogd": "openpilot.starpilot.sidepod.podlog.podlogd"}


def _child(name, events):
  """One daemon process: sockets replaced, one read that always fails.  Writes "r" once it is failing reads, "c" for each run of the clean-up."""
  from openpilot.cereal import messaging
  from openpilot.starpilot.sidepod import podcalibd, podtrackd, supervisor
  from openpilot.starpilot.sidepod.podlog import autosnap, podlogd, usbevents

  m = messaging.new_message("gyroscope")
  m.gyroscope.init("gyroUncalibrated").v = [0.0, 0.0, 0.0]
  raw = m.to_bytes()
  msg = messaging.log_from_bytes(raw)
  ready = []

  def say_ready():
    if not ready:
      ready.append(1)
      os.write(events, b"r")

  def failing_read(self, msg, now_ns):
    say_ready()
    _ = msg.gyroscope.gyro.v                      # the other union member: capnp raises

  class Sock:
    def __init__(self, service):
      self.service, self.left = service, BURST

    def receive(self, non_blocking=False):        # podlogd: a podLinkState socket that delivers messages whose podLinkState read fails
      if self.service != "podLinkState" or not self.left:
        self.left = BURST
        return None
      say_ready()
      self.left -= 1
      return raw

  class PubMaster:
    def __init__(self, services):
      pass

    def send(self, service, message):
      pass

  def counted(fn):
    def run(*a, **kw):
      os.write(events, b"c")
      return fn(*a, **kw)
    return run

  messaging.sub_sock = lambda service, **kw: Sock(service)
  messaging.drain_sock = lambda s: [msg] * BURST if s.service == "gyroscope" else []
  messaging.PubMaster = PubMaster
  podtrackd.PodTrackDaemon.on_gyro = failing_read
  podcalibd.PodCalibDaemon.on_gyroscope = failing_read
  podcalibd.PodCalibDaemon.shutdown = counted(podcalibd.PodCalibDaemon.shutdown)
  podlogd.PodLog.close = counted(podlogd.PodLog.close)
  usbevents.UsbEventLog = lambda *a, **kw: None          # not under test, and slow to set up 200 times
  autosnap.DriveSnapshots.if_installed = lambda *a, **kw: None
  supervisor.pod_launcher(DAEMONS[name], name)    # what the supervisor's process runs


def drive(name, stops):
  """Run in a fresh interpreter: fork the daemon `stops` times, stop each, print what happened as one JSON line."""
  import importlib
  signal.signal(signal.SIGINT, signal.default_int_handler)      # the children start like the supervisor's: a signal raises KeyboardInterrupt
  for module in (*DAEMONS.values(), "openpilot.starpilot.sidepod.podtrackd", "openpilot.starpilot.sidepod.podcalibd", "openpilot.cereal.messaging",
                 "openpilot.starpilot.sidepod.podlog.usbevents", "openpilot.starpilot.sidepod.podlog.autosnap", "zstandard"):
    importlib.import_module(module)                             # imported once here, not in each of the forks
  ctx = multiprocessing.get_context("fork")       # the manager's way of starting a Python daemon
  rng = random.Random(1)
  codes, cleanups, slowest = {}, {}, 0.0
  for i in range(stops):
    read, write = os.pipe()
    proc = ctx.Process(target=_child, args=(name, write))
    proc.start()
    os.close(write)
    first = os.read(read, 1)
    time.sleep(rng.uniform(0.0, 0.01))
    t0 = time.monotonic()
    if first == b"r":
      os.kill(proc.pid, signal.SIGINT)
      if i % 2:                                   # the pods switched off: the manager signals the group, then the supervisor signals each child
        time.sleep(rng.uniform(0.0, 0.002))
        os.kill(proc.pid, signal.SIGINT)
    proc.join(5.0)                                # the manager's own limit before SIGKILL
    if proc.exitcode is None:
      proc.kill()
      proc.join()
    slowest = max(slowest, time.monotonic() - t0)
    seen = b""
    while chunk := os.read(read, 64):
      seen += chunk
    os.close(read)
    key = str(proc.exitcode) if first == b"r" else f"never ready ({proc.exitcode})"
    codes[key] = codes.get(key, 0) + 1
    cleanups[str(seen.count(b"c"))] = cleanups.get(str(seen.count(b"c")), 0) + 1
  print("RESULT " + json.dumps({"codes": codes, "cleanups": cleanups, "slowest": slowest}), flush=True)


@pytest.mark.parametrize("name", list(DAEMONS))
def test_a_stop_during_failing_reads_exits_cleanly(name, tmp_path):
  env = {**os.environ, "SIDEPOD_PROC": "1", "POD_LOG_ROOT": str(tmp_path / "podlog")}
  code = f"from openpilot.starpilot.sidepod.tests.test_daemon_stop import drive; drive({name!r}, {STOPS})"
  out = subprocess.run([sys.executable, "-c", code], env=env, capture_output=True, text=True, timeout=300)
  lines = [ln for ln in out.stdout.splitlines() if ln.startswith("RESULT ")]
  assert lines, out.stderr[-2000:]
  result = json.loads(lines[-1][7:])
  print(name, result)
  assert result["codes"] == {"0": STOPS}, result
  assert result["cleanups"] == {"0" if name == "podtrackd" else "1": STOPS}, result      # podtrackd has no clean-up of its own
  assert result["slowest"] < 2.0, result
