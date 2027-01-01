#!/usr/bin/env python3
"""The pod supervisor (docs POD_UPLOAD_ISOLATION.md 2.2): the one process through which the stock manager runs the pod stack.

It is started by `stock_api.manager_tick` with `SIDEPOD_PROC=1` IN THE ENVIRONMENT OF THE EXEC (a later `os.environ[...] =` would not show in
/proc/<pid>/environ), so every descendant carries the marker and every sink can cut by identity. The manager knows no pod process: managerState,
its terminal line and its log lines cannot name one. This process holds the pod process table, reuses the stock `ensure_running`, reads
IsOffroad every 0.5 s, and leaves (after stopping its children) when its parent changes, i.e. the manager was killed.
"""
import os
import signal
import sys
import time

from openpilot.common import pod_isolation
from openpilot.starpilot.sidepod import isolation_guard
from openpilot.starpilot.sidepod.release import dev_env

TICK_S = 0.5
LINK_TRANSPORT_ENV = "SIDEPOD_LINK_TRANSPORT"      # test hook: podlinkd `--transport` (no pod on a PC); unset on a device


def sidepod_enabled(started, params, CP):
  from openpilot.starpilot.sidepod.preferences import enabled
  return enabled(params)                           # podlinkd and podlogd also run offroad: the pods are configured STANDBY there


def sidepod_tracking(started, params, CP):
  return started and sidepod_enabled(started, params, CP)


def sidepod_outline(started, params, CP):
  """the outline learner process: only while the car is started AND its own switch (default off) is on"""
  if not sidepod_tracking(started, params, CP):
    return False
  from openpilot.starpilot.sidepod.podcal.outline_status import KEY_SWITCH, switched_on
  try:
    return switched_on(params.get(KEY_SWITCH))
  except Exception:                                  # a build that does not know the key: off
    return False


def table(root: str | None = None):
  """The pod process table (moved here from process_config.py)."""
  from openpilot.system.manager.process import NativeProcess, PythonProcess
  root = root or pod_isolation.pod_root()
  from openpilot.starpilot.sidepod.preferences import calibration_dir
  link = ["./podlinkd", "--log-root", root, "--calibration-dir", calibration_dir()]      # the same folder podtrackd reads
  if dev_env(LINK_TRANSPORT_ENV):
    link += ["--transport", dev_env(LINK_TRANSPORT_ENV)]
  python = [PythonProcess("podlogd", "openpilot.starpilot.sidepod.podlog.podlogd", sidepod_enabled),
            PythonProcess("podtrackd", "openpilot.starpilot.sidepod.entry_podtrackd", sidepod_tracking, restart_on_exit=True),
            PythonProcess("podcalibd", "openpilot.starpilot.sidepod.entry_podcalibd", sidepod_tracking, restart_on_exit=True),
            PythonProcess("podoutlined", "openpilot.starpilot.sidepod.entry_podoutlined", sidepod_outline, restart_on_exit=True)]
  for p in python:
    p.launcher = pod_launcher
  return [NativeProcess("podlinkd", "openpilot/starpilot/sidepod/podlinkd", link, sidepod_enabled), *python]


def pod_launcher(proc: str, name: str) -> None:
  """The stock launcher without `setproctitle` (a longer title overwrites the memory /proc/<pid>/environ reads, and the marker with it), logging
  to the pod socket and storing a crash in the pod crash store instead of the SDK."""
  import importlib

  from openpilot.starpilot.sidepod.podlog.log import podlog
  try:
    mod = importlib.import_module(proc)
    mod.main()
  except KeyboardInterrupt:
    podlog.warning(f"child {proc} got SIGINT")
  except Exception as e:
    podlog.exception("crash")
    pod_isolation.take_exception(e)
    raise


def reap_orphans() -> int:
  """A previous supervisor that was killed leaves children with the marker re-parented to init: stop them (one stack at a time). Only a process
  whose environment is READABLE and holds the marker is killed: an empty or unreadable one (`env -i`, a long process title) is never evidence."""
  n = 0
  for name in os.listdir("/proc"):
    if not name.isdigit() or int(name) == os.getpid():
      continue
    try:
      with open(f"/proc/{name}/stat") as f:
        ppid = int(f.read().rsplit(")", 1)[1].split()[1])
      if ppid == 1 and pod_isolation.carries_marker(int(name)) is True:    # evidence only: never an empty or unreadable environment
        os.kill(int(name), signal.SIGKILL)
        n += 1
    except (OSError, ValueError, IndexError):
      pass
  return n


def main():
  pod_isolation.require_pod_process("supervisor")
  from openpilot.common.params import Params
  from openpilot.system.manager.process import ensure_running
  stop, me = [], os.getpid()

  def on_signal(signum, frame):
    if os.getpid() != me:                          # a forked child keeps this handler until its launcher runs: it must stop like a stock child
      raise KeyboardInterrupt
    stop.append(1)

  for sig in (signal.SIGTERM, signal.SIGINT):
    signal.signal(sig, on_signal)
  reap_orphans()
  if reasons := isolation_guard.problems():          # build guard: stock binaries older than the isolation code -> no pod process (BUILD.md)
    isolation_guard.refuse(reasons)
    parent = os.getppid()
    while not stop and os.getppid() == parent:       # idle, not exit: the manager would respawn this process every 5 s and the line would repeat
      time.sleep(TICK_S)
    return
  params, procs, parent = Params(), table(), os.getppid()
  try:
    while not stop and os.getppid() == parent:
      ensure_running({p.name: p for p in procs}.values(), not params.get_bool("IsOffroad"), params=params, CP=None)
      time.sleep(TICK_S)
  finally:
    for p in procs:
      p.stop(block=False)
    t_end = time.monotonic() + 6
    while time.monotonic() < t_end and any(p.proc is not None and p.proc.is_alive() for p in procs):
      time.sleep(0.05)
    for p in procs:
      p.stop(block=True)


if __name__ == "__main__":
  main()
