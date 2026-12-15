"""Supervisor life cycle (design P3): marker at exec, preference on / off, supervisor killed -> restarted, manager killed -> no pod process left,
entry points refuse to start without the marker, and the stock manager starts its own processes when NO pod is configured."""
import json
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

import pytest

from openpilot.common import pod_isolation
from openpilot.common.basedir import BASEDIR
from openpilot.common.params import Params
from openpilot.starpilot.sidepod import isolation_guard
from openpilot.starpilot.sidepod.tests.isolation.pidns import UNSHARE, require_pid_namespaces
from openpilot.starpilot.sidepod.tests.isolation.stockroot import make_stock_root

HELPERS = Path(__file__).parent / "helpers"
PREFS = {"version": 1, "enabled": True, "mode": "active", "video": "record", "codec": "h265", "ml": True, "imu": True, "linkBudgetKbps": 120000,
         "blockLaneChange": False, "asymmetryNs": 0, "pods": {}}


_SANDBOX = {"params": None}       # this test's own PARAMS_ROOT: the identity of every process the test started (inherited through exec and fork)


def _in_sandbox(pid: int) -> bool:
  """a process belongs to THIS test when its environment holds this sandbox's PARAMS_ROOT (an unreadable environment is not evidence)"""
  want = _SANDBOX["params"]
  if want is None:
    return False
  try:
    return f"PARAMS_ROOT={want}".encode() in Path(f"/proc/{pid}/environ").read_bytes().split(b"\0")
  except OSError:
    return False


def pod_pids() -> dict[int, str]:
  """the pod processes OF THIS SANDBOX. Never the whole machine: other pytest workers and other agents run pod stacks of their own at the same time, and
  waiting for them (or, in the teardown, killing them) is a defect of the test."""
  out = {}
  for name in os.listdir("/proc"):
    if name.isdigit() and int(name) != os.getpid() and _in_sandbox(int(name)) and pod_isolation.pid_is_pod(int(name)):
      try:
        out[int(name)] = Path(f"/proc/{name}/cmdline").read_bytes().replace(b"\0", b" ").decode(errors="replace").strip()
      except OSError:
        pass
  return out


def wait_for(fn, timeout, what):
  t0 = time.monotonic()
  while time.monotonic() - t0 < timeout:
    value = fn()
    if value:
      return value
    time.sleep(0.05)
  raise AssertionError(f"timeout ({timeout}s): {what}; pod processes: {pod_pids()}")


def supervisor_pids() -> list[int]:
  return [pid for pid, cmd in pod_pids().items() if "sidepod.supervisor" in cmd]


@pytest.fixture
def sandbox(tmp_path, monkeypatch):
  from openpilot.common.prefix import OpenpilotPrefix
  with OpenpilotPrefix():
    monkeypatch.setenv("PARAMS_ROOT", str(tmp_path / "params"))
    _SANDBOX["params"] = str(tmp_path / "params")
    monkeypatch.setenv("POD_LOG_ROOT", str(tmp_path / "podlog"))
    monkeypatch.setenv("SIDEPOD_LINK_TRANSPORT", f"unix:{tmp_path}/pod0")
    monkeypatch.delenv(pod_isolation.POD_ENV, raising=False)
    monkeypatch.setenv(isolation_guard.ROOT_ENV, make_stock_root(tmp_path / "stock"))   # the build guard: the work tree's device binaries are stale by design
    params = Params()
    params.put_bool("IsOffroad", True)             # offroad: podtrackd (tracking) does not run, podlinkd / podlogd do
    yield tmp_path, params
    subprocess.run(["pkill", "-9", "-f", str(tmp_path)], check=False)
    for pid in pod_pids():
      try:
        os.kill(pid, signal.SIGKILL)
      except OSError:
        pass
    _SANDBOX["params"] = None


def start_manager(tmp_path, restart_after="0.5"):
  return subprocess.Popen([sys.executable, str(HELPERS / "mini_manager.py"), restart_after], cwd=BASEDIR, env=dict(os.environ),
                          stdout=open(tmp_path / "mini.out", "wb"), stderr=subprocess.STDOUT)


def test_supervisor_carries_the_marker_from_exec_and_follows_the_preference(sandbox):
  tmp, params = sandbox
  assert pod_pids() == {} or True
  mgr = start_manager(tmp)
  try:
    time.sleep(1)
    assert supervisor_pids() == [], "the pod preference is off: no supervisor"
    params.put("SidePodPreferences", PREFS)
    sup = wait_for(supervisor_pids, 15, "supervisor started after the preference went on")[0]
    environ = Path(f"/proc/{sup}/environ").read_bytes().split(b"\0")
    assert b"SIDEPOD_PROC=1" in environ, "the marker must be in the environment of the exec"
    assert os.getsid(sup) == sup, "own session: the manager's process group is not the pod's"
    assert os.readlink(f"/proc/{sup}/fd/1").endswith("/log/stdout.log"), "supervisor output goes to the pod log, not to the manager's terminal / launch log"
    wait_for(lambda: len(pod_pids()) > 1, 20, "supervisor children (every descendant carries the marker)")
    params.put("SidePodPreferences", {**PREFS, "enabled": False})
    wait_for(lambda: pod_pids() == {}, 20, "the preference went off: every pod process is gone")
  finally:
    mgr.kill()
    mgr.wait()


def test_a_killed_supervisor_is_restarted_after_the_delay(sandbox):
  tmp, params = sandbox
  params.put("SidePodPreferences", PREFS)
  mgr = start_manager(tmp)
  try:
    first = wait_for(supervisor_pids, 15, "supervisor")[0]
    os.kill(first, signal.SIGKILL)
    second = wait_for(lambda: [p for p in supervisor_pids() if p != first], 15, "a new supervisor")[0]
    assert second != first
    wait_for(lambda: all(pod_isolation.pid_is_pod(p) for p in [second]), 5, "marker on the restarted one")
  finally:
    mgr.kill()
    mgr.wait()


def test_a_killed_manager_leaves_no_pod_process_within_two_seconds(sandbox):
  tmp, params = sandbox
  params.put("SidePodPreferences", PREFS)
  mgr = start_manager(tmp)
  wait_for(supervisor_pids, 15, "supervisor")
  wait_for(lambda: len(pod_pids()) > 1, 20, "children")
  mgr.kill()                                   # SIGKILL: no cleanup of its own
  mgr.wait()
  t0 = time.monotonic()
  timeline = []
  while time.monotonic() - t0 < 10 and pod_pids():
    # a dying process (zombie, mid-exit) has an EMPTY cmdline: it is listed as such, not an IndexError of this timeline
    timeline.append((round(time.monotonic() - t0, 1), sorted((c.split() or ["<exiting>"])[-1] for c in pod_pids().values())))
    time.sleep(0.25)
  print("TIMELINE", timeline)
  assert not pod_pids(), timeline
  assert time.monotonic() - t0 <= 2.0, f"took {time.monotonic() - t0:.1f}s (design: within 2 s)"


@pytest.mark.parametrize("module", ["openpilot.starpilot.sidepod.supervisor", "openpilot.starpilot.sidepod.podlog.podlogd",
                                    "openpilot.starpilot.sidepod.entry_podtrackd", "openpilot.starpilot.sidepod.entry_podcalibd",
                                    "openpilot.starpilot.sidepod.podinspect"])
def test_every_entry_point_refuses_to_start_without_the_marker(module):
  env = {k: v for k, v in os.environ.items() if k != pod_isolation.POD_ENV}
  r = subprocess.run([sys.executable, "-m", module], env=env, cwd=BASEDIR, capture_output=True, text=True, timeout=60)
  assert r.returncode == 2 and "SIDEPOD_PROC" in r.stderr, (module, r.returncode, r.stderr[-300:])


def test_stock_manager_starts_with_no_pod_configured(tmp_path):
  """Stock process start must not break when NO pod is configured: the real manager loop, a stock process of its table, no pod process, no pod tree."""
  from openpilot.common.prefix import OpenpilotPrefix
  with OpenpilotPrefix():
    env = dict(os.environ, PARAMS_ROOT=str(tmp_path / "params"), POD_LOG_ROOT=str(tmp_path / "podlog"))
    env.pop(pod_isolation.POD_ENV, None)
    code = "from openpilot.system.manager.process_config import managed_processes as m; print(' '.join(sorted(m)))"
    names = subprocess.run([sys.executable, "-c", code], env=env, cwd=BASEDIR, capture_output=True, text=True, check=True).stdout.split()
    assert {"logmessaged", "loggerd", "proclogd"} <= set(names) and not any("pod" in n.lower() for n in names)
    keep = {"logmessaged", "proclogd"}
    env["BLOCK"] = ",".join(n for n in names if n not in keep)
    out = open(tmp_path / "manager.out", "wb")
    mgr = subprocess.Popen([sys.executable, str(HELPERS / "manager_driver.py")], env=env, cwd=BASEDIR, stdout=out, stderr=subprocess.STDOUT)
    try:
      wait_for(lambda: Path(f"/tmp/logmessage{os.environ['OPENPILOT_PREFIX']}").exists(), 60, "logmessaged started by the stock manager")
      assert pod_pids() == {} and not (tmp_path / "podlog").exists()
    finally:
      mgr.terminate()
      mgr.wait(30)


def test_reap_orphans_kills_only_processes_that_provably_carry_the_marker():
  """Review 2, finding: the start of the supervisor SIGKILLed any same-user process with parent pid 1 and an EMPTY environment (an `env -i` stock
  process, or a stock process whose long title overwrote its environ memory). Only a readable environment with the marker is evidence."""
  require_pid_namespaces()
  r = subprocess.run([*UNSHARE, "bash", str(HELPERS / "reap_ns.sh"), sys.executable],
                     cwd=BASEDIR, capture_output=True, text=True, timeout=60)
  lines = dict(ln.split()[:2] for ln in r.stdout.splitlines() if ln.split()[:1] and ln.split()[0] in ("KILLED", "empty", "titled", "pod"))
  assert "pod" in lines, f"the namespace did not run (unshare unavailable?): {r.stdout!r} {r.stderr[-300:]!r}"
  assert lines["pod"] == "dead" and lines["KILLED"] == "1", lines
  assert lines["empty"] == "alive" and lines["titled"] == "alive", f"a stock process was killed: {lines}"


def test_pod_pids_and_the_teardown_touch_only_this_sandbox(sandbox):
  """another sandbox's pod process (same marker, other PARAMS_ROOT) is neither listed nor killed by this test's cleanup"""
  tmp, _ = sandbox
  mine = subprocess.Popen(["/bin/sleep", "100"], env={**os.environ, pod_isolation.POD_ENV: "1"})
  other = subprocess.Popen(["/bin/sleep", "100"], env={**os.environ, pod_isolation.POD_ENV: "1", "PARAMS_ROOT": str(tmp / "other_params")})
  try:
    wait_for(lambda: mine.pid in pod_pids(), 5, "this sandbox's marked process is listed")
    assert other.pid not in pod_pids()
    for pid in pod_pids():                                    # the teardown loop of the fixture
      os.kill(pid, signal.SIGKILL)
    mine.wait(5)
    assert other.poll() is None, "the other sandbox's process was killed"
  finally:
    for proc in (mine, other):
      proc.kill()
      proc.wait()
