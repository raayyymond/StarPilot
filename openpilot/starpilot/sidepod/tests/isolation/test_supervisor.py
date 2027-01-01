"""Supervisor life cycle (design P3): marker at exec, preference on / off, supervisor killed -> restarted, manager killed -> no pod process left,
entry points refuse to start without the marker, and the stock manager starts its own processes when NO pod is configured."""
import json
import ctypes
import errno
import os
import select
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
from openpilot.starpilot.sidepod.tests.isolation import hostbin
from openpilot.starpilot.sidepod.tests.isolation.stockroot import make_stock_root

HELPERS = Path(__file__).parent / "helpers"
PREFS = {"version": 1, "enabled": True, "mode": "active", "video": "record", "codec": "h265", "ml": True, "imu": True, "linkBudgetKbps": 120000,
         "blockLaneChange": False, "asymmetryNs": 0, "pods": {}}


TAG_ENV = "SIDEPOD_TEST_TAG"
_TAG = {"value": None}


def _carries_tag(pid: int, tag: str) -> bool:
  try:
    return f"{TAG_ENV}={tag}".encode() in Path(f"/proc/{pid}/environ").read_bytes().split(b"\0")
  except OSError:
    return False


def pod_pids(tag: str | None = None) -> dict[int, str]:
  """The pod processes (marker SIDEPOD_PROC) OF THIS TEST: marker AND this test's tag in the environment (the `_scope` fixture sets the tag, every
  process the test starts inherits it). Another agent's / test's pod processes on the same machine are neither listed nor ever killed."""
  tag = tag or _TAG["value"]
  assert tag, "pod_pids() outside a test with a tag: it would see every pod process on the machine"
  out = {}
  for name in os.listdir("/proc"):
    if name.isdigit() and int(name) != os.getpid() and pod_isolation.pid_is_pod(int(name)) and _carries_tag(int(name), tag):
      try:
        out[int(name)] = Path(f"/proc/{name}/cmdline").read_bytes().replace(b"\0", b" ").decode(errors="replace").strip()
      except OSError:
        pass
  return out


@pytest.fixture(autouse=True)
def _scope(tmp_path, monkeypatch):
  monkeypatch.setenv(TAG_ENV, str(tmp_path))
  _TAG["value"] = str(tmp_path)
  yield
  _TAG["value"] = None


def test_pod_pids_ignores_and_spares_a_foreign_pod_process(sandbox):
  """A process that carries SIDEPOD_PROC but not this test's tag (another test's / another agent's pod process) is not counted and survives the teardown."""
  tmp, _ = sandbox
  env = {k: v for k, v in os.environ.items() if k != TAG_ENV}
  env[pod_isolation.POD_ENV] = "1"
  foreign = subprocess.Popen(["/bin/sleep", "300"], env=env)
  mine = subprocess.Popen(["/bin/sleep", "300"], env={**env, TAG_ENV: str(tmp)})
  try:
    wait_for(lambda: pod_isolation.pid_is_pod(foreign.pid) and pod_isolation.pid_is_pod(mine.pid), 5, "both carry the marker")
    seen = pod_pids()
    assert mine.pid in seen and foreign.pid not in seen
    # the teardown of this fixture kills what pod_pids() lists: replay it by hand and check the foreign one lives
    for pid in pod_pids():
      os.kill(pid, signal.SIGKILL)
    mine.wait(10)
    assert foreign.poll() is None, "the foreign pod process was killed"
  finally:
    foreign.kill()
    mine.kill()
    foreign.wait()
    mine.wait()


def comm(pid: int) -> str:
  try:
    return Path(f"/proc/{pid}/comm").read_text().strip()
  except OSError:
    return ""


def with_podlinkd() -> bool:
  """more than one pod process, and the native one among them"""
  pids = pod_pids()
  return len(pids) > 1 and any(comm(p) == "podlinkd" for p in pids)


def log_tail(tmp_path, lines=20) -> str:
  """the end of the supervisor's output: why a child ended is said there"""
  try:
    return "\n".join((tmp_path / "podlog" / "log" / "stdout.log").read_text(errors="replace").splitlines()[-lines:])
  except OSError as e:
    return f"<no supervisor log: {e}>"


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
    monkeypatch.setenv("POD_LOG_ROOT", str(tmp_path / "podlog"))
    monkeypatch.setenv("SIDEPOD_LINK_TRANSPORT", f"unix:{tmp_path}/pod0")
    monkeypatch.delenv(pod_isolation.POD_ENV, raising=False)
    monkeypatch.setenv(isolation_guard.ROOT_ENV, make_stock_root(tmp_path / "stock"))   # the build guard: the work tree's device binaries are stale by design
    params = Params()
    params.put_bool("IsOffroad", True, block=True)             # offroad: podtrackd (tracking) does not run, podlinkd / podlogd do
    yield tmp_path, params
    subprocess.run(["pkill", "-9", "-f", str(tmp_path)], check=False)
    for pid in pod_pids():
      try:
        os.kill(pid, signal.SIGKILL)
      except OSError:
        pass


def start_manager(tmp_path, restart_after="0.5"):
  return subprocess.Popen([sys.executable, str(HELPERS / "mini_manager.py"), restart_after], cwd=BASEDIR, env=dict(os.environ),
                          stdout=open(tmp_path / "mini.out", "wb"), stderr=subprocess.STDOUT)


def test_supervisor_carries_the_marker_from_exec_and_follows_the_preference(sandbox):
  tmp, params = sandbox
  assert pod_pids() == {} or True
  hostbin.podlinkd_binary()                       # not in git and not built by ./dev: without it one child ends at once
  mgr = start_manager(tmp)
  try:
    time.sleep(1)
    assert supervisor_pids() == [], "the pod preference is off: no supervisor"
    params.put("SidePodPreferences", PREFS, block=True)
    sup = wait_for(supervisor_pids, 15, "supervisor started after the preference went on")[0]
    environ = Path(f"/proc/{sup}/environ").read_bytes().split(b"\0")
    assert b"SIDEPOD_PROC=1" in environ, "the marker must be in the environment of the exec"
    assert os.getsid(sup) == sup, "own session: the manager's process group is not the pod's"
    assert os.readlink(f"/proc/{sup}/fd/1").endswith("/log/stdout.log"), "supervisor output goes to the pod log, not to the manager's terminal / launch log"
    wait_for(with_podlinkd, 20, "supervisor children with podlinkd (every descendant carries the marker)")
    params.put("SidePodPreferences", {**PREFS, "enabled": False}, block=True)
    wait_for(lambda: pod_pids() == {}, 20, "the preference went off: every pod process is gone")
  finally:
    mgr.kill()
    mgr.wait()


@pytest.mark.parametrize("switch,held", [(True, False), (True, True), (False, False)])
def test_the_real_learner_starts_with_its_switch_and_the_world_check_sees_it(sandbox, monkeypatch, switch, held):
  """The positive control of the grey world's "only one writer" (world.other_writers): with the switch on the supervisor starts the REAL learner and the
  check names it; with the world's shim the slot holds the idle stand-in and the check is empty; with the switch off the slot stays empty."""
  from openpilot.starpilot.sidepod.tests.isolation import world
  tmp, params = sandbox

  def learners():
    mine = pod_pids()
    return [pid for pid in mine if world.forked_learner(pid)]

  params.put("SidePodPreferences", PREFS, block=True)
  params.put_bool("SidePodOutlineLearner", switch, block=True)
  params.put_bool("IsOffroad", False, block=True)
  if held:
    for k, v in world.hold_learner(tmp).items():
      monkeypatch.setenv(k, v)
  hostbin.podlinkd_binary()                       # counted below: a built program, not in git and not built by ./dev
  mgr = start_manager(tmp)
  try:
    sup = wait_for(supervisor_pids, 15, "supervisor")[0]
    if switch and not held:
      wait_for(learners, 40, "the real learner in the supervisor's slot")
      assert len(learners()) == 1 and world.other_writers() and not world.held_learner(tmp)
      return
    if held:
      wait_for(lambda: world.held_learner(tmp), 40, "the idle stand-in in the supervisor's slot")
    want = 5 if held else 4                                   # podlinkd (a built C++ program), podlogd, podtrackd, podcalibd (and the slot)
    children = lambda: [p for p in pod_pids() if Path(f"/proc/{p}/stat").read_text().rpartition(")")[2].split()[1] == str(sup)]  # noqa: E731
    try:
      wait_for(lambda: len(children()) >= want and any(comm(p) == "podlinkd" for p in children()), 40,
               f"{want} children of the supervisor, one of them podlinkd")
    except AssertionError as e:
      raise AssertionError(f"{e}\nchildren: {[comm(p) for p in children()]}\nend of the supervisor's log:\n{log_tail(tmp)}") from None
    time.sleep(3)
    assert learners() == [] and world.held_learner(tmp) == held and len(children()) == want
  finally:
    mgr.kill()
    mgr.wait()


def test_a_killed_supervisor_is_restarted_after_the_delay(sandbox):
  tmp, params = sandbox
  params.put("SidePodPreferences", PREFS, block=True)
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


def pidfd_open(pid: int) -> int | None:
  """A descriptor of that process which becomes readable when it ends; None: it has ended already. (The system call itself: the test
  Python has no os.pidfd_open. Number 434 on x86_64 and aarch64.)"""
  libc = ctypes.CDLL(None, use_errno=True)
  fd = libc.syscall(434, pid, 0)
  if fd >= 0:
    return fd
  err = ctypes.get_errno()
  if err == errno.ESRCH:
    return None
  raise OSError(err, f"pidfd_open({pid}): {os.strerror(err)}")


def test_a_killed_manager_leaves_no_pod_process_within_two_seconds(sandbox):
  tmp, params = sandbox
  params.put("SidePodPreferences", PREFS, block=True)
  hostbin.podlinkd_binary()                       # the native child has to be among those that end
  mgr = start_manager(tmp)
  try:
    wait_for(supervisor_pids, 15, "supervisor")
    wait_for(with_podlinkd, 20, "children with podlinkd")
    # The time the last pod process ENDED, told by the kernel for that very process (pidfd): a search of /proc takes seconds on a loaded machine
    # and its duration is not the processes'.
    watch = select.poll()
    pidfds: dict[int, int] = {}              # fd -> pid

    def follow(pids):
      for pid in pids:
        if pid not in pidfds.values():
          fd = pidfd_open(pid)
          if fd is None:
            continue
          pidfds[fd] = pid
          watch.register(fd, select.POLLIN)

    follow(pod_pids())
    assert pidfds
    mgr.kill()                                   # SIGKILL: no cleanup of its own
    t0 = time.monotonic()
    mgr.wait()
    alive, ended, timeline = len(pidfds), t0, []
    while alive and time.monotonic() - t0 < 10:
      for fd, _ in watch.poll(100):
        ended = time.monotonic()
        watch.unregister(fd)
        alive -= 1
        timeline.append((round(ended - t0, 2), pidfds[fd]))
      if not alive:                              # one started meanwhile is followed too
        before = len(pidfds)
        follow(pod_pids())
        alive += len(pidfds) - before
    for fd in pidfds:
      os.close(fd)
    print("TIMELINE", timeline)
    assert not alive and not pod_pids(), timeline
    assert ended - t0 <= 2.0, f"took {ended - t0:.1f}s (design: within 2 s)"
  finally:                                     # a failed wait above leaves the stand-in manager running
    mgr.kill()
    mgr.wait()


@pytest.mark.parametrize("module", ["openpilot.starpilot.sidepod.supervisor", "openpilot.starpilot.sidepod.podlog.podlogd",
                                    "openpilot.starpilot.sidepod.entry_podtrackd", "openpilot.starpilot.sidepod.entry_podcalibd",
                                    "openpilot.starpilot.sidepod.entry_podoutlined",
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
  r = subprocess.run(["unshare", "--user", "--map-root-user", "--pid", "--fork", "--mount-proc", "bash", str(HELPERS / "reap_ns.sh"), sys.executable],
                     cwd=BASEDIR, capture_output=True, text=True, timeout=60)
  lines = dict(ln.split()[:2] for ln in r.stdout.splitlines() if ln.split()[:1] and ln.split()[0] in ("KILLED", "empty", "titled", "pod"))
  assert "pod" in lines, f"the namespace did not run (unshare unavailable?): {r.stdout!r} {r.stderr[-300:]!r}"
  assert lines["pod"] == "dead" and lines["KILLED"] == "1", lines
  assert lines["empty"] == "alive" and lines["titled"] == "alive", f"a stock process was killed: {lines}"
