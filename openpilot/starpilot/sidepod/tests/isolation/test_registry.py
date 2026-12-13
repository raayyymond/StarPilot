"""Unit tests of `common/pod_isolation.py` (design P2): every function, including the failure direction of each (design section 3)."""
import os
import subprocess
import sys
import time

import pytest

from openpilot.common import pod_isolation as iso


def test_marker_identity(monkeypatch):
  monkeypatch.delenv(iso.POD_ENV, raising=False)
  assert not iso.is_pod_process()
  monkeypatch.setenv(iso.POD_ENV, "1")
  assert iso.is_pod_process()
  monkeypatch.setenv(iso.POD_ENV, "0")
  assert not iso.is_pod_process()


def test_require_pod_process_refuses_without_the_marker():
  code = "from openpilot.common import pod_isolation as i; i.require_pod_process('x'); print('started')"
  env = {k: v for k, v in os.environ.items() if k != iso.POD_ENV}
  r = subprocess.run([sys.executable, "-c", code], env=env, capture_output=True, text=True)
  assert r.returncode == 2 and "started" not in r.stdout and "SIDEPOD_PROC" in r.stderr
  r = subprocess.run([sys.executable, "-c", code], env={**env, iso.POD_ENV: "1"}, capture_output=True, text=True)
  assert r.returncode == 0 and "started" in r.stdout


def test_pid_is_pod_reads_the_environment_of_the_exec():
  pod = subprocess.Popen(["sleep", "30"], env={**os.environ, iso.POD_ENV: "1"})
  stock = subprocess.Popen(["sleep", "30"], env={k: v for k, v in os.environ.items() if k != iso.POD_ENV})
  try:
    assert iso.pid_is_pod(pod.pid) and not iso.pid_is_pod(stock.pid)
    assert not iso.pid_is_pod(1)                     # PermissionError (another user's process, or none): cannot be ours -> kept
  finally:
    pod.kill(), stock.kill()
    pod.wait(), stock.wait()
  assert iso.pid_is_pod(pod.pid), "a vanished process is dropped (privacy first)"
  assert iso.pid_is_pod("not a pid"), "any other error: dropped"


def test_a_marker_set_after_exec_is_invisible():
  """Why the supervisor must put the marker in the env of the exec (mutation M19): os.environ[...] = in a running process does not show."""
  code = "import os, time; os.environ['SIDEPOD_PROC'] = '1'; time.sleep(30)"
  p = subprocess.Popen([sys.executable, "-c", code], env={k: v for k, v in os.environ.items() if k != iso.POD_ENV})
  try:
    time.sleep(0.5)
    assert not iso.pid_is_pod(p.pid)
  finally:
    p.kill()
    p.wait()


def test_usb_identity_ids_or_strings():
  assert iso.is_pod_usb(0x2207, 0x0020, "x", "y")                                   # ids only
  assert iso.is_pod_usb(1, 2, "", "PPPilot Side Pod")                                # string only, case-insensitive
  assert iso.is_pod_usb(1, 2, "pppilot side pod", "")                                # manufacturer
  assert not iso.is_pod_usb(0xBBAA, 0xDDCC, "comma.ai", "panda") and not iso.is_pod_usb(0x2109, 0x2817, "VIA Labs, Inc.", "USB2.0 Hub")
  assert iso.is_pod_usb(object(), None), "an error hides the one entry (privacy first)"


def test_param_prefix():
  assert iso.is_pod_param("SidePodPreferences") and iso.is_pod_param("SidePodAnything")
  assert not iso.is_pod_param("IsOffroad") and not iso.is_pod_param("sidepodpreferences") and not iso.is_pod_param("PodFoo")


def test_pod_tokens():
  assert iso.has_pod_token("/data/openpilot/openpilot/starpilot/sidepod/podlinkd/podlinkd") and iso.has_pod_token("x_podlinkd_y")
  assert iso.has_pod_token("python3 -m openpilot.starpilot.sidepod.podtrackd") and iso.has_pod_token("/data/media/0/podlog")
  assert not iso.has_pod_token("branch sidepod origin github.com/x/sp-sidepod") and not iso.has_pod_token("/data/openpilot/system/loggerd/loggerd")


def pod_root(tmp_path, monkeypatch):
  monkeypatch.setenv("POD_LOG_ROOT", str(tmp_path / "podlog"))
  return tmp_path / "podlog"


def test_take_exception_by_marker_and_by_frame(tmp_path, monkeypatch):
  root = pod_root(tmp_path, monkeypatch)
  monkeypatch.delenv(iso.POD_ENV, raising=False)
  try:
    exec(compile("def f():\n  raise ValueError('stock fault')\nf()", "/data/openpilot/openpilot/selfdrive/stock.py", "exec"), {})
  except ValueError as e:
    stock = e.with_traceback(e.__traceback__.tb_next)  # only frames outside the pod package (this test file is inside it)
  assert not iso.take_exception(stock) and not (root / "crash").exists()
  monkeypatch.setenv(iso.POD_ENV, "1")
  assert iso.take_exception(stock), "a process with the marker is a pod process"
  assert len(list((root / "crash").iterdir())) == 1
  monkeypatch.delenv(iso.POD_ENV)
  src = tmp_path / "starpilot" / "sidepod" / "boom.py"
  src.parent.mkdir(parents=True)
  src.write_text("def boom():\n  raise RuntimeError('pod bug')\n")
  ns = {}
  exec(compile(src.read_text(), str(src), "exec"), ns)
  with pytest.raises(RuntimeError) as info:
    ns["boom"]()
  assert iso.take_exception(info.value), "a frame in the pod package is the second layer"
  assert len(list((root / "crash").iterdir())) == 2


def test_take_exception_keeps_the_newest_32(tmp_path, monkeypatch):
  root = pod_root(tmp_path, monkeypatch)
  monkeypatch.setenv(iso.POD_ENV, "1")
  for _ in range(40):
    iso.take_exception(ValueError("x"))
  assert len(list((root / "crash").iterdir())) == iso.CRASH_KEEP


def test_take_tombstone(tmp_path, monkeypatch):
  root = pod_root(tmp_path, monkeypatch)
  def report(name, exe, cmd):
    p = tmp_path / name
    p.write_text(f"ProblemType: Crash\nExecutablePath: {exe}\nProcCmdline: {cmd}\nSignal: 11\nCoreDump: base64\n podlinkd after the dump is not read\n")
    return str(p)
  stock = report("a.crash", "/data/openpilot/openpilot/system/loggerd/loggerd", "./loggerd")
  pod_exe = report("b.crash", "/data/openpilot/openpilot/starpilot/sidepod/podlinkd/podlinkd", "./podlinkd --log-root /data/media/0/podlog")
  pod_py = report("c.crash", "/usr/bin/python3.12", "python3 -m openpilot.starpilot.sidepod.podtrackd")
  assert not iso.take_tombstone(stock) and os.path.exists(stock), "the header ends at CoreDump: a name after it does not count"
  assert iso.take_tombstone(pod_exe) and iso.take_tombstone(pod_py)
  assert not os.path.exists(pod_exe) and sorted(p.name for p in (root / "crash").iterdir()) == ["b.crash", "c.crash"]
  assert iso.take_tombstone(str(tmp_path / "missing.crash")), "an unreadable report is taken unread (privacy first)"


def test_call_returns_the_default_and_reports_to_the_pod_socket_only(monkeypatch):
  import socket
  path = f"/tmp/podlogmessage-unit-{os.getpid()}"
  monkeypatch.setenv("OPENPILOT_PREFIX", f"-unit-{os.getpid()}")
  srv = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
  srv.bind(path)
  srv.settimeout(2)
  try:
    assert iso.call("no_such_function", "D") == "D"
    data = srv.recv(10000)
    assert data[0] == 40 and b"no_such_function" in data
  finally:
    srv.close()
    os.unlink(path)


def test_pod_root_is_never_inside_the_stock_root(monkeypatch):
  monkeypatch.delenv("POD_LOG_ROOT", raising=False)
  from openpilot.common.hardware.hw import Paths
  root = iso.pod_root().rstrip("/") + "/"
  stock = Paths.log_root().rstrip("/") + "/"
  assert not root.startswith(stock) and not stock.startswith(root)
  assert root.endswith("/podlog/")


# ---------------------------------------------------------------------------------------------------- process identity: zombies and the unknown
HELPERS = os.path.join(os.path.dirname(__file__), "helpers")


def zombie_of(tmp_path, mode, marked, name="status"):
  """-> (parent Popen, pid of its zombie child). The parent has the marker when `marked` (it stands for the pod supervisor)."""
  env = {k: v for k, v in os.environ.items() if k != iso.POD_ENV}
  if marked:
    env[iso.POD_ENV] = "1"
  status = tmp_path / name
  parent = subprocess.Popen([sys.executable, os.path.join(HELPERS, "zombie_parent.py"), mode, str(status)], env=env)
  t0 = time.monotonic()
  while not status.exists() and time.monotonic() - t0 < 30:
    time.sleep(0.05)
  return parent, int(status.read_text())


def fresh():
  """Forget every remembered classification (the memory is the unit under test; the attribute is absent on older code)."""
  getattr(iso, "_POD_PIDS", {}).clear()


def stat_of(pid):
  """(state, comm) from /proc/<pid>/stat, read here so the tests do not depend on the module's helper."""
  raw = open(f"/proc/{pid}/stat", "rb").read()
  return raw.rpartition(b")")[2].split()[0].decode(), raw[raw.index(b"(") + 1:raw.rindex(b")")].decode()


def proc_log_rows():
  from openpilot.cereal import messaging
  from openpilot.system.proclogd import build_proc_log_message
  msg = messaging.new_message("procLog")
  build_proc_log_message(msg)
  return {p.pid: (chr(p.state), p.name) for p in msg.procLog.procs}


def test_a_pod_process_that_crashes_stays_pod_after_it_was_seen_alive():
  """Review 2, leak 1: a crashed pod process is a zombie whose environment cannot be read; its row must not appear under its own name."""
  fresh()
  pod = subprocess.Popen(["sleep", "30"], env={**os.environ, iso.POD_ENV: "1"})
  try:
    assert iso.pid_is_pod(pod.pid) and pod.pid not in proc_log_rows()      # alive and read: decided once, remembered
    os.kill(pod.pid, 11)
    t0 = time.monotonic()
    while stat_of(pod.pid)[0] != "Z" and time.monotonic() - t0 < 10:
      time.sleep(0.02)
    assert stat_of(pod.pid)[0] == "Z"
    assert iso.pid_is_pod(pod.pid) and pod.pid not in proc_log_rows(), "a crashed pod process is listed"
  finally:
    pod.kill()
    pod.wait()


def test_a_pod_zombie_never_seen_alive_is_pod_by_its_parent(tmp_path):
  fresh()
  parent, zombie = zombie_of(tmp_path, "plain", marked=True)
  try:
    assert stat_of(zombie)[0] == "Z"
    assert iso.pid_is_pod(zombie), "a zombie child of a pod process is pod"
    assert zombie not in proc_log_rows()
  finally:
    parent.kill()
    parent.wait()


def test_a_stock_zombie_and_a_stock_env_i_process_are_listed_as_stock_lists_them(tmp_path):
  fresh()
  parent, zombie = zombie_of(tmp_path, "plain", marked=False)
  bare = subprocess.Popen(["env", "-i", "/bin/sleep", "30"])
  try:
    time.sleep(0.3)
    assert not iso.pid_is_pod(zombie) and not iso.pid_is_pod(bare.pid)
    rows = proc_log_rows()
    assert rows.get(zombie) == ("Z", "sleep"), "a stock zombie keeps its row"
    assert rows.get(bare.pid, ("", ""))[1] == "sleep", "a stock process with an empty environment keeps its row"
  finally:
    bare.kill()
    parent.kill()
    parent.wait()
    bare.wait()


def test_a_zombie_named_like_a_pod_executable_is_pod_even_with_an_unknown_parent(tmp_path):
  fresh()
  parent, zombie = zombie_of(tmp_path, "named", marked=False)
  try:
    assert stat_of(zombie)[1] == "podlinkd"
    assert iso.pid_is_pod(zombie)
  finally:
    parent.kill()
    parent.wait()


def test_a_live_unmarked_process_is_stock_whatever_its_name(tmp_path):
  """The name is evidence only for a zombie (its environment is gone); a live process is decided by its environment."""
  fresh()
  import shutil
  shutil.copy("/bin/sleep", tmp_path / "podlinkd")
  p = subprocess.Popen([str(tmp_path / "podlinkd"), "30"], env={k: v for k, v in os.environ.items() if k != iso.POD_ENV})
  try:
    time.sleep(0.3)
    assert not iso.pid_is_pod(p.pid)
  finally:
    p.kill()
    p.wait()
