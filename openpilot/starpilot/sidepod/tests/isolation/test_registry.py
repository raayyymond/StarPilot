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
