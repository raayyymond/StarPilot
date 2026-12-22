"""Unit tests of `common/pod_isolation.py` (design P2): every function, including the failure direction of each (design section 3)."""
import io
import os
import subprocess
import sys
import time

import pytest

from openpilot.common import pod_isolation as iso


def children_of(pid):
  """The children of pid by a /proc/<n>/stat parent scan, as the product code finds them (supervisor.reap_orphans, pod_isolation.pid_is_pod):
  /proc/<pid>/task/<tid>/children needs CONFIG_PROC_CHILDREN, which the comma's kernel (4.9, AGNOS) does not have."""
  kids = []
  for name in os.listdir("/proc"):
    if name.isdigit():
      try:
        with open(f"/proc/{name}/stat") as f:
          if int(f.read().rsplit(")", 1)[1].split()[1]) == pid:
            kids.append(int(name))
      except (OSError, ValueError, IndexError):
        pass
  return kids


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


def test_usb_string_forms_are_derived_from_the_registry(monkeypatch):
  assert set(iso.usb_string_forms()) >= {"pppilot side pod", "pppilot_side_pod", "pppilot-side-pod"}
  monkeypatch.setattr(iso, "POD_USB_STRINGS", ("Acme Sensor Pod", "x"))
  assert set(iso.usb_string_forms()) == {"acme sensor pod", "acme_sensor_pod", "acme-sensor-pod", "x"}
  monkeypatch.undo()
  assert all(f'"{f}"' in iso.emit_header() for f in iso.usb_string_forms()), "the C++ table carries every form"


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


def test_a_pod_process_is_pod_the_moment_popen_returns_even_inside_execve():
  """Popen returns while the child is still inside execve: for a moment /proc/<pid>/environ AND cmdline read empty, the parent is the stock test
  process, and the old rule answered "stock" for a pod process (proclogd then listed the pod supervisor's own start in the STOCK process log).
  Measured before the fix: 74-80 of 2000 wrong on an idle machine, 90-190 under 8 busy loops; after: 0 and 0."""
  fresh()
  env = {**os.environ, iso.POD_ENV: "1"}
  wrong = []
  for i in range(2000):
    pod = subprocess.Popen(["sleep", "30"], env=env)
    try:
      if not iso.pid_is_pod(pod.pid):
        wrong.append(i)
    finally:
      pod.kill()
      pod.wait()
  assert not wrong, f"{len(wrong)} of 2000 freshly started pod processes were classified as stock"


def test_a_pod_process_whose_cmdline_is_set_but_whose_environment_is_not_yet_is_pod(monkeypatch):
  """Seen under load (probe, 2 of 20000): environ empty twice in a row while the cmdline already reads non-empty (argv done, environment still
  being set up): the old rule sent the process to name / parent (stock manager) -> stock. /proc/<pid>/stat shows it (argument area set, env_end 0)."""
  fresh()
  pod = subprocess.Popen(["sleep", "30"], env={**os.environ, iso.POD_ENV: "1"})
  try:
    time.sleep(0.3)
    real, left = iso.carries_marker, {"n": 4}
    def flaky(pid):
      if int(pid) == pod.pid and left["n"] > 0:
        left["n"] -= 1
        return None
      return real(pid)
    monkeypatch.setattr(iso, "carries_marker", flaky)
    monkeypatch.setattr(iso, "_env_unset", lambda pid: int(pid) == pod.pid and left["n"] > 0)
    assert iso.pid_is_pod(pod.pid), "environment not yet set up, cmdline already there: wait, then read the marker"
    assert iso._POD_PIDS, "the marker was read, so the answer is sure and remembered"
  finally:
    pod.kill()
    pod.wait()


@pytest.mark.parametrize("arg_start, startcode, env_end, unset", [
  (4096, 0, 8192, True),       # inside execve: env_end already holds a value, startcode is still 0
  (4096, 0, 0, True),          # inside execve, before the environment area
  (4096, 4194304, 0, True),
  (4096, 4194304, 8192, False),  # settled
  (0, 0, 0, False),            # hidden fields (another user's process), kernel thread
])
def test_env_unset_reads_the_mid_execve_states(monkeypatch, arg_start, startcode, env_end, unset):
  fields = ["0"] * 50                                                # /proc/<pid>/stat after the ")": field N is at index N - 3
  fields[0], fields[26 - 3], fields[48 - 3], fields[51 - 3] = "R", str(startcode), str(arg_start), str(env_end)
  stat = f"77 (sleep) {' '.join(fields)}\n".encode()
  monkeypatch.setattr(iso, "open", lambda *a, **k: io.BytesIO(stat), raising=False)
  assert iso._env_unset(77) is unset


def test_env_unset_is_false_for_a_settled_process_with_an_empty_environment():
  bare = subprocess.Popen(["env", "-i", "/bin/sleep", "30"])
  try:
    time.sleep(0.3)
    assert iso.carries_marker(bare.pid) is None and not iso._env_unset(bare.pid)
    assert not iso._env_unset(os.getpid()) and not iso._env_unset(99999999)
  finally:
    bare.kill()
    bare.wait()


def test_a_stock_child_of_a_stock_parent_caught_inside_execve_is_not_remembered_as_pod(monkeypatch):
  """The transient "pod for this sample" answer for a process caught inside execve must not leak into the child's verdict as a remembered one: a
  stock `env -i` child (no readable environment, judged by its parent) would otherwise vanish from the stock process log for its whole life."""
  fresh()
  env = {k: v for k, v in os.environ.items() if k != iso.POD_ENV}
  parent = subprocess.Popen([sys.executable, "-c", "import subprocess, time; subprocess.Popen(['env', '-i', '/bin/sleep', '30']); time.sleep(30)"], env=env)
  try:
    kids = []
    t0 = time.monotonic()
    while not kids and time.monotonic() - t0 < 10:
      time.sleep(0.05)
      kids = children_of(parent.pid)
    child = kids[0]
    time.sleep(0.3)
    real_marker, real_cmd = iso.carries_marker, iso._cmdline_empty
    with monkeypatch.context() as mp:                       # the parent looks like a process inside execve: no environment, no cmdline
      mp.setattr(iso, "carries_marker", lambda pid: None if int(pid) == parent.pid else real_marker(pid))
      mp.setattr(iso, "_cmdline_empty", lambda pid: True if int(pid) == parent.pid else real_cmd(pid))
      assert iso.pid_is_pod(child), "this sample: unsure parent, pod (left out of one sample, the safe direction)"
      assert not iso._POD_PIDS, "an unsure verdict is never remembered"
    assert not iso.pid_is_pod(child), "next sample: the stock parent is classified correctly, so is its child"
    assert child in proc_log_rows()
  finally:
    parent.kill()
    parent.wait()


def test_a_kernel_thread_is_classified_as_before_and_not_re_read(monkeypatch):
  """A kernel thread (stat flag PF_KTHREAD) has no environment and no cmdline but is not inside execve: the old rule (name, parent) decides at
  once. A WSL2 / container machine shows no kernel threads, so the flag is put on an `env -i` process (empty environment, parent = stock)."""
  fresh()
  proc = subprocess.Popen(["env", "-i", "/bin/sleep", "30"])
  try:
    time.sleep(0.3)
    real_stat, real = iso._proc_stat, iso.carries_marker
    calls = []
    monkeypatch.setattr(iso, "_proc_stat", lambda pid: (lambda t: t[:4] + (t[4] | iso.PF_KTHREAD,))(real_stat(pid)) if pid == proc.pid else real_stat(pid))
    monkeypatch.setattr(iso, "carries_marker", lambda pid: (calls.append(pid) if pid == proc.pid else None, real(pid))[1])
    monkeypatch.setattr(iso, "_cmdline_empty", lambda pid: True)
    t0 = time.monotonic()
    assert not iso.pid_is_pod(proc.pid), "a kernel thread is stock, as before"
    assert time.monotonic() - t0 < 0.005 and calls == [proc.pid], "a kernel thread is read once, not waited for"
    assert not iso._POD_PIDS
  finally:
    proc.kill()
    proc.wait()


def test_a_zombie_is_classified_as_before_and_not_re_read(tmp_path, monkeypatch):
  calls = []
  real = iso.carries_marker
  monkeypatch.setattr(iso, "carries_marker", lambda pid: calls.append(pid) or real(pid))
  for marked in (False, True):
    fresh()
    parent, zombie = zombie_of(tmp_path, "plain", marked=marked, name=f"status{marked}")
    try:
      assert stat_of(zombie)[0] == "Z"
      assert iso.pid_is_pod(zombie) is marked
      assert zombie not in calls, "a zombie's environment is not read, let alone waited for"
    finally:
      parent.kill()
      parent.wait()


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


def test_a_stock_answer_taken_between_fork_and_exec_is_not_remembered():
  """Re-check 3, item 1 (HIGH): between fork and exec the child has the parent's environment (no marker) and the same start time as after the exec;
  a "stock" answer taken in that window used to be cached for the life of the process, so the pod supervisor's own row reached rlog and qlog."""
  fresh()
  parent_env = {k: v for k, v in os.environ.items() if k != iso.POD_ENV}
  pid = os.fork()
  if pid == 0:
    try:
      time.sleep(0.6)
      os.execve(sys.executable, [sys.executable, "-c", "import time; time.sleep(30)"], {**parent_env, iso.POD_ENV: "1"})
    finally:
      os._exit(127)
  try:
    time.sleep(0.2)
    assert not iso.pid_is_pod(pid), "before the exec the child is stock (the answer of that instant)"
    assert pid in proc_log_rows()
    t0 = time.monotonic()
    while b"SIDEPOD_PROC=1" not in open(f"/proc/{pid}/environ", "rb").read().split(b"\0") and time.monotonic() - t0 < 10:
      time.sleep(0.02)
    assert iso.pid_is_pod(pid), "the row must disappear from the next sample once the exec has happened"
    assert pid not in proc_log_rows()
  finally:
    os.kill(pid, 9)
    os.waitpid(pid, 0)


def test_only_pod_answers_are_remembered():
  fresh()
  stock = subprocess.Popen(["sleep", "30"], env={k: v for k, v in os.environ.items() if k != iso.POD_ENV})
  pod = subprocess.Popen(["sleep", "30"], env={**os.environ, iso.POD_ENV: "1"})
  try:
    assert not iso.pid_is_pod(stock.pid) and iso.pid_is_pod(pod.pid)
    assert all(iso._POD_PIDS.values()) and len(iso._POD_PIDS) == 1, "the memory holds pod answers only"
  finally:
    stock.kill()
    pod.kill()
    stock.wait()
    pod.wait()


def test_an_empty_live_environment_is_judged_by_parent_chain_or_name(tmp_path, monkeypatch):
  """Re-check 3, item 2: an empty environment (mid-exit, wiped) used to be "stock" blindly. Same evidence as a zombie: a parent chain that reaches a
  pod process, or a native pod name. `env -i` under a stock parent stays stock."""
  fresh()
  # the empty environment is produced portably by reading with a stand-in: carries_marker is monkeypatched to answer None for the pids of the test
  real = iso.carries_marker
  empty = set()
  monkeypatch.setattr(iso, "carries_marker", lambda pid: None if int(pid) in empty else real(pid))
  pod_parent = subprocess.Popen([sys.executable, "-c", "import subprocess, time; subprocess.Popen(['sleep', '30']); time.sleep(30)"],
                                env={**os.environ, iso.POD_ENV: "1"})
  stock_child = subprocess.Popen(["sleep", "30"], env={k: v for k, v in os.environ.items() if k != iso.POD_ENV})
  try:
    time.sleep(0.5)
    kids = children_of(pod_parent.pid)
    assert kids, "the marked parent has a child"
    pod_child = kids[0]
    assert iso.pid_is_pod(pod_parent.pid)
    empty.update({pod_child, stock_child.pid})
    fresh()
    assert iso.pid_is_pod(pod_child), "an empty environment under a pod parent is pod (a pod process in the middle of exiting is hidden)"
    assert pod_child not in proc_log_rows()
    assert not iso.pid_is_pod(stock_child.pid), "an empty environment under a stock parent is stock (`env -i` is still listed)"
    assert stock_child.pid in proc_log_rows()
  finally:
    pod_parent.kill()
    stock_child.kill()
    pod_parent.wait()
    stock_child.wait()
  empty_name = tmp_path / "podlinkd"
  import shutil
  shutil.copy("/bin/sleep", empty_name)
  named = subprocess.Popen([str(empty_name), "30"], env={k: v for k, v in os.environ.items() if k != iso.POD_ENV})
  try:
    time.sleep(0.3)
    empty.add(named.pid)
    fresh()
    assert iso.pid_is_pod(named.pid), "an empty environment and a native pod name: pod"
  finally:
    named.kill()
    named.wait()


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
