"""The pod supervisor refuses to start the pod processes when the stock isolation binaries are stale (BUILD.md, item 3 of the build-on-device work).

Red first: with a fake stale `loggerd` (no marker strings) the supervisor started its children; the guard makes it refuse and say why.
"""
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

import pytest

from openpilot.common import pod_isolation
from openpilot.common.basedir import BASEDIR
from openpilot.starpilot.sidepod import isolation_guard
from openpilot.starpilot.sidepod.tests.isolation.release_markers import DEVICE_BINARIES
from openpilot.starpilot.sidepod.tests.isolation.stockroot import make_stock_root

HELPERS = Path(__file__).parent / "helpers"


make_root = make_stock_root


def test_marker_lists_equal_the_device_release_lists():
  want = {e["path"]: tuple(e["markers"]) for e in DEVICE_BINARIES if e["path"].startswith("system/loggerd/")}
  assert isolation_guard.REQUIRED_MARKERS == want, "the guard and tests/isolation/release_markers.py must search the same strings"


def test_complete_binaries_pass(tmp_path):
  assert isolation_guard.problems(make_root(tmp_path)) == []


@pytest.mark.parametrize("stale", [("system/loggerd/loggerd",), ("system/loggerd/bootlog",), tuple(isolation_guard.REQUIRED_MARKERS)])
def test_stale_binary_is_reported_by_name(tmp_path, stale):
  found = isolation_guard.problems(make_root(tmp_path, stale=stale))
  assert len(found) == len(stale)
  for rel in stale:
    assert any(line.startswith(rel) and "lacks the isolation marker" in line for line in found), found


def test_missing_binary_is_reported(tmp_path):
  found = isolation_guard.problems(make_root(tmp_path, missing=("system/loggerd/bootlog",)))
  assert len(found) == 1 and found[0].startswith("system/loggerd/bootlog") and "missing" in found[0]


def test_the_committed_aarch64_binaries_of_2026_12_06_are_stale():
  """The real stale files (they may sit untracked in a work tree; absent in a clean clone): the guard must see them as stale, not crash on them."""
  tracked_or_left = Path(BASEDIR) / "openpilot" / "system/loggerd/loggerd"
  if not tracked_or_left.exists():
    pytest.skip("no leftover device binary in this tree")
  data = tracked_or_left.read_bytes()
  if b"/tmp/podlogmessage" in data:
    pytest.skip("this tree's loggerd carries the isolation code")
  assert any(line.startswith("system/loggerd/loggerd") for line in isolation_guard.problems(str(Path(BASEDIR) / "openpilot")))


# ---- the supervisor itself
def run_supervisor(tmp, root):
  env = {**os.environ, "SIDEPOD_PROC": "1", "POD_LOG_ROOT": str(tmp / "podlog"), "PARAMS_ROOT": str(tmp / "params"), isolation_guard.ROOT_ENV: root,
         "SIDEPOD_LINK_TRANSPORT": f"unix:{tmp}/pod0"}
  Path(env["PARAMS_ROOT"]).mkdir(exist_ok=True)
  out = open(tmp / "supervisor.out", "wb")
  return subprocess.Popen([sys.executable, "-m", "openpilot.starpilot.sidepod.supervisor"], cwd=BASEDIR, env=env, stdout=out, stderr=subprocess.STDOUT,
                          start_new_session=True)


def children_of(pid):
  kids = []
  for name in os.listdir("/proc"):
    if name.isdigit():
      try:
        stat = Path(f"/proc/{name}/stat").read_text()
        if int(stat.rsplit(")", 1)[1].split()[1]) == pid:
          kids.append(int(name))
      except (OSError, ValueError, IndexError):
        pass
  return kids


def stop(proc):
  try:
    os.killpg(proc.pid, signal.SIGKILL)
  except OSError:
    pass
  proc.wait()


def prefs_on(tmp):
  from openpilot.common.params import Params
  from openpilot.starpilot.sidepod.tests.isolation.test_supervisor import PREFS
  p = Params()
  p.put("SidePodPreferences", PREFS, block=True)
  p.put_bool("IsOffroad", True, block=True)


@pytest.fixture
def sandbox(tmp_path, monkeypatch):
  from openpilot.common.prefix import OpenpilotPrefix
  with OpenpilotPrefix():
    monkeypatch.setenv("PARAMS_ROOT", str(tmp_path / "params"))
    monkeypatch.setenv("POD_LOG_ROOT", str(tmp_path / "podlog"))
    monkeypatch.delenv(pod_isolation.POD_ENV, raising=False)
    (tmp_path / "params").mkdir()
    prefs_on(tmp_path)
    yield tmp_path
    subprocess.run(["pkill", "-9", "-f", str(tmp_path)], check=False)


def test_supervisor_refuses_on_a_stale_stock_binary_and_starts_no_pod_process(sandbox):
  tmp = sandbox
  sup = run_supervisor(tmp, make_root(tmp, stale=("system/loggerd/loggerd",)))
  try:
    refusal = tmp / "podlog" / "log" / isolation_guard.REFUSAL_FILE
    t0 = time.monotonic()
    while time.monotonic() - t0 < 20 and not refusal.exists():
      time.sleep(0.1)
    assert refusal.exists(), "the refusal and its reason must be in the pod log folder"
    text = refusal.read_text()
    assert "REFUSING" in text and "system/loggerd/loggerd" in text and "/tmp/podlogmessage" in text, text
    time.sleep(3)                                  # several supervisor ticks: still no child, no podlogd socket, and the supervisor stays up (no respawn storm)
    assert sup.poll() is None, "the supervisor idles instead of exiting (the manager would respawn it every 5 s)"
    assert children_of(sup.pid) == [], "no pod process may start on stale stock binaries"
    assert not os.path.exists(pod_isolation.pod_log_ipc())
    assert text.count("REFUSING") == 1, "one refusal line per start"
    assert "REFUSING" in (tmp / "supervisor.out").read_text(), "stdout (= <pod root>/log/stdout.log under the manager) says it as well"
  finally:
    stop(sup)


def test_supervisor_idles_and_stops_on_sigint_when_refusing(sandbox):
  tmp = sandbox
  sup = run_supervisor(tmp, make_root(tmp, missing=("system/loggerd/loggerd",)))
  try:
    refusal = tmp / "podlog" / "log" / isolation_guard.REFUSAL_FILE
    t0 = time.monotonic()
    while time.monotonic() - t0 < 20 and not refusal.exists():
      time.sleep(0.1)
    assert "cannot be read" in refusal.read_text()
    os.killpg(sup.pid, signal.SIGINT)
    assert sup.wait(10) is not None
  finally:
    stop(sup)


def test_supervisor_starts_its_children_when_the_binaries_are_complete(sandbox):
  tmp = sandbox
  sup = run_supervisor(tmp, make_root(tmp))
  try:
    t0 = time.monotonic()
    while time.monotonic() - t0 < 30 and not children_of(sup.pid):
      time.sleep(0.1)
    assert children_of(sup.pid), "the guard must not stop a complete build"
    assert not (tmp / "podlog" / "log" / isolation_guard.REFUSAL_FILE).exists()
  finally:
    stop(sup)
