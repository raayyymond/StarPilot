"""The machinery that runs the worlds side by side (worldpool.py) and the gate's verdict parser (mutations.py): no world is started here, and no pod process."""
import os
import subprocess
import sys
from types import SimpleNamespace

import pytest

from openpilot.starpilot.sidepod.tests.isolation import mutations, worldpool
from openpilot.starpilot.sidepod.tests.isolation.pidns import require_pid_namespaces


def item(fixtures=(), params=None):
  return SimpleNamespace(fixturenames=list(fixtures), callspec=SimpleNamespace(params=params) if params is not None else None)


def test_the_worlds_to_start_are_read_from_the_fixtures_and_from_parametrized_names():
  items = [item(["request", "w_pods"]), item(["request", "world"], {"world": "w_missing"}), item(["tmp_path"]), item(["w_nofilter", "w_pods"]), item(["world"], {"world": "not_a_world"})]
  assert worldpool.wanted(items) == ["pods", "nofilter", "missing"]
  assert worldpool.wanted([item(["tmp_path"])]) == []
  assert set(worldpool.CONFIGS) == {"pods", "nopod", "branch", "nofilter", "missing"}


def test_at_most_max_stacks_slots_are_handed_out_and_one_comes_back_when_a_world_ends(tmp_path, monkeypatch):
  monkeypatch.setattr(worldpool, "SLOT_DIR", tmp_path / "slots")
  monkeypatch.setattr(worldpool, "_mem_available_gb", lambda: 100.0)
  import time
  held = [worldpool._acquire_slot(time.monotonic() + 5) for _ in range(worldpool.MAX_STACKS)]
  with pytest.raises(TimeoutError):
    worldpool._acquire_slot(time.monotonic() + 0.6)
  held.pop().close()
  worldpool._acquire_slot(time.monotonic() + 5).close()
  for f in held:
    f.close()


def test_a_world_is_not_started_while_the_machine_is_short_of_memory(tmp_path, monkeypatch):
  import time
  monkeypatch.setattr(worldpool, "SLOT_DIR", tmp_path / "slots")
  monkeypatch.setattr(worldpool, "_mem_available_gb", lambda: worldpool.MIN_FREE_GB + worldpool.PER_STACK_GB - 0.5)
  with pytest.raises(TimeoutError):
    worldpool._acquire_slot(time.monotonic() + 0.6)


def test_every_world_gets_its_own_pid_namespace_and_its_own_launch_log(tmp_path):
  """The two things the worlds of one session must not share beyond their prefix: the /proc they report and /tmp/launch_log (bootlog's fixed input path)."""
  require_pid_namespaces()
  seen = []
  for i in range(2):
    private = tmp_path / f"launch_log{i}"
    private.write_bytes(b"")
    code = f"import os; open('/tmp/launch_log', 'w').write('world {i}'); print(os.getpid(), os.readlink('/proc/self'), len([n for n in os.listdir('/proc') if n.isdigit()]) < 5)"
    r = subprocess.run(worldpool.namespace_argv(private, [sys.executable, "-c", code]), capture_output=True, text=True, timeout=60)
    assert r.returncode == 0, r.stderr
    assert r.stdout.split() == ["1", "1", "True"], r.stdout                   # PID 1 of its own namespace, own /proc
    assert private.read_text() == f"world {i}"                               # its own launch log ...
    seen.append(private.read_text())
  host = open("/tmp/launch_log", "rb").read() if os.path.exists("/tmp/launch_log") else b""
  assert b"world " not in host                                               # ... and nothing reached the host's


def test_the_gate_names_the_test_that_failed_first():
  out = ("..F\nERROR a/log/line: of the captured output\n=== short test summary info ===\nFAILED openpilot/starpilot/sidepod/tests/isolation/test_sinks.py::test_x[a b] - assert 1 == 2\n"
         "ERROR openpilot/starpilot/sidepod/tests/isolation/test_world.py::test_y\n1 failed, 1 error")
  assert mutations.first_failure(out) == "test_sinks.py::test_x[a b]"
  assert mutations.first_failure("== short test summary info ==\nERROR openpilot/x/test_world.py::test_y - openpilot.Err: boom\n") == "test_world.py::test_y"
  assert mutations.first_failure("ERROR a log line of a failing test\n== short test summary info ==\nFAILED d/test_a.py::test_b - boom") == "test_a.py::test_b"
  assert mutations.first_failure("3 passed in 1s") == ""


def test_a_failed_build_is_reported_by_the_tests_that_need_a_world_not_as_a_collection_error(tmp_path, monkeypatch):
  pool = worldpool.WorldPool(tmp_path)

  def broken(self, pods):
    raise RuntimeError("scons failed: boom")
  monkeypatch.setattr(worldpool.WorldPool, "_prebuild", broken)
  pool.start(["pods", "nopod"])                                       # does not raise: the session goes on with the tests that need no world
  with pytest.raises(AssertionError, match="could not be started: RuntimeError: scons failed: boom"):
    pool.get("pods")
