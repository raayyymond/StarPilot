"""The machinery that runs the worlds side by side (worldpool.py) and the gate's verdict parser (mutations.py): no world is started here, and no pod process."""
import os
import re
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
  assert set(worldpool.CONFIGS) == {"pods", "nopod", "branch", "nofilter", "missing", "grey"}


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


# ---------------------------------------------------------------------------------------------------------------- the gate's cases
def _case(tmp_path):
  tree = tmp_path / "tree"
  tree.mkdir()
  (tree / "f.txt").write_text("original\n")
  case = tmp_path / "gate" / "C1"
  for d in ("upper", "work"):
    (case / d).mkdir(parents=True)
  return tree, case


def test_a_case_runs_in_an_overlay_view_and_its_edits_never_reach_the_tree(tmp_path):
  require_pid_namespaces()
  tree, case = _case(tmp_path)
  code, out = mutations.run_isolated(mutations.case_argv(tree, case, ["bash", "-c", "echo changed > f.txt; echo $$ $(pwd)"]), case, 60)
  assert code == 0, out
  assert out.split()[0] == "1" and out.split()[1] == str(tree)             # PID 1 of its own namespace, working in the tree's path
  assert (tree / "f.txt").read_text() == "original\n"                       # the real tree is untouched ...
  assert (case / "upper" / "f.txt").read_text() == "changed\n"              # ... the edit is in the case's scratch folder


def test_a_case_that_hangs_is_killed_with_its_whole_tree_and_leaves_no_process_and_no_mount(tmp_path):
  require_pid_namespaces()
  tree, case = _case(tmp_path)
  # a child in its own session (what a world's manager is) that holds on, and a plain child; both carry the case path in their command line
  script = 'setsid bash -c "sleep 600" "$1" & bash -c "sleep 600" "$1" & sleep 600'
  t0 = __import__("time").monotonic()
  code, why = mutations.run_isolated(mutations.case_argv(tree, case, ["bash", "-c", script, "_", str(case)]), case, 3)
  assert code is None and "timed out" in why
  assert __import__("time").monotonic() - t0 < 60
  assert mutations._stragglers(str(case)) == []                              # no process of the case is left, the setsid one included
  assert str(case) not in open("/proc/self/mountinfo").read()                # and no mount of its overlay is left in our namespace
  mutations.rmtree_force(case)                                               # the scratch folders can go (work/work is mode 000): nothing holds them
  assert not case.exists()


def test_an_exception_in_one_case_is_a_gate_error_verdict_that_counts_as_not_caught(tmp_path, monkeypatch):
  def boom(m, timeout, run_dir):
    raise OSError("no space left on device")
  monkeypatch.setattr(mutations, "run_case_in_private_tree", boom)
  v = mutations.run_one(mutations.MUTATIONS[0], 10, tmp_path)
  assert v["result"] == mutations.GATE_ERROR and v["caught"] is False and v["id"] == mutations.MUTATIONS[0].id
  assert "OSError" in v["tail"] and "no space left" in v["tail"]


def test_scratch_folders_of_dead_gates_are_cleared_at_the_start_and_those_of_a_live_gate_are_kept(tmp_path, monkeypatch):
  monkeypatch.setattr(mutations, "OVERLAY_ROOT", tmp_path)
  for name, pid in (("gate-dead", "999999999"), ("gate-live", str(os.getpid())), ("gate-nopid", None)):
    (tmp_path / name / "C1" / "upper").mkdir(parents=True)
    if pid:
      (tmp_path / name / "pid").write_text(pid)
  mutations.clear_stale_runs()
  assert sorted(p.name for p in tmp_path.iterdir()) == ["gate-live"]


def test_a_world_without_the_pod_log_permission_is_a_gate_error_and_another_setup_failure_is_still_caught(monkeypatch):
  case = mutations.M("T1", "a case with no edit", [], ["x"])
  for text, result in ((worldpool.NO_GRANT_FAILURE, mutations.GATE_ERROR), (worldpool.STALE_GRANT_FAILURE, mutations.GATE_ERROR),
                       ("SETUP: fake pod 0 exited with code -9", "CAUGHT")):
    monkeypatch.setattr(mutations, "run_tests", lambda args, timeout, text=text: (1, f"E   AssertionError: world 'pods' failed: {text}\n"))
    v = mutations.run_case(case, 10)
    assert (v["result"], v["caught"]) == (result, result == "CAUGHT"), text


def live_text(text: str) -> str:
  """The text without the lines the preprocessor drops for a constant condition: after `#if 0` / `#if false`, up to its #else or #endif."""
  out, dead = [], []
  for line in text.splitlines(keepends=True):
    m = re.match(r"\s*#\s*(ifdef|ifndef|if|elif|else|endif)\b(.*)", line)
    if m and m[1].startswith("if"):
      dead.append(m[1] == "if" and re.split(r"//|/\*", m[2])[0].strip() in ("0", "false"))
    elif m and m[1] in ("elif", "else") and dead:
      dead[-1] = False
    elif m and m[1] == "endif" and dead:
      dead.pop()
    if not any(dead):
      out.append(line)
  return "".join(out)


def test_text_inside_if_0_is_not_live():
  text = "a\n#if 0\nb\n#ifdef X\nc\n#endif\n#else\nd\n#endif\n  #if false  // off\ne\n#endif\nf\n"
  assert [x for x in live_text(text).split() if not x.startswith(("#", "/")) and len(x) == 1 and x != "X"] == ["a", "d", "f"]


def test_the_grey_cases_of_the_gate_still_fit_the_sources():
  """The switchable build replaces text in product sources: each text must stand there exactly once (and not in a block the preprocessor
  drops), in the order of the list, and every case must have its switch."""
  texts: dict[str, str] = {}
  for rel, old, new in (mutations.GREY_PREAMBLE, *mutations.GREY_SITES):
    text = texts.setdefault(rel, (mutations.OP / rel).read_text())
    assert text.count(old) == 1 and live_text(text).count(old) == 1, (rel, old)
    texts[rel] = text.replace(old, new)
  switched = "".join(new for _, _, new in mutations.GREY_SITES)
  assert not [i for i, _, _ in mutations.GREY_CASES if f'"{i}"' not in switched]
