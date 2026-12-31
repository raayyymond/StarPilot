"""The world's own preconditions (no uncommitted tracked file: see `world.assert_clean_tree`; podlogd's write permission before the fake pods start) and the
process-ancestry classifier's fork-before-exec case.
No world is started here: a few git calls on a throw-away repository, and pure functions."""
import os
import signal
import subprocess
import threading
import time
import types
from pathlib import Path

import pytest

from openpilot.starpilot.sidepod.podlog import podlogd
from openpilot.starpilot.sidepod.tests.isolation import test_world, world, worldpool


def pod_world(tmp_path):
  """A World that is not entered and starts nothing: only the folder the write permission appears in."""
  w = world.World(tmp_path, pods=True)
  w.pod_root = str(tmp_path / "pod_tree")
  os.mkdir(w.pod_root)
  return w


def test_setup_fails_and_names_the_disk_figures_when_podlogd_gives_no_write_permission(tmp_path):
  with pytest.raises(AssertionError, match=worldpool.NO_GRANT_FAILURE + r" .*free space [\d.]+ GiB is (below|above) podlogd's floor [\d.]+ GiB"):
    pod_world(tmp_path)._wait_pod_log_grant(timeout=0.3)


def test_setup_goes_on_once_the_write_permission_appears(tmp_path):
  w = pod_world(tmp_path)
  grant = threading.Timer(0.3, (Path(w.pod_root) / ".grant").touch)
  grant.start()
  try:
    w._wait_pod_log_grant(timeout=30)
  finally:
    grant.cancel()


def test_the_teardown_fails_only_when_the_write_permission_was_not_renewed_lately(tmp_path):
  w = pod_world(tmp_path)
  grant = Path(w.pod_root) / ".grant"
  grant.touch()
  w._check_pod_log_grant_fresh()
  old = time.time() - world.POD_LOG_GRANT_MAX_PASSES * podlogd.RETENTION_S - 1
  os.utime(grant, (old, old))
  with pytest.raises(AssertionError, match=worldpool.STALE_GRANT_FAILURE):
    w._check_pod_log_grant_fresh()


def test_a_world_run_waits_for_the_permission_before_the_fake_pods_and_checks_it_before_the_teardown(tmp_path, monkeypatch):
  """`World.run` itself, with everything that starts a process replaced: only the order of the calls is looked at."""
  class Done(Exception):
    pass

  calls = []
  w = world.World(tmp_path, pods=True, duration=0, prebuilt={"bins": {"loggerd": "x", "bootlog": "x"}})
  w.pod_root, w.cpp_canary = str(tmp_path / "pod_tree"), "x"
  (tmp_path / "pod_tree" / "log").mkdir(parents=True)
  (tmp_path / "pod_tree" / "log" / "podlog.txt").write_bytes(b"cpp canary")
  monkeypatch.setenv("PARAMS_ROOT", str(tmp_path / "params"))
  monkeypatch.setattr(world, "make_stock_root", lambda *a, **kw: tmp_path)
  monkeypatch.setattr(world, "Params", lambda: types.SimpleNamespace(get=lambda key: "route", get_bool=lambda key: False))
  for name in ("_build_pod_binaries", "make_params", "make_sysfs", "write_apport", "helper", "wait", "_crashes", "_check_fakepods_alive"):
    monkeypatch.setattr(w, name, lambda *a, **kw: None)
  monkeypatch.setattr(w, "_manager_process_names", lambda: [])
  monkeypatch.setattr(w, "helpers_dir", lambda: tmp_path)
  monkeypatch.setattr(w, "popen", lambda *a, **kw: types.SimpleNamespace(pid=os.getpid()))
  monkeypatch.setattr(w, "_wait_pod_log_grant", lambda: calls.append("grant"))
  monkeypatch.setattr(w, "_start_fakepods", lambda: calls.append("fakepods"))
  monkeypatch.setattr(w, "_wait_pods_linked", lambda: calls.append("linked"))

  def stop_here():
    calls.append("fresh")
    raise Done

  monkeypatch.setattr(w, "_check_pod_log_grant_fresh", stop_here)
  with pytest.raises(Done):
    w.run()
  assert calls == ["grant", "fakepods", "linked", "fresh"]


def test_the_disk_is_named_as_the_cause_only_below_podlogds_own_floor():
  total = 1000 * 2**30
  floor = podlogd.yield_floor(total)
  assert "too full" in world.pod_log_disk_cause(floor - 1, total)
  assert "not the cause" in world.pod_log_disk_cause(floor, total)


def git(repo, *args):
  subprocess.run(["git", "-C", str(repo), "-c", "user.name=t", "-c", "user.email=t@t", *args], check=True, capture_output=True)


@pytest.fixture
def repo(tmp_path):
  git(tmp_path, "init", "-q")
  (tmp_path / "stock.py").write_text("a = 1\n")
  (tmp_path / "sidepod").mkdir()
  (tmp_path / "sidepod" / "podlinkd.cc").write_text("// pod\n")
  git(tmp_path, "add", "-A")
  git(tmp_path, "commit", "-q", "-m", "x")
  return tmp_path


def test_a_clean_tree_is_accepted(repo):
  assert world.dirty_tracked_files(repo) == []
  world.assert_clean_tree(repo)


def test_a_modified_tracked_file_makes_the_world_refuse_and_names_the_path(repo):
  (repo / "sidepod" / "podlinkd.cc").write_text("// pod, edited\n")
  assert world.dirty_tracked_files(repo) == ["sidepod/podlinkd.cc"]
  with pytest.raises(world.DirtyTree, match=r"sidepod/podlinkd\.cc"):
    world.assert_clean_tree(repo)


def test_a_dirty_tracked_build_product_is_allowed_and_an_untracked_file_is_not_a_dirty_tracked_file(repo):
  for name in ("libx.so", "libx.so.1.2", "libx.a", "x.o"):
    (repo / name).write_text("bin\n")
  git(repo, "add", "-A")
  git(repo, "commit", "-q", "-m", "products")
  for name in ("libx.so", "libx.so.1.2", "libx.a", "x.o"):
    (repo / name).write_text("rebuilt\n")                       # the host build of ./dev overwrites the committed device libraries like this
  (repo / "new_untracked.txt").write_text("x\n")
  assert sorted(world.dirty_tracked_files(repo)) == ["libx.a", "libx.so", "libx.so.1.2", "x.o"]      # untracked files are not in this list: they are refused separately (below)
  (repo / "new_untracked.txt").unlink()
  world.assert_clean_tree(repo)


def test_a_dirty_stock_sink_file_without_a_pod_word_in_its_path_is_refused(repo):
  (repo / "stock.py").write_text("a = 2\n")                       # stands for system/loggerd/uploader.py, athenad.py, swaglog, log.capnp, services.py ...
  with pytest.raises(world.DirtyTree, match=r"stock\.py"):
    world.assert_clean_tree(repo)


def test_a_dirty_pod_named_file_is_refused_even_next_to_dirty_build_products(repo):
  (repo / "libx.so").write_text("bin\n")
  git(repo, "add", "-A")
  git(repo, "commit", "-q", "-m", "so")
  (repo / "libx.so").write_text("rebuilt\n")
  (repo / "sidepod" / "podlinkd.cc").write_text("// edited\n")
  with pytest.raises(world.DirtyTree, match=r"sidepod/podlinkd\.cc") as e:
    world.assert_clean_tree(repo)
  assert "libx.so" not in str(e.value)


def test_the_named_tracked_executable_the_host_build_removes_is_allowed_but_a_stock_sink_executable_is_not():
  assert world.is_build_product("openpilot/tools/replay/replay")
  assert not world.is_build_product("openpilot/system/loggerd/loggerd") and not world.is_build_product("openpilot/system/loggerd/bootlog")


def test_a_staged_only_edit_of_a_stock_file_is_refused(repo):
  (repo / "stock.py").write_text("a = 3\n")
  git(repo, "add", "stock.py")                                     # in the index, work tree equals the index: status "M "
  with pytest.raises(world.DirtyTree, match=r"stock\.py"):
    world.assert_clean_tree(repo)


def test_a_deleted_stock_file_is_refused(repo):
  (repo / "stock.py").unlink()
  with pytest.raises(world.DirtyTree, match=r"stock\.py"):
    world.assert_clean_tree(repo)


def test_a_staged_rename_of_a_stock_file_to_a_build_product_name_is_refused(repo):
  git(repo, "mv", "stock.py", "x.so")
  assert "stock.py" in world.dirty_tracked_files(repo)             # --no-renames: the old path is listed as a deletion
  with pytest.raises(world.DirtyTree, match=r"stock\.py"):
    world.assert_clean_tree(repo)


def test_the_replay_binary_is_accepted_only_when_deleted(repo):
  p = repo / "openpilot" / "tools" / "replay"
  p.mkdir(parents=True)
  (p / "replay").write_text("elf\n")
  git(repo, "add", "-A")
  git(repo, "commit", "-q", "-m", "replay")
  (p / "replay").unlink()
  world.assert_clean_tree(repo)                                    # deleted: what the host build of ./dev does
  (p / "replay").write_text("changed\n")
  with pytest.raises(world.DirtyTree, match=r"tools/replay/replay"):
    world.assert_clean_tree(repo)                                  # modified: refused


def test_a_file_whose_name_only_resembles_a_build_product_is_refused(repo):
  (repo / "notes.so.txt").write_text("x\n")
  (repo / "also.sox").write_text("x\n")
  git(repo, "add", "notes.so.txt", "also.sox")
  git(repo, "commit", "-q", "-m", "n")
  (repo / "notes.so.txt").write_text("y\n")
  (repo / "also.sox").write_text("y\n")
  with pytest.raises(world.DirtyTree, match=r"notes\.so\.txt"):
    world.assert_clean_tree(repo)
  assert not world.is_build_product("cereal/log.capnp") and not world.is_build_product("system/loggerd/loggerd.cc")


def test_only_the_mutation_gate_may_run_a_world_on_a_dirty_tree(repo, monkeypatch):
  (repo / "sidepod" / "podlinkd.cc").write_text("// edited\n")
  monkeypatch.setenv("SIDEPOD_WORLD_DIRTY_OK", "1")
  world.assert_clean_tree(repo)
  monkeypatch.setenv("SIDEPOD_WORLD_DIRTY_OK", "0")
  with pytest.raises(world.DirtyTree):
    world.assert_clean_tree(repo)


def test_the_world_enters_through_the_check():
  import inspect
  assert "assert_clean_tree()" in inspect.getsource(world.World.__enter__)


WAIT, MARK = "all(shows_itself(p.pid) for p in self.procs)", "self.t_steady_ns = time.monotonic_ns()"


def waits_before_the_mark(source: str) -> bool:
  """The wait is in a line of code (comment lines do not count) before the line that sets the mark."""
  code = "".join(line for line in source.splitlines(True) if not line.lstrip().startswith("#"))
  return 0 <= code.find(WAIT) < code.find(MARK)


def test_the_world_waits_for_every_helper_to_show_itself_before_it_sets_the_mark():
  import inspect
  assert waits_before_the_mark(inspect.getsource(world.World))


@pytest.mark.parametrize("broken", ["commented out", "removed", "after the mark"])
def test_the_check_of_that_wait_refuses_a_world_that_no_longer_waits_before_the_mark(broken):
  import inspect
  lines = inspect.getsource(world.World).splitlines(True)
  wait, mark = (next(i for i, line in enumerate(lines) if what in line) for what in (WAIT, MARK))
  if broken == "commented out":
    lines[wait] = "    # " + lines[wait].lstrip()
  elif broken == "removed":
    del lines[wait]
  else:
    lines.insert(mark, lines.pop(wait))                                   # popping the wait moves the mark up one: this puts the wait right after it
  assert not waits_before_the_mark("".join(lines))


# ---------------------------------------------------------------------------------------------------------- the ancestry sampler's classifier
def _supclass():
  import importlib.util
  from pathlib import Path
  spec = importlib.util.spec_from_file_location("supclass", Path(world.__file__).parent / "helpers" / "supclass.py")
  m = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(m)
  return m


def test_a_child_sampled_between_fork_and_exec_is_not_a_supervisor_though_it_shows_the_parents_command_line():
  sc = _supclass()
  sups, cache = {}, {}
  named = lambda pid: True                                            # every sample shows "sidepod.supervisor" in the command line (the forked copy of the parent)
  assert sc.is_supervisor(327, 1000, 1, "S", sups, cache, named)      # the real supervisor: parent is the manager
  sups[327] = 1000
  assert not sc.is_supervisor(328, 1100, 327, "S", sups, cache, named)   # its child, still the parent's image
  assert (328, 1100) not in cache                                     # and nothing cached that would stick after the exec
  assert not sc.is_supervisor(328, 1100, 327, "S", sups, cache, lambda pid: False)


def test_a_restarted_supervisor_under_the_manager_is_still_found_and_a_gone_process_is_not_one():
  sc = _supclass()
  sups, cache = {327: 1000}, {}
  assert sc.is_supervisor(500, 2000, 1, "S", sups, cache, lambda pid: True)

  def gone(pid):
    raise OSError
  assert not sc.is_supervisor(501, 2001, 1, "S", sups, cache, gone)
  assert not sc.is_supervisor(502, 2002, 1, "Z", sups, cache, lambda pid: True)


# ---------------------------------------------------------------------------------------------------- the `./dev` runtime copy
GENERATED = tuple(sorted(world.GENERATED_PATHS))


def _make_checkout(root):
  """A checkout with tracked stock, pod-named and GENERATED files, and (when asked) a runtime copy at the place `./dev` puts it, with its own repository."""
  git(root, "init", "-q")
  (root / ".gitignore").write_text(".host_runtime/\n")
  for name in ("stock.py", "uploader.py", "sidepod/podlinkd.cc", *GENERATED):
    (root / name).parent.mkdir(parents=True, exist_ok=True)
    (root / name).write_text("original\n")
  git(root, "add", "-A")
  git(root, "commit", "-q", "-m", "x")


def _make_runtime_copy(root):
  """The copy `./dev` makes: a clone of the checkout's HEAD at <root>/.host_runtime/<system>-<machine>/<bucket>/worktree, with its own repository."""
  copy = root / ".host_runtime" / "linux-x86_64" / "shared" / "worktree"
  copy.parent.mkdir(parents=True)
  subprocess.run(["git", "clone", "-q", str(root), str(copy)], check=True)
  return copy


@pytest.fixture
def checkout(tmp_path):
  _make_checkout(tmp_path)
  return tmp_path, _make_runtime_copy(tmp_path)


def test_the_checkout_a_runtime_copy_was_synced_from_is_found_and_a_plain_checkout_has_none(checkout):
  root, copy = checkout
  assert world.source_worktree(copy) == root.resolve()
  assert world.source_worktree(root) is None and world.source_worktree(root / "sidepod") is None


def test_generated_files_rewritten_by_the_build_of_a_runtime_copy_do_not_trip_the_check_and_nothing_is_exempted_by_name(checkout):
  root, copy = checkout
  for name in GENERATED:
    (copy / name).write_text("rewritten with the absolute paths of the build\n")
  assert sorted(world.dirty_tracked_files(copy)) == sorted(GENERATED)       # the copy IS dirty by exactly these files ...
  world.assert_clean_tree(copy)                                             # ... and the world accepts it, because the checkout it was made from is clean
  for name in GENERATED:                                                    # the same dirt in a checkout the tests run in directly is refused, file by file
    (root / name).write_text("rewritten\n")
    with pytest.raises(world.DirtyTree, match=name.rsplit("/", 1)[1]):
      world.assert_clean_tree(root)
    git(root, "checkout", "--", name)
  assert not any(world.is_accepted_dirty(" M", n) for n in GENERATED)


def test_an_uncommitted_edit_in_the_checkout_of_a_runtime_copy_is_refused_with_the_path(checkout):
  root, copy = checkout
  (root / "stock.py").write_text("edited\n")                                # the copy still holds the committed text: the SOURCE is what the world certifies
  assert world.dirty_tracked_files(copy) == []
  with pytest.raises(world.DirtyTree, match=r"stock\.py"):
    world.assert_clean_tree(copy)
  git(root, "checkout", "--", "stock.py")
  (root / GENERATED[0]).write_text("edited by hand\n")                      # a generated file edited in the CHECKOUT is an edit like any other
  with pytest.raises(world.DirtyTree, match=r"acados_ocp_long\.json"):
    world.assert_clean_tree(copy)


def test_a_dirty_runtime_copy_path_that_carries_a_pod_word_is_refused_because_the_manager_prints_it(checkout):
  root, copy = checkout
  (copy / "sidepod" / "podlinkd.cc").write_text("changed in the copy\n")
  with pytest.raises(world.DirtyTree, match=r"sidepod/podlinkd\.cc"):
    world.assert_clean_tree(copy)


def test_the_mutation_gate_still_may_run_on_a_dirty_runtime_copy_and_checkout(checkout, monkeypatch):
  root, copy = checkout
  (root / "stock.py").write_text("edited\n")
  monkeypatch.setenv("SIDEPOD_WORLD_DIRTY_OK", "1")
  world.assert_clean_tree(copy)


def test_a_stock_file_edited_only_in_the_runtime_copy_is_refused_pod_word_or_not(checkout):
  root, copy = checkout
  (copy / "uploader.py").write_text("changed in the copy only\n")           # the source is clean: the OLD guard accepted this
  with pytest.raises(world.DirtyTree, match=r"uploader\.py"):
    world.assert_clean_tree(copy)


def test_a_runtime_copy_at_another_commit_than_the_checkout_is_refused(checkout):
  root, copy = checkout
  (root / "stock.py").write_text("second\n")
  git(root, "commit", "-q", "-am", "second")                                  # the checkout moved on, the copy was not synced
  with pytest.raises(world.DirtyTree, match=r"is at .* but the checkout"):
    world.assert_clean_tree(copy)


def test_an_untracked_not_ignored_file_in_the_checkout_is_refused_in_both_layouts(checkout):
  root, copy = checkout
  (root / "sitecustomize.py").write_text("import os\n")                       # `./dev` would copy it into the runtime copy, where python runs it
  with pytest.raises(world.DirtyTree, match=r"sitecustomize\.py"):
    world.assert_clean_tree(copy)
  with pytest.raises(world.DirtyTree, match=r"sitecustomize\.py"):
    world.assert_clean_tree(root)
  (root / "sitecustomize.py").unlink()
  (root / ".gitignore").write_text(".host_runtime/\nscratch.txt\n")
  git(root, "commit", "-q", "-am", "ignore")
  git(copy, "pull", "-q")
  (root / "scratch.txt").write_text("ignored files are not copied\n")
  world.assert_clean_tree(copy)


def test_every_generated_path_is_accepted_and_only_those(checkout):
  root, copy = checkout
  for name in GENERATED:
    (copy / name).write_text("build wrote this\n")
  world.assert_clean_tree(copy)
  (copy / "stock.py").write_text("x\n")
  with pytest.raises(world.DirtyTree, match=r"stock\.py"):
    world.assert_clean_tree(copy)


# ---------------------------------------------------------------------------------------------- which procLog rows the world test calls persistent
S = 10 ** 9


def proclog_result(rows, before=20, mark=4, after=2, daemon_gap=None, lives=()):
  """`before` procLog samples 2 s apart and then `after` past the SIGTERM; the helpers were started at sample `mark` (None: no mark was recorded).
  rows: name -> one state letter per sample, '.' = absent. logmessaged and proclogd are alive throughout, except logmessaged in sample `daemon_gap`.
  lives: (start time, [(name, command line ..., state) or None per sample]) of processes that all have pid 200."""
  msgs = []
  for i in range(before + after):
    procs = [{"pid": k + 2, "startTime": 1.0, "name": d, "cmdline": [d], "state": ord("S")} for k, d in enumerate(test_world.STOCK_DAEMONS) if not (i == daemon_gap and k == 0)]
    procs += [{"pid": 100 + k, "startTime": 1.0, "name": n, "cmdline": [n], "state": ord(s[i])} for k, (n, s) in enumerate(rows.items()) if i < len(s) and s[i] != "."]
    procs += [{"pid": 200, "startTime": start, "name": s[i][0], "cmdline": s[i][1:-1], "state": ord(s[i][-1])} for start, s in lives if i < len(s) and s[i]]
    msgs.append({"_t": (i + 1) * 2 * S, "procs": procs})
  return types.SimpleNamespace(msgs={("procLog", "rlog"): msgs}, t_steady_ns=0 if mark is None else (mark + 1) * 2 * S, t_sigterm_ns=(before * 2 + 1) * S,
                               tmp="/nowhere", route="")


def persistent_names(res):
  return {name for name, _ in test_world.persistent_rows(res)} - set(test_world.STOCK_DAEMONS)


# 20 samples before the SIGTERM, the mark at sample 4: 16 are counted and 14 of them needed
@pytest.mark.parametrize("states, persistent", [
  ("." * 4 + "S" * 16, True),                  # starts exactly at the mark
  ("." * 6 + "S" * 14, True),                  # 14 of 16
  ("." * 7 + "S" * 13, False),                 # 13 of 16: starts late
  ("." * 4 + "S" * 13 + "." * 3, False),       # 13 of 16: gone early
  ("S" * 4 + "." * 3 + "S" * 13, False),       # samples before the mark do not help
  ("." * 7 + "S" * 15, False),                 # samples after the SIGTERM do not help
  ("S" + "Z" * 19, True),                      # alive at first sight, before the mark: a zombie later still counts
  ("Z" * 20, False),                           # a zombie at first sight never counts
])
def test_a_row_is_persistent_by_its_share_of_the_samples_after_the_mark(states, persistent):
  assert persistent_names(proclog_result({"x": states})) == ({"x"} if persistent else set())


def test_persistent_rows_refuses_too_few_samples_and_a_missing_mark():
  persistent_names(proclog_result({}, before=12, mark=4))                  # 8 counted: enough
  for res in (proclog_result({}, before=11, mark=4),                       # 7 counted
              proclog_result({}, before=7, mark=0),                        # 7 in all
              proclog_result({}, mark=None)):
    with pytest.raises(AssertionError):
      persistent_names(res)


def test_a_stock_daemon_must_be_in_every_sample_from_the_mark_on_and_not_before():
  persistent_names(proclog_result({}, daemon_gap=3))
  with pytest.raises(AssertionError, match="logmessaged"):
    persistent_names(proclog_result({}, daemon_gap=4))


def shows(*parts):
  """(program, state, samples) ... -> one entry per sample; OLD is A's command line under the parent's name (caught inside its exec)."""
  return [None if prog is None else (*prog, state) for prog, state, n in parts for _ in range(n)]


OLD, A, B = ("python", "/bin/a"), ("a", "/bin/a"), ("b", "/bin/b")


@pytest.mark.parametrize("lives, rows", [
  ([(1.0, shows((OLD, "R", 1), (A, "S", 19)))], [A]),                                   # the parent's name before the mark does not count
  ([(1.0, shows((A, "S", 3), (B, "S", 17)))], [B]),                                     # an exec before the mark
  ([(1.0, shows((A, "S", 12), (B, "S", 8)))], [A, B]),                                  # an exec after the mark shows both programs
  ([(1.0, shows((A, "S", 19), (B, "S", 1)))], [A, B]),                                  # also in the last sample
  ([(1.0, shows((A, "S", 4), (B, "S", 1), (A, "S", 15)))], [A, B]),                     # and in the first counted one only
  ([(1.0, shows((OLD, "R", 1), (A, "S", 1), (A, "Z", 18)))], [A]),                      # a zombie since before the mark: what it last showed alive
  ([(1.0, shows((A, "S", 10), (("a",), "Z", 10)))], [A]),                               # what a zombie shows never counts
  ([(1.0, shows((A, "S", 12))), (25.0, shows((None, "", 12), (A, "S", 8)))], []),       # a reused pid: two processes, neither long enough
  ([(1.0, shows((A, "S", 3))), (7.0, shows((None, "", 3), (B, "Z", 17)))], []),         # a reused pid: a zombie at its own first sight
])
def test_a_process_counts_under_every_program_it_shows_after_the_mark(lives, rows):
  got = test_world.persistent_rows(proclog_result({}, lives=lives))
  assert {r: n for r, n in got.items() if r[0] not in test_world.STOCK_DAEMONS} == dict.fromkeys(rows, 1)


def test_the_filter_sees_the_whole_command_line_and_only_the_failure_text_is_cut():
  """a long folder name used to turn `sidepod` into `sidepo`: the word the pod-row filter looks for must survive any path length"""
  cmd = "/" + "x" * 112 + "/sidepod/helper"                                   # "pod" starts after character 114 and ends after 120
  got = test_world.persistent_rows(proclog_result({}, lives=[(1.0, shows((("h", cmd), "S", 20)))]))
  rows = [r for r in got if r[0] == "h"]
  assert rows == [("h", cmd)] and test_world.POD_ROW.search(" ".join(rows[0])) and not test_world.POD_ROW.search("h " + cmd[:120])
  assert test_world.short(got)[("h", cmd[:120])] == 1


def test_a_child_caught_before_its_exec_does_not_show_itself_yet():
  r, w = os.pipe()
  pid = os.fork()                                                            # a copy of this process that waits before its exec
  if pid == 0:
    os.close(w)
    os.read(r, 1)
    os.execv("/bin/sleep", ["sleep", "60"])
  os.close(r)
  try:
    assert not world.shows_itself(pid)
    os.write(w, b"x")
    t_end = time.monotonic() + 10
    while not world.shows_itself(pid) and time.monotonic() < t_end:
      time.sleep(0.01)
    assert world.shows_itself(pid) and Path(f"/proc/{pid}/comm").read_text() == "sleep\n"
    os.kill(pid, signal.SIGKILL)
    os.waitid(os.P_PID, pid, os.WEXITED | os.WNOWAIT)
    assert world.shows_itself(pid)                                           # a zombie has no command line and is not waited for
  finally:
    os.close(w)
    os.kill(pid, signal.SIGKILL)
    os.waitpid(pid, 0)
