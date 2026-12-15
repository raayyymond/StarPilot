"""The world's own precondition (no uncommitted tracked file: see `world.assert_clean_tree`) and the process-ancestry classifier's fork-before-exec case.
No world is started here: a few git calls on a throw-away repository, and pure functions."""
import subprocess

import pytest

from openpilot.starpilot.sidepod.tests.isolation import world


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


def test_a_modified_stock_file_or_build_product_without_a_pod_word_does_not_trip_it_and_an_untracked_file_does_not_count(repo):
  (repo / "stock.py").write_text("a = 2\n")                       # the build of ./dev rewrites tracked products like this before every run
  (repo / "new_untracked.txt").write_text("x\n")
  assert world.dirty_tracked_files(repo) == ["stock.py"]
  world.assert_clean_tree(repo)                                  # no pod word in the path: nothing the boot-log scan could flag
  (repo / "sidepod" / "podlinkd.cc").write_text("// edited\n")
  with pytest.raises(world.DirtyTree, match=r"sidepod/podlinkd\.cc"):
    world.assert_clean_tree(repo)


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
