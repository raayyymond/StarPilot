"""The supervisor classifier of the ancestry sampler (helpers/supclass.py), both directions of the fork-before-exec case. No world, no /proc."""
import importlib.util
from pathlib import Path


def _supclass():
  spec = importlib.util.spec_from_file_location("supclass_t", Path(__file__).parent / "helpers" / "supclass.py")
  m = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(m)
  return m


def test_a_supervisor_first_seen_with_the_launchers_command_line_is_decided_at_a_later_sample():
  sc, sups, cache = _supclass(), {}, {}
  # sample 1: forked by the launcher, not exec'd yet: its command line is the launcher's (same as its parent's, names no supervisor)
  assert not sc.is_supervisor(327, 1000, 300, "S", sups, cache, lambda pid: False, lambda pid, ppid: True)
  assert (327, 1000) not in cache                                    # no verdict stored
  # sample 2: exec'd, now it names the supervisor and differs from its parent's
  assert sc.is_supervisor(327, 1000, 300, "S", sups, cache, lambda pid: True, lambda pid, ppid: False)


def test_a_child_first_seen_with_the_supervisors_command_line_is_never_one_and_nothing_sticks():
  sc, sups, cache = _supclass(), {}, {}                              # its parent was not recorded (missed): ppid not in sups
  assert not sc.is_supervisor(328, 1100, 327, "S", sups, cache, lambda pid: True, lambda pid, ppid: True)    # sample 1: parent's command line
  assert (328, 1100) not in cache
  assert not sc.is_supervisor(328, 1100, 327, "S", sups, cache, lambda pid: False, lambda pid, ppid: False)  # sample 2: its own (sleep ...)


def test_an_empty_command_line_is_not_a_verdict(tmp_path):
  sc, sups, cache = _supclass(), {}, {}
  cmdline = tmp_path / "327" / "cmdline"
  cmdline.parent.mkdir()
  cmdline.write_bytes(b"")                                           # sample 1: inside execve
  read = lambda pid: sc.names_supervisor(pid, str(tmp_path))
  assert not sc.is_supervisor(327, 1000, 300, "S", sups, cache, read, lambda pid, ppid: False)
  assert (327, 1000) not in cache
  cmdline.write_bytes(b"python3\0-m\0openpilot.starpilot.sidepod.supervisor\0")   # sample 2: exec'd
  assert sc.is_supervisor(327, 1000, 300, "S", sups, cache, read, lambda pid, ppid: False)

