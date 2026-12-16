"""The root conftest.py (pod log session guard) is inert in a release and without the sidepod test modules, and active otherwise.

Each case runs a small pytest session in a temp folder holding a copy of the root conftest.py and a STUB `openpilot` package: the stub decides whether the
guard module exists, and records when its hooks run.
"""
import subprocess
import sys
from pathlib import Path

ROOT_CONFTEST = Path(__file__).resolve().parents[4] / "conftest.py"
STUB = '''
from pathlib import Path
def session_start(session):
  Path(__file__).with_name("RAN_START").write_text("x")
def session_finish(session, exitstatus):
  Path(__file__).with_name("RAN_FINISH").write_text("x")
'''


def _session(tmp_path, stub_module, release):
  (tmp_path / "conftest.py").write_text(ROOT_CONFTEST.read_text())
  pkg = tmp_path / "openpilot/starpilot/sidepod/tests"
  pkg.mkdir(parents=True)
  for d in (tmp_path / "openpilot", tmp_path / "openpilot/starpilot", tmp_path / "openpilot/starpilot/sidepod", pkg):
    (d / "__init__.py").write_text("")
  if stub_module:
    (pkg / "podlog_session.py").write_text(STUB)
  if release:
    (tmp_path / "sidepod_release.json").write_text("{}")
  (tmp_path / "test_x.py").write_text("def test_x():\n  pass\n")
  done = subprocess.run([sys.executable, "-m", "pytest", "-q", "-p", "no:cacheprovider", str(tmp_path / "test_x.py")], cwd=tmp_path, capture_output=True, text=True)
  return done, pkg


def test_control_the_hooks_run_when_the_module_exists_and_there_is_no_release(tmp_path):
  done, pkg = _session(tmp_path, stub_module=True, release=False)
  assert done.returncode == 0, done.stdout + done.stderr
  assert (pkg / "RAN_START").exists() and (pkg / "RAN_FINISH").exists()


def test_without_the_guard_module_the_session_starts_without_error(tmp_path):
  done, pkg = _session(tmp_path, stub_module=False, release=False)
  assert done.returncode == 0, done.stdout + done.stderr
  assert "Error" not in done.stdout + done.stderr


def test_with_the_release_marker_it_does_nothing(tmp_path):
  done, pkg = _session(tmp_path, stub_module=True, release=True)
  assert done.returncode == 0, done.stdout + done.stderr
  assert not (pkg / "RAN_START").exists() and not (pkg / "RAN_FINISH").exists()