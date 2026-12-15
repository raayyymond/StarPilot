"""Session guard for every test run under this repository: the pod log folder of the product is never a test's scratch.

It lives here (not in sidepod/tests/conftest.py) because tests outside the sidepod folder (ui, galaxy, simhil) also import the pod code, and a conftest
only applies to the runs whose paths are under its folder.  The rules and the checks are in openpilot/starpilot/sidepod/tests/podlog_guard.py.
"""
_PODLOG_TMP = []


def pytest_sessionstart(session):
  import pytest

  from openpilot.starpilot.sidepod.tests import podlog_guard
  try:
    made = podlog_guard.ensure()
  except podlog_guard.GuardError as e:
    pytest.exit(f"podlog guard: {e}", returncode=3)
  if made:
    _PODLOG_TMP.append(made)


def pytest_sessionfinish(session, exitstatus):
  import os
  import shutil
  while _PODLOG_TMP:
    folder = _PODLOG_TMP.pop()
    if os.environ.get("POD_LOG_ROOT") == folder:
      del os.environ["POD_LOG_ROOT"]
    shutil.rmtree(folder, ignore_errors=True)
