"""Session guard for every test run under this repository: the pod log folder of the product is never a test's scratch.

It lives here (not in sidepod/tests/conftest.py) because tests outside the sidepod folder (ui, galaxy, simhil) also import the pod code, and a conftest
only applies to the runs whose paths are under its folder.  The rules and the checks are in openpilot/starpilot/sidepod/tests/podlog_session.py and
podlog_guard.py.

This file ships in a release, so it is inert there: it does nothing when the release marker `sidepod_release.json` (RELEASE_FILE of
openpilot/starpilot/sidepod/release.py) exists at the repository root, and nothing when the sidepod test modules are absent (the release strips them).
It reads no environment variable itself.
"""
import os


def _hooks():
  if os.path.lexists(os.path.join(os.path.dirname(os.path.abspath(__file__)), "sidepod_release.json")):
    return None
  try:
    from openpilot.starpilot.sidepod.tests import podlog_session
  except ImportError:
    return None
  return podlog_session


def pytest_sessionstart(session):
  hooks = _hooks()
  if hooks is not None:
    hooks.session_start(session)


def pytest_sessionfinish(session, exitstatus):
  hooks = _hooks()
  if hooks is not None:
    hooks.session_finish(session, exitstatus)