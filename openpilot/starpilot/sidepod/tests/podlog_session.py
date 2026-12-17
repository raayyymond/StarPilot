"""The pytest session hooks of the pod log guard (podlog_guard.py), called from the repository's root conftest.py.

They live here, under sidepod/tests, because the release strips that folder: the root conftest imports this module only if it exists and does nothing
in a release (see conftest.py).
"""
import os
import shutil

import pytest

from openpilot.starpilot.sidepod.tests import podlog_guard

_PODLOG_TMP = []


def session_start(session):
  try:
    made = podlog_guard.ensure()
  except podlog_guard.GuardError as e:
    pytest.exit(f"podlog guard: {e}", returncode=3)
  if made:
    _PODLOG_TMP.append(made)


def session_finish(session, exitstatus):
  while _PODLOG_TMP:
    folder = _PODLOG_TMP.pop()
    if os.environ.get("POD_LOG_ROOT") == folder:
      del os.environ["POD_LOG_ROOT"]
    shutil.rmtree(folder, ignore_errors=True)
  podlog_guard.release_calibration()