"""Markers of the sidepod tests.  They SELECT, they never exclude by default: a plain run runs every test.

  python_reference  the file exists to compare a native core against the Python reference tracker (or to replay it): the Python core takes 5-8 s per cycle
                    on the comma 4 (aarch64), so on a device these files are the slow ones.  Deselect with `-m "not python_reference"`.
  montecarlo        the file runs seeded simulated drives / statistical simulation (minutes of CPU per file).  Deselect with `-m "not montecarlo"`.

Which markers a "device set" would exclude is the owner's decision (cfix report, item 13b); nothing here applies one.
"""


def pytest_configure(config):
  config.addinivalue_line("markers", "python_reference: compares against, or replays, the Python reference tracker core (slow on the device)")
  config.addinivalue_line("markers", "tool_gap(missing, reason): needs a tool the device lacks: skips on the device, FAILS on a PC (tests/strict.py)")
  config.addinivalue_line("markers", "montecarlo: seeded simulated drives or statistical simulation (slow on the device)")


def pytest_runtest_setup(item):
  from openpilot.starpilot.sidepod.tests.strict import skip_missing_tool
  for marker in item.iter_markers("tool_gap"):
    missing, reason = marker.args
    if missing:
      skip_missing_tool(reason)


# ---- the pod log folder of the product is never a test's scratch (podlog_guard.py)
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
