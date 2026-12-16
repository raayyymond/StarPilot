"""Markers of the sidepod tests.  They SELECT, they never exclude by default: a plain run runs every test.

  python_reference  the file exists to compare a native core against the Python reference tracker (or to replay it): the Python core takes 5-8 s per cycle
                    on the comma 4 (aarch64), so on a device these files are the slow ones.  Deselect with `-m "not python_reference"`.
  montecarlo        the file runs seeded simulated drives / statistical simulation (minutes of CPU per file).  Deselect with `-m "not montecarlo"`.

Which markers a "device set" would exclude is the owner's decision (cfix report, item 13b); nothing here applies one.
Also: a failing podlinkd test keeps the daemon's log and exit status in a folder that outlives the bench (see test_podlinkd_util.Bench.keep_evidence).
"""
import pytest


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


# The session guard for the pod log folder (podlog_guard.py) is in the repository's root `conftest.py`: it must cover every test under the repository
# (UI, galaxy, simhil, ... tests also import the pod code), not only the runs whose paths are under this folder.

@pytest.hookimpl(hookwrapper=True)
def pytest_runtest_makereport(item, call):
  outcome = yield
  rep = outcome.get_result()
  if rep.when != "call" or not rep.failed:
    return
  for b in getattr(item, "_podlinkd_benches", ()):
    try:
      dest = b.keep_evidence(f"test failed: {item.nodeid}")
      rep.sections.append(("podlinkd daemon evidence", f"daemon: {b.daemon.status_text()}\nkept in: {dest}"))
    except Exception as ex:  # noqa: BLE001  (evidence is best effort, never a second failure)
      rep.sections.append(("podlinkd daemon evidence", f"could not keep evidence: {ex!r}"))
