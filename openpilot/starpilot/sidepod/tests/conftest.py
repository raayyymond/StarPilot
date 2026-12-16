"""Test-only: a failing podlinkd test keeps the daemon's log and what became of the process (exit status / signal) in a folder
that outlives the bench (see test_podlinkd_util.Bench.keep_evidence), and the path is printed in the failure text."""
import pytest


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
