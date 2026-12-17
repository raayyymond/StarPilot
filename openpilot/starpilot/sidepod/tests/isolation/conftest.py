"""The `device_release/` group is NOT part of the default isolation suite: it checks the committed device binaries, which are known to be stale
today and cannot be rebuilt on a PC (no aarch64 toolchain). Run it before any device test:

    SIDEPOD_DEVICE_RELEASE=1 ./dev pytest openpilot/starpilot/sidepod/tests/isolation/device_release -q

Steps to make it pass: podlog/UPLOADS.md, section "Before any device test".
"""
import os


def pytest_ignore_collect(collection_path, config):
  if "device_release" in collection_path.parts and not os.environ.get("SIDEPOD_DEVICE_RELEASE"):
    return True
  return None


def pytest_collection_finish(session):
  """Start the worlds that the collected tests use, all at once, so they run side by side while the quick tests run (worldpool.py)."""
  if session.config.option.collectonly:
    return
  from openpilot.starpilot.sidepod.tests.isolation import pidns, worldpool
  names = worldpool.wanted(session.items)
  if names and pidns.unprivileged_pid_namespace() is None:
    worldpool.session_pool(session.config).start(names)


def pytest_sessionfinish(session, exitstatus):
  from openpilot.starpilot.sidepod.tests.isolation import worldpool
  worldpool.shutdown_session_pool()
