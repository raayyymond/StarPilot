"""The pod-log session guard also covers tests OUTSIDE openpilot/starpilot/sidepod/tests (it sits in the repository's root conftest.py)."""
import os

from openpilot.starpilot.sidepod.tests import podlog_guard as G


def test_a_ui_test_session_runs_with_a_private_pod_log_root():
  root = os.environ.get("POD_LOG_ROOT")
  assert root, "the session start did not set POD_LOG_ROOT for a run outside the sidepod tests folder"
  assert not any(G._inside(root, p) for p in G.product_roots())
