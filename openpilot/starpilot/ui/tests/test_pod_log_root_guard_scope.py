"""The pod-log session guard also covers tests OUTSIDE openpilot/starpilot/sidepod/tests (it sits in the repository's root conftest.py).

No environment variable is read here (the release gate scans files outside the sidepod folder): the pod code's own readers answer where the pod log would go.
"""
from openpilot.starpilot.sidepod.tests import podlog_guard as G


def test_a_ui_test_session_runs_with_a_private_pod_log_root():
  roots = G.effective_roots()
  products = G.product_roots()
  assert roots and not any(G._inside(root, prod) for root in roots.values() for prod in products), (roots, products)