"""The test session never points the pod log at the product folder (podlog_guard.py), and a release marker cannot make it do so silently."""
import os

import pytest

from openpilot.starpilot.sidepod.tests import podlog_guard as G


def test_the_session_runs_with_a_private_pod_log_root():
  root = os.environ.get("POD_LOG_ROOT")
  assert root, "the session start did not set POD_LOG_ROOT"
  assert not any(G._inside(root, p) for p in G.product_roots())


def test_an_override_that_points_at_a_product_location_fails_the_check(monkeypatch):
  for p in sorted(G.product_roots()):
    monkeypatch.setenv("POD_LOG_ROOT", p)
    with pytest.raises(G.GuardError):
      G.check()
    monkeypatch.setenv("POD_LOG_ROOT", os.path.join(p, "sub"))      # inside it is the same
    with pytest.raises(G.GuardError):
      G.check()


def test_ensure_sets_a_temporary_root_when_none_is_set(monkeypatch):
  monkeypatch.delenv("POD_LOG_ROOT", raising=False)
  made = G.ensure()
  try:
    assert made and os.environ["POD_LOG_ROOT"] == made and os.path.isdir(made)
  finally:
    import shutil
    shutil.rmtree(made, ignore_errors=True)


def test_an_ignored_override_fails(monkeypatch, tmp_path):
  """the release builder's inert override: the readers answer the product root although POD_LOG_ROOT is set"""
  from openpilot.starpilot.sidepod.podlog import paths
  monkeypatch.setenv("POD_LOG_ROOT", str(tmp_path))
  product = sorted(G.product_roots())[0]
  monkeypatch.setattr(paths, "pod_log_root", lambda: product)
  with pytest.raises(G.GuardError):
    G.check()
