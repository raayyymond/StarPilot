"""The release switch (`sidepod/release.py`): `sidepod_release.json` decides, `prebuilt` does not; development switches are ignored in a release."""
import json
import os

import pytest

from openpilot.starpilot.sidepod import release
from openpilot.starpilot.sidepod.tests.isolation.release_rig import write

COMMIT = "a" * 40


def record(root, listed=None, **over):
  files = listed or {}
  for rel, data in files.items():
    write(root, rel, data)
  d = {"schema_version": 1, "release": "sidepod-v0.0.1", "source_commit": COMMIT, "build_id": "b1",
       "pod_application": {"version": "placeholder", "status": "placeholder"}, "pod_os": {"version": "placeholder", "status": "placeholder"},
       "files": {rel: release.sha256_file(root / rel) for rel in files} or {"a.bin": "0" * 64}}
  d.update(over)
  write(root, release.RELEASE_FILE, json.dumps(d))
  return d


def test_valid_file_is_a_release(tmp_path):
  record(tmp_path, {"bin/podlinkd": b"abc"})
  assert release.is_release(tmp_path) and release.read_release(tmp_path)["release"] == "sidepod-v0.0.1"


def test_prebuilt_alone_is_not_a_release(tmp_path):
  (tmp_path / "prebuilt").touch()
  assert not release.is_release(tmp_path) and not release.release_file_present(tmp_path)


def test_a_missing_file_is_not_a_release(tmp_path):
  assert not release.is_release(tmp_path)


@pytest.mark.parametrize("over", [{"schema_version": 2}, {"source_commit": "abc"}, {"build_id": ""}, {"release": 3}, {"pod_os": {"version": "1"}},
                                   {"pod_application": None}, {"files": {}}, {"files": {"../x": "0" * 64}}, {"files": {"/etc/x": "0" * 64}},
                                   {"files": {"a": "zz"}}])
def test_a_malformed_record_is_not_a_release(tmp_path, over):
  record(tmp_path, {"f": b"x"}, **over)
  assert not release.is_release(tmp_path)


def test_garbage_and_directories_are_not_a_release(tmp_path):
  write(tmp_path, release.RELEASE_FILE, "{not json")
  assert not release.is_release(tmp_path)
  (tmp_path / release.RELEASE_FILE).unlink()
  (tmp_path / release.RELEASE_FILE).mkdir()
  assert not release.is_release(tmp_path)


def test_a_changed_listed_file_is_not_a_release(tmp_path):
  record(tmp_path, {"bin/podlinkd": b"abc"})
  write(tmp_path, "bin/podlinkd", b"abd")
  assert not release.is_release(tmp_path)
  (tmp_path / "bin/podlinkd").unlink()
  assert not release.is_release(tmp_path)


def test_a_symlinked_record_or_file_is_not_a_release(tmp_path):
  record(tmp_path / "real", {"f": b"x"})
  os.symlink(tmp_path / "real" / release.RELEASE_FILE, tmp_path / release.RELEASE_FILE)
  assert not release.is_release(tmp_path)


def test_dev_env_reads_the_environment_in_a_development_tree(tmp_path, monkeypatch):
  monkeypatch.setenv("PODTRACKD_CORE", "py")
  assert release.dev_env("PODTRACKD_CORE", root=tmp_path) == "py"
  assert release.dev_env("NOT_SET_ANYWHERE", "d", root=tmp_path) == "d"
  assert release.dev_environ(tmp_path).get("PODTRACKD_CORE") == "py"


def test_dev_env_is_ignored_in_a_release(tmp_path, monkeypatch):
  record(tmp_path, {"f": b"x"})
  monkeypatch.setenv("PODTRACKD_CORE", "py")
  assert release.dev_env("PODTRACKD_CORE", "auto", root=tmp_path) == "auto"
  assert release.dev_environ(tmp_path) == {}


def test_a_broken_release_record_still_switches_the_development_options_off(tmp_path, monkeypatch):
  """A tampered release (file present, hashes wrong) must not turn into a development build."""
  record(tmp_path, {"f": b"x"})
  write(tmp_path, "f", b"tampered")
  assert not release.is_release(tmp_path)
  monkeypatch.setenv("PODTRACKD_CORE", "py")
  assert release.dev_env("PODTRACKD_CORE", "auto", root=tmp_path) == "auto"


def test_the_environment_argument_is_also_cut(tmp_path):
  record(tmp_path, {"f": b"x"})
  assert release.dev_env("X", "d", root=tmp_path, env={"X": "1"}) == "d"
  assert release.dev_env("X", "d", root=tmp_path / "other", env={"X": "1"}) == "1"


# ---- the call sites changed in this package: each ignores its switch in a release
@pytest.fixture
def as_release(tmp_path, monkeypatch):
  record(tmp_path, {"f": b"x"})
  monkeypatch.setattr(release, "DEFAULT_ROOT", tmp_path)
  return tmp_path


def test_latency_budget_override_is_ignored_in_a_release(as_release, monkeypatch):
  from openpilot.starpilot.sidepod.limits import LATENCY_BUDGET_ENV, latency_budget_ns
  monkeypatch.setenv(LATENCY_BUDGET_ENV, "150")
  assert latency_budget_ns() == 100_000_000
  assert latency_budget_ns({LATENCY_BUDGET_ENV: "150"}) == 150_000_000     # an explicit mapping is a caller's argument, not the environment


def test_latency_budget_override_works_in_development(tmp_path, monkeypatch):
  from openpilot.starpilot.sidepod.limits import LATENCY_BUDGET_ENV, latency_budget_ns
  monkeypatch.setattr(release, "DEFAULT_ROOT", tmp_path)
  monkeypatch.setenv(LATENCY_BUDGET_ENV, "150")
  assert latency_budget_ns() == 150_000_000


def test_stock_root_override_is_ignored_in_a_release(as_release, monkeypatch):
  from openpilot.starpilot.sidepod import isolation_guard
  monkeypatch.setenv(isolation_guard.ROOT_ENV, "/elsewhere")
  assert isolation_guard.stock_root() != "/elsewhere"


def test_pod_log_root_override_is_ignored_in_a_release(as_release, monkeypatch):
  from openpilot.starpilot.sidepod.podlog import paths
  monkeypatch.setenv("POD_LOG_ROOT", "/elsewhere")
  assert paths.pod_log_root() != "/elsewhere"


def test_pod_log_root_override_works_in_development(tmp_path, monkeypatch):
  from openpilot.starpilot.sidepod.podlog import paths
  monkeypatch.setattr(release, "DEFAULT_ROOT", tmp_path)
  monkeypatch.setenv("POD_LOG_ROOT", "/elsewhere")
  assert paths.pod_log_root() == "/elsewhere"
