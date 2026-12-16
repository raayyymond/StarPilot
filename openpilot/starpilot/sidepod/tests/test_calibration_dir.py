"""The calibration folder has one reader (`preferences.calibration_dir`) with a development override POD_CALIBRATION_DIR (bench under a private prefix).

Default unchanged; the override is honoured by every consumer (podtrackd, calibration.load, the supervisor's podlinkd `--calibration-dir`) in a
development tree; a release (marker file present) answers the product folder whatever the environment says; the test session can never use the
product folder (podlog_guard)."""
import json
import os
from types import SimpleNamespace

import pytest

from openpilot.starpilot.sidepod import calibration as calibration_module
from openpilot.starpilot.sidepod import preferences, release, supervisor
from openpilot.starpilot.sidepod.tests import podlog_guard as G


def test_the_default_is_the_product_folder_and_unchanged(monkeypatch):
  monkeypatch.delenv("POD_CALIBRATION_DIR", raising=False)
  assert preferences.CALIBRATION_DIR == "/data/sidepod/calibration"
  assert preferences.calibration_dir() == "/data/sidepod/calibration"
  monkeypatch.setenv("POD_CALIBRATION_DIR", "")
  assert preferences.calibration_dir() == "/data/sidepod/calibration"       # empty = not set


def test_the_override_is_honoured_by_every_consumer_in_a_development_tree(monkeypatch, tmp_path):
  monkeypatch.setenv("POD_CALIBRATION_DIR", str(tmp_path))
  assert preferences.calibration_dir() == str(tmp_path)
  from openpilot.starpilot.sidepod.podtrackd import PodTrackDaemon
  assert PodTrackDaemon().directory == str(tmp_path)
  assert PodTrackDaemon(directory="/explicit").directory == "/explicit"       # an explicit argument still wins (tests, tools)
  # calibration.load with no directory reads the override
  (tmp_path / "x.json").write_text(json.dumps({}))
  monkeypatch.setattr(calibration_module, "parse", lambda doc: SimpleNamespace(serial="s", provenance="factory"))
  assert calibration_module.load("x.json", "s") is not None
  assert calibration_module.load("missing.json", "s") is None
  # the supervisor hands podlinkd the same folder
  cmd = {p.name: p for p in supervisor.table()}["podlinkd"].cmdline
  assert cmd[cmd.index("--calibration-dir") + 1] == str(tmp_path)


def test_the_supervisor_names_the_product_folder_without_an_override(monkeypatch):
  monkeypatch.delenv("POD_CALIBRATION_DIR", raising=False)
  cmd = {p.name: p for p in supervisor.table()}["podlinkd"].cmdline
  assert cmd[cmd.index("--calibration-dir") + 1] == "/data/sidepod/calibration"


def test_a_release_build_ignores_the_override(monkeypatch, tmp_path):
  (tmp_path / release.RELEASE_FILE).write_text("{}")                  # presence is what dev_env asks (valid or not)
  monkeypatch.setattr(release, "DEFAULT_ROOT", tmp_path)
  monkeypatch.setenv("POD_CALIBRATION_DIR", "/elsewhere")
  assert preferences.calibration_dir() == "/data/sidepod/calibration"
  cmd = {p.name: p for p in supervisor.table()}["podlinkd"].cmdline
  assert cmd[cmd.index("--calibration-dir") + 1] == "/data/sidepod/calibration"


def test_the_session_runs_with_a_private_calibration_folder():
  d = os.environ.get("POD_CALIBRATION_DIR")
  assert d, "the session start did not set POD_CALIBRATION_DIR"
  assert not any(G._inside(d, p) for p in G.product_calibration_dirs())


def test_the_guard_refuses_the_product_calibration_folder(monkeypatch):
  for p in sorted(G.product_calibration_dirs()):
    for d in (p, os.path.join(p, "sub")):
      monkeypatch.setenv("POD_CALIBRATION_DIR", d)
      with pytest.raises(G.GuardError):
        G.check()


def test_ensure_makes_a_private_calibration_folder_when_none_is_set(monkeypatch):
  monkeypatch.delenv("POD_CALIBRATION_DIR", raising=False)
  session_made = list(G.CAL_MADE)
  G.CAL_MADE[:] = []
  try:
    G.ensure()
    d = os.environ["POD_CALIBRATION_DIR"]
    assert os.path.isdir(d) and G.CAL_MADE == [d] and not any(G._inside(d, p) for p in G.product_calibration_dirs())
  finally:
    G.release_calibration()                      # removes only the folder made here
    G.CAL_MADE[:] = session_made
  assert "POD_CALIBRATION_DIR" not in os.environ
