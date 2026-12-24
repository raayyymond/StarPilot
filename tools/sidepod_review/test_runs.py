"""Tests of runs.py (the run cache) on the synthetic drive of test_replay.py."""
import json
import os
import sys

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import pytest

import replay
import runs
from test_replay import CAL_DOC, ROUTE, SWAPPED, write_drive


@pytest.fixture
def drive(tmp_path, monkeypatch):
  monkeypatch.setenv("SIDEPOD_REVIEW_CACHE", str(tmp_path / "cache"))
  folder = write_drive(tmp_path / "drive", numbers=(0, 1), speed=2.0)
  cache = runs.cache_dir(folder)
  cache.mkdir(parents=True)
  (cache / "profile.json").write_text(json.dumps(dict(SWAPPED, calibration="cal.json")))
  (cache / "cal.json").write_text(json.dumps(CAL_DOC))
  return folder


def test_profile(drive, tmp_path):
  prof = runs.load_profile(drive)
  assert runs.cache_dir(drive) == tmp_path / "cache" / ROUTE
  assert prof["cameras"]["lf"]["looks"] == "rear" and prof["calibration"] == str(runs.cache_dir(drive) / "cal.json")
  os.remove(runs.cache_dir(drive) / "profile.json")
  assert runs.load_profile(drive)["note"] == "front / rear not confirmed"
  assert runs.can_compute(drive, runs.make_settings(drive)) == "no calibration file"


def test_compute_list_load(drive):
  s = runs.make_settings(drive)
  assert runs.can_compute(drive, s) == "" and runs.newest_run(drive, s) is None and runs.list_runs(drive) == []
  key = runs.compute(drive, s)
  steps, stats = runs.load_run(drive, key)
  assert steps and stats["segments"] == [0, 1] and runs.newest_run(drive, s) == key
  text = (runs.cache_dir(drive) / "runs" / key / "stats.json").read_text()
  assert "LSER" not in text and ROUTE not in text                 # no serial, no route name
  assert runs.compute(drive, s, progress=lambda *a: pytest.fail("computed twice")) == key
  other = runs.compute(drive, runs.make_settings(drive, comma_lanes=False))
  listed = runs.list_runs(drive)
  assert [r["key"] for r in listed] == [other, key] and all(r["current"] for r in listed)
  assert listed[1]["label"] == "cal, comma lanes on" and listed[0]["label"] == "cal, comma lanes off"


def test_key_changes(drive):
  s = runs.make_settings(drive)
  key = runs.compute(drive, s)
  doc = dict(CAL_DOC, provenance="measured" if CAL_DOC["provenance"] != "measured" else "example")
  assert runs.run_key(drive, dict(s, calibration=doc)) != key
  assert runs.run_key(drive, dict(s, profile=dict(s["profile"], note="x", comma_x=9.0))) == key     # not tracker inputs
  log = os.path.join(drive, "stock", f"{ROUTE}--1", "rlog.zst")
  os.utime(log, ns=(1, 1))
  assert runs.run_key(drive, s) != key and runs.newest_run(drive, s) is None
  assert [r["current"] for r in runs.list_runs(drive)] == [False]           # the old run stays selectable
  runs.load_run(drive, key)


def test_cancel_and_half_written(drive):
  s = runs.make_settings(drive)
  with pytest.raises(replay.Cancelled):
    runs.compute(drive, s, cancel=lambda: True)
  d = runs.cache_dir(drive) / "runs"
  assert not d.exists() or not list(d.iterdir())
  key = runs.compute(drive, s)
  (d / key / "steps.pkl").write_bytes(b"short")
  assert runs.newest_run(drive, s) is None and runs.list_runs(drive) == []
  with pytest.raises(ValueError):
    runs.load_run(drive, key)
  assert runs.compute(drive, s) == key and runs.load_run(drive, key)[0]
  with pytest.raises(ValueError):
    runs.load_run(drive, "../" + key)


def test_a_run_of_another_setup_is_not_current(drive, monkeypatch):
  s = runs.make_settings(drive)
  key = runs.compute(drive, s)
  path = runs.cache_dir(drive) / "profile.json"
  profile = path.read_text()
  listed = lambda: [(r["key"], r["current"], r["stale"]) for r in runs.list_runs(drive)]
  assert listed() == [(key, True, "")]
  for change in ({"car": {"width": 2.0}}, {"cameras": SWAPPED["cameras"] | {"lf": {"looks": "rear", "cal": 1, "circle": [1, 2, 3]}}}):
    path.write_text(json.dumps(dict(json.loads(profile), **change)))
    assert listed() == [(key, False, "other set-up")], change
  path.write_text(profile)
  cal = runs.cache_dir(drive) / "cal.json"
  doc = json.loads(cal.read_text())
  doc["cameras"][0]["extrinsics"]["position"][1] = 1.2            # the lens moved
  cal.write_text(json.dumps(doc))
  assert listed() == [(key, False, "other set-up")]
  assert runs.stale(drive, runs.load_run(drive, key)[1]) == "other set-up"
  cal.write_text(json.dumps(CAL_DOC))
  monkeypatch.setattr(replay, "source_hash", lambda: "changed")
  assert listed() == [(key, False, "older code")]


def test_the_command_line_opens_the_run_the_page_opens(drive, tmp_path):
  """no run of the usual settings: "auto" is the newest there is, as on the page; a run of the usual settings comes first."""
  import actions
  a = actions.Actions(home=tmp_path / "cache", default_folder=str(drive))
  rid = a.resolve(str(drive))["id"]
  assert a.run_key(rid, "auto") is None
  old = runs.compute(drive, runs.make_settings(drive, comma_lanes=False))
  newer = runs.compute(drive, runs.make_settings(drive, own_car=False))
  assert a.run_key(rid, "auto") == newer != old
  usual = runs.compute(drive, runs.make_settings(drive))
  runs.compute(drive, runs.make_settings(drive, edge_mask=True))          # newer still, but not the usual settings
  assert a.run_key(rid, "auto") == usual and a.run_key(rid, "none") is None
