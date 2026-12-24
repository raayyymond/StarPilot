"""Strict saved side-pod owner; malformed bytes never activate and are never rewritten."""

import json
from pathlib import Path

import pytest

from openpilot.common import pod_isolation
from openpilot.starpilot.sidepod import preferences as P
from openpilot.starpilot.sidepod.preferences import PodEntry, Preferences, block_lane_change, decode, effective, \
  enabled, encode, read_preferences


class FakeParams:
  def __init__(self, path):
    self.path = path

  def get_param_path(self, key):
    assert key == "SidePodPreferences"
    return str(self.path)


def _valid_document():
  return json.loads(encode(Preferences(
    True, "active", "max", "h264", False, True, 80000, True, -40000,
    (("0123abcd", PodEntry("left", "0123abcd.json")), ("9f9f", PodEntry("right"))))))


def test_safe_defaults_are_disabled_and_do_not_block():
  defaults = Preferences()
  assert not defaults.enabled and not defaults.block_lane_change and defaults.pods == ()
  assert defaults.mode == "auto" and defaults.asymmetry_ns == 0
  assert json.loads(encode(defaults)) == {
    "version": 1, "enabled": False, "mode": "auto", "video": "record", "codec": "h265", "ml": True, "imu": True,
    "linkBudgetKbps": 164000, "blockLaneChange": False, "asymmetryNs": 0, "asymmetryCalibrated": False, "pods": {}}
  assert decode(encode(defaults)) == defaults


def test_the_old_default_link_budget_is_read_as_the_new_one():
  # saved documents are whole, so they carry the old default 120000; any other stored value is the user's and stays
  for stored, read in ((120000, 164000), (164000, 164000), (119999, 119999), (120001, 120001), (80000, 80000)):
    document = _valid_document() | {"linkBudgetKbps": stored}
    assert decode(json.dumps(document).encode()).link_budget_kbps == read, stored


def test_absent_document_is_valid_and_disabled(tmp_path):
  params = FakeParams(tmp_path / "SidePodPreferences")
  saved = read_preferences(params)
  assert saved.readable and saved.valid and saved.raw is None and saved.fingerprint != ""
  assert not enabled(params) and not block_lane_change(params)


def test_roundtrip_through_file_and_pod_lookup(tmp_path):
  path = tmp_path / "SidePodPreferences"
  preferences = decode(json.dumps(_valid_document()).encode())
  assert preferences is not None
  assert preferences.pod("0123abcd") == PodEntry("left", "0123abcd.json")
  assert preferences.pod("9f9f") == PodEntry("right", None)
  assert preferences.pod("unknown-serial") is None
  path.write_bytes(encode(preferences))
  params = FakeParams(path)
  saved = read_preferences(params)
  assert saved.valid and saved.preferences == preferences and len(saved.fingerprint) == 64
  assert enabled(params) and block_lane_change(params)


def test_block_lane_change_needs_enabled(tmp_path):
  path = tmp_path / "SidePodPreferences"
  path.write_bytes(encode(Preferences(enabled=False, block_lane_change=True)))
  assert not block_lane_change(FakeParams(path))


@pytest.mark.parametrize("change", [
  {"version": 2}, {"version": True}, {"version": 1.0}, {"enabled": 1}, {"enabled": "true"}, {"mode": "AUTO"},
  {"mode": None}, {"video": "ultra"}, {"codec": "av1"}, {"ml": 0}, {"imu": None}, {"linkBudgetKbps": 999},
  {"linkBudgetKbps": 320001}, {"linkBudgetKbps": 1e5}, {"linkBudgetKbps": True}, {"blockLaneChange": "no"},
  {"asymmetryNs": 1_000_001}, {"asymmetryNs": 1.5}, {"asymmetryNs": False}, {"pods": []}, {"pods": None},
  {"pods": {"a": {"side": "left"}}},
  {"pods": {"a": {"side": "centre", "calibration": None}}},
  {"pods": {"a": {"side": "left", "calibration": "../x.json"}}},
  {"pods": {"a": {"side": "left", "calibration": "x.txt"}}},
  {"pods": {"a": {"side": "left", "calibration": 5}}},
  {"pods": {"a": {"side": "left", "calibration": None, "extra": 1}}},
  {"pods": {"bad serial": {"side": "left", "calibration": None}}},
  {"pods": {"": {"side": "left", "calibration": None}}},
  {"pods": {"a": {"side": "left", "calibration": None}, "b": {"side": "left", "calibration": None}}},
  {"pods": {str(i): {"side": "left" if i % 2 else "right", "calibration": None} for i in range(9)}},
  {"unexpected": 1},
])
def test_invalid_documents_rejected(change):
  raw = json.dumps({**_valid_document(), **change}).encode()
  assert decode(raw) is None


def test_missing_key_unknown_nested_key_and_malformed_bytes_rejected(tmp_path):
  document = _valid_document()
  del document["codec"]
  assert decode(json.dumps(document).encode()) is None
  for raw in (b"", b"[]", b"null", b"{", b'{"version":1,"version":1}', b"\xff\xfe",
              json.dumps(_valid_document()).replace("80000", "NaN").encode(),
              json.dumps(_valid_document()).replace("80000", "Infinity").encode(),
              b" " * 9000, "x".encode()):
    assert decode(raw) is None
  duplicate_pod = json.dumps(_valid_document()).replace('"9f9f"', '"0123abcd"').encode()
  assert decode(duplicate_pod) is None
  for value in (None, "text", bytearray(b"{}")):
    assert decode(value) is None


def test_corrupt_file_is_kept_unreadable_or_invalid_and_stays_disabled(tmp_path):
  path = tmp_path / "SidePodPreferences"
  params = FakeParams(path)
  bad = json.dumps({**_valid_document(), "unexpected": 1}).encode()
  path.write_bytes(bad)
  saved = read_preferences(params)
  assert saved.readable and not saved.valid and saved.raw == bad and saved.fingerprint == ""
  assert effective(params) == Preferences()
  assert not enabled(params) and not block_lane_change(params)
  assert path.read_bytes() == bad  # never rewritten
  path.write_bytes(b"x" * 9000)
  saved = read_preferences(params)
  assert not saved.readable and not saved.valid
  assert not enabled(params)


def test_encode_refuses_invalid():
  for bad in (Preferences(mode="x"), Preferences(link_budget_kbps=5), Preferences(asymmetry_ns=2_000_000),
              Preferences(pods=(("a", PodEntry("left")), ("b", PodEntry("left")))),
              Preferences(pods=(("b", PodEntry("left")), ("a", PodEntry("right")))),
              Preferences(pods=(("a", PodEntry("up")),)), Preferences(enabled=1)):
    with pytest.raises(ValueError):
      encode(bad)


def test_asymmetry_calibrated_is_optional_defaults_false_and_roundtrips():
  """A measured asymmetry of exactly 0 is a calibration; podlinkd keys its asymmetryUncalibrated flag on this, not on the value."""
  doc = _valid_document()
  del doc["asymmetryCalibrated"]
  old = decode(json.dumps(doc).encode())  # a document saved before the key existed stays valid
  assert old is not None and old.asymmetry_calibrated is False
  doc["asymmetryCalibrated"] = True
  doc["asymmetryNs"] = 0
  new = decode(json.dumps(doc).encode())
  assert new is not None and new.asymmetry_calibrated is True and new.asymmetry_ns == 0
  assert decode(encode(new)) == new and json.loads(encode(new))["asymmetryCalibrated"] is True
  doc["asymmetryCalibrated"] = 1
  assert decode(json.dumps(doc).encode()) is None
  with pytest.raises(ValueError):
    encode(Preferences(asymmetry_calibrated=1))


_CORPUS = json.loads((Path(__file__).parent / "prefs_corpus.json").read_text())


@pytest.mark.parametrize("case", _CORPUS, ids=[c["name"] for c in _CORPUS])
def test_shared_corpus(case):
  """The same documents are judged by podlinkd's C++ parser in test_podlinkd_review_fixes.py: the two must agree."""
  assert (decode(case["doc"].encode(case.get("encoding", "utf-8"))) is not None) == case["valid"], case["name"]


@pytest.fixture
def last_good(tmp_path, monkeypatch):
  """A private pod root, no memory of earlier documents, and the fault reports."""
  monkeypatch.setenv("POD_LOG_ROOT", str(tmp_path / "podroot"))
  monkeypatch.setattr(P, "_held", {})
  monkeypatch.setattr(P, "_fault", pod_isolation.Throttle(0.0))
  monkeypatch.setattr(P, "_write_fault", pod_isolation.Throttle(0.0), raising=False)
  faults = []
  monkeypatch.setattr(pod_isolation, "report", faults.append)
  return tmp_path / "podroot" / P.LAST_GOOD_NAME, faults


def _break(path, fault):
  if path.is_dir():
    path.rmdir()
  path.unlink(missing_ok=True)
  if fault == "unreadable":
    path.mkdir()
  elif fault != "absent":
    path.write_bytes({"invalid": b'{"version": 1, "enabled": false}', "oversize": b"x" * 9000, "empty": b"", "truncated": b'{"version"'}[fault])


@pytest.mark.parametrize("fault", ["invalid", "oversize", "empty", "truncated", "unreadable"])
def test_a_bad_document_keeps_the_last_good_one_and_reports(tmp_path, last_good, fault):
  _, faults = last_good
  path = tmp_path / "SidePodPreferences"
  params = FakeParams(path)
  good = decode(json.dumps(_valid_document()).encode())
  path.write_bytes(encode(good))
  assert effective(params) == good and not faults
  _break(path, fault)
  assert effective(params) == good and enabled(params) and block_lane_change(params)
  assert faults and ("unreadable" if fault in ("oversize", "unreadable") else "invalid") in faults[-1]


def test_only_a_valid_off_or_no_document_switches_off(tmp_path, last_good):
  path = tmp_path / "SidePodPreferences"
  params = FakeParams(path)
  for off in ("absent", "disabled"):
    path.write_bytes(encode(Preferences(enabled=True)))
    assert enabled(params)
    if off == "absent":
      _break(path, "absent")
    else:
      path.write_bytes(encode(Preferences(enabled=False)))
    assert not enabled(params)
    _break(path, "invalid")
    assert not enabled(params), "the last good one says off"
    path.unlink()


def test_the_managers_copy_serves_a_process_that_starts_with_a_bad_document(tmp_path, last_good):
  copy, _ = last_good
  path = tmp_path / "SidePodPreferences"
  params = FakeParams(path)
  P.remember(Preferences())
  assert not copy.parent.exists(), "nothing is written while the pods were never on"
  good = decode(json.dumps(_valid_document()).encode())
  P.remember(good)
  assert decode(copy.read_bytes()) == good
  _break(path, "invalid")
  assert effective(params) == good                        # nothing in memory: the copy
  P.remember(Preferences(enabled=False))
  assert not copy.exists() and effective(params) == Preferences()
  copy.write_bytes(b"{")
  assert effective(params) == Preferences()               # a bad copy is no copy


def test_a_copy_that_cannot_be_written_does_not_raise(tmp_path, last_good, monkeypatch):
  _, faults = last_good
  (tmp_path / "file").write_bytes(b"")
  monkeypatch.setenv("POD_LOG_ROOT", str(tmp_path / "file" / "podroot"))
  P.remember(Preferences(enabled=True))
  assert faults and "not written" in faults[-1]


def test_the_document_fault_does_not_hide_a_copy_that_cannot_be_written(tmp_path, last_good, monkeypatch):
  _, faults = last_good
  monkeypatch.setattr(P, "_fault", pod_isolation.Throttle(60.0))
  monkeypatch.setattr(P, "_write_fault", pod_isolation.Throttle(60.0), raising=False)
  (tmp_path / "file").write_bytes(b"")
  monkeypatch.setenv("POD_LOG_ROOT", str(tmp_path / "file" / "podroot"))
  path = tmp_path / "SidePodPreferences"
  path.write_bytes(b"{")
  for _ in range(3):                              # as the manager's ticks do
    effective(FakeParams(path))
    P.remember(Preferences(enabled=True))
  assert len(faults) == 2 and "invalid" in faults[0] and "not written" in faults[1], faults
