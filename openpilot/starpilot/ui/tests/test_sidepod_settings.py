"""The read-only "Side pods" rows of the 3X System page: every sim scene, off means no rows, nothing is writable."""
import json

import pytest

from openpilot.starpilot.sidepod import calibration_display as D
from openpilot.starpilot.ui import sidepod_owner as owner
from openpilot.starpilot.ui.feature_settings_state import is_heading
from openpilot.tools.simhil import pods

SCENES = sorted(pods.SCENES)


def doc_of(name, t=3.0):
  scene = pods.SCENES[name](t)
  messages = pods.messages_at(name, t)
  stamp = max((m.logMonoTime for m in messages.values()), default=1)
  observed = {k: D.Observed(getattr(m, k), m.logMonoTime) for k, m in messages.items()}
  return D.document(scene.enabled, observed.get("podLinkState"), observed.get("podCalibration"), observed.get("podTracks"), stamp)


@pytest.mark.parametrize("name", SCENES)
def test_every_scene_builds_rows_that_are_status_only(name):
  rows = owner.rows_from_document(doc_of(name))
  if not doc_of(name)["enabled"]:
    assert rows == ()
    return
  assert is_heading(rows[0].key) and rows[0].reason == owner.HEADING_NOTE
  for row in rows:
    assert row.status and not row.available and not row.actions and not row.choices and row.source is None


def test_off_means_no_rows_at_all():
  assert owner.rows_from_document({"enabled": False, "live": False, "pods": []}) == ()


def test_enabled_without_a_pod_says_so():
  rows = owner.rows_from_document(doc_of("gray"))
  assert [r.label for r in rows[1:]] == [owner.NO_POD] or any("not" in r.value.lower() for r in rows[1:])


def test_calibrating_shows_the_percentage_and_the_requirements():
  rows = owner.rows_from_document(doc_of("one_calibrating", 6.0))
  pod_rows = [r for r in rows if r.key.startswith("sidepod:") and not r.key.startswith("sidepod:range")]
  assert any(r.value.endswith("%") or "%" in r.value for r in pod_rows)
  assert any(r.reason for r in pod_rows)


def test_calibrated_shows_the_range_in_the_detail_not_as_more_rows():
  rows = owner.rows_from_document(doc_of("working", 3.0))
  assert [r.label for r in rows[1:]] == ["Left pod", "Right pod"]
  assert all(r.reason.startswith("Range ") and " m" in r.reason for r in rows[1:])
  assert all(r.reason.endswith("Refining 40 %") for r in rows[1:])


def test_moved_uses_the_moved_sentence_and_reduced_range_its_hint():
  moved = owner.rows_from_document(doc_of("moved", 8.0))
  assert any(D.REASON_TEXTS["mountChanged"] in r.reason for r in moved)
  reduced = owner.rows_from_document(doc_of("degraded", 3.0))
  assert any("range reduced" in r.reason.lower() for r in reduced)


def test_both_pods_are_shown_independently():
  rows = owner.rows_from_document(doc_of("mixed", 6.0))
  labels = [r.label for r in rows if r.key.startswith("sidepod:") and not r.key.startswith("sidepod:range")]
  assert "Left pod" in labels and "Right pod" in labels
  values = {r.label: r.value for r in rows if r.label in ("Left pod", "Right pod")}
  assert values["Left pod"] != values["Right pod"]


def test_no_live_messages_falls_back_to_the_saved_pods_and_says_saved():
  doc = {"enabled": True, "live": False, "pods": []}
  rows = owner.rows_from_document(doc, (("SN1", "left"), ("SN2", "")))
  assert [r.label for r in rows[1:]] == ["Left pod", owner.UNKNOWN_SIDE]
  assert all("saved" in r.value.lower() for r in rows[1:])


def test_saved_pods_reads_serials_from_the_stored_document():
  from openpilot.starpilot.sidepod.podcal import store

  class P:
    def __init__(self, raw):
      self.raw = raw

    def get(self, key):
      assert key == "SidePodCalibration"
      return self.raw

  assert owner.saved_pods(P(None)) == ()
  assert owner.saved_pods(P(b"not json")) == ()
  body = {"version": store.VERSION, "car": "X", "pods": []}
  import zlib
  raw = json.dumps({**body, "crc": zlib.crc32(store._canon(body).encode())}).encode()
  assert owner.saved_pods(P(raw)) == ()


def test_the_owner_writes_nothing():
  import inspect
  source = inspect.getsource(owner)
  assert ".put(" not in source and "put_bool" not in source and "remove(" not in source


def test_the_session_hook_is_empty_without_a_device_and_while_off():
  from types import SimpleNamespace
  from openpilot.starpilot.ui.runtime_app import StarShellSession
  assert StarShellSession.sidepod_rows(SimpleNamespace()) == ()
  bare = SimpleNamespace(adapter=SimpleNamespace(ui_state=SimpleNamespace(params=None, sm=None)))
  assert StarShellSession.sidepod_rows(bare) == ()
