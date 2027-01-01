"""W-DIFF, the lane-change scene (design 8.3; review 2 item 5f). The owner HAS ruled (2026-12-13): "Its about not adding more uploaded data.
Changed paths and other similar changed data is expected." Stock message VALUES that change because the pod changed the car's behaviour
(lane-change state, desire, path, controls, alerts) are allowed and are not leaks. What must NOT happen is ADDED data: a new message type or a new
field. This test MEASURES and PINS the hook: the values that differ are listed, and the SET of fields and message types must be the stock fork's:

  * stock fork (package absent), package present with the preference OFF (whatever the pod reports), preference on with a free zone (with its current
    verdict time and `sight` alive) or a side with no pod (`disconnected`, not calibrated): every stock output of the scene is content-identical to the stock fork's;
  * preference ON with an occupied, measured zone, with a pod there whose calibration is not measured, or with nothing but stale messages since the
    start (NO_VIEW: nothing is known free, no automatic lane change):
    exactly the fields in ON_DIFFERS differ. A later change of that list fails here and must be written into podlog/UPLOADS.md in the same commit.

What the scene covers: the stock outputs that modeld writes from the DesireHelper decision. Not replayed (needs the driving model and the
controls): the downstream consequences of `desire`, an input of the model: modelV2 path / action, controlsState / carControl, and the alert text
selfdrived draws from the lane-change phase. They differ too, through `desire` and `laneChangeState`, and are not measurable without the model.
"""
import json
import os
import subprocess
import sys
from pathlib import Path

import pytest

from openpilot.common.basedir import BASEDIR

HELPER = Path(__file__).parent / "helpers" / "lane_scene.py"
ON_DIFFERS = {"modelV2.meta.laneChangeState", "laneChangeAssistWire", "desire (driving model input)", "modelV2.meta.laneChangeDirection"}


def scene(tmp_path, mode):
  from openpilot.common.prefix import OpenpilotPrefix
  out = tmp_path / f"{mode}.json"
  with OpenpilotPrefix():
    env = {**os.environ, "PARAMS_ROOT": str(tmp_path / f"params_{mode}")}
    env.pop("SIDEPOD_PROC", None)
    r = subprocess.run([sys.executable, str(HELPER), mode, str(out)], cwd=BASEDIR, env=env, capture_output=True, text=True, timeout=120)
  assert r.returncode == 0, r.stderr[-1500:]
  return json.loads(out.read_text())


def differing_fields(a, b):
  return {k for fa, fb in zip(a, b) for k in fa if fa[k] != fb[k]}


@pytest.mark.parametrize("mode", ["off", "off_unmeasured", "on_occupied", "on_free", "on_unmeasured", "on_no_pod", "on_stale"])
def test_no_pod_state_adds_a_field_or_a_frame_to_the_stock_outputs(scenes, mode):
  """Value changes are allowed (owner, 2026-12-13); a new field or a missing / extra frame is added data and fails."""
  assert len(scenes[mode]) == len(scenes["stock"])
  assert all(set(a) == set(b) for a, b in zip(scenes[mode], scenes["stock"])), "a stock output gained or lost a field"


@pytest.fixture(scope="module")
def scenes(tmp_path_factory):
  tmp = tmp_path_factory.mktemp("lane")
  return {m: scene(tmp, m) for m in ("stock", "off", "off_unmeasured", "on_occupied", "on_free", "on_unmeasured", "on_no_pod", "on_stale")}


def test_the_scene_really_makes_a_lane_change_in_the_stock_fork(scenes):
  states = {f["modelV2.meta.laneChangeState"] for f in scenes["stock"]}
  assert len(states) >= 3, f"the scripted scene should pass off -> preLaneChange -> laneChangeStarting...: {states}"
  assert any(f["desire (driving model input)"] != 0 for f in scenes["stock"])


@pytest.mark.parametrize("mode", ["off", "off_unmeasured", "on_free", "on_no_pod"])
def test_without_a_pod_block_every_stock_output_is_content_identical_to_the_stock_fork(scenes, mode):
  assert scenes[mode] == scenes["stock"], differing_fields(scenes[mode], scenes["stock"])


def test_with_the_preference_on_and_a_measured_occupied_zone_exactly_the_pinned_fields_differ(scenes):
  diff = differing_fields(scenes["on_occupied"], scenes["stock"])
  assert diff == ON_DIFFERS, f"measured: {sorted(diff)}"
  counts = {k: sum(1 for a, b in zip(scenes["on_occupied"], scenes["stock"]) if a[k] != b[k]) for k in ON_DIFFERS}
  print("frames (of 160) in which each stock output differs:", counts)     # recorded in podlog/UPLOADS.md
  assert all(counts.values())


def test_with_the_preference_on_and_only_stale_messages_exactly_the_pinned_fields_differ(scenes):
  diff = differing_fields(scenes["on_stale"], scenes["stock"])
  assert diff == ON_DIFFERS, f"measured: {sorted(diff)}"


def test_with_the_preference_on_and_a_pod_that_is_not_calibrated_exactly_the_pinned_fields_differ(scenes):
  diff = differing_fields(scenes["on_unmeasured"], scenes["stock"])
  assert diff == ON_DIFFERS, f"measured: {sorted(diff)}"
  counts = {k: sum(1 for a, b in zip(scenes["on_unmeasured"], scenes["stock"]) if a[k] != b[k]) for k in ON_DIFFERS}
  print("frames (of 160) in which each stock output differs, pod not calibrated:", counts)     # recorded in podlog/UPLOADS.md
  assert all(counts.values())
