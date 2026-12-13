"""W-DIFF, the lane-change scene (design 8.3; review 2 item 5f). The owner has NOT ruled on whether the pod's lane-change block may be visible in
stock messages (design Q3); this test does not change the hook, it MEASURES and PINS it:

  * stock fork (package absent), package present with the preference OFF (whatever the pod reports), preference on with a free zone, an
    unmeasured calibration or a stale message: every stock output of the scene is content-identical to the stock fork's;
  * preference ON with an occupied, measured zone: exactly the fields in ON_DIFFERS differ. A later change of that list fails here and must be
    written into podlog/UPLOADS.md in the same commit.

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


@pytest.fixture(scope="module")
def scenes(tmp_path_factory):
  tmp = tmp_path_factory.mktemp("lane")
  return {m: scene(tmp, m) for m in ("stock", "off", "on_occupied", "on_free", "on_unmeasured", "on_stale")}


def test_the_scene_really_makes_a_lane_change_in_the_stock_fork(scenes):
  states = {f["modelV2.meta.laneChangeState"] for f in scenes["stock"]}
  assert len(states) >= 3, f"the scripted scene should pass off -> preLaneChange -> laneChangeStarting...: {states}"
  assert any(f["desire (driving model input)"] != 0 for f in scenes["stock"])


@pytest.mark.parametrize("mode", ["off", "on_free", "on_unmeasured", "on_stale"])
def test_without_a_pod_block_every_stock_output_is_content_identical_to_the_stock_fork(scenes, mode):
  assert scenes[mode] == scenes["stock"], differing_fields(scenes[mode], scenes["stock"])


def test_with_the_preference_on_and_a_measured_occupied_zone_exactly_the_pinned_fields_differ(scenes):
  diff = differing_fields(scenes["on_occupied"], scenes["stock"])
  assert diff == ON_DIFFERS, f"measured: {sorted(diff)}"
  counts = {k: sum(1 for a, b in zip(scenes["on_occupied"], scenes["stock"]) if a[k] != b[k]) for k in ON_DIFFERS}
  print("frames (of 160) in which each stock output differs:", counts)     # recorded in podlog/UPLOADS.md
  assert all(counts.values())
