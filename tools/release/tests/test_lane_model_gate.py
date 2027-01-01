"""The release gate and the pod's lane model: a model without a mounting-range row must not ship.  Made-up fingerprints."""
import importlib.util
import json
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]


def load(name):
  spec = importlib.util.spec_from_file_location(name, ROOT / "tools/release" / f"{name}.py")
  m = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(m)
  return m


gate = load("sidepod_gate")
builder = load("build_sidepod_release")
POLICY = gate.load_policy()
SLOT = f"{POLICY['firmware_dir']}/pod_versions.json"


def test_the_staged_lane_model_has_a_row():
  """the slot of this tree; without a firmware folder, what the release builder writes into it"""
  f = ROOT / SLOT
  pv = json.loads(f.read_text()) if f.is_file() else builder.placeholder_versions()
  if not gate.slot_filled(ROOT, POLICY, pv) and (pv.get("lane_model") or {}).get("sha256") is None:
    pytest.skip(f"{SLOT} is a placeholder: there is no staged lane model to check")
  assert gate.lane_model_problems(ROOT, POLICY, pv) == []


def test_the_product_model_passes():
  assert gate.lane_model_problems(ROOT, POLICY, {"lane_model": {"sha256": "43963046" + "0" * 56}}) == []


def test_a_model_without_a_row_is_refused():
  problems = gate.lane_model_problems(ROOT, POLICY, {"lane_model": {"sha256": "ab" * 32}})
  assert len(problems) == 1 and problems[0].startswith("REL:lane model abababab")


@pytest.mark.parametrize("sha", ["", "43963046", "g" * 64, 5])
def test_a_fingerprint_that_is_none_is_refused(sha):
  assert gate.lane_model_problems(ROOT, POLICY, {"lane_model": {"sha256": sha}}) == ["REL:pod_versions.json lane_model.sha256 is not a sha256"]


@pytest.mark.parametrize("pv", [{}, {"lane_model": None}, {"lane_model": {"sha256": None}}, builder.placeholder_versions()])
def test_the_placeholder_has_nothing_to_check(pv):
  assert gate.lane_model_problems(ROOT, POLICY, pv) == []


FILLED = {"pod_os": "1", "pod_app": {"version": "1", "build": "b", "sha256": "cd" * 32, "size": 3, "needs_os": "1"}}
NO_FINGERPRINT = ("REL:pod_versions.json of a filled slot has no lane_model.sha256: the pod build must write it there (the sha256 of the lane model "
                  "file in the bundle)")


@pytest.mark.parametrize("extra", [{}, {"lane_model": None}, {"lane_model": {}}, {"lane_model": {"sha256": None}},
                                   {"lane_model": {"sha265": "43963046" + "0" * 56}}, {"lanemodel": {"sha256": "43963046" + "0" * 56}}],
                         ids=["no key", "null", "empty", "null sha", "misspelt sha256", "misspelt lane_model"])
def test_a_filled_slot_without_the_fingerprint_is_refused(extra):
  assert gate.lane_model_problems(ROOT, POLICY, dict(FILLED, **extra)) == [NO_FINGERPRINT]


def test_a_bundle_file_makes_the_slot_filled(tmp_path):
  pv = builder.placeholder_versions()
  assert gate.lane_model_problems(tmp_path, POLICY, pv) == []
  bundle = tmp_path / POLICY["firmware_dir"] / "podapp.pab"
  bundle.parent.mkdir(parents=True)
  bundle.write_bytes(b"x")
  assert gate.lane_model_problems(tmp_path, POLICY, pv) == [NO_FINGERPRINT]


def test_a_tree_without_the_table_is_refused_not_crashed(tmp_path):
  problems = gate.lane_model_problems(tmp_path, POLICY, {"lane_model": {"sha256": "43963046" + "0" * 56}})
  assert len(problems) == 1 and "lane_range.py missing" in problems[0]


def test_the_gate_of_a_release_tree_asks(tmp_path):
  """through `release_problems`, with the tree's own table"""
  for rel in ("release.py", "podcal/lane_range.py"):
    f = tmp_path / POLICY["scan_root"] / rel
    f.parent.mkdir(parents=True, exist_ok=True)
    f.write_text((ROOT / POLICY["scan_root"] / rel).read_text())
  (tmp_path / "sidepod_release.json").write_text(json.dumps({"files": {SLOT: "0" * 64}}))       # the gate reads the bundle only of a recorded slot
  (tmp_path / SLOT).parent.mkdir(parents=True, exist_ok=True)
  pv = builder.placeholder_versions()
  for sha, refused in (("ab" * 32, True), ("43963046" + "0" * 56, False)):
    (tmp_path / SLOT).write_text(json.dumps(dict(pv, lane_model={"sha256": sha})))
    got = gate.release_problems(tmp_path, POLICY, False, False)
    assert any("mounting-range row" in p for p in got) == refused, got
