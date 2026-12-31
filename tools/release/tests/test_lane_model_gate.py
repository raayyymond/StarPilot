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
  if (pv.get("lane_model") or {}).get("sha256") is None:
    pytest.skip(f"{SLOT} is a placeholder without lane_model.sha256: the staged lane model cannot be checked")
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
def test_nothing_is_checked_while_the_file_does_not_carry_the_fingerprint(pv):
  assert gate.lane_model_problems(ROOT, POLICY, pv) == []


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
