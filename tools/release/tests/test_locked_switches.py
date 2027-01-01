"""The release gate and the locked switches: a release tree with a switch turned on, or a new True / False constant nobody has listed, must not
pass.  Everything happens in a copy of this tree's own files."""
import copy
import importlib.util
import re
import shutil
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]


def load(name):
  spec = importlib.util.spec_from_file_location(name, ROOT / "tools/release" / f"{name}.py")
  m = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(m)
  return m


gate = load("sidepod_gate")
POLICY = gate.load_policy()
ENTRIES = POLICY["locked_switches"]
CODE = [e for e in ENTRIES if e["file"].endswith(".py")]
PARAMS = [e for e in ENTRIES if e["file"].endswith(".h")]


def name_of(e):
  return e["name"]


@pytest.fixture
def tree(tmp_path):
  """the product code of the sidepod folder and every listed file, copied"""
  rels = {e["file"] for e in ENTRIES} | {r for r in gate.sidepod_files(ROOT, POLICY, include_tests=False) if r.endswith(".py")}
  for rel in rels | {POLICY["scan_root"] + "/release.py"}:
    (tmp_path / rel).parent.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(ROOT / rel, tmp_path / rel)
  return tmp_path


def refused(tree_, policy=POLICY):
  """through the whole gate, as the builder runs it"""
  return [p for p in gate.check_tree(tree_, copy.deepcopy(policy)) if p.startswith("SWITCH:")]


def edit(tree_, e, new):
  """replace the declaration of entry `e`: `new(match)` -> the text in its place"""
  f = tree_ / e["file"]
  pattern = rf'(?m)^{e["name"]}\b.*$' if e["file"].endswith(".py") else rf'(?m)^.*\{{"{e["name"]}",.*$'
  text, n = re.subn(pattern, new, f.read_text())
  assert n == 1, (e["name"], n)
  f.write_text(text)


def test_this_tree_passes(tree):
  assert gate.switch_problems(ROOT, POLICY) == [] and refused(tree) == []
  assert all((ROOT / e["file"]).is_file() for e in ENTRIES)


def test_the_policy_locks_every_switch_off():
  assert {e["name"] for e in CODE} >= {"USE_MEASURED_CAMERA_ANGLES", "LANE_BLOCKS_USE_COMMA", "LANE_CONTRADICTION_INVALIDATES", "PER_FRAME_DEFAULT"}
  assert "SidePodImuOnlyZones" in {e["name"] for e in PARAMS}
  assert all(e["value"] is False for e in CODE) and all(e["value"] == "0" for e in PARAMS) and all(e["why"] for e in ENTRIES)


@pytest.mark.parametrize("e", CODE, ids=name_of)
def test_a_switch_turned_on_is_refused(tree, e):
  edit(tree, e, lambda m: f'{e["name"]} = True')
  assert refused(tree) == [f'SWITCH:{e["name"]} in {e["file"]} is True, required False']


@pytest.mark.parametrize("e", PARAMS, ids=name_of)
def test_a_parameter_default_turned_on_is_refused(tree, e):
  edit(tree, e, lambda m: m.group(0).replace('BOOL, "0"', 'BOOL, "1"'))
  assert refused(tree) == [f'SWITCH:{e["name"]} in {e["file"]} has the default "1", required "0"']


@pytest.mark.parametrize("e", ENTRIES, ids=name_of)
def test_a_switch_that_is_gone_is_refused(tree, e):
  edit(tree, e, lambda m: "")
  got = refused(tree)
  assert len(got) == 1 and got[0].startswith(f'SWITCH:{e["name"]} ') and " 0 times" in got[0], got


@pytest.mark.parametrize("e", ENTRIES, ids=name_of)
def test_a_listed_file_that_is_gone_is_refused(tree, e):
  (tree / e["file"]).unlink()
  assert f'SWITCH:{e["name"]} {e["file"]} is missing' in gate.switch_problems(tree, POLICY)


@pytest.mark.parametrize("e", ENTRIES, ids=name_of)
def test_a_switch_the_policy_names_and_the_tree_lacks_is_refused(tree, e):
  policy = copy.deepcopy(POLICY)
  policy["locked_switches"].append(dict(e, name=e["name"] + "_ELSEWHERE"))
  got = refused(tree, policy)
  assert len(got) == 1 and got[0].startswith(f'SWITCH:{e["name"]}_ELSEWHERE ') and " 0 times" in got[0], got


@pytest.mark.parametrize("line,said", [
  ("{n} = False\n{n} = True", "assigned 2 times"),
  ("{n} = False\nif True:\n  {n} = True", "assigned 2 times"),
  ("def {n}_on():\n  global {n}\n  {n} = True\n{n} = False", "assigned 2 times"),
  ("{n} = bool(0)", "is not a plain literal"),
  ("{n} = not True", "is not a plain literal"),
  ("{n} = 0", "is 0, required False"),
], ids=["twice", "underIf", "global", "computed", "negated", "zero"])
def test_a_switch_that_cannot_be_read_for_certain_is_refused(tree, line, said):
  e = CODE[0]
  edit(tree, e, lambda m: line.format(n=e["name"]))
  got = refused(tree)
  assert len(got) == 1 and got[0].startswith(f'SWITCH:{e["name"]} ') and said in got[0], got


@pytest.mark.parametrize("line", ["record.USE_MEASURED_CAMERA_ANGLES = True", 'setattr(record, "USE_MEASURED_CAMERA_ANGLES", True)'])
def test_another_module_writing_a_switch_is_refused(tree, line):
  (tree / POLICY["scan_root"] / "newthing.py").write_text(f"def on(record):\n  {line}\n")
  assert refused(tree) == [f'SWITCH:USE_MEASURED_CAMERA_ANGLES is also assigned in {POLICY["scan_root"]}/newthing.py:2']


@pytest.mark.parametrize("line", ["NEW_THING = False", "NEW_THING: bool = True", "if 1:\n  NEW_THING = False", "NEW_THING, OTHER = False, 3"])
def test_a_new_true_or_false_constant_that_is_not_listed_is_refused(tree, line):
  (tree / POLICY["scan_root"] / "newthing.py").write_text(line + "\n")
  got = refused(tree)
  assert len(got) == 1 and got[0].startswith("SWITCH:NEW_THING ") and "not in the policy" in got[0], got


def test_a_local_or_a_number_is_no_switch(tree):
  (tree / POLICY["scan_root"] / "newthing.py").write_text("LIMIT = 0\nclass A:\n  ready = False\ndef f():\n  done = True\n  return done\n")
  assert refused(tree) == []


def test_a_tree_without_any_listed_file_has_no_switch(tmp_path):
  assert gate.switch_problems(tmp_path, POLICY) == []
