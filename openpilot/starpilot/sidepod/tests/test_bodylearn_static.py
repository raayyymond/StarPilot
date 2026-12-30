"""Nothing imports the outline learner, it loads nothing of the product's daemons, and no car's outline is in the repository."""
import ast
import json
import os
from pathlib import Path
import subprocess
import sys

from openpilot.common.basedir import BASEDIR
from openpilot.starpilot.sidepod import ownmask
from openpilot.starpilot.sidepod.bodylearn import record

ROOT = Path(BASEDIR)
POD = ROOT / "openpilot" / "starpilot" / "sidepod"
PACKAGE = POD / "bodylearn"
PREFIX = "openpilot.starpilot.sidepod"
EXAMPLE = "openpilot/starpilot/sidepod/examples/body_outlines_synthetic.json"


def files(*paths):
  """committed and not yet committed files, not ignored ones."""
  out = subprocess.run(["git", "ls-files", "-co", "--exclude-standard", "-z", "--", *paths], cwd=ROOT, capture_output=True, check=True).stdout
  return [p for p in out.decode().split("\0") if p and (ROOT / p).is_file()]


def imported(path):
  names = []
  for node in ast.walk(ast.parse(path.read_text())):
    if isinstance(node, ast.Import):
      names += [a.name for a in node.names]
    elif isinstance(node, ast.ImportFrom):
      assert node.level == 0, f"relative import in {path}"
      names += [f"{node.module}.{a.name}" for a in node.names]
  return names


def test_35_no_product_module_imports_the_learner():
  users = []
  for p in files("*.py", "*.cc", "*.h", "*.cpp", "*.pyx", "*.sh", "SConstruct", "*SConscript"):
    if p.startswith("openpilot/starpilot/sidepod/bodylearn/") or "/tests/" in p:
      continue
    if "bodylearn" in (ROOT / p).read_text(errors="replace"):
      users.append(p)
  assert users == []


def test_36_the_package_imports_only_the_allowed():
  allowed = (f"{PREFIX}.ownmask", f"{PREFIX}.calibration", f"{PREFIX}.podcal.lens", f"{PREFIX}.bodylearn")
  for path in PACKAGE.glob("*.py"):
    for name in imported(path):
      top = name.split(".")[0]
      assert top == "numpy" or top in sys.stdlib_module_names or any(name == a or name.startswith(a + ".") for a in allowed), (path.name, name)


def test_36b_a_fresh_process_loads_no_daemon_module():
  code = ("import sys\n"
          f"import {PREFIX}.bodylearn.cut, {PREFIX}.bodylearn.learner, {PREFIX}.bodylearn.record, {PREFIX}.bodylearn.params\n"
          "print('\\n'.join(sorted(sys.modules)))")
  env = {**os.environ, "PYTHONPATH": str(ROOT)}
  out = subprocess.run([sys.executable, "-c", code], cwd=ROOT, env=env, capture_output=True, text=True, check=True).stdout.split()
  ours = sorted(m for m in out if m.startswith("openpilot.") and m != "openpilot")
  allowed = {"openpilot.starpilot", PREFIX, f"{PREFIX}.ownmask", f"{PREFIX}.podcal", f"{PREFIX}.podcal.lens"}
  assert [m for m in ours if m not in allowed and not m.startswith(f"{PREFIX}.bodylearn")] == []
  assert not [m for m in out if m.split(".")[0] in ("cereal", "msgq", "capnp", "zmq", "setproctitle", "sentry_sdk")]


def longest_number_literal(tree):
  def numbers(node):
    if isinstance(node, ast.Constant):
      return int(type(node.value) in (int, float))
    return sum(numbers(c) for c in ast.iter_child_nodes(node))
  return max((numbers(n) for n in ast.walk(tree) if isinstance(n, (ast.List, ast.Tuple, ast.Set, ast.Dict))), default=0)


def test_37_no_data_files_and_no_long_number_lists():
  assert not [p for p in PACKAGE.rglob("*") if p.is_file() and p.suffix not in (".py", ".pyc")]
  mine = [*PACKAGE.glob("*.py"), *(POD / "tests").glob("*bodylearn*.py")]
  assert len(mine) >= 11
  for path in mine:
    assert longest_number_literal(ast.parse(path.read_text())) <= 64, path.name
    for node in ast.walk(ast.parse(path.read_text())):          # nor a list hidden in a string
      if isinstance(node, ast.Constant) and isinstance(node.value, str):
        assert sum(w.strip("[](),").replace(".", "", 1).isdigit() for w in node.value.replace(",", " ").split()) <= 64, path.name


def is_outline(raw):
  if record.loads(raw.strip())[1] == "":
    return True
  try:
    doc = json.loads(raw)
    return isinstance(doc, dict) and bool(ownmask.parse_outlines(doc))
  except (ValueError, TypeError, KeyError, RecursionError):
    return False


def test_38_no_outline_file_is_committed():
  found = []
  for p in files("openpilot/starpilot/sidepod"):
    if (ROOT / p).stat().st_size <= 4 * ownmask.MAX_OUTLINE_BYTES and is_outline((ROOT / p).read_bytes()):
      found.append(p)
  assert found == [EXAMPLE]
