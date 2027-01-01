"""Nothing imports the outline learner, it loads nothing of the product's daemons, and no car's outline is in the repository."""
import ast
import json
import os
from pathlib import Path
import re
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


# the only product files that may name the learner package, and the only modules of it they may use.  A new user is a new line here
MAY_USE = {"openpilot/starpilot/sidepod/podcalibd.py": ("record",),
           "openpilot/starpilot/sidepod/outline_publish.py": ("record",),            # podcalibd's seam: validate and read, nothing else
           "openpilot/starpilot/sidepod/podoutlined.py": ("learner", "params", "record")}      # the learner process


def beyond(text, modules):
  """the places where `text` names the package other than as `bodylearn.<allowed module>` or `bodylearn import <allowed module>`."""
  ok = "|".join(modules) or "(?!)"
  names = "|".join(sorted({n for m in modules for n in public_names(m)})) or "(?!)"
  one = rf"(?:{names})\b(?:[ \t]+as[ \t]+\w+)?"
  end = r"[ \t]*(?=$|#|;)"
  allowed = "|".join((rf"\.(?:{ok})\b(?![ \t]+import\b)",                                          # the module named
                      rf"\.(?:{ok})[ \t]+import[ \t]+{one}(?:[ \t]*,[ \t]*{one})*{end}",             # its own names, taken from it
                      rf"[ \t]+import[ \t]+(?:{ok})\b(?:[ \t]+as[ \t]+\w+)?{end}"))                # the module alone, nothing after it
  return [m.start() for m in re.finditer(rf"bodylearn(?!{allowed})", text, re.M)]


def public_names(module):
  """what a module of the package defines itself: not what it imports."""
  out = []
  for node in ast.parse((PACKAGE / f"{module}.py").read_text()).body:
    if isinstance(node, (ast.FunctionDef, ast.ClassDef)):
      out.append(node.name)
    elif isinstance(node, ast.Assign):
      out += [t.id for t in node.targets if isinstance(t, ast.Name)]
  return [n for n in out if not n.startswith("_")]


def test_35_no_product_module_imports_the_learner():
  users = []
  for p in files("*.py", "*.cc", "*.h", "*.cpp", "*.pyx", "*.sh", "SConstruct", "*SConscript"):
    if p.startswith("openpilot/starpilot/sidepod/bodylearn/") or "/tests/" in p:
      continue
    text = (ROOT / p).read_text(errors="replace")
    if "bodylearn" in text and (p not in MAY_USE or beyond(text, MAY_USE[p])):
      users.append(p)
  assert users == []


def test_35b_what_the_exception_lets_through():
  pkg = f"{PREFIX}.bodylearn"
  for text in (f"from {pkg} import record\n", f"  from {pkg} import record  # noqa\n", f"import {pkg}.record\n",
               f"from {pkg}.record import validate\n", f"from {pkg}.record import validate, Context as C  # noqa\n",
               f"from {pkg} import record as r\n", f"m = importlib.import_module('{pkg}.record')\n"):
    assert beyond(text, ("record",)) == [], text
  for text in (f"from {pkg} import cut\n", f"from {pkg} import record, learner\n", f"from {pkg} import (record, cut)\n", f"import {pkg}\n",
               f"from {pkg}.cut import LineCut\n", f"from {pkg} import records\n", "# bodylearn\n",
               f"from {pkg} import record as r, learner\n", f"  from {pkg} import record as r , learner\n",
               f"from {pkg}.record import Prior\n", f"from {pkg}.record import validate, Prior\n", f"from {pkg}.record import PARAMS\n",
               f"from {pkg}.record import (validate)\n", f"from {pkg}.record import *\n", f"from {pkg}.record import validate, \\\n  Prior\n",
               f"from {pkg} import record \\\n  , learner\n", "x = 'bodylearn.learner'\n",
               f"from {pkg} import record\nfrom {pkg} import learner\n"):
    assert beyond(text, ("record",)), text
  assert beyond(f"from {pkg} import record\n", ())
  assert all(p.startswith("openpilot/starpilot/sidepod/") and (m == ("record",) or p.endswith("/podoutlined.py")) for p, m in MAY_USE.items())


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
