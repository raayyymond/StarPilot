"""The lane-change hook costs modeld nothing per frame when it is off (review 2, stock harm): the pod package is looked up and imported once, at
modeld's initialisation, and an absent package is cached as absent. Before: the first `call("blindspot_sample")` imported the package inside the
frame loop (one 236 ms stall; about 104 us per frame when the package was missing)."""
import ast
import subprocess
import sys
from pathlib import Path

from openpilot.common.basedir import BASEDIR

MODELD = Path(BASEDIR) / "openpilot/selfdrive/modeld/modeld.py"


def _is_pod_call(node, attr):
  return (isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute) and node.func.attr == attr and isinstance(node.func.value, ast.Name)
          and node.func.value.id == "pod_isolation" and node.args and isinstance(node.args[0], ast.Constant) and node.args[0].value == "blindspot_sample")


def test_modeld_looks_the_hook_up_at_init_and_not_in_its_frame_loop():
  tree = ast.parse(MODELD.read_text())
  main = next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == "main")
  in_loop, outside = [], []

  def visit(node, depth):
    for child in ast.iter_child_nodes(node):
      d = depth + (1 if isinstance(child, ast.While) else 0)
      for hit_attr, bucket in (("call", in_loop), ("resolve", outside)):
        if _is_pod_call(child, hit_attr) and (hit_attr == "call" or d == 0):
          bucket.append(child.lineno)
      visit(child, d)

  visit(main, 0)
  assert not in_loop, f"pod_isolation.call('blindspot_sample') inside a loop of main (line {in_loop}): the first frame would import the pod package"
  assert outside, "modeld must resolve the hook once, before its loop: pod_isolation.resolve('blindspot_sample', ...)"


def run_probe(code: str, block_package: bool) -> str:
  pre = "from openpilot.starpilot.sidepod.tests.isolation.helpers import block_import\n" if block_package else ""
  r = subprocess.run([sys.executable, "-c", pre + code], cwd=BASEDIR, capture_output=True, text=True, timeout=120)
  assert r.returncode == 0, r.stderr[-800:]
  return r.stdout


PROBE = """
import importlib, sys
from openpilot.common import pod_isolation as pi
hook = pi.resolve("blindspot_sample", None, warm="blindspot_init")
loaded_at_init = "openpilot.starpilot.sidepod.stock_api" in sys.modules
calls = []
real = importlib.import_module
importlib.import_module = lambda *a, **k: (calls.append(a), real(*a, **k))[1]
class SM(dict):
  logMonoTime = {}
out = [hook(SM(), i) for i in range(50)]
print(loaded_at_init, len(calls), set(map(repr, out)))
"""


def test_resolve_imports_once_at_init_and_the_frames_do_no_lookup_when_the_package_is_present():
  assert run_probe(PROBE, False).split() == ["True", "0", "{'None'}"]


def test_resolve_caches_an_absent_package_and_the_frames_do_no_lookup():
  assert run_probe(PROBE, True).split() == ["False", "0", "{'None'}"]
