"""sitecustomize shim for C-MISSING: the pod package is not importable (as if its directory were renamed away). Put the directory of this
file's copy named sitecustomize.py first on PYTHONPATH; every Python child inherits it. No directory of the shared work tree is touched."""
import importlib.abc
import sys

BLOCKED = "openpilot.starpilot.sidepod"


class _Finder(importlib.abc.MetaPathFinder):
  def find_spec(self, name, path=None, target=None):
    if name.startswith(BLOCKED + ".") and not name.startswith(BLOCKED + ".tests"):   # the (empty) package and the harness stay importable
      raise ModuleNotFoundError(f"No module named '{name}' (C-MISSING)", name=name)
    return None


def install():
  sys.meta_path.insert(0, _Finder())
  for m in [m for m in sys.modules if m.startswith(BLOCKED + ".") and not m.startswith(BLOCKED + ".tests")]:
    del sys.modules[m]


install()
