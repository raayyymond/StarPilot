"""sitecustomize shim for the grey world: the supervisor's `podoutlined` slot runs an idle stand-in instead of the real outline learner, so the
harness's own learner (grey_learner.py) is the only writer of request files while the switch is on. The idle process writes its pid to
`learner_held` beside this file's copy: the proof that the supervisor did start the slot and that the real one is not in it. Put the directory of
this file's copy named sitecustomize.py first on PYTHONPATH; every Python child inherits it. Test harness only: no product file is touched."""
import importlib.abc
import importlib.machinery
import os
import signal
import sys

HELD = "openpilot.starpilot.sidepod.entry_podoutlined"
MARK = os.path.join(os.path.dirname(os.path.abspath(__file__)), "learner_held")


def idle():
  signal.pthread_sigmask(signal.SIG_BLOCK, {signal.SIGINT, signal.SIGTERM})
  with open(MARK + ".tmp", "w") as f:
    f.write(str(os.getpid()))
  os.replace(MARK + ".tmp", MARK)
  signal.sigwait({signal.SIGINT, signal.SIGTERM})


class _Finder(importlib.abc.MetaPathFinder, importlib.abc.Loader):
  def find_spec(self, name, path=None, target=None):
    return importlib.machinery.ModuleSpec(name, self) if name == HELD else None

  def exec_module(self, module):
    module.main = idle


sys.meta_path.insert(0, _Finder())
