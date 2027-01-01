"""sitecustomize shim for the grey world: the supervisor's `podoutlined` slot runs an idle stand-in instead of the real outline learner, so the
harness's own learner (grey_learner.py) is the only writer of request files while the switch is on. The idle process writes its pid to
`learner_held` beside this file's copy: the proof that the supervisor did start the slot and that the real one is not in it. Every start and the
signal that ended it go to `learner_starts`: a stand-in that ended early and was started again leaves a time in which the slot was empty.
Put the directory of this file's copy named sitecustomize.py first on PYTHONPATH; every Python child inherits it.
Test harness only: no product file is touched."""
import importlib.abc
import importlib.machinery
import os
import signal
import sys
import time

HELD = "openpilot.starpilot.sidepod.entry_podoutlined"
MARK = os.path.join(os.path.dirname(os.path.abspath(__file__)), "learner_held")
STARTS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "learner_starts")


def note(what):
  with open(STARTS, "a") as f:
    f.write(f"{what} pid {os.getpid()} at {time.monotonic():.2f}\n")


def idle():
  signal.pthread_sigmask(signal.SIG_BLOCK, {signal.SIGINT, signal.SIGTERM})
  note("start")
  with open(MARK + ".tmp", "w") as f:
    f.write(str(os.getpid()))
  os.replace(MARK + ".tmp", MARK)
  note(f"signal {int(signal.sigwait({signal.SIGINT, signal.SIGTERM}))}")


class _Finder(importlib.abc.MetaPathFinder, importlib.abc.Loader):
  def find_spec(self, name, path=None, target=None):
    return importlib.machinery.ModuleSpec(name, self) if name == HELD else None

  def exec_module(self, module):
    module.main = idle


sys.meta_path.insert(0, _Finder())
