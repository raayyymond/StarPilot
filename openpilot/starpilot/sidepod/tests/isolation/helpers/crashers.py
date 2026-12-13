"""World helper: Python crashes through the real `sentry.capture_exception` with a recording fake in place of the SDK.

usage: crashers.py <kind> <record file>     kind: pod | stock | hook | hook_fault
 pod       : an exception in a process that carries SIDEPOD_PROC=1 (the caller sets it), text names serials and pod paths
 stock     : an exception of a stock daemon, text carries STOCKCANARY_crash
 hook      : a pod function that raises, called the way modeld calls it (`pod_isolation.call`), then a stock exception after it
 hook_fault: the same with the pod API module replaced by one that fails to import / raises on every call (W-FAULT)
The SDK calls (what would leave the device) are appended as JSON lines to the record file.
"""
import json
import sys
import types

from openpilot.system import sentry
from openpilot.starpilot.sidepod.tests.isolation.tokens import SERIALS, STOCK_CANARY


class FakeSdk:
  def __init__(self, path):
    self.path = path

  def _rec(self, what, arg):
    with open(self.path, "a") as f:
      f.write(json.dumps({"call": what, "arg": str(arg)}) + "\n")

  def new_scope(self):
    sdk = self

    class Scope:
      def __enter__(self):
        return self

      def __exit__(self, *a):
        return False

      def add_attachment(self, **kw):
        sdk._rec("attachment", kw)

      def set_extra(self, k, v):
        sdk._rec("extra", (k, v))
    return Scope()

  def capture_exception(self, exc):
    import traceback
    self._rec("capture_exception", "".join(traceback.format_exception(exc)))

  def capture_message(self, msg, level=None):
    self._rec("capture_message", msg)


def raise_in_pod_code():
  raise RuntimeError(f"pod fault serial {SERIALS[0]} in /opt/starpilot/sidepod/podtrackd.py")


def stock_raise(message):
  """An exception of a stock daemon: raised from code whose file is outside the pod package."""
  exec(compile(f"def stock_daemon():\n  raise RuntimeError({message!r})\nstock_daemon()", "/data/openpilot/openpilot/selfdrive/stock_daemon.py", "exec"), {})


def without_helper_frames(exc):
  """The frames of this helper (which lives in the pod package's test tree) are not part of what a stock daemon's traceback holds."""
  tb = exc.__traceback__
  while tb is not None and tb.tb_frame.f_code.co_filename == __file__:
    tb = tb.tb_next
  return exc.with_traceback(tb)


def main():
  kind, record = sys.argv[1:3]
  sentry.sdk = FakeSdk(record)
  try:
    if kind == "pod":
      raise_in_pod_code()
    elif kind == "stock":
      stock_raise(f"{STOCK_CANARY}crash")
    elif kind in ("hook", "hook_fault"):
      from openpilot.common import pod_isolation
      if kind == "hook_fault":
        broken = types.ModuleType("openpilot.starpilot.sidepod.stock_api")
        broken.__getattr__ = lambda name: (lambda *a, **k: raise_in_pod_code())     # every function raises
        sys.modules["openpilot.starpilot.sidepod.stock_api"] = broken
      for _ in range(3):
        got = pod_isolation.call("blindspot_sample", "DEFAULT", None, 0)
        assert got == "DEFAULT" or kind == "hook", got                              # the declared default, never an exception
      print("HOOK_OK", flush=True)
      stock_raise(f"{STOCK_CANARY}crash after the hook")
  except Exception as exc:
    sentry.capture_exception(exc if kind.startswith("pod") else without_helper_frames(exc))
    print("exit 1 after capture", flush=True)
    sys.exit(1)


if __name__ == "__main__":
  main()
