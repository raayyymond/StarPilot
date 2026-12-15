"""No sidepod test session may write into the product's pod log folder.

The pod log root is `POD_LOG_ROOT` when set, else the product location (`/data/media/0/podlog` on a device, `<comma home>/media/0/podlog` on a PC).
A test run with the override unset wrote into the product folder (device test round, 2026-12-14).  So every session:
  1. sets `POD_LOG_ROOT` to a private temporary folder unless one is already set;
  2. FAILS at session start when the effective root of either reader (`podlog/paths.pod_log_root`, `common/pod_isolation.pod_root`) is, or lies inside, a
     product location.  A release marker (the release builder makes the override inert while one exists) makes the effective root the product one: the
     guard then fails the run before any test can write.
It reads the product code's own readers and changes nothing in it.
"""
import contextlib
import os
import shutil
import tempfile

DEVICE_ROOT = "/data/media/0/podlog"


class GuardError(Exception):
  pass


@contextlib.contextmanager
def _without_override():
  saved = os.environ.pop("POD_LOG_ROOT", None)
  try:
    yield
  finally:
    if saved is not None:
      os.environ["POD_LOG_ROOT"] = saved


def effective_roots() -> dict:
  from openpilot.common import pod_isolation
  from openpilot.starpilot.sidepod.podlog import paths
  return {"podlog.paths.pod_log_root": paths.pod_log_root(), "pod_isolation.pod_root": pod_isolation.pod_root()}


def product_roots() -> set:
  """what the two readers answer with no override at all, plus the device location"""
  with _without_override():
    return {DEVICE_ROOT, *effective_roots().values()}


def _inside(child, parent):
  c, p = os.path.realpath(child), os.path.realpath(parent)
  return c == p or c.startswith(p.rstrip("/") + "/")


def check() -> None:
  """raise GuardError when an effective root is, or is inside, a product location"""
  products = product_roots()
  bad = {name: root for name, root in effective_roots().items() if any(_inside(root, prod) for prod in products)}
  if bad:
    raise GuardError(f"the effective pod log root is the PRODUCT location {bad} (override unset, pointing at it, or ignored because a release marker exists): "
                     "a test run would write there. Set POD_LOG_ROOT to a temporary folder.")


def ensure() -> str | None:
  """set the private root when none is set, then check; returns the folder to delete at the end (or None)"""
  made = None
  if not os.environ.get("POD_LOG_ROOT"):
    made = tempfile.mkdtemp(prefix="sidepod_test_podlog_")
    os.environ["POD_LOG_ROOT"] = made
  try:
    check()
  except GuardError:
    if made:
      shutil.rmtree(made, ignore_errors=True)
    raise
  return made
