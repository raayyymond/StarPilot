"""No sidepod test session may write into the product's pod log folder.

The pod log root is `POD_LOG_ROOT` when set, else the product location (`/data/media/0/podlog` on a device, `<comma home>/media/0/podlog` on a PC).
A test run with the override unset wrote into the product folder (device test round, 2026-12-14).  So every session:
  1. sets `POD_LOG_ROOT` to a private temporary folder unless one is already set;
  2. FAILS at session start when the effective root of either reader (`podlog/paths.pod_log_root`, `common/pod_isolation.pod_root`) is, or lies inside, a
     product location.  A release marker (the release builder makes the override inert while one exists) makes the effective root the product one: the
     guard then fails the run before any test can write.
It reads the product code's own readers and changes nothing in it.

The calibration folder (`preferences.calibration_dir()`, override `POD_CALIBRATION_DIR`, product location `/data/sidepod/calibration`) gets the same
treatment: a session sets a private temporary one unless set, and fails at start when the effective folder is, or lies inside, the product one.
"""
import contextlib
import os
import shutil
import tempfile

DEVICE_ROOT = "/data/media/0/podlog"
CAL_DEVICE_DIR = "/data/sidepod/calibration"
CAL_ENV = "POD_CALIBRATION_DIR"
CAL_MADE: list = []            # private calibration folders made by ensure(), removed by the session end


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


def effective_calibration_dirs() -> dict:
  from openpilot.starpilot.sidepod import preferences
  return {"preferences.calibration_dir": preferences.calibration_dir()}


def product_calibration_dirs() -> set:
  """what the reader answers with no override at all, plus the device location"""
  saved = os.environ.pop(CAL_ENV, None)
  try:
    return {CAL_DEVICE_DIR, *effective_calibration_dirs().values()}
  finally:
    if saved is not None:
      os.environ[CAL_ENV] = saved


def _inside(child, parent):
  c, p = os.path.realpath(child), os.path.realpath(parent)
  return c == p or c.startswith(p.rstrip("/") + "/")


def check() -> None:
  """raise GuardError when an effective root is, or is inside, a product location"""
  products = product_roots()
  bad = {name: root for name, root in effective_roots().items() if any(_inside(root, prod) for prod in products)}
  badcal = {name: d for name, d in effective_calibration_dirs().items() if any(_inside(d, prod) for prod in product_calibration_dirs())}
  if badcal:
    raise GuardError(f"the effective calibration folder is the PRODUCT location {badcal} (override unset, pointing at it, or ignored because a release marker exists): "
                     f"a test run would write there. Set {CAL_ENV} to a temporary folder.")
  if bad:
    raise GuardError(f"the effective pod log root is the PRODUCT location {bad} (override unset, pointing at it, or ignored because a release marker exists): "
                     "a test run would write there. Set POD_LOG_ROOT to a temporary folder.")


def ensure() -> str | None:
  """set the private root when none is set, then check; returns the folder to delete at the end (or None)"""
  made = None
  if not os.environ.get(CAL_ENV):
    cal = tempfile.mkdtemp(prefix="sidepod_test_calibration_")
    os.environ[CAL_ENV] = cal
    CAL_MADE.append(cal)
  if not os.environ.get("POD_LOG_ROOT"):
    made = tempfile.mkdtemp(prefix="sidepod_test_podlog_")
    os.environ["POD_LOG_ROOT"] = made
  try:
    check()
  except GuardError:
    if made:
      shutil.rmtree(made, ignore_errors=True)
    release_calibration()
    raise
  return made


def release_calibration() -> None:
  """remove the private calibration folders ensure() made (and the variable when it still names one of them)"""
  while CAL_MADE:
    folder = CAL_MADE.pop()
    if os.environ.get(CAL_ENV) == folder:
      del os.environ[CAL_ENV]
    shutil.rmtree(folder, ignore_errors=True)
