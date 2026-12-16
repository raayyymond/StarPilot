"""One skip helper for tests that call the test API of libpodtrack.so (`pt_test_*`, compiled only with PODTRACK_TEST_API).

The device build (arch comma_arm64) never has that API (track/native/SConscript), so a test that needs a `pt_test_*` symbol must skip there, with this
reason, and must not fail with AttributeError. On a PC the API is always built: a missing symbol is a FAILURE there (tests/strict.py).
Use `needs_test_api('pt_test_x')` as a decorator or `require_test_api('pt_test_x')` inside a test body.
"""
from openpilot.starpilot.sidepod.tests.strict import skip_missing_tool, tool_gap


def _lib():
  try:
    from openpilot.starpilot.sidepod.track import native as N
    return N.lib()
  except ImportError:       # library not built, or NativeTrackerUnavailable (an ImportError)
    return None


def has_test_api(*symbols):
  lib = _lib()
  return lib is not None and all(hasattr(lib, s) for s in symbols)


def _reason(symbols):
  return f"libpodtrack.so without the test API symbol(s) {', '.join(symbols)} (PODTRACK_TEST_API is built on host only, never on the comma) or not built"


def needs_test_api(*symbols):
  return tool_gap(not has_test_api(*symbols), _reason(symbols))


def require_test_api(*symbols):
  if not has_test_api(*symbols):
    skip_missing_tool(_reason(symbols))
