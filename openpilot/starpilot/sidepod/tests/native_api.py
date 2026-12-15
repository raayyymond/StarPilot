"""One skip helper for tests that call the test API of libpodtrack.so (`pt_test_*`, compiled only with PODTRACK_TEST_API).

The device build (arch comma_arm64) never has that API (track/native/SConscript), so a test that needs a `pt_test_*` symbol must skip, with this reason,
and must not fail with AttributeError.  Use `needs_test_api('pt_test_x')` as a decorator or `require_test_api('pt_test_x')` inside a test body.
"""
import pytest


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
  return pytest.mark.skipif(not has_test_api(*symbols), reason=_reason(symbols))


def require_test_api(*symbols):
  if not has_test_api(*symbols):
    pytest.skip(_reason(symbols))
