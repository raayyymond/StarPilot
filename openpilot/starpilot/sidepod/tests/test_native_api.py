"""The skip helper for the test API of libpodtrack.so works, and no test file calls a `pt_test_*` symbol without a skip guard (the device build has no test API:
a bare `LIB.pt_test_x` there is an AttributeError, a red that says nothing about the product)."""
import re
from pathlib import Path

import pytest

from openpilot.starpilot.sidepod.tests import native_api

TESTS = Path(__file__).parent
CALL = re.compile(r"\.pt_test_\w+")
GUARD = re.compile(r"native_api|hasattr\([^)]*pt_test_|getattr\([^)]*pt_test_|HAVE_TEST_API|NATIVE\s*=\s*hasattr\([^)]*pt_test_")


def test_helper_reports_a_library_without_the_symbols(monkeypatch):
  from openpilot.starpilot.sidepod.track import native as N

  class Bare:
    pass
  monkeypatch.setattr(N, 'lib', lambda: Bare())
  assert not native_api.has_test_api('pt_test_switch')
  with pytest.raises(pytest.skip.Exception, match='pt_test_switch'):
    native_api.require_test_api('pt_test_switch')
  Bare.pt_test_switch = 1
  assert native_api.has_test_api('pt_test_switch') and not native_api.has_test_api('pt_test_switch', 'pt_test_other')


def test_helper_reports_a_missing_library(monkeypatch):
  from openpilot.starpilot.sidepod.track import native as N

  def boom():
    raise N.NativeTrackerUnavailable('no library')
  monkeypatch.setattr(N, 'lib', boom)
  assert not native_api.has_test_api('pt_test_switch')


def test_every_file_using_the_test_api_guards_it():
  bad = []
  for p in sorted(TESTS.rglob('test_*.py')):
    if p.name == Path(__file__).name:
      continue
    s = p.read_text()
    if CALL.search(s) and not GUARD.search(s):
      bad.append(str(p.relative_to(TESTS)))
  assert not bad, f'test files that call pt_test_* without a skip guard (use tests/native_api.py): {bad}'
