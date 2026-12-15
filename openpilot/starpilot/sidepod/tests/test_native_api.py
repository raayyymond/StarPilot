"""The skip helper for the test API of libpodtrack.so works, and no test file calls a `pt_test_*` symbol without a skip guard (the device build has no test API:
a bare `LIB.pt_test_x` there is an AttributeError, a red that says nothing about the product)."""
import re
from pathlib import Path

import pytest

from openpilot.starpilot.sidepod.tests import native_api, strict

TESTS = Path(__file__).parent
CALL = re.compile(r"\.pt_test_\w+")
GUARD = re.compile(r"native_api|hasattr\([^)]*pt_test_|getattr\([^)]*pt_test_|HAVE_TEST_API|NATIVE\s*=\s*hasattr\([^)]*pt_test_")


def test_helper_reports_a_library_without_the_symbols(monkeypatch):
  from openpilot.starpilot.sidepod.track import native as N

  class Bare:
    pass
  monkeypatch.setattr(N, 'lib', lambda: Bare())
  assert not native_api.has_test_api('pt_test_switch')
  monkeypatch.setattr(strict, 'ON_DEVICE', True)
  with pytest.raises(pytest.skip.Exception, match='pt_test_switch'):
    native_api.require_test_api('pt_test_switch')
  monkeypatch.setattr(strict, 'ON_DEVICE', False)       # strict: on a PC a missing test API is a failure, not a skip
  with pytest.raises(pytest.fail.Exception, match='pt_test_switch'):
    native_api.require_test_api('pt_test_switch')
  Bare.pt_test_switch = 1
  assert native_api.has_test_api('pt_test_switch') and not native_api.has_test_api('pt_test_switch', 'pt_test_other')


def test_helper_reports_a_missing_library(monkeypatch):
  from openpilot.starpilot.sidepod.track import native as N

  def boom():
    raise N.NativeTrackerUnavailable('no library')
  monkeypatch.setattr(N, 'lib', boom)
  assert not native_api.has_test_api('pt_test_switch')


def test_every_call_site_of_the_test_api_is_guarded():
  """per call site, not per file: a `.pt_test_x` access is guarded when its enclosing test function (or the module, for a module-level hasattr probe) is
  decorated with needs_test_api / calls require_test_api / hasattr / getattr on a pt_test_ name, or when it sits in a helper that only guarded tests call
  (listed in HELPER_OK with the guard that covers it)."""
  import ast
  bad = []
  for p in sorted(TESTS.rglob('*.py')):
    if p.name == Path(__file__).name or p.name in ('native_api.py',):
      continue
    text = p.read_text()
    if not CALL.search(text):
      continue
    tree = ast.parse(text)
    module_probe = bool(re.search(r"hasattr\([^)]*pt_test_|getattr\([^)]*pt_test_|HAVE_TEST_API|NATIVE\s*=\s*hasattr", text.split('\ndef ')[0]))
    for fn in ast.walk(tree):
      if not isinstance(fn, (ast.FunctionDef, ast.AsyncFunctionDef)):
        continue
      src = ast.get_source_segment(text, fn) or ''
      own = '\n'.join(ast.get_source_segment(text, c) or '' for c in fn.body if not isinstance(c, (ast.FunctionDef, ast.AsyncFunctionDef)))
      if not CALL.search(own):
        continue
      decorated = any('needs_test_api' in (ast.get_source_segment(text, d) or '') or 'needs_lib' in (ast.get_source_segment(text, d) or '')
                      or 'needs_leaf' in (ast.get_source_segment(text, d) or '') or 'needs_native' in (ast.get_source_segment(text, d) or '')
                      or 'needs_plant' in (ast.get_source_segment(text, d) or '') for d in fn.decorator_list)
      guarded = decorated or 'require_test_api' in src or re.search(r"hasattr\([^)]*pt_test_|getattr\([^)]*pt_test_", src)
      if not (guarded or module_probe or fn.name in HELPER_OK.get(p.name, ())):
        bad.append(f'{p.relative_to(TESTS)}:{fn.lineno} {fn.name}')
  assert not bad, f'pt_test_* used in a function with no skip guard (use tests/native_api.py): {bad}'


# helpers (not tests) whose callers are all guarded; file name -> function names
HELPER_OK = {
  'test_track_pubgate.py': ('plant', 'run', 'run_planted'),     # plant(): only reached from tests marked needs_plant / require_test_api
  'measure_vs_fixture.py': ('setup', 'run'),                    # called by the old-fixture tests, which are marked needs_test_api('pt_test_switch')
  'test_track_tie.py': (),
}
