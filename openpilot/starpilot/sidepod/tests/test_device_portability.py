"""Portability of the sidepod test and build code to the comma 4 (aarch64, clang only, no PyAV, no PID namespaces, no perf; see BUILD.md "Tool gaps of the
device").  These are source scans: they run on the PC and keep a defect class from coming back; the device round proves the rest."""
import re
from pathlib import Path

SIDEPOD = Path(__file__).parent.parent
TESTS = Path(__file__).parent
THIS = Path(__file__).name


def _py(root):
  return [p for p in sorted(root.rglob('*.py')) if p.name != THIS and '__pycache__' not in p.parts]


def test_no_test_hardcodes_gpp():
  """a compiler named `g++` in an argv list fails on the device (clang++ only): use tests/cxx.py cxx_command()"""
  bad = [str(p.relative_to(SIDEPOD)) for p in _py(SIDEPOD) if re.search(r"""\[\s*["'](g\+\+|gcc|c\+\+)["']""", p.read_text())]
  assert not bad, f'hard-coded compiler name (use cxx_command() from tests/cxx.py): {bad}'


def test_no_product_code_imports_pyav():
  """PyAV (`av`) is absent on the comma: only the inspector (a PC tool, podinspect/) may use it, and only inside a function (a lazy import), so that
  importing the package cannot fail on the device.  Tests skip when it is missing (make_fake_route)."""
  bad = []
  for p in _py(SIDEPOD):
    rel = p.relative_to(SIDEPOD)
    if rel.parts[0] == 'tests':
      continue
    for i, ln in enumerate(p.read_text().splitlines(), 1):
      if re.match(r"\s*(import av\b|from av\b)", ln):
        if rel.parts[0] != 'podinspect' or not ln.startswith(' '):
          bad.append(f'{rel}:{i}')
  assert not bad, f'product code imports av outside a lazy podinspect import: {bad}'
  top = [str(p.relative_to(TESTS)) for p in _py(TESTS) if re.search(r"^(import av\b|from av\b)", p.read_text(), re.M)]
  assert not top, f'a test module imports av at module level (use pytest.importorskip): {top}'


def test_product_orphan_reaping_needs_no_namespace_or_children_file():
  """supervisor.reap_orphans walks /proc/<pid>/stat for parent pid 1 and the marker: no PID namespace, no /proc/<pid>/task/<tid>/children (the comma lacks both)"""
  src = (SIDEPOD / 'supervisor.py').read_text()
  body = src[src.index('def reap_orphans'):src.index('def main')]
  for word in ('unshare', 'CLONE_NEW', '/children', 'setns'):
    assert word not in body, word


def test_pid_namespace_probe_skips_on_the_device_and_fails_on_a_pc_when_unshare_fails(monkeypatch):
  import subprocess

  import pytest

  from openpilot.starpilot.sidepod.tests import strict
  from openpilot.starpilot.sidepod.tests.isolation import pidns
  monkeypatch.setattr(pidns.subprocess, 'run', lambda *a, **k: subprocess.CompletedProcess(a, 1, '', 'unshare: unshare failed: Invalid argument'))
  pidns.unprivileged_pid_namespace.cache_clear()
  try:
    monkeypatch.setattr(strict, 'ON_DEVICE', True)
    with pytest.raises(pytest.skip.Exception, match='Invalid argument'):
      pidns.require_pid_namespaces()
    monkeypatch.setattr(strict, 'ON_DEVICE', False)
    with pytest.raises(pytest.fail.Exception, match='Invalid argument'):
      pidns.require_pid_namespaces()
  finally:
    pidns.unprivileged_pid_namespace.cache_clear()


def test_a_missing_tool_skips_only_on_the_device(monkeypatch):
  """strict mode (review minor 3): on a PC a skip for a missing tool would hide a broken PC run, so it is a failure; the skip reason carries the tag"""
  import pytest

  from openpilot.starpilot.sidepod.tests import strict
  monkeypatch.setattr(strict, 'ON_DEVICE', True)
  with pytest.raises(pytest.skip.Exception, match=r'\[device tool gap\] no tool'):
    strict.skip_missing_tool('no tool')
  monkeypatch.setattr(strict, 'ON_DEVICE', False)
  with pytest.raises(pytest.fail.Exception, match='no tool'):
    strict.skip_missing_tool('no tool')


def test_on_a_pc_the_tool_skips_of_this_tree_cannot_happen():
  """every device-tool skip goes through strict.skip_missing_tool / the tool_gap marker (no pytest.importorskip("av"), no bare skip for unshare or the test
  API): so on a PC (no /AGNOS) a missing tool fails the run, and there are zero such skips"""
  bad = []
  for p in _py(TESTS):
    for i, ln in enumerate(p.read_text().splitlines(), 1):
      if re.search(r"""importorskip\(\s*["'](av|unshare)["']""", ln):
        bad.append(f'{p.relative_to(TESTS)}:{i}')
  assert not bad, f'use strict.skip_missing_tool for a tool the device lacks: {bad}'
