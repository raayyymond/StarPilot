"""Skips for a tool the comma 4 lacks (no PyAV, no PID namespaces, no libpodtrack test API) are allowed ONLY on the device (`/AGNOS`, as the tree detects it,
`openpilot/common/hardware/__init__.py`). On a PC the same condition is a FAILURE: a PC run must never skip silently because a tool went missing.
"""
import pytest

from openpilot.common.hardware import AGNOS

ON_DEVICE = AGNOS
TAG = "[device tool gap] "


def skip_missing_tool(reason: str):
  """in a test body: skip on the device, fail on a PC"""
  if ON_DEVICE:
    pytest.skip(TAG + reason)
  pytest.fail(f"{reason}: this tool must exist on a PC (skips for it are allowed only on the device)", pytrace=False)


def tool_gap(missing: bool, reason: str):
  """a marker for a test that needs a tool: `missing` true -> skip on the device, fail on a PC (hook in conftest.py)"""
  return pytest.mark.tool_gap(missing, reason)
