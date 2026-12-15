"""The only door from the stock UI processes (ui, StarPort render, the 3X settings page) to the side-pod display code.

Upload-isolation rule (sidepod/tests/isolation/test_static.py, T-IMPORT): a file outside the pod package never imports it. These calls go through
`pod_isolation.resolve`, which imports `sidepod.stock_api` once, answers the declared default on ANY failure (module missing, import error, function
raises) and reports the failure to the pod log only, so a pod fault cannot crash the UI process or put a pod traceback in a stock log.
Objects the pod code returns (a live source, a side status) are passed through opaquely.
"""
from openpilot.common import pod_isolation

_fns: dict = {}


def _fn(name, default):
  if name not in _fns:
    _fns[name] = pod_isolation.resolve(name, default)
  return _fns[name]


def live_source(params):
  """an opaque per-surface source, or None when the pod code is absent or broken"""
  return _fn("ui_live_source", None)(params)


def sides(source, sm, now_ns):
  """the two side statuses, or () (feature off, pod code absent, any failure)"""
  return () if source is None else (_fn("ui_sides", ())(source, sm, now_ns) or ())


def present(status, screen):
  """what one screen draws for a status, or None (draw nothing)"""
  return _fn("ui_present", None)(status, screen)


def texts() -> dict:
  return _fn("ui_texts", {})() or {}


def saved_pods(params) -> tuple:
  """(serial, side) of every pod with a stored calibration, or ()"""
  return tuple(_fn("ui_saved_pods", ())(params) or ())


def settings_input(source, sm, params, now_ns):
  """(document, saved pods) for the 3X System page, or None"""
  return None if source is None else _fn("ui_settings_input", None)(source, sm, params, now_ns)
