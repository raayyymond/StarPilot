"""The only door from the stock UI processes (ui, StarPort render, the 3X settings page) to the side-pod display code.

Upload-isolation rule (sidepod/tests/isolation/test_static.py, T-IMPORT): a file outside the pod package never imports it. These calls go through
`pod_isolation.resolve`, which imports `sidepod.stock_api` once and answers the declared default on ANY failure (module missing, import error, the
function raises). On top of that every return is CHECKED here: a value of the wrong type or shape is a failure too (reported, default answered), because
the stock render loops read fields of these values with no guard of their own. Reports go to the pod log only, at most one per second per function
(`pod_isolation.Throttle`; `fault_counts()` has the totals). Callers that use a value further (the three drawing surfaces) wrap that use in
`fault` as well: a pod fault never raises into the stock UI's render loop and never changes what stock draws.
Objects the pod code returns (a live source) are passed through opaquely.
"""
from openpilot.common import pod_isolation

COLOURS = ("gray", "green", "yellow", "red")
SIDES = ("left", "right")
_fns: dict = {}
_throttles: dict = {}


def _throttle(name):
  if name not in _throttles:
    _throttles[name] = pod_isolation.Throttle(1.0)
  return _throttles[name]


def _fn(name, default):
  if name not in _fns:
    _fns[name] = pod_isolation.resolve(name, default, throttle=_throttle(name))
  return _fns[name]


def fault_counts() -> dict:
  """{function: (faults, reports suppressed)} since start"""
  return {k: (t.count, t.suppressed) for k, t in _throttles.items()}


def fault(where: str, exc: BaseException) -> None:
  """A pod-derived value broke a stock surface: one report per second per place, never a stock log"""
  _throttle(where).report(f"{where}: {type(exc).__name__}: {exc}")


def _bad(name: str, why: str) -> None:
  _throttle(name).report(f"stock_api.{name} returned {why}")


def _is_status(s) -> bool:
  return getattr(s, "side", None) in SIDES and getattr(s, "colour", None) in COLOURS


def _is_presentation(p) -> bool:
  number, line = getattr(p, "number", None), getattr(p, "line", None)
  return (getattr(p, "side", None) in SIDES and getattr(p, "colour", None) in COLOURS and isinstance(getattr(p, "mark", None), str)
          and (number is None or (isinstance(number, int) and not isinstance(number, bool))) and (line is None or isinstance(line, str)))


def live_source(params):
  """an opaque per-surface source, or None when the pod code is absent or broken"""
  return _fn("ui_live_source", None)(params)


def sides(source, sm, now_ns):
  """the two side statuses, or () (feature off, pod code absent, any failure or malformed answer)"""
  if source is None:
    return ()
  got = _fn("ui_sides", ())(source, sm, now_ns)
  try:
    if isinstance(got, tuple) and not got:
      return ()
    if isinstance(got, tuple) and len(got) == 2 and all(_is_status(s) for s in got) and {s.side for s in got} == set(SIDES):
      return got
  except Exception:      # a status whose attribute raises
    pass
  _bad("ui_sides", f"{type(got).__name__}, not two valid side statuses")
  return ()


def present(status, screen):
  """what one screen draws for a status (an object with side / colour / mark / number / line), or None (draw nothing)"""
  got = _fn("ui_present", None)(status, screen)
  try:
    if got is not None and _is_presentation(got):
      return got
  except Exception:
    pass
  if got is not None:
    _bad("ui_present", f"{type(got).__name__}, not a presentation")
  return None


def texts() -> dict:
  """{key: str or tuple of str}, or {}"""
  got = _fn("ui_texts", {})()
  if isinstance(got, dict) and all(isinstance(k, str) and (isinstance(v, str) or (isinstance(v, tuple) and all(isinstance(x, str) for x in v)))
                                   for k, v in got.items()):
    return got
  if not (isinstance(got, dict) and not got):
    _bad("ui_texts", f"{type(got).__name__}, not a dict of strings")
  return {}


def _is_saved(got) -> bool:
  return isinstance(got, tuple) and all(isinstance(e, tuple) and len(e) == 2 and all(isinstance(x, str) for x in e) for e in got)


def saved_pods(params) -> tuple:
  """(serial, side) of every pod with a stored calibration, or ()"""
  got = _fn("ui_saved_pods", ())(params)
  if _is_saved(got):
    return got
  _bad("ui_saved_pods", f"{type(got).__name__}, not a tuple of (serial, side)")
  return ()


POD_KEYS = {"serial": str, "side": str, "connected": bool, "colour": str, "status": str, "status_text": str, "progress": int, "refinement": int,
            "moved": bool, "waiting": list, "reasons": list, "range": str}


def _is_pod(pod) -> bool:
  if not (isinstance(pod, dict) and all(isinstance(pod.get(k), t) for k, t in POD_KEYS.items())):
    return False
  if not (pod.get("identifier") is None or isinstance(pod.get("identifier"), str)):
    return False
  return (all(isinstance(r, dict) and isinstance(r.get("text"), str) and isinstance(r.get("severity"), str) for r in pod["reasons"])
          and all(isinstance(w, str) for w in pod["waiting"]))


def _is_document(doc) -> bool:
  return (isinstance(doc, dict) and isinstance(doc.get("enabled"), bool) and isinstance(doc.get("live"), bool) and isinstance(doc.get("pods"), list)
          and all(_is_pod(p) for p in doc["pods"]))


def settings_input(source, sm, params, now_ns):
  """(document, saved pods) for the 3X System page, or None"""
  if source is None:
    return None
  got = _fn("ui_settings_input", None)(source, sm, params, now_ns)
  if got is None:
    return None
  try:
    if isinstance(got, tuple) and len(got) == 2 and _is_document(got[0]) and _is_saved(got[1]):
      return got
  except Exception:
    pass
  _bad("ui_settings_input", f"{type(got).__name__}, not (document, saved pods)")
  return None
