"""What stock processes ask of the pod stack, through `openpilot.common.pod_isolation.call` only (docs 2, point 4). A failure of anything in here
is the caller's declared default: a stock process never sees a pod exception and never imports this package.
"""
import os
import signal
import subprocess
import sys
import time

from openpilot.common import pod_isolation

RESTART_AFTER_S = 5.0
STOP_TIMEOUT_S = 10.0
_state: dict = {"proc": None, "died_at": -1e9, "blindspot": None}


def prefs_enabled(params) -> bool:
  from openpilot.starpilot.sidepod.preferences import enabled
  return enabled(params)


def _log_file():
  d = os.path.join(pod_isolation.pod_root(), "log")
  os.makedirs(d, exist_ok=True)
  return open(os.path.join(d, "stdout.log"), "ab")


def manager_tick(started, params) -> None:
  """Once per manager loop: keep the supervisor alive while the pod preference is on (restart after 5 s), stop it when it goes off."""
  if not prefs_enabled(params):
    manager_stop()
    return
  proc = _state["proc"]
  if proc is not None and proc.poll() is not None:
    _state.update(proc=None, died_at=time.monotonic())
    proc = None
  if proc is None and time.monotonic() - _state["died_at"] >= RESTART_AFTER_S:
    from openpilot.common.basedir import BASEDIR
    out = _log_file()
    # the marker is in the env of the exec: /proc/<pid>/environ shows the environment at exec, a later os.environ[...] = would not appear there
    _state["proc"] = subprocess.Popen([sys.executable, "-m", "openpilot.starpilot.sidepod.supervisor"], cwd=BASEDIR, stdin=subprocess.DEVNULL,
                                      stdout=out, stderr=out, env={**os.environ, pod_isolation.POD_ENV: "1"}, start_new_session=True)
    out.close()


def manager_stop() -> None:
  """SIGINT to the supervisor's process group, 10 s, then SIGKILL."""
  proc, _state["proc"] = _state["proc"], None
  if proc is None or proc.poll() is not None:
    return
  try:
    os.killpg(proc.pid, signal.SIGINT)
    proc.wait(STOP_TIMEOUT_S)
  except subprocess.TimeoutExpired:
    os.killpg(proc.pid, signal.SIGKILL)
    proc.wait()
  except OSError:
    pass


def blindspot_init():
  """modeld, once at its initialisation (`pod_isolation.resolve(..., warm=)`): import and build the hook, so no frame pays for it."""
  if _state["blindspot"] is None:
    from openpilot.common.params import Params
    from openpilot.starpilot.sidepod.blindspot import PodBlindspot
    _state["blindspot"] = PodBlindspot(Params())


def blindspot_sample(sm, now_ns):
  """modeld: (left, right) from podTracks or None (docs Q3). The lane-change hook is the only way pod data reaches a stock message."""
  blindspot_init()
  return _state["blindspot"].sample(sm, now_ns)


# ---- the stock UI processes (ui, StarPort render, 3X settings): reached through ui/pod_gateway.py only, which calls these by name
def ui_live_source(params):
  from openpilot.starpilot.sidepod.calibration_display import LiveSource
  return LiveSource(params)


def ui_sides(source, sm, now_ns):
  return source.sides(sm, now_ns)


def ui_present(status, screen):
  from openpilot.starpilot.sidepod.calibration_display import present
  return present(status, screen)


def ui_texts() -> dict:
  """the words and keys the stock settings rows share with the Galaxy card (calibration_display is the only place they are written)"""
  from openpilot.starpilot.sidepod import calibration_display as d
  return {"moved_text": d.MOVED_TEXT, "moved_sentence": d.REASON_TEXTS["mountChanged"], "red": d.RED, "gray": d.GRAY, "calibrating": tuple(d.CALIBRATING),
          "link_wording": d.LINK_WORDING}


def ui_saved_pods(params):
  """(serial, side) of every pod with a stored calibration; the side comes from the saved preferences, else ''.
  The stored document is checked by its own CRC and layout (not against the car: the settings page does not know it when parked)."""
  import json

  from openpilot.starpilot.sidepod import preferences
  from openpilot.starpilot.sidepod.podcal import store
  try:
    raw = params.get("SidePodCalibration")
    if not isinstance(raw, (bytes, bytearray)):
      return ()
    records, _ = store.loads(raw, json.loads(bytes(raw).decode()).get("car", ""))
    sides = {serial: entry.side for serial, entry in preferences.effective(params).pods}
  except (OSError, ValueError, TypeError, KeyError, AttributeError):
    return ()
  return tuple((serial, sides.get(serial, "")) for serial in sorted(records))


def ui_settings_input(source, sm, params, now_ns):
  """(document, saved pods) for the 3X System page rows, or None while the preference is off"""
  from openpilot.starpilot.sidepod import calibration_display as d
  if not source.enabled(now_ns):
    return None
  link, calibration, tracks = d.read_sm(sm, now_ns)
  return d.document(True, link, calibration, tracks, now_ns), ui_saved_pods(params)
