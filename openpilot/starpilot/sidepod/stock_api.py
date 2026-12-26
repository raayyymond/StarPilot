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
_state: dict = {"proc": None, "died_at": -1e9, "stop_at": None, "blindspot": None}    # stop_at: when SIGINT was sent


def prefs_enabled(params) -> bool:
  from openpilot.starpilot.sidepod.preferences import enabled
  return enabled(params)


def _log_file():
  d = os.path.join(pod_isolation.pod_root(), "log")
  os.makedirs(d, exist_ok=True)
  return open(os.path.join(d, "stdout.log"), "ab")


def _signal_group(proc, sig) -> None:
  try:
    os.killpg(proc.pid, sig)
  except OSError:
    pass


def _reap_exited(proc) -> bool:
  """False while the supervisor lives. Once it has exited: SIGKILL what is left of its process group, then reap it. A supervisor that crashed leaves
  its children (podlinkd, podlogd) behind, and they keep the pod's USB device.

  The group is signalled only while the supervisor is still an unreaped zombie: until then its pid, which is the group id (start_new_session), cannot
  be given to any other process or group. Never group 0 or 1, never the manager's own."""
  if proc.returncode is None:
    try:
      if os.waitid(os.P_PID, proc.pid, os.WEXITED | os.WNOHANG | os.WNOWAIT) is None:
        return False
      if proc.pid > 1 and proc.pid != os.getpgrp() and os.getpgid(proc.pid) == proc.pid:
        os.killpg(proc.pid, signal.SIGKILL)
    except OSError:
      pass             # reaped elsewhere (the id may be anyone's by now: no signal), or nothing left to signal
  return proc.poll() is not None


def manager_tick(started, params) -> None:
  """Once per manager loop: keep the supervisor alive while the pod preference is on (restart after 5 s), stop it when it goes off.

  NEVER WAITS (no join, wait or sleep): the manager publishes nothing while this runs, and openpilot disengages after 5 s without it. A stop is
  SIGINT now; later ticks poll, and SIGKILL the group after STOP_TIMEOUT_S. No new supervisor is started while the old one lives."""
  from openpilot.starpilot.sidepod import preferences
  wanted = preferences.effective(params)           # a bad document keeps the last good one: a fault never stops the pods
  preferences.remember(wanted)
  proc = _state["proc"]
  if proc is not None and _reap_exited(proc):
    if _state["stop_at"] is None:
      _state["died_at"] = time.monotonic()         # it left on its own: restart after the delay
    _state.update(proc=None, stop_at=None)
    proc = None
  if proc is not None:
    if _state["stop_at"] is None:
      if not wanted.enabled:
        _signal_group(proc, signal.SIGINT)
        _state["stop_at"] = time.monotonic()
    elif time.monotonic() - _state["stop_at"] >= STOP_TIMEOUT_S:
      _signal_group(proc, signal.SIGKILL)          # reaped by a later tick
    return
  if wanted.enabled and time.monotonic() - _state["died_at"] >= RESTART_AFTER_S:
    from openpilot.common.basedir import BASEDIR
    out = _log_file()
    # the marker is in the env of the exec: /proc/<pid>/environ shows the environment at exec, a later os.environ[...] = would not appear there
    _state["proc"] = subprocess.Popen([sys.executable, "-m", "openpilot.starpilot.sidepod.supervisor"], cwd=BASEDIR, stdin=subprocess.DEVNULL,
                                      stdout=out, stderr=out, env={**os.environ, pod_isolation.POD_ENV: "1"}, start_new_session=True)
    out.close()


def manager_stop() -> None:
  """The manager is leaving (manager_cleanup): SIGINT to the supervisor's process group, what is left of 10 s, then SIGKILL. This one blocks."""
  proc, _state["proc"] = _state["proc"], None
  stop_at, _state["stop_at"] = _state["stop_at"], None
  if proc is None or proc.poll() is not None:
    return
  if stop_at is None:
    _signal_group(proc, signal.SIGINT)
    stop_at = time.monotonic()
  try:
    proc.wait(max(0.0, STOP_TIMEOUT_S - (time.monotonic() - stop_at)))
  except subprocess.TimeoutExpired:
    _signal_group(proc, signal.SIGKILL)
    proc.wait()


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
          "link_wording": d.LINK_WORDING, "notice_unavailable": d.NOTICE_UNAVAILABLE, "notice_occupied": d.NOTICE_OCCUPIED}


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
