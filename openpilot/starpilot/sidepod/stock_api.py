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
