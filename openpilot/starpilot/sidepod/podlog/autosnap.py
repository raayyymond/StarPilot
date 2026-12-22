"""Drive-day snapshots without a hand on the comma: podlogd, which knows when a route starts and ends, has `tools/drive_snapshot.py` run at
both and every PERIOD_S between (so a drive that ends with a power cut still has a recent one).

The snapshot is a child process of its own: podlogd only starts it and looks whether it has ended, it never waits. It lowers its own
priority, writes one file under `<pod root>/drive/`, and its output goes nowhere near a terminal or a stock log (errors: `<pod root>/log/`).
The tool is development-only; where it is not installed (a release) nothing is started.
"""
import importlib.util
import os
import subprocess
import sys
import time

from openpilot.common.basedir import BASEDIR

TOOL = "openpilot.starpilot.sidepod.tools.drive_snapshot"
START_DELAY_S = 20.0                 # by then the cameras write video and the pod has reported
PERIOD_S = 600.0
TIMEOUT_S = 60.0                     # a snapshot takes seconds; a stuck one is killed so that the next can run
ERROR_LOG = "snapshot.err"


class DriveSnapshots:
  def __init__(self, pod_root: str, stock_root: str, clock=time.monotonic, popen=subprocess.Popen):
    self.pod_root, self.stock_root, self.clock, self.popen = pod_root, stock_root, clock, popen
    self.route, self.due, self.when = "", 0.0, "start"
    self.pending: list[tuple[str, str]] = []
    self.child, self.since = None, 0.0

  @classmethod
  def if_installed(cls, pod_root: str, stock_root: str):
    return cls(pod_root, stock_root) if importlib.util.find_spec(TOOL) is not None else None

  def step(self, route: str):
    """`route` = the route podlogd records now ("" offroad). Cheap; call it every loop."""
    now = self.clock()
    if route != self.route:
      if self.route:
        self.pending.append(("end", self.route))
      self.route, self.when, self.due = route, "start", now + START_DELAY_S
    elif route and now >= self.due:
      self.pending.append((self.when, route))
      self.when, self.due = "periodic", now + PERIOD_S
    if self.child is not None:
      if self.child.poll() is None:
        if now - self.since < TIMEOUT_S:
          return
        self.child.kill()
        return                       # collected by poll() on a later step
      self.child = None
    if self.pending:
      self._spawn(*self.pending.pop(0), now)

  def _spawn(self, when: str, route: str, now: float):
    command = [sys.executable, "-B", "-m", TOOL, when, "--route", route, "--pod-root", self.pod_root, "--stock-root", self.stock_root]
    env = {**os.environ, "PYTHONPATH": os.pathsep.join(filter(None, [BASEDIR, os.environ.get("PYTHONPATH", "")]))}
    log_dir = os.path.join(self.pod_root, "log")
    os.makedirs(log_dir, exist_ok=True)
    with open(os.path.join(log_dir, ERROR_LOG), "wb") as err:            # the last run's errors only: the file cannot grow
      self.child = self.popen(command, cwd=BASEDIR, env=env, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=err)
    self.since = now
