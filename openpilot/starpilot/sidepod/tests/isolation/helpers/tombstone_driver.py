"""World helper: the REAL `tombstoned.main` with reporting enabled and the apport directory in the sandbox.

usage: tombstone_driver.py <apport dir> <ticks> <sdk record file> <ready file> (touched after the first scan: reports written later are seen as new). The loop sleeps 0.2 s per tick instead of 5 s and leaves after <ticks> ticks.
"""
import ctypes
import os
import sys
import time

from openpilot.system import sentry, tombstoned
from openpilot.starpilot.sidepod.tests.isolation.helpers.crashers import FakeSdk


def reap_after(fn):
  """tombstoned builds its stack trace with `apport-retrace -s <(cat <(echo ...) report)`.  A PC has no apport-retrace, so bash ends at once and leaves a
  `cat` and a `bash` as orphans that nobody waits for.  They stay in procLog for the whole world, and when a sample catches the `cat` still running, the
  world test takes it for a stray process.  So this process adopts its orphans (see `main`) and waits for them, at most 10 s, after each stack trace."""
  def wrapped(*args):
    try:
      return fn(*args)
    finally:
      deadline = time.monotonic() + 10.0
      while time.monotonic() < deadline:
        try:
          if os.waitpid(-1, os.WNOHANG)[0] == 0:
            time.sleep(0.01)
        except ChildProcessError:
          break
  return wrapped


def main():
  ctypes.CDLL(None).prctl(36, 1, 0, 0, 0)                  # PR_SET_CHILD_SUBREAPER: orphans of what this process starts become its children
  apport_dir, ticks = sys.argv[1], int(sys.argv[2])
  sentry.sdk = FakeSdk(sys.argv[3])                        # recording fake in place of the SDK
  tombstoned.APPORT_DIR = apport_dir.rstrip("/") + "/"
  tombstoned.PC = False
  tombstoned.get_apport_stacktrace = reap_after(tombstoned.get_apport_stacktrace)
  left = [ticks]

  def tick(_):
    if len(sys.argv) > 4:
      open(sys.argv[4], "a").close()
    left[0] -= 1
    if left[0] <= 0:
      raise SystemExit(0)
    time.sleep_real(0.2)
  time.sleep_real = time.sleep
  tombstoned.time = type("T", (), {"sleep": staticmethod(tick), "time": time.time})
  tombstoned.main()


if __name__ == "__main__":
  main()
