"""World helper: the REAL `tombstoned.main` with reporting enabled and the apport directory in the sandbox.

usage: tombstone_driver.py <apport dir> <ticks> <sdk record file> <ready file> (touched after the first scan: reports written later are seen as new). The loop sleeps 0.2 s per tick instead of 5 s and leaves after <ticks> ticks.
"""
import sys
import time

from openpilot.system import sentry, tombstoned
from openpilot.starpilot.sidepod.tests.isolation.helpers.crashers import FakeSdk


def main():
  apport_dir, ticks = sys.argv[1], int(sys.argv[2])
  sentry.sdk = FakeSdk(sys.argv[3])                        # recording fake in place of the SDK
  tombstoned.APPORT_DIR = apport_dir.rstrip("/") + "/"
  tombstoned.PC = False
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
