"""World helper: a stand-in pod process. It must be started with SIDEPOD_PROC=1 in its environment (what the pod supervisor does at exec).

It logs through the stock `cloudlog` at every level (a pod process that does not know about the isolation), prints to stdout / stderr, and
starts a grandchild `sleep` (the marker is inherited). usage: pod_helper.py <seconds>
"""
import subprocess
import sys
import time

from openpilot.common.swaglog import cloudlog
from openpilot.starpilot.sidepod.tests.isolation.tokens import LOG_MARK, SERIALS


def main():
  child = subprocess.Popen(["sleep", sys.argv[1]])
  t_end = time.monotonic() + float(sys.argv[1])
  n = 0
  while time.monotonic() < t_end:
    if n % 20 == 0:
      for level in ("debug", "info", "warning", "error"):
        getattr(cloudlog, level)(f"{LOG_MARK}{level} podlinkd link up serial {SERIALS[0]} {n}")
      print(f"{LOG_MARK}stdout podlogd {SERIALS[1]}", flush=True)
      print(f"{LOG_MARK}stderr podtrackd", file=sys.stderr, flush=True)
    n += 1
    time.sleep(0.05)
  child.wait()


if __name__ == "__main__":
  main()
