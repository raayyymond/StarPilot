"""Test helper: a stand-in for the manager loop that only does what the stock hook does: `manager_tick` every 0.2 s, `manager_stop` on SIGTERM.

usage: mini_manager.py <restart_after_s>   (env: PARAMS_ROOT, OPENPILOT_PREFIX, POD_LOG_ROOT)
"""
import signal
import sys
import time

from openpilot.common import pod_isolation
from openpilot.common.params import Params


def main():
  from openpilot.starpilot.sidepod import stock_api
  stock_api.RESTART_AFTER_S = float(sys.argv[1])
  signal.signal(signal.SIGTERM, lambda *_: (pod_isolation.call("manager_stop", None), sys.exit(0)))
  params = Params()
  while True:
    pod_isolation.call("manager_tick", None, True, params)
    time.sleep(0.2)


if __name__ == "__main__":
  main()
