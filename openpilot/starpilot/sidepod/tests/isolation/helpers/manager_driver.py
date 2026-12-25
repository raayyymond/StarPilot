"""World helper: the REAL manager main loop (`manager_thread`) with `BLOCK` keeping the heavy stock processes out, then the real cleanup.

usage: manager_driver.py   (the environment carries BLOCK, OPENPILOT_PREFIX, PARAMS_ROOT ...). SIGTERM -> orderly exit.
"""
import ctypes
import signal
import sys

from openpilot.system.manager import manager


def main():
  ctypes.CDLL(None).prctl(15, b"manager_driver", 0, 0, 0)       # PR_SET_NAME: as in world_worker.py, for the pod supervisor that the manager starts
  signal.signal(signal.SIGTERM, lambda signum, frame: sys.exit(0))
  try:
    manager.manager_thread(None)
  except (SystemExit, KeyboardInterrupt):
    pass
  finally:
    manager.manager_cleanup()


if __name__ == "__main__":
  main()
