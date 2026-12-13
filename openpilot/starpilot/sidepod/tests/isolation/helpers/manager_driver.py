"""World helper: the REAL manager main loop (`manager_thread`) with `BLOCK` keeping the heavy stock processes out, then the real cleanup.

usage: manager_driver.py   (the environment carries BLOCK, OPENPILOT_PREFIX, PARAMS_ROOT ...). SIGTERM -> orderly exit.
"""
import signal
import sys

from openpilot.system.manager import manager


def main():
  signal.signal(signal.SIGTERM, lambda signum, frame: sys.exit(0))
  try:
    manager.manager_thread(None)
  except (SystemExit, KeyboardInterrupt):
    pass
  finally:
    manager.manager_cleanup()


if __name__ == "__main__":
  main()
