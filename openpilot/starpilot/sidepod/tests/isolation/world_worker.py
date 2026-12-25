"""One world, run in a process of its own: the child of `worldpool.py` (started with `python world_worker.py < job.json` from the tests folder).

It is PID 1 of a PID namespace of its own (`unshare --user --map-root-user --pid --fork --mount-proc`, the same namespace `run_world.sh` makes for a whole pytest
session) and has its own /tmp/launch_log (the bootlog binary reads that fixed path), so the worlds of one session can run side by side with nothing shared:
each has its own prefix (message queues, sockets), its own Params, log, pod and sandbox folders, and sees only its own processes.
The job comes on stdin, not on the command line: the runner's row in procLog (`python world_worker.py`) must be the same in every configuration, and
the command line must name no pod word (`test_world.isolation_problem` checks both). The result (or the error) is written as a pickle to the path
named in the job; the exit code is 0 whenever that file was written.
"""
import ctypes
import json
import os
import pickle
import sys
import traceback
from pathlib import Path


def main():
  # a name of its own (PR_SET_NAME): a child sampled between fork and exec has its parent's name and command line, and proclogd keeps a command line until the
  # name changes, so with the name `python` a python helper would be logged as `python world_worker.py` for the whole run
  ctypes.CDLL(None).prctl(15, b"world_worker", 0, 0, 0)
  job = json.load(sys.stdin)
  os.dup2(os.open(os.devnull, os.O_RDONLY), 0)         # the world's processes inherit stdin: a terminal or an exhausted pipe must not be what they see
  out = Path(job["out"])
  try:
    from openpilot.starpilot.sidepod.tests.isolation import test_world
    res = test_world.run_world(Path(job["tmp"]), job["name"], job.get("prebuilt"), plant=job.get("plant"))
    payload = {"result": dict(vars(res))}
  except BaseException as e:  # noqa: BLE001
    payload = {"error": f"{type(e).__name__}: {e}", "trace": traceback.format_exc()}
  part = out.with_suffix(".part")
  with open(part, "wb") as f:
    pickle.dump(payload, f, protocol=pickle.HIGHEST_PROTOCOL)
  os.replace(part, out)


if __name__ == "__main__":
  main()
