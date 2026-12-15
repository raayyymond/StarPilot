"""The supervisor classifier of procwatch.py, apart so that a test can call it with synthetic samples (no /proc)."""


def is_supervisor(pid: int, start: int, ppid: int, state: str, sups: dict, cache: dict, read_cmd) -> bool:
  """`read_cmd(pid)` -> True when the command line names `sidepod.supervisor` (OSError -> the process is gone).
  A process whose parent is already a known supervisor instance is never one itself: sampled between its fork and its exec it still shows the
  PARENT's command line, and caching that would make every such child its own supervisor (a second root of the tree)."""
  if ppid in sups:
    return False
  key = (pid, start)
  if key not in cache:
    if state == "Z":
      return False                              # a zombie has no command line: it is decided by its parent chain like any other row
    try:
      cache[key] = bool(read_cmd(pid))
    except OSError:
      return False
  return cache[key]
