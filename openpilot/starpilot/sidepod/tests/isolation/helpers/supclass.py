"""The supervisor classifier of procwatch.py, apart so that a test can call it with synthetic samples (no /proc)."""


def names_supervisor(pid: int, proc: str = "/proc") -> bool:
  """True when the command line names `sidepod.supervisor`. An empty command line (the process is inside execve) raises OSError, so that
  is_supervisor() caches no verdict and reads it again at the next sample."""
  with open(f"{proc}/{pid}/cmdline", "rb") as f:
    cmd = f.read()
  if not cmd:
    raise OSError(f"pid {pid}: no command line yet")
  return b"sidepod.supervisor" in cmd


def is_supervisor(pid: int, start: int, ppid: int, state: str, sups: dict, cache: dict, read_cmd, same_as_parent=None) -> bool:
  """`read_cmd(pid)` -> True when the command line names `sidepod.supervisor` (OSError -> gone, or no command line yet).
  A process whose parent is already a known supervisor instance is never one itself: sampled between its fork and its exec it still shows the
  PARENT's command line, and caching that would make every such child its own supervisor (a second root of the tree)."""
  if ppid in sups:
    return False
  key = (pid, start)
  if same_as_parent is not None and key not in cache and same_as_parent(pid, ppid):
    return False                                # the command line is the PARENT's: a fork not yet exec'd. No verdict is stored; it is read again at the next sample
  if key not in cache:
    if state == "Z":
      return False                              # a zombie has no command line: it is decided by its parent chain like any other row
    try:
      cache[key] = bool(read_cmd(pid))
    except OSError:
      return False
  return cache[key]
