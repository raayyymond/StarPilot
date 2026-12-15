"""Does this host allow an unprivileged PID namespace (`unshare --user --map-root-user --pid --fork --mount-proc`)?

The world tests and the orphan-reaping test run inside one (run_world.sh).  The comma 4's kernel refuses it ("unshare: ... Invalid argument"), so there
those tests SKIP with the reason below instead of erroring; on a PC where it works they still run and still fail loudly if started outside a namespace.
The probe runs once per session.  The PRODUCT's `supervisor.reap_orphans` does not use namespaces (it walks /proc/<pid>/stat for parent pid 1 and the
marker): only these tests do.
"""
import functools
import subprocess


UNSHARE = ["unshare", "--user", "--map-root-user", "--pid", "--fork", "--mount-proc"]


@functools.lru_cache(maxsize=1)
def unprivileged_pid_namespace() -> str | None:
  """None when a fresh PID namespace can be made; else the reason it cannot."""
  try:
    r = subprocess.run([*UNSHARE, "true"], capture_output=True, text=True, timeout=30)
  except FileNotFoundError:
    return "no `unshare` binary on this host"
  except subprocess.TimeoutExpired:
    return "`unshare` timed out"
  if r.returncode != 0:
    return f"`unshare --user --map-root-user --pid --fork --mount-proc` fails here: {(r.stderr or r.stdout).strip()[-200:]}"
  return None


def require_pid_namespaces():
  reason = unprivileged_pid_namespace()
  if reason:
    from openpilot.starpilot.sidepod.tests.strict import skip_missing_tool
    skip_missing_tool(f"needs unprivileged PID namespaces: {reason}")
