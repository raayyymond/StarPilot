"""Runs the worlds of one pytest session side by side (test_world.py: pods / nopod / branch / nofilter / missing).

Each world is a `world_worker.py` in its own PID namespace with its own /tmp/launch_log (see there), so nothing is shared between them; the session only waits for
the result it needs. The configurations are exactly the five fixtures of the serial version, with the same World arguments; what a test sees is the same `Result`.

  - Which worlds: `wanted(items)` reads the fixtures of the collected tests, so `-k` selections and the mutation gate (which maps one or two tests to a mutation) start only the worlds they use.
  - How many at once, machine-wide: at most `MAX_STACKS` (6) worlds run at any moment on the machine, whoever started them (a flock slot each), and a world is not started while less
    than `MIN_FREE_GB` + `PER_STACK_GB` of memory is available.
  - `SIDEPOD_WORLD_SERIAL=1`: one world at a time, started when its first test asks for it (the old order of the serial version).
  - `SIDEPOD_WORLD_PLANT=<name>`: the worker of that configuration writes pod tokens into a stock path of its own sandbox before it scans (the cross-talk check: only that configuration may show them).
"""
import ctypes
import fcntl
import json
import os
import pickle
import shutil
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

MAX_STACKS = 6
MIN_FREE_GB = 10
PER_STACK_GB = 2
SLOT_DIR = Path("/tmp/sidepod_world_slots")
HERE = Path(__file__).parent
WORLD_TIMEOUT_S = 1500

# The two failures of a world in which podlogd may not write (world.py raises them): they come from the machine (above all a full disk), not from the code under
# test, so the mutation gate counts them as a gate error, never as a caught mutation.
NO_GRANT_FAILURE = "SETUP: podlogd gave no write permission"
STALE_GRANT_FAILURE = "podlogd's write permission went stale during the run"

#     name: World arguments (the session fixtures of test_world.py)
CONFIGS: dict[str, dict] = {
  "pods": dict(pods=True),
  "nopod": dict(pods=False),
  "branch": dict(pods=True, branch="sidepod", origin="github.com/x/sp-sidepod", words=True),
  "nofilter": dict(pods=True, nofilter=True),
  "missing": dict(pods=False, missing=True),
  "grey": dict(pods=True, grey=True),
}


def wanted(items) -> list[str]:
  """The configurations that the collected tests ask for, through their `w_<name>` fixtures or the `w_<name>` strings of a parametrization."""
  names: set[str] = set()
  for item in items:
    candidates = list(getattr(item, "fixturenames", ()))
    callspec = getattr(item, "callspec", None)
    if callspec is not None:
      candidates += [v for v in callspec.params.values() if isinstance(v, str)]
    names |= {c[2:] for c in candidates if c.startswith("w_") and c[2:] in CONFIGS}
  return [n for n in CONFIGS if n in names]


def _mem_available_gb() -> float:
  for line in open("/proc/meminfo"):
    if line.startswith("MemAvailable:"):
      return int(line.split()[1]) / 1048576
  return 1e9


def _acquire_slot(deadline: float):
  """-> an open, flock-ed slot file (closing it releases the slot). Waits, polling, until one of MAX_STACKS is free and the memory is there."""
  SLOT_DIR.mkdir(exist_ok=True)
  try:
    SLOT_DIR.chmod(0o777)
  except OSError:
    pass
  while True:
    if _mem_available_gb() >= MIN_FREE_GB + PER_STACK_GB:
      for i in range(MAX_STACKS):
        f = open(SLOT_DIR / f"slot{i}", "a+")
        try:
          fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
          return f
        except OSError:
          f.close()
    if time.monotonic() > deadline:
      raise TimeoutError("no free world slot / not enough free memory within the time limit")
    time.sleep(0.5)


def _die_with_parent():
  ctypes.CDLL(None, use_errno=True).prctl(1, signal.SIGKILL)      # PR_SET_PDEATHSIG: a world must not outlive the session that started it


def _python() -> str:
  """A bare `python` when the PATH has it (the runner's command line must carry no path of the pod tree: `run_world.sh` rule), else this interpreter."""
  found = shutil.which("python")
  return "python" if found and os.path.realpath(found) == os.path.realpath(sys.executable) else sys.executable


def namespace_argv(launch_log: Path, command: list[str]) -> list[str]:
  """`command` as PID 1 of a PID namespace of its own (own /proc), in a mount namespace in which /tmp/launch_log (the fixed path the bootlog binary reads) is `launch_log`.
  --kill-child: the namespace dies with unshare (and unshare with the session: _die_with_parent)."""
  return ["unshare", "--user", "--map-root-user", "--pid", "--fork", "--kill-child", "--mount-proc",
          "bash", "-c", 'touch /tmp/launch_log; mount --bind "$1" /tmp/launch_log && shift && exec "$@"', "_", str(launch_log), *command]


class Handle:
  def __init__(self, name: str, tmp: Path):
    self.name, self.tmp = name, tmp
    self.out = tmp / "result.pickle"
    self.log = tmp / "worker.log"
    self.proc: subprocess.Popen | None = None
    self.slot = None
    self.payload: dict | None = None
    self.t_start = 0.0


class WorldPool:
  def __init__(self, base: Path):
    self.base = Path(base)
    self.handles: dict[str, Handle] = {}
    self.prebuilt: dict | None = None
    self.serial = os.environ.get("SIDEPOD_WORLD_SERIAL") == "1"
    self.plant = os.environ.get("SIDEPOD_WORLD_PLANT", "")
    self.start_error = ""                 # why the worlds could not be started (a build failed ...): reported by the tests that need a world, never as a collection error

  # ---------------------------------------------------------------------------------------------------------------- start
  def _prebuild(self, pods: bool):
    """Every host binary the asked worlds need, built here once (scons is not run by two worlds at a time in one tree)."""
    if self.prebuilt is None or (pods and "fakepod" not in self.prebuilt):
      from openpilot.starpilot.sidepod.tests.isolation import world
      self.prebuilt = world.prebuild(pods)

  def start(self, names):
    """Start the workers of `names` (all at once unless serial)."""
    if self.serial:
      return
    todo = [n for n in names if n not in self.handles]
    try:
      if todo:
        self._prebuild(any(CONFIGS[n]["pods"] for n in todo))
      for name in todo:
        self._spawn(name)
    except Exception as e:  # noqa: BLE001  (a failed build of a host binary is what the world tests report, as the serial version did when its fixture failed)
      self.start_error = f"{type(e).__name__}: {e}"

  def _spawn(self, name: str) -> Handle:
    self._prebuild(CONFIGS[name]["pods"])
    tmp = self.base / f"world_{name}"
    shutil.rmtree(tmp, ignore_errors=True)
    tmp.mkdir(parents=True)
    h = Handle(name, tmp)
    h.slot = _acquire_slot(time.monotonic() + WORLD_TIMEOUT_S)
    (tmp / "world").mkdir()                          # the sandbox of the world (what `pytest`'s tmp folder was)
    job = {"name": name, "tmp": str(tmp / "world"), "out": str(h.out), "prebuilt": self.prebuilt, "plant": self.plant}
    launch_log = tmp / "launch_log"
    launch_log.write_bytes(b"")
    argv = namespace_argv(launch_log, [_python(), "world_worker.py"])
    h.t_start = time.monotonic()
    h.proc = subprocess.Popen(argv, cwd=HERE, stdin=subprocess.PIPE, stdout=open(h.log, "wb"), stderr=subprocess.STDOUT, preexec_fn=_die_with_parent)
    h.proc.stdin.write(json.dumps(job).encode())
    h.proc.stdin.close()
    self.handles[name] = h
    threading.Thread(target=self._release_when_done, args=(h,), daemon=True).start()
    return h

  @staticmethod
  def _release_when_done(h: Handle):
    h.proc.wait()
    if h.slot is not None:
      h.slot.close()
      h.slot = None

  # ------------------------------------------------------------------------------------------------------------------ get
  def get(self, name: str) -> dict:
    """-> the Result fields of the world, or raises AssertionError with the worker's own error text."""
    if self.start_error and name not in self.handles:
      raise AssertionError(f"world {name!r} could not be started: {self.start_error}")
    try:
      h = self.handles.get(name) or self._spawn(name)
    except Exception as e:  # noqa: BLE001
      raise AssertionError(f"world {name!r} could not be started: {type(e).__name__}: {e}") from None
    if h.payload is None:
      try:
        h.proc.wait(max(1.0, WORLD_TIMEOUT_S - (time.monotonic() - h.t_start)))
      except subprocess.TimeoutExpired:
        h.proc.kill()
        h.proc.wait()
        raise AssertionError(f"world {name!r}: no result within {WORLD_TIMEOUT_S} s; end of its log:\n{self._tail(h)}") from None
      if not h.out.exists():
        raise AssertionError(f"world {name!r}: the worker exited with code {h.proc.returncode} without a result; end of its log:\n{self._tail(h)}")
      with open(h.out, "rb") as f:
        h.payload = pickle.load(f)
    if "error" in h.payload:
      raise AssertionError(f"world {name!r} failed: {h.payload['error']}\n{h.payload['trace']}\nend of its log:\n{self._tail(h)}")
    return h.payload["result"]

  @staticmethod
  def _tail(h: Handle, n: int = 3000) -> str:
    try:
      return h.log.read_bytes()[-n:].decode(errors="replace")
    except OSError:
      return "<no log>"

  def shutdown(self):
    for h in self.handles.values():
      if h.proc is not None and h.proc.poll() is None:
        h.proc.kill()
    for h in self.handles.values():
      if h.proc is not None:
        h.proc.wait()


_POOL: WorldPool | None = None


def session_pool(config) -> WorldPool:
  """The one pool of this pytest session (made at collection time by conftest.py, or here at the first fixture)."""
  global _POOL
  if _POOL is None:
    factory = getattr(config, "_tmp_path_factory", None)
    base = factory.getbasetemp() if factory is not None else Path(__import__("tempfile").mkdtemp(prefix="worlds-"))
    _POOL = WorldPool(base)
  return _POOL


def shutdown_session_pool():
  global _POOL
  if _POOL is not None:
    _POOL.shutdown()
    _POOL = None
