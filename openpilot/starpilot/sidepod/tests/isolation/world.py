"""The world of the upload-isolation proof (design 8.3): a sandbox in which the real sinks run, with and without a pod attached.

Real, as processes with the real code: the manager main loop (`manager_thread`; heavy stock processes are in BLOCK), logmessaged, loggerd
(host build, cached), proclogd, tombstoned.main (apport directory in the sandbox), `sentry.capture_exception` with a recording fake in place
of the SDK, the bootlog binary (journalctl shim, PSTORE_PATH), `get_usb_state` / `set_usb_state` over a fake sysfs tree, Params, the
uploader's `list_upload_files` and every athenad method. Pod side: the pod supervisor started by the manager's hook with the real podlinkd,
podlogd and podtrackd against two fakepods; a stand-in pod process (SIDEPOD_PROC=1) that logs at every level and prints; a publisher of the
pod service no daemon publishes. Stock side: STOCKCANARY_* in every stock channel.
"""
import json
import os
import re
import signal
import shutil
import subprocess
import sys
import time
from pathlib import Path

from openpilot.common.basedir import BASEDIR
from openpilot.common.hardware.hw import Paths
from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.starpilot.sidepod.tests.isolation import hostbin
from openpilot.starpilot.sidepod.tests.isolation.stockroot import make_stock_root
from openpilot.starpilot.sidepod.tests.isolation.tokens import SERIALS, STOCK_CANARY, USB_PRODUCT, USB_VENDOR, VALUE_MARK
from openpilot.starpilot.sidepod.tests.isolation.worldpool import NO_GRANT_FAILURE, STALE_GRANT_FAILURE

class DirtyTree(AssertionError):
    pass


# Tracked BUILD PRODUCTS that the host build of `./dev` overwrites in the runtime copy (the committed device .so / .a / .o files): the only dirty paths accepted.
BUILD_PRODUCT = re.compile(r"\.(so(\.\d+)*|a|o)$")


# The one tracked native executable (no extension) that the host build of `./dev` removes from the runtime copy (seen: `D openpilot/tools/replay/replay`).
BUILD_PRODUCT_PATHS = frozenset({"openpilot/tools/replay/replay"})


def is_build_product(path: str) -> bool:
    return BUILD_PRODUCT.search(path) is not None or path in BUILD_PRODUCT_PATHS


def dirty_tracked_entries(repo=BASEDIR) -> list[tuple[str, str]]:
    """(two-letter status, path) of every tracked file of `repo` that differs from the index or HEAD (untracked files left out).
    `--no-renames`: a staged rename `uploader.py -> x.so` is reported as a deletion of uploader.py plus an addition of x.so, so the stock file cannot hide behind the build-product name of its new path."""
    r = subprocess.run(["git", "-C", str(repo), "status", "--porcelain", "--no-renames", "--untracked-files=no"], capture_output=True, text=True)
    if r.returncode != 0:
        raise DirtyTree(f"git status failed in {repo}: {r.stderr.strip()}")
    return [(ln[:2], ln[3:]) for ln in r.stdout.splitlines() if ln.strip()]


def dirty_tracked_files(repo=BASEDIR) -> list[str]:
    """tracked files of `repo` whose content differs from the index or HEAD (`git status --porcelain --no-renames`, untracked files left out)"""
    return [p for _, p in dirty_tracked_entries(repo)]


def is_accepted_dirty(status: str, path: str) -> bool:
    """A dirty path the world accepts: a tracked build product by name, or the replay binary only when it is DELETED."""
    if path in BUILD_PRODUCT_PATHS:
        return "D" in status
    return BUILD_PRODUCT.search(path) is not None


def source_worktree(repo=BASEDIR) -> Path | None:
    """The checkout that the `./dev` runtime copy `repo` was synced from (`<root>/.host_runtime/<system>-<machine>/<bucket>/worktree`, tools/host_runtime.py),
    or None when `repo` is not such a copy (a plain checkout: the tests were started there directly)."""
    p = Path(repo).resolve()
    if p.name == "worktree" and len(p.parents) > 3 and p.parents[2].name == ".host_runtime" and (p.parents[3] / ".git").exists():
        return p.parents[3]
    return None


# The tracked GENERATED files that the host build of a `./dev` runtime copy rewrites (absolute paths of the build in them): with the build products, the only
# dirty paths a runtime copy may carry.  A fixed list, not a pattern: any other path (above all a stock sink) edited in the copy is refused.
GENERATED_PATHS = frozenset({
  "openpilot/selfdrive/controls/lib/longitudinal_mpc_lib/acados_ocp_long.json",
  "openpilot/selfdrive/controls/lib/longitudinal_mpc_lib/c_generated_code/Makefile",
  "openpilot/selfdrive/controls/lib/longitudinal_mpc_lib/c_generated_code/acados_ocp_solver_pyx.c",
  "openpilot/selfdrive/locationd/models/generated/car.cpp",
  "openpilot/selfdrive/locationd/models/generated/car.h",
  "openpilot/selfdrive/locationd/models/generated/pose.cpp",
  "openpilot/selfdrive/locationd/models/generated/pose.h",
})


def untracked_files(repo) -> list[str]:
  """Files of `repo` that are neither tracked nor ignored.  `./dev` copies them into the runtime copy (tools/host_runtime.py source_paths: ls-files --others --exclude-standard)."""
  r = subprocess.run(["git", "-C", str(repo), "ls-files", "--others", "--exclude-standard"], capture_output=True, text=True)
  if r.returncode != 0:
    raise DirtyTree(f"git ls-files failed in {repo}: {r.stderr.strip()}")
  return [ln for ln in r.stdout.splitlines() if ln.strip()]


def _head(repo) -> str:
  r = subprocess.run(["git", "-C", str(repo), "rev-parse", "HEAD"], capture_output=True, text=True)
  return r.stdout.strip() if r.returncode == 0 else ""


def _refuse_untracked(repo, files):
  shown = "\n  ".join(files[:12]) + (f"\n  ... and {len(files) - 12} more" if len(files) > 12 else "")
  raise DirtyTree(f"{repo} has {len(files)} untracked, not ignored file(s); `./dev` copies them into the runtime copy, where a sitecustomize.py or conftest.py would run unseen by this check:\n  {shown}\n"
                  "commit, delete or ignore them and run again")


def _refuse(repo, dirty: list[str], what: str) -> None:
    shown = "\n  ".join(dirty[:12]) + (f"\n  ... and {len(dirty) - 12} more" if len(dirty) > 12 else "")
    raise DirtyTree(f"{what} {repo} has {len(dirty)} uncommitted tracked file(s); the manager of the world would print their paths into the boot log:\n  {shown}\n"
                    "commit or stash them (or run the world from a clean checkout) and run again")


def assert_clean_tree(repo=BASEDIR) -> None:
    """The world runs the stock manager in the REAL work tree (cwd = BASEDIR), and the manager's start (`get_build_metadata` -> `common/version.py is_dirty`)
    runs `git update-index --refresh`, which prints `<path>: needs update` for every tracked file that was edited and not committed; that text goes to the
    manager's terminal, the launch log and the boot log, which is an UPLOADED channel.  So with an uncommitted edit of a file whose path carries a pod word
    every world fails the boot-log scan for a reason that is the work tree's, not the code's; and an uncommitted edit of any other file means the world
    certifies code that is not committed.  Both are refused here, with the paths.  `SIDEPOD_WORLD_DIRTY_OK=1` is set by the mutation gate, which edits tracked files on purpose, one at a time.

    Two cases.  (1) `./dev` runs the world in a runtime COPY of the checkout (index = the checkout's HEAD).  The build of that copy rewrites tracked GENERATED files in
    it (acados_ocp_long.json and the c_generated_code Makefile and .c with absolute paths, the locationd car / pose sources, the committed device .so / .a / .o files), so the
    copy is never clean and its own `git status` says nothing about the code under test.  What is under test is the CHECKOUT the copy was synced from: it must have no
    uncommitted tracked file at all (no exemption, no name list) and no untracked, non-ignored file (`./dev` copies those into the copy); the copy must be at the checkout's HEAD;
    and the copy's own dirty paths may only be build products and the fixed GENERATED_PATHS list, whatever the path says.  (2) Tests started in a plain checkout: every dirty tracked file is refused except a tracked
    build product by name (.so, .so.*, .a, .o), as before."""
    if os.environ.get("SIDEPOD_WORLD_DIRTY_OK") == "1":
        return
    source = source_worktree(repo)
    if source is not None:
        dirty_source = dirty_tracked_files(source)
        if dirty_source:
            _refuse(source, dirty_source, "the checkout this runtime copy was synced from,")
        extra = untracked_files(source)
        if extra:
            _refuse_untracked(source, extra)
        if _head(repo) != _head(source):
            raise DirtyTree(f"the runtime copy {repo} is at {_head(repo) or '?'} but the checkout {source} is at {_head(source) or '?'}: the copy does not hold the code that is committed; run `./dev` again to sync it")
        # Only the build's own output may differ in the copy: build products and the fixed list of generated files.  Any other path (a stock sink edited only in the
        # copy, pod-named or not) is code that is not committed.
        other = [p for s, p in dirty_tracked_entries(repo) if not is_accepted_dirty(s, p) and p not in GENERATED_PATHS]
        if other:
            _refuse(repo, other, "the runtime copy")
        return
    # Every dirty tracked file is refused except a tracked build product (.so, .so.*, .a, .o): `./dev` restores the committed device libraries on every
    # sync and its host build overwrites them, so those paths are not the code under test.
    # Any other dirty file (above all the stock upload and log sinks the proof is about: uploader.py, athenad.py, loggerd, swaglog, log.capnp,
    # services.py), pod-named or not, means the world would certify code that is not committed.
    dirty = [p for s, p in dirty_tracked_entries(repo) if not is_accepted_dirty(s, p)]
    if dirty:
        _refuse(repo, dirty, "the work tree")
    extra = untracked_files(repo)
    if extra:
        _refuse_untracked(repo, extra)


HELPERS = Path(__file__).parent / "helpers"
SEG_S = 2
POD_KEYS = ("SidePodPreferences", "SidePodCalibration", "SidePodCalibrationReset", "SidePodMountOverride", "SidePodImuOnlyZones")
KEEP = ("logmessaged", "proclogd")                       # stock processes the manager really runs; everything else is in BLOCK (loggerd: see run())

USB_TREE = {                                             # name: (vendor, product, manufacturer, product string, serial, is pod)
  "1-1": (0x2109, 0x2817, "VIA Labs, Inc.", "USB2.0 Hub", "", False),
  "1-1.2": (USB_VENDOR, USB_PRODUCT, "pppilot", "pppilot side pod", SERIALS[0], True),
  "1-1.3": (USB_VENDOR, USB_PRODUCT, "pppilot", "pppilot side pod", SERIALS[1], True),
  "1-1.4": (0xBBAA, 0xDDCC, "comma.ai", "panda", "4a0036000c51303136383232", False),
  "1-1.5": (0xADD1, 0x0001, "comma.ai", "STOCKCANARY_usb", "", False),     # a chestnut (stock USB device)
}

APPORT = """ProblemType: Crash
Architecture: arm64
Date: Sun Dec 13 01:00:00 2026
ExecutablePath: {exe}
ProcCmdline: {cmd}
ProcMaps: {maps}
Signal: 11
CoreDump: base64
 H4sIAAAAAAAA/wMAAAAAAAAAAAA=
"""
APPORT_REPORTS = {                                       # file name -> (exe, cmdline, maps, is pod)
  "_data_openpilot_openpilot_starpilot_sidepod_podlinkd_podlinkd.1000.crash":
    ("/data/openpilot/openpilot/starpilot/sidepod/podlinkd/podlinkd", "./podlinkd --log-root /data/media/0/podlog",
     "aaaad0000000-aaaad0040000 r-xp /data/openpilot/openpilot/starpilot/sidepod/podlinkd/podlinkd", True),
  "_usr_bin_python3.12.1000.crash":
    ("/usr/bin/python3.12", "python3 -m openpilot.starpilot.sidepod.podtrackd", "ffff00000000-ffff00100000 r-xp /usr/bin/python3.12", True),
  "_data_openpilot_openpilot_system_loggerd_loggerd.1000.crash":
    ("/data/openpilot/openpilot/system/loggerd/loggerd", f"./loggerd {STOCK_CANARY}tombstone",
     "aaaad0000000-aaaad0040000 r-xp /data/openpilot/openpilot/system/loggerd/loggerd", False),
}


def grey_folder() -> Path:
  """The memory folder of the small grey pictures for this world's prefix."""
  return Path("/dev/shm/sidepod_grey_" + os.environ["OPENPILOT_PREFIX"])


def outline_folder() -> Path:
  """The memory folder of the outline learner that runs on the pod, for this world's prefix."""
  return Path("/dev/shm/sidepod_outline_" + os.environ["OPENPILOT_PREFIX"])


def other_writers() -> list[str]:
  """The processes that run the real outline learner (podoutlined). The stand-in learner is the only writer of request files in a world: two would
  share a temporary name and remove each other's requests. The supervisor FORKS its Python children, so the real one shows the supervisor's command
  line and never its own name: it is the one direct child of a supervisor that made itself nicer than its parent (podoutlined.main: os.nice(19)).
  Positive control with the real process: test_supervisor.py, test_the_real_learner_starts_with_its_switch_and_the_world_check_sees_it."""
  found = []
  for p in Path("/proc").iterdir():
    if not p.name.isdigit():
      continue
    try:
      line = (p / "cmdline").read_bytes().replace(b"\0", b" ").decode(errors="replace")
    except OSError:
      continue
    if "podoutlined" in line or "sidepod.supervisor" in line and forked_learner(int(p.name)):
      found.append(line.strip())
  return found


def forked_learner(pid: int) -> bool:
  """True for a direct child of a supervisor that runs at a higher nice value than that supervisor (a child of one of its children is none:
  the shadow tracker's process is nicer than its parent too)."""
  def stat(p):
    return Path(f"/proc/{p}/stat").read_text().rpartition(")")[2].split()

  def supervisor(p):
    return b"sidepod.supervisor" in Path(f"/proc/{p}/cmdline").read_bytes()

  try:
    parent = int(stat(pid)[1])
    above = int(stat(parent)[1])
    return supervisor(parent) and not (above > 0 and supervisor(above)) and int(stat(pid)[16]) > int(stat(parent)[16])
  except (OSError, ValueError, IndexError):
    return False                                      # gone


def hold_learner(tmp: Path) -> dict[str, str]:
  """-> the environment in which the supervisor's learner slot runs an idle stand-in (helpers/hold_learner.py) instead of the real learner."""
  shim = tmp / "shim"
  shim.mkdir(exist_ok=True)
  (shim / "sitecustomize.py").write_text((HELPERS / "hold_learner.py").read_text())
  return {"PYTHONPATH": f"{shim}{os.pathsep}{os.environ.get('PYTHONPATH', '')}"}


def held_learner(tmp: Path) -> bool:
  """True while the idle stand-in sits in the supervisor's learner slot."""
  mark = tmp / "shim" / "learner_held"
  return mark.exists() and os.path.exists(f"/proc/{mark.read_text()}")


def learner_starts(tmp: Path) -> list[str]:
  """Every start of the idle stand-in and the signal that ended it, in order (helpers/hold_learner.py)."""
  notes = tmp / "shim" / "learner_starts"
  return notes.read_text().splitlines() if notes.exists() else []


def prebuild(pods: bool) -> dict:
  """Every host binary the worlds of this session need, built once, in this tree, before any world starts (the same builds `World.run` does when it is not given
  `prebuilt`): worlds that run side by side would otherwise run scons in the same tree at the same time. -> the paths, as strings (they travel to a worker as JSON)."""
  out: dict = {"bins": {k: str(v) for k, v in hostbin.loggerd_binaries(("loggerd", "bootlog")).items()}}
  if pods:
    hostbin.podlinkd_binary()
    out["fakepod"], out["cpp_canary"] = str(hostbin.fakepod_binary()), str(hostbin.cpp_canary_binary())
  return out


def shows_itself(pid: int) -> bool:
  """False while a child of this process is still between fork and the end of its exec (Popen may return a moment earlier): it shows this process's name or no
  command line yet. A process that has ended shows its own name and never gets a command line."""
  try:
    comm, stat = Path(f"/proc/{pid}/comm").read_text(), Path(f"/proc/{pid}/stat").read_text()
    return comm != Path("/proc/self/comm").read_text() and (stat.rpartition(")")[2].split()[0] in "ZX" or bool(Path(f"/proc/{pid}/cmdline").read_bytes()))
  except OSError:
    return True                                       # gone


POD_LOG_GRANT_TIMEOUT_S = 120.0      # podlogd decides the permission in its first step, right after it binds the pod log socket
POD_LOG_GRANT_MAX_PASSES = 15        # podlogd renews the permission every RETENTION_S; this many missed renewals means it is gone (generous for a loaded machine)


def pod_log_disk_cause(free: int, total: int) -> str:
  """What the disk has to do with a missing write permission, judged with podlogd's own floor and constants (the space condition of PodLog.retention)."""
  from openpilot.starpilot.sidepod.podlog import podlogd
  floor = max(podlogd.MIN_FREE_BYTES + podlogd.OVERSHOOT_BYTES, podlogd.yield_floor(total))
  gib = lambda b: f"{b / 2**30:.1f} GiB"  # noqa: E731
  if free < floor:
    return f"the disk is too full: free space {gib(free)} is below podlogd's floor {gib(floor)}"
  return f"free space {gib(free)} is above podlogd's floor {gib(floor)}, so the disk is not the cause"


class World:
  """pods: a pod is attached and the pod stack is configured; branch / origin: the build identity; missing: the pod package cannot be imported;
  words: stock log lines that contain pod words (C-BRANCH)."""

  def __init__(self, tmp: Path, *, pods: bool, branch: str = "release-stock", origin: str = "github.com/x/stock-fork", block_lane_change: bool = False,
               missing: bool = False, words: bool = False, nofilter: bool = False, duration: float = 3 * SEG_S + 2, live_hook=None, prebuilt: dict | None = None,
               grey: bool = False):
    self.live_hook = live_hook
    self.prebuilt = prebuilt                  # paths of the host binaries built beforehand by `prebuild` (worlds that run side by side must not build in one tree at once)
    duration += float(os.environ.get("SIDEPOD_WORLD_EXTRA_S", "0"))        # the proof that the result does not depend on the number of samples lengthens the steady phase
    self.tmp, self.pods, self.branch, self.origin = Path(tmp), pods, branch, origin
    self.block_lane_change, self.missing, self.words, self.duration = block_lane_change, missing, words, duration
    self.nofilter = nofilter
    self.grey_on = grey                       # the outline learner's switch is on and a stand-in learner asks for pictures
    self.grey: dict = {}                      # what became of grey pictures (grey_snapshot)
    self.procs: list[subprocess.Popen] = []
    self.terminal = b""
    self.sdk_records: dict[str, str] = {}
    self.athena: dict[str, object] = {}
    self.tombstone_expected = 0
    self.ps_snapshot = ""
    self.t_sigterm_ns = 0
    self.t_steady_ns = 0
    self.route = ""
    self.t_mark0 = time.monotonic()

  # ------------------------------------------------------------------------------------------------------------ environment
  def __enter__(self):
    assert_clean_tree()
    self.prefix = OpenpilotPrefix()
    self.prefix.__enter__()
    self.saved_env = dict(os.environ)
    os.environ["PARAMS_ROOT"] = str(self.tmp / "params")
    os.environ["LOG_ROOT"] = str(self.tmp / "realdata")
    os.environ["LOGGERD_SEGMENT_LENGTH"] = str(SEG_S)
    os.environ["GIT_BRANCH"], os.environ["GIT_ORIGIN"] = self.branch, self.origin
    os.environ["LOGPRINT"] = "debug"
    os.environ.pop("LOGGERD_TEST", None)
    if self.pods:
      os.environ["SIDEPOD_LINK_TRANSPORT"] = ",".join(f"unix:{self.tmp}/pod{i}" for i in range(2))     # test hook of the supervisor (no pod on a PC)
    if self.missing:
      shim = self.tmp / "shim"
      shim.mkdir(exist_ok=True)
      (shim / "sitecustomize.py").write_text((HELPERS / "block_import.py").read_text())
      os.environ["PYTHONPATH"] = f"{shim}{os.pathsep}{os.environ.get('PYTHONPATH', '')}"
    if self.nofilter:
      shim = self.tmp / "shim"
      shim.mkdir(exist_ok=True)
      (shim / "sitecustomize.py").write_text((HELPERS / "no_proc_filter.py").read_text())
      os.environ["PYTHONPATH"] = f"{shim}{os.pathsep}{os.environ.get('PYTHONPATH', '')}"
    if self.grey_on:
      os.environ.update(hold_learner(self.tmp))         # the real learner has the same switch: exactly one of the two may write request files
    for d in ("params", "realdata", "sysfs", "apport"):
      (self.tmp / d).mkdir(parents=True, exist_ok=True)
    # pinned explicitly, inside this world's own home: the test session's guard (podlog_session.py) sets POD_LOG_ROOT to a temp folder for the whole run, and
    # the pods of this world inherit the environment; the scans below read exactly this folder (restored with the rest of the environment on exit).
    # Its name is NOT `podlog`: the stock manager logs its environment, and `/podlog` is a forbidden token in anything uploadable.
    self.log_root, self.pod_root = Paths.log_root(), str(Path(Paths.comma_home()) / "media" / "0" / "world_pod_tree")
    os.environ["POD_LOG_ROOT"] = self.pod_root
    return self

  def __exit__(self, *exc):
    self.stop_all()
    shutil.rmtree(grey_folder(), ignore_errors=True)     # this world's own prefix folder
    shutil.rmtree(outline_folder(), ignore_errors=True)
    os.environ.clear()
    os.environ.update(self.saved_env)
    self.prefix.__exit__(*exc)
    return False

  def popen(self, argv, *, env=None, out=None, **kw) -> subprocess.Popen:
    e = {k: v for k, v in {**os.environ, **(env or {})}.items() if k not in ("PYTEST_CURRENT_TEST", "FAST_CWD")}      # the manager logs its environment: no test path in it
    f = open(out, "wb") if out else subprocess.DEVNULL
    kw.setdefault("cwd", BASEDIR)
    e["PWD"] = str(kw["cwd"])                 # the shell that started pytest may stand inside the tests folder (the pod package): children get the stock folder
    e.pop("OLDPWD", None)
    p = subprocess.Popen(argv, env=e, stdout=f, stderr=subprocess.STDOUT, **kw)
    self.procs.append(p)
    return p

  def helper(self, name, *args, env=None, out=None):
    return self.popen([sys.executable, str(self.helpers_dir() / name), *args], env=env, out=out or (self.tmp / f"{name}.out"))

  def helpers_dir(self) -> Path:
    """Helpers run from a stock-looking path: their log lines carry their file name, and the tests dir is inside the pod package."""
    hd = self.tmp / "helpers"
    if not hd.exists():
      shutil.copytree(HELPERS, hd, ignore=shutil.ignore_patterns("__pycache__"))
    return hd

  def stop_all(self):
    for p in reversed(self.procs):
      if p.poll() is None:
        p.send_signal(signal.SIGTERM)
    for p in self.procs:
      try:
        p.wait(20)
      except subprocess.TimeoutExpired:
        p.kill()
    self.procs = []

  # --------------------------------------------------------------------------------------------------------------- sandbox
  def make_sysfs(self):
    for name, (vid, pid, mfr, product, serial, is_pod) in USB_TREE.items():
      if is_pod and not self.pods:
        continue
      d = self.tmp / "sysfs" / name
      d.mkdir(parents=True, exist_ok=True)
      for fn, val in (("idVendor", f"{vid:04x}"), ("idProduct", f"{pid:04x}"), ("manufacturer", mfr), ("product", product), ("serial", serial),
                      ("busnum", "1"), ("devnum", str(len(list((self.tmp / 'sysfs').iterdir())))), ("speed", "480")):
        (d / fn).write_text(val + "\n")

  def make_params(self):
    p = Params()
    p.put("GitBranch", self.branch, block=True)
    p.put("GitRemote", self.origin, block=True)
    p.put("GitCommit", "0123456789abcdef0123456789abcdef01234567", block=True)
    p.put("GitCommitDate", f"{STOCK_CANARY}param", block=True)             # a stock Param value in initData
    p.put("DongleId", "0000000000000000", block=True)
    if self.pods:
      prefs = {"version": 1, "enabled": True, "mode": "active", "video": "record", "codec": "h265", "ml": True, "imu": True,
               "linkBudgetKbps": 120000, "blockLaneChange": self.block_lane_change, "asymmetryNs": 0,
               "pods": {SERIALS[0]: {"side": "left", "calibration": None}, SERIALS[1]: {"side": "right", "calibration": None}}}
      p.put("SidePodPreferences", prefs, block=True)
      p.put("SidePodCalibration", (VALUE_MARK + "SidePodCalibration").encode(), block=True)
      p.put("SidePodCalibrationReset", VALUE_MARK + "SidePodCalibrationReset", block=True)
      p.put("SidePodMountOverride", {"note": VALUE_MARK + "SidePodMountOverride"}, block=True)
      p.put_bool("SidePodImuOnlyZones", True, block=True)
    if self.grey_on:
      p.put_bool("SidePodOutlineLearner", True, block=True)

  def write_apport(self):
    for fn, (exe, cmd, maps, is_pod) in APPORT_REPORTS.items():
      if is_pod and not self.pods:
        continue
      path = self.tmp / "apport" / fn
      path.write_text(APPORT.format(exe=exe, cmd=cmd, maps=maps))
      path.chmod(0o640)
      self.tombstone_expected += 1

  # -------------------------------------------------------------------------------------------------------------------- run
  def mark(self, what: str):
    """Where the time of a world goes (printed into the worker's log; nothing reads it)."""
    print(f"WORLDTIME {self.tmp.parent.name if self.tmp.name == 'world' else self.tmp.name} +{time.monotonic() - self.t_mark0:6.1f}s {what}", flush=True)

  def wait(self, what, fn, timeout):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
      if fn():
        return
      time.sleep(0.1)
    raise AssertionError(f"timeout waiting for {what}")

  def run(self):
    self.mark("run start")
    names = self._manager_process_names()
    env = {"BLOCK": ",".join(n for n in names if n not in KEEP), "PARAMS_ROOT": os.environ["PARAMS_ROOT"]}
    self.bins = {k: Path(v) for k, v in self.prebuilt["bins"].items()} if self.prebuilt else hostbin.loggerd_binaries(("loggerd", "bootlog"))
    # the supervisor's build guard looks at the stock binaries: the world's are the cached host builds, not the device files of the work tree
    env["SIDEPOD_STOCK_ROOT"] = make_stock_root(self.tmp / "stockroot", link={"system/loggerd/loggerd": self.bins["loggerd"], "system/loggerd/bootlog": self.bins["bootlog"]})
    if self.pods:
      self._build_pod_binaries()
    self.mark("binaries ready")
    self.make_params()
    self.make_sysfs()
    started, stop = self.tmp / "started", self.tmp / "stop"
    started.write_text("1")
    # review rpl4 item 2: the ancestry of the pod stack is recorded over the whole run by a sampler of its own (every supervisor instance, restarts
    # included, and every descendant with its start time), independently of the rows that procLog logs: see test_world.py's pod_family_rows
    self.watch = self.helper("procwatch.py", str(self.tmp / "procwatch.json"), str(self.tmp / "procwatch_stop"))
    self.helper("devicestate_pub.py", str(self.tmp / "sysfs"), str(started), str(stop))
    manager = self.popen([sys.executable, str(self.helpers_dir() / "manager_driver.py")], env=env, out=self.tmp / "terminal.out")
    # loggerd logs "logging to ..." at its start: logmessaged must be listening on the swaglog socket BEFORE that, else the line is lost in about one world
    # in ten and the with / without a pod text compare sees a difference that is only this start-up race
    self.wait("swaglog socket", lambda: os.path.exists(Paths.swaglog_ipc()), 30)
    self.mark("swaglog socket")
    (self.tmp / "loggerd_cwd").mkdir(exist_ok=True)
    # as on a device (loggerd is only_onroad): loggerd starts after the manager has set IsOffroad = 0, else its initData holds a value that depends on the race
    self.wait("IsOffroad = 0 (the manager's first onroad transition)", lambda: not Params().get_bool("IsOffroad"), 60)
    self.mark("IsOffroad = 0")
    loggerd = self.popen([str(self.bins["loggerd"])], env={"MANAGER_DAEMON": "loggerd"}, out=self.tmp / "loggerd.out", cwd=self.tmp / "loggerd_cwd")  # cached host copy
    try:
      self.wait("loggerd route", lambda: Params().get("CurrentRoute"), 120)
    except AssertionError as e:
      out = (self.tmp / "loggerd.out").read_bytes()[-1500:].decode(errors="replace") if (self.tmp / "loggerd.out").exists() else "<no loggerd.out>"
      state = subprocess.run(["ps", "-o", "pid,stat,wchan:20,etime,args", "-p", str(loggerd.pid)], capture_output=True, text=True).stdout
      raise AssertionError(f"{e}: loggerd exit code {loggerd.poll()}; process state:\n{state}\nend of loggerd.out:\n{out}") from None
    self.mark("loggerd route")
    route = Params().get("CurrentRoute") or ""
    self.route = route.decode() if isinstance(route, bytes) else str(route)
    self.helper("tombstone_driver.py", str(self.tmp / "apport"), '100000', str(self.tmp / "sdk_tombstone.jsonl"), str(self.tmp / "tombstone_ready"))
    self.wait("tombstoned started", lambda: (self.tmp / "tombstone_ready").exists(), 120)    # it clears the apport folder at start and ignores what was there
    self.mark("tombstoned started")
    self.write_apport()
    stim = ["--stock"] + (["--pods"] if self.pods else []) + (["--words"] if self.words else [])
    self.helper("stimulus.py", str(self.duration), *stim)
    if self.pods:
      # Re-check 3, item 5c: a datagram sent before podlogd has bound the pod log socket is lost (sendto, MSG_DONTWAIT, no listener), so on a
      # loaded machine (podlogd started late) the canaries' lines never reached the pod log. Start them only once the socket exists.
      from openpilot.common import pod_isolation
      self.wait("the pod log socket (podlogd)", lambda: os.path.exists(pod_isolation.pod_log_ipc()), 240)
      # The socket exists before podlogd's first space check. Without the permission it keeps nothing, and the factory record, which podlinkd sends at the
      # link, is lost when the link beats that check: no fake pod starts until the permission is there.
      self._wait_pod_log_grant()
      # The fake pods start only now. They carry the pod marker and are children of PID 1 here (pytest is PID 1 of the world's namespace), and the
      # supervisor's reap_orphans() kills every marked child of PID 1 once, at its start, BEFORE it starts podlogd: so by the time the pod log socket
      # exists the reap is over (supervisor.main(): reap_orphans() comes before ensure_running). Started earlier, a fake pod is killed whenever the
      # supervisor starts after it (exit -9 after 0.03 s), no link ever comes up, and nothing noticed.
      self._start_fakepods()
      self._wait_pods_linked()
      self.helper("pod_helper.py", str(self.duration), env={"SIDEPOD_PROC": "1"})
      if self.grey_on:     # asks until it is stopped with the others
        self.helper("grey_learner.py", str(self.tmp / "grey_facts.json"), "600", *SERIALS, env={"SIDEPOD_PROC": "1"})
      # a C++ pod process that logs through common/swaglog.cc, the path podlinkd uses (mutant X5): built here, podlinkd is not touched
      self.popen([str(self.cpp_canary), str(self.duration)], env={"SIDEPOD_PROC": "1"}, out=self.tmp / "cpp_canary.out")
    self.mark("pods linked, canaries started" if self.pods else "stimulus started")
    self.wait("every helper to show its own name", lambda: all(shows_itself(p.pid) for p in self.procs), 10)
    self.t_steady_ns = time.monotonic_ns()                # every long-running helper is started: procLog rows are counted from here
    self._crashes()
    self.mark("crashers done")
    if self.pods:
      # the three process shapes the compare by parent chain could not see (planted controls of the ancestry check): a transient and a zombie
      # GRANDCHILD of a supervisor instance that is killed at 1.2 s, and the child of the restarted instance (helpers/podplant.py)
      (self.tmp / "plant").mkdir(exist_ok=True)
      self.popen([sys.executable, str(self.helpers_dir() / "podplant.py"), "launcher", str(self.tmp / "plant")], env={"SIDEPOD_PROC": "1"}, out=self.tmp / "podplant.out")
    time.sleep(self.duration)
    self.mark("steady sleep done")
    self.wait("apport reports processed", lambda: not list((self.tmp / "apport").glob("*.crash")), 90)
    time.sleep(1.0)
    if self.pods:
      # the pod log is written by podlogd's drain: wait until the canaries' lines are in it (they were sent after the socket existed; this only waits for
      # the drain), instead of hoping that the fixed sleep was long enough
      pod_log = Path(self.pod_root) / "log" / "podlog.txt"
      t0 = time.monotonic()                       # not fatal here: a canary that logs elsewhere (mutant X5) is for test_w_scan_a_cpp_pod_process... to report
      while time.monotonic() - t0 < 60 and not (pod_log.exists() and b"cpp canary" in pod_log.read_bytes()):
        time.sleep(0.2)
    self.mark("pod log canary seen" if self.pods else "apport processed")
    if self.live_hook is not None:
      self.live_hook(self)                                # the publishers are still up: athenad answers are collected now
    self.ps_snapshot = subprocess.run(["ps", "-eo", "pid,args"], capture_output=True, text=True).stdout
    if self.pods:
      self._check_fakepods_alive()
    if self.pods:
      self._check_pod_log_grant_fresh()
    self.grey_snapshot()
    self.mark("live hook done, SIGTERM next")
    self.t_sigterm_ns = time.monotonic_ns()               # CLOCK_MONOTONIC like the logMonoTime of the procLog samples: what follows is the manager's teardown
    manager.send_signal(signal.SIGTERM)
    manager.wait(60)
    self.mark("manager exited")
    (self.tmp / "stop").write_text("1")
    (self.tmp / "procwatch_stop").write_text("1")
    try:
      self.watch.wait(30)                                 # the sampler writes its record when it sees the stop file
    except subprocess.TimeoutExpired:
      pass
    self.mark("sampler stopped")
    self.stop_all()
    self.mark("all processes stopped")
    self.grey_left()
    self.terminal = (self.tmp / "terminal.out").read_bytes()
    self._bootlog()
    self._collect_sdk()
    self.mark("bootlog and sdk collected")
    return self

  def grey_snapshot(self, timeout: float = 5.0):
    """While everything still runs: what podLinkState says about grey pictures, whether the folder exists, what the made-up pods were
    asked, and what the stand-in learner saw."""
    self.grey = {"folder": grey_folder().exists(), "asked": 0, "pods": [], "facts": {}, "learners": other_writers(), "held": held_learner(self.tmp)}
    if not self.pods:
      return
    from openpilot.cereal import messaging
    sm = messaging.SubMaster(["podLinkState"])
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout and not sm.seen["podLinkState"]:
      sm.update(100)
    if sm.seen["podLinkState"]:
      self.grey["pods"] = [{"state": p.greyState, "requested": p.greyRequested, "delivered": p.greyDelivered, "refused": p.greyRefused,
                            "noTime": p.greyNoTime} for p in sm["podLinkState"].pods]
    self.grey["asked"] = sum(self._fakepod_out(i).count("grey-req ") for i in range(len(SERIALS)))
    self.grey["outline_sent"] = [self._fakepod_out(i).count("outline-ego ok=1") + self._fakepod_out(i).count("outline-context ok=1")
                                 for i in range(len(SERIALS))]
    self.grey["outline_folder"] = outline_folder().exists()
    facts = self.tmp / "grey_facts.json"
    if facts.exists():
      self.grey["facts"] = json.loads(facts.read_text())

  def grey_left(self):
    """After every process is gone: what is still in this world's picture folder."""
    where = grey_folder()
    self.grey["folder_after"] = where.exists()
    self.grey["outline_left"] = sorted(p.name for p in outline_folder().iterdir()) if outline_folder().exists() else []
    self.grey["left"] = sorted(p.name for p in where.iterdir()) if where.exists() else []
    self.grey["starts"] = learner_starts(self.tmp)

  def _wait_pod_log_grant(self, timeout: float = POD_LOG_GRANT_TIMEOUT_S):
    """SETUP check: podlogd may write (it touches `<pod root>/.grant` when it grants). A world without it would pass most tests with an almost empty pod log."""
    from openpilot.starpilot.sidepod.podlog.podlogd import GRANT_NAME
    grant = Path(self.pod_root) / GRANT_NAME
    try:
      self.wait("podlogd's write permission", grant.exists, timeout)
    except AssertionError:
      try:
        st = os.statvfs(self.pod_root)
        cause = pod_log_disk_cause(st.f_bavail * st.f_frsize, st.f_blocks * st.f_frsize)
      except OSError as e:
        cause = f"free space unknown ({e})"
      raise AssertionError(f"{NO_GRANT_FAILURE} (no {grant}) within {timeout:.0f} s, so the pod log would not be recorded: {cause}. "
                           f"podlogd's messages: {self.pod_root}/log/podlog.txt") from None

  def _check_pod_log_grant_fresh(self):
    """Before the teardown: podlogd still renewed the permission lately (the file itself is never deleted), so the disk did not fill during the run."""
    from openpilot.starpilot.sidepod.podlog.podlogd import GRANT_NAME, RETENTION_S
    age, limit = time.time() - (Path(self.pod_root) / GRANT_NAME).stat().st_mtime, POD_LOG_GRANT_MAX_PASSES * RETENTION_S
    if age > limit:
      raise AssertionError(f"{STALE_GRANT_FAILURE}: last renewed {age:.0f} s ago (limit {limit:.0f} s); the disk filled, or podlogd stopped")

  def _start_fakepods(self):
    self.fakepods = []
    for i, serial in enumerate(SERIALS):
      # fakepod stands for the pod HARDWARE, which is not a process of the comma: it carries the marker so the sandbox's own procLog (the host's /proc)
      # does not list it
      self.fakepods.append(self.popen(["stdbuf", "-oL", str(self.fakepod), "--socket", f"{self.tmp}/pod{i}", "--serial", serial, "--truth-file", str(self.tmp / f"truth{i}"),
                                      "--features", "9e7f",        # offers grey pictures and the outline learner in every world: switch off, nothing of either
                                      "--factory", "valid"],     # the pod serves its factory record in HELLO: it flows through podlinkd into podLinkState
                                      out=self.tmp / f"fakepod{i}.out", stdin=subprocess.PIPE, env={"SIDEPOD_PROC": "1"}))

  def _fakepod_out(self, i: int) -> str:
    f = self.tmp / f"fakepod{i}.out"
    return f.read_text(errors="replace") if f.exists() else ""

  def _wait_pods_linked(self, timeout: float = 60.0):
    """SETUP check: podlinkd really connected to BOTH fake pods (fakepod prints CONNECTED), else nothing later in the world means anything."""
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
      for i, p in enumerate(self.fakepods):
        if p.poll() is not None and "CONNECTED" not in self._fakepod_out(i):
          raise AssertionError(f"SETUP: fake pod {i} (serial {SERIALS[i]}) exited with code {p.returncode} before podlinkd linked to it; its output: {self._fakepod_out(i)!r}")
      if all("CONNECTED" in self._fakepod_out(i) for i in range(len(SERIALS))):
        return
      time.sleep(0.1)
    missing = [i for i in range(len(SERIALS)) if "CONNECTED" not in self._fakepod_out(i)]
    raise AssertionError(f"SETUP: podlinkd did not link to fake pod(s) {missing} within {timeout:.0f} s (no CONNECTED in fakepod<i>.out); output: "
                         f"{[self._fakepod_out(i) for i in missing]!r}")

  def _check_fakepods_alive(self):
    for i, p in enumerate(self.fakepods):
      if p.poll() is not None:
        raise AssertionError(f"fake pod {i} (serial {SERIALS[i]}) died during the run with exit code {p.returncode}: the world ran without it; output: {self._fakepod_out(i)!r}")
    for i in range(len(SERIALS)):
      out = self._fakepod_out(i)
      print(f"LINKEVID fakepod{i} serial={SERIALS[i]} connected={out.count('CONNECTED') - out.count('DISCONNECTED')} connect_lines={out.count('CONNECTED')} "
            f"config_lines={out.count('config seq')} lines={len(out.splitlines())}", flush=True)

  def _manager_process_names(self) -> list[str]:
    out = subprocess.run([sys.executable, "-c", "from openpilot.system.manager.process_config import managed_processes as m; print(' '.join(m))"],
                         capture_output=True, text=True, cwd=BASEDIR, env=os.environ, check=True).stdout.split()
    return out

  def _build_pod_binaries(self):
    if self.prebuilt:
      self.fakepod, self.cpp_canary = Path(self.prebuilt["fakepod"]), Path(self.prebuilt["cpp_canary"])
      return
    self.podlinkd = hostbin.podlinkd_binary()
    self.fakepod = hostbin.fakepod_binary()
    # every host binary is built BEFORE the manager starts: a compiler run during the drive is a stock-looking process in procLog whose command
    # line names the pod tree (seen when a changed header made the cached canary stale)
    self.cpp_canary = hostbin.cpp_canary_binary()

  def _crashes(self):
    """Python crashes through the real capture_exception: the pod one only with a pod, the stock one always."""
    jobs = [("stock", {})]
    if self.pods:
      jobs += [("pod", {"SIDEPOD_PROC": "1"}), ("hook", {}), ("hook_fault", {})]
    for kind, extra in jobs:
      r = subprocess.run([sys.executable, str(self.helpers_dir() / "crashers.py"), kind, str(self.tmp / f"sdk_{kind}.jsonl")], env={**os.environ, **extra, "PWD": str(BASEDIR)}, cwd=BASEDIR,
                         capture_output=True, text=True, timeout=120)
      self.sdk_records[f"crasher_{kind}_exit"] = f"{r.returncode}\n{r.stdout}\n{r.stderr}"

  def _bootlog(self):
    """The real bootlog binary: journalctl shim with real kernel text (corpus), launch log = the manager's terminal, pstore directory."""
    corpus = Path(__file__).parent / "corpus"
    fake = self.tmp / "bin"
    fake.mkdir(exist_ok=True)
    journal = "".join(self._corpus_input(n, self.pods) for n in ("attach_hub_hs.txt", "attach_ss.txt", "reset_and_two_pods.txt", "crash_lines.txt", "nopod_ring_start.txt", "after_pod_session_without_disconnect.txt", "clean.txt"))
    (self.tmp / "journal.txt").write_text(journal)
    script = fake / "journalctl"
    script.write_text(f"#!/bin/sh\ncat {self.tmp}/journal.txt\n")
    script.chmod(0o755)
    pstore = self.tmp / "pstore"
    pstore.mkdir(exist_ok=True)
    (pstore / "console-ramoops-0").write_text(self._corpus_input("pstore_mid.txt", self.pods))
    (pstore / "dmesg-ramoops-0").write_text(f"stock kernel line {STOCK_CANARY}pstore\n")
    Path("/tmp/launch_log").write_bytes(self.terminal + b"\n" + self._corpus_input("launch_log.txt", self.pods).encode() + f"\n{STOCK_CANARY}launch\n".encode())
    env = {**os.environ, "PATH": f"{fake}:{os.environ['PATH']}", "PSTORE_PATH": str(pstore)}
    cwd = self.tmp / "openpilot/system/loggerd"            # the layout bootlog sees on a device (relative paths like ../../starpilot)
    cwd.mkdir(parents=True, exist_ok=True)
    if not (self.tmp / "openpilot/starpilot").exists():
      (self.tmp / "openpilot/starpilot").symlink_to(Path(BASEDIR) / "openpilot/starpilot")
    subprocess.run([str(self.bins["bootlog"])], cwd=cwd, env=env, check=True, stdout=subprocess.DEVNULL, timeout=120)

  @staticmethod
  def _corpus_input(name: str, with_pod: bool) -> str:
    """The corpus text as the kernel printed it (pod lines kept) or as it would read on a device without a pod (the `@@` lines left out)."""
    raw = (Path(__file__).parent / "corpus" / name).read_text()
    lines = [ln[3:] if ln.startswith("@@ ") else ln for ln in raw.splitlines(keepends=True) if with_pod or not ln.startswith("@@ ")]
    return "".join(lines) + ("\n" if lines and not lines[-1].endswith("\n") else "")

  def _collect_sdk(self):
    for f in sorted(self.tmp.glob("sdk_*.jsonl")):
      self.sdk_records[f.name] = f.read_text()

  # ----------------------------------------------------------------------------------------------------------------- results
  def scan_roots(self) -> dict[str, str]:
    from openpilot.starpilot.connect.provider import cloudlog_root
    return {"log_root": self.log_root, "swaglog": cloudlog_root()}

  def blobs(self) -> dict[str, bytes]:
    from openpilot.starpilot.sidepod.tests.isolation.scan import to_blob
    # /tmp/launch_log is the INPUT of bootlog (the manager's terminal plus corpus text); what is uploaded is its scrubbed copy in log_root/boot/
    out = {"terminal": self.terminal, "sdk": to_blob(self.sdk_records)}
    # an answer that echoes the path the request itself named (athenad's "failed": [fn]) tells the requester nothing new
    out.update({f"athena/{k}": to_blob(v).replace(k[len("upload/"):].encode(), b"<requested path>") if k.startswith("upload/") else to_blob(v)
                for k, v in self.athena.items()})
    return out
