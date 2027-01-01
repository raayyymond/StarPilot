#!/usr/bin/env python3
"""The one module of the upload isolation (docs POD_UPLOAD_ISOLATION.md): comma connect gets stock information only.

Identity-based cuts, one per sink, instead of a word filter over stock records: a pod process is recognised by the environment marker
`SIDEPOD_PROC=1` that the pod supervisor sets at exec (inherited by every descendant), the pod as a USB device by its ids and strings,
pod Params keys by the prefix `SidePod`, pod crashes by the executable / paths of the pod package, pod code inside a stock process by the
one call boundary `call`. Stock files import only this module (never the pod package); standard library only; every function is total
(none raises) and the direction of a failure is part of each contract: privacy first, bounded to the one item looked at.

`python pod_isolation.py --emit-header` prints `pod_isolation_gen.h` (the C++ half of the tables); a test compares it with the checked-in file.
"""
import importlib
import functools
import json
import os
import re
import shutil
import socket
import stat
import sys
import time
import traceback

# ---- registry (docs 2.1). Production USB ids and strings replace the development ones here (device check D11), then regenerate the header.
POD_ENV = "SIDEPOD_PROC"                                   # "1" in every pod process
POD_LOG_IPC_BASE = "/tmp/podlogmessage"                    # + OPENPILOT_PREFIX: the pod log socket (podlogd binds it)
POD_PARAM_PREFIX = "SidePod"
POD_USB_IDS = ((0x2207, 0x0020),)                          # development ids (Rockchip's generic gadget): another such gadget is hidden too
POD_USB_STRINGS = ("pppilot side pod",)                    # product / manufacturer strings, compared case-insensitively
POD_EXE_NAMES = ("podlinkd",)                              # native pod executables (kernel comm); a test keeps it equal to the supervisor table
POD_TREE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "starpilot", "sidepod")
POD_PATH_TOKENS = ("starpilot/sidepod", "starpilot.sidepod", "starpilot_sidepod", "/podlog", "sidepod_grey")
# The pod's USB serial is the SoC serial: podd read_serial() (ppusb/pod/podd.cpp) takes the device-tree `serial-number`, else the `Serial` line of
# /proc/cpuinfo (a Rockchip SoC: 16 hex digits), and the pod's USB serial string and HELLO TLV SERIAL (`char serial[24]`, POD_FACTORY_CAL.md) carry it.
# `known_serials` is matched inside STOCK lines, so only a value of that shape is recorded or trusted: 10 to 23 letters / digits, both kinds
# present (a pure word like "device" or a pure number like a timestamp is not a serial), at least 5 different characters (never "0000000000").
# podd's fallbacks ("POD-UNKNOWN", "POD-SIM") are not serials and are not recorded. The C++ half (pod_isolation.h) states the same rule.
POD_SERIAL_MIN, POD_SERIAL_MAX, POD_SERIAL_DISTINCT = 10, 23, 5
API_MODULE ="openpilot.starpilot.sidepod.stock_api"
CRASH_KEEP = 32                                            # newest pod crash files kept in <pod root>/crash


def pod_log_ipc() -> str:
  return POD_LOG_IPC_BASE + os.environ.get("OPENPILOT_PREFIX", "")


RELEASE_FILE = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))), "sidepod_release.json")


def dev_env(name: str, default: str = "") -> str:
  """A development-only variable: ignored whenever `sidepod_release.json` is present (same rule as starpilot/sidepod/release.py, repeated here because stock
  files import only this module). Whether the file is valid is not asked: a tampered release must not turn into a development build."""
  return default if os.path.lexists(RELEASE_FILE) else os.environ.get(name, default)


def pod_root() -> str:
  """POD_LOG_ROOT (development only), else `<comma home>/media/0/podlog` on a PC and `/data/media/0/podlog` on the device. Never inside the stock log root."""
  if dev_env("POD_LOG_ROOT"):
    return dev_env("POD_LOG_ROOT")
  if os.path.isfile("/AGNOS"):
    return "/data/media/0/podlog"
  return os.path.join(os.path.expanduser("~"), ".comma" + os.environ.get("OPENPILOT_PREFIX", ""), "media", "0", "podlog")


# ---- process identity (S3, S4, S5, S7, S14)
def is_pod_process() -> bool:
  return os.environ.get(POD_ENV) == "1"


def require_pod_process(name: str = "pod process") -> None:
  """Entry points of the pod stack call this first: a daemon started by hand would log into the stock sink."""
  if not is_pod_process():
    sys.stderr.write(f"{name}: refusing to start without {POD_ENV}=1 (it is started by the pod supervisor)\n")
    sys.exit(2)


_POD_PIDS: dict[tuple[int, int], bool] = {}        # (pid, start time) -> True: pod answers only (decided while the process was alive and its environment readable)
_POD_PIDS_MAX = 4096


def _proc_stat(pid: int):
  """(state, comm, ppid, start time in ticks, flags) of /proc/<pid>/stat; raises OSError when the process is gone."""
  with open(f"/proc/{pid}/stat", "rb") as f:
    raw = f.read()
  rest = raw[raw.rindex(b")") + 1:].split()
  return rest[0].decode(), raw[raw.index(b"(") + 1:raw.rindex(b")")].decode(errors="replace"), int(rest[1]), int(rest[19]), int(rest[6])


PF_KTHREAD = 0x00200000                            # stat flags field: a kernel thread (no environment, no cmdline, ever)
_EXEC_REREADS, _EXEC_PAUSE = 20, 0.0005            # about 10 ms at most, spent only on a process caught inside execve


def _cmdline_empty(pid: int) -> bool:
  try:
    with open(f"/proc/{pid}/cmdline", "rb") as f:
      return not f.read(1)
  except Exception:
    return False


def _env_unset(pid: int) -> bool:
  """True when /proc/<pid>/stat shows an argument area but no environment area yet (arg_start != 0, and env_end == 0 or startcode == 0): the
  process is inside execve (argv set, environment not yet; env_end can already hold a first, unfinished value while startcode is still 0). A settled
  process with an empty environment (`env -i`) has both != 0; a process whose stat fields are hidden from us (another user's) shows arg_start 0,
  so it is not taken for one inside execve."""
  try:
    with open(f"/proc/{pid}/stat", "rb") as f:
      raw = f.read()
    rest = raw[raw.rindex(b")") + 1:].split()
    return int(rest[45]) != 0 and (int(rest[48]) == 0 or int(rest[23]) == 0)
  except Exception:
    return False


def carries_marker(pid: int):
  """True: /proc/<pid>/environ was read and holds the marker. False: read, not empty, no marker. None: cannot tell (empty, unreadable, gone).
  Only a True answer is evidence for killing a process (supervisor.reap_orphans)."""
  try:
    with open(f"/proc/{int(pid)}/environ", "rb") as f:
      env = f.read()
    return None if not env else f"{POD_ENV}=1".encode() in env.split(b"\0")
  except Exception:
    return None


def pid_is_pod(pid: int, name: str = "", _depth: int = 0) -> bool:
  return _classify(pid, _depth)[0]


def _classify(pid, _depth: int = 0):
  """(decision, sure). `sure` is False only for the transient "pod for this sample" answer of a process caught inside execve, and for a verdict
  derived from such a parent: an unsure pod answer is never remembered (a stock child of a stock parent that was caught mid-exec must not be
  hidden for its whole life).
  Is this process part of the pod stack (proclogd drops the row)? The rule, in order:
  1. gone / not a pid: True (privacy first; the row is lost, the process is gone anyway).
  2. (pid, start time) was classified POD earlier: pod. Only pod answers are remembered (the start time does not change at exec, and between
     fork and exec a child has its parent's environment: a "stock" answer of that window must not outlive it). A later zombie or unreadable
     state keeps a pod answer.
  3. alive: a non-empty readable environment decides (the marker is in it or not); a pod answer is remembered, a stock answer is worked out
     again at the next sample.
     (A live non-kernel process whose environment AND cmdline are both empty is inside execve: its environment is re-read for ~10 ms; still
     empty: pod for this sample, not remembered.)
  4. no environment to read (a zombie, a process in the middle of exiting, an empty or unreadable environment: `env -i`, a kernel thread, another
     user's process): pod if its stat names a pod executable, or its PARENT chain is a pod process (the supervisor's children are pod; a stock
     process' child is stock). Parent 1 and an unknown name: stock.
  """
  try:
    pid = int(pid)
    state, comm, ppid, start, flags = _proc_stat(pid)
  except Exception:
    return True, True
  key = (pid, start)
  if key in _POD_PIDS:
    return True, True
  decision = None
  if state != "Z":
    marked = carries_marker(pid)
    if marked is not None:
      decision = marked
    else:
      try:
        _proc_stat(pid)
      except Exception:
        return True, True
      if not flags & PF_KTHREAD:
        # Alive, no kernel thread, environment empty: perhaps the process is inside execve (Popen returns before the kernel fills the argument
        # and environment area of the new image; a pod process can be caught here and its parent is then the stock manager). The image can finish
        # between the environment read and the cmdline read (environ empty, cmdline then non-empty): that case is settled by reading the
        # environment again at once. A "no marker" answer is confirmed by a second identical read (cheap, and a process that is still being set up
        # is not trusted on one look). Empty AND the cmdline empty too: still inside execve; wait for the image for ~10 ms, then answer POD for THIS
        # sample, UNSURE: not remembered, and not remembered for a child that is judged by this parent either (the next sample decides). Cost: a
        # genuinely stock process caught mid-exec is left out of at most ONE sample, the safe direction. A live process with an empty environment
        # and a cmdline (`env -i`) is not waited for: it falls through to the name / parent rule below.
        no_cmdline = _cmdline_empty(pid) or _env_unset(pid)      # (the cmdline can be set while the environment is not yet: seen under load)
        marked = prev = None
        for _ in range(_EXEC_REREADS if no_cmdline else 2):
          m = carries_marker(pid)
          if m is True or (m is False and prev is False):   # a "no marker" answer needs a second identical one (the image can finish between two reads)
            marked = m
            break
          if m is None and not no_cmdline:                  # a settled process with an empty environment (`env -i`): the rule below decides
            break
          prev = m
          time.sleep(_EXEC_PAUSE)
        if marked is None and no_cmdline:
          return True, False
        if marked is not None:
          decision = marked
  sure = True
  if decision is None:
    if comm.lower() in native_names():
      decision = True
    elif ppid > 1 and _depth < 8:
      decision, sure = _classify(ppid, _depth + 1)
    else:
      decision = False
  if decision and sure:                                       # ONLY pod answers are remembered (re-check 3): "stock" is worked out again at every sample
    if len(_POD_PIDS) >= _POD_PIDS_MAX:
      for k in list(_POD_PIDS)[:_POD_PIDS_MAX // 2]:
        del _POD_PIDS[k]
    _POD_PIDS[key] = True
  return decision, sure or not decision


# ---- USB identity (S6)
def is_pod_usb(vendor_id=0, product_id=0, manufacturer="", product="") -> bool:
  """The ids OR a string identify the pod (production devices may drop either). An error means: hidden (one entry)."""
  try:
    if (int(vendor_id), int(product_id)) in POD_USB_IDS:
      return True
    text = f"{manufacturer}\n{product}".lower()
    return any(s in text for s in POD_USB_STRINGS)
  except Exception:
    return True


def usb_string_forms() -> tuple[str, ...]:
  """The registry's product / manufacturer strings in every form a kernel, udev or systemd line can carry them: as is, with the spaces turned
  into underscores (`usb-Rockchip_pppilot_side_pod_<serial>-if00`) and into dashes; lower case (matching is case-insensitive). Derived, never hand-listed:
  the C++ table gets this tuple."""
  forms = []
  for s in POD_USB_STRINGS:
    s = s.lower()
    for form in (s, s.replace(" ", "_"), s.replace(" ", "-")):
      if form not in forms:
        forms.append(form)
  return tuple(forms)


def is_pod_serial(s) -> bool:
  """True for a value shaped like the pod's SoC serial (see POD_SERIAL_MIN above). Total: anything else is False."""
  try:
    if not isinstance(s, str) or not (POD_SERIAL_MIN <= len(s) <= POD_SERIAL_MAX) or not (s.isascii() and s.isalnum()):
      return False
    return any(c.isdigit() for c in s) and any(c.isalpha() for c in s) and len(set(s.lower())) >= POD_SERIAL_DISTINCT
  except Exception:
    return False


def is_pod_param(key) -> bool:
  try:
    return str(key).startswith(POD_PARAM_PREFIX)
  except Exception:
    return True


@functools.lru_cache(maxsize=2)
def native_names(built: bool = True) -> tuple[str, ...]:
  """Every name by which the pod package's NATIVE code can appear in a kernel line, a crash report or a process list: the registry's executables
  plus what the pod tree itself declares (so the list cannot rot when a library or program is added): the targets of `Program(...)`,
  `SharedLibrary(...)`, `StaticLibrary(...)`, `Library(...)` in its SConscript files and of the Makefile rules, each as the bare name and as
  `lib<name>`; `built=True` adds the built shared libraries / static libraries / ELF executables found in the tree (a test requires that every
  built name is also declared, so the generated C++ table, which is source-only, covers them). Names under 6 characters are not used."""
  names = set(POD_EXE_NAMES)
  declared = re.compile(r"""\b(Program|SharedLibrary|StaticLibrary|Library)\(\s*['"]([\w.+-]+)['"]""")
  target = re.compile(r"^\$\((?:BUILD|OUT)\)/([\w.+-]+)\s*:", re.MULTILINE)

  def add(name, library):
    stem = re.sub(r"\.(so|a)(\.[\d.]+)?$", "", name)
    if library:
      stem = stem[3:] if stem.startswith("lib") else stem
      names.update({stem, "lib" + stem})
    else:
      names.add(stem)

  try:
    for base, dirs, files in os.walk(POD_TREE):
      dirs[:] = [d for d in dirs if d not in ("tests", "__pycache__", "asan", "prof")]
      for fn in files:
        path = os.path.join(base, fn)
        if fn.startswith("SConscript") or fn == "Makefile":
          try:
            text = open(path, errors="replace").read()
          except OSError:
            continue
          for kind, name in declared.findall(text):
            add(name, kind != "Program")
          for name in target.findall(text):
            if not name.endswith((".o", ".os")) and "%" not in name:
              add(name, name.endswith((".so", ".a")))
        elif built and fn.endswith((".so", ".a")):
          add(fn, True)
        elif built and not fn.endswith((".py", ".sh", ".txt", ".md", ".json", ".o", ".os")) and os.access(path, os.X_OK) and _is_elf(path):
          add(fn, False)
  except Exception:
    pass
  return tuple(sorted(n.lower() for n in names if len(n) >= 6))


def _is_elf(path: str) -> bool:
  try:
    with open(path, "rb") as f:
      return f.read(4) == b"\x7fELF"
  except OSError:
    return False


def has_pod_token(text) -> bool:
  """Path token or native executable / library name anywhere in `text` (substring: file names join words with underscores)."""
  try:
    low = str(text).lower()
    return any(t in low for t in (*POD_PATH_TOKENS, *native_names()))
  except Exception:
    return True


# ---- crash stores (S7, S8)
def _store(text: str = "", move_from: str = "", suffix: str = ".log") -> None:
  """Put a pod crash under <pod root>/crash/ (newest CRASH_KEEP kept); never raises."""
  try:
    crash = os.path.join(pod_root(), "crash")
    os.makedirs(crash, exist_ok=True)
    name = time.strftime("%Y-%m-%d--%H-%M-%S") + f"-{time.time_ns() % 10**9:09d}{suffix}"
    if move_from:
      try:
        shutil.move(move_from, os.path.join(crash, os.path.basename(move_from)))
      except Exception:
        try:
          os.remove(move_from)
        except Exception:
          pass
    else:
      with open(os.path.join(crash, name), "w") as f:
        f.write(text)
    files = sorted((os.path.join(crash, n) for n in os.listdir(crash)), key=os.path.getmtime)
    for old in files[:-CRASH_KEEP]:
      os.remove(old)
  except Exception:
    pass


def take_exception(exc=None) -> bool:
  """sentry.capture_exception: True when the exception belongs to the pod stack (the process carries the marker, or a traceback frame lies in
  the pod package); the traceback is then stored in <pod root>/crash/ and the caller returns. An error inside the check: treated as pod."""
  try:
    text = "".join(traceback.format_exception(exc)) if exc is not None else traceback.format_exc()
    frames = traceback.extract_tb(exc.__traceback__) if exc is not None else traceback.extract_tb(sys.exc_info()[2])
    pod = is_pod_process() or any(any(t in fr.filename.replace("\\", "/") for t in POD_PATH_TOKENS[:3]) for fr in frames)
  except Exception:
    pod, text = True, "unreadable exception"
  if pod:
    _store(text=text)
  return pod


def take_tombstone(path) -> bool:
  """tombstoned: True (and the apport report moved to <pod root>/crash/) when its name or header (up to CoreDump) names a pod executable
  or path. An unreadable report is taken unread (privacy first); stock would have failed on it too."""
  try:
    header = [os.path.basename(str(path))]
    with open(path, errors="replace") as f:
      for line in f:
        if "CoreDump" in line:
          break
        header.append(line)
        if len(header) > 4096:
          break
    pod = has_pod_token("".join(header))
  except Exception:
    pod = True
  if pod:
    _store(move_from=str(path))
  return pod


# ---- the stored side-pod switch, readable without the pod package (fail-safe: what a stock process does when the pod code is broken)
POD_PREFERENCE_KEY = POD_PARAM_PREFIX + "Preferences"
POD_PREFERENCE_COPY = "prefs_last_good.json"               # in pod_root(): the manager's copy while the pods are on (sidepod/preferences.py)
_PREFERENCE_MAX_BYTES = 8192


def _switches(path: str):
  """(enabled, blockLaneChange) of one document; None when it is not a readable one. FileNotFoundError passes. Never blocks."""
  try:
    fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK)
    try:
      if not stat.S_ISREG(os.fstat(fd).st_mode):
        return None
      raw = os.read(fd, _PREFERENCE_MAX_BYTES + 1)
    finally:
      os.close(fd)
    if len(raw) > _PREFERENCE_MAX_BYTES:
      return None
    doc = json.loads(raw.decode("utf-8"))
    got = (doc["enabled"], doc["blockLaneChange"])
    return got if all(type(v) is bool for v in got) else None
  except FileNotFoundError:
    raise
  except Exception:
    return None


def stored_switches(path: str):
  """(enabled, blockLaneChange) as stored at `path` (the preference's param file). No file: (False, False), never set up. A file that cannot be read
  or is not a preference document: the manager's last good copy; without one, None = not known (never silently "off")."""
  try:
    got = _switches(path)
  except FileNotFoundError:
    return False, False
  if got is None:
    try:
      got = _switches(os.path.join(pod_root(), POD_PREFERENCE_COPY))
    except Exception:
      got = None
  return got


def params_path(key: str) -> str:
  """The file `Params` keeps `key` in (common/params.cc, hw.h), for the case where no Params object can be had; a test compares the two."""
  root = os.environ.get("PARAMS_ROOT")
  if root is None:
    root = "/data/params" if os.path.isfile("/AGNOS") else os.path.join(os.path.expanduser("~"), ".comma" + os.environ.get("OPENPILOT_PREFIX", ""), "params")
  return os.path.join(root, os.environ.get("OPENPILOT_PREFIX", "d"), key)


LANE_CHANGE_HOLD = ("unknown", "unknown")     # (left, right) of the lane-change hook: neither side known free, no AUTOMATIC change starts


def _lane_change_hold():
  """Stands in for the lane-change hook when the pod code cannot run: LANE_CHANGE_HOLD while the stored preference says on (or cannot be read),
  else None, the hook's "off". Re-read at most once a second; never raises."""
  state = {"at": None, "value": None, "logged": False}

  def hold(*args, **kwargs):
    try:
      now = time.monotonic()
      if state["at"] is None or now - state["at"] >= 1.0:
        state["at"] = now
        got = stored_switches(params_path(POD_PREFERENCE_KEY))
        state["value"] = LANE_CHANGE_HOLD if got is None or (got[0] and got[1]) else None
        if got is None and not state["logged"]:
          state["logged"] = True
          report("side-pod preference unreadable and the lane-change hook not working: automatic lane changes are held")
      return state["value"]
    except Exception:
      return LANE_CHANGE_HOLD
  return hold


# ---- the call boundary (S9)
def report(text: str) -> None:
  """A line for the pod log (only the pod socket; never a stock logger). Best effort."""
  try:
    # closed on every path: a socket left open after a failed send is freed with a ResourceWarning, and a SystemExit that the SIGTERM handler raises
    # while that warning is written is dropped (the manager then misses its stop request)
    with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as s:
      s.setblocking(False)
      s.sendto(chr(40).encode() + str(text)[:4000].encode("utf8", "replace"), pod_log_ipc())
  except Exception:
    pass


def call(name: str, default=None, *args, **kwargs):
  """Run `openpilot.starpilot.sidepod.stock_api.<name>(*args)` for a stock process; `default` on ANY failure (module missing, import error,
  function missing, function raises). The failure is reported to the pod log only: a pod bug can neither crash a stock process nor put a pod
  traceback into a stock log or crash file."""
  try:
    return getattr(importlib.import_module(API_MODULE), name)(*args, **kwargs)
  except Exception as e:
    report(f"stock_api.{name} failed: {type(e).__name__}: {e}")
    return default


class Throttle:
  """Pod-log reports of one fault source, at most one per `min_interval_s`; the rest are counted (`suppressed`, and `count` of all). For a hot loop
  (a UI frame) that would otherwise send one datagram per frame."""

  def __init__(self, min_interval_s: float = 1.0):
    self.min_interval_s, self.count, self.suppressed, self._last = min_interval_s, 0, 0, -1e18

  def report(self, text: str) -> None:
    self.count += 1
    now = time.monotonic()
    if now - self._last < self.min_interval_s:
      self.suppressed += 1
      return
    self._last = now
    report(text if not self.suppressed else f"{text} (+{self.suppressed} suppressed so far)")


def resolve(name: str, default=None, warm: str = "", throttle: "Throttle | None" = None):
  """The init-time half of `call`, for a hot loop (modeld): the module is imported, and `warm` (a no-argument function of the API that builds the
  caller's state) is run, ONCE, here; the returned function runs `stock_api.<name>(*args)` with the contract of `call` (default on ANY failure,
  reported to the pod log only). An absent or broken package is cached as absent: the returned function then answers `default` with no lookup,
  no import attempt and no report, so a frame costs one function call. Review 2: the lookup used to happen inside the first frame.
  Exception, fail-safe: for the lane-change hook (`blindspot_sample`, declared default None = off) a failure answers `_lane_change_hold`, so a broken
  hook does not read as "off" while the stored preference says on."""
  if name == "blindspot_sample" and default is None:
    failed = _lane_change_hold()
  else:
    def failed(*args, **kwargs):
      return default
  try:
    module = importlib.import_module(API_MODULE)
    fn = getattr(module, name)
    if warm:
      getattr(module, warm)()
  except Exception as e:
    report(f"stock_api.{name} unavailable: {type(e).__name__}: {e}")
    return failed

  def run(*args, **kwargs):
    try:
      return fn(*args, **kwargs)
    except Exception as e:
      (throttle.report if throttle is not None else report)(f"stock_api.{name} failed: {type(e).__name__}: {e}")
      return failed(*args, **kwargs)
  return run


# ---- the C++ tables
def emit_header() -> str:
  ids = ", ".join(f"{{0x{v:04x}, 0x{p:04x}}}" for v, p in POD_USB_IDS)
  q = lambda xs: ", ".join('"' + x + '"' for x in xs)  # noqa: E731
  return f"""// Generated by `python common/pod_isolation.py --emit-header`: do not edit (test_static.test_gen_header_equals_the_registry).
#pragma once

namespace pod_isolation_gen {{
struct UsbId {{ unsigned vendor, product; }};
inline constexpr const char *kEnv = "{POD_ENV}";
inline constexpr const char *kParamPrefix = "{POD_PARAM_PREFIX}";
inline constexpr const char *kLogIpcBase = "{POD_LOG_IPC_BASE}";
inline constexpr unsigned kSerialMin = {POD_SERIAL_MIN}, kSerialMax = {POD_SERIAL_MAX}, kSerialDistinct = {POD_SERIAL_DISTINCT};
inline constexpr UsbId kUsbIds[] = {{{ids}}};
inline constexpr const char *kUsbStrings[] = {{{q(usb_string_forms())}}};
inline constexpr const char *kExeNames[] = {{{q(native_names(False))}}};
inline constexpr const char *kPathTokens[] = {{{q(POD_PATH_TOKENS)}}};
}}  // namespace pod_isolation_gen
"""


if __name__ == "__main__":
  if "--emit-header" in sys.argv:
    sys.stdout.write(emit_header())
