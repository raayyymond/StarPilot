"""The world tests of the upload-isolation proof (design 8.3 / 8.4): W-SCAN, W-CRASH, W-BOOT, W-FAULT, W-DIFF, canaries, scanner self-test,
C-NOPOD, C-BRANCH, C-MISSING, T-ATHENA. One session fixture per world (pods / no pods / branch `sidepod` / pod package missing): about
12 s of drive each with the real sinks. See world.py for what is real.
"""
import importlib
import json
import os
import re
import sys
from dataclasses import dataclass, field
from pathlib import Path

import pytest

from openpilot.starpilot.sidepod.tests.isolation import scan, worldpool
from openpilot.starpilot.sidepod.tests.isolation.pidns import require_pid_namespaces
from openpilot.starpilot.sidepod.tests.isolation.tokens import FACTORY_JIG, FACTORY_MAGIC, FORBIDDEN, GREY_MARK, SERIALS, STOCK_CANARY
from openpilot.starpilot.sidepod.tests.isolation.world import World
from openpilot.tools.lib.logreader import LogReader

CHANNELS = ("log_root/", "swaglog/")
CONTENT_SERVICES = ("deviceState", "procLog", "initData", "managerState")      # stock services where a pod could plausibly alter CONTENT, not only the set


@dataclass
class Result:
  items: dict[str, bytes]
  usb_states: list = field(default_factory=list)
  param_keys: set = field(default_factory=set)
  manager_names: set = field(default_factory=set)
  proc_names: set = field(default_factory=set)
  event_types: set = field(default_factory=set)
  log_texts: list = field(default_factory=list)          # (level-name, text) of logMessage / errorLogMessage in rlog
  seg_files: set = field(default_factory=set)
  crash_names: list = field(default_factory=list)
  boot_names: list = field(default_factory=list)
  pod_root_files: list = field(default_factory=list)
  route: str = ""                                    # the world's own CurrentRoute (random hex): replaced in the compared texts
  t_sigterm_ns: int = 0                              # CLOCK_MONOTONIC just before the manager got its SIGTERM; procLog messages carry `_t` = logMonoTime
  t_steady_ns: int = 0                               # CLOCK_MONOTONIC once the helpers were started; start-up speed differs from world to world
  pod_serials: list = field(default_factory=list)    # serials in <pod root>/known_serials: written by podlogd from the podLinkState messages that NAMED a pod (= linked)
  pod_crash_files: list = field(default_factory=list)
  sdk: dict = field(default_factory=dict)
  boot_texts: list = field(default_factory=list)
  swaglog_text: str = ""
  athena: dict = field(default_factory=dict)
  terminal: bytes = b""
  journal: str = ""
  dispatcher_methods: set = field(default_factory=set)
  processes_after: list = field(default_factory=list)
  proc_leaks: list = field(default_factory=list)     # procLog rows that name a pod (diagnostic only; the scan decides)
  git_branches: set = field(default_factory=set)
  msgs: dict = field(default_factory=dict)           # (service, "rlog" | "qlog") -> [message as dict] for the services in CONTENT_SERVICES
  swaglog_records: list = field(default_factory=list)  # parsed JSON records of the stock swaglog files
  pod_log_text: bytes = b""                          # everything the pod tree holds, decoded as far as it decodes (read while the sandbox still exists)
  tmp: str = ""                                      # the sandbox directory of this world (normalised away in content comparisons)
  supervisor_pids: set = field(default_factory=set)  # pids of the pod supervisor in the world's own PID namespace (from the `ps` snapshot taken while it ran)
  ancestry: dict = field(default_factory=dict)       # helpers/procwatch.py: {"supervisors": [{pid, start}], "descendants": [{pid, start, ppid, comm, root}]} over the whole run
  plant: dict = field(default_factory=dict)          # helpers/podplant.py: role -> pid (i1 c1 g1 g2 i2 c2) of the planted processes
  grey: dict = field(default_factory=dict)           # World.grey: the small grey pictures of this world


ATHENA_NO_ARG = ("getVersion", "listDataDirectory", "listUploadQueue", "getPublicKey", "getSshAuthorizedKeys", "getGithubUsername", "getNotCar",
                 "getSimInfo", "getNetworkType", "getNetworkMetered")
# every athenad method: called and scanned, or exempt with the reason (an unlisted method fails: design S13)
ATHENA_EXEMPT = {
  "getMessage": "called per service below",
  "uploadFileToUrl": "called below with pod paths (must be refused)", "uploadFilesToUrls": "called below with pod paths (must be refused)",
  "cancelUpload": "takes upload ids only, returns a status",
  "setNavDestination": "takes coordinates, returns a status", "clearNavDestination": "no input, returns a status",
  "setRouteViewed": "takes a route name, returns a status",
  "startLocalProxy": "opens a websocket to a remote the user chose (design Q4: user-enabled SSH proxy)",
  "startStream": "bridge service lists are literals, checked statically below",
  "createClip": "clips cut stock segment video under the stock log root (never the pod tree); answers a status", "deleteClip": "takes a clip id, returns a status",
  "getClipChunk": "reads a clip file the stock clip store wrote, by id", "getClipState": "takes a clip id, returns a status",
}


def _events(path: Path):
  try:
    return list(LogReader(str(path)))
  except Exception:
    return []


def summarize(w: World, res: Result):
  stock = Path(w.log_root)
  for seg in sorted(d for d in stock.iterdir() if d.is_dir() and re.fullmatch(r".+--\d+", d.name)):
    res.seg_files |= {f.name for f in seg.iterdir() if f.is_file()}
    for name in ("rlog.zst", "qlog.zst"):
      for e in _events(seg / name):
        which = e.which()
        res.event_types.add(which)
        if which in CONTENT_SERVICES:
          d = getattr(e, which).to_dict()
          if which == "procLog":
            d["_t"] = e.logMonoTime
          res.msgs.setdefault((which, name[:4]), []).append(d)
        if which == "deviceState":
          res.usb_states.append([{"vendorId": d.vendorId, "productId": d.productId, "product": d.product, "manufacturer": d.manufacturer}
                                 for d in e.deviceState.usbState.devices])
        elif which == "initData" and name == "rlog.zst":
          res.param_keys |= {entry.key for entry in e.initData.params.entries}
          res.git_branches.add(e.initData.gitBranch)
        elif which == "managerState":
          res.manager_names |= {p.name for p in e.managerState.processes}
        elif which == "procLog":
          res.proc_names |= {p.name for p in e.procLog.procs}
          res.proc_leaks += [f"pid={p.pid} ppid={p.ppid} state={chr(p.state)} name={p.name} cmd={list(p.cmdline)[:3]}" for p in e.procLog.procs
                             if re.search(r"podlogd|podtrackd|podcalibd|podoutlined|podlinkd|supervisor", p.name + " ".join(p.cmdline))]
        elif which in ("logMessage", "errorLogMessage") and name == "rlog.zst":
          res.log_texts.append((which, str(getattr(e, which))))
  res.crash_names = sorted(p.name for p in (stock / "crash").glob("*")) if (stock / "crash").exists() else []
  res.boot_names = sorted(p.name for p in (stock / "boot").glob("*.zst")) if (stock / "boot").exists() else []
  for boot in sorted((stock / "boot").glob("*.zst")) if (stock / "boot").exists() else []:
    for e in _events(boot):
      if e.which() == "boot":
        res.boot_texts += [bytes(c.value).decode(errors="replace") for c in e.boot.commands.entries] + [e.boot.launchLog]
        res.boot_texts += [bytes(c.value).decode(errors="replace") for c in e.boot.pstore.entries]
  pod = Path(w.pod_root)
  res.pod_root_files = sorted(str(p.relative_to(pod)) for p in pod.rglob("*") if p.is_file()) if pod.exists() else []
  ks = pod / "known_serials"
  res.pod_serials = ks.read_text().split() if ks.exists() else []
  res.pod_crash_files = [f for f in res.pod_root_files if f.startswith("crash/")]
  res.sdk = dict(w.sdk_records)
  res.processes_after = w.ps_snapshot.splitlines()
  res.supervisor_pids = {int(ln.split(None, 1)[0]) for ln in res.processes_after if "sidepod.supervisor" in ln and ln.split(None, 1)[0].isdigit()}
  watch = w.tmp / "procwatch.json"
  res.ancestry = json.loads(watch.read_text()) if watch.exists() else {}
  res.plant = {p.stem: int(p.read_text()) for p in (w.tmp / "plant").glob("*.pid")} if (w.tmp / "plant").exists() else {}
  res.terminal = w.terminal
  res.grey = dict(w.grey)
  res.journal = (w.tmp / "journal.txt").read_text() if (w.tmp / "journal.txt").exists() else ""
  from openpilot.starpilot.connect.provider import cloudlog_root
  res.swaglog_text = "".join(p.read_text(errors="replace") for p in sorted(Path(cloudlog_root()).glob("swaglog.*")))
  for line in res.swaglog_text.splitlines():
    try:
      res.swaglog_records.append(json.loads(line))
    except ValueError:
      pass
  res.tmp = str(w.tmp)
  res.t_sigterm_ns = w.t_sigterm_ns
  res.t_steady_ns = w.t_steady_ns
  res.route = w.route
  from openpilot.starpilot.sidepod.tests.isolation.scan import tolerant_decode
  res.pod_log_text = b"".join(tolerant_decode(f) if f.suffix in (".zst", ".bz2") else f.read_bytes() for f in sorted(pod.rglob("*")) if f.is_file()) if pod.exists() else b""


def collect_athena(w: World, res: Result):
  from openpilot.cereal.services import SERVICE_LIST
  from openpilot.system.athena import athenad
  res.dispatcher_methods = set(athenad.dispatcher)
  d = athenad.dispatcher
  for name in ATHENA_NO_ARG:
    try:
      res.athena[name] = d[name]()
    except Exception as e:  # noqa: BLE001
      res.athena[name] = f"error {type(e).__name__}"
  for service in SERVICE_LIST:
    try:
      res.athena[f"getMessage/{service}"] = d["getMessage"](service, 200)
    except TypeError as e:                   # refused by the request validator
      res.athena[f"getMessage/{service}"] = f"refused {e}"
    except Exception as e:  # noqa: BLE001
      res.athena[f"getMessage/{service}"] = f"error {type(e).__name__}"


def collect_uploads(w: World, res: Result):
  """Run after the services stopped: athenad logs the names of files it fails to enqueue, and the request names here are pod paths."""
  from openpilot.system.athena import athenad
  d = athenad.dispatcher
  seg = sorted(p.name for p in Path(w.log_root).iterdir() if re.fullmatch(r".+--\d+", p.name))[0]
  pod_paths = [f"../podlog/{seg}/podlog.zst", f"{w.pod_root}/{seg}/podlog.zst", f"{seg}/pod_lf.hevc", f"{seg}/../../podlog/{seg}/podlog.zst"]
  for fn in pod_paths:
    try:
      r = d["uploadFilesToUrls"]([{"fn": fn, "url": "https://example.invalid/u", "headers": {}}])
      res.athena[f"upload/{fn}"] = r
    except TypeError as e:
      res.athena[f"upload/{fn}"] = f"refused {e}"
  from openpilot.system.loggerd.uploader import Uploader
  up = Uploader("0000000000000000", w.log_root)
  res.athena["uploader"] = [(n, k) for n, k, _ in up.list_upload_files(False)]


RUN_WORLD = "cd openpilot/starpilot/sidepod/tests/isolation && python -m pytest test_world.py -q   (from ./dev shell; the worlds start themselves in their own PID namespaces: worldpool.py)"


def isolation_problem() -> str | None:
  """None when this runner is PID 1 of its own PID namespace with its own /proc (worldpool.py starts every world's worker so, as `run_world.sh` did for the whole
  session) and its command line names no pod word. proclogd reports EVERY process it can see and the C-NOPOD check reads `ps`: outside such a namespace both read
  the HOST (other sessions' pytest runs, whose paths name this package, and this runner's own command line), so the scan and the with / without pod comparison
  would be red for the wrong reason, or green only because the host happened to be quiet."""
  if os.getpid() != 1:
    return f"this runner is pid {os.getpid()}, not PID 1 of its own PID namespace"
  try:
    if os.readlink("/proc/self") != "1":
      return "/proc is not the namespace's own (unshare without --mount-proc)"
  except OSError as e:
    return f"/proc/self unreadable: {e}"
  hits = scan.find_tokens({"cmdline": Path("/proc/self/cmdline").read_bytes()})
  if hits:
    return f"the runner's own command line names {sorted({t for _, t in hits})} (start it from the tests folder with a bare file name)"
  return None


PLANT = b"planted by the cross-talk check: podlinkd SidePodPreferences PODSN7F3A91C2"


def run_world(tmp: Path, name: str, prebuilt: dict | None = None, plant: str | None = None) -> Result:
  """One world, to its Result: runs in the worker process of worldpool.py (PID 1 of the world's own PID namespace). `plant` (the cross-talk check, SIDEPOD_WORLD_PLANT):
  when it names this configuration, pod tokens are written into a stock path of this sandbox before the scan."""
  problem = isolation_problem()
  if problem:
    raise AssertionError(f"the world must run in its own PID namespace: {problem}.\n  {RUN_WORLD}")
  kw = worldpool.CONFIGS[name]
  shim = None
  res = Result(items={})
  with World(tmp, live_hook=lambda w: collect_athena(w, res), prebuilt=prebuilt, **kw) as w:
    if kw.get("missing"):
      from openpilot.starpilot.sidepod.tests.isolation.helpers import block_import  # installs the finder in this process too
      shim = block_import
    try:
      w.run()
      summarize(w, res)
      collect_uploads(w, res)
      w.athena.update(res.athena)                           # the athenad answers are part of the scanned set
      if plant == name:
        (Path(w.log_root) / "planted_by_the_cross_talk_check.txt").write_bytes(PLANT)
      res.items = scan.scan_set(w.scan_roots(), w.blobs())
      if (Path(w.pod_root)).exists():
        res.pod_root_files = sorted(str(p.relative_to(w.pod_root)) for p in Path(w.pod_root).rglob("*") if p.is_file())
      return res
    finally:
      if shim is not None:
        sys.meta_path[:] = [f for f in sys.meta_path if type(f).__name__ != "_Finder"]
        importlib.invalidate_caches()


def world_result(request, name: str) -> Result:
  """The Result of one configuration of the session's pool (worldpool.py): the worlds were started at collection time and run side by side."""
  require_pid_namespaces()       # a host that cannot make a PID namespace (the comma 4) skips
  pool = worldpool.session_pool(request.config)
  return Result(**pool.get(name))


@pytest.fixture(scope="session")
def w_pods(request):
  return world_result(request, "pods")


@pytest.fixture(scope="session")
def w_nopod(request):
  return world_result(request, "nopod")


@pytest.fixture(scope="session")
def w_branch(request):
  return world_result(request, "branch")


@pytest.fixture(scope="session")
def w_nofilter(request):
  """The pods world with the proclogd identity check answering "stock" for every process (the row filter removed, by a sitecustomize shim of the
  harness; no stock file is touched): the reference for what the filter takes out."""
  return world_result(request, "nofilter")


@pytest.fixture(scope="session")
def w_missing(request):
  return world_result(request, "missing")


def hits_text(hits, items=None):
  out = []
  for loc, tok in hits[:40]:
    ctx = ""
    data = (items or {}).get(loc)
    if data is not None:
      from openpilot.starpilot.sidepod.tests.isolation import scan as _s
      i = data.lower().find(tok.lower().encode())
      ctx = "   ..." + data[max(0, i - 120): i + 80].decode(errors="replace").replace("\n", " ") + "..."
    out.append(f"  {loc}: {tok}{ctx}")
  return "\n".join(out)


# ----------------------------------------------------------------------------------------------------------------------- W-SCAN
def test_w_scan_nothing_forbidden_in_the_uploadable_set(w_pods):
  hits = scan.find_tokens(w_pods.items)
  assert not hits, f"forbidden tokens in the uploadable set ({len(hits)}):\n{hits_text(hits, w_pods.items)}\nprocLog rows: {sorted(set(w_pods.proc_leaks))[:12]}"


def test_w_scan_no_pod_usb_entry_in_any_device_state(w_pods):
  assert w_pods.usb_states, "no deviceState in the logs"
  assert scan.usb_pod_entries(w_pods.usb_states) == []


def test_w_scan_no_pod_event_in_rlog_or_qlog(w_pods):
  from openpilot.cereal.services import SERVICE_LIST
  assert not {t for t in w_pods.event_types if t.lower().startswith("pod") or t in {s for s in SERVICE_LIST if s.lower().startswith("pod")}}
  assert "deviceState" in w_pods.event_types and "initData" in w_pods.event_types


def test_w_scan_the_pod_stack_really_ran(w_pods):
  """Positive control: the pod tree holds pod data (else the scan proves nothing), outside both uploadable roots."""
  assert w_pods.pod_root_files, "nothing under the pod root: the pod stack did not run"


def test_w_scan_the_factory_record_flowed_through_the_pod_stack_and_stayed_in_the_pod_tree(w_pods):
  """Positive control for the factory record (POD_FACTORY_CAL.md 3.7): both pods served one in HELLO, podlinkd published it in podLinkState and podlogd kept it
  in the pod's own log, so the pod tree holds its jig id and its header; the uploadable set holds neither (the same scan as above, shown for these two tokens)."""
  assert FACTORY_JIG.encode() in w_pods.pod_log_text, "the record never reached the pod log: the world does not exercise the new data path"
  assert FACTORY_MAGIC.encode() in w_pods.pod_log_text
  leaks = [k for k, v in w_pods.items.items() if FACTORY_JIG.lower().encode() in v.lower() or FACTORY_MAGIC.encode() in v]
  assert not leaks, f"the factory record is in an uploadable item: {leaks[:5]}"


def test_w_scan_both_pods_linked_through_podlinkd(w_pods):
  """Positive control for the LINK itself: podlogd saw a podLinkState message that lists each fake pod (a pod is listed only while linked), so the
  pod-side tests did not run against dead fake pods (they were once killed by the supervisor's reap at its start and nothing noticed)."""
  assert sorted(w_pods.pod_serials) == sorted(SERIALS), f"podLinkState named {w_pods.pod_serials}, expected both {list(SERIALS)}: a pod never linked"


def test_w_scan_scanner_self_test(w_pods):
  """One pod token planted in each kind of file must fail the scan at that place."""
  for loc in (next(k for k in w_pods.items if k.endswith("rlog.zst")), next(k for k in w_pods.items if k.endswith("qlog.zst")),
              next(k for k in w_pods.items if "boot/" in k), next(k for k in w_pods.items if k.startswith("swaglog/")), next(k for k in w_pods.items if k.startswith("athena/")),
              next((k for k in w_pods.items if "crash/" in k), "sdk")):
    for tok in (SERIALS[0], "podlinkd", "idVendor=2207", "SidePodPreferences", FACTORY_JIG, FACTORY_MAGIC):
      planted = dict(w_pods.items)
      planted[loc] = planted[loc] + tok.encode()
      assert (loc, next(t for t, _ in FORBIDDEN if t.lower() in tok.lower() or tok.lower() in t.lower())) in scan.find_tokens(planted) or \
        any(h[0] == loc for h in scan.find_tokens(planted)), f"scanner missed {tok} planted in {loc}"


# ---------------------------------------------------------------------------------------------------------------------- canaries
def stock_channels(res: Result) -> dict[str, bool]:
  """Each stock channel must carry its STOCKCANARY_ (the filters do not over-block, the scan looks in the right place)."""
  boot = " ".join(res.boot_texts)
  crash_blob = b"".join(v for k, v in res.items.items() if "/crash/" in k or k.startswith("log_root/crash/"))
  return {
    "swaglog files": STOCK_CANARY in res.swaglog_text,
    "rlog logMessage": any(k == "logMessage" and STOCK_CANARY in t for k, t in res.log_texts),
    "rlog errorLogMessage": any(k == "errorLogMessage" and STOCK_CANARY in t for k, t in res.log_texts),
    "initData param": any(STOCK_CANARY.encode() in v for k, v in res.items.items() if k.endswith("rlog.zst")),
    "usbState": any(STOCK_CANARY in d["product"] for devices in res.usb_states for d in devices),
    "crash/ python": STOCK_CANARY.encode() in crash_blob and any(n.endswith(".log") for n in res.crash_names),
    "crash/ tombstone": any("loggerd" in n for n in res.crash_names),
    "bootlog launch log": f"{STOCK_CANARY}launch" in boot,
    "bootlog pstore": f"{STOCK_CANARY}pstore" in boot,
    "bootlog journal": "Started comma.service" in boot,
    "athenad": b"STOCKCANARY_usb" in res.items.get("athena/getMessage/deviceState", b"") or STOCK_CANARY.encode() in res.items.get("athena/getMessage/deviceState", b""),
    "terminal": b"logmessaged" in res.terminal,
    "sdk": STOCK_CANARY in json.dumps(res.sdk),
  }


@pytest.mark.parametrize("world", ["w_pods", "w_nopod", "w_branch", "w_missing"])
def test_canaries_every_stock_channel_is_present(request, world):
  res = request.getfixturevalue(world)
  missing = [k for k, ok in stock_channels(res).items() if not ok]
  assert not missing, f"{world}: stock channels without their canary: {missing}"


# ---------------------------------------------------------------------------------------------------------------------- W-CRASH
def test_w_crash_stock_crash_files_only_in_crash_dir(w_pods, w_nopod):
  stock_only = [n for n in w_pods.crash_names if not re.search(r"loggerd|\.log$|error\.txt|\.lock$", n)]
  assert not stock_only, f"unexpected files in crash/: {stock_only}"
  assert len(w_pods.pod_crash_files) >= 3, f"pod crashes (1 python, 2 native) belong in <pod root>/crash/: {w_pods.pod_crash_files}"
  assert not [n for n in w_nopod.pod_crash_files]


def test_w_crash_the_sdk_saw_only_stock_crashes(w_pods):
  sdk = json.dumps(w_pods.sdk)
  assert STOCK_CANARY in sdk
  assert scan.find_tokens({"sdk": sdk.encode()}) == []


# ----------------------------------------------------------------------------------------------------------------------- W-BOOT
def test_w_boot_bootlog_is_clean_and_keeps_the_stock_lines(w_pods, w_nopod):
  assert w_pods.boot_texts, "no bootlog"
  boots = {f"boot{i}": t.encode() for i, t in enumerate(w_pods.boot_texts)}
  hits = scan.find_tokens(boots)
  assert not hits, hits_text(hits, boots)
  expected = [ln for ln in World._corpus_input("clean.txt", False).splitlines() if ln]
  joined = "\n".join(w_pods.boot_texts)
  assert all(ln in joined for ln in expected), [ln for ln in expected if ln not in joined]


# ----------------------------------------------------------------------------------------------------------------------- W-FAULT
def test_w_fault_a_failing_pod_api_never_reaches_a_stock_process(w_pods):
  out = w_pods.sdk.get("crasher_hook_fault_exit", "")
  assert "HOOK_OK" in out, f"the hook process did not run to the end:\n{out}"
  assert "exit 1 after capture" in out
  recorded = w_pods.sdk.get("sdk_hook_fault.jsonl", "")
  assert scan.find_tokens({"rec": recorded.encode()}) == [] and "stock_api" not in recorded


# ----------------------------------------------------------------------------------------------------------------------- W-DIFF
def test_w_diff_identifier_sets_do_not_change_with_a_pod(w_pods, w_nopod):
  assert w_pods.param_keys == w_nopod.param_keys, sorted(w_pods.param_keys ^ w_nopod.param_keys)
  assert w_pods.manager_names == w_nopod.manager_names, sorted(w_pods.manager_names ^ w_nopod.manager_names)
  extra = {n for n in w_pods.proc_names - w_nopod.proc_names if not re.fullmatch(r"Relay\(\d+\)", n)}      # WSL interop relays of the tool session: noise
  assert not [n for n in extra if n != "fakepod" and re.search(r"pod|supervisor", n, re.IGNORECASE)], sorted(extra)   # fakepod = the simulated pod HARDWARE (not a comma process)   # (other names are the host's own short-lived processes)
  stock_usb = lambda r: sorted({(d["vendorId"], d["productId"], d["product"]) for devs in r.usb_states for d in devs})  # noqa: E731
  assert stock_usb(w_pods) == stock_usb(w_nopod)
  strip = lambda names: sorted(re.sub(r"^\d{4}-\d\d-\d\d--\d\d-\d\d-\d\d(-\d+)?", "DATE", n) for n in names)  # noqa: E731
  from collections import Counter
  a, b = Counter(strip(w_pods.crash_names)), Counter(strip(w_nopod.crash_names))
  # the pods world also runs the `hook` and `hook_fault` crashers: stock-frame exceptions that stock code saves as stock crash logs (one each);
  # everything else in crash/ must be identical, and nothing may be missing
  assert not (b - a) and (a - b) == Counter({"DATE.log": 2}), f"crash/ only with pods: {dict(a - b)}; only without: {dict(b - a)}"
  assert w_pods.seg_files == w_nopod.seg_files
  assert len(w_pods.boot_names) == len(w_nopod.boot_names)
  assert w_pods.event_types - w_nopod.event_types == set(), sorted(w_pods.event_types - w_nopod.event_types)


def canary_lines(res: Result) -> int:
  return sum(res.swaglog_text.count(f"{STOCK_CANARY}{lvl}") for lvl in ("info", "warning", "error"))


# ---------------------------------------------------------------------------------------------------------------------- C-NOPOD
def test_c_nopod(w_nopod):
  assert not w_nopod.pod_root_files, "no pod: nothing under the pod root"
  left = [p for p in w_nopod.processes_after if re.search(r"sidepod\.supervisor|podlinkd|podlogd|podtrackd|podcalibd|podoutlined", p)]
  assert not left, left
  journal_in = w_nopod.journal
  boot = "".join(w_nopod.boot_texts)
  assert journal_in and journal_in in boot, "the bootlog changed text that has no pod content"
  assert scan.find_tokens(w_nopod.items) == [], hits_text(scan.find_tokens(w_nopod.items), w_nopod.items)


# ---------------------------------------------------------------------------------------------------------------------- C-BRANCH
def test_c_branch_a_pod_word_in_the_build_identity_changes_no_stock_logging(w_branch, w_nopod):
  words = [t for k, t in w_branch.log_texts if "words the sidepod branch" in t]
  assert words, "a stock line that names sidepod / SidePodPreferences / podlinkd was diverted away from logMessage"
  assert "words the sidepod branch" in w_branch.swaglog_text
  assert canary_lines(w_branch) > 0 and canary_lines(w_nopod) > 0
  assert len([1 for k, t in w_branch.log_texts if k == "errorLogMessage" and STOCK_CANARY in t]) >= 1
  assert w_branch.git_branches == {"sidepod"}, "initData.gitBranch is the build's branch name, never rewritten"


# ---------------------------------------------------------------------------------------------------------------------- C-MISSING
def test_c_missing_stock_processes_run_without_the_pod_package(w_missing):
  assert w_missing.log_texts, "logmessaged / loggerd did not run"
  assert "logmessaged" in w_missing.terminal.decode(errors="replace")
  assert {"deviceState", "managerState"} <= w_missing.event_types


# ---------------------------------------------------------------------------------------------------------------------- T-ATHENA
def test_t_athena_every_method_is_called_or_exempt(w_pods):
  unlisted = w_pods.dispatcher_methods - set(ATHENA_NO_ARG) - set(ATHENA_EXEMPT)
  assert not unlisted, f"athenad methods that the proof does not call and has not exempted (S13): {sorted(unlisted)}"
  stale = (set(ATHENA_NO_ARG) | set(ATHENA_EXEMPT)) - w_pods.dispatcher_methods
  assert not stale, f"the table lists methods athenad does not have: {sorted(stale)}"


def test_t_athena_get_message_refuses_every_pod_service_and_accepts_the_rest(w_pods):
  from openpilot.cereal.services import POD_SERVICES, SERVICE_LIST
  for s in SERVICE_LIST:
    answer = w_pods.athena[f"getMessage/{s}"]
    refused = isinstance(answer, str) and answer.startswith("refused")
    assert refused == (s in POD_SERVICES), f"{s}: {answer if refused else 'accepted'}"


def test_t_athena_pod_files_are_unreachable(w_pods):
  for k, v in w_pods.athena.items():
    if k.startswith("upload/"):
      assert isinstance(v, str) or v.get("enqueued", 0) == 0, (k, v)
  assert all("pod" not in n.lower() for n, _ in w_pods.athena["uploader"])


def test_t_athena_stream_bridge_names_no_pod_service():
  src = (Path(sys.modules["openpilot.system.athena.athenad"].__file__) if "openpilot.system.athena.athenad" in sys.modules
         else Path(importlib.import_module("openpilot.system.athena.athenad").__file__)).read_text()
  from openpilot.cereal.services import POD_SERVICES
  line = next(ln for ln in src.splitlines() if "post_stream_request(StreamRequestBody" in ln)
  assert not [s for s in POD_SERVICES if s in line]


# ----------------------------------------------------------------------------------------------------------------- W-DIFF: content (review 2, 5a / 5c / 5d)
# Normalisations of every content comparison below, all of them here, each with its reason. Anything not listed is compared as it is.
#   <TMP>      the world's sandbox directory (differs per world): in command lines, texts and values
#   DATE       a log / route date stamp (differs per run)
#   swaglog lines `starting ...` / `killing ...` (the manager's process start and stop lines): logged at the edges of the run; whether they reach logmessaged's socket is a race
#   digits     in swaglog texts: counters, pids, times (differ per run)
#   devnum, busnum        of a stock USB device: the harness numbers its fake sysfs entries in creation order, so a pod entry before the panda shifts the number
#                         (on a real bus the kernel does the same; it is hardware, not logging)
#   initData.commands     output of `df -h`, `uptime`, ... of the machine at that second; initData.wallTimeNanos: the clock
#   procLog "--pods" / "--words" flags: the stimulus helper is started with them in some worlds (the harness, not the stock stack)
#   procLog rows: only PERSISTENT rows are compared (present in at least 90 % of the world's procLog messages, not a zombie), keyed by (name,
#                 command line): pids, parents, times and memory differ per run; short-lived processes of the harness (crashers, shells) come and go
STOCK_ROW_SHARE = 0.9


def normalise(text: str, res: Result) -> str:
  text = text.replace(res.tmp, "<TMP>")
  if res.route:
    text = text.replace(res.route, "<ROUTE>")                 # the route id is 10 random hex digits per world: only it is masked, everything else stays strict
  text = re.sub(r"\d{4}-\d\d-\d\d--\d\d-\d\d-\d\d(--\d+)?", "DATE", text)
  return re.sub(r" --(pods|words)\b", "", text)


def steady_procLog(res: Result, file: str = "rlog") -> list:
  """The procLog messages taken BEFORE the manager's SIGTERM. At shutdown the manager stops its processes one at a time (up to 5 s each): logmessaged is
  SIGKILLed about 5 s after the SIGTERM while proclogd samples on for about 10 s, so the last 2-3 samples of every world lack logmessaged by design."""
  msgs = res.msgs[("procLog", file)]
  if not res.t_sigterm_ns:
    return msgs
  steady = [m for m in msgs if m["_t"] < res.t_sigterm_ns]
  print(f"STEADY procLog {file}: {len(steady)} samples before the SIGTERM, {len(msgs)} in all", flush=True)
  if file == "rlog":
    assert len(steady) >= 8, f"only {len(steady)} procLog samples before the manager's SIGTERM ({len(msgs)} in all): too few to prove anything"
  return steady


STOCK_DAEMONS = ("logmessaged", "proclogd")


def counted_procLog(res: Result, file: str = "rlog") -> list:
  """The steady samples from `t_steady_ns` on: every long-running process of the world is started and shows its own name and command line."""
  counted = [m for m in steady_procLog(res, file) if m["_t"] >= res.t_steady_ns]
  assert res.t_steady_ns and len(counted) >= 8, f"{len(counted)} procLog samples after the helpers were started (mark {res.t_steady_ns}): too few, or no mark"
  return counted


def assert_stock_daemons_in_every_steady_sample(res: Result, file: str = "rlog"):
  """The manager-run stock daemons logmessaged and proclogd are in EVERY counted procLog sample, with the same pid (100 %, not 90 %). Not before the mark:
  a daemon caught between its fork and its new title shows the manager's name there."""
  msgs = counted_procLog(res, file)
  for daemon in STOCK_DAEMONS:
    per_msg = [{p["pid"] for p in m.get("procs", []) if chr(p["state"]) != "Z" and (p["name"] == daemon or daemon in " ".join(p.get("cmdline", [])))} for m in msgs]
    common = set.intersection(*per_msg)
    assert common, f"{daemon} is not in every one of the {len(msgs)} procLog samples from the mark to the SIGTERM with one pid (rows per sample: {[len(s) for s in per_msg]})"


def persistent_rows(res: Result, file: str = "rlog"):
  """Counter of (name, normalised command line) of the processes that are present in nearly every counted procLog sample and were not a zombie at first sight
  (over all samples before the SIGTERM). A process is a (pid, start time). It counts once under EVERY name and command line it shows alive in the counted
  samples, so one that turns into another program shows; the names it had before the mark (the parent's, between fork and exec) do not count. One that is
  a zombie in all counted samples counts under what it last showed alive."""
  from collections import Counter
  assert_stock_daemons_in_every_steady_sample(res, file)
  counted = counted_procLog(res, file)
  seen, first, last_live, shown = Counter(), {}, {}, {}
  for m in steady_procLog(res, file):
    for p in m.get("procs", []):
      key = (p["pid"], p["startTime"])
      first.setdefault(key, p)
      row = (p["name"], normalise(" ".join(p.get("cmdline", [])), res))       # whole: POD_ROW must see all of it, wherever the tree lies
      alive = chr(p["state"]) != "Z"
      if alive:
        last_live[key] = row
      if m["_t"] >= res.t_steady_ns:
        seen[key] += 1
        if alive:
          shown.setdefault(key, set()).add(row)
  need = max(2, int(len(counted) * STOCK_ROW_SHARE))
  return Counter(row for key, p in first.items() if seen[key] >= need and chr(p["state"]) != "Z" for row in shown.get(key, {last_live[key]}))


POD_ROW = re.compile(r"pod|supervisor|cpp_canary|sleep")


def short(rows) -> dict:
  """rows of `persistent_rows` for a failure text: command lines cut, nothing else"""
  return {(name, cmd[:120]): n for (name, cmd), n in dict(rows).items()}


def test_w_diff_the_stock_procLog_rows_are_the_same_with_and_without_a_pod(w_pods, w_nopod):
  """Review 2, mutants X14 (every row dropped) and X15 (stock daemon rows dropped): the set AND the count of stock rows are equal."""
  a, b = persistent_rows(w_pods), persistent_rows(w_nopod)
  assert sum(b.values()) >= 6, f"too few stock rows to prove anything: {short(b)}"
  assert any(name == "logmessaged" or "logmessaged" in cmd for name, cmd in b) and any("proclogd" in cmd for name, cmd in b)
  assert a == b, f"only with pods: {short(a - b)}; only without: {short(b - a)}"


def test_w_diff_a_run_without_the_row_filter_differs_only_by_pod_rows(w_pods, w_nofilter):
  a, c = persistent_rows(w_pods), persistent_rows(w_nofilter)
  extra = c - a
  assert extra, "the filter-less run shows no extra row: the pod stack does not appear in procLog at all, so the filter is not exercised"
  assert not (a - c), f"rows of the normal run that the filter-less run lacks: {short(a - c)}"
  assert all(POD_ROW.search(name + " " + cmd) for name, cmd in extra), f"the filter takes out more than pod rows: {short(extra)}"
  assert any("podlinkd" in name for name, _ in extra) and any("cpp_canary" in name for name, _ in extra)


def supervisor_family(res: Result, file: str = "rlog") -> list[str]:
  """EVERY procLog row of every message, whatever its state or how long it lives, that is the pod supervisor or whose ancestry (the ppid chain
  inside the same message, and the ppid itself even when its row is absent) reaches it. Re-check 3, item 5a: the 90 % rule of persistent_rows
  cannot fail on a transient or zombie row, and a supervisor row cached as stock in all messages was not seen at all."""
  hits = []
  for i, m in enumerate(res.msgs[("procLog", file)]):
    rows = {p["pid"]: p for p in m.get("procs", [])}
    for pid, p in rows.items():
      cur, seen = p, set()
      while cur is not None and cur["pid"] not in seen:
        seen.add(cur["pid"])
        if cur["pid"] in res.supervisor_pids or cur["ppid"] in res.supervisor_pids or "sidepod.supervisor" in " ".join(cur.get("cmdline", [])):
          hits.append(f"{file}#{i} pid={pid} ppid={p['ppid']} state={chr(p['state'])} name={p['name']} cmd={' '.join(p.get('cmdline', [])[1:])[:100]}")
          break
        cur = rows.get(cur["ppid"])
  return hits


@pytest.mark.parametrize("file", ["rlog", "qlog"])
def test_w_diff_no_procLog_row_is_the_supervisor_or_descends_from_it(w_pods, file):
  assert w_pods.supervisor_pids, "the pod supervisor was not running when the world took its process snapshot: the proof saw nothing"
  if file == "rlog":
    assert_stock_daemons_in_every_steady_sample(w_pods, file)       # >= 8 samples and one proclogd pid in all of them: a proclogd that crashed can never pass this
  else:
    assert any(p["name"] == "proclogd" or "proclogd" in " ".join(p.get("cmdline", [])) for m in w_pods.msgs[("procLog", file)] for p in m.get("procs", [])), "no proclogd row in any qlog sample"
  hits = supervisor_family(w_pods, file)
  assert not hits, f"{len(hits)} procLog rows of the pod stack in {file} (transient rows and zombies count): {hits[:8]}"


def test_w_diff_the_supervisor_family_check_sees_the_rows_when_the_filter_is_removed(w_nofilter):
  """Positive control of the check above: with the row filter answering "stock" for every process, the supervisor and its children are found."""
  hits = supervisor_family(w_nofilter, "rlog")
  assert w_nofilter.supervisor_pids and any("sidepod.supervisor" in h for h in hits) and len(hits) >= 3, hits[:5]


JIFFY = 100                                              # clock ticks per second (procLog startTime = ticks / this; the sampler records ticks)


def pod_family_rows(res: Result, file: str = "rlog") -> list[str]:
  """Review rpl4 item 2. EVERY procLog row of every message that is a process the ancestry sampler (helpers/procwatch.py) recorded as a supervisor
  instance or a descendant of one, matched by pid AND start time. Independent of the logged rows: a grandchild whose parent row was filtered out,
  a zombie, a transient process and the children of a RESTARTED supervisor are found exactly like the persistent ones (supervisor_family above
  walks the parents inside one message from the pids of one `ps` snapshot and misses all of them)."""
  recorded = {d["pid"]: d for d in res.ancestry.get("descendants", [])}
  hits = []
  for i, m in enumerate(res.msgs[("procLog", file)]):
    for p in m.get("procs", []):
      d = recorded.get(p["pid"])
      if d is not None and abs(p["startTime"] - d["start"] / JIFFY) < 0.02:
        hits.append(f"{file}#{i} pid={p['pid']} ppid={p['ppid']} state={chr(p['state'])} name={p['name']} root={d['root']}")
  return hits


def test_w_ancestry_the_sampler_recorded_every_supervisor_instance_and_the_planted_processes(w_pods):
  """The sampler is only a proof if it saw the stack: the real supervisor with its children, both planted instances (the first one was killed at
  1.2 s), and each planted process below an instance, whatever became of its parent."""
  anc, plant = w_pods.ancestry, w_pods.plant
  assert set(plant) == {"i1", "c1", "g1", "g2", "i2", "c2"}, plant
  recorded = {d["pid"]: d for d in anc["descendants"]}
  sup_pids = {s["pid"] for s in anc["supervisors"]}
  assert {plant["i1"], plant["i2"]} <= sup_pids and len(sup_pids) >= 3, (sup_pids, plant)         # the real one and the two planted instances
  # a child is first seen between fork and exec under its parent's name: the sampler keeps every name a process has shown
  assert any("podlinkd" in d.get("comms", [d["comm"]]) for d in recorded.values()), "the real supervisor's children were not recorded"
  for role in ("c1", "g1", "g2", "c2"):
    assert plant[role] in recorded, (role, plant, sorted(recorded))
  assert recorded[plant["g1"]]["root"] == plant["i1"] and recorded[plant["g2"]]["root"] == plant["i1"] and recorded[plant["c2"]]["root"] == plant["i2"]


@pytest.mark.parametrize("file", ["rlog", "qlog"])
def test_w_ancestry_no_logged_procLog_row_is_a_recorded_descendant_of_any_supervisor_instance(w_pods, file):
  """Review rpl4 item 2: the pods world, real row filter. Planted transient grandchild, zombie grandchild and child of a restarted supervisor
  included: none of them, and no row of the real stack, is logged."""
  assert w_pods.ancestry["descendants"] and len(w_pods.msgs[("procLog", file)]) >= (2 if file == "rlog" else 1), "nothing recorded: the proof saw nothing"   # qlog keeps few procLog messages
  hits = pod_family_rows(w_pods, file)
  assert not hits, f"{len(hits)} logged procLog rows are processes of the pod stack in {file}: {hits[:8]}"


def test_w_ancestry_a_world_without_a_pod_records_no_descendant(w_nopod):
  assert w_nopod.ancestry.get("supervisors") == [] and w_nopod.ancestry.get("descendants") == [], w_nopod.ancestry


@pytest.mark.parametrize("role,what", [("g1", "a transient grandchild whose parent row is filtered out"), ("g2", "a zombie grandchild"),
                                       ("c2", "a child of the RESTARTED supervisor"), ("c1", "a child of a supervisor instance that is gone")])
def test_w_ancestry_positive_control_the_check_sees_each_planted_shape_when_the_filter_is_removed(w_nofilter, role, what):
  """The same check on the world with the row filter answering "stock" for every process: it must find every planted shape. (The parent-chain
  check above finds them only when a procLog sample happens to fall in the 1.2 s in which the first instance is alive: a matter of timing.)"""
  pid = w_nofilter.plant[role]
  hits = pod_family_rows(w_nofilter, "rlog")
  assert any(f"pid={pid} " in h for h in hits), f"{what} (pid {pid}) is not found; found: {hits[:6]}"


def stock_usb_content(res: Result):
  last = res.msgs[("deviceState", "rlog")][-1]
  devices = [{k: v for k, v in d.items() if k not in ("devnum", "busnum")} for d in last["usbState"]["devices"]]
  return sorted(devices, key=lambda d: (d["vendorId"], d["productId"], d["product"]))


def test_w_diff_deviceState_content_is_the_same_with_and_without_a_pod(w_pods, w_nopod):
  assert normalise(json.dumps(stock_usb_content(w_pods), sort_keys=True), w_pods) == normalise(json.dumps(stock_usb_content(w_nopod), sort_keys=True), w_nopod)
  for res in (w_pods, w_nopod):
    assert any(STOCK_CANARY in d["product"] for d in stock_usb_content(res)), "the stock device is missing"
  keep = lambda m: {k: v for k, v in m.items() if k not in ("usbState", "startedMonoTime")}  # noqa: E731
  assert keep(w_pods.msgs[("deviceState", "rlog")][-1]) == keep(w_nopod.msgs[("deviceState", "rlog")][-1])


def test_w_diff_initData_content_is_the_same_with_and_without_a_pod(w_pods, w_nopod):
  a, b = w_pods.msgs[("initData", "rlog")][0], w_nopod.msgs[("initData", "rlog")][0]
  drop = ("commands", "wallTimeNanos", "params")
  assert {k: normalise(repr(v), w_pods) for k, v in a.items() if k not in drop} == {k: normalise(repr(v), w_nopod) for k, v in b.items() if k not in drop}
  pa = {e["key"]: normalise(repr(e["value"]), w_pods) for e in a["params"]["entries"]}
  pb = {e["key"]: normalise(repr(e["value"]), w_nopod) for e in b["params"]["entries"]}
  assert pa == pb, {k: (pa.get(k), pb.get(k)) for k in set(pa) | set(pb) if pa.get(k) != pb.get(k)}
  assert {e["key"] for e in a["commands"]["entries"]} == {e["key"] for e in b["commands"]["entries"]}


def test_w_diff_managerState_content_is_the_same_with_and_without_a_pod(w_pods, w_nopod):
  state = lambda r: sorted((p["name"], bool(p.get("shouldBeRunning")), bool(p.get("running"))) for p in r.msgs[("managerState", "rlog")][-1]["processes"])  # noqa: E731
  assert state(w_pods) == state(w_nopod)
  assert ("logmessaged", True, True) in state(w_pods)


def swaglog_texts(res: Result) -> set:
  out = set()
  for rec in res.swaglog_records:
    msg = rec.get("msg", rec.get("msg$s"))
    # "sending signal " is the same shutdown race as "killing ": whether the line still reaches logmessaged depends on the order of the teardown
    if isinstance(msg, str) and msg.startswith(("starting ", "killing ", "sending signal ")):
      continue                 # the manager's "starting python <process>" line is logged when the process starts: whether it precedes logmessaged's socket is a startup race
    text = re.sub(r"\d+(\.\d+)?", "#", normalise(msg if isinstance(msg, str) else json.dumps(msg, sort_keys=True, default=repr), res))
    out.add((rec.get("levelnum"), rec.get("filename"), rec.get("funcName"), text))
  return out


def test_w_diff_stock_swaglog_texts_are_the_same_with_and_without_a_pod(w_pods, w_nopod):
  """The design's comparison of the stock swaglog TEXTS (times, pids and counters removed): equal sets, so a pod changes neither a stock line nor adds one."""
  a, b = swaglog_texts(w_pods), swaglog_texts(w_nopod)
  assert len(b) >= 4 and any(STOCK_CANARY in t[3] for t in b)
  assert a == b, f"only with pods: {sorted(a - b)}; only without: {sorted(b - a)}"


def swaglog_ctxs(res: Result) -> set:
  """The `ctx` object of every stock swaglog record (daemon, dongle id, build identity, device ...), normalised like the texts; keyed with the
  record's file and function so a context added to ONE kind of line shows."""
  out = set()
  for rec in res.swaglog_records:
    msg = rec.get("msg", rec.get("msg$s"))
    # "sending signal " is the same shutdown race as "killing ": whether the line still reaches logmessaged depends on the order of the teardown
    if isinstance(msg, str) and msg.startswith(("starting ", "killing ", "sending signal ")):
      continue
    ctx = rec.get("ctx")
    text = re.sub(r"\d+(\.\d+)?", "#", normalise(json.dumps(ctx, sort_keys=True, default=repr), res))
    out.add((rec.get("filename"), rec.get("funcName"), text))
  return out


def test_w_diff_stock_swaglog_ctx_is_the_same_with_and_without_a_pod(w_pods, w_nopod):
  """Re-check 3, item 5b: the swaglog `ctx` of every stock line (set per file / function) is equal: a pod adds no key and no value to it."""
  a, b = swaglog_ctxs(w_pods), swaglog_ctxs(w_nopod)
  assert len(b) >= 3 and {t[0] for t in b} >= {"tombstoned.py"}, f"too few contexts to prove anything: {sorted(b)[:4]}"      # the stock swaglog ctx is mostly empty: any key a pod added shows
  assert a == b, f"only with pods: {sorted(a - b)}; only without: {sorted(b - a)}"


# ---------------------------------------------------------------------------------------------------------------------- the C++ canary (X5)
def test_w_scan_a_cpp_pod_process_logs_to_the_pod_log_and_never_to_the_stock_logs(w_pods):
  """Review 2, mutant X5: a C++ pod process that logs through common/swaglog.cc (the path podlinkd uses). Positive control: its lines are in the pod
  tree; the stock channels (swaglog files, rlog, qlog, terminal) have none of them."""
  assert b"cpp canary" in w_pods.pod_log_text, "the C++ pod canary's lines are not in the pod log: the canary did not run or logged elsewhere"
  assert not [k for k, v in w_pods.items.items() if b"cpp canary" in v], "a C++ pod log line reached an uploadable location"


# ------------------------------------------------------------------------------------------- small grey pictures (grey.h)
@pytest.fixture(scope="session")
def w_grey(request):
  """The pods world with the outline learner's switch on and a stand-in learner asking for pictures (helpers/grey_learner.py)."""
  return world_result(request, "grey")


def test_w_grey_pictures_were_really_delivered(w_grey):
  """Without this the other w_grey tests mean nothing."""
  facts = w_grey.grey["facts"]
  assert facts.get("pictures") and facts["marked"] and not facts["bad"], facts
  assert w_grey.grey["learners"] == [], "the stand-in must be the only writer of request files"
  assert w_grey.grey["held"], "the supervisor did not start its learner slot, or something else than the idle stand-in runs in it"
  starts = [line for line in w_grey.grey["starts"] if line.startswith("start ")]
  ends = re.findall(rb"podoutlined (?:exited with|is dead with) -?\d+", w_grey.pod_log_text)
  assert len(starts) == 1, f"the learner slot starts once (between two starts nothing holds it): {w_grey.grey['starts']}, exit codes: {ends}"
  assert {k.rsplit(".", 1)[0] for k in facts["pictures"]} == set(SERIALS), facts
  assert w_grey.grey["asked"] > 0 and sum(p["delivered"] for p in w_grey.grey["pods"]) > 0, w_grey.grey["pods"]


def test_w_grey_nothing_of_a_picture_is_uploadable(w_grey):
  hits = scan.find_tokens(w_grey.items)
  assert not hits, hits_text(hits, w_grey.items)
  offered = json.dumps(w_grey.athena.get("uploader", []), default=str)
  assert ".pic" not in offered and "sidepod_grey" not in offered, offered


def test_w_grey_no_picture_in_the_pod_log_tree(w_grey):
  assert w_grey.pod_root_files, "nothing was recorded at all"
  assert not [f for f in w_grey.pod_root_files if f.endswith((".pic", ".pic.tmp", ".req"))], w_grey.pod_root_files
  assert GREY_MARK.encode() not in w_grey.pod_log_text


def test_w_grey_nothing_is_left_in_shared_memory(w_grey):
  assert w_grey.grey["folder_after"] and w_grey.grey["left"] == [], w_grey.grey


def test_w_grey_the_pods_outline_stays_in_memory(w_grey):
  """The same switch opens the exchange with the learner on the pod: speed and context go out, status and line come back into the
  memory folder, and none of it is in anything uploadable (the folder's name is a forbidden token, checked above)."""
  g = w_grey.grey
  assert all(n > 0 for n in g["outline_sent"]), g
  assert g["facts"]["outline"] == sorted(f"{s}.outline" for s in SERIALS), g["facts"]
  assert g["outline_left"] == [], g["outline_left"]
  assert not [f for f in w_grey.pod_root_files if f.endswith((".outline", ".outline.tmp", ".context"))], w_grey.pod_root_files
  assert "sidepod_outline" not in json.dumps(w_grey.athena.get("uploader", []), default=str)


def test_w_grey_with_the_switch_off_the_pods_outline_is_untouched(w_pods):
  g = w_pods.grey
  assert g["outline_sent"] == [0] * len(g["outline_sent"]) and not g["outline_folder"] and g["outline_left"] == [], g


def test_w_grey_with_the_switch_off_nothing_of_the_feature_appears(w_pods):
  """The pods of every world offer the pictures; only the switch differs."""
  g = w_pods.grey
  assert not g["folder"] and not g["folder_after"] and g["asked"] == 0 and g["facts"] == {}, g
  assert g["pods"] and all(set(p.values()) == {0} for p in g["pods"]), g["pods"]
  assert not [f for f in w_pods.pod_root_files if f.endswith(".pic")]
