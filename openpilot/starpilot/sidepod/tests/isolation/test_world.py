"""The world tests of the upload-isolation proof (design 8.3 / 8.4): W-SCAN, W-CRASH, W-BOOT, W-FAULT, W-DIFF, canaries, scanner self-test,
C-NOPOD, C-BRANCH, C-MISSING, T-ATHENA. One session fixture per world (pods / no pods / branch `sidepod` / pod package missing): about
12 s of drive each with the real sinks. See world.py for what is real.
"""
import importlib
import json
import re
import sys
from dataclasses import dataclass, field
from pathlib import Path

import pytest

from openpilot.starpilot.sidepod.tests.isolation import scan
from openpilot.starpilot.sidepod.tests.isolation.tokens import FORBIDDEN, SERIALS, STOCK_CANARY
from openpilot.starpilot.sidepod.tests.isolation.world import World
from openpilot.tools.lib.logreader import LogReader

CHANNELS = ("log_root/", "swaglog/")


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
                             if re.search(r"podlogd|podtrackd|podlinkd|supervisor", p.name + " ".join(p.cmdline))]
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
  res.pod_crash_files = [f for f in res.pod_root_files if f.startswith("crash/")]
  res.sdk = dict(w.sdk_records)
  res.processes_after = w.ps_snapshot.splitlines()
  res.terminal = w.terminal
  res.journal = (w.tmp / "journal.txt").read_text() if (w.tmp / "journal.txt").exists() else ""
  from openpilot.starpilot.connect.provider import cloudlog_root
  res.swaglog_text = "".join(p.read_text(errors="replace") for p in sorted(Path(cloudlog_root()).glob("swaglog.*")))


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


def build(tmp_path_factory, name, **kw) -> Result:
  tmp = tmp_path_factory.mktemp(name)
  shim = None
  res = Result(items={})
  with World(tmp, live_hook=lambda w: collect_athena(w, res), **kw) as w:
    if kw.get("missing"):
      from openpilot.starpilot.sidepod.tests.isolation.helpers import block_import  # installs the finder in this process too
      shim = block_import
    try:
      w.run()
      summarize(w, res)
      collect_uploads(w, res)
      w.athena.update(res.athena)                           # the athenad answers are part of the scanned set
      res.items = scan.scan_set(w.scan_roots(), w.blobs())
      if (Path(w.pod_root)).exists():
        res.pod_root_files = sorted(str(p.relative_to(w.pod_root)) for p in Path(w.pod_root).rglob("*") if p.is_file())
      return res
    finally:
      if shim is not None:
        sys.meta_path[:] = [f for f in sys.meta_path if type(f).__name__ != "_Finder"]
        importlib.invalidate_caches()


@pytest.fixture(scope="session")
def w_pods(tmp_path_factory):
  return build(tmp_path_factory, "pods", pods=True)


@pytest.fixture(scope="session")
def w_nopod(tmp_path_factory):
  return build(tmp_path_factory, "nopod", pods=False)


@pytest.fixture(scope="session")
def w_branch(tmp_path_factory):
  return build(tmp_path_factory, "branch", pods=True, branch="sidepod", origin="github.com/x/sp-sidepod", words=True)


@pytest.fixture(scope="session")
def w_missing(tmp_path_factory):
  return build(tmp_path_factory, "missing", pods=False, missing=True)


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


def test_w_scan_scanner_self_test(w_pods):
  """One pod token planted in each kind of file must fail the scan at that place."""
  for loc in (next(k for k in w_pods.items if k.endswith("rlog.zst")), next(k for k in w_pods.items if k.endswith("qlog.zst")),
              next(k for k in w_pods.items if "boot/" in k), next(k for k in w_pods.items if k.startswith("swaglog/")), next(k for k in w_pods.items if k.startswith("athena/")),
              next((k for k in w_pods.items if "crash/" in k), "sdk")):
    for tok in (SERIALS[0], "podlinkd", "idVendor=2207", "SidePodPreferences"):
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
  hits = scan.find_tokens({f"boot{i}": t.encode() for i, t in enumerate(w_pods.boot_texts)})
  assert not hits, hits_text(hits)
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
  left = [p for p in w_nopod.processes_after if re.search(r"sidepod\.supervisor|podlinkd|podlogd|podtrackd", p)]
  assert not left, left
  journal_in = w_nopod.journal
  boot = "".join(w_nopod.boot_texts)
  assert journal_in and journal_in in boot, "the bootlog changed text that has no pod content"
  assert scan.find_tokens(w_nopod.items) == [], hits_text(scan.find_tokens(w_nopod.items))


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
