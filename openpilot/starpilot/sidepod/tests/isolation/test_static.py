"""Static, table-driven tests of the upload-isolation proof (design 8.1): milliseconds, and they make new things fail by default.

T-SVC, T-PARAM, T-PROC, T-IMPORT, T-FLOW, T-GEN, T-BOUNDARY, T-RELEASE, T-SINKHASH.
"""
import ast
import os
import hashlib
import importlib
import json
import re
import subprocess
import sys
import types
from pathlib import Path

import pytest

from openpilot.common.basedir import BASEDIR
from openpilot.starpilot.sidepod.tests.isolation.tokens import FORBIDDEN

OP = Path(BASEDIR) / "openpilot"
POD = OP / "starpilot" / "sidepod"
SOURCE_SUFFIXES = (".py", ".cc", ".h", ".cpp", ".hpp", ".pyx")


def pod_files(suffixes=SOURCE_SUFFIXES):
  """Every source file of the pod package that is product code (not tests, not generated, not build output)."""
  return [p for p in POD.rglob("*") if p.suffix in suffixes and "tests" not in p.parts and "__pycache__" not in p.parts
          and "vendor" not in p.parts and "native_golden" not in p.parts]


GENERATED = {"cereal/services.h"}                              # `python services.py > services.h` at build time


def other_files(suffixes=(".py", ".cc", ".h", ".cpp", ".hpp", ".pyx")):
  """Source files outside the pod package, of the stock tree and the fork (no tests, no vendored repos, no web assets)."""
  out = []
  for p in OP.rglob("*"):
    if p.suffix not in suffixes or not p.is_file():
      continue
    rel = p.relative_to(OP)
    if rel.parts[0] == "starpilot" and rel.parts[1:2] == ("sidepod",):
      continue
    if any(part in ("tests", "test", "__pycache__", "node_modules", "web") for part in rel.parts) or rel.name.startswith("test_"):
      continue
    if rel.as_posix() in GENERATED or (rel.name.startswith("_") and p.suffix in (".cpp", ".h")):   # build products, not sources
      continue
    out.append(p)
  return out


def rel(p: Path) -> str:
  return str(p.relative_to(OP))


def registry():
  return importlib.import_module("openpilot.common.pod_isolation")


# ------------------------------------------------------------------------------------------------------------------- T-SVC
def test_svc_pod_services_are_never_logged():
  from openpilot.cereal.services import POD_SERVICES, SERVICE_LIST
  assert POD_SERVICES and POD_SERVICES <= set(SERVICE_LIST)
  for name in POD_SERVICES:
    assert not SERVICE_LIST[name].should_log and SERVICE_LIST[name].decimation is None, f"{name} would reach rlog / qlog"


BENCH_TOOLS = "starpilot/sidepod/tools/"


def published_services() -> dict[str, set[str]]:
  """{service: {files}} that pod code publishes: PubMaster([...]) / pub_sock(...) / new_message(...) in Python, PubMaster({...}) in C++."""
  found: dict[str, set[str]] = {}
  for p in pod_files():
    if rel(p).startswith(BENCH_TOOLS):       # development-only tools, stripped from a release: judged by test_svc_bench_tools_are_stripped_and_publish_only_a_standing_car
      continue
    text = p.read_text(errors="replace")
    names: set[str] = set()
    if p.suffix == ".py":
      for node in ast.walk(ast.parse(text)):
        if isinstance(node, ast.Call):
          fn = node.func.attr if isinstance(node.func, ast.Attribute) else getattr(node.func, "id", "")
          if fn in ("PubMaster", "pub_sock", "new_message") and node.args:
            for sub in ast.walk(node.args[0]):
              if isinstance(sub, ast.Constant) and isinstance(sub.value, str):
                names.add(sub.value)
    else:
      for m in re.finditer(r"PubMaster\s*\(\s*\{([^}]*)\}", text):
        names |= set(re.findall(r'"(\w+)"', m.group(1)))
    for n in names:
      if re.fullmatch(r"[a-z][A-Za-z0-9]*", n) and n not in ("pods",):
        found.setdefault(n, set()).add(rel(p))
  return found


def test_svc_bench_tools_are_stripped_and_publish_only_a_standing_car():
  """sidepod/tools/ is development-only: the release policy lists it as a forbidden path, and the one stock service it publishes is carState (a parked car)"""
  import json
  policy = json.loads((Path(__file__).resolve().parents[5] / "tools/release/sidepod_release_policy.json").read_text())
  assert any(i["id"] == "bench-tools" and "openpilot/starpilot/sidepod/tools/**" in i["globs"] for i in policy["forbidden_paths"])
  tools = [p for p in pod_files() if rel(p).startswith(BENCH_TOOLS) and p.suffix == ".py"]
  others = [p for p in (Path(__file__).resolve().parents[2] / "tools").rglob("*") if p.is_file() and p.suffix not in (".py", ".pyc") and "__pycache__" not in p.parts]
  assert not others, f"non-Python files in sidepod/tools/ are not scanned here: {others}"
  assert tools, "no bench tool found: the scan is broken"
  names = set()
  for p in tools:
    for node in ast.walk(ast.parse(p.read_text())):
      if isinstance(node, ast.Call) and (node.func.attr if isinstance(node.func, ast.Attribute) else getattr(node.func, "id", "")) in ("PubMaster", "pub_sock", "new_message") and node.args:
        names |= {sub.value for sub in ast.walk(node.args[0]) if isinstance(sub, ast.Constant) and isinstance(sub.value, str)}
  assert names == {"carState"}, names


def test_svc_pod_code_publishes_only_registered_services():
  from openpilot.cereal.services import POD_SERVICES, SERVICE_LIST
  pubs = {n: f for n, f in published_services().items() if n in SERVICE_LIST or n.startswith("pod")}
  assert pubs, "found no publisher: the scan is broken"
  rogue = {n: sorted(f) for n, f in pubs.items() if n not in POD_SERVICES}
  assert not rogue, f"pod code publishes services outside POD_SERVICES: {rogue}"


# ----------------------------------------------------------------------------------------------------------------- T-PARAM
PARAM_METHODS = {"get", "put", "get_bool", "put_bool", "remove", "get_int", "put_int", "get_float", "put_nonblocking", "put_bool_nonblocking",
                 "check_key", "get_default_value", "get_key_type", "get_key_flag"}
STOCK_KEYS_POD_MAY_READ = {"IsOffroad", "CurrentRoute", "IsMetric", "DongleId", "CarParamsPersistent"}      # CarParamsPersistent: start-up read of the car (podtrackd zone)


def param_keys_in(p: Path) -> set[str]:
  text = p.read_text(errors="replace")
  keys: set[str] = set()
  if p.suffix == ".py":
    for node in ast.walk(ast.parse(text)):
      if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute) and node.func.attr in PARAM_METHODS and node.args:
        recv = node.func.value                       # only a Params object: `params.get(..)`, `self._params.put(..)`, `Params().get(..)`; not a dict
        name = recv.id if isinstance(recv, ast.Name) else recv.attr if isinstance(recv, ast.Attribute) else \
          getattr(getattr(recv, "func", None), "id", "") if isinstance(recv, ast.Call) else ""
        if "param" not in name.lower():
          continue
        a = node.args[0]
        if isinstance(a, ast.Constant) and isinstance(a.value, str) and re.fullmatch(r"[A-Z][A-Za-z0-9]+", a.value):
          keys.add(a.value)
  else:
    keys |= set(re.findall(r'(?:params|Params\(\))\s*[.>-]+\s*\w+\(\s*"([A-Z][A-Za-z0-9]+)"', text))
  return keys


def test_param_pod_code_uses_only_prefixed_keys():
  used = {k: rel(p) for p in pod_files() for k in param_keys_in(p)}
  bad = {k: f for k, f in used.items() if not (k.startswith("SidePod") or k in STOCK_KEYS_POD_MAY_READ)}
  assert not bad, f"pod code uses Params keys without the SidePod prefix: {bad}"
  assert any(k.startswith("SidePod") for k in used), "found no pod key: the scan is broken"


def test_param_every_pod_key_is_dont_log():
  text = (OP / "common" / "params_keys.h").read_text()
  entries = re.findall(r'\{"(SidePod\w*)",\s*\{([^}]*)\}', text)
  assert len(entries) >= 5, entries
  assert [k for k, flags in entries if "DONT_LOG" not in flags] == []


def test_param_registry_agrees_with_the_key_table():
  iso = registry()
  keys = re.findall(r'\{"(\w+)",\s*\{', (OP / "common" / "params_keys.h").read_text())
  assert all(iso.is_pod_param(k) == k.startswith("SidePod") for k in keys)
  assert not iso.is_pod_param("sidepodlike") and not iso.is_pod_param("IsOffroad")


# ------------------------------------------------------------------------------------------------------------------ T-PROC
def test_proc_exe_names_equal_the_native_entries_of_the_supervisor():
  from openpilot.starpilot.sidepod import supervisor
  native = {p.cmdline[0].removeprefix("./") for p in supervisor.table() if hasattr(p, "cmdline")}
  assert set(registry().POD_EXE_NAMES) == native


def test_proc_process_config_has_no_pod_process():
  text = (OP / "system/manager/process_config.py").read_text()
  tree = ast.parse(text)
  for node in ast.walk(tree):
    if isinstance(node, ast.Call) and getattr(node.func, "id", "") in ("PythonProcess", "NativeProcess"):
      dump = ast.dump(node)
      assert "sidepod" not in dump.lower() and "pod_log_root" not in dump, f"pod process in process_config.py: line {node.lineno}"
  assert "podlogd" not in text and "podlinkd" not in text and "podtrackd" not in text and "podcalibd" not in text and "podoutlined" not in text


ENTRY_POINTS = ("starpilot/sidepod/podlog/podlogd.py", "starpilot/sidepod/supervisor.py", "starpilot/sidepod/podinspect/cli.py",
                "starpilot/sidepod/entry_podtrackd.py", "starpilot/sidepod/entry_podcalibd.py", "starpilot/sidepod/entry_podoutlined.py")


@pytest.mark.parametrize("entry", ENTRY_POINTS)
def test_proc_every_python_entry_point_checks_the_marker(entry):
  text = (OP / entry).read_text()
  assert re.search(r"(pod_isolation\.)?require_pod_process\(", text), f"{entry} starts without checking SIDEPOD_PROC"


def test_proc_podlinkd_main_checks_the_marker():
  assert "SIDEPOD_PROC" in (POD / "podlinkd" / "main.cc").read_text()


# ---------------------------------------------------------------------------------------------------------------- T-IMPORT
IMPORT_EXEMPT = {"starpilot/galaxy/sidepod_http.py",    # the pod's own local web UI (fork file, not a stock process); loaded lazily by server.py
                 # Display-only UI / starport files (commits 9cad2803a8, 785b5e1960): they read the pod's calibration / link state to DRAW it. Checked 2026-12-15:
                 # none is in the import closure of any stock upload / log program (uploader, athenad, logmessaged, proclogd, swaglog, tombstoned, sentry, deleter,
                 # hardwared, manager, process_config), and their importers are only the UI process (selfdrive/ui, starpilot/ui) and tools/simhil.
                 "starpilot/ui/onroad_pod_calibration.py", "starpilot/ui/sidepod_owner.py", "starpilot/ui/onroad_drive_render.py",
                 "starpilot/system/starport/birds_eye_hud.py", "starpilot/system/starport/projection_onroad.py"}


def imports_of(p: Path) -> set[str]:
  out = set()
  for node in ast.walk(ast.parse(p.read_text(errors="replace"))):
    if isinstance(node, ast.Import):
      out |= {a.name for a in node.names}
    elif isinstance(node, ast.ImportFrom) and node.module:
      out.add(node.module)
      out |= {f"{node.module}.{a.name}" for a in node.names}
  return out


def test_import_no_file_outside_the_pod_package_imports_it():
  bad = {}
  for p in other_files((".py",)):
    if rel(p) in IMPORT_EXEMPT or rel(p).startswith(("tools/", "scripts/")):
      continue
    hits = sorted(m for m in imports_of(p) if m.startswith("openpilot.starpilot.sidepod") and not m.startswith("openpilot.starpilot.sidepod.tests"))
    if hits:
      bad[rel(p)] = hits
  assert not bad, f"stock / fork files import the pod package directly (use pod_isolation.call): {bad}"


def test_import_registry_is_standard_library_only():
  allowed = set(sys.stdlib_module_names)
  p = OP / "common" / "pod_isolation.py"
  assert p.exists(), "common/pod_isolation.py does not exist"
  bad = {m for m in imports_of(p) if m.split(".")[0] not in allowed}
  assert not bad, bad


def test_import_pod_package_uses_neither_the_stock_logger_nor_sentry():
  bad = {}
  for p in pod_files((".py",)):
    if rel(p) == "starpilot/sidepod/podlog/log.py":
      continue
    hits = sorted(m for m in imports_of(p) if m.startswith(("openpilot.common.swaglog", "openpilot.system.sentry")))
    if hits:
      bad[rel(p)] = hits
  assert not bad, bad


# ------------------------------------------------------------------------------------------------------------------- T-RELMARK (re-check 3, 6b)
def test_release_markers_exist_in_the_isolation_sources():
  """The strings that device_release/ searches for in the committed binaries are really in the sources that get compiled into them."""
  from openpilot.starpilot.sidepod.tests.isolation.release_markers import DEVICE_BINARIES
  assert {e["path"] for e in DEVICE_BINARIES} >= {"system/loggerd/loggerd", "system/loggerd/bootlog"}
  for entry in DEVICE_BINARIES:
    text = "".join((OP / s).read_text(errors="replace") for s in entry["sources"])
    absent = [m for m in entry["markers"] if m not in text]
    assert not absent, f"{entry['path']}: marker strings {absent} are in none of {entry['sources']}: the device-release check would be blind"


def test_the_device_release_group_is_not_in_the_default_suite():
  r = subprocess.run([sys.executable, "-m", "pytest", "--collect-only", "-q", "-p", "no:cacheprovider", str(Path(__file__).parent / "device_release")],
                     capture_output=True, text=True, cwd=BASEDIR, env={k: v for k, v in os.environ.items() if k != "SIDEPOD_DEVICE_RELEASE"}, timeout=120)
  assert "test_device_release.py::" not in r.stdout, "the device release check is collected by default"
  r = subprocess.run([sys.executable, "-m", "pytest", "--collect-only", "-q", "-p", "no:cacheprovider", str(Path(__file__).parent / "device_release")],
                     capture_output=True, text=True, cwd=BASEDIR, env={**os.environ, "SIDEPOD_DEVICE_RELEASE": "1"}, timeout=120)
  assert "test_device_release.py::" in r.stdout, r.stdout[-800:] + r.stderr[-800:]


# ------------------------------------------------------------------------------------------------------------------- T-SVCH (re-check 3, 6a)
def test_svch_generated_services_header_is_not_stale():
  """`cereal/services.h` is a build product (gitignored; the scons rule `cereal/SConscript` runs `python3 cereal/services.py > services.h`). A header
  made before the pod services were added to `services.py` has every pod service with should_log true: the C++ loggerd would then record them in
  rlog / qlog. The default world builds loggerd through scons (which regenerates it), so only this test sees a non-scons build."""
  header = OP / "cereal" / "services.h"
  if not header.exists():
    pytest.skip("cereal/services.h is not built in this tree (scons creates it)")
  r = subprocess.run([sys.executable, str(OP / "cereal" / "services.py")], capture_output=True, text=True, cwd=BASEDIR, timeout=60,
                     env={**os.environ, "PYTHONPATH": os.pathsep.join(filter(None, [BASEDIR, os.environ.get("PYTHONPATH", "")]))})
  assert r.returncode == 0, r.stderr[-1500:]
  have, want = header.read_text(), r.stdout
  assert have == want, (f"STALE {header}: it differs from the output of `python3 cereal/services.py` (the scons rule's command). Regenerate it: "
                        f"`python3 cereal/services.py > cereal/services.h` or any scons build that depends on it. Lines only in the file: "
                        f"{sorted(set(have.splitlines()) - set(want.splitlines()))[:4]}; only in the generator: {sorted(set(want.splitlines()) - set(have.splitlines()))[:4]}")


# ------------------------------------------------------------------------------------------------------------- T-PROCTITLE (re-check 3, item 3)
# `setproctitle.getproctitle()` (also called by the stock `Ratekeeper.__init__`) rewrites the process title, which overwrites the memory that
# /proc/<pid>/environ reads: the marker disappears and the process looks stock (not reaped, listed in procLog). No pod process may call it.
BANNED_NAMES = {"setproctitle", "getproctitle", "Ratekeeper"}


def proctitle_violations(source: str) -> list[str]:
  """What in `source` (Python text) names or reaches the banned functions: imports of the module, any import / name / attribute / string of the
  banned names (a `from openpilot.common.realtime import Ratekeeper`, `realtime.Ratekeeper(...)`, `__import__("setproctitle")`)."""
  out = []
  for node in ast.walk(ast.parse(source)):
    if isinstance(node, ast.Import):
      out += [f"import {a.name}" for a in node.names if a.name.split(".")[0] in BANNED_NAMES]
    elif isinstance(node, ast.ImportFrom):
      if (node.module or "").split(".")[0] in BANNED_NAMES:
        out.append(f"from {node.module} import ...")
      out += [f"import {a.name}" for a in node.names if a.name in BANNED_NAMES]
    elif isinstance(node, ast.Name) and node.id in BANNED_NAMES:
      out.append(f"name {node.id}")
    elif isinstance(node, ast.Attribute) and node.attr in BANNED_NAMES:
      out.append(f"attribute {node.attr}")
    elif isinstance(node, ast.Constant) and isinstance(node.value, str) and node.value in BANNED_NAMES:
      out.append(f"string {node.value!r}")
  return out


@pytest.mark.parametrize("planted", [
  "import setproctitle\n", "from setproctitle import getproctitle\n", "from openpilot.common.realtime import Ratekeeper\n",
  "from openpilot.common import realtime\nr = realtime.Ratekeeper(20)\n", "x = __import__('setproctitle')\n",
  "import importlib\nm = importlib.import_module('setproctitle')\nm.getproctitle()\n"])
def test_proctitle_checker_finds_each_form(planted):
  assert proctitle_violations(planted), planted


def test_proctitle_no_pod_process_uses_setproctitle_or_ratekeeper():
  """Every product Python file of the pod package, including the trees of other work packages (tracker, calibration, link): reported, not edited."""
  bad = {rel(p): proctitle_violations(p.read_text(errors="replace")) for p in pod_files((".py",))}
  bad = {f: v for f, v in bad.items() if v}
  assert not bad, f"pod code that can wipe the SIDEPOD_PROC marker from /proc/<pid>/environ (no pod process may call setproctitle / getproctitle / Ratekeeper): {bad}"


def test_proctitle_pod_python_processes_use_the_pod_launcher():
  from openpilot.starpilot.sidepod import supervisor
  py = [p for p in supervisor.table() if type(p).__name__ == "PythonProcess"]
  assert py and all(getattr(p, "launcher", None) is supervisor.pod_launcher for p in py), "a pod Python process uses the stock launcher (it calls setproctitle)"


# ------------------------------------------------------------------------------------------------------------------ T-FLOW
# file -> (what it reads or names, where the result goes). A file outside the pod package that names a pod service, a `SidePod` key, the pod
# package or the registry must be here: an unlisted file fails, so a new reader is reviewed by whoever adds it.
POD_AWARE_FILES = {
  "cereal/services.py": ("the pod service table", "service list (never logged)"),
  "common/hardware/hw.h": ("the pod log socket (C++)", "pod processes' log datagrams"),
  "common/sidepod_release.h": ("release switch dev_getenv", "none: compiles a development env read to its default in a release"),
  "system/loggerd/logger.cc": ("is_pod_param", "erases SidePod* keys from the initData of rlog / qlog"),
  "system/loggerd/bootlog.cc": ("scrub", "pod lines / identity removed from the bootlog text and pstore"),
  "selfdrive/controls/lib/desire_helper.py": ("pod_blindspot input", "adds a lane-change block only (design Q3)"),
  "common/params_keys.h": ("SidePod* keys", "Params table; DONT_LOG on all"),
  "common/pod_isolation.py": ("the registry", "everything below"),
  "common/hardware/hw.py": ("the pod log socket", "pod processes' log datagrams"),
  "common/hardware/usb.py": ("USB identity", "drops the pod entry from usbState"),
  "system/manager/manager.py": ("pod_isolation.call(manager_tick / manager_stop)", "starts or stops the pod supervisor; nothing logged"),
  "system/manager/process_config.py": ("pod_isolation.call(prefs_enabled)", "jetlink exclusion: the hub port is the pods'"),
  "starpilot/system/starport/supervisor.py": ("pod_isolation.call(prefs_enabled)", "refuses wired StarPort while the pods are on; local Galaxy status only"),
  "system/proclogd.py": ("process identity", "drops pod rows from procLog"),
  "system/athena/athenad.py": ("POD_SERVICES", "getMessage validator excludes them"),
  "system/tombstoned.py": ("pod_isolation.take_tombstone", "moves a pod crash report to the pod tree"),
  "system/sentry.py": ("pod_isolation.take_exception", "moves a pod exception to the pod tree"),
  "selfdrive/modeld/modeld.py": ("podTracks, pod_isolation.call(blindspot_sample)", "desire helper: lane-change block (design Q3)"),
  "starpilot/galaxy/sidepod_http.py": ("the pod inspector", "local Galaxy only"),
  "starpilot/galaxy/server.py": ("sidepod_http", "local Galaxy only"),
  "starpilot/analytics/settings.py": ("Params with a settings row", "skips the SidePod prefix (design Q4)"),
  # reviewed 2026-12-14 (cfix item 9): the UI side of the pod display.  None of these imports the pod package (test_import_...): the stock UI processes
  # reach it only through starpilot/ui/pod_gateway.py -> pod_isolation.resolve -> sidepod.stock_api, which answers a default on ANY failure.
  "starpilot/ui/pod_gateway.py": ("pod_isolation.resolve of stock_api.ui_*", "default on any failure; failures go to the pod log only; draws nothing itself (a fixed unavailable pair as data)"),
  "starpilot/ui/sidepod_owner.py": ("pod status document (dict) from the gateway", "rows of the 3X System page on screen; writes nothing"),
  "starpilot/ui/runtime_app.py": ("builds SidePodOwner lazily", "adds the read-only Side pods rows to the System page"),
  "starpilot/system/starport/birds_eye_hud.py": ("pod statuses from the gateway (PodGeometry)", "draws the pod icon pair on screen"),
  "selfdrive/ui/ui_state.py": ("subscribes podLinkState / podCalibration / podTracks", "SubMaster of the UI process: receive-only, a missing service is just not received"),
  "tools/simhil/pods.py": ("PC simulator: publishes scripted pod messages", "dev tool, never on a device"),
  "tools/simhil/publisher.py": ("PC simulator: the pod service list", "dev tool, never on a device"),
  # display-only UI files added by the sidepod branch (not in the import closure of any stock upload / log program: see IMPORT_EXEMPT)
  "starpilot/ui/onroad_pod_calibration.py": ("pod calibration display", "drawn on screen only"),
  "starpilot/ui/onroad_drive_render.py": ("calibration_display", "drawn on screen only"),
  "starpilot/system/starport/projection_onroad.py": ("calibration_display", "drawn on screen only"),
}
FLOW_PATTERN = re.compile(r"sidepod|podlog|pod_isolation|POD_SERVICES|\bpod[A-Z][A-Za-z]+|SidePod|PodBlindspot", re.IGNORECASE)
FLOW_PATTERN_CASED = re.compile(r"\bpod[A-Z][A-Za-z]+|SidePod|POD_SERVICES|pod_isolation|[Pp]od[Bb]lindspot")


def test_flow_pod_aware_files_are_reviewed():
  found = {}
  for p in other_files():
    text = p.read_text(errors="replace")
    if FLOW_PATTERN.search(text) and (FLOW_PATTERN_CASED.search(text) or re.search(r"sidepod|podlog", text)):
      found[rel(p)] = FLOW_PATTERN.search(text).group(0)
  # pod_isolation.h / _gen.h / podscrub live beside the registry; the tables are the registry's C++ half
  unlisted = {f: w for f, w in found.items() if f not in POD_AWARE_FILES and not f.startswith("common/pod_isolation")}
  assert not unlisted, f"files that name pod things but are not in POD_AWARE_FILES (review them, then list them): {unlisted}"


# ------------------------------------------------------------------------------------------------------------------- T-GEN
def test_gen_header_equals_the_registry():
  out = subprocess.run([sys.executable, str(OP / "common/pod_isolation.py"), "--emit-header"], capture_output=True, text=True, check=True).stdout
  assert out == (OP / "common/pod_isolation_gen.h").read_text()


def test_native_names_are_derived_from_the_pod_tree_and_cover_every_built_artifact():
  """Review 2: `python3[..]: segfault ... in libpodtrack.so[..]` named a pod library the scrub did not know. The names come from what the pod tree
  declares and builds, found here by an independent walk (tokens.native_artifact_tokens) and compared with the registry's list and the C++ table."""
  from openpilot.starpilot.sidepod.tests.isolation.tokens import native_artifact_tokens
  iso = registry()
  declared, built = set(iso.native_names(False)), set(iso.native_names(True))
  independent = {t for t, _ in native_artifact_tokens()}
  assert {"podlinkd", "libpodtrack", "podtrack", "podtrack_bench"} <= declared, declared
  assert built <= declared, f"built artifacts that no SConscript / Makefile of the pod tree declares: {sorted(built - declared)}"
  assert independent <= built, f"native names found on disk that the registry does not know: {sorted(independent - built)}"
  header = (OP / "common/pod_isolation_gen.h").read_text()
  assert all(f'"{n}"' in header for n in declared)


# Review rpl4 item 5. The no-environment rule (pod_isolation.pid_is_pod) hides a process whose command name equals a pod native name, so such a name
# must never be the name of a stock process. Source of the third list: the process names that Ubuntu / systemd userspace and the comma's AGNOS image
# (an Ubuntu-based image; stock units: systemd, NetworkManager, ModemManager, weston, adbd, chrony ...) show in `ps` on the device, written by hand
# from those packages' standard daemon names (not read from a device: refresh it when a device is at hand). Kernel threads have no executable and
# cannot collide with an exec name, but their names are listed too.
SYSTEM_PROCESS_NAMES = (
  "systemd", "systemd-journald", "systemd-udevd", "systemd-logind", "systemd-resolved", "systemd-networkd", "systemd-timesyncd", "systemd-tmpfiles",
  "systemd-oomd", "dbus-daemon", "networkmanager", "modemmanager", "wpa_supplicant", "polkitd", "rsyslogd", "cron", "sshd", "ssh-agent", "agetty",
  "login", "bash", "dash", "python", "python3", "adbd", "weston", "chronyd", "ntpd", "gpsd", "dnsmasq", "hostapd", "irqbalance", "udevd", "init",
  "getty", "tmux", "screen", "sudo", "su", "busybox", "rkaiq_3a_server", "mmcqd", "kthreadd", "ksoftirqd", "kworker", "rcu_sched", "migration",
  "watchdog", "kswapd0", "jbd2", "flush", "kdevtmpfs", "netns", "khugepaged", "kcompactd0", "ecryptfs-kthrea", "wlan", "usbhid-ups", "udisksd",
  "avahi-daemon", "bluetoothd", "pulseaudio", "pipewire", "upowerd", "thermald", "lightdm", "Xorg", "xinit", "xhci_hcd", "dwc3-gadget")


def stock_process_names() -> dict[str, str]:
  """{lower-case name: where it comes from}: the manager's process list (names, module tails, native commands), every executable / shared library
  binary of the stock tree (outside the pod package), and SYSTEM_PROCESS_NAMES."""
  out: dict[str, str] = {n.lower(): "system process list" for n in SYSTEM_PROCESS_NAMES}
  tree = ast.parse((OP / "system/manager/process_config.py").read_text())
  for node in ast.walk(tree):
    if not (isinstance(node, ast.Call) and getattr(node.func, "id", "").endswith("Process") and node.args):
      continue
    strings = [a.value for a in node.args if isinstance(a, ast.Constant) and isinstance(a.value, str)]
    strings += [e.value for a in node.args if isinstance(a, ast.List) for e in a.elts if isinstance(e, ast.Constant) and isinstance(e.value, str)]
    for s in strings:
      for part in (s, s.rsplit(".", 1)[-1], os.path.basename(s)):
        out.setdefault(part.lower(), "manager process_config.py")
  skip = {".git", "node_modules", "__pycache__", "web", ".host_runtime"}
  for base, dirs, files in os.walk(OP):
    if Path(base) == POD:
      dirs[:] = []
      continue
    dirs[:] = [d for d in dirs if d not in skip and Path(base, d) != POD]
    for fn in files:
      path = os.path.join(base, fn)
      if fn.endswith((".so", ".a")) or (not fn.endswith((".py", ".sh", ".o", ".os")) and os.access(path, os.X_OK) and registry()._is_elf(path)):
        stem = re.sub(r"\.(so|a)(\.[\d.]+)?$", "", fn).lower()
        out.setdefault(stem, "stock tree binary " + rel(Path(path)))
        out.setdefault(fn.lower(), "stock tree binary " + rel(Path(path)))
        # (on the source-build branch these products are not committed: the walk above finds only what a build left in the tree)
  # the products the stock SConscripts build, whether or not a build has run in this tree
  for base, dirs, files in os.walk(OP):
    dirs[:] = [d for d in dirs if d not in skip and Path(base, d) != POD]
    if "SConscript" not in files or Path(base) == POD:
      continue
    text = (Path(base) / "SConscript").read_text(errors="replace")
    for kind, name in re.findall(r"\.(Program|Library|StaticLibrary|SharedLibrary)\(\s*['\"]([\w./+-]+)['\"]", text):
      leaf = os.path.basename(re.sub(r"\.(cc|c|cpp)$", "", name))
      fn = {"Program": leaf, "Library": f"lib{leaf}.a", "StaticLibrary": f"lib{leaf}.a", "SharedLibrary": f"lib{leaf}.so"}[kind]
      where = "stock tree binary " + rel(Path(base) / os.path.dirname(name) / fn)
      out.setdefault(re.sub(r"\.(so|a)(\.[\d.]+)?$", "", fn).lower(), where)
      out.setdefault(fn.lower(), where)
  return out


def native_name_collisions(names) -> dict[str, str]:
  stock = stock_process_names()
  return {n: stock[n.lower()] for n in names if n.lower() in stock}


def test_no_pod_native_process_name_equals_a_stock_process_name():
  """Review rpl4 item 5: the pod names (`native_names()` and the registry's executables) against the manager's process list, every binary of the stock
  tree and a list of common system process names."""
  iso = registry()
  names = set(iso.native_names()) | set(iso.POD_EXE_NAMES)
  assert {"podlinkd", "podtrack"} <= names
  assert native_name_collisions(sorted(names)) == {}


def test_the_name_collision_check_sees_each_kind_of_stock_name():
  """Positive control: a pod name equal to a manager process, a stock binary or a system process is reported."""
  hits = native_name_collisions(["loggerd", "camerad", "SystemD-Journald", "networkmanager", "podlinkd"])
  assert set(hits) == {"loggerd", "camerad", "SystemD-Journald", "networkmanager"}, hits
  assert "manager process_config.py" in hits["loggerd"] and hits["networkmanager"] == "system process list"
  assert native_name_collisions(["bootlog", "liblogger"]) == {"bootlog": "stock tree binary system/loggerd/bootlog",
                                                              "liblogger": "stock tree binary system/loggerd/liblogger.a"}


# ------------------------------------------------------------------------------------------------------------------ T-BOUNDARY
def test_boundary_call_returns_the_default_on_every_failure(monkeypatch):
  iso = registry()
  name = "openpilot.starpilot.sidepod.stock_api"
  monkeypatch.delitem(sys.modules, name, raising=False)
  # the API module is missing
  monkeypatch.setattr(importlib, "import_module", lambda n, *a, **k: (_ for _ in ()).throw(ModuleNotFoundError(n)) if n == name else None)
  assert iso.call("anything", "D", 1) == "D"
  # it raises at import
  monkeypatch.setattr(importlib, "import_module", lambda n, *a, **k: (_ for _ in ()).throw(RuntimeError("boom at import")) if n == name else None)
  assert iso.call("anything", "D", 1) == "D"
  # a function raises
  broken = types.ModuleType(name)
  broken.f = lambda *a: (_ for _ in ()).throw(ValueError("pod bug"))
  monkeypatch.setattr(importlib, "import_module", lambda n, *a, **k: broken if n == name else None)
  assert iso.call("f", "D") == "D"
  # a missing function, and a working one
  assert iso.call("nothere", "D") == "D"
  broken.g = lambda x: x + 1
  assert iso.call("g", "D", 41) == 42


def test_boundary_stock_api_maps_no_pod_native_library():
  code = ("import openpilot.starpilot.sidepod.stock_api\nprint(''.join(open('/proc/self/maps')))")
  out = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, check=True, cwd=BASEDIR).stdout
  assert "starpilot/sidepod" not in out.replace("starpilot/sidepod/__pycache__", "") or ".so" not in "".join(
    ln for ln in out.splitlines() if "starpilot/sidepod" in ln)


# ------------------------------------------------------------------------------------------------------------------ T-RELEASE
def test_release_build_metadata_names_no_registry_identifier():
  from openpilot.common.version import get_build_metadata
  meta = get_build_metadata()
  text = f"{meta.channel} {meta.openpilot.git_origin}".lower()
  idents = [t for t, cs in FORBIDDEN if not cs and t not in ("/podlog", "pod_index") and re.fullmatch(r"[a-z0-9._:/=-]+", t.lower())]
  assert [t for t in idents if t.lower() in text] == []


# ---------------------------------------------------------------------------------------------------------------- T-SINKHASH
SINK_FILES = ("system/logmessaged.py", "system/manager/manager.py", "system/manager/process_config.py", "system/proclogd.py",
              "system/athena/athenad.py", "system/loggerd/bootlog.cc", "system/loggerd/logger.cc", "common/hardware/usb.py",
              "common/hardware/hw.py", "common/hardware/hw.h", "common/swaglog.py", "common/swaglog.cc", "system/tombstoned.py",
              "system/sentry.py", "cereal/services.py", "selfdrive/modeld/modeld.py", "system/loggerd/uploader.py", "system/loggerd/loggerd.cc",
              "system/hardware/hardwared.py", "system/loggerd/deleter.py")


def test_sinkhash_stock_sink_files_equal_the_gate_record():
  record = Path(__file__).with_name("sink_hashes.json")
  assert record.exists(), "sink_hashes.json is written by the mutation gate (mutations.py)"
  want = json.loads(record.read_text())
  have = {f: hashlib.sha256((OP / f).read_bytes()).hexdigest() for f in SINK_FILES}
  changed = sorted(f for f in have if want.get(f) != have[f])
  assert not changed, f"stock sink files changed since the mutation gate ran: rerun `python -m ...isolation.mutations`: {changed}"
