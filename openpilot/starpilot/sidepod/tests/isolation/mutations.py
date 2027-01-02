"""Mutation gate of the upload-isolation proof (design 8.5): every cut must be defended by at least one named test.

Applies ONE mutation at a time to the tree this module runs in (run it in a scratch copy: `./dev python -m
openpilot.starpilot.sidepod.tests.isolation.mutations`, i.e. the host work tree, never the owner's checkout), runs only the mapped tests, requires a
failure (or, for `expect="pass"`, requires that the tests still pass), restores the file, and at the end writes `sink_hashes.json` (read by T-SINKHASH).

  --fast     only mutations whose tests need no world run (seconds each)
  --world    only the others (a world run each: minutes; the C++ ones rebuild one host binary)
  --only M1a,M4   run these ids
  --write-hashes  write sink_hashes.json from the current tree (without running anything)
  --jobs N   run N cases at once (default 6, never more than 6 worlds on the machine: worldpool.py); each case runs in a private copy-on-write view of the tree (an overlay
             mount in a user namespace of its own), so the mutations of different cases never meet and the real tree is never edited. `--jobs 1` is the serial gate: one case at a
             time, edited in place, as before.
  --verdicts FILE  write {id: result, test that caught it} as JSON (the comparison of a parallel and a serial run)

Exit status 0 when every mutation behaves as expected. Uncaught mutations are listed with the reason; nothing is weakened to get green.
"""
import argparse
import concurrent.futures
import ctypes
import hashlib
import json
import os
import re
import shutil
import signal
import subprocess
import sys
import tempfile
import time
from dataclasses import dataclass, field
from pathlib import Path

from openpilot.common.basedir import BASEDIR
from openpilot.starpilot.sidepod.tests.cxx import cxx_command
from openpilot.starpilot.sidepod.tests.isolation.worldpool import NO_GRANT_FAILURE, STALE_GRANT_FAILURE

OP = Path(BASEDIR) / "openpilot"
S = "openpilot/starpilot/sidepod/tests/isolation/"
ST, SK, RG, SU, BL, WD = (S + n for n in ("test_static.py", "test_sinks.py", "test_registry.py", "test_supervisor.py", "test_bootlog.py", "test_world.py"))
SC = S + "test_scrub.py"
GREY = "openpilot/starpilot/sidepod/tests/test_podlinkd_grey.py"
THREE_TEST = "openpilot/starpilot/sidepod/tests/test_three_states.py"
OUTLINE_TEST = "openpilot/starpilot/sidepod/tests/test_outline_never_frees.py"
LINK, GREYH = "starpilot/sidepod/podlinkd/link.cc", "starpilot/sidepod/podlinkd/grey.h"
LC, MH, SN = (S + n for n in ("test_lane_change_diff.py", "test_modeld_hook.py", "test_scan.py"))


@dataclass
class M:
  id: str
  what: str
  edits: list                                   # [(file under openpilot/, old text or None (append), new text)]
  tests: list                                   # pytest arguments
  expect: str = "fail"                          # "fail": a mapped test must fail; "pass": the tests must still pass
  world: bool = False                           # needs a world run (minutes)
  design: str = ""
  group: str = ""                               # "grey": no edits of its own, it runs on the shared switchable build (GREY_SITES)
  result: str = field(default="", init=False)


MUTATIONS = [
  M("M1a", "swaglog_ipc() ignores the marker (Python)", [("common/hardware/hw.py", "    if pod_isolation.is_pod_process():  # SIDEPOD: pod processes log to the pod socket, never to logmessaged\n      return pod_isolation.pod_log_ipc()\n", "")],
    [SK + "::test_swaglog_ipc_switches_on_the_marker_python"], design="W-SCAN"),
  M("M1b", "swaglog_ipc() ignores the marker (C++)", [("common/hardware/hw.h", '    if (pod && std::string(pod) == "1") return std::string(pod_isolation_gen::kLogIpcBase) + Path::openpilot_prefix();\n', "")],
    [SK + "::test_swaglog_ipc_switches_on_the_marker_cpp"], design="W-SCAN"),
  M("M2", "a pod process added back to process_config.py", [("system/manager/process_config.py", "procs = [\n", 'procs = [\n  NativeProcess("podlinkd", "openpilot/starpilot/sidepod/podlinkd", ["./podlinkd"], lambda started, params, CP: True),\n')],
    [ST + "::test_proc_process_config_has_no_pod_process"], design="T-PROC, W-SCAN, W-DIFF"),
  M("M3", "proclogd row filter removed", [("system/proclogd.py", "if not pod_isolation.pid_is_pod(r['pid'])", "if True")],
    [SK + "::test_every_sink_keeps_its_pod_calls", WD + "::test_w_scan_nothing_forbidden_in_the_uploadable_set"], world=True, design="W-SCAN"),
  M("M4", "logger.cc erase removed", [("system/loggerd/logger.cc", "pod_isolation::is_pod_param(it->first) ? params_map.erase(it) : std::next(it)", "std::next(it)")],
    [SK + "::test_every_sink_keeps_its_pod_calls", WD + "::test_w_scan_nothing_forbidden_in_the_uploadable_set"], world=True, design="W-SCAN, W-DIFF"),
  M("M5", "DONT_LOG removed from one SidePod key", [("common/params_keys.h", '{"SidePodCalibration", {PERSISTENT | DONT_LOG, BYTES}}', '{"SidePodCalibration", {PERSISTENT, BYTES}}')],
    [ST + "::test_param_every_pod_key_is_dont_log"], design="T-PARAM"),
  M("M6a", "get_usb_state filter removed", [("common/hardware/usb.py", '    if pod_isolation.is_pod_usb(vendor_id, product_id, read(device / "manufacturer") or "", read(device / "product") or ""):\n      continue  # SIDEPOD: a pod is not reported (deviceState goes to rlog / qlog)\n', "")],
    [SK + "::test_usb_state_hides_a_pod_by_ids_or_strings"], design="W-SCAN, W-DIFF"),
  M("M6b", "ids removed from the registry (strings still match): the cut must still hold", [("common/pod_isolation.py", "POD_USB_IDS = ((0x2207, 0x0020),)", "POD_USB_IDS = ()")],
    [SK + "::test_usb_state_hides_a_pod_by_ids_or_strings", "-k", "pod1 or pod2"], expect="pass", design="must still pass"),
  M("M6c", "strings removed from the registry (ids still match): the cut must still hold", [("common/pod_isolation.py", 'POD_USB_STRINGS = ("pppilot side pod",)', "POD_USB_STRINGS = ()")],
    [SK + "::test_usb_state_hides_a_pod_by_ids_or_strings", "-k", "pod0 or pod2"], expect="pass", design="must still pass"),
  M("M7a", "take_exception call removed from sentry.py", [("system/sentry.py", "  if pod_isolation.take_exception(exc):  # SIDEPOD: a pod crash is stored in <pod root>/crash/, never in the stock crash dir or the SDK\n    return\n", "")],
    [SK + "::test_sentry_capture_exception_stores_a_pod_exception_and_sends_nothing"], design="W-CRASH, W-FAULT"),
  M("M7b", "take_exception frame check removed", [("common/pod_isolation.py", ' or any(any(t in fr.filename.replace("\\\\", "/") for t in POD_PATH_TOKENS[:3]) for fr in frames)', "")],
    [RG + "::test_take_exception_by_marker_and_by_frame"], design="W-CRASH, W-FAULT"),
  M("M8", "take_tombstone call removed", [("system/tombstoned.py", "      if pod_isolation.take_tombstone(fn):  # SIDEPOD: a pod crash goes to <pod root>/crash/, before any stock log line, file or SDK call\n        continue\n", "")],
    [SK + "::test_every_sink_keeps_its_pod_calls", WD + "::test_w_crash_stock_crash_files_only_in_crash_dir"], world=True, design="W-CRASH, W-SCAN"),
  M("M9a", "modeld imports the pod blindspot directly", [("selfdrive/modeld/modeld.py", "from openpilot.common import pod_isolation  # SIDEPOD\n", "from openpilot.common import pod_isolation  # SIDEPOD\nfrom openpilot.starpilot.sidepod.blindspot import PodBlindspot\n")],
    [ST + "::test_import_no_file_outside_the_pod_package_imports_it"], design="T-IMPORT"),
  M("M9b", "call() re-raises", [("common/pod_isolation.py", '    report(f"stock_api.{name} failed: {type(e).__name__}: {e}")\n    return default', '    raise')],
    [ST + "::test_boundary_call_returns_the_default_on_every_failure", RG + "::test_call_returns_the_default_and_reports_to_the_pod_socket_only"], design="T-IMPORT, W-FAULT"),
  M("M10a", "bootlog: scrub not applied to the journal", [("system/loggerd/bootlog.cc", "pod_isolation::scrub(util::check_output(bootlog_commands[j]), pod_serials)", "util::check_output(bootlog_commands[j])")],
    [BL + "::test_bootlog_field_has_no_forbidden_token_and_keeps_the_stock_canary", "-k", "journal"], world=True, design="W-BOOT"),
  M("M10b", "bootlog: scrub not applied to the launch log", [("system/loggerd/bootlog.cc", 'pod_isolation::scrub(util::read_file("/tmp/launch_log"), pod_serials)', 'util::read_file("/tmp/launch_log")')],
    [BL + "::test_bootlog_field_has_no_forbidden_token_and_keeps_the_stock_canary", "-k", "launch"], world=True, design="W-BOOT"),
  M("M10c", "bootlog: scrub not applied to the pstore", [("system/loggerd/bootlog.cc", "    kv.second = pod_isolation::scrub(kv.second, pod_serials);  // SIDEPOD: comma connect gets stock information only\n", "")],
    [BL + "::test_bootlog_field_has_no_forbidden_token_and_keeps_the_stock_canary", "-k", "pstore"], world=True, design="W-BOOT"),
  M("M11a", "scrub without the port-session rule", [("common/pod_isolation.h", "      for (size_t k = start; k <= last; k++)\n        if (detail::names_port(low[k], port)) drop[k] = true;\n", "")],
    [SC], design="T-SCRUB"),
  M("M11b", "scrub without the token rule", [("common/pod_isolation.h", "    for (size_t i = 0; i < n; i++) tok[i] = detail::token_line(lines[i], low[i], known_serials);\n", "")],
    [SC], design="T-SCRUB"),
  M("M11c", "scrub without the orphan-identity rule", [("common/pod_isolation.h", "      if (evidence) drop[i] = true;\n", "")],
    [SC], design="T-SCRUB"),
  M("M12", "pod log root inside the stock log root", [("common/pod_isolation.py", '"media", "0", "podlog")', '"media", "0", "realdata", "podlog")'),
                                                      ("starpilot/sidepod/podlog/paths.py", 'str(Path(Paths.comma_home()) / "media" / "0" / "podlog")', 'str(Path(Paths.comma_home()) / "media" / "0" / "realdata" / "podlog")')],
    [RG + "::test_pod_root_is_never_inside_the_stock_root"], design="podlogd start-up test, W-SCAN"),
  M("M13", "athenad getMessage filter removed", [("system/athena/athenad.py", "one_of(*[s for s in SERVICE_LIST if s not in POD_SERVICES])", "one_of(*list(SERVICE_LIST))")],
    [SK + "::test_athena_get_message_refuses_every_pod_service_and_accepts_the_rest"], design="T-ATHENA"),
  M("M14", "a new athenad method getPodState", [("system/athena/athenad.py", None, "\n\n@dispatcher.add_method\ndef getPodState() -> dict:\n  return {}\n")],
    [SK + "::test_athena_every_method_is_called_or_exempt"], design="T-ATHENA"),
  M("M15", "a new service starpilotPodState published by pod code, not registered as a pod service",
    [("cereal/services.py", '  # debug\n  "uiDebug"', '  "starpilotPodState": (True, 1.),\n  # debug\n  "uiDebug"'),
     ("starpilot/sidepod/podlog/log.py", None, '\n\ndef _pub():\n  import openpilot.cereal.messaging as messaging\n  return messaging.PubMaster(["starpilotPodState"])\n')],
    [ST + "::test_svc_pod_code_publishes_only_registered_services"], design="T-SVC"),
  M("M16", "a new service registered in _pod_services: covered automatically", [("cereal/services.py", '  "podCalibration": (4.,),\n', '  "podCalibration": (4.,),\n  "podNewThing": (1.,),\n')],
    [ST + "::test_svc_pod_services_are_never_logged", ST + "::test_svc_pod_code_publishes_only_registered_services"], expect="pass", design="passes; the world takes the list from POD_SERVICES"),
  M("M17", "a new Params key PodFoo used by pod code", [("starpilot/sidepod/podlog/log.py", None, '\n\ndef _key():\n  from openpilot.common.params import Params\n  return Params().get("PodFoo")\n')],
    [ST + "::test_param_pod_code_uses_only_prefixed_keys"], design="T-PARAM"),
  M("M18", "pod code logs through cloudlog in a stock process", [("starpilot/sidepod/preferences.py", None, "\nfrom openpilot.common.swaglog import cloudlog  # noqa: E402\n")],
    [ST + "::test_import_pod_package_uses_neither_the_stock_logger_nor_sentry"], design="T-IMPORT, W-SCAN"),
  M("M19", "the supervisor sets the marker with os.environ after start instead of at exec",
    [("starpilot/sidepod/stock_api.py", "env={**os.environ, pod_isolation.POD_ENV: \"1\"}", "env=os.environ"),
     ("starpilot/sidepod/supervisor.py", '  pod_isolation.require_pod_process("supervisor")\n', '  os.environ[pod_isolation.POD_ENV] = "1"\n')],
    [SU + "::test_supervisor_carries_the_marker_from_exec_and_follows_the_preference"], design="W-SCAN (procLog)"),
  M("M20", "supervisor stdout not redirected", [("starpilot/sidepod/stock_api.py", "stdout=out, stderr=out,", "stdout=None, stderr=None,")],
    [SU + "::test_supervisor_carries_the_marker_from_exec_and_follows_the_preference"], design="W-SCAN (launch log)"),
  M("M21", "a stock file starts reading podTracks", [("system/hardware/hardwared.py", None, '\n_POD = "podTracks"\n')],
    [ST + "::test_flow_pod_aware_files_are_reviewed"], design="T-FLOW"),
  M("M22", "the old marker filter restored in logmessaged.py", [("system/logmessaged.py", "      level = buf[0]\n", '      level = buf[0]\n      if "sidepod" in buf[1:n].decode().lower():\n        continue\n')],
    [ST + "::test_flow_pod_aware_files_are_reviewed", WD + "::test_c_branch_a_pod_word_in_the_build_identity_changes_no_stock_logging"], design="C-BRANCH"),
  M("M23", "analytics collector without the SidePod skip", [("starpilot/analytics/settings.py", "if not _eligible(row) or pod_isolation.is_pod_param(row.key):", "if not _eligible(row):")],
    [SK + "::test_analytics_skips_the_pod_settings_and_keeps_stock_ones"], design="unit test of the collector"),
  # ---- review 2 (second adversarial review of the upload isolation)
  M("M1c", "swaglog_ipc() ignores the marker (C++): the WORLD must see it through a C++ pod canary (reviewer's X5)", [("common/hardware/hw.h", '    if (pod && std::string(pod) == "1") return std::string(pod_isolation_gen::kLogIpcBase) + Path::openpilot_prefix();\n', "")],
    [WD + "::test_w_scan_a_cpp_pod_process_logs_to_the_pod_log_and_never_to_the_stock_logs"], world=True, design="W-SCAN (C++)"),
  M("M24", "reap_orphans kills on an empty or unreadable environment again", [("starpilot/sidepod/supervisor.py", "pod_isolation.carries_marker(int(name)) is True", "pod_isolation.carries_marker(int(name)) is not False")],
    [SU + "::test_reap_orphans_kills_only_processes_that_provably_carry_the_marker"], design="review 2 item 1"),
  M("M25", "process identity is not remembered (a crashed pod process is a zombie that reads as stock)", [("common/pod_isolation.py", "  if key in _POD_PIDS:\n    return True, True\n", "")],
    [RG + "::test_a_pod_process_that_crashes_stays_pod_after_it_was_seen_alive"], design="review 2 item 2"),
  M("M26", "a zombie never seen alive is not pod by its parent", [("common/pod_isolation.py", '    elif ppid > 1 and _depth < 8:\n      decision, sure = _classify(ppid, _depth + 1)\n', "")],
    [RG + "::test_a_pod_zombie_never_seen_alive_is_pod_by_its_parent"], design="review 2 item 2"),
  M("M27", "a live process with an empty environment is stock again (the rule before check 3 item 2)", [("common/pod_isolation.py", "      try:\n        _proc_stat(pid)\n      except Exception:\n        return True, True\n", "      try:\n        _proc_stat(pid)\n        return False, True\n      except Exception:\n        return True, True\n")],
    [RG + "::test_an_empty_live_environment_is_judged_by_parent_chain_or_name"], design="check 3 item 2"),
  M("M27b", "a pod process caught inside execve is judged by name and parent again (no re-read, no pod answer for the empty image)", [("common/pod_isolation.py", "for _ in range(_EXEC_REREADS if no_cmdline else 2):", "for _ in range(0):"), ("common/pod_isolation.py", "        if marked is None and no_cmdline:\n          return True, False\n", "")],
    [RG + "::test_a_pod_process_is_pod_the_moment_popen_returns_even_inside_execve"], design="flaky-fix A"),
  M("M27d", "a process with its cmdline set but its environment not yet set up is judged by name and parent (the cmdline alone says settled)", [("common/pod_isolation.py", "_cmdline_empty(pid) or _env_unset(pid)", "_cmdline_empty(pid)")],
    [RG + "::test_a_pod_process_whose_cmdline_is_set_but_whose_environment_is_not_yet_is_pod"], design="flaky-fix review FIX 1 follow-up"),
  M("M27c", "a pod verdict that is unsure (a process caught inside execve, or a child judged by one) is remembered", [("common/pod_isolation.py", "  if decision and sure:", "  if decision:")],
    [RG + "::test_a_stock_child_of_a_stock_parent_caught_inside_execve_is_not_remembered_as_pod"], design="flaky-fix review FIX 1"),
  M("M28", "native library and executable names are not derived from the pod tree", [("common/pod_isolation.py", "  return tuple(sorted(n.lower() for n in names if len(n) >= 6))", "  return POD_EXE_NAMES")],
    [ST + "::test_native_names_are_derived_from_the_pod_tree_and_cover_every_built_artifact", SC], design="review 2 item 3"),
  M("M29", "scrub: an orphan identity line is dropped without pod evidence (the old rule)", [("common/pod_isolation.h", "      if (evidence) drop[i] = true;\n", "      drop[i] = true;\n")],
    [SC], design="review 2 item 4"),
  M("M30", "scrub: a new enumeration of the port does not end a pod session", [("common/pod_isolation.h", "        if (detail::is_enumeration(low[k])) { last = k - 1; break; }\n", "")],
    [SC], design="review 2 item 4"),
  M("M31", "modeld looks the hook up inside its frame loop again", [("selfdrive/modeld/modeld.py", "pod_blindspot=pod_blindspot_sample(sm, mono_now_ns))  # SIDEPOD", 'pod_blindspot=pod_isolation.call("blindspot_sample", None, sm, mono_now_ns))  # SIDEPOD')],
    [MH], design="review 2 item 6"),
  M("M32", "the scanner treats an undecodable file as empty", [(S[len("openpilot/"):] + "scan.py", "    raise UndecodableFile(f\"{path}: truncated (the stream does not end)\")", "    return b\"\"")],
    [SN], design="review 2 item 5e"),
  M("X14", "proclogd drops every row", [("system/proclogd.py", "procs = [r for r in _procs() if not pod_isolation.pid_is_pod(r['pid'])]", "procs = []")],
    [WD + "::test_w_diff_the_stock_procLog_rows_are_the_same_with_and_without_a_pod"], world=True, design="review 2 item 5a"),
  M("X15", "proclogd drops the rows of the stock daemons (kernel comm `openpilot.syste`, the 15-character cut of their module name)", [("system/proclogd.py", "if not pod_isolation.pid_is_pod(r['pid'])]", "if not pod_isolation.pid_is_pod(r['pid']) and not r['name'].startswith('openpilot.syste')]")],
    [WD + "::test_w_diff_the_stock_procLog_rows_are_the_same_with_and_without_a_pod"], world=True, design="review 2 item 5a"),
  M("X16", "the lane-change hook blocks although the preference is off", [("starpilot/sidepod/blindspot.py", "    if not self.enabled:\n      return None\n", "")],
    [LC], design="review 2 item 5f (W-DIFF lane-change scene)"),
  # ---- re-check 3 (the third check of the upload isolation)
  M("X17", "pid_is_pod remembers a \"stock\" answer again (taken between fork and exec it outlives the exec)",
    [("common/pod_isolation.py", "  if key in _POD_PIDS:\n    return True, True\n", "  if key in _POD_PIDS:\n    return _POD_PIDS[key], True\n"), ("common/pod_isolation.py", "  if decision and sure:", "  if True:"),
     ("common/pod_isolation.py", "    _POD_PIDS[key] = True\n", "    _POD_PIDS[key] = decision\n")],
    [RG + "::test_a_stock_answer_taken_between_fork_and_exec_is_not_remembered", RG + "::test_only_pod_answers_are_remembered"], design="check 3 item 1"),
  M("X18", "a process without a readable environment is stock whatever its parent or name",
    [("common/pod_isolation.py", "    if comm.lower() in native_names():\n      decision = True\n", "    if False:\n      decision = True\n"),
     ("common/pod_isolation.py", "      decision, sure = _classify(ppid, _depth + 1)\n", "      decision = False\n")],
    [RG + "::test_an_empty_live_environment_is_judged_by_parent_chain_or_name"], design="check 3 item 2"),
  M("X19", "proclogd lists the supervisor row in every 5th sighting (deterministic: about a fifth of its samples) (a transient row: the 90 % rule of the persistent compare never sees it)",
    [("system/proclogd.py", "procs = [r for r in _procs() if not pod_isolation.pid_is_pod(r['pid'])]",
      "procs = [r for r in _procs() if not pod_isolation.pid_is_pod(r['pid']) or ('supervisor' in str(_get_proc_extra(r['pid'], r['name'])['cmdline']) and next(globals().setdefault('_x19', __import__('itertools').count())) % 5 == 0)]")],
    [WD + "::test_w_diff_no_procLog_row_is_the_supervisor_or_descends_from_it"], world=True, design="check 3 item 5a"),
  M("X20", "scrub: a port session needs the id pair (a pod recognised by its strings only keeps its block)",
    [("common/pod_isolation.h", "      for (size_t k = start; k <= last && !pod; k++) pod = tok[k] && detail::names_port(low[k], port);\n", "      pod = detail::has_pod_id_pair(low[i]);\n")],
    [SC + "::test_a_pod_recognised_by_its_strings_opens_a_session_like_one_recognised_by_ids"], design="check 3 item 4a"),
  M("X21", "the underscore and dash forms of the pod strings are not derived (only the registry strings)",
    [("common/pod_isolation.py", "    for form in (s, s.replace(\" \", \"_\"), s.replace(\" \", \"-\")):", "    for form in (s,):")],
    [RG + "::test_usb_string_forms_are_derived_from_the_registry"], design="check 3 item 4b"),
  M("X22", "scrub: a known serial is not a pod token",
    [("common/pod_isolation.h", "  for (const auto &s : serials) if (is_pod_serial(s) && has_token(low, s)) return true;", "")],
    [SC + "::test_a_serial_line_with_a_known_pod_serial_is_dropped_and_residual_is_unchanged_without_it"], design="check 3 item 4c"),
  M("X23", "podlogd does not record the serials it sees",
    [("starpilot/sidepod/podlog/podlogd.py", "          self.note_serials(bytes(raw))\n", "          pass\n")],
    [S + "test_podlog_robust.py::test_known_serials_are_recorded_for_the_bootlog_scrub"], design="check 3 item 4c"),
  M("X24", "a pod file calls the stock Ratekeeper (it calls getproctitle and wipes the marker)",
    [("starpilot/sidepod/podlog/log.py", None, "\nfrom openpilot.common.realtime import Ratekeeper  # noqa: E402\n")],
    [ST + "::test_proctitle_no_pod_process_uses_setproctitle_or_ratekeeper"], design="check 3 item 3"),
  M("X25", "the generated services.h is stale",
    [("cereal/services.h", "#endif\n", "#endif\n// stale\n")],
    [ST + "::test_svch_generated_services_header_is_not_stale"], design="check 3 item 6a"),
  M("X26", "the overshoot of podlinkd's grant is not part of the budget",
    [("starpilot/sidepod/podlog/podlogd.py", "OVERSHOOT_BYTES = int(LINK_BUDGET_KBPS[1] * 1000 / 8 * OVERSHOOT_S)", "OVERSHOOT_BYTES = 0")],
    [S + "test_podlog_robust.py::test_ret_the_budget_margin_covers_the_video_podlinkd_writes_after_the_grant_stops"], design="check 3 item 7"),
  M("X27", "scrub: a known serial matches as a substring (not a whole token)",
    [("common/pod_isolation.h", "if (is_pod_serial(s) && has_token(low, s)) return true;", "if (is_pod_serial(s) && low.find(s) != std::string::npos) return true;")],
    [SC + "::test_a_serial_matches_only_as_a_whole_token"], design="review rpl4 item 1"),
  M("X28", "scrub: the reader trusts every line of known_serials (no re-validation)",
    [("common/pod_isolation.h", "      if (detail::is_pod_serial(line)) out.push_back(line);", "      if (line.size() >= 6) out.push_back(line);"),
     ("common/pod_isolation.h", "if (is_pod_serial(s) && has_token(low, s)) return true;", "if (has_token(low, s)) return true;")],
    [SC + "::test_a_recorded_value_that_is_not_a_serial_drops_no_stock_line"], design="review rpl4 item 1"),
  M("X29", "podlogd records every serial podLinkState names (no format check)",
    [("starpilot/sidepod/podlog/podlogd.py", "s not in self.serials and pod_isolation.is_pod_serial(s)]", "s not in self.serials and \"\\n\" not in s]")],
    [S + "test_podlog_robust.py::test_known_serials_hold_only_values_in_the_serial_format"], design="review rpl4 item 1"),
  M("X32", "proclogd logs a transient GRANDCHILD of a supervisor instance (its parent row is filtered)",
    [("system/proclogd.py", "procs = [r for r in _procs() if not pod_isolation.pid_is_pod(r['pid'])]", "procs = [r for r in _procs() if not pod_isolation.pid_is_pod(r['pid']) or r['name'] == 'podplant_g1']")],
    [WD + "::test_w_ancestry_no_logged_procLog_row_is_a_recorded_descendant_of_any_supervisor_instance"], world=True, design="review rpl4 item 2"),
  M("X33", "proclogd logs a ZOMBIE grandchild of a supervisor instance",
    [("system/proclogd.py", "procs = [r for r in _procs() if not pod_isolation.pid_is_pod(r['pid'])]", "procs = [r for r in _procs() if not pod_isolation.pid_is_pod(r['pid']) or r['name'] == 'podplant_g2']")],
    [WD + "::test_w_ancestry_no_logged_procLog_row_is_a_recorded_descendant_of_any_supervisor_instance"], world=True, design="review rpl4 item 2"),
  M("X34", "proclogd logs a child of the RESTARTED supervisor",
    [("system/proclogd.py", "procs = [r for r in _procs() if not pod_isolation.pid_is_pod(r['pid'])]", "procs = [r for r in _procs() if not pod_isolation.pid_is_pod(r['pid']) or r['name'] == 'podplant_c2']")],
    [WD + "::test_w_ancestry_no_logged_procLog_row_is_a_recorded_descendant_of_any_supervisor_instance"], world=True, design="review rpl4 item 2"),
  M("X35", "the ancestry sampler follows only the first supervisor instance it sees (no restarts)",
    [("starpilot/sidepod/tests/isolation/helpers/procwatch.py", "if is_supervisor(pid, start, ppid, state, sups, cmd_cache, names_supervisor, same_cmd_as_parent) and sups.get(pid) != start:", "if not sups and is_supervisor(pid, start, ppid, state, sups, cmd_cache, names_supervisor, same_cmd_as_parent) and sups.get(pid) != start:")],
    [WD + "::test_w_ancestry_the_sampler_recorded_every_supervisor_instance_and_the_planted_processes"], world=True, design="review rpl4 item 2"),
  M("X30", "a pod native name equals a stock manager process (loggerd)",
    [("common/pod_isolation.py", "POD_EXE_NAMES = (\"podlinkd\",)", "POD_EXE_NAMES = (\"podlinkd\", \"loggerd\")")],
    [ST + "::test_no_pod_native_process_name_equals_a_stock_process_name"], design="review rpl4 item 5"),
  M("X31", "a pod native name equals a system process name (systemd-journald)",
    [("common/pod_isolation.py", "POD_EXE_NAMES = (\"podlinkd\",)", "POD_EXE_NAMES = (\"podlinkd\", \"systemd-journald\")")],
    [ST + "::test_no_pod_native_process_name_equals_a_stock_process_name"], design="review rpl4 item 5"),
  M("XW1", "the fake pods start BEFORE the supervisor (the old order): its reap_orphans() kills them and no pod ever links",
    [("starpilot/sidepod/tests/isolation/world.py", "      self._start_fakepods()\n      self._wait_pods_linked()\n", "      self._wait_pods_linked()\n"),
     ("starpilot/sidepod/tests/isolation/world.py", "    manager = self.popen([sys.executable, str(self.helpers_dir() / \"manager_driver.py\")]", "    if self.pods:\n      self._start_fakepods()\n    manager = self.popen([sys.executable, str(self.helpers_dir() / \"manager_driver.py\")]")],
    [WD + "::test_w_scan_both_pods_linked_through_podlinkd"], world=True, design="debug-lfr: world-fix"),
  M("XW2", "proclogd drops the logmessaged row from ONE steady sample (the strict check: a stock daemon is in EVERY sample before the shutdown)",
    [("system/proclogd.py", "procs = [r for r in _procs() if not pod_isolation.pid_is_pod(r['pid'])]",
      "procs = [r for r in _procs() if not pod_isolation.pid_is_pod(r['pid']) and not (r['name'].startswith('openpilot.syste') and 'logmessaged' in str(_get_proc_extra(r['pid'], r['name'])['cmdline']) and next(globals().setdefault('_xw2', __import__('itertools').count())) == 3)]")],
    [WD + "::test_w_diff_the_stock_procLog_rows_are_the_same_with_and_without_a_pod"], world=True, design="debug-proclog"),
  M("X36", "the tracker daemon starts lenient whatever the tree is: a release could publish `assumed`",
    [("starpilot/sidepod/podtrackd.py", "self.sight = sight.Sight(sight.strict_mode())", "self.sight = sight.Sight(False)")],
    [S + "test_release_switch.py::test_a_release_never_publishes_assumed"], design="sight: a release is strict"),
  M("C0a", "an edge removes places from the newer zone's question: our own sill, not cut, could help it read free",
    [("starpilot/sidepod/track/world/rules.py", "free_all_cells: bool = True", "free_all_cells: bool = False")],
    [OUTLINE_TEST + "::test_our_own_body_taken_for_a_road_edge_does_not_free_the_newer_zone"], design="learner on the pod, C0"),
  M("C0b", "with no_lane on, a missing edge (line cut away) is read as no edge",
    [("starpilot/sidepod/track/world/zone.py", "if empty and not why and not (c.no_lane and not (edge is not None and edge.valid)):", "if empty and not why:")],
    [OUTLINE_TEST + "::test_with_no_lane_on_a_cut_or_missing_edge_is_not_no_edge"], design="learner on the pod, C0"),
  M("C0c", "free_all_cells off by default: the pin a release depends on",
    [("starpilot/sidepod/track/world/rules.py", "free_all_cells: bool = True", "free_all_cells: bool = False")],
    [OUTLINE_TEST + "::test_free_all_cells_is_on_by_default"], design="learner on the pod, C0"),
  M("C0d", "no_lane on by default: our own sill taken for a road edge could read free",
    [("starpilot/sidepod/track/world/config.py", "no_lane: bool = False ", "no_lane: bool = True  ")],
    [OUTLINE_TEST + "::test_no_lane_is_off_by_default"], design="learner on the pod, C0"),
  M("C0e", "the lane line turns the car beside us again (Python default): a slanted line can free the zone in use",
    [("starpilot/sidepod/track/lanes.py", "c1: bool = False ", "c1: bool = True  ")],
    [OUTLINE_TEST + "::test_the_lane_line_heading_coupling_is_off_by_default"], design="learner on the pod, C0"),
  M("C0f", "the same in the compiled core's own default list",
    [("starpilot/sidepod/track/native/src/capi.cpp", "l.c1 = 0;", "l.c1 = 1;")],
    [OUTLINE_TEST + "::test_the_lane_line_heading_coupling_is_off_by_default"], design="learner on the pod, C0"),
  M('T3a1', 'hidden is no longer not clear',
    [('starpilot/sidepod/podtrackd.py', 'DOUBT_REASONS = ("hidden", "occluded", "noEvidence", "unconfirmed")', 'DOUBT_REASONS = ("occluded", "noEvidence", "unconfirmed")')],
    [THREE_TEST + "::test_every_input_gives_its_one_outward_state"], design="three outward states"),
  M('T3a2', 'occluded is no longer not clear',
    [('starpilot/sidepod/podtrackd.py', 'DOUBT_REASONS = ("hidden", "occluded", "noEvidence", "unconfirmed")', 'DOUBT_REASONS = ("hidden", "noEvidence", "unconfirmed")')],
    [THREE_TEST + "::test_every_input_gives_its_one_outward_state"], design="three outward states"),
  M('T3a3', 'noEvidence is no longer not clear',
    [('starpilot/sidepod/podtrackd.py', 'DOUBT_REASONS = ("hidden", "occluded", "noEvidence", "unconfirmed")', 'DOUBT_REASONS = ("hidden", "occluded", "unconfirmed")')],
    [THREE_TEST + "::test_every_input_gives_its_one_outward_state"], design="three outward states"),
  M('T3a4', 'unconfirmed is no longer not clear',
    [('starpilot/sidepod/podtrackd.py', 'DOUBT_REASONS = ("hidden", "occluded", "noEvidence", "unconfirmed")', 'DOUBT_REASONS = ("hidden", "occluded", "noEvidence")')],
    [THREE_TEST + "::test_every_input_gives_its_one_outward_state"], design="three outward states"),
  M('T3b', 'a blind camera warns for ever: noView without a view reads occupied',
    [('starpilot/sidepod/podtrackd.py', 'reason == NO_VIEW_REASON and sighted != sight.NONE', 'reason == NO_VIEW_REASON')],
    [THREE_TEST + "::test_every_input_gives_its_one_outward_state"], design="three outward states"),
  M('T3b2', 'the same, seen by a release without view statements',
    [('starpilot/sidepod/podtrackd.py', 'reason == NO_VIEW_REASON and sighted != sight.NONE', 'reason == NO_VIEW_REASON')],
    ["openpilot/starpilot/sidepod/tests/isolation/test_release_switch.py::test_a_release_never_publishes_assumed"], design="three outward states"),
  M('T3c1', 'uncalibrated reads occupied',
    [('starpilot/sidepod/podtrackd.py', 'DOUBT_REASONS = ("hidden", "occluded", "noEvidence", "unconfirmed")', 'DOUBT_REASONS = ("hidden", "occluded", "noEvidence", "unconfirmed", "uncalibrated")')],
    [THREE_TEST + "::test_every_input_gives_its_one_outward_state"], design="three outward states"),
  M('T3c2', 'stale reads occupied',
    [('starpilot/sidepod/podtrackd.py', 'DOUBT_REASONS = ("hidden", "occluded", "noEvidence", "unconfirmed")', 'DOUBT_REASONS = ("hidden", "occluded", "noEvidence", "unconfirmed", "stale")')],
    [THREE_TEST + "::test_every_input_gives_its_one_outward_state"], design="three outward states"),
  M('T3c3', 'warmup reads occupied',
    [('starpilot/sidepod/podtrackd.py', 'DOUBT_REASONS = ("hidden", "occluded", "noEvidence", "unconfirmed")', 'DOUBT_REASONS = ("hidden", "occluded", "noEvidence", "unconfirmed", "warmup")')],
    [THREE_TEST + "::test_every_input_gives_its_one_outward_state"], design="three outward states"),
  M('T3d', 'the wait after a vanished road user reads free',
    [('starpilot/sidepod/podtrackd.py', '(state == "free" and withheld)', '(state == "free" and withheld and sighted == sight.NONE)')],
    [THREE_TEST + "::test_every_input_gives_its_one_outward_state"], design="three outward states"),
  M('T3e', 'occluded with a blind camera stays occupied',
    [('starpilot/sidepod/podtrackd.py', 'reason in ("noEvidence", "occluded") and sighted', 'reason in ("noEvidence",) and sighted')],
    [THREE_TEST + "::test_every_input_gives_its_one_outward_state"], design="three outward states"),
  M('T3f', 'the rule runs before the verdict gates',
    [('starpilot/sidepod/podtrackd.py', '        state = outward(state, reason, sighted)\n', ''), ('starpilot/sidepod/podtrackd.py', '        if reason is None and state != "unknown":      # trust', '        state = outward(state, reason, sight.ALIVE)\n        if reason is None and state != "unknown":      # trust')],
    [THREE_TEST + "::test_every_input_gives_its_one_outward_state"], design="three outward states"),
  M('T3g', 'the hook takes occupied with a reason as no block',
    [('starpilot/sidepod/blindspot.py', 'if state == OCCUPIED and verdict_fresh', 'if state == OCCUPIED and str(zone.reason) == "none" and verdict_fresh')],
    [THREE_TEST + "::test_the_hook_and_the_screen_agree_with_the_state"], design="three outward states"),
  M('T3h', 'a tracker that does not run says noEvidence again and warns for ever',
    [('starpilot/sidepod/track/world/wiring.py', '(), "fault", o.lane_mode', '(), "noEvidence", o.lane_mode')],
    [THREE_TEST + "::test_a_tracker_that_gives_no_answer_is_not_functional"], design="three outward states"),
]


# ---- small grey pictures: the planted breaks 8 to 18 of their design (1 to 7 are the pod program's, in its repository) and more.
# ONE switchable build for all of them: every break is written into the gate's own copy of the tree as a branch on an environment variable,
# podlinkd and the C++ unit test are built once, and each case runs its tests with its own id in that variable. The product has no such
# switch (test_the_product_daemon_has_no_gate_switch). Case G0 runs all the mapped tests with no break on: without it a "caught" of the
# switched build would say nothing.
GREY_ENV = "SIDEPOD_GATE_BREAK"
MAIN = "starpilot/sidepod/podlinkd/main.cc"
GREY_PREAMBLE = (GREYH, "#pragma once\n", "#pragma once\n#include <stdio.h>\n#include <stdlib.h>\n#include <string.h>\n"
                 "inline bool gate_break(const char* id) {   // mutation gate only: never in a committed source\n"
                 "    const char* e = getenv(\"" + GREY_ENV + "\");\n    return e && !strcmp(e, id);\n}\n")
GREY_CASES = (
  ("G8", "a pod is asked without the feature bit", ["test_a_pod_without_the_bit_is_not_asked_even_when_wanted"]),
  ("G9", "the arrival time used as capture time", ["test_wanted_pictures_are_written_dated_complete_and_private"]),
  ("G10", "the time uncertainty rounded down", ["test_the_picture_side_unit_tests"]),
  ("G11", "the age of a request not checked", ["test_the_picture_side_unit_tests"]),
  ("G12", "the picture written in place instead of renamed", ["test_the_picture_side_unit_tests"]),
  ("G13", "a picture file of mode 0644", ["test_the_picture_side_unit_tests"]),
  ("G14", "a picture made from an answer with a status", ["test_the_picture_side_unit_tests"]),
  ("G15", "the switch ignored", ["test_switch_off_asks_nothing_and_makes_no_folder"]),
  ("G16", "a message service for the pictures", ["test_no_message_service_carries_a_picture"]),
  ("G17", "a serial in a log line", ["test_wanted_pictures_are_written_dated_complete_and_private"]),
  ("G18", "the picture size taken from the message instead of the sensor",
   ["test_a_picture_of_another_size_than_the_sensor_is_refused_however_well_formed", "test_the_picture_side_unit_tests"]),
  ("G19", "after the link is lost the picture stays", ["test_the_picture_side_unit_tests"]),
  ("G20", "pictures not counted in the BULK_IN sequence", ["test_an_unknown_grey_picture_disturbs_nothing"]),
  ("G21", "a pod's \"switched off\" or \"not running\" not remembered", ["test_after_that_status_nothing_more_is_asked_whatever_health_says"]),
  ("G22", "the mode of the picture folder not checked", ["test_the_picture_side_unit_tests"]),
  ("G23", "the link loss does not clear the pictures (the pod gone for good)", ["test_the_picture_of_a_pod_that_is_gone_for_good_is_removed"]),
  ("G24", "no limit of two frames on the wait for a FRAME_META", ["test_a_picture_whose_frame_meta_is_far_behind_is_dropped_not_kept_waiting"]),
  ("G25", "no wait for a late FRAME_META", ["test_a_picture_that_overtakes_its_frame_meta_waits_for_it"]),
  ("G26", "the picture's frame time not compared with the frame's", ["test_a_picture_that_names_another_frame_time_is_never_written"]),
  ("G27", "HEALTH saying switched off ignored", ["test_health_alone_saying_switched_off_stops_the_asking"]),
  ("G28", "a stale picture stays while the learner asks", ["test_the_picture_side_unit_tests"]),
  ("G29", "a capture time after the arrival believed", ["test_the_picture_side_unit_tests"]),
  ("G30", "the link compares the capture time with now, not with the arrival", ["test_a_picture_captured_after_it_arrived_is_never_written"]),
  ("G31", "a FRAME_META waited for up to four frames", ["test_a_picture_whose_frame_meta_is_far_behind_is_dropped_not_kept_waiting"]),
)
# (file under openpilot/, the product's text, the same with the break behind its id)
GREY_SITES = (
  (LINK, "if (!pl::pod_offers_grey(s.pod) || ", 'if ((!pl::pod_offers_grey(s.pod) && !gate_break("G8")) || '),
  (LINK, "w.pic.t_ns = static_cast<uint64_t>(boot);", 'w.pic.t_ns = static_cast<uint64_t>(gate_break("G9") ? w.rx_boot : boot);'),
  (GREYH, "(bound_ns % 100000 ? 1 : 0);", '(bound_ns % 100000 && !gate_break("G10") ? 1 : 0);'),
  (GREYH, "age < kRequestMaxAgeNs && age > -kRequestFutureNs;", '(age < kRequestMaxAgeNs || gate_break("G11")) && age > -kRequestFutureNs;'),
  (GREYH, 'const std::string tmp = name(serial, cam, "pic.tmp"), final_name',
   'const std::string tmp = name(serial, cam, gate_break("G12") ? "pic" : "pic.tmp"), final_name'),
  (GREYH, "        ::unlinkat(dir, tmp.c_str(), 0);\n        const int fd = ::openat(dir, tmp.c_str(), O_WRONLY | O_CREAT | O_EXCL",
   '        if (!gate_break("G12")) ::unlinkat(dir, tmp.c_str(), 0);\n'
   '        const int fd = ::openat(dir, tmp.c_str(), O_WRONLY | O_CREAT | (gate_break("G12") ? O_TRUNC : O_EXCL)'),
  (GREYH, "ok = ::fchmod(fd, 0600) == 0", 'ok = ::fchmod(fd, gate_break("G13") ? 0644 : 0600) == 0'),
  (GREYH, "if (h.status != PL_GREY_PICTURE || h.shrink", 'if ((h.status != PL_GREY_PICTURE && !gate_break("G14")) || h.shrink'),
  (LINK, "    if (v.h.status != PL_GREY_PICTURE) {\n", '    if (v.h.status != PL_GREY_PICTURE && !gate_break("G14")) {\n'),
  (MAIN, 'grey_on = params.get("SidePodOutlineLearner") == "1";', 'grey_on = params.get("SidePodOutlineLearner") == "1" || gate_break("G15");'),
  ("cereal/services.py", '  "podCalibration": (4.,),\n',
   '  "podCalibration": (4.,),\n  **({"podGreyPicture": (1.,)} if __import__("os").environ.get("' + GREY_ENV + '") == "G16" else {}),\n'),
  (GREYH, "bool write(const std::string& serial, unsigned cam, const Picture& p) const {\n",
   'bool write(const std::string& serial, unsigned cam, const Picture& p) const {\n'
   '        if (gate_break("G17")) fprintf(stderr, "grey %s\\n", serial.c_str());\n'),
  (GREYH, "if (h.width * PL_GREY_SHRINK != sensor_w || h.height * PL_GREY_SHRINK != sensor_h) return false;",
   'if (!gate_break("G18") && (h.width * PL_GREY_SHRINK != sensor_w || h.height * PL_GREY_SHRINK != sensor_h)) return false;'),
  (GREYH, "// link lost, silent, another pod session, switched off\n            remove_all(s);",
   '// link lost, silent, another pod session, switched off\n            if (gate_break("G19")) s.have[0] = s.have[1] = false; else remove_all(s);'),
  (LINK, "    if (m.ep == pl::Ep::BulkIn) s.bulk_gap.observe(m.h.seq);\n",
   '    if (m.ep == pl::Ep::BulkIn && !(gate_break("G20") && type == PL_MSG_GREY_PIC)) s.bulk_gap.observe(m.h.seq);\n'),
  (LINK, "        grey_.pod_said(v.h.status);\n", '        if (!gate_break("G21")) grey_.pod_said(v.h.status);\n'),
  (GREYH, "st.st_uid != ::geteuid() || (st.st_mode & 07777) != 0700",
   'st.st_uid != ::geteuid() || (!gate_break("G22") && (st.st_mode & 07777) != 0700)'),
  (LINK, "    grey_.lost();\n", '    if (!gate_break("G23")) grey_.lost();\n'),
  (LINK, "if (known || !any || ahead <= 0 || ahead > 2) grey_date(cam);",
   'if (gate_break("G25") || known || !any || ahead <= 0 || (ahead > (gate_break("G31") ? 4 : 2) && !gate_break("G24"))) grey_date(cam);'),
  (LINK, "static_cast<int64_t>(tm.bound()), w.rx_boot, w.sent_boot", 'static_cast<int64_t>(tm.bound()), gate_break("G30") ? boot_.now_ns() : w.rx_boot, w.sent_boot'),
  (LINK, "e.frame_id == w.pic.frame_id && e.sof_pod == w.t_sof", 'e.frame_id == w.pic.frame_id && (e.sof_pod == w.t_sof || gate_break("G26"))'),
  (LINK, "        (s.health_valid && s.health.reserved[0] == PL_GREY_HEALTH_OFF) || ",
   '        (!gate_break("G27") && s.health_valid && s.health.reserved[0] == PL_GREY_HEALTH_OFF) || '),
  (GREYH, "now - s.captured_ns[c] > kFileMaxAgeNs", 'now - s.captured_ns[c] > kFileMaxAgeNs && !gate_break("G28")'),
  (GREYH, " && capture - bound <= rx_boot;", ' && (capture - bound <= rx_boot || gate_break("G29"));'),
)
MUTATIONS += [M("G0", "the switchable grey build with no break on passes every mapped test", [],
                [GREY + "::" + t for t in sorted({t for _, _, tests in GREY_CASES for t in tests})], expect="pass", design="grey pictures", group="grey")]
MUTATIONS += [M(i, what, [], [GREY + "::" + t for t in tests], design="grey pictures", group="grey") for i, what, tests in GREY_CASES]


SINK_FILES = ("system/logmessaged.py", "system/manager/manager.py", "system/manager/process_config.py", "system/proclogd.py",
              "system/athena/athenad.py", "system/loggerd/bootlog.cc", "system/loggerd/logger.cc", "common/hardware/usb.py",
              "common/hardware/hw.py", "common/hardware/hw.h", "common/swaglog.py", "common/swaglog.cc", "system/tombstoned.py",
              "system/sentry.py", "cereal/services.py", "selfdrive/modeld/modeld.py", "system/loggerd/uploader.py", "system/loggerd/loggerd.cc",
              "system/hardware/hardwared.py", "system/loggerd/deleter.py")


def write_hashes():
  (Path(__file__).with_name("sink_hashes.json")).write_text(
    json.dumps({f: hashlib.sha256((OP / f).read_bytes()).hexdigest() for f in SINK_FILES}, indent=1, sort_keys=True) + "\n")


FAILED_LINE = re.compile(r"^(?:FAILED|ERROR) (\S.*?)(?: - .*)?$", re.M)


def first_failure(output: str) -> str:
  """The test that failed first (`-x`), as `file.py::test` (pytest's short summary line), or "" when none is named."""
  head, sep, summary = output.partition(" short test summary info ")       # only the summary: the captured output of a failing test may hold lines that start with ERROR too
  m = FAILED_LINE.search(summary) if sep else None
  return re.sub(r"^.*/", "", m.group(1)) if m else ""


def run_tests(args, timeout, extra_env=None):
  """-> (exit code, the whole output). The tests run in this process's tree. A test that needs a world starts its worlds itself, each in a PID namespace of its own
  (worldpool.py), so the runner's own command line, which names the pod package, is not in any world's procLog."""
  cmd = [sys.executable, "-m", "pytest", "-q", "-x", "-p", "no:cacheprovider", *args]
  r = subprocess.run(cmd, cwd=BASEDIR, capture_output=True, text=True, timeout=timeout, env={**os.environ, "SIDEPOD_WORLD_DIRTY_OK": "1", **(extra_env or {})})   # a mutation is an uncommitted edit by design
  return r.returncode, r.stdout + r.stderr


def apply(m: M):
  saved = {}
  for rel, old, new in m.edits:
    p = OP / rel
    saved.setdefault(rel, p.read_bytes())
    text = p.read_text()
    if old is None:
      text += new
    else:
      assert text.count(old) == 1, f"{m.id}: the text to mutate is not found exactly once in {rel}: {old[:60]!r}"
      text = text.replace(old, new)
    p.write_text(text)
  return saved


def build_tracker_library(m: M):
  """A mutated C++ source of the tracker library means nothing until the library is built from it: the tests load what lies there.  Also run
  after the restore, so that no later case loads a mutated build."""
  if any(rel.startswith("starpilot/sidepod/track/native/") for rel, _, _ in m.edits):
    from openpilot.starpilot.sidepod.tests.isolation.hostbin import scons_env
    r = subprocess.run([sys.executable, "-m", "SCons", "-j6", "openpilot/starpilot/sidepod/track/native/libpodtrack.so"], cwd=BASEDIR,
                       capture_output=True, text=True, env=scons_env())
    assert r.returncode == 0, f"scons failed:\n{r.stdout[-3000:]}\n{r.stderr[-3000:]}"


def run_case(m: M, timeout: int) -> dict:
  """One mutation, in this process's tree: apply, run the mapped tests, restore. -> the verdict as a dict."""
  t0 = time.monotonic()
  saved = {}
  try:
    saved = apply(m)
    build_tracker_library(m)
    code, out = run_tests(m.tests, timeout)
  except Exception as e:  # noqa: BLE001
    code, out = -1, f"gate error: {type(e).__name__}: {e}"
  finally:
    for rel, data in saved.items():
      (OP / rel).write_bytes(data)
    if saved:
      build_tracker_library(m)
  return judge(m, code, out, time.monotonic() - t0)


def judge(m: M, code: int, out: str, seconds: float) -> dict:
  caught = code == 1 if m.expect == "fail" else code == 0
  broken = m.expect == "fail" and code not in (0, 1)
  no_verdict = out.startswith("gate error") or NO_GRANT_FAILURE in out or STALE_GRANT_FAILURE in out   # a test that failed for a full disk proves nothing
  result = GATE_ERROR if no_verdict else "CAUGHT" if caught else ("BROKEN-BY-MUTATION (not a proof)" if broken else "SURVIVED" if m.expect == "fail" else "FAILED")
  if result == GATE_ERROR:
    caught = False
  return {"id": m.id, "result": result, "caught": caught, "code": code, "seconds": seconds, "by": first_failure(out), "tail": out[-1500:]}


def grey_binaries(out: Path) -> dict:
  """The switchable build, in this process's tree (a throw-away view): podlinkd by scons, the C++ unit test and the made-up pod by the compiler.
  -> the variables that make the tests use them."""
  for rel, old, new in (GREY_PREAMBLE, *GREY_SITES):
    apply(M("G0", "", [(rel, old, new)], []))
  sp = OP / "starpilot" / "sidepod"
  podlinkd = sp / "podlinkd" / "podlinkd"
  unit, fake = out / "test_grey", out / "fakepod"
  for argv in ([sys.executable, "-m", "SCons", f"-j{len(os.sched_getaffinity(0))}", str(podlinkd.relative_to(BASEDIR))],
               [*cxx_command(), "-std=c++17", "-O1", "-pthread", "-o", str(unit), str(sp / "link" / "tests" / "main.cpp"), str(sp / "podlinkd" / "tests" / "test_grey.cpp")],
               [*cxx_command(), "-std=c++17", "-O2", "-pthread", "-o", str(fake), str(sp / "link" / "tests" / "fakepod.cpp")]):
    r = subprocess.run(argv, cwd=BASEDIR, capture_output=True, text=True, timeout=1500)
    if r.returncode:
      raise RuntimeError(f"the switchable build failed: {argv[-1]}\n{r.stdout[-2000:]}\n{r.stderr[-2000:]}")
  assert GREY_ENV.encode() in podlinkd.read_bytes(), "the built podlinkd has no switch: every case would be a false result"
  return {"PODLINKD_BIN": str(podlinkd), "GREY_UNIT_BIN": str(unit), "FAKEPOD_BIN": str(fake)}


def run_group(ms: list, timeout: int, jobs: int) -> list[dict]:
  """The cases of the shared build: build once, then each case's tests with its id in the switch. Call only in a view of the tree that is thrown away."""
  t0 = time.monotonic()
  out = Path(tempfile.mkdtemp(prefix="greygate-"))
  try:
    env = grey_binaries(out)
  except Exception as e:  # noqa: BLE001
    return [gate_error(m.id, time.monotonic() - t0, f"{type(e).__name__}: {e}") for m in ms]
  built = time.monotonic() - t0

  def one(m: M) -> dict:
    t1 = time.monotonic()
    try:
      code, text = run_tests(m.tests, timeout, {**env, GREY_ENV: "" if m.expect == "pass" else m.id})
    except Exception as e:  # noqa: BLE001
      code, text = -1, f"gate error: {type(e).__name__}: {e}"
    return judge(m, code, text, time.monotonic() - t1)

  with concurrent.futures.ThreadPoolExecutor(max_workers=max(1, min(jobs, 2))) as pool:
    verdicts = list(pool.map(one, ms))
  shutil.rmtree(out, ignore_errors=True)
  print(f"grey cases: one build of {built:.0f} s", flush=True)
  return [{**v, "built": built} for v in verdicts]


def run_group_in_private_tree(ms: list, timeout: int, jobs: int, run_dir: Path) -> list[dict]:
  """run_group in an overlay view of the tree: its edits and builds vanish with it (also with --jobs 1)."""
  case = run_dir / "grey"
  for d in ("upper", "work"):
    (case / d).mkdir(parents=True)
  result = case / "verdict.json"
  inner = [sys.executable, "-m", "openpilot.starpilot.sidepod.tests.isolation.mutations", "--run-group", ",".join(m.id for m in ms),
           "--verdict-file", str(result), "--timeout", str(timeout), "--jobs", str(jobs)]
  t0 = time.monotonic()
  try:
    code, out = run_isolated(case_argv(str(Path(BASEDIR)), case, inner), case, timeout * 4)
    if result.exists():
      return json.loads(result.read_text())
    return [gate_error(m.id, time.monotonic() - t0, f"no verdict from the grey cases (exit {code})\n{out[-1500:]}") for m in ms]
  except Exception as e:  # noqa: BLE001
    return [gate_error(m.id, time.monotonic() - t0, f"{type(e).__name__}: {e}") for m in ms]
  finally:
    rmtree_force(case)


OVERLAY_ROOT = Path.home() / ".cache" / "sidepod_gate"


GATE_ERROR = "GATE ERROR"


def gate_error(case_id: str, seconds: float, why: str) -> dict:
  """A case that produced no verdict (timeout, crash of the case process, exception in the runner): NOT caught, so the gate is red, and the other cases are still reported."""
  return {"id": case_id, "result": GATE_ERROR, "caught": False, "code": -1, "seconds": seconds, "by": "", "tail": f"gate error: {why}"}


def case_argv(tree, case: Path, inner: list[str]) -> list[str]:
  """`inner` in an overlay view of `tree` (copy-on-write: its edits and builds land in `case`/upper and vanish with it), mounted at the same path in a mount namespace
  of its own, and as PID 1 of a PID namespace of its own: when this process is killed (--kill-child) the whole tree of the case goes with it, pytest and its worlds included."""
  script = f'mount -t overlay overlay -o lowerdir={tree},upperdir={case}/upper,workdir={case}/work {tree} && cd {tree} && exec "$@"'
  return ["unshare", "--user", "--map-root-user", "--mount", "--pid", "--fork", "--kill-child", "--mount-proc", "bash", "-c", script, "_", *inner]


def _die_with_parent():
  ctypes.CDLL(None, use_errno=True).prctl(1, signal.SIGKILL)       # PR_SET_PDEATHSIG: a case must not outlive the gate that started it


def _stragglers(marker: str) -> list[int]:
  """pids (any namespace below ours) whose command line carries `marker`"""
  mine, found = os.getpid(), []
  for d in os.listdir("/proc"):
    if d.isdigit() and int(d) != mine:
      try:
        if marker in open(f"/proc/{d}/cmdline", "rb").read().decode(errors="replace"):
          found.append(int(d))
      except OSError:
        pass
  return found


def run_isolated(argv: list[str], case: Path, timeout: float) -> tuple[int | None, str]:
  """Run `argv` (built by case_argv) in a session of its own. -> (exit code, output); (None, why) on a timeout, after the case's whole process tree is dead."""
  p = subprocess.Popen(argv, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, start_new_session=True, preexec_fn=_die_with_parent)
  try:
    out, _ = p.communicate(timeout=timeout)
    return p.returncode, out
  except subprocess.TimeoutExpired:
    try:
      os.killpg(p.pid, signal.SIGKILL)                              # unshare and everything it started that we can see ...
    except OSError:
      pass
    p.kill()                                                         # ... and --kill-child takes the namespace's PID 1, so the kernel ends every process inside, setsid ones too
    p.communicate()
    deadline = time.monotonic() + 60
    while _stragglers(str(case)) and time.monotonic() < deadline:
      time.sleep(0.2)
    return None, f"the case process timed out after {timeout:.0f} s and its process tree was killed"


def rmtree_force(path: Path):
  """shutil.rmtree that also removes an overlay's `work/work` folder (the kernel makes it mode 000): every folder is made accessible before it is listed."""
  path = Path(path)
  if not path.exists():
    return
  stack = [path]
  while stack:
    d = stack.pop()
    try:
      os.chmod(d, 0o700)
      stack.extend(c for c in d.iterdir() if c.is_dir() and not c.is_symlink())
    except OSError:
      pass
  shutil.rmtree(path)


def run_case_in_private_tree(m: M, timeout: int, run_dir: Path) -> dict:
  """The same case in a child process whose view of the tree is an overlay of the real one (case_argv). -> the verdict (a gate error when the child produced none)."""
  case = run_dir / m.id
  for d in ("upper", "work"):
    (case / d).mkdir(parents=True)
  result = case / "verdict.json"
  inner = [sys.executable, "-m", "openpilot.starpilot.sidepod.tests.isolation.mutations", "--run-case", m.id, "--verdict-file", str(result), "--timeout", str(timeout)]
  t0 = time.monotonic()
  try:
    code, out = run_isolated(case_argv(str(Path(BASEDIR)), case, inner), case, timeout + 900)
    if result.exists():
      return json.loads(result.read_text())
    if code is None:
      return gate_error(m.id, time.monotonic() - t0, out)
    return gate_error(m.id, time.monotonic() - t0, f"no verdict from the case process (exit {code})\n{out[-1200:]}")
  finally:
    rmtree_force(case)


def run_one(m: M, timeout: int, run_dir: Path) -> dict:
  """One case of the parallel gate; an exception of any kind is the case's gate error (counts as NOT caught: the gate is red), never the end of the reporting of the others."""
  t0 = time.monotonic()
  try:
    return run_case_in_private_tree(m, timeout, run_dir)
  except Exception as e:  # noqa: BLE001
    return gate_error(m.id, time.monotonic() - t0, f"{type(e).__name__}: {e}")


def clear_stale_runs():
  """Scratch folders of gates that died (killed, power loss): each run folder holds the pid of its gate; one whose gate is gone is removed."""
  for d in OVERLAY_ROOT.glob("gate-*"):
    try:
      pid = int((d / "pid").read_text())
      os.kill(pid, 0)
      continue                                                       # its gate is alive (another gate of this user): leave it
    except (OSError, ValueError):
      rmtree_force(d)


def mem_available_gb() -> float:
  for line in open("/proc/meminfo"):
    if line.startswith("MemAvailable:"):
      return int(line.split()[1]) / 1048576
  return 1e9


def main():
  ap = argparse.ArgumentParser()
  ap.add_argument("--fast", action="store_true")
  ap.add_argument("--world", action="store_true")
  ap.add_argument("--only", default="")
  ap.add_argument("--write-hashes", action="store_true")
  ap.add_argument("--timeout", type=int, default=1500)
  ap.add_argument("--jobs", type=int, default=6)
  ap.add_argument("--verdicts", default="")
  ap.add_argument("--run-case", default="", help="internal: run this one case in this process's tree and write --verdict-file")
  ap.add_argument("--verdict-file", default="")
  ap.add_argument("--run-group", default="", help="internal: run these cases of the shared build in this process's tree and write --verdict-file")
  args = ap.parse_args()
  if args.write_hashes:
    write_hashes()
    return 0
  if args.run_case:
    m = next(x for x in MUTATIONS if x.id == args.run_case)
    Path(args.verdict_file).write_text(json.dumps(run_case(m, args.timeout)))
    return 0
  if args.run_group:
    ms = [x for x in MUTATIONS if x.id in args.run_group.split(",")]
    Path(args.verdict_file).write_text(json.dumps(run_group(ms, args.timeout, args.jobs)))
    return 0
  chosen = [m for m in MUTATIONS if (not args.only or m.id in args.only.split(",")) and (not args.fast or not m.world) and (not args.world or m.world)]
  verdicts: dict[str, dict] = {}

  def report(m: M, v: dict):
    m.result = v["result"]
    verdicts[m.id] = v
    print(f"{m.id:5} {m.result:10} {v['seconds']:6.1f}s  {m.what}  [{m.design}]" + (f"  caught by {v['by']}" if v["by"] else ""), flush=True)
    if not v["caught"]:
      print(v["tail"], flush=True)

  t_all = time.monotonic()
  shared = [m for m in chosen if m.group]
  alone = [m for m in chosen if not m.group]
  OVERLAY_ROOT.mkdir(parents=True, exist_ok=True)
  clear_stale_runs()
  run_dir = Path(tempfile.mkdtemp(prefix="gate-", dir=OVERLAY_ROOT))
  (run_dir / "pid").write_text(str(os.getpid()))
  try:
    if args.jobs <= 1:
      for m in alone:
        report(m, run_case(m, args.timeout))
      for m, v in zip(shared, run_group_in_private_tree(shared, args.timeout, 1, run_dir) if shared else [], strict=True):
        report(m, v)
    else:
      order = sorted(alone, key=lambda m: not m.world)              # the cases that boot worlds are the long ones: first

      def wait_for_memory():
        while mem_available_gb() < 10:                              # the machine keeps 10 GB free
          time.sleep(2)

      def task(m: M) -> list:
        wait_for_memory()
        return [(m, run_one(m, args.timeout, run_dir))]

      def group_task() -> list:
        wait_for_memory()
        return list(zip(shared, run_group_in_private_tree(shared, args.timeout, args.jobs, run_dir), strict=True))

      with concurrent.futures.ThreadPoolExecutor(max_workers=args.jobs) as pool:
        first = [m for m in order if m.world]
        futures = [pool.submit(task, m) for m in first]
        futures += [pool.submit(group_task)] if shared else []
        futures += [pool.submit(task, m) for m in order if not m.world]
        for fut in concurrent.futures.as_completed(futures):
          for m, v in fut.result():
            report(m, v)
  finally:
    rmtree_force(run_dir)
  bad = [m for m in chosen if not verdicts[m.id]["caught"]]
  print(f"\n{len(chosen) - len(bad)} of {len(chosen)} behave as expected; not caught: {[m.id for m in bad]}   (wall time {time.monotonic() - t_all:.0f} s, jobs {max(1, args.jobs)})")
  if args.verdicts:
    Path(args.verdicts).write_text(json.dumps({m.id: {"result": verdicts[m.id]["result"], "by": verdicts[m.id]["by"]} for m in chosen}, indent=1, sort_keys=True) + "\n")
  if not args.only and not args.fast and not args.world and not bad:
    write_hashes()
  return 1 if bad else 0


if __name__ == "__main__":
  sys.exit(main())
