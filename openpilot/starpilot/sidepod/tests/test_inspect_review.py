"""Findings of the independent review of the inspector: sync statistics and the sentinel, messages before the first lock, bounded
work per HTTP request, no filesystem paths from the network, bounded per-frame memory.  Each test says what the code did before."""
import io
import json
import shutil
from contextlib import redirect_stderr, redirect_stdout

import pytest

from openpilot.starpilot.galaxy import sidepod_http as H
from openpilot.starpilot.sidepod.podinspect import analyze, cli, store
from openpilot.starpilot.sidepod.podinspect import commands as C
from openpilot.starpilot.sidepod.tests.make_fake_route import make_fake_route, pod_root_env  # noqa: F401
from openpilot.starpilot.sidepod.tests.test_inspect_http import Handler


@pytest.fixture(scope="module")
def prelock(tmp_path_factory, pod_root_env):
  # both pods start without a clock model: state init, bound UINT64_MAX, unconverted stamps, for the first second
  return make_fake_route(tmp_path_factory.mktemp("prelock") / "root", route="0000002a--prelock", n_segments=1, segment_s=6.0, defects=False, video=False, prelock_s=1.0)


@pytest.fixture(scope="module")
def neverlock(tmp_path_factory, pod_root_env):
  return make_fake_route(tmp_path_factory.mktemp("never") / "root", route="0000002a--never", n_segments=1, segment_s=3.0, defects=False, video=False, prelock_s=100.0)


def run_cli(*argv):
  out, err = io.StringIO(), io.StringIO()
  with redirect_stdout(out), redirect_stderr(err):
    code = cli.main([str(a) for a in argv])
  return code, out.getvalue(), err.getvalue()


# ---------------------------------------------------------------- M7
def test_sync_statistics_ignore_the_sentinel_and_unconverted_rows(prelock):
  doc = C.cmd_summary(prelock.route, prelock.root)
  for pod in doc["pods"]:
    assert pod["sync_max_bound_us"] is not None and pod["sync_max_bound_us"] < 1000      # before: ~1.8e13 (UINT64_MAX in microseconds)
    assert pod["sync_rows_unconverted_share"] == 0      # the rows before the first lock (init) are not counted: A2 bounds link-up to lock
  sync = C.cmd_sync(prelock.route, prelock.root)
  assert sync["pods"] == [] or all(p["online"]["bound_us"]["max"] < 1000 for p in sync["pods"])
  for p in sync["pods"]:
    assert 0 <= p["online"]["unconverted_share"] < 0.5 and all(r["bound_us"] is None or r["bound_us"] < 1000 for r in p["series"])


def test_sync_statistics_exclude_rows_that_are_not_locked_or_holdover():
  assert analyze.SYNC_SENTINEL == (1 << 64) - 1 and analyze.CONVERTED == ("locked", "holdover")
  a = analyze.Pod(0)
  assert a.max_bound == 0 and a.first_lock is None


def test_messages_before_the_first_lock_are_information_not_a_finding(prelock):
  # before: times_not_converted (warn) from the first second -> exit code 1 on a perfectly healthy route
  doc = C.cmd_summary(prelock.route, prelock.root)
  assert doc["findings"] == []
  assert all(p["unconverted_before_first_lock"] > 0 and p["first_lock_s"] >= 1.0 for p in doc["pods"])
  assert all(s["unconverted_before_first_lock"] == s["unconverted"] for p in doc["pods"] for s in p["streams"])
  code, out, err = run_cli("summary", prelock.route, "--root", prelock.root, "--json")
  assert code == 0 and err == "" and json.loads(out)["findings"] == []


def test_a_pod_that_never_locks_is_a_finding(neverlock):
  doc = C.cmd_summary(neverlock.route, neverlock.root)
  codes = {(f["code"], f["pod"]) for f in doc["findings"]}
  assert codes == {("sync_never_locked", 0), ("sync_never_locked", 1)}          # and its unconverted messages are not extra findings
  assert run_cli("summary", neverlock.route, "--root", neverlock.root, "--json")[0] == 1


def test_unconverted_messages_after_the_first_lock_are_still_findings():
  # the fake route's reconnect second (state init, unconverted stamps) comes after pod 1's first lock: reported as before
  a = analyze.Analysis.__new__(analyze.Analysis)
  a.pods = {0: analyze.Pod(0)}
  a.pods[0].first_lock = 1_000
  s = analyze.Stream("frame", 0, 0, "left")
  a.pod = lambda slot: a.pods[slot]
  a._unconverted(s, {"pod": 0, "t": 500})
  a._unconverted(s, {"pod": 0, "t": 2_000})
  assert s.unconverted == 2 and s.unconverted_prelock == 1


def test_a_message_with_a_locked_state_is_never_before_the_first_lock_whatever_the_file_order():
  # podlog writes the first IMU rows BEFORE the first link-state row: first_lock is still None then (the finding was hidden as "before the first lock")
  a = analyze.Analysis.__new__(analyze.Analysis)
  a.pods = {0: analyze.Pod(0)}
  a.pod = lambda slot: a.pods[slot]
  s = analyze.Stream("imu", 0, -1, "left")
  a._unconverted(s, {"pod": 0, "t": 1_000, "sync": "locked"}, 0)          # no first lock seen yet, but its own state is locked
  assert s.unconverted == 1 and s.unconverted_prelock == 0 and s.first_unconv_t == 1_000
  a._unconverted(s, {"pod": 0, "t": 1_100, "sync": "init"})               # a pod without a clock model, no lock yet: pre-lock
  assert s.unconverted == 2 and s.unconverted_prelock == 1
  a.pods[0].first_lock = 2_000
  a._unconverted(s, {"pod": 0, "t": 1_500, "sync": "init"})               # without a clock model and before the lock in time: pre-lock
  a._unconverted(s, {"pod": 0, "t": 2_500, "sync": "init"})               # without a clock model AFTER the lock (a restart): a finding
  a._unconverted(s, {"pod": 0, "t": 1_900, "sync": "holdover"})           # holdover is a clock model: a finding
  assert s.unconverted == 5 and s.unconverted_prelock == 2


def _link_rows(states):
  from openpilot.starpilot.sidepod.tests.prestart_util import T0
  return [{"k": "link", "t": T0 + i * 500_000_000, "pods": [{"slot": 0, "connected": True, "sessionId": 1, "state": "active",
                                                            "sync": {"state": st, "boundNs": analyze.SYNC_SENTINEL if st == "init" else 1000}}]}
          for i, st in enumerate(states)]


def _pod_of(rows, monkeypatch):
  from types import SimpleNamespace
  from openpilot.starpilot.sidepod.tests import prestart_util as U
  data = U._Data(rows)
  monkeypatch.setattr(analyze, "load_segment", lambda sel, seg: data)
  monkeypatch.setattr(analyze, "route_t0", lambda sel: U.T0)
  return analyze.Analysis(SimpleNamespace(segs=[0])).pods[0]


def test_row_share_unconverted_counts_only_rows_after_the_first_lock(monkeypatch):
  # link-up in init before the first lock: not counted (before: 1 of 6 rows = 0.1667 > the 0.0005 of row A4)
  p = _pod_of(_link_rows(["init", "locked", "locked", "locked", "locked", "locked"]), monkeypatch)
  assert p.rows_connected == 6 and p.rows_after_lock == 5 and p.rows_unconverted == 0
  # a later loss of the lock still counts
  p = _pod_of(_link_rows(["init", "locked", "locked", "lost", "init", "locked"]), monkeypatch)
  assert p.rows_after_lock == 5 and p.rows_unconverted == 2
  # never locked: nothing after the lock (the sync_never_locked finding covers it)
  p = _pod_of(_link_rows(["init", "init"]), monkeypatch)
  assert p.rows_after_lock == 0 and p.rows_unconverted == 0 and p.first_lock is None


def _session_rows(spec):
  """spec: (sessionId, sync state, connected, pod state, faultBits) per row, 0.5 s apart"""
  from openpilot.starpilot.sidepod.tests.prestart_util import T0
  return [{"k": "link", "t": T0 + i * 500_000_000, "pods": [{"slot": 0, "connected": c, "sessionId": sid, "state": ps, "faultBits": fb,
                                                            "sync": {"state": st, "boundNs": analyze.SYNC_SENTINEL if st == "init" else 1000}}]}
          for i, (sid, st, c, ps, fb) in enumerate(spec)]


def test_a4_first_lock_is_per_pod_session(monkeypatch):
  # every reconnect starts a new session in sync init: that re-lock is not "after the first lock" (A2 bounds it), the run's first lock is not the only one
  rows = [(1, "init", True, "active", 0), (1, "locked", True, "active", 0), (1, "locked", True, "active", 0),
          (2, "init", True, "unknown", 0), (2, "init", True, "standby", 0), (2, "locked", True, "active", 0), (2, "locked", True, "active", 0),
          (3, "init", True, "active", 0), (3, "locked", True, "active", 0)]
  p = _pod_of(_session_rows(rows), monkeypatch)
  assert p.rows_unconverted == 0 and p.rows_after_lock == 5
  # a loss of lock INSIDE a later session still counts (and the first session's too)
  rows = rows[:5] + [(2, "locked", True, "active", 0), (2, "lost", True, "active", 0), (2, "init", True, "active", 0), (2, "locked", True, "active", 0)]
  assert _pod_of(_session_rows(rows), monkeypatch).rows_unconverted == 2


def test_fault_span_uses_only_rows_with_a_pod_state_and_names_the_bits(monkeypatch):
  # one fault, set across a reconnect: the placeholder row of the new session (state unknown, faultBits 0) and the disconnected rows do not close it
  rows = [(1, "locked", True, "active", 0), (1, "locked", True, "standby", 0x100), (1, "locked", True, "active", 0x100),
          (1, "init", False, "unknown", 0),
          (2, "init", True, "unknown", 0), (2, "init", True, "standby", 0x100), (2, "locked", True, "active", 0x100), (2, "locked", True, "active", 0)]
  from types import SimpleNamespace
  from openpilot.starpilot.sidepod.tests import prestart_util as U
  data = U._Data(_session_rows(rows))
  monkeypatch.setattr(analyze, "load_segment", lambda sel, seg: data)
  monkeypatch.setattr(analyze, "route_t0", lambda sel: U.T0)
  a = analyze.Analysis(SimpleNamespace(segs=[0]))
  faults = [f for f in a.findings() if f["code"] == "fault"]
  assert len(faults) == 1 and faults[0]["count"] == 1 and faults[0]["names"] == ["watchdog"] and faults[0]["fault_bits"] == 0x100
  assert faults[0]["duration_s"] == 3.0   # row 1 (0.5 s) to the clearing row 7 (3.5 s)
  assert analyze.fault_names(0x101) == ["cam0", "watchdog"] and analyze.fault_names(1 << 11) == ["bit11"] and analyze.fault_names(0) == []


def _imu_row(i, rx, t, conv=True):
  from openpilot.starpilot.sidepod.tests.prestart_util import T0
  return {"k": "imu", "t": T0 + t, "pod": 0, "side": "left", "batch": i, "seq": i, "tick_int": 0, "int_p": 1_000 + i * 20_000_000, "tx_p": 0, "conv": conv,
          "int": 0, "tx": 0, "rx": T0 + rx, "pub": T0 + t, "sync": "locked", "bound": 1000, "sbound": 0, "tflags": 0, "n": 2, "tick0": i * 944,
          "tick1": i * 944 + 472, "tick_ps": 21180000, "overruns": 0, "ns0": 0, "ns1": 0}


def test_imu_presence_and_first_time_follow_the_receive_time_not_the_log_time_of_held_batches(monkeypatch):
  from types import SimpleNamespace
  from openpilot.starpilot.sidepod.tests import prestart_util as U
  ms = 1_000_000
  rows = []
  # batches 0..49 arrive every 20 ms from 0 but are held and logged together at 1.0 s; 50.. are logged on arrival. Batches 20..34 never arrived (a real 320 ms outage).
  for i in range(50):
    if not 20 <= i < 35:
      rows.append(_imu_row(i, i * 20 * ms, 1000 * ms + i * 20_000))
  for i in range(50, 100):
    rows.append(_imu_row(i, i * 20 * ms, i * 20 * ms))
  data = U._Data(rows)
  monkeypatch.setattr(analyze, "load_segment", lambda sel, seg: data)
  monkeypatch.setattr(analyze, "route_t0", lambda sel: U.T0)
  a = analyze.Analysis(SimpleNamespace(segs=[0]))
  s = [x for x in a.streams.values() if x.kind == "imu"][0]
  assert s.t_first == U.T0                                    # the first arrival, not the burst at 1.0 s
  assert s.t_last == U.T0 + 99 * 20 * ms
  assert len(s.presence) == 2 and s.presence[0][1] == U.T0 + 19 * 20 * ms and s.presence[1][0] == U.T0 + 35 * 20 * ms   # the outage inside the held span is visible


# ---------------------------------------------------------------- per-frame memory
def test_frame_queue_is_compact_and_trimmed():
  q = analyze.FrameQueue()
  for i in range(10_000):
    q.add(0, i, 1000 + i, 0)
  assert q.fid.itemsize + q.t.itemsize + q.epoch.itemsize + q.seg.itemsize <= 24
  q.head = {"det": 9000, "lane": 8500}
  q.trim()
  assert len(q.t) == 10_000 - 8500 and q.head == {"det": 500, "lane": 0} and q.fid[q.head["det"]] == 9000
  q.head = {"det": 100, "lane": 0}
  q.trim()                                                     # a kind that has not started pins nothing beyond what it has read
  assert len(q.t) == 10_000 - 8500


def test_analysis_keeps_no_tuple_per_frame(prelock):
  a = C.analysis(store.select(prelock.route, prelock.root))
  assert not hasattr(a, "frames") and a.queues and all(len(q.t) <= 6 * 20 + 5 for q in a.queues.values())
  assert not any(a.det_seen.values()) or all(len(v) < 5 for v in a.det_seen.values())     # resolved frames leave the set


# ---------------------------------------------------------------- HTTP
def test_http_request_does_not_accept_filesystem_paths(prelock, tmp_path, monkeypatch):
  # before: a spec that names a directory relative to the server's working directory was read as a route
  seg = tmp_path / "cwd" / "elsewhere--0"
  seg.mkdir(parents=True)
  shutil.copy(next(d for d in prelock.dirs).rstrip("/") + "/podlog.zst", seg / "podlog.zst")
  monkeypatch.chdir(tmp_path / "cwd")
  monkeypatch.setattr(store.Paths, "log_root", lambda: prelock.root)
  assert C.cmd_summary("elsewhere--0", prelock.root)["route"] == "elsewhere"      # the CLI keeps the convenience
  path = H.PREFIX + "summary"
  h = Handler(path + "?route=elsewhere--0")
  H.get(h, path)
  assert h.sent[0] == 404 and h.sent[1]["code"] == "route_not_found"
  assert store.ALLOW_PATHS.get() is True                                         # restored after the request
  h = Handler(path + "?route=" + prelock.route)
  H.get(h, path)
  assert h.sent[0] == 200


def test_routes_health_request_does_bounded_work_and_fills_in_over_requests(tmp_path_factory, monkeypatch):
  root = tmp_path_factory.mktemp("many") / "root"
  pod = tmp_path_factory.mktemp("manypod")                                      # its own pod root: only these five routes
  monkeypatch.setenv("POD_LOG_ROOT", str(pod))
  names = [f"0000000{i}a--0123456789" for i in range(5)]
  for n in names:
    make_fake_route(root, route=n, n_segments=1, segment_s=2.0, defects=False, video=False, pod_root=pod)
  monkeypatch.setattr(store.Paths, "log_root", lambda: str(root))
  built = []

  class Counting(analyze.Analysis):
    def __init__(self, sel):
      built.append(sel.route)
      super().__init__(sel)
  monkeypatch.setattr(C, "Analysis", Counting)
  C._ACACHE.clear()
  C._HEALTH.clear()
  query = {"health": ["1"], "limit": ["1000"], "all": ["1"]}
  doc = H.answer("routes", query)[0]
  assert len(built) == H.HEALTH_BUDGET                                           # before: all five, with the global lock held
  assert sum(1 for r in doc["routes"] if r.get("health_pending")) == len(names) - H.HEALTH_BUDGET
  assert all("findings" in r for r in doc["routes"] if not r.get("health_pending"))
  doc = H.answer("routes", query)[0]
  assert len(built) == len(names) and not any(r.get("health_pending") for r in doc["routes"])
  assert all(r["segments"][0]["health"] in ("ok", "warn", "bad") for r in doc["routes"])
  H.answer("routes", query)
  assert len(built) == len(names)                                                # cached: no more analysis
  assert C.cmd_routes(None, None, True, 1000, True)["routes"][0].get("health_pending") is None   # the CLI is not budgeted
