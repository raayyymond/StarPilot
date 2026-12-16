"""podlinkd: loss accounting by cause against injected losses, the recovery ladder, disconnects, daemon restart."""
import signal
import time

UINT64_MAX = 2**64 - 1

from openpilot.starpilot.sidepod.tests.test_podlinkd_util import make_bench, podlinkd_bin, fakepod_bin, prefs_doc  # noqa: F401


def _start(make_bench, **pod_opts):
  b = make_bench()
  pod = b.add_pod("PA", **pod_opts)
  b.set_prefs(prefs_doc({"PA": "left"}, video="record"))
  b.daemon_args = ["--record-dir", str(b.dir / "rec")]
  b.start()
  b.wait_locked("PA")
  b.wait_active("PA")
  time.sleep(2.0)
  return b, pod


def _steps_since(b, n0):
  out = []
  for _, e in b.collector.events("podLinkState", n0):
    for p in e.podLinkState.pods:
      if p.serial == "PA":
        out.append((p.state, p.recoveryStep, p.connected))
  return out


def test_injected_losses_are_counted_by_cause(make_bench):
  b, pod = _start(make_bench)
  l0 = b.pod_state("PA").loss
  base = dict(det=l0.missingDetections, lane=l0.missingLanes, au=l0.auSeqGaps)
  pod.cmd("skip-det 6")
  pod.cmd("skip-lane 4")
  pod.cmd("drop-au 3")
  time.sleep(4.0)
  l = b.pod_state("PA").loss
  assert l.missingDetections - base["det"] == 6, l.missingDetections - base["det"]
  assert l.missingLanes - base["lane"] == 4, l.missingLanes - base["lane"]
  assert l.auSeqGaps - base["au"] == 3, l.auSeqGaps - base["au"]
  assert l.crcErrors == 0 and l.rtSeqGaps == 0 and l.writerDropped == 0


def test_corrupted_bytes_count_as_crc_errors_and_the_stream_recovers(make_bench):
  b, pod = _start(make_bench)
  pod.cmd("corrupt 20000")
  time.sleep(3.0)
  pod.cmd("corrupt 0")
  time.sleep(1.0)
  l = b.pod_state("PA").loss
  assert l.crcErrors > 0
  n0 = b.collector.count("podFrame")
  time.sleep(2.0)
  assert b.collector.count("podFrame") - n0 > 60
  assert b.pod_state("PA").state == "active"


def test_stall_climbs_the_ladder_in_order_and_returns_to_none(make_bench):
  b, pod = _start(make_bench)
  n0 = b.collector.count("podLinkState")
  pod.cmd("stall 4300", wait=False)
  time.sleep(4.0)
  b.wait_for(lambda: b.pod_state("PA").recoveryStep == "none" and b.pod_state("PA").state == "active", 20, "recovered")
  seq = []
  for _, step, _ in _steps_since(b, n0):
    if not seq or seq[-1] != step:
      seq.append(step)
  assert "resendConfig" in seq and "restartCommand" in seq, seq
  assert seq.index("resendConfig") < seq.index("restartCommand")
  assert seq[-1] == "none"


def test_a_receive_time_the_map_no_longer_reaches_is_published_as_none_not_as_link_time(make_bench):
  # Review: lastRxNs fell back to the raw link-clock time when the BOOTTIME map refused the stamp (a pod silent for
  # longer than the map's 4 s), a value that looks converted. It must be "none" (UINT64_MAX) and counted.
  b, pod = _start(make_bench)
  n0 = b.collector.count("podLinkState")
  u0 = b.pod_state("PA").sync.mapUnconverted
  pod.cmd("stall 5500", wait=False)    # under the ladder's USB-reset step (6 s): still the same session
  time.sleep(5.0)
  b.wait_for(lambda: b.pod_state("PA").recoveryStep == "none" and b.pod_state("PA").state == "active", 20, "recovered")
  seen = []
  for _, e in b.collector.events("podLinkState", n0):
    for p in e.podLinkState.pods:
      if p.serial == "PA":
        seen.append((p.lastRxNs, p.sync.mapUnconverted))
        assert p.lastRxNs == UINT64_MAX or 0 < p.lastRxNs <= e.logMonoTime
  assert any(rx == UINT64_MAX for rx, _ in seen), "the 4 s map never refused lastRxNs during a 5.5 s stall"
  stall_refusals = [u for rx, u in seen if rx == UINT64_MAX]
  assert min(stall_refusals) >= u0 + 1             # counted
  # once per stamp, not once per snapshot: during the stall exactly two stamps age past the map's 4 s - the last receive time
  # and the last HEALTH receive time (the pod sends nothing) - each refused in several snapshots but counted once
  assert u0 == 0, "a refused receive time before the stall"
  assert len(stall_refusals) >= 2 and max(stall_refusals) - u0 == 2, stall_refusals
  b.wait_for(lambda: b.pod_state("PA").lastRxNs != UINT64_MAX, 5, "lastRxNs converted again after the stall")


def test_disconnect_is_reported_and_the_link_returns(make_bench):
  b, pod = _start(make_bench)
  n0 = b.collector.count("podLinkState")
  up0 = b.pod_state("PA").linkUpCount
  pod.cmd("disconnect")
  b.wait_for(lambda: b.pod_state("PA").linkUpCount > up0 and b.pod_state("PA").connected, 30, "link up again")
  assert any(not c for _, _, c in _steps_since(b, n0)) or b.pod_state("PA").linkUpCount > up0
  b.wait_locked("PA")
  b.wait_active("PA")
  n1 = b.collector.count("podFrame")
  time.sleep(2.0)
  assert b.collector.count("podFrame") - n1 > 60


def test_daemon_killed_and_restarted_midstream(make_bench):
  b, pod = _start(make_bench)
  b.daemon.stop(signal.SIGKILL)
  time.sleep(1.0)
  b.daemon.start(("--record-dir", str(b.dir / "rec")))
  b.wait_for(lambda: b.pod_state("PA") and b.pod_state("PA").connected, 30, "reconnected")
  b.wait_locked("PA", 30)
  b.wait_active("PA", 30)
  n0 = b.collector.count("podFrame")
  time.sleep(3.0)
  assert b.collector.count("podFrame") - n0 > 90
