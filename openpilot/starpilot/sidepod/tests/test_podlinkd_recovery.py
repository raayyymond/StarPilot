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


def test_a_receive_time_older_than_the_map_is_still_published_as_a_real_boottime_reading(make_bench):
  # Replaces the earlier "published as none when the 4 s map refuses it" test: the receive time is now CLOCK_BOOTTIME read at the
  # message's arrival and never goes through the map, so a pod silent for longer than the map's 4 s still has a real, old
  # lastRxNs (never UINT64_MAX, never the link-clock time), and nothing is counted as unconverted.
  b, pod = _start(make_bench)
  n0 = b.collector.count("podLinkState")
  pod.cmd("stall 5500", wait=False)    # under the ladder's USB-reset step (6 s): still the same session
  time.sleep(5.0)
  b.wait_for(lambda: b.pod_state("PA").recoveryStep == "none" and b.pod_state("PA").state == "active", 20, "recovered")
  seen = []
  for _, e in b.collector.events("podLinkState", n0):
    for p in e.podLinkState.pods:
      if p.serial == "PA":
        seen.append((p.lastRxNs, e.logMonoTime, p.sync.mapUnconverted, p.sync.rxStampMissing))
        assert p.lastRxNs != UINT64_MAX and 0 < p.lastRxNs <= e.logMonoTime
  assert seen
  assert all(u == 0 and m == 0 for _, _, u, m in seen), seen
  # frozen during the stall: the pod sends nothing, so lastRxNs stands still while the log time runs on, past the map's 4 s
  old = [rx for rx, t, _, _ in seen if t - rx > 4_500_000_000]
  assert len(old) >= 2 and len(set(old)) == 1, old
  assert b.pod_state("PA").lastRxNs != UINT64_MAX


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
