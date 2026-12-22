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


# ---- the pod leaves the commanded mode by itself: the configuration is sent again -----------------------------
def _configs(pod):
  return [ln for ln in pod.out if ln.startswith("config ")]


def _frames_flow(b):
  n0 = b.collector.count("podFrame")
  time.sleep(1.0)
  return b.collector.count("podFrame") - n0 > 30


def _watch_configs(pod, seconds):
  """arrival times (s from now) of the configurations the pod gets in the next `seconds`"""
  seen, times, t0 = len(_configs(pod)), [], time.monotonic()
  while time.monotonic() - t0 < seconds:
    n = len(_configs(pod))
    times += [time.monotonic() - t0] * (n - seen)
    seen = n
    time.sleep(0.01)
  return times


def test_pod_that_fell_back_to_standby_is_activated_again(make_bench):
  b, pod = _start(make_bench)
  up0, n = b.pod_state("PA").linkUpCount, len(_configs(pod))
  t0 = time.monotonic()
  pod.cmd("standby")
  b.wait_for(lambda: len(_configs(pod)) > n, 3, "the configuration sent again")
  assert time.monotonic() - t0 >= 0.45                       # not at once: a short contradiction is left alone
  assert "mode=1" in _configs(pod)[-1]
  b.wait_active("PA", 3)
  assert time.monotonic() - t0 < 2.0
  assert _frames_flow(b)
  time.sleep(2.0)
  assert len(_configs(pod)) == n + 1                         # exactly one
  assert b.pod_state("PA").linkUpCount == up0


def _pause_podlinkd(make_bench, timeout_ms, pause_s):
  b, pod = _start(make_bench, host_silence_ms=timeout_ms)
  assert not any("host-silent" in ln for ln in pod.out)
  up0 = b.pod_state("PA").linkUpCount
  b.daemon.proc.send_signal(signal.SIGSTOP)
  try:
    time.sleep(pause_s)
  finally:
    b.daemon.proc.send_signal(signal.SIGCONT)
  assert any("host-silent" in ln for ln in pod.out)
  time.sleep(1.0)
  b.wait_active("PA", 3)
  assert _frames_flow(b)
  assert b.pod_state("PA").linkUpCount == up0                # the same link session


# The regression test of the pause: 0.8 s stays under the recovery ladder's 1 s of silence, so only the comparison of modes can recover it.
def test_pause_under_the_ladder_longer_than_the_host_timeout(make_bench):
  _pause_podlinkd(make_bench, 500, 0.8)


# No-regression smoke test of the case seen on the device (pod default 2 s, 3 s pause).  It does NOT catch the missing re-send on a PC:
# whether the recovery ladder fires at the resume depends on which podlinkd thread runs first, and here it nearly always does and hides the fault.
def test_pause_of_3_s_recovers_smoke(make_bench):
  _pause_podlinkd(make_bench, 2000, 3.0)


def test_reassert_backs_off_while_the_pod_stays_in_standby_and_resets_when_it_runs(make_bench):
  b, pod = _start(make_bench)
  pod.cmd("standby 1000")                                    # accepts every configuration and stays in STANDBY
  times = _watch_configs(pod, 25.0)
  gaps = [round(y - x, 2) for x, y in zip(times, times[1:])]
  assert len(times) == 6, times                              # about 0.5, 1.5, 3.5, 7.5, 15.5, 23.5 s
  for gap, want in zip(gaps, (1, 2, 4, 8, 8), strict=True):
    assert want - 0.2 < gap < want + 0.6, gaps
  pod.cmd("standby")                                         # no longer refusing: the next re-send brings it back
  b.wait_active("PA", 10)
  time.sleep(1.0)
  t0 = time.monotonic()
  pod.cmd("standby")
  b.wait_for(lambda: b.pod_state("PA").state != "active", 2, "standby published")
  b.wait_active("PA", 3)
  assert time.monotonic() - t0 < 2.0                         # the back-off started again from nothing


def test_reassert_stops_when_the_configuration_is_rejected(make_bench):
  b, pod = _start(make_bench)
  n = len(_configs(pod))
  pod.cmd("reject 1000 2 12")
  pod.cmd("standby")
  b.wait_for(lambda: len(_configs(pod)) == n + 1, 3, "the configuration sent again")
  time.sleep(5.0)
  assert len(_configs(pod)) == n + 1


def test_pod_active_while_standby_is_wanted_is_told_again(make_bench):
  b, pod = _start(make_bench)
  b.set_prefs(prefs_doc({"PA": "left"}, mode="standby", video="record"))
  b.wait_for(lambda: b.pod_state("PA").state == "standby", 5, "standby")
  time.sleep(2.0)
  n = len(_configs(pod))
  pod.cmd("active")
  b.wait_for(lambda: len(_configs(pod)) > n, 3, "the configuration sent again")
  assert "mode=0" in _configs(pod)[-1]
  b.wait_for(lambda: b.pod_state("PA").state == "standby", 3, "standby again")
  time.sleep(2.0)
  assert len(_configs(pod)) == n + 1


def test_no_reassert_while_the_pod_is_in_fault(make_bench):
  b, pod = _start(make_bench)
  n = len(_configs(pod))
  pod.cmd("fault")
  b.wait_for(lambda: b.pod_state("PA").state == "fault", 3, "fault")
  time.sleep(4.0)
  assert len(_configs(pod)) == n
  pod.cmd("standby")                                         # control: out of FAULT the contradiction is acted on
  b.wait_for(lambda: len(_configs(pod)) == n + 1, 3, "the configuration sent again")
