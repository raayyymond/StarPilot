"""podlinkd: loss accounting by cause against injected losses, the recovery ladder, disconnects, daemon restart."""
import ctypes
import json
import os
import signal
import socket
import time
from pathlib import Path

import pytest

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


# ---- the recovery ladder must not take OUR stall for the pod's silence ------------------------------------------------
def _sigstop(b, seconds):
  b.daemon.proc.send_signal(signal.SIGSTOP)
  try:
    time.sleep(seconds)
  finally:
    b.daemon.proc.send_signal(signal.SIGCONT)


# The device case: at the resume the ladder looks before the first message is in.  On a PC the receive thread often wins that race, so the pod is
# kept quiet (`stall`: its writes block) from `lead` seconds before the pause until 0.3 s after it: then the order is the same on every run.
# `lead` moves the pause against the ladder's timers (the silence already there when the pause begins).
@pytest.mark.parametrize("lead", [0.0, 0.25, 0.5])
@pytest.mark.parametrize("pause_s", [3.0, 10.0])
def test_ladder_does_not_count_the_time_podlinkd_was_stopped(make_bench, pause_s, lead):
  b, pod = _start(make_bench, host_silence_ms=2000)
  up0, n0 = b.pod_state("PA").linkUpCount, b.collector.count("podLinkState")
  pod.cmd(f"stall {int((lead + pause_s + 0.3) * 1000)}")
  time.sleep(lead)
  _sigstop(b, pause_s)
  time.sleep(2.0)
  b.wait_active("PA", 3)
  assert _frames_flow(b)
  assert not any("restart-command" in ln for ln in pod.out)
  assert not {step for _, step, _ in _steps_since(b, n0)} & {"restartCommand", "usbReset"}
  assert b.pod_state("PA").linkUpCount == up0


# A pod that really is silent, with podlinkd stopped in the middle of it: the ladder still climbs, later by the time podlinkd was stopped.
@pytest.mark.parametrize("pause_s", [3.0, 10.0])
def test_silent_pod_still_gets_the_ladder_after_podlinkd_was_stopped(make_bench, pause_s):
  b, pod = _start(make_bench)
  up0, n0 = b.pod_state("PA").linkUpCount, b.collector.count("podLinkState")
  lead = 0.5
  pod.cmd("stall 60000")
  time.sleep(lead)
  _sigstop(b, pause_s)
  t0 = time.monotonic()
  pod.wait_out("restart-command", 8)
  restart_after = time.monotonic() - t0
  assert 3.0 - lead - 0.65 < restart_after < 3.0 - lead + 0.8, restart_after      # step 2: 3 s of silence with podlinkd watching
  b.wait_for(lambda: b.pod_state("PA").linkUpCount > up0, 15, "the USB reset and the link again")
  steps = [step for _, step, _ in _steps_since(b, n0)]
  assert "usbReset" in steps and steps.index("restartCommand") < steps.index("usbReset"), steps


def _stop_one_thread(pid, name, seconds):
  """Stops one thread (the oldest of that name); every other thread of the process keeps running."""
  libc = ctypes.CDLL(None, use_errno=True)
  libc.ptrace.argtypes = [ctypes.c_long, ctypes.c_long, ctypes.c_void_p, ctypes.c_void_p]
  tids = sorted(int(t) for t in os.listdir(f"/proc/{pid}/task") if Path(f"/proc/{pid}/task/{t}/comm").read_text().strip() == name)
  assert tids, name
  assert libc.ptrace(16, tids[0], None, None) == 0, os.strerror(ctypes.get_errno())   # PTRACE_ATTACH
  try:
    os.waitpid(tids[0], 0x40000000)                                                   # __WALL
    time.sleep(seconds)
  finally:
    libc.ptrace(17, tids[0], None, None)                                              # PTRACE_DETACH


# Only the link thread is held up: the receive threads go on stamping what arrives, and the backlog is then handled over many passes, its
# older messages after the first one.  Their arrival times must not take the silence clock back.
def test_ladder_ignores_the_backlog_after_only_the_link_thread_was_held_up(make_bench):
  b, pod = _start(make_bench)
  up0, n0 = b.pod_state("PA").linkUpCount, b.collector.count("podLinkState")
  _stop_one_thread(b.daemon.proc.pid, "podlinkd-0", 5.0)
  time.sleep(2.0)
  b.wait_active("PA", 3)
  assert _frames_flow(b)
  assert not any("restart-command" in ln for ln in pod.out)
  assert not {step for _, step, _ in _steps_since(b, n0)} & {"restartCommand", "usbReset"}
  assert b.pod_state("PA").linkUpCount == up0


def _usb_events(b):
  """the daemon's USB events (bound before the daemon starts)"""
  ev = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
  ev.bind(str(b.logroot / ".usbev"))
  ev.setblocking(False)
  got = []

  def drain():
    while True:
      try:
        got.append(json.loads(ev.recv(65536)))
      except BlockingIOError:
        return got
  return drain


# podlinkd runs a few ms of every ~306 ms (every pass late): a silent pod still gets the whole ladder, a talking one no step.
@pytest.mark.parametrize("silent", [True, False])
def test_ladder_under_a_podlinkd_that_keeps_running_late(make_bench, silent):
  b = make_bench()
  pod = b.add_pod("PA")
  events = _usb_events(b)
  b.set_prefs(prefs_doc({"PA": "left"}, video="record"))
  b.start()
  b.wait_locked("PA")
  b.wait_active("PA", 30)
  time.sleep(2.0)
  n0 = len(events())
  if silent:
    pod.cmd("stall 60000", wait=False)

  def steps():
    return [e["step"] for e in events()[n0:] if e["ev"] == "recovery" and e["step"] != "none"]
  t0 = time.monotonic()
  while time.monotonic() - t0 < 25 and not (silent and "usbReset" in steps()):
    b.daemon.proc.send_signal(signal.SIGSTOP)
    try:
      time.sleep(0.3)
    finally:
      b.daemon.proc.send_signal(signal.SIGCONT)
    time.sleep(0.006)
  if silent:
    assert steps()[:3] == ["resend", "restart", "usbReset"], steps()
    assert any("restart-command" in ln for ln in pod.out)
  else:
    assert not steps()
    assert not any("restart-command" in ln for ln in pod.out)


# After a stall of ours over 1 s the configuration goes out again, once; never to a pod in FAULT.
@pytest.mark.parametrize("fault", [False, True])
def test_configuration_is_sent_once_after_our_own_stall(make_bench, fault):
  b, pod = _start(make_bench)
  if fault:
    pod.cmd("fault 3")
    b.wait_for(lambda: b.pod_state("PA").state == "fault", 3, "fault")
    time.sleep(1.5)
  n = len(_configs(pod))
  b.daemon.proc.send_signal(signal.SIGSTOP)
  try:
    time.sleep(1.5)
  finally:
    b.daemon.proc.send_signal(signal.SIGCONT)
  time.sleep(2.0)
  assert len(_configs(pod)) == n + (0 if fault else 1), _configs(pod)[n:]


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


# ---- over-temperature: the FAULT is cleared once the pod has cooled (design 4.4) ------------------------------
# One "second" of the thermal times is 20 ms here: cool 1.2 s; then 1.2, 6, 18 s between attempts; reset after 12 s of running.
UNIT_MS = 20
COOL_S, RETRY_S, RESET_S = 60 * UNIT_MS / 1000, [r * UNIT_MS / 1000 for r in (0, 60, 300, 900)], 600 * UNIT_MS / 1000
OVERTEMP = 1 << 6
HOT, COOL = 1060, 600


def _thermal(make_bench, guard=1, unit_ms=UNIT_MS, args=()):
  """guard 0: a pod that drops bit 6 as soon as it is cool (the build on the board before thermal-guard)"""
  b = make_bench()
  pod = b.add_pod("PA", health_ms=100, thermal_guard=guard)
  b.set_prefs(prefs_doc({"PA": "left"}, video="record"))
  b.daemon_args = ["--record-dir", str(b.dir / "rec"), "--test-overtemp-second-ms", str(unit_ms), *args]
  b.start()
  b.wait_active("PA")
  return b, pod


def _clears(pod):
  return sum(ln == "clear-faults" for ln in pod.out)


def _daemon_lines(b, word):
  return [ln for ln in (b.dir / "daemon.log").read_text(errors="replace").splitlines() if word in ln]


def _overheat(b, pod):
  """the pod goes hot (FAULT) and cools at once: (when it was cool, clear-faults seen so far)"""
  n = _clears(pod)
  pod.cmd(f"temp {HOT}")
  b.wait_for(lambda: b.pod_state("PA").state == "fault", 3, "fault")
  pod.cmd(f"temp {COOL}")
  return time.monotonic(), n


def _cleared_after(b, pod, t0, n, seconds):
  """one CLEAR_FAULTS, about `seconds` after t0, and the pod streams again"""
  b.wait_for(lambda: _clears(pod) > n, seconds + 3, "clear-faults", interval=0.02)
  dt = time.monotonic() - t0
  assert seconds - 0.3 < dt < seconds + 1.0, dt
  b.wait_active("PA", 3)
  assert _clears(pod) == n + 1


BOTH_PODS = pytest.mark.parametrize("guard", [1, 0], ids=["pod-keeps-bit6", "pod-drops-bit6"])


@BOTH_PODS
def test_overtemp_fault_is_cleared_once_the_pod_has_cooled(make_bench, guard):
  b, pod = _thermal(make_bench, guard)
  t0, n = _overheat(b, pod)
  time.sleep(0.6 * COOL_S)
  p = b.pod_state("PA")
  assert p.state == "fault" and p.faultBits & OVERTEMP        # one FAULT, one name, also once cool
  _cleared_after(b, pod, t0, n, COOL_S)
  assert "mode=1" in _configs(pod)[-1]
  assert _frames_flow(b)
  time.sleep(2 * COOL_S)
  assert _clears(pod) == 1


@BOTH_PODS
def test_no_clear_faults_while_the_pod_is_hot(make_bench, guard):
  b, pod = _thermal(make_bench, guard)
  pod.cmd(f"temp {HOT}")
  b.wait_for(lambda: b.pod_state("PA").state == "fault", 3, "fault")
  time.sleep(3 * COOL_S)
  pod.cmd(f"temp {COOL}")                                    # cool, but not for long enough ...
  time.sleep(0.6 * COOL_S)
  pod.cmd(f"temp {HOT}")                                     # ... and hot again: the cool time starts over
  time.sleep(2 * COOL_S)
  assert _clears(pod) == 0 and b.pod_state("PA").state == "fault"
  assert b.pod_state("PA").faultBits & OVERTEMP
  pod.cmd(f"temp {COOL}")
  _cleared_after(b, pod, time.monotonic(), 0, COOL_S)


@pytest.mark.parametrize("temp", [1000, 950, 0], ids=["below-the-fault-limit", "at-the-cool-limit", "unreadable"])
def test_no_clear_faults_without_evidence_of_cool(make_bench, temp):
  b, pod = _thermal(make_bench)
  pod.cmd(f"temp {HOT}")
  b.wait_for(lambda: b.pod_state("PA").state == "fault", 3, "fault")
  pod.cmd(f"temp {temp}")
  time.sleep(3 * COOL_S)
  assert _clears(pod) == 0 and b.pod_state("PA").state == "fault"
  pod.cmd("temp 949")
  _cleared_after(b, pod, time.monotonic(), 0, COOL_S)


def test_a_clear_faults_that_could_not_be_sent_is_not_an_attempt(make_bench):
  b, pod = _thermal(make_bench, args=("--fault-clear-sends", "1"))
  t0, n = _overheat(b, pod)
  _cleared_after(b, pod, t0, n, COOL_S)                      # sent on the next pass, not after another cool time
  assert len(_daemon_lines(b, "(attempt 1)")) == 1 and not _daemon_lines(b, "(attempt 2)")


def test_cool_time_needs_health_reports_no_older_than_12_s(make_bench):
  unit_ms, health = 250, 0x0230                              # cool = 15 s here, longer than the 12 s freshness limit
  b, pod = _thermal(make_bench, unit_ms=unit_ms)
  _overheat(b, pod)
  time.sleep(1.0)
  pod.cmd(f"drop {health} 1000000")                          # the pod's temperature is no longer heard
  time.sleep(17.0)
  assert _clears(pod) == 0 and b.pod_state("PA").state == "fault"
  pod.cmd(f"drop {health} 0")
  t0 = time.monotonic()
  b.wait_for(lambda: _clears(pod) == 1, 20, "clear-faults")
  assert time.monotonic() - t0 > 60 * unit_ms / 1000 - 0.3   # the whole cool time again


def test_repeated_overtemp_backs_off_reports_overheating_and_resets_after_normal_running(make_bench):
  b, pod = _thermal(make_bench)
  for attempt, retry in enumerate(RETRY_S):                  # the 1st to the 4th attempt
    t0, n = _overheat(b, pod)
    time.sleep(0.5)
    p = b.pod_state("PA")
    assert p.state == "fault" and p.faultBits & OVERTEMP, (attempt, p.faultBits)
    assert bool(_daemon_lines(b, "is overheating")) == (attempt >= 3), attempt
    _cleared_after(b, pod, t0, n, max(COOL_S, retry))
    assert not b.pod_state("PA").faultBits & OVERTEMP
  time.sleep(RESET_S + 1.0)
  t0, n = _overheat(b, pod)
  _cleared_after(b, pod, t0, n, COOL_S)                      # counted from none again: no 15 min wait


def test_lost_clear_faults_is_retried_with_the_back_off_and_ends_in_overheating(make_bench):
  b, pod = _thermal(make_bench)
  pod.cmd("ignore-clear 100")
  t0, _ = _overheat(b, pod)
  times = []
  for n in range(3):
    b.wait_for(lambda n=n: _clears(pod) > n, RETRY_S[2] + 3, "clear-faults", interval=0.02)
    times.append(time.monotonic() - t0)
  assert COOL_S - 0.3 < times[0] < COOL_S + 1.0, times
  for gap, retry in zip((times[1] - times[0], times[2] - times[1]), RETRY_S[1:3], strict=True):
    assert max(COOL_S, retry) - 0.3 < gap < max(COOL_S, retry) + 1.0, times
  b.wait_for(lambda: _daemon_lines(b, "is overheating"), 3, "overheating")
  assert b.pod_state("PA").state == "fault"


@pytest.mark.parametrize("route", ["restart", "disconnect"])   # a link drop keeps the pod's fault bits, a new podd has none
def test_heat_fault_after_a_new_session_is_not_mistaken_for_the_remembered_camera_fault(make_bench, route):
  b, pod = _thermal(make_bench)
  pod.cmd("fault 3")                                         # both cameras
  b.wait_for(lambda: b.pod_state("PA").state == "fault", 3, "fault")
  pod.cmd(f"temp {HOT}")
  pod.cmd(route)                                             # hot: STANDBY, then FAULT when told to start, nothing in between
  b.wait_for(lambda: b.pod_state("PA").state == "fault" and b.pod_state("PA").faultBits == OVERTEMP, 5, "heat fault")
  pod.cmd(f"temp {COOL}")
  _cleared_after(b, pod, time.monotonic(), 0, COOL_S)


@pytest.mark.parametrize("bits", [1 << 2, 1 | 2 | OVERTEMP, 1], ids=["isp", "both-cameras-and-hot", "one-camera"])
def test_no_clear_faults_for_a_fault_with_another_cause(make_bench, bits):
  b, pod = _thermal(make_bench)
  pod.cmd(f"fault {bits}")
  b.wait_for(lambda: b.pod_state("PA").state == "fault", 3, "fault")
  time.sleep(2 * COOL_S)
  pod.cmd(f"temp {HOT}")                                     # getting hot later does not change the cause
  time.sleep(0.5)
  pod.cmd(f"temp {COOL}")
  time.sleep(3 * COOL_S)
  assert _clears(pod) == 0 and b.pod_state("PA").state == "fault"
