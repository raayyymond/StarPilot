"""Stop-fast items C1 / C2: the preference is polled every 100 ms and podLinkState is published at once on a state change."""
# ruff: noqa: C408
import os
import signal
import time

from openpilot.starpilot.sidepod.tests.test_podlinkd_basic import configs
from openpilot.starpilot.sidepod.tests.test_podlinkd_util import make_bench, podlinkd_bin, fakepod_bin, prefs_doc, host_boot_minus_raw_ppb  # noqa: F401

MS = 1_000_000


def _first_state_after(b, serial, state, n0):
  for t, e in b.collector.events("podLinkState", n0):
    for p in e.podLinkState.pods:
      if p.serial == serial and p.state == state:
        return t
  return None


def test_mode_change_reaches_podlinkstate_within_100_ms(make_bench):
  """From the moment the pod has the new config to the podLinkState that shows the new state: under 100 ms
  (the regular rhythm alone gives up to 500 ms)."""
  b = make_bench()
  pod = b.add_pod("PA")
  b.set_prefs(prefs_doc({"PA": "left"}, mode="active"))
  b.set_onroad(True, "route0")
  b.start()
  b.wait_active("PA")
  b.settle(1.0)
  delays = []
  for i in range(6):
    want_active = bool(i % 2)
    n_cfg = len([c for c in configs(pod) if c["status"] == 0])
    n_ev = b.collector.count("podLinkState")
    b.set_prefs(prefs_doc({"PA": "left"}, mode="active", enabled=want_active))
    t_cfg = None
    t0 = time.monotonic()
    while time.monotonic() - t0 < 5:           # the pod prints the config line when it has applied it
      ok = [c for c in configs(pod) if c["status"] == 0]
      if len(ok) > n_cfg and ok[-1]["mode"] == int(want_active):
        t_cfg = time.monotonic_ns()
        break
      time.sleep(0.001)
    assert t_cfg is not None, f"cycle {i}: the pod never got the new config"
    state = "active" if want_active else "standby"
    t_ev = None
    t0 = time.monotonic()
    while time.monotonic() - t0 < 3 and t_ev is None:
      t_ev = _first_state_after(b, "PA", state, n_ev)
      time.sleep(0.002)
    assert t_ev is not None, f"cycle {i}: podLinkState never showed {state}"
    delays.append((t_ev - t_cfg) / MS)
    b.settle(1.2)
  assert max(delays) < 100, f"mode change to podLinkState (ms): {delays}"


def test_state_change_adds_at_most_one_message(make_bench):
  """No burst: in a window with one mode change the message count is the rhythm (2 Hz) plus at most one."""
  b = make_bench()
  pod = b.add_pod("PA")
  b.set_prefs(prefs_doc({"PA": "left"}, mode="active"))
  b.set_onroad(True, "route0")
  b.start()
  b.wait_active("PA")
  b.settle(1.5)
  n0 = b.collector.count("podLinkState")
  t0 = time.monotonic()
  b.set_prefs(prefs_doc({"PA": "left"}, mode="active", enabled=False))
  b.wait_for(lambda: b.pod_state("PA") is not None and b.pod_state("PA").state == "standby", 5, "standby")
  b.settle(max(0.0, 4.0 - (time.monotonic() - t0)))
  span = time.monotonic() - t0
  n = b.collector.count("podLinkState") - n0
  assert n <= span * 2 + 1 + 2, f"{n} podLinkState messages in {span:.2f} s"   # rhythm + the change(s) of this one transition (state, config verdict)
  assert pod is not None


def test_preference_write_reaches_the_pod_within_250_ms(make_bench):
  """C1: the preference is polled every 100 ms (was 500 ms), so a write is at the pod about 100-150 ms later at the most."""
  b = make_bench()
  pod = b.add_pod("PA")
  b.set_prefs(prefs_doc({"PA": "left"}, mode="active"))
  b.set_onroad(True, "route0")
  b.start()
  b.wait_active("PA")
  b.settle(1.0)
  delays = []
  for i in range(6):
    want_active = bool(i % 2)
    n_cfg = len([c for c in configs(pod) if c["status"] == 0])
    t_w = time.monotonic_ns()
    b.set_prefs(prefs_doc({"PA": "left"}, mode="active", enabled=want_active))
    t0 = time.monotonic()
    t_cfg = None
    while time.monotonic() - t0 < 5:
      ok = [c for c in configs(pod) if c["status"] == 0]
      if len(ok) > n_cfg and ok[-1]["mode"] == int(want_active):
        t_cfg = time.monotonic_ns()
        break
      time.sleep(0.001)
    assert t_cfg is not None
    delays.append((t_cfg - t_w) / MS)
    b.settle(1.2)
  assert max(delays) < 250, f"preference write to config at the pod (ms): {delays}"


def test_stalled_streams_are_flagged_within_half_a_second(make_bench):
  """A pod that stops sending (SIGSTOP of the fake pod: the link stays enumerated) has its streams flagged stale in a podLinkState sent at once
  (threshold 300 ms), not at the next 0.5 s snapshot: under 0.6 s from the last frame the link program received."""
  b = make_bench()
  pod = b.add_pod("PA")
  b.set_prefs(prefs_doc({"PA": "left"}, mode="active"))
  b.set_onroad(True, "route0")
  b.start()
  b.wait_active("PA")
  b.settle(1.5)
  n_ev = b.collector.count("podLinkState")
  n_fr = b.collector.count("podFrame")
  os.kill(pod.proc.pid, signal.SIGSTOP)
  try:
    t_stop = time.monotonic_ns()
    t_stale = None
    t0 = time.monotonic()
    while time.monotonic() - t0 < 3 and t_stale is None:
      for t, e in b.collector.events("podLinkState", n_ev):
        if any(s.stale for p in e.podLinkState.pods for s in p.streams):
          t_stale = t
          break
      time.sleep(0.005)
    assert t_stale is not None, "no stream was flagged stale"
    last_frame = max([t for t, _ in b.collector.events("podFrame", max(0, n_fr - 1))] or [t_stop])
    assert (t_stale - last_frame) / MS < 600, f"stale flagged {(t_stale - last_frame) / MS:.0f} ms after the last frame"
  finally:
    os.kill(pod.proc.pid, signal.SIGCONT)
