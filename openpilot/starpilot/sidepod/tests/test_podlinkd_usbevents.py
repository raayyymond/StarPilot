"""podlinkd USB activity events (podlinkd/usbev.h): the real daemon against a simulated pod; the datagrams it sends to podlogd's socket."""
import json
import os
import socket
import threading
import time

import pytest

from openpilot.starpilot.sidepod.tests.test_podlinkd_util import make_bench, podlinkd_bin, fakepod_bin, prefs_doc  # noqa: F401


class Sink(threading.Thread):
  """Stands in for podlogd: binds `<log root>/.usbev` and keeps every datagram."""

  def __init__(self, path):
    super().__init__(daemon=True)
    self.s = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
    self.s.bind(path)
    self.s.settimeout(0.1)
    self.raw, self.stop_ev = [], threading.Event()
    self.start()

  def run(self):
    while not self.stop_ev.is_set():
      try:
        self.raw.append(self.s.recv(4096))
      except OSError:
        pass

  def events(self, ev=None):
    out = [json.loads(r) for r in list(self.raw)]
    return [e for e in out if ev is None or e["ev"] == ev]


@pytest.fixture
def started(make_bench):
  b = make_bench()
  sock_path = str(b.logroot / ".usbev")
  if len(sock_path) >= 107:
    pytest.skip("test log root path too long for a Unix socket")
  os.makedirs(b.logroot, exist_ok=True)
  sink = Sink(sock_path)
  pod = b.add_pod("PA")
  b.set_prefs(prefs_doc({"PA": "left"}, video="record"))
  b.daemon_args = ["--record-dir", str(b.dir / "rec"), "--usb-counters-ms", "500"]
  b.start()
  b.wait_locked("PA")
  b.wait_active("PA")
  yield b, pod, sink
  sink.stop_ev.set()


def test_open_state_and_counters_are_sent(started):
  b, pod, sink = started
  time.sleep(2.5)
  opens = sink.events("open")
  assert len(opens) == 1 and opens[0]["slot"] == 0 and opens[0]["transport"] == "unix" and opens[0]["linkUps"] == 1
  assert all(isinstance(e["bt"], int) and e["src"] == "link" for e in sink.events())
  assert sink.events("state")                                              # link up / pod state changes
  c = sink.events("ctr")
  assert len(c) >= 3
  last = c[-1]
  assert set(last["ep"]) == {"rtIn", "rtOut", "bulkIn", "bulkOut"} and last["ep"]["rtIn"][0] > 20 and last["ep"]["bulkIn"][1] > 10000
  assert last["rec"][2] == 0 and last["rec"][3] == 0 and last["sync"][0] in (1, 2)
  assert len(sink.raw[-1]) < 700
  # compact: the counters line of a pod at the default 2 s period costs this many bytes an hour
  ctr_bytes = max(len(r) for r in sink.raw if b'"ev":"ctr"' in r) + 1
  print("ctr line bytes", ctr_bytes, "-> per hour at 2 s:", ctr_bytes * 1800)
  assert ctr_bytes * 1800 < 700_000


def test_stall_shows_the_recovery_ladder_and_a_crc_burst_is_limited(started):
  b, pod, sink = started
  pod.cmd("corrupt 20000")
  time.sleep(2.5)
  pod.cmd("corrupt 0")
  crc = sink.events("crc_err")
  assert crc and len(crc) <= 40                                            # at most 20 burst + 5 per second, never one line per bad frame
  pod.cmd("stall 4300", wait=False)
  b.wait_for(lambda: any(e["step"] == "restart" for e in sink.events("recovery")), 20, "restart step")
  steps = [e["step"] for e in sink.events("recovery")]
  assert steps.index("resend") < steps.index("restart")
  b.wait_for(lambda: sink.events("recovery") and sink.events("recovery")[-1]["step"] == "none", 25, "ladder back to none")


def test_pod_gone_is_a_close_event_and_reopen_counts_up(started):
  b, pod, sink = started
  pod.stop()
  b.wait_for(lambda: sink.events("close"), 15, "close event")
  c = sink.events("close")[0]
  assert c["reason"] in ("link_lost", "ladder_exhausted") and c["upMs"] > 0
  b.wait_for(lambda: sink.events("open_failed"), 10, "open_failed event")
  assert len(sink.events("open_failed")) == 1          # one event when the wait starts, not one per retry
  assert sink.events("open_failed")[0]["tries"] >= 1


def test_state_and_counter_lines_carry_the_over_temperature_attempts(make_bench):
  b = make_bench()
  sock_path = str(b.logroot / ".usbev")
  if len(sock_path) >= 107:
    pytest.skip("test log root path too long for a Unix socket")
  os.makedirs(b.logroot, exist_ok=True)
  sink = Sink(sock_path)
  try:
    pod = b.add_pod("PA", health_ms=100)
    b.set_prefs(prefs_doc({"PA": "left"}))
    b.daemon_args = ["--usb-counters-ms", "500", "--test-overtemp-second-ms", "20"]
    b.start()
    b.wait_active("PA")
    b.wait_for(lambda: sink.events("ctr"), 5, "counters")
    assert sink.events("ctr")[-1]["ot"] == 0
    pod.cmd("temp 1060")
    b.wait_for(lambda: b.pod_state("PA").state == "fault", 3, "fault")
    pod.cmd("temp 600")
    b.wait_active("PA", 10)
    b.wait_for(lambda: sink.events("ctr")[-1]["ot"] == 1 and sink.events("state")[-1]["ot"] == 1, 5, "the attempt in both lines")
  finally:
    sink.stop_ev.set()
