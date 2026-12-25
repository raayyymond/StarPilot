"""podlinkd and the pod's EVENT message: the real daemon against a simulated pod; what reaches the daemon's log and the counters line.

The vendored fake pod cannot send an EVENT, so these tests compile a copy of it with one extra stdin command, `event CODE ARG [TIMES]`
(the vendored files stay byte-identical)."""
import json
import shutil
import socket
import subprocess
import threading
import time

import pytest

from openpilot.starpilot.sidepod.tests.cxx import cxx_command
from openpilot.starpilot.sidepod.tests.test_podlinkd_util import LINK_DIR, make_bench, podlinkd_bin, prefs_doc  # noqa: F401

ANCHOR = '        else if (k == "pairstats") {\n'
COMMAND = '''        else if (k == "event" && n >= 2) {
            uint8_t eb[128];
            const size_t el = build_event(eb, sizeof eb, static_cast<uint16_t>(a), static_cast<uint32_t>(b), static_cast<uint64_t>(clk->now_ns()), "made-up event");
            for (long long i = 0; s && i < (n >= 4 ? c : 1); i++) rt_push(*s, PL_MSG_EVENT, eb, el);
        }
'''


@pytest.fixture(scope="session")
def fakepod_bin(tmp_path_factory):   # noqa: F811 - replaces the plain fake pod for this module's benches
  work = tmp_path_factory.mktemp("fakepod_events")
  shutil.copytree(LINK_DIR, work / "link")
  src = work / "link" / "tests" / "fakepod.cpp"
  text = src.read_text()
  assert text.count(ANCHOR) == 1, "fakepod.cpp changed: move the anchor of the test's event command"
  src.write_text(text.replace(ANCHOR, COMMAND + ANCHOR))
  cxx = cxx_command()
  assert cxx, "no C++ compiler (CXX, c++, g++, clang++)"
  out = work / "fakepod"
  r = subprocess.run([*cxx, "-std=c++17", "-O2", "-pthread", "-o", str(out), str(src)], capture_output=True, text=True)
  assert r.returncode == 0, f"fakepod build failed:\n{r.stderr[-4000:]}"
  return str(out)


class Sink(threading.Thread):
  """Stands in for podlogd's `<log root>/.usbev` socket."""

  def __init__(self, path):
    super().__init__(daemon=True)
    self.s = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
    self.s.bind(path)
    self.s.settimeout(0.1)
    self.lines, self.stop_ev = [], threading.Event()
    self.start()

  def run(self):
    while not self.stop_ev.is_set():
      try:
        self.lines.append(json.loads(self.s.recv(4096)))
      except OSError:
        pass

  def counts(self):
    ctr = [e for e in list(self.lines) if e["ev"] == "ctr"]
    return ctr[-1].get("podEv", {}) if ctr else {}


@pytest.fixture
def started(make_bench):
  b = make_bench()
  path = str(b.logroot / ".usbev")
  assert len(path) < 107
  sink = Sink(path)
  pod = b.add_pod("PA")
  b.set_prefs(prefs_doc({"PA": "left"}, video="record"))
  b.daemon_env["LOGPRINT"] = "info"
  b.daemon_args = ["--record-dir", str(b.dir / "rec"), "--usb-counters-ms", "300"]
  b.start()
  b.wait_locked("PA")
  b.wait_active("PA")
  yield b, pod, sink
  sink.stop_ev.set()


def event_lines(b, name):
  return [ln for ln in (b.dir / "daemon.log").read_text(errors="replace").splitlines() if f" event {name} (code " in ln]


def test_one_event_is_one_log_line_and_is_counted(started):
  b, pod, sink = started
  pod.cmd("event 4 0")
  b.wait_for(lambda: event_lines(b, "fault"), 5, "the event line")
  b.wait_for(lambda: sink.counts().get("fault") == 1, 5, "the count")
  time.sleep(0.5)
  lines = event_lines(b, "fault")
  assert len(lines) == 1, lines
  assert "pod PA event fault (code 4, arg 0): made-up event" in lines[0]


def test_a_flood_is_rate_limited_and_unknown_codes_are_named_unknown(started):
  b, pod, sink = started
  t0 = time.monotonic()
  pod.cmd("event 8 3 200")
  pod.cmd("event 999 7")
  b.wait_for(lambda: event_lines(b, "unknown"), 5, "the unknown line")
  b.wait_for(lambda: sink.counts().get("unknown") == 1, 5, "the unknown count")
  time.sleep(0.6)
  lines = event_lines(b, "watchdog")
  assert 1 <= len(lines) <= 5 + int((time.monotonic() - t0) / 5), lines
  assert 5 <= sink.counts()["watchdog"] <= 200          # counted beyond what is logged (the pod's queue may drop some of a burst)
  assert sink.counts()["watchdog"] > len(lines)
  assert "(code 999, arg 7)" in event_lines(b, "unknown")[0]
  assert b.daemon.alive()
