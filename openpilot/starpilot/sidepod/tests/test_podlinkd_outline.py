"""The outline learner that runs on the pod (capability bit 15: EGO_STATE, OUTLINE_CONTEXT out; OUTLINE_STATUS, OUTLINE in) with the real
link program against the made-up pod: nothing goes either way unless the switch is on, the pod offers the bit and a young context file is
there; what comes back is in one memory file per pod and goes with the link, the session and the switch.  The rules one by one, on hand-given
time, are in podlinkd/tests/test_outline.cpp (built by tools/sidepod_link_cpp.sh)."""
import os
import shutil
import socket
import stat
import struct
import threading
import time
from pathlib import Path

import pytest

from openpilot.starpilot.sidepod.tests.test_podlinkd_util import LINK_DIR, make_bench, podlinkd_bin, fakepod_bin, prefs_doc  # noqa: F401
from openpilot.starpilot.sidepod.tools import outline_feed as feed

WITHOUT, WITH = "e7f", "8e7f"   # the made-up pod's default feature bits, and the same with bit 15
EGO_STATE, OUTLINE_CONTEXT = 0x0020, 0x0121
HEADER = 32


def folder(b) -> Path:
  return Path("/dev/shm/sidepod_outline_" + b.prefix)


def boot_ns():
  return time.clock_gettime_ns(time.CLOCK_BOOTTIME)


class Feed(threading.Thread):
  """What podcalibd will write: speed 4 times a second (road = the turn's number, so each value can be found again), context every 2 s."""

  def __init__(self, b, serials, side=1):
    super().__init__(daemon=True)
    self.where, self.serials, self.side = folder(b), serials, side
    self.where.mkdir(mode=0o700, exist_ok=True)
    os.chmod(self.where, 0o700)
    self.sent = {}                 # road_mm -> the boot time written with it
    self.stop_ev = threading.Event()
    self.start()

  def run(self):
    turn = 0
    while not self.stop_ev.is_set():
      t = boot_ns()
      if turn % 8 == 0:
        for s in self.serials:
          feed.write(str(self.where), f"{s}.context", b"PCTX", feed.context_body(self.side), t)
      self.sent[turn + 1] = t
      feed.write(str(self.where), "ego", b"PEGO", feed.ego_body(turn + 1, 1000), t)
      turn += 1
      self.stop_ev.wait(0.25)

  def stop(self):
    self.stop_ev.set()
    self.join(2)


class Tap:
  """Stands between the link program and the made-up pod and keeps every message the link program sends."""

  def __init__(self, pod_prefix):
    self.prefix, self.pod_prefix = pod_prefix + "t", pod_prefix
    self.sent = []                 # (endpoint, type, payload)
    self.socks, self.stop_ev = [], threading.Event()
    for name, kind in ((".rt_in", socket.SOCK_SEQPACKET), (".rt_out", socket.SOCK_SEQPACKET),
                       (".bulk_in", socket.SOCK_STREAM), (".bulk_out", socket.SOCK_STREAM)):
      srv = socket.socket(socket.AF_UNIX, kind)
      srv.bind(self.prefix + name)
      srv.listen(1)
      self.socks.append(srv)
      threading.Thread(target=self._serve, args=(srv, name, kind), daemon=True).start()

  def _serve(self, srv, name, kind):
    try:
      while not self.stop_ev.is_set():
        host, _ = srv.accept()
        pod = socket.socket(socket.AF_UNIX, kind)
        pod.connect(self.pod_prefix + name)
        self.socks += [host, pod]
        threading.Thread(target=self._pump, args=(pod, host, None), daemon=True).start()
        self._pump(host, pod, name if name.endswith("_out") else None)
    except OSError:
      pass

  def _pump(self, a, b, record):
    buf = b""
    try:
      while True:
        data = a.recv(1 << 21)
        if not data:
          break
        b.sendall(data)
        if record:
          buf = data if record == ".rt_out" else buf + data          # rt is one message a packet, bulk is a stream
          while len(buf) >= HEADER and buf[:4] == b"PUSB":
            msg_type, length = struct.unpack_from("<H", buf, 6)[0], struct.unpack_from("<I", buf, 12)[0]
            if len(buf) < HEADER + length:
              break
            self.sent.append((record, msg_type, buf[HEADER:HEADER + length]))
            buf = b"" if record == ".rt_out" else buf[HEADER + length:]
    except OSError:
      pass
    for s in (a, b):
      try:
        s.shutdown(socket.SHUT_RDWR)
      except OSError:
        pass

  def of(self, msg_type):
    return [p for _, t, p in list(self.sent) if t == msg_type]

  def close(self):
    self.stop_ev.set()
    for s in self.socks:
      s.close()


@pytest.fixture
def run(make_bench):
  made, closers = [], []

  def start(pods=(("PA", WITH),), on=True, feeding=True, tap=False, env=None):
    b = make_bench()
    b.daemon_env.update(env or {})
    made.append(b)
    sims, taps = [], []
    for serial, features in pods:
      pod = b.add_pod(serial, features=features)
      if tap:
        taps.append(Tap(pod.prefix))
        closers.append(taps[-1].close)
        pod.prefix = taps[-1].prefix
      sims.append(pod)
    b.set_prefs(prefs_doc({serial: ("left", "right")[i] for i, (serial, _) in enumerate(pods)}))
    if on is not None:
      b.params.put_bool("SidePodOutlineLearner", on, block=True)
    f = Feed(b, [s for s, _ in pods]) if feeding else None
    if f:
      closers.append(f.stop)
    b.start()
    for serial, _ in pods:
      b.wait_active(serial)
    return b, sims, f, taps

  yield start
  for c in closers:
    c()
  for b in made:
    shutil.rmtree(folder(b), ignore_errors=True)


def lines(pod, word):
  return [ln for ln in pod.out if ln.startswith(word)]


def read_outline(path: Path):
  """(t_alive, written, status, line0, line1) of one output file, or None"""
  try:
    raw = path.read_bytes()
  except FileNotFoundError:
    return None
  magic, version, head, alive, written, n_st, n0, n1, zero = struct.unpack_from("<4sHHQQHHHH", raw)
  assert (magic, version, head, zero) == (b"POUT", 1, 32, 0) and len(raw) == head + n_st + n0 + n1
  assert n_st in (0, 64)
  return alive, written, raw[32:32 + n_st], raw[32 + n_st:32 + n_st + n0], raw[32 + n_st + n0:]


def filled(path: Path):
  got = read_outline(path)
  return bool(got and got[2] and got[3])


def test_the_vectors_are_the_last_four():
  assert (LINK_DIR / "vectors" / "index.txt").read_text().split()[27:] == ["28_ego_state", "29_outline_context", "30_outline_status", "31_outline"]


@pytest.mark.parametrize("features,on", [(WITH, None), (WITH, False), (WITHOUT, None), (WITHOUT, False), (WITHOUT, True)])
def test_nothing_goes_either_way_without_both_the_switch_and_the_bit(run, features, on):
  """Input files are there all along: a pod without the bit, or the switch off, and the link program reads and sends none of it."""
  b, (pod,), _, _ = run(pods=(("PA", features),), on=on)
  pod.cmd("outline unasked")
  b.wait_for(lambda: lines(pod, "outline-unasked-sent"), 10, "a status and a line of the pod")
  time.sleep(2.5)                                            # longer than the context's 2 s beat
  assert not lines(pod, "outline-ego") and not lines(pod, "outline-context")
  assert not (folder(b) / "PA.outline").exists()
  assert b.pod_state("PA").connected and b.pod_state("PA").state == "active"


@pytest.mark.parametrize("on", [None, False, True])
def test_without_input_files_nothing_is_sent_and_no_folder_is_made(run, on):
  b, (pod,), _, _ = run(on=on, feeding=False)
  pod.cmd("outline unasked")                                 # a pod speaking before any context is not kept
  b.wait_for(lambda: lines(pod, "outline-unasked-sent"), 10, "a status and a line of the pod")
  time.sleep(2.5)
  assert not lines(pod, "outline-ego") and not lines(pod, "outline-context")
  assert not folder(b).exists()


def test_speed_and_context_go_out_and_status_and_line_come_back(run):
  b, (pod,), f, (tap,) = run(tap=True)
  out = folder(b) / "PA.outline"
  b.wait_for(lambda: filled(out), 15, "status and line in the file")
  n0, t0 = len(tap.of(EGO_STATE)), time.monotonic()
  time.sleep(4.0)
  rate = (len(tap.of(EGO_STATE)) - n0) / (time.monotonic() - t0)
  assert 3.0 <= rate <= 5.0, rate                             # 4 a second, as written
  assert 2 <= len(tap.of(OUTLINE_CONTEXT)) <= 6
  assert all(ln.endswith("ok=1") for ln in lines(pod, "outline-ego") + lines(pod, "outline-context"))
  assert {e for e, t, _ in list(tap.sent) if t in (EGO_STATE, OUTLINE_CONTEXT)} == {".rt_out"}

  # each value once, and its time is the pod's clock at the moment it was written
  pod.truth.check_pairs()
  seen = []
  for p in tap.of(EGO_STATE):
    _, flags, speed, t_pod, road, _, _ = feed.EGO.unpack(p)
    seen.append(road)
    assert (flags, speed) == (1, 1000)
    assert abs(pod.truth.pod_to_comma(t_pod) - f.sent[road]) < 20_000_000, road
  assert len(seen) == len(set(seen)) and seen == sorted(seen)

  alive, written, status, line0, line1 = read_outline(out)
  version, cameras, _, session, run_no, seat, t_alive_pod = struct.unpack_from("<HBBIIIQ", status)
  assert (version, cameras, run_no, seat) == (1, 3, 1, feed.TEST_SEAT) and session == b.pod_state("PA").sessionId
  assert abs(pod.truth.pod_to_comma(t_alive_pod) - alive) < 20_000_000
  assert abs(boot_ns() - alive) < 3_000_000_000 and abs(boot_ns() - written) < 3_000_000_000
  assert len(line0) == 108 + 2 * 80 and line1 == b""
  assert stat.S_IMODE(os.stat(out).st_mode) == 0o600 and stat.S_IMODE(os.stat(folder(b)).st_mode) == 0o700
  assert b.pod_state("PA").loss.crcErrors == 0 and b.pod_state("PA").loss.rtSeqGaps == 0


def test_old_values_are_not_sent_and_the_pod_is_not_heard_without_a_context(run):
  b, (pod,), f, _ = run()
  b.wait_for(lambda: lines(pod, "outline-ego") and (folder(b) / "PA.outline").exists(), 15, "sending and a file")
  f.stop()
  time.sleep(1.5)
  n_ego, n_ctx = len(lines(pod, "outline-ego")), len(lines(pod, "outline-context"))
  time.sleep(6.0)                                            # the context is now over 5 s old
  assert len(lines(pod, "outline-ego")) == n_ego and len(lines(pod, "outline-context")) == n_ctx
  written = read_outline(folder(b) / "PA.outline")[1]
  pod.cmd("outline unasked")
  b.wait_for(lambda: lines(pod, "outline-unasked-sent"), 10, "outline messages sent")
  time.sleep(1.0)
  assert read_outline(folder(b) / "PA.outline")[1] == written


def test_the_switch_going_off_removes_the_file_and_stops_everything(run):
  b, (pod,), _, _ = run()
  out = folder(b) / "PA.outline"
  b.wait_for(out.exists, 15, "a file")
  b.params.put_bool("SidePodOutlineLearner", False, block=True)
  b.wait_for(lambda: not out.exists(), 5, "the file gone")
  n = len(lines(pod, "outline-ego")), len(lines(pod, "outline-context"))
  time.sleep(2.5)
  assert (len(lines(pod, "outline-ego")), len(lines(pod, "outline-context"))) == n and not out.exists()


def test_link_lost_removes_the_file(run):
  b, (pod,), _, _ = run()
  out = folder(b) / "PA.outline"
  b.wait_for(out.exists, 15, "a file")
  pod.stop()
  b.wait_for(lambda: not out.exists(), 10, "the file gone")
  time.sleep(1.5)
  assert not out.exists()


def test_two_pods_each_to_its_own(run):
  b, (a, c), _, _ = run(pods=(("PA", WITH), ("PB", WITHOUT)))
  b.wait_for((folder(b) / "PA.outline").exists, 15, "the file of the pod with the bit")
  c.cmd("outline unasked")
  b.wait_for(lambda: lines(c, "outline-unasked-sent"), 10, "outline messages of the other")
  time.sleep(1.0)
  assert lines(a, "outline-ego")
  assert not (folder(b) / "PB.outline").exists() and not lines(c, "outline-ego") and not lines(c, "outline-context")


def test_no_serial_or_seat_in_the_link_programs_log(run):
  b, _, f, _ = run(env={"LOGPRINT": "debug"})                # every level on stderr
  b.wait_for((folder(b) / "PA.outline").exists, 15, "a file")
  f.stop()
  time.sleep(0.5)
  text = (b.dir / "daemon.log").read_bytes()
  assert b"podlinkd" in text                                  # the log really is there to be read
  assert str(feed.TEST_SEAT).encode() not in text
  assert not [ln for ln in text.splitlines() if b"outline" in ln and b"PA" in ln]


@pytest.mark.parametrize("spoil", ["learn without a reason", "no camera"])
def test_a_context_that_is_no_valid_message_is_not_sent(run, spoil):
  b, (pod,), _, _ = run(feeding=False)
  where = folder(b)
  where.mkdir(mode=0o700, exist_ok=True)
  body = bytearray(feed.context_body(1))
  struct.pack_into("<H" if spoil == "learn without a reason" else "<B", body, 2 if spoil == "learn without a reason" else 6, 0)
  t0 = time.monotonic()
  while time.monotonic() - t0 < 3.0:
    feed.write(str(where), "PA.context", b"PCTX", bytes(body), boot_ns())
    time.sleep(0.25)
  assert not lines(pod, "outline-context")


class FakeParams:
  def __init__(self, offroad):
    self.offroad = offroad

  def get_bool(self, _):
    return self.offroad


def test_the_feeder_refuses_a_release_and_a_started_car(monkeypatch):
  monkeypatch.setattr(feed.release, "release_file_present", lambda *a: False)
  assert feed.refusal(FakeParams(True)) is None
  assert "started" in feed.refusal(FakeParams(False))
  monkeypatch.setattr(feed.release, "release_file_present", lambda *a: True)
  assert "release" in feed.refusal(FakeParams(True))
  monkeypatch.setattr(feed, "Params", lambda: FakeParams(True))
  assert feed.main(["PA", "--seconds", "0"]) == 2
