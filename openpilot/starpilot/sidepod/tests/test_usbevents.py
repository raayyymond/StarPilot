"""UsbEventLog (podlog/usbevents.py): what is written where, rotation with the segment, the size budget, rate limits, sysfs fallback."""
import json
import os
import socket
import tempfile
import time

import pytest

from openpilot.starpilot.sidepod.podlog import usbevents as UE

SYS = "/sys/bus/usb/devices"


class Ring:
  """A fake /dev/kmsg: one record per read, BlockingIOError when empty."""

  def __init__(self, lines=()):
    self.q = list(lines)

  def __call__(self):
    if not self.q:
      raise BlockingIOError
    return self.q.pop(0).encode()


class Clock:
  def __init__(self):
    self.t = 10_000_000_000

  def __call__(self):
    self.t += 1_000_000
    return self.t


def mkdev(root, name, vid, pid, product="", devnum="4", speed="480", status="active", serial="PODSN7F3A91C2"):
  d = os.path.join(root, name)
  os.makedirs(os.path.join(d, "power"), exist_ok=True)
  for f, v in (("idVendor", vid), ("idProduct", pid), ("product", product), ("devnum", devnum), ("speed", speed), ("authorized", "1"), ("serial", serial),
               ("urbnum", "123"), ("power/runtime_status", status), ("power/control", "on"), ("power/runtime_suspended_time", "0")):
    with open(os.path.join(d, f), "w") as fh:
      fh.write(v + "\n")
  return d


@pytest.fixture
def env():
  root = tempfile.mkdtemp(prefix="ue")           # a short path: a Unix socket path holds 107 characters
  seg = os.path.join(root, "route--0")
  os.makedirs(seg)
  sysroot = os.path.join(root, "sys")
  os.makedirs(sysroot)
  return root, seg, sysroot


def lines(seg, k=0):
  with open(os.path.join(seg, f"usb.{k}.jsonl")) as f:
    return [json.loads(x) for x in f]


def make(root, sysroot, ring, **kw):
  return UE.UsbEventLog(root, sysfs_root=sysroot, kmsg_reader=ring, clock=Clock(), **kw)


POD_ENUM = ["6,100,9000000,-;usb 1-1.2: new high-speed USB device number 4 using xhci-hcd",
            "6,101,9100000,-;usb 1-1.2: New USB device found, idVendor=2207, idProduct=0020, bcdDevice= 1.00",
            "4,102,9200000,-;usb 1-1.2: USB disconnect, device number 4"]


def test_kernel_lines_of_the_pod_land_in_the_open_segment(env):
  root, seg, sysroot = env
  ring = Ring()
  u = make(root, sysroot, ring)
  ring.q += POD_ENUM
  u.step(seg)
  u.close()
  recs = lines(seg)
  kern = [r for r in recs if r["src"] == "kern"]
  assert [r["ev"] for r in kern] == ["enum_start", "identity", "disconnect"]
  assert all(r["dev"] == "pod" and isinstance(r["bt"], int) and r["port"] == "1-1.2" for r in kern)
  assert {r["ev"] for r in recs if r["src"] == "usbev"} >= {"start", "clk"}
  assert not os.path.exists(os.path.join(root, ".usbev"))      # the socket is removed on close


def test_nothing_is_written_without_a_segment_and_the_lines_follow_the_directory(env):
  root, seg, sysroot = env
  ring = Ring(POD_ENUM)
  u = make(root, sysroot, ring)
  u.step("")
  assert not os.listdir(seg)
  u.step(seg)
  seg2 = os.path.join(root, "route--1")
  os.makedirs(seg2)
  ring.q += ["4,110,9300000,-;usb 1-1.2: USB disconnect, device number 5"]
  u.step(seg2)
  u.close()
  assert [r["ev"] for r in lines(seg) if r["src"] == "kern"] == ["enum_start", "identity", "disconnect"]
  assert [r["ev"] for r in lines(seg2) if r["src"] == "kern"] == ["disconnect"]


def test_second_start_writes_a_new_file(env):
  root, seg, sysroot = env
  for _ in range(2):
    u = make(root, sysroot, Ring())
    u.step(seg)
    u.close()
  assert sorted(os.listdir(seg)) == ["usb.0.jsonl", "usb.1.jsonl"]


def test_link_events_arrive_through_the_socket_and_junk_is_refused(env):
  root, seg, sysroot = env
  u = make(root, sysroot, Ring())
  c = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
  path = os.path.join(root, ".usbev")
  good = {"src": "link", "bt": 123456789, "slot": 0, "ev": "close", "reason": "link_lost"}
  for payload in (json.dumps(good).encode(), b"not json", json.dumps({"src": "x", "bt": 1}).encode(), json.dumps({"src": "link", "bt": "no"}).encode()):
    c.sendto(payload, path)
  u.step(seg)
  u.close()
  link = [r for r in lines(seg) if r["src"] == "link"]
  assert link == [good]
  assert u.sock_bad == 3


def test_size_budget_ends_a_full_file_with_a_trunc_line(env):
  root, seg, sysroot = env
  ring = Ring()
  u = make(root, sysroot, ring, max_file_bytes=4000)
  c = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
  for i in range(100):
    c.sendto(json.dumps({"src": "link", "bt": i + 1, "slot": 0, "ev": "ctr", "pad": "x" * 100}).encode(), os.path.join(root, ".usbev"))
  u.step(seg)
  u.close()
  size = os.path.getsize(os.path.join(seg, "usb.0.jsonl"))
  recs = lines(seg)
  assert size < 4400 and recs[-1]["ev"] == "trunc" and u.dropped_full > 50


def test_kernel_error_storm_is_rate_limited_with_one_suppressed_line(env):
  root, seg, sysroot = env
  storm = [f"3,{200 + i},{30000000 + i},-;usb 1-1.2: device descriptor read/64, error -71" for i in range(500)]
  ring = Ring()
  u = make(root, sysroot, ring)
  ring.q += POD_ENUM[:2] + storm
  u.step(seg)
  u.step(seg)
  u.step(seg)
  u.close()
  recs = lines(seg)
  kern = [r for r in recs if r["src"] == "kern"]
  assert len(kern) < 40 and u.kmsg_suppressed > 400
  time.sleep(0)       # the next accepted line (tokens refill with the clock) reports the count
  ring2 = Ring()
  u2 = make(root, sysroot, ring2)
  ring2.q += POD_ENUM[:2] + storm[:30]
  u2.step(seg)
  u2.close()
  assert u2.kmsg_suppressed > 0


def test_sysfs_fallback_reports_state_changes_and_a_vanished_device(env):
  root, seg, sysroot = env
  mkdev(sysroot, "1-1", "2c7c", "6007", product="EG916Q-GL", serial="MODEMSN")
  d = mkdev(sysroot, "1-1.2", "2207", "0020", product="pppilot side pod")
  u = make(root, sysroot, Ring())
  u.step(seg)
  with open(os.path.join(d, "power/runtime_status"), "w") as f:
    f.write("suspended\n")
  u.next_sysfs = 0
  u.step(seg)
  import shutil
  shutil.rmtree(d)
  u.next_sysfs = 0
  u.step(seg)
  u.close()
  s = [(r["ev"], r.get("pm")) for r in lines(seg) if r["src"] == "sysfs"]
  assert s == [("dev_state", "active"), ("dev_state", "suspended"), ("dev_gone", None)]     # the modem (another device) never appears


def test_modem_enumeration_in_the_ring_history_is_not_recorded_when_sysfs_knows_it(env):
  root, seg, sysroot = env
  mkdev(sysroot, "1-1", "2c7c", "6007", product="EG916Q-GL")
  ring = Ring(["6,1286,7790073,-;usb 1-1: new high-speed USB device number 2 using xhci-hcd",
               "6,1288,7945853,-;usb 1-1: GSM modem (1-port) converter now attached to ttyUSB0"])
  u = make(root, sysroot, ring)
  u.step(seg)
  u.step(seg)
  u.close()
  assert [r for r in lines(seg) if r["src"] == "kern"] == []


def test_unreadable_kmsg_is_said_not_hidden(env):
  root, seg, sysroot = env
  u = UE.UsbEventLog(root, sysfs_root=sysroot, kmsg_path=os.path.join(root, "nope"), clock=Clock())
  u.step(seg)
  u.close()
  assert next(r for r in lines(seg) if r["ev"] == "start")["kmsg"].startswith("errno")


def test_a_failing_log_never_stops_podlogd(env):
  from openpilot.starpilot.sidepod.podlog.podlogd import PodLog

  class Boom:
    def step(self, d):
      raise RuntimeError

    def close(self):
      pass
  root, _seg, _sys = env
  stock = tempfile.mkdtemp(prefix="st")
  p = PodLog(root, stock, [], lambda: "", usb=Boom())
  p.step()
  p.close()


class Raw:
  """A fake RAW clock: 7 s ahead of the boot clock of Clock()."""

  def __init__(self, clock):
    self.clock = clock

  def __call__(self):
    return self.clock.t - 3_000_000_000


def test_clk_pairs_clocks_read_at_the_same_instant_not_the_last_kernel_line(env):
  """Review item 1: the old `clk` carried `k` of the LAST kernel line read, which may be hours old, as if it were the kernel time now."""
  root, seg, sysroot = env
  clk = Clock()
  ring = Ring()
  u = UE.UsbEventLog(root, sysfs_root=sysroot, kmsg_reader=ring, clock=clk, raw_clock=Raw(clk))
  # a live kernel line stamped 1 s of kernel time, read when RAW says 6.9998 s: the reader was 0.0003 s late... then a long quiet time
  u.step(seg)
  raw_now = clk.t - 3_000_000_000
  ring.q.append(f"4,5,{(raw_now - 400_000) // 1000},-;usb 1-1.2: USB disconnect, device number 4")
  mkdev(sysroot, "1-1.2", "2207", "0020", product="pppilot side pod")
  u.step(seg)
  for _ in range(3000):
    clk()                                          # hours pass with no kernel line
  u.next_clk = 0
  u.step(seg)
  u.close()
  clks = [r for r in lines(seg) if r.get("ev") == "clk"]
  last = clks[-1]
  assert "k" not in last and "mono" not in last                      # no stale kernel stamp, no NTP-slewed clock
  assert abs(last["raw"] - (last["bt"] - 3_000_000_000)) <= 1_000_000          # both clocks were read within one fake tick of each other, now
  assert 300_000 <= last["koff"] <= 8_000_000                       # the reader's lag, measured from the live line
  assert clks[0]["koff"] is None                                     # before any live line there is none


def test_clk_koff_is_the_smallest_lag(env):
  root, seg, sysroot = env
  clk = Clock()
  ring = Ring()
  u = UE.UsbEventLog(root, sysfs_root=sysroot, kmsg_reader=ring, clock=clk, raw_clock=Raw(clk))
  u.step(seg)
  for lag_us in (5000, 900, 3000):
    raw_now = clk.t - 3_000_000_000
    ring.q.append(f"4,5,{raw_now // 1000 - lag_us},-;hub 1-0:1.0: unable to enumerate USB device on port 1")
    u.step(seg)
  assert 900_000 <= u.koff < 3_000_000       # the smallest of the three lags (each also holds the fake clock's 1 ms ticks)
  u.close()
