"""Pod log robustness (design 9, P5): R-FRAME, R-OFF, R-RET, R-LEVEL. (R-GRANT's podlinkd half is a patch description in the report: podlinkd/** is
not part of this work; the podlogd half, the `.grant` file, is proven in R-RET.)"""
import os
import time
from pathlib import Path
from types import SimpleNamespace

import pytest
import zstandard as zstd

import openpilot.cereal.messaging as messaging
from openpilot.common import pod_isolation
from openpilot.common import pod_isolation
from openpilot.starpilot.sidepod.podlog import podlogd
from openpilot.starpilot.sidepod.podlog.podlogd import (GRANT_NAME, OFFROAD_ROTATE_S, PodLog, PodSwaglog, log_files, read_podlog, read_podlog_dir)

STOCK_SERVICES = ["podLinkState", "podCalibration", "podFrame"]


def event(name: str, i: int = 0) -> bytes:
  msg = messaging.new_message(name)
  if name == "podFrame":
    msg.podFrame.frameId = i
  return msg.to_bytes()


def frame(*names: str) -> bytes:
  return zstd.ZstdCompressor(level=3).compress(b"".join(event(n) for n in names))


# ----------------------------------------------------------------------------------------------------------------------------- R-FRAME
def test_frame_truncated_frame_followed_by_frames(tmp_path):
  good1, good2, good3 = frame("podFrame", "podFrame"), frame("podLinkState"), frame("podCalibration")
  p = tmp_path / "podlog.0.zst"
  p.write_bytes(good1 + good2[: len(good2) // 2] + good3)           # the middle frame is cut short, a frame follows
  events, damaged = read_podlog(str(p))
  assert [e.which() for e in events] == ["podFrame", "podFrame", "podCalibration"] and damaged == 1


def test_frame_garbage_in_the_middle_of_the_file(tmp_path):
  p = tmp_path / "podlog.0.zst"
  p.write_bytes(frame("podFrame") + os.urandom(300).replace(b"\x28\xb5\x2f\xfd", b"\0\0\0\0") + frame("podLinkState") + b"\x13\x37" + frame("podCalibration"))
  events, damaged = read_podlog(str(p))
  assert [e.which() for e in events] == ["podFrame", "podLinkState", "podCalibration"] and damaged == 2


def test_frame_a_clean_file_has_no_damage_and_a_cut_tail_counts_one(tmp_path):
  p = tmp_path / "podlog.0.zst"
  p.write_bytes(frame("podFrame") + frame("podLinkState"))
  assert read_podlog(str(p))[1] == 0
  p.write_bytes(frame("podFrame") + frame("podLinkState")[:-3])
  events, damaged = read_podlog(str(p))
  assert len(events) == 1 and damaged == 1


def make_podlog(tmp_path, route=lambda: "r", segments=("r--0",), **kw):
  stock = tmp_path / "stock"
  stock.mkdir(parents=True, exist_ok=True)
  for seg in segments:
    (stock / seg).mkdir(exist_ok=True)
  return PodLog(str(tmp_path / "pod"), str(stock), STOCK_SERVICES, route, **kw)


def test_frame_every_start_writes_a_new_file_and_the_reader_takes_them_in_order(tmp_path):
  for i in range(3):                                               # three podlogd starts inside one segment
    pl = make_podlog(tmp_path)
    pl.follow()
    pl.add(event("podFrame", i))
    pl.close()
  seg = tmp_path / "pod" / "r--0"
  assert [Path(p).name for p in log_files(str(seg))] == ["podlog.0.zst", "podlog.1.zst", "podlog.2.zst"]
  events, damaged = read_podlog_dir(str(seg))
  assert [e.podFrame.frameId for e in events] == [0, 1, 2] and damaged == 0


def test_frame_a_damaged_tail_is_never_appended_to(tmp_path):
  pl = make_podlog(tmp_path)
  pl.follow()
  pl.add(event("podFrame", 1))
  pl.close()
  first = Path(log_files(str(tmp_path / "pod" / "r--0"))[0])
  first.write_bytes(first.read_bytes() + b"\x28\xb5\x2f\xfd\x00garbage")        # a crash left a half frame
  pl = make_podlog(tmp_path)
  pl.follow()
  pl.add(event("podFrame", 2))
  pl.close()
  events, damaged = read_podlog_dir(str(tmp_path / "pod" / "r--0"))
  assert [e.podFrame.frameId for e in events] == [1, 2] and damaged == 1
  assert first.read_bytes().endswith(b"garbage"), "the old file is left as it was"


def test_frame_the_legacy_single_file_is_still_read(tmp_path):
  seg = tmp_path / "r--0"
  seg.mkdir()
  (seg / "podlog.zst").write_bytes(frame("podFrame"))
  (seg / "podlog.0.zst").write_bytes(frame("podLinkState"))
  events, damaged = read_podlog_dir(str(seg))
  assert [e.which() for e in events] == ["podFrame", "podLinkState"] and damaged == 0


def test_frame_the_exclusive_open_refuses_to_reuse_a_name(tmp_path):
  pl = make_podlog(tmp_path)
  seg = tmp_path / "pod" / "r--0"
  seg.mkdir(parents=True)
  (seg / "podlog.0.zst").write_bytes(b"")
  pl.follow()                                                       # picks k = 1, never truncates or appends to podlog.0.zst
  pl.close()
  assert sorted(Path(p).name for p in log_files(str(seg))) == ["podlog.0.zst", "podlog.1.zst"]


# ------------------------------------------------------------------------------------------------------------------------------- R-OFF
class FakeSock:
  def __init__(self, items):
    self.items = list(items)

  def receive(self, non_blocking=True):
    return self.items.pop(0) if self.items else None


def test_off_offroad_records_only_the_low_rate_services_in_offroad_directories(tmp_path):
  now = [1000.0]
  socks = [FakeSock([event("podLinkState")]), FakeSock([event("podCalibration")]), FakeSock([event("podFrame", 9), event("podFrame", 10)])]
  pl = make_podlog(tmp_path, route=lambda: "", sockets=socks, clock=lambda: now[0], wall=lambda: 1_800_000_000.0)
  assert not (tmp_path / "pod").exists() or not list((tmp_path / "pod").iterdir()), "nothing is created before a message arrives"
  pl.follow()
  assert not [p for p in (tmp_path / "pod").iterdir()]
  pl.drain()
  pl.close()
  dirs = sorted(p.name for p in (tmp_path / "pod").iterdir())
  assert len(dirs) == 1 and dirs[0].startswith("offroad_") and dirs[0].endswith("--0"), dirs
  assert podlogd.SEGMENT_RE.fullmatch(dirs[0]), "the retention and the inspector see it like any segment"
  events, damaged = read_podlog_dir(str(tmp_path / "pod" / dirs[0]))
  assert sorted(e.which() for e in events) == ["podCalibration", "podLinkState"] and damaged == 0, "podFrame is not recorded offroad"


def link_state(*serials: str) -> bytes:
  msg = messaging.new_message("podLinkState")
  pods = msg.podLinkState.init("pods", len(serials))
  for i, s in enumerate(serials):
    pods[i].slot, pods[i].serial, pods[i].connected = i, s, True
  return msg.to_bytes()


def test_known_serials_are_recorded_for_the_bootlog_scrub(tmp_path):
  """Re-check 3, item 4c: the pod side persists every serial it has seen in `<pod root>/known_serials` (the bootlog scrub reads it), also
  offroad and without a grant, once per serial, kept across restarts."""
  socks = [FakeSock([link_state("PODSN7F3A91C2", ""), link_state("PODSN7F3A91C2", "PODSN11D0E5B8")]), FakeSock([]), FakeSock([])]
  pl = make_podlog(tmp_path, route=lambda: "", sockets=socks, statvfs=fs(128, 0.1))       # no grant: the serials are still noted
  pl.follow()
  pl.drain()
  pl.close()
  path = tmp_path / "pod" / podlogd.KNOWN_SERIALS_NAME
  assert path.read_text().split() == ["PODSN7F3A91C2", "PODSN11D0E5B8"]
  socks = [FakeSock([link_state("PODSN7F3A91C2", "NEWSN000001")]), FakeSock([]), FakeSock([])]
  pl = make_podlog(tmp_path, route=lambda: "", sockets=socks)
  pl.follow()
  pl.drain()
  pl.close()
  assert path.read_text().split() == ["PODSN7F3A91C2", "PODSN11D0E5B8", "NEWSN000001"]


def test_known_serials_survive_garbage_and_never_hold_a_stock_serial(tmp_path):
  socks = [FakeSock([b"not a capnp message", link_state("SHORT")]), FakeSock([]), FakeSock([])]
  pl = make_podlog(tmp_path, route=lambda: "", sockets=socks)
  pl.follow()
  pl.drain()
  pl.close()
  path = tmp_path / "pod" / podlogd.KNOWN_SERIALS_NAME
  assert not path.exists() or path.read_text().split() == [], "a value that is not a serial (here: too short) is never recorded (review rpl4 item 1: it used to be kept)"


def test_known_serials_hold_only_values_in_the_serial_format(tmp_path):
  """Review rpl4 item 1a: the reader matches a recorded serial inside stock lines, so a recorded "000000" or "device" would drop the kernel's
  `[0.000000]` and every USB line. The writer records only SoC-serial-shaped values (pod_isolation.is_pod_serial)."""
  good = "FEDCBA987654321a"                                      # 16 characters, letters and digits
  assert pod_isolation.is_pod_serial(good) and pod_isolation.is_pod_serial("PODSN7F3A91C2")
  bad = ["000000", "device", "0000000000000000", "aaaaaaaaaaaaaaaa", "usbdevice", "xhci-hcd-usb", "abcdefghijkl", "1234 5678 901", "x" * 24 + "1",
         "1234567890123", "POD-UNKNOWN", " " * 12, "0.000000", "", "A1"]
  for b in bad:
    assert not pod_isolation.is_pod_serial(b), b
  socks = [FakeSock([link_state(*bad, good)]), FakeSock([]), FakeSock([])]
  pl = make_podlog(tmp_path, route=lambda: "", sockets=socks)
  pl.follow()
  pl.drain()
  pl.close()
  assert (tmp_path / "pod" / podlogd.KNOWN_SERIALS_NAME).read_text().split() == [good]


def test_off_a_new_directory_every_ten_minutes_and_none_without_messages(tmp_path):
  now = [0.0]
  pl = make_podlog(tmp_path, route=lambda: "", clock=lambda: now[0], wall=lambda: 1_800_000_000.0)
  pl.follow()
  pl.add(event("podLinkState"))
  now[0] += OFFROAD_ROTATE_S + 1
  pl.follow()                                                      # rotation closes the directory; no message yet: no new one
  assert len([p for p in (tmp_path / "pod").iterdir()]) == 1
  pl.add(event("podCalibration"))
  pl.close()
  assert sorted(p.name.rsplit("--", 1)[1] for p in (tmp_path / "pod").iterdir()) == ["0", "1"]


def test_off_going_onroad_switches_to_the_stock_route_segment(tmp_path):
  state = {"route": ""}
  pl = make_podlog(tmp_path, route=lambda: state["route"], clock=lambda: 0.0)
  pl.follow()
  pl.add(event("podLinkState"))
  state["route"] = "r"
  pl.follow()
  pl.add(event("podFrame", 3))
  pl.close()
  names = sorted(p.name for p in (tmp_path / "pod").iterdir())
  assert "r--0" in names and any(n.startswith("offroad_") for n in names)
  assert [e.which() for e in read_podlog_dir(str(tmp_path / "pod" / "r--0"))[0]] == ["podFrame"]


def test_off_drive_end_keeps_the_segment_open_for_the_last_video_records(tmp_path):
  """dr1-smoke on the comma: at the drive's end podlogd went offroad at once (podFrame not recorded) while podlinkd, which follows the route at
  2 Hz, still wrote 5-6 units per camera into the segment's video file: their records were lost. The segment now stays open with every service
  for DRIVE_END_GRACE_S, then the offroad rules apply."""
  now = [0.0]
  state = {"route": "r"}
  pl = make_podlog(tmp_path, route=lambda: state["route"], clock=lambda: now[0], wall=lambda: 1_800_000_000.0)
  pl.follow()
  pl.add(event("podFrame", 1))
  state["route"] = ""                                              # the drive ends
  now[0] += 0.2
  pl.follow()
  pl.add(event("podFrame", 2))                                     # podlinkd has not seen the end yet: still recorded in r--0
  now[0] += podlogd.DRIVE_END_GRACE_S - 0.3
  pl.follow()
  pl.add(event("podFrame", 3))
  now[0] += 0.4
  pl.follow()                                                      # grace over: offroad
  assert pl.offroad
  pl.add(event("podLinkState"))
  pl.close()
  assert [e.podFrame.frameId for e in read_podlog_dir(str(tmp_path / "pod" / "r--0"))[0]] == [1, 2, 3]
  assert any(p.name.startswith("offroad_") for p in (tmp_path / "pod").iterdir())


def test_off_a_new_route_during_the_drive_end_grace_opens_it_at_once(tmp_path):
  now = [0.0]
  state = {"route": "r"}
  pl = make_podlog(tmp_path, route=lambda: state["route"], segments=("r--0", "s--0"), clock=lambda: now[0])
  pl.follow()
  state["route"] = ""
  now[0] += 0.2
  pl.follow()
  state["route"] = "s"
  now[0] += 0.2
  pl.follow()
  pl.add(event("podFrame", 7))
  pl.close()
  assert [e.podFrame.frameId for e in read_podlog_dir(str(tmp_path / "pod" / "s--0"))[0]] == [7]


# ------------------------------------------------------------------------------------------------------------------------------- R-RET
GIB = 2**30


def fs(total_gib: float, free_gib: float):
  return lambda path: SimpleNamespace(f_blocks=int(total_gib * GIB), f_bavail=int(free_gib * GIB), f_frsize=1)


def fill(root: Path, n: int, size: int):
  root.mkdir(parents=True, exist_ok=True)
  for i in range(n):
    d = root / f"2026-01-01--00-00-00--{i}"
    d.mkdir()
    (d / "podlog.0.zst").write_bytes(b"p" * size)
    os.utime(d, (1000 + i, 1000 + i))


def test_ret_grows_to_q_while_the_disk_has_room(tmp_path):
  pl = make_podlog(tmp_path, cap_bytes=10_000, statvfs=fs(128, 100))
  fill(tmp_path / "pod", 8, 1000)                                  # 8000 B under Q = 10000 B
  assert pl.retention() == 0 and pl.granted and (tmp_path / "pod" / GRANT_NAME).exists()
  fill_more = tmp_path / "pod" / "2026-01-01--00-00-00--9"
  fill_more.mkdir()
  (fill_more / "podlog.0.zst").write_bytes(b"p" * 3000)
  os.utime(fill_more, (2000, 2000))
  assert pl.retention() >= 1, "over Q: the oldest go"
  total = sum(f.stat().st_size for f in (tmp_path / "pod").rglob("*") if f.is_file())
  assert total <= 10_000


def test_ret_shrinks_to_g_before_the_stock_floor_and_is_a_ring_at_g(tmp_path):
  # 32 GB disk: stock floor 5 GiB; free 5.5 GiB < floor + margin (6 GiB): the limit falls to G (here 4000 B)
  pl = make_podlog(tmp_path, cap_bytes=10**9, statvfs=fs(32, 5.5), guaranteed_bytes=4000)
  fill(tmp_path / "pod", 8, 1000)
  deleted = pl.retention()
  assert deleted >= 4 and sum(f.stat().st_size for f in (tmp_path / "pod").rglob("*.zst")) <= 4000
  survivors = sorted(p.name for p in (tmp_path / "pod").iterdir() if podlogd.SEGMENT_RE.fullmatch(p.name))
  assert survivors == sorted(survivors) and survivors[-1].endswith("--7"), "the newest segments survive: a ring"
  assert not pl.granted or sum(f.stat().st_size for f in (tmp_path / "pod").rglob("*.zst")) < 4000


def test_ret_no_grant_below_one_gib_free_or_at_the_limit(tmp_path):
  pl = make_podlog(tmp_path, cap_bytes=10**9, statvfs=fs(32, 0.5))
  pl.retention()
  assert not pl.granted and not (tmp_path / "pod" / GRANT_NAME).exists()
  pl.add(event("podFrame"))
  assert pl.dropped == 1 and pl.written == 0, "nothing is written without the grant"
  pl2 = make_podlog(tmp_path / "x", cap_bytes=0, statvfs=fs(128, 100))
  pl2.retention()
  assert not pl2.granted, "the tree is at its limit"


def test_ret_the_grant_goes_stale_when_podlogd_stops_granting(tmp_path):
  pl = make_podlog(tmp_path, cap_bytes=10**9, statvfs=fs(128, 100))
  pl.retention()
  grant = tmp_path / "pod" / GRANT_NAME
  t1 = grant.stat().st_mtime
  pl.statvfs = fs(128, 0.1)
  time.sleep(0.02)
  pl.retention()
  assert grant.stat().st_mtime == t1, "a denied pass does not touch the file: podlinkd sees it age and stops recording video"


def test_ret_the_budget_margin_covers_the_video_podlinkd_writes_after_the_grant_stops(tmp_path):
  """Re-check 3, item 7: podlinkd keeps writing video up to ~11 s after the grant file stops being touched (about 29 s if the clock steps back), at
  most the link's maximum rate. podlinkd is another work package; the pod tree's budget (here) must hold that overshoot: the stock floor margin and the
  free-space condition of the grant both include the worst case of 30 s at the maximum link budget."""
  from openpilot.starpilot.sidepod.preferences import LINK_BUDGET_KBPS
  worst = int(LINK_BUDGET_KBPS[1] * 1000 / 8 * 30)
  assert podlogd.OVERSHOOT_BYTES == worst == 1_200_000_000
  assert podlogd.PodLog(str(tmp_path / "a"), str(tmp_path / "s"), STOCK_SERVICES, lambda: "r").margin == podlogd.MARGIN_BYTES + worst
  floor = podlogd.stock_floor(32 * GIB)
  # free space above the stock floor + the old margin, but not above floor + margin + the overshoot: the limit must already be G
  free = (floor + podlogd.MARGIN_BYTES + worst // 2) / GIB
  pl = make_podlog(tmp_path / "b", cap_bytes=10**12, statvfs=fs(32, free), guaranteed_bytes=4000)
  assert pl.limit_and_free()[0] == 4000, "video that is still being written after the grant stopped would eat into the stock floor"
  pl = make_podlog(tmp_path / "c", cap_bytes=10**12, statvfs=fs(32, (floor + podlogd.MARGIN_BYTES + worst) / GIB + 0.5), guaranteed_bytes=4000)
  assert pl.limit_and_free()[0] > 4000
  # the grant itself needs the minimum free space PLUS the overshoot
  pl = make_podlog(tmp_path / "d", cap_bytes=10**12, statvfs=fs(128, (podlogd.MIN_FREE_BYTES + worst) / GIB - 0.1))
  pl.retention()
  assert not pl.granted
  pl = make_podlog(tmp_path / "e", cap_bytes=10**12, statvfs=fs(128, 100))
  pl.retention()
  assert pl.granted


def test_ret_never_deletes_outside_its_root_and_never_the_open_segment(tmp_path):
  stock = tmp_path / "stock"
  (stock / "r--0").mkdir(parents=True)
  (stock / "r--0" / "rlog.zst").write_bytes(b"s" * 5000)
  pl = make_podlog(tmp_path, cap_bytes=0, statvfs=fs(128, 100))
  pl.follow()
  pl.add(event("podFrame"))
  pl.retention()
  assert (stock / "r--0" / "rlog.zst").exists() and (tmp_path / "pod" / "r--0").exists()


# ----------------------------------------------------------------------------------------------------------------------------- R-LEVEL
def datagram(level: int, text: str) -> bytes:
  return bytes([level]) + text.encode()


def test_level_info_and_above_by_default_debug_when_asked(tmp_path, monkeypatch):
  import socket
  monkeypatch.setenv("OPENPILOT_PREFIX", f"-lvl{os.getpid()}")
  monkeypatch.setenv("SIDEPOD_PROC", "1")
  level = [20]
  sw = PodSwaglog(str(tmp_path), lambda: level[0])
  try:
    from openpilot.common import pod_isolation
    c = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
    for lv, text in ((10, "dbg1"), (20, "inf1"), (30, "wrn1"), (40, "err1")):
      c.sendto(datagram(lv, text), pod_isolation.pod_log_ipc())
    time.sleep(0.05)
    sw.drain()
    level[0] = 10
    c.sendto(datagram(10, "dbg2"), pod_isolation.pod_log_ipc())
    time.sleep(0.05)
    sw.drain()
  finally:
    sw.close()
  text = (tmp_path / "log" / "podlog.txt").read_text()
  assert "dbg1" not in text and "inf1" in text and "wrn1" in text and "err1" in text and "dbg2" in text


def test_dir_names_a_segment_directory_only_once_it_exists(tmp_path, monkeypatch):
  """The pod log's `dir` is read by another thread (test_upload_isolation writes pod_lf.hevc into it): it must never name a directory that is
  not created yet. It used to be assigned before os.makedirs, and a writer that read it in that window got FileNotFoundError."""
  stock, pod = tmp_path / "realdata", tmp_path / "podlog"
  (stock / "r--0").mkdir(parents=True)
  podlog = PodLog(str(pod), str(stock), STOCK_SERVICES, lambda: "r")
  named_missing = []
  real_makedirs = os.makedirs

  def spy(path, *a, **k):
    if podlog.dir and not os.path.isdir(podlog.dir):
      named_missing.append(podlog.dir)
    return real_makedirs(path, *a, **k)
  monkeypatch.setattr(podlogd.os, "makedirs", spy)
  podlog.follow()
  monkeypatch.undo()
  assert podlog.dir == str(pod / "r--0") and os.path.isdir(podlog.dir) and log_files(podlog.dir)
  assert not named_missing, f"dir named {named_missing} before it existed"
  podlog.close()
