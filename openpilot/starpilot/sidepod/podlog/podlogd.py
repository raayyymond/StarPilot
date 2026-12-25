#!/usr/bin/env python3
"""podlogd: records the Pod* cereal services in its own segment tree, outside the stock log root (see UPLOADS.md).

Layout: `<pod root>/<route>--<segment>/` mirrors the stock segment of the same name (the stock root is only LISTED, never
written); the directory holds `podlog.zst` (concatenated zstd frames of capnp Events, readable by `read_podlog`),
`segment.json` (route, segment, clocks) and whatever podlinkd writes there (pod_*.hevc, started with `--log-root <pod root>`).
Every podlogd start writes a NEW file `podlog.<k>.zst` (k = number of existing files, opened exclusively); the reader decodes frame by frame and
resynchronises on the zstd magic after a damaged frame. Offroad only the low-rate services are recorded, in `offroad_<UTC>--<n>` directories.
Space: podlogd is the one owner of the pod tree's budget (POD_LIMIT_BYTES) and grants writing (and, through `<pod root>/.grant`, podlinkd's
video) only while the tree is under its limit and the disk has room.  The pods may displace stock recordings (the stock deleter frees them as
usual), but pod data yields before free space reaches the stock out-of-space alert (`yield_floor`).
"""
import fcntl
import json
import os
import re
import shutil
import signal
import time

from openpilot.common.hardware.hw import Paths
from openpilot.common import pod_isolation
from openpilot.starpilot.sidepod.podlog.paths import inside, pod_log_root
from openpilot.starpilot.sidepod.preferences import LINK_BUDGET_KBPS

SEGMENT_RE = re.compile(r"(.+)--(0|[1-9][0-9]{0,5})")
LOG_NAME = "podlog.zst"            # the legacy single file name: still read
LOG_RE = re.compile(r"podlog(?:\.(\d+))?\.zst\Z")
ZSTD_MAGIC = b"\x28\xb5\x2f\xfd"
META_NAME = "segment.json"
GRANT_NAME = ".grant"
KNOWN_SERIALS_NAME = "known_serials"   # every pod serial podLinkState has named, one per line (the bootlog scrub treats them as pod lines)
POD_LIMIT_BYTES = 36 * 10**9       # the pod tree's size limit (owner 2026-12-23: "give pods 36 GB"): 30 min of video at 160 Mbit/s
# Q (disk with room above the stock floor) and G (disk near the floor, its normal state once stock recordings have filled it) are the same: with a
# smaller G the limit fell from about 9 GiB to 2 GiB during a drive and pod data of that drive was deleted.
DEFAULT_CAP_BYTES = POD_LIMIT_BYTES
GUARANTEED_BYTES = POD_LIMIT_BYTES
STOCK_ALERT_PERCENT = 7            # selfdrived raises outOfSpace (no engagement) below this much free space
MARGIN_BYTES = 2**30               # above the stock floor
# podlinkd (another work package, not edited here) keeps writing video after podlogd stops touching `.grant`: up to ~11 s measured, ~29 s when the
# clock steps back, at most the link's maximum rate. The budget therefore reserves the worst case: 30 s at the largest linkBudgetKbps. It is part of
# the margin above the stock floor and of the free space a grant needs (re-check 3, item 7).
OVERSHOOT_S = 30.0
OVERSHOOT_BYTES = int(LINK_BUDGET_KBPS[1] * 1000 / 8 * OVERSHOOT_S)
MIN_FREE_BYTES = 2**30             # no write is granted below this
FLUSH_S = 1.0                      # a zstd frame is cut at least this often, so a crash loses at most this much
RETENTION_S = 2.0
ROUTE_POLL_S = 0.2
DRIVE_END_GRACE_S = 1.5            # > podlinkd's 0.5 s route poll + its writer pass: the last video records of a drive land in its last segment
OFFROAD_SERVICES = ("podLinkState", "podCalibration")
OFFROAD_ROTATE_S = 600.0
LEVELS = {"DEBUG": 10, "INFO": 20, "WARNING": 30, "ERROR": 40}


def stock_floor(fs_total: int) -> int:
  """The stock deleter's floor on a filesystem of `fs_total` bytes: MIN_BYTES or MIN_PERCENT, whichever is more."""
  from openpilot.system.loggerd.deleter import MIN_BYTES, MIN_PERCENT
  return int(max(MIN_BYTES, fs_total * MIN_PERCENT / 100.0))


def yield_floor(fs_total: int) -> int:
  """Free space below which pod data gives way, whatever its limit: 1 GiB above the stock out-of-space alert.  It lies under the stock deleter's
  floor (10 %), so in normal running the deleter makes room from stock recordings and this never acts."""
  return fs_total * STOCK_ALERT_PERCENT // 100 + MIN_FREE_BYTES


def log_files(seg_dir: str) -> list[str]:
  """The pod log files of a segment directory in the order they were written: the legacy `podlog.zst`, then `podlog.<k>.zst` by k."""
  found = []
  try:
    for name in os.listdir(seg_dir):
      m = LOG_RE.fullmatch(name)
      if m:
        found.append((-1 if m.group(1) is None else int(m.group(1)), name))
  except OSError:
    return []
  return [os.path.join(seg_dir, n) for _, n in sorted(found)]


def next_log_name(seg_dir: str) -> str:
  return f"podlog.{len(log_files(seg_dir))}.zst"


def read_podlog(path: str):
  """-> (events, damaged_frames) of one pod log file. Decodes frame by frame; after a bad frame (garbage, a truncated frame, a frame that does not
  hold whole messages) it searches the next zstd frame magic and continues, so one damage costs one frame (at most FLUSH_S of data)."""
  import zstandard as zstd
  from openpilot.cereal import log
  with open(path, "rb") as f:
    data = f.read()
  events, damaged, pos = [], 0, 0
  while pos < len(data):
    if data[pos:pos + 4] == ZSTD_MAGIC:
      try:
        d = zstd.ZstdDecompressor().decompressobj()
        out = d.decompress(data[pos:])
        if not d.eof:
          raise zstd.ZstdError("truncated frame")
        events += list(log.Event.read_multiple_bytes(out))
        pos = len(data) - len(d.unused_data)
        continue
      except Exception:  # noqa: BLE001 - zstd or capnp: the frame is damaged
        pass
    damaged += 1
    nxt = data.find(ZSTD_MAGIC, pos + 1)
    if nxt < 0:
      break
    pos = nxt
  return events, damaged


def read_podlog_dir(seg_dir: str):
  """-> (events, damaged_frames) over every pod log file of a segment directory, in order (one file per podlogd start)."""
  events, damaged = [], 0
  for path in log_files(seg_dir):
    e, d = read_podlog(path)
    events += e
    damaged += d
  return events, damaged


def segment_dirs(root: str) -> list[str]:
  try:
    return [n for n in os.listdir(root) if SEGMENT_RE.fullmatch(n) and os.path.isdir(os.path.join(root, n))]
  except OSError:
    return []


def dir_bytes(path: str) -> int:
  total = 0
  for base, _, files in os.walk(path):
    for name in files:
      try:
        total += os.lstat(os.path.join(base, name)).st_size
      except OSError:
        pass
  return total


class PodLog:
  def __init__(self, pod_root: str, stock_root: str, services: list[str], route_fn, cap_bytes: int = DEFAULT_CAP_BYTES,
               sockets=None, clock=time.monotonic, statvfs=os.statvfs, guaranteed_bytes: int = GUARANTEED_BYTES,
               margin_bytes: int = MARGIN_BYTES, min_free_bytes: int = MIN_FREE_BYTES, wall=time.time, usb=None):
    if inside(pod_root, stock_root) or inside(stock_root, pod_root):
      raise ValueError(f"pod log root {pod_root} must be outside the stock log root {stock_root}")
    self.root, self.stock, self.cap = pod_root, stock_root, cap_bytes
    self.guaranteed, self.margin, self.min_free = guaranteed_bytes, margin_bytes + OVERSHOOT_BYTES, min_free_bytes
    self.services = list(services)
    self.route_fn = route_fn
    self.clock, self.statvfs, self.wall = clock, statvfs, wall
    self.socks = sockets
    self.stop_fn = lambda: False                   # true once the process was asked to stop: retention ends between two deletions
    self.usb = usb                                 # a UsbEventLog (podlog/usbevents.py): the pods' USB activity, written into the open segment
    self.snapshots = None                          # a DriveSnapshots (podlog/autosnap.py): told which route is recorded
    self.route, self.segment, self.dir = "", -1, ""
    self.file = None
    self.cctx = None
    self.buf = []
    self.last_flush = self.last_retention = self.last_route = -1e9
    self.dropped = self.written = 0
    self.granted = True
    self.offroad = False
    self.drive_end_at = None                      # clock() when the route went away; the segment closes DRIVE_END_GRACE_S later
    self.offroad_label = time.strftime("%Y%m%d-%H%M%S", time.gmtime(self.wall()))   # the UTC time of this start
    self.offroad_n, self.offroad_since = -1, -1e9
    os.makedirs(self.root, exist_ok=True)
    try:
      with open(os.path.join(self.root, KNOWN_SERIALS_NAME)) as f:
        self.serials = [ln.strip() for ln in f if pod_isolation.is_pod_serial(ln.strip())]   # the file is rewritten from this list: a bad old line goes
    except OSError:
      self.serials = []

  @property
  def paused(self) -> bool:                       # kept for callers: "no write is granted"
    return not self.granted

  # ---- route / segment follow (the stock root is only listed) ----
  def _stock_segment(self, route: str) -> int:
    best = -1
    try:
      for name in os.listdir(self.stock):
        m = SEGMENT_RE.fullmatch(name)
        if m and m.group(1) == route:
          best = max(best, int(m.group(2)))
    except OSError:
      pass
    return best

  def _close_segment(self):
    self._flush()
    if self.file:
      self.file.close()
    self.file, self.dir = None, ""

  def _open_dir(self, name: str, route: str, segment: int):
    path = os.path.join(self.root, name)       # self.dir names the directory only once it exists with its files (another thread reads it)
    os.makedirs(path, exist_ok=True)
    meta = {"route": route, "segment": segment, "monoNs": time.monotonic_ns(), "wallNs": time.time_ns(), "version": 1}
    with open(os.path.join(path, META_NAME), "w") as f:
      json.dump(meta, f)
    import zstandard as zstd
    self.cctx = zstd.ZstdCompressor(level=3)
    self.file = open(os.path.join(path, next_log_name(path)), "xb")    # a new file per start: a damaged tail is never appended to
    self.dir = path

  def _open_segment(self, route: str, segment: int):
    self._close_segment()
    self.route, self.segment = route, segment
    if not route or segment < 0:
      return
    self._open_dir(f"{route}--{segment}", route, segment)

  def _open_offroad(self):
    """Created only when a message arrives; a new directory every OFFROAD_ROTATE_S."""
    self._close_segment()
    self.offroad_n += 1
    self.offroad_since = self.clock()
    self._open_dir(f"offroad_{self.offroad_label}--{self.offroad_n}", "", self.offroad_n)

  def follow(self):
    route = self.route_fn() or ""
    if not route and self.route:
      # A drive just ended. podlinkd follows the route at 2 Hz and keeps writing video into this segment until it sees the end; the index and
      # metadata records of those last units belong in this segment's log, not in the offroad one (which keeps only the low-rate services).
      # So the segment stays open, with every service, for DRIVE_END_GRACE_S before it closes.
      now = self.clock()
      if self.drive_end_at is None:
        self.drive_end_at = now
      if now - self.drive_end_at < DRIVE_END_GRACE_S:
        self.offroad = False
        return
    self.drive_end_at = None
    self.offroad = not route
    if self.offroad:
      if self.route:                               # a drive just ended: close its segment; an offroad directory opens with the next message
        self._close_segment()
        self.route, self.segment = "", -1
      elif self.file is not None and self.clock() - self.offroad_since >= OFFROAD_ROTATE_S:
        self._close_segment()                      # rotation: the next message opens the next n
      return
    segment = self._stock_segment(route)
    if (route, segment) != (self.route, self.segment):
      self._open_segment(route, segment)

  # ---- writing ----
  def _flush(self):
    if self.file and self.buf:
      self.file.write(self.cctx.compress(b"".join(self.buf)))
      self.file.flush()
    self.buf = []
    self.last_flush = self.clock()

  def add(self, raw: bytes):
    if not self.granted:
      self.dropped += 1
      return
    if self.offroad and self.file is None:
      self._open_offroad()
    if self.file is None:
      self.dropped += 1
      return
    self.buf.append(raw)
    self.written += 1

  def note_serials(self, raw: bytes):
    """Persist the serial of every pod in a podLinkState message in `<pod root>/known_serials` (one per line, never removed): the bootlog scrub
    reads it (a serial is a pod line wherever the kernel prints it). Independent of the grant and of the route; never raises."""
    try:
      from openpilot.cereal import log
      with log.Event.from_bytes(raw) as ev:
        found = [str(p.serial) for p in ev.podLinkState.pods if str(p.serial)]
      # only a value in the SoC-serial format is recorded (pod_isolation.is_pod_serial): the scrub matches these inside stock lines (review rpl4 item 1)
      new = [s for s in found if s not in self.serials and pod_isolation.is_pod_serial(s)]
      if new:
        self.serials.extend(dict.fromkeys(new))
        tmp = os.path.join(self.root, KNOWN_SERIALS_NAME + ".tmp")
        with open(tmp, "w") as f:
          f.write("".join(s + "\n" for s in self.serials))
        os.replace(tmp, os.path.join(self.root, KNOWN_SERIALS_NAME))
    except Exception:
      pass

  def drain(self):
    for name, sock in zip(self.services, self.socks or (), strict=False):
      offroad_only = self.offroad and name not in OFFROAD_SERVICES       # offroad: the low-rate services only
      while (raw := sock.receive(non_blocking=True)) is not None:
        if name == "podLinkState":
          self.note_serials(bytes(raw))
        if not offroad_only:
          self.add(bytes(raw))

  # ---- space (podlogd is the only owner of the pod tree's budget) ----
  def limit_and_free(self) -> tuple[int, int]:
    """-> (limit, free bytes): Q = cap while the disk has room above the stock floor + margin, else G (both POD_LIMIT_BYTES).  With less than
    `yield_floor` free, the limit is what the tree holds now minus the shortfall."""
    try:
      st = self.statvfs(self.root)
    except OSError:
      return self.cap, 1 << 62
    total, free = st.f_blocks * st.f_frsize, st.f_bavail * st.f_frsize
    limit = self.cap if free >= stock_floor(total) + self.margin else min(self.cap, self.guaranteed)
    short = yield_floor(total) - free
    if short > 0:
      used = sum(dir_bytes(os.path.join(self.root, n)) for n in segment_dirs(self.root))
      limit = min(limit, max(0, used - short))
    return limit, free

  def retention(self) -> int:
    """Delete oldest segments while the tree is over its limit (those of the drive in progress only after every other one; never the open one,
    never one podlinkd holds locked), then decide the grant and
    touch `<pod root>/.grant` when writing (and podlinkd's video) is allowed; -> number deleted."""
    limit, free = self.limit_and_free()
    dirs = []
    for name in segment_dirs(self.root):
      path = os.path.join(self.root, name)
      try:
        dirs.append((os.stat(path).st_mtime, name, path, dir_bytes(path)))
      except OSError:
        pass

    def age(d):                                   # the drive in progress last, its own segments by number (the comma's clock can jump)
      m = SEGMENT_RE.fullmatch(d[1])
      current = bool(self.route) and m.group(1) == self.route
      return current, int(m.group(2)) if current else 0, d[0], d[1]
    dirs.sort(key=age)
    total = sum(d[3] for d in dirs)
    deleted = 0
    for _, name, path, size in dirs:
      if total <= limit or self.stop_fn():       # a stop request: whole segments only, the rest waits for the next start
        break
      if path == self.dir:
        continue
      if self._delete(path):
        total -= size
        deleted += 1
    try:
      st = self.statvfs(self.root)
      floor = yield_floor(st.f_blocks * st.f_frsize)
    except OSError:
      floor = 0
    self.granted = total < limit and free >= max(self.min_free + OVERSHOOT_BYTES, floor)    # under the yield floor nothing is written
    if self.granted:
      try:
        with open(os.path.join(self.root, GRANT_NAME), "a"):
          os.utime(os.path.join(self.root, GRANT_NAME))
      except OSError:
        pass
    return deleted

  @staticmethod
  def _delete(path: str) -> bool:
    fd = -1
    try:
      fd = os.open(path, os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW)
      fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)      # podlinkd holds LOCK_SH on a directory it is writing video in
      shutil.rmtree(path)
      return True
    except OSError:
      return False
    finally:
      if fd >= 0:
        os.close(fd)

  # ---- loop ----
  def step(self):
    now = self.clock()
    if now - self.last_route >= ROUTE_POLL_S:
      self.last_route = now
      self.follow()
    self.drain()
    if self.usb is not None:
      try:
        self.usb.step(self.dir)
      except Exception:  # noqa: BLE001 - USB bookkeeping must never stop the pod log
        pass
    if self.snapshots is not None:
      try:
        self.snapshots.step(self.route)
      except Exception:  # noqa: BLE001 - a snapshot that cannot be started must never stop the pod log
        pass
    if now - self.last_flush >= FLUSH_S:
      self._flush()
    if now - self.last_retention >= RETENTION_S:
      self.last_retention = now
      self.retention()

  def close(self):
    self._close_segment()
    if self.usb is not None:
      self.usb.close()


class PodSwaglog:
  """The pod stack's own swaglog: owns the pod log socket (`Paths.swaglog_ipc()` of a process with the marker) and appends the datagrams to
  `<pod root>/log/podlog.txt` (rotated once at 4 MB). Never logmessaged, never the stock swaglog directory."""
  MAX_BYTES = 4_000_000

  def __init__(self, pod_root: str, level_fn=lambda: 20):
    self.level_fn = level_fn                           # minimum level number: INFO (20) like stock, DEBUG (10) for development (pod preference logLevel)
    import socket
    self.dir = os.path.join(pod_root, "log")
    os.makedirs(self.dir, exist_ok=True)
    self.path = os.path.join(self.dir, "podlog.txt")
    ipc = pod_isolation.pod_log_ipc()
    if os.path.exists(ipc):
      os.unlink(ipc)
    self.sock = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
    self.sock.bind(ipc)
    self.sock.setblocking(False)
    self.file = open(self.path, "ab")

  def drain(self, limit: int = 500):
    for _ in range(limit):
      try:
        data = self.sock.recv(1 << 20)
      except (BlockingIOError, OSError):
        break
      if len(data) > 1 and data[0] >= self.level_fn():
        self.file.write(data[1:] + b"\n")
    self.file.flush()
    if self.file.tell() > self.MAX_BYTES:
      self.file.close()
      os.replace(self.path, self.path + ".1")
      self.file = open(self.path, "ab")

  def close(self):
    self.sock.close()
    self.file.close()
    try:
      os.unlink(pod_isolation.pod_log_ipc())
    except OSError:
      pass


def main():
  pod_isolation.require_pod_process("podlogd")
  import openpilot.cereal.messaging as messaging
  from openpilot.cereal.services import POD_SERVICES
  from openpilot.common.params import Params
  params = Params()

  def route():
    return "" if params.get_bool("IsOffroad") else params.get("CurrentRoute")

  names = sorted(POD_SERVICES)
  socks = [messaging.sub_sock(s, conflate=False, timeout=0) for s in names]
  level = {"value": 20, "read": -1e9}

  def log_level():
    if time.monotonic() - level["read"] > 5:
      level["read"] = time.monotonic()
      try:
        prefs = params.get("SidePodPreferences")
        level["value"] = LEVELS.get(str(prefs.get("logLevel", "INFO")).upper(), 20) if isinstance(prefs, dict) else 20
      except Exception:  # noqa: BLE001
        level["value"] = 20
    return level["value"]

  swaglog = PodSwaglog(pod_log_root(), log_level)
  podlog = PodLog(pod_log_root(), Paths.log_root(), names, route, sockets=socks)
  try:
    from openpilot.starpilot.sidepod.podlog.usbevents import UsbEventLog
    podlog.usb = UsbEventLog(pod_log_root(), known_serials=lambda: podlog.serials)
  except Exception:  # noqa: BLE001 - without the USB record the rest of the pod log still works
    podlog.usb = None
  try:
    from openpilot.starpilot.sidepod.podlog.autosnap import DriveSnapshots
    podlog.snapshots = DriveSnapshots.if_installed(pod_log_root(), Paths.log_root())
  except Exception:  # noqa: BLE001
    podlog.snapshots = None
  stopped = []      # the signal only sets this: an exception raised inside a failing capnp read crashes pycapnp 2.1.0
  for sig in (signal.SIGINT, signal.SIGTERM):
    signal.signal(sig, lambda signum, frame: stopped.append(signum))
  podlog.stop_fn = lambda: bool(stopped)
  try:
    while not stopped:
      podlog.step()
      swaglog.drain()
      time.sleep(0.02)
  finally:
    podlog.close()
    swaglog.close()


if __name__ == "__main__":
  main()
