#!/usr/bin/env python3
"""podlogd: records the Pod* cereal services in its own segment tree, outside the stock log root (see UPLOADS.md).

Layout: `<pod root>/<route>--<segment>/` mirrors the stock segment of the same name (the stock root is only LISTED, never
written); the directory holds `podlog.zst` (concatenated zstd frames of capnp Events, readable by `read_podlog`),
`segment.json` (route, segment, clocks) and whatever podlinkd writes there (pod_*.hevc, started with `--log-root <pod root>`).
Retention: a size cap and the stock deleter's free-space floor, oldest segment first, only directories this tree created.
"""
import fcntl
import json
import os
import re
import shutil
import time

from openpilot.common.hardware.hw import Paths
from openpilot.common import pod_isolation
from openpilot.starpilot.sidepod.podlog.paths import inside, pod_log_root

SEGMENT_RE = re.compile(r"(.+)--(0|[1-9][0-9]{0,5})")
LOG_NAME = "podlog.zst"
META_NAME = "segment.json"
DEFAULT_CAP_BYTES = 16 * 2**30     # about 40 min of both pods recording at the default preset; the free-space floor binds first on a full disk
FLUSH_S = 1.0                      # a zstd frame is cut at least this often, so a crash loses at most this much
RETENTION_S = 10.0
ROUTE_POLL_S = 0.2


def free_floor_ok(path: str) -> bool:
  """The stock deleter's floor: at least MIN_BYTES and MIN_PERCENT free on the filesystem of `path`."""
  from openpilot.system.loggerd.deleter import MIN_BYTES, MIN_PERCENT
  try:
    st = os.statvfs(path)
  except OSError:
    return True
  return st.f_bavail * st.f_frsize >= MIN_BYTES and 100.0 * st.f_bavail / max(st.f_blocks, 1) >= MIN_PERCENT


def read_podlog(path: str):
  """-> list of log.Event readers of a podlog.zst (tolerates a truncated last frame)."""
  import zstandard as zstd
  from openpilot.cereal import log
  out = bytearray()
  with open(path, "rb") as f, zstd.ZstdDecompressor().stream_reader(f, read_across_frames=True) as reader:
    try:
      while chunk := reader.read(1 << 20):
        out += chunk
    except zstd.ZstdError:
      pass
  return list(log.Event.read_multiple_bytes(bytes(out)))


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
               sockets=None, clock=time.monotonic):
    if inside(pod_root, stock_root) or inside(stock_root, pod_root):
      raise ValueError(f"pod log root {pod_root} must be outside the stock log root {stock_root}")
    self.root, self.stock, self.cap = pod_root, stock_root, cap_bytes
    self.services = list(services)
    self.route_fn = route_fn
    self.clock = clock
    self.socks = sockets
    self.route, self.segment, self.dir = "", -1, ""
    self.file = None
    self.cctx = None
    self.buf = []
    self.last_flush = self.last_retention = self.last_route = -1e9
    self.dropped = self.written = 0
    self.paused = False
    os.makedirs(self.root, exist_ok=True)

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

  def _open_segment(self, route: str, segment: int):
    self._close_segment()
    self.route, self.segment = route, segment
    if not route or segment < 0:
      return
    self.dir = os.path.join(self.root, f"{route}--{segment}")
    os.makedirs(self.dir, exist_ok=True)
    meta = {"route": route, "segment": segment, "monoNs": time.monotonic_ns(), "wallNs": time.time_ns(), "version": 1}
    with open(os.path.join(self.dir, META_NAME), "w") as f:
      json.dump(meta, f)
    import zstandard as zstd
    self.cctx = zstd.ZstdCompressor(level=3)
    self.file = open(os.path.join(self.dir, LOG_NAME), "ab")

  def follow(self):
    route = self.route_fn() or ""
    segment = self._stock_segment(route) if route else -1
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
    if self.file is None or self.paused:
      self.dropped += 1
      return
    self.buf.append(raw)
    self.written += 1

  def drain(self):
    for sock in self.socks or ():
      while (raw := sock.receive(non_blocking=True)) is not None:
        self.add(bytes(raw))

  # ---- retention ----
  def retention(self) -> int:
    """Delete oldest segments over the cap or while the stock free-space floor is violated; -> number deleted."""
    dirs = []
    for name in segment_dirs(self.root):
      path = os.path.join(self.root, name)
      try:
        dirs.append((os.stat(path).st_mtime, name, path, dir_bytes(path)))
      except OSError:
        pass
    dirs.sort()
    total = sum(d[3] for d in dirs)
    deleted = 0
    for _, name, path, size in dirs:
      if total <= self.cap and free_floor_ok(self.root):
        break
      if path == self.dir:
        continue
      if self._delete(path):
        total -= size
        deleted += 1
    self.paused = not free_floor_ok(self.root)    # nothing left to delete and the disk is still tight: stop writing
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
    if now - self.last_flush >= FLUSH_S:
      self._flush()
    if now - self.last_retention >= RETENTION_S:
      self.last_retention = now
      self.retention()

  def close(self):
    self._close_segment()


class PodSwaglog:
  """The pod stack's own swaglog: owns the pod log socket (`Paths.swaglog_ipc()` of a process with the marker) and appends the datagrams to
  `<pod root>/log/podlog.txt` (rotated once at 4 MB). Never logmessaged, never the stock swaglog directory."""
  MAX_BYTES = 4_000_000

  def __init__(self, pod_root: str):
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
      if len(data) > 1:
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
  swaglog = PodSwaglog(pod_log_root())
  podlog = PodLog(pod_log_root(), Paths.log_root(), names, route, sockets=socks)
  try:
    while True:
      podlog.step()
      swaglog.drain()
      time.sleep(0.02)
  finally:
    podlog.close()
    swaglog.close()


if __name__ == "__main__":
  main()
