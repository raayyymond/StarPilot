"""USB activity of the pods, written into the pod recording (dry-run requirement "USB activity").

podlogd drives one `UsbEventLog`. It collects three kinds of events and writes them, one JSON object per line, to `usb.<k>.jsonl` in the pod
segment directory podlogd has open (next to `podlog.<k>.zst` and the video; same rotation; one new file per podlogd start). Nothing goes to the stock
log tree, the stock uploader never looks into the pod tree (podlog/UPLOADS.md).

  src "link"   podlinkd's own events, received as datagrams on `<pod root>/.usbev` (podlinkd/usbev.h): open / close / open_failed / recovery /
               usb_reset / state / clock_violation / enum (appear, gone) and error-burst events (xfer_err, crc_err, rx_queue_drop, resync_skip), plus
               one `ctr` line per pod every 2 s (cumulative per-endpoint [msgs, bytes, kbit/s], recorder queue, clock estimate, health).
  src "kern"   kernel lines about the pods' USB devices, read from the world-readable `/dev/kmsg` without privilege (usbparse.py filters them to the
               pods' ports); `k` = the kernel's own time stamp in microseconds, `bt` = CLOCK_BOOTTIME ns when read (null for lines of the ring that
               were already there when podlogd started: `hist`).
  src "sysfs"  the pod device's sysfs state (speed, runtime power state, devnum), one line when it CHANGES, one `dev` heartbeat every 30 s with
               the kernel's URB counter; `dev_gone` when it disappears. A fallback that also works where the kernel log shows nothing.
  src "usbev"  this recorder's own bookkeeping: `start`, `clk` (CLOCK_MONOTONIC_RAW and CLOCK_BOOTTIME read back to back, with the bracket `w`,
               plus `koff`, the reader's smallest lag behind the kernel clock: it maps `k` to `bt`, see UsbEventLog._clk; every 60 s and at each new file), and `suppressed` / `lost` when something was left out.

Every line has `bt` (CLOCK_BOOTTIME ns, the clock of the Pod* messages' rxNs). Budget: at most MAX_FILE_BYTES per file (a `trunc` line ends a full file),
kernel lines pass a token bucket (5 per second, burst 20) with one `suppressed` line per burst, link error events are rate-limited the same way on the
sender; events are held in memory (MAX_HELD lines) while no segment directory is open and the oldest are dropped, counted in a `lost` line.
"""
import errno
import json
import os
import re
import socket
import time

from openpilot.common import pod_isolation
from openpilot.starpilot.sidepod.podlog.usbparse import PortTracker, parse_kmsg

SOCKET_NAME = ".usbev"
FILE_RE = re.compile(r"usb\.(\d+)\.jsonl\Z")
MAX_FILE_BYTES = 256 << 10         # per segment file (a normal 60 s segment holds about 8 kB); a full file ends with a `trunc` line
MAX_HELD = 1000                    # lines kept while no segment directory is open
MAX_DATAGRAMS = 200                # per step
MAX_KMSG = 200                     # per step
HISTORY_MAX = 4000                 # records of the kernel ring read at start
SYSFS_PERIOD_S = 2.0
HEARTBEAT_S = 30.0
CLK_PERIOD_S = 60.0
KMSG_RATE, KMSG_BURST = 5.0, 20.0
SYSFS_ROOT = "/sys/bus/usb/devices"
KMSG_PATH = "/dev/kmsg"
DEV_RE = re.compile(r"\d+-\d+(?:\.\d+)*\Z")


def usb_files(seg_dir):
  out = []
  try:
    for n in os.listdir(seg_dir):
      m = FILE_RE.fullmatch(n)
      if m:
        out.append((int(m.group(1)), os.path.join(seg_dir, n)))
  except OSError:
    return []
  return [p for _, p in sorted(out)]


def boottime_ns():
  return time.clock_gettime_ns(time.CLOCK_BOOTTIME)


def raw_ns():
  return time.clock_gettime_ns(time.CLOCK_MONOTONIC_RAW)


class UsbEventLog:
  def __init__(self, pod_root, known_serials=lambda: (), kmsg_path=KMSG_PATH, sysfs_root=SYSFS_ROOT, clock=boottime_ns, max_file_bytes=MAX_FILE_BYTES,
               enable_socket=True, kmsg_reader=None, raw_clock=raw_ns):
    self.root, self.clock, self.max_file = pod_root, clock, max_file_bytes
    self.raw_clock = raw_clock
    self.sysfs_root = sysfs_root
    self.tracker = PortTracker(known_serials, self._ident)
    self.held = []                       # lines waiting for a segment directory
    self.lost_held = 0
    self.file, self.file_dir, self.file_bytes, self.full = None, "", 0, False
    self.sock = None
    self.kmsg = None
    self.kmsg_err = 0
    self.kmsg_lost = self.kmsg_lines = self.kmsg_kept = self.kmsg_suppressed = self.sock_bad = 0
    self.tokens, self.tok_t, self.sup_pending = KMSG_BURST, clock(), 0
    self.koff = None                     # min over live kernel lines of (RAW at read - kernel time): the lag of the reader, <= a few ms
    self.next_sysfs = self.next_clk = 0.0
    self.sys_state = {}                  # device path -> (state tuple, last heartbeat monotonic s)
    self.written = self.dropped_full = 0
    if enable_socket:
      self._bind()
    self.kmsg_reader = kmsg_reader                 # tests: a callable returning one record (bytes), raising BlockingIOError when empty
    if kmsg_reader is None:
      self._open_kmsg(kmsg_path)
    self._sysfs(self.clock(), time.monotonic(), prime=True)
    self._put({"src": "usbev", "ev": "start", "kmsg": "ok" if (self.kmsg is not None or kmsg_reader) else f"errno {self.kmsg_err}", "sock": self.sock is not None}, self.clock())
    self._read_kmsg(HISTORY_MAX, hist=True)

  # ---- sources ----
  def _bind(self):
    path = os.path.join(self.root, SOCKET_NAME)
    try:
      os.unlink(path)
    except OSError:
      pass
    try:
      s = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
      s.bind(path)
      s.setblocking(False)
      self.sock = s
    except OSError:
      self.sock = None                   # path too long for a Unix socket, or no room: the link events are off, kernel and sysfs events go on

  def _open_kmsg(self, path):
    try:
      self.kmsg = os.open(path, os.O_RDONLY | os.O_NONBLOCK)
    except OSError as e:
      self.kmsg, self.kmsg_err = None, e.errno or -1

  def _drain_socket(self):
    for _ in range(MAX_DATAGRAMS):
      try:
        data = self.sock.recv(4096)
      except (BlockingIOError, OSError):
        return
      try:
        d = json.loads(data)
        if not isinstance(d, dict) or d.get("src") != "link" or not isinstance(d.get("bt"), int):
          raise ValueError
      except ValueError:
        self.sock_bad += 1
        continue
      self._emit_raw(json.dumps(d, separators=(",", ":")))

  def _take(self, bt):
    self.tokens = min(KMSG_BURST, self.tokens + (bt - self.tok_t) * KMSG_RATE / 1e9)
    self.tok_t = bt
    if self.tokens < 1.0:
      return False
    self.tokens -= 1.0
    return True

  def _read_kmsg(self, limit, hist=False):
    if self.kmsg is None and self.kmsg_reader is None:
      return
    for _ in range(limit):
      try:
        raw = self.kmsg_reader() if self.kmsg_reader else os.read(self.kmsg, 8192)
      except BlockingIOError:
        break
      except OSError as e:
        if e.errno == errno.EPIPE:      # the ring overwrote records we had not read
          self.kmsg_lost += 1
          self._put({"src": "usbev", "ev": "lost", "what": "kmsg ring overwrite"}, self.clock())
          continue
        break
      if not raw:
        break
      kr = parse_kmsg(raw)
      if kr is None:
        continue
      self.kmsg_lines += 1
      bt = self.clock()
      if not hist:
        lag = self.raw_clock() - kr["k_us"] * 1000
        self.koff = lag if self.koff is None else min(self.koff, lag)
      for rec in self.tracker.feed(kr, bt, hist=hist):
        if not self._take(bt):
          self.kmsg_suppressed += 1
          self.sup_pending += 1
          continue
        if self.sup_pending:
          self._put({"src": "usbev", "ev": "suppressed", "n": self.sup_pending, "what": "kernel lines"}, bt)
          self.sup_pending = 0
        self.kmsg_kept += 1
        self._put(rec, rec["bt"] if rec["bt"] is not None else bt)

  def _ident(self, name):
    """sysfs identity of the device at port path `name`: True pod, False other, None absent."""
    d = os.path.join(self.sysfs_root, name)
    try:
      def rd(f):
        try:
          with open(os.path.join(d, f)) as fh:
            return fh.read().strip()
        except OSError:
          return ""
      vid, pid = rd("idVendor"), rd("idProduct")
      if not vid:
        return None
      return bool(pod_isolation.is_pod_usb(int(vid, 16), int(pid or "0", 16), rd("manufacturer"), rd("product")))
    except ValueError:
      return None

  def _sysfs(self, bt, mono, prime=False):
    seen = set()
    try:
      names = os.listdir(self.sysfs_root)
    except OSError:
      names = []
    for name in names:
      if not DEV_RE.fullmatch(name):
        continue
      d = os.path.join(self.sysfs_root, name)

      def rd(f, d=d):
        try:
          with open(os.path.join(d, f)) as fh:
            return fh.read().strip()
        except OSError:
          return ""
      try:
        vid, pid = int(rd("idVendor") or "0", 16), int(rd("idProduct") or "0", 16)
      except ValueError:
        continue
      if not pod_isolation.is_pod_usb(vid, pid, rd("manufacturer"), rd("product")):
        if name not in self.tracker.held and self.tracker.state.get(name) is None:
          self.tracker.state[name] = "other"
        continue
      seen.add(name)
      self.tracker.note_pod(name, bt)
      if name not in self.tracker.held:
        self.tracker.state[name] = "pod"
      state = (rd("devnum"), rd("speed"), rd("power/runtime_status"), rd("power/control"), rd("authorized"))
      old = self.sys_state.get(name)
      rec = {"src": "sysfs", "port": name, "devnum": state[0], "speed": state[1], "pm": state[2], "ctl": state[3], "auth": state[4]}
      if old is None or old[0] != state:
        self._put({**rec, "ev": "dev_state", "serial": rd("serial")}, bt)
        self.sys_state[name] = (state, mono)
      elif mono - old[1] >= HEARTBEAT_S:
        self._put({**rec, "ev": "dev", "urb": rd("urbnum"), "susp_ms": rd("power/runtime_suspended_time")}, bt)
        self.sys_state[name] = (state, mono)
    for name in [n for n in self.sys_state if n not in seen]:
      self._put({"src": "sysfs", "ev": "dev_gone", "port": name}, bt)
      del self.sys_state[name]

  def _clk(self):
    """CLOCK_MONOTONIC_RAW and CLOCK_BOOTTIME read back to back (RAW, BOOTTIME, RAW): `raw` is the midpoint, `w` the bracket (ns) = the error of the pair.
    The kernel's printk time is the same free-running counter as RAW (not NTP-slewed): kernel time k (us) of a line is on the boot clock at
    `bt = k * 1000 + koff + (bt - raw)` where `koff` (= min over live lines of RAW at read - k * 1000, null before the first live line) is the reader's
    smallest lag, so the error is that lag (a few ms) plus a few ppm of the time since this pair."""
    r0 = self.raw_clock()
    bt = self.clock()
    r1 = self.raw_clock()
    return {"src": "usbev", "ev": "clk", "bt": bt, "raw": (r0 + r1) // 2, "w": r1 - r0, "koff": self.koff}

  # ---- output ----
  def _emit_raw(self, line):
    if self.file is None:
      self.held.append(line)
      if len(self.held) > MAX_HELD:
        del self.held[0]
        self.lost_held += 1
      return
    self._write(line)

  def _put(self, rec, bt):
    rec = dict(rec)
    if "bt" not in rec or rec["bt"] is None and not rec.get("hist"):
      rec["bt"] = bt
    self._emit_raw(json.dumps(rec, separators=(",", ":")))

  def _write(self, line):
    if self.full:
      self.dropped_full += 1
      return
    data = (line + "\n").encode()
    if self.file_bytes + len(data) > self.max_file:
      tail = (json.dumps({"src": "usbev", "ev": "trunc", "bt": self.clock(), "bytes": self.file_bytes}, separators=(",", ":")) + "\n").encode()
      self.file.write(tail)
      self.file.flush()
      self.full = True
      self.dropped_full += 1
      return
    self.file.write(data)
    self.file_bytes += len(data)
    self.written += 1

  def _open_for(self, seg_dir):
    if self.file is not None and self.file_dir == seg_dir:
      return
    self._close()
    if not seg_dir or not os.path.isdir(seg_dir):
      return
    try:
      self.file = open(os.path.join(seg_dir, f"usb.{len(usb_files(seg_dir))}.jsonl"), "xb")
    except OSError:
      self.file = None
      return
    self.file_dir, self.file_bytes, self.full = seg_dir, 0, False
    if self.lost_held:
      self._write(json.dumps({"src": "usbev", "ev": "lost", "what": "held before a segment was open", "n": self.lost_held, "bt": self.clock()}, separators=(",", ":")))
      self.lost_held = 0
    held, self.held = self.held, []
    self._write(json.dumps(self._clk(), separators=(",", ":")))
    for line in held:
      self._write(line)

  def _close(self):
    if self.file is not None:
      try:
        self.file.close()
      except OSError:
        pass
    self.file, self.file_dir = None, ""

  # ---- loop ----
  def step(self, seg_dir):
    """Called by podlogd about every 20 ms with the open segment directory ("" = none). Cheap when nothing happens: one non-blocking read of the
    kernel ring, one of the socket."""
    bt, mono = self.clock(), time.monotonic()
    self._open_for(seg_dir)
    if self.sock is not None:
      self._drain_socket()
    self._read_kmsg(MAX_KMSG)
    for rec in self.tracker.flush_due(bt):
      self.kmsg_kept += 1
      self._put(rec, rec["bt"] if rec["bt"] is not None else bt)
    if mono >= self.next_sysfs:
      self.next_sysfs = mono + SYSFS_PERIOD_S
      self._sysfs(bt, mono)
    if mono >= self.next_clk:
      self.next_clk = mono + CLK_PERIOD_S
      self._put(self._clk(), bt)
    self._open_for(seg_dir)             # lines produced above that arrived with the directory already known are written now
    if self.file is not None:
      self.file.flush()

  def close(self):
    self._close()
    if self.sock is not None:
      try:
        self.sock.close()
        os.unlink(os.path.join(self.root, SOCKET_NAME))
      except OSError:
        pass
    if self.kmsg is not None:
      os.close(self.kmsg)
      self.kmsg = None
