"""Kernel USB lines for the pod recording: parse a /dev/kmsg record, name the event, and keep only the lines of the pods' devices.

Pure functions and one small state machine (no I/O), so the PC tests can feed real kernel lines. The kernel log is shared with every other USB device
of the comma (the modem, the panda); a line is kept when its port belongs to a pod or when it is not yet known whose port it is:

  * a port is a POD's from the line that identifies the device (`New USB device found, idVendor=2207, idProduct=0020`, a pod `Product:` /
    `Manufacturer:` string, or a serial that podlogd knows) until another device is enumerated on it; it stays the pod's across a disconnect, so
    the failed re-enumerations that follow a loss are kept;
  * a port is OTHER (the modem, the panda) after a non-pod identity line; its lines are dropped;
  * the lines of a new enumeration are held for HOLD_NS until the identity line arrives; a port that never identifies (an enumeration that fails
    before the descriptors are read: exactly what a bad cable does) is released as `unknown` and kept;
  * a line without a port (xhci, dwc3, hub) is kept as `host` only when it reports a problem.
"""
import re

from openpilot.common import pod_isolation

HOLD_NS = 1_000_000_000
HUB_KEEP_NS = 600_000_000_000     # a hub upstream of a pod stays "ours" this long after the pod was last seen (its failure is what makes the pod vanish)
PORT_FAIL = re.compile(r"unable to enumerate|connect-debounce failed|[Cc]annot enable|cannot reset|disabled by hub|over-?current", re.I)   # a port that never got as far as a device
HUBSELF_RE = re.compile(r"hub (\d+-\d+(?:\.\d+)*):\d+\.\d+: (.*)", re.S)
# host-level lines that name no device: the controllers and the ROOT hub / root-hub ports. Interface drivers (`usbhid 1-1.4:1.0`), other hubs and any
# line with a device path are another device's and are never kept unless the port is a pod's.
HOST_RE = re.compile(r"(?:xhci\S*|dwc3\S*|msm-dwc3|ehci\S*|ohci\S*) \S+: |hub \d+-0:\d+\.\d+: |usb usb\d+: ")
TEXT_MAX = 160
HOST_ERR = re.compile(r"error|fail|timeout|timed out|died|warn|over-?current|reset|disabled|babble|cannot|unable|TRB|halt|dead|unresponsive|stall|resume|suspend", re.I)

KMSG_RE = re.compile(r"(\d+),(\d+),(\d+),([^;]*);(.*)", re.S)
# `usb 1-1.2: text`, `usb usb1-port1: text`, `usb 1-1-port2: text`, `hub 1-1:1.0: text` (the hub's own lines name the port in the text)
DEV_RE = re.compile(r"usb (\d+-\d+(?:\.\d+)*): (.*)", re.S)
ROOTPORT_RE = re.compile(r"usb usb(\d+)-port(\d+): (.*)", re.S)
HUBPORT_RE = re.compile(r"usb (\d+-\d+(?:\.\d+)*)-port(\d+): (.*)", re.S)
HUB_RE = re.compile(r"hub (\d+-\d+(?:\.\d+)*):\d+\.\d+: (.*)", re.S)
HUB_PORT_TEXT = re.compile(r"on port (\d+)|port (\d+)")

# (regex, event, severity): first match wins
RULES = [
  (re.compile(r"new (\S+) USB device number (\d+) using (\S+)"), "enum_start", "info"),
  (re.compile(r"New USB device found, idVendor=([0-9a-fA-F]{4}), idProduct=([0-9a-fA-F]{4})"), "identity", "info"),
  (re.compile(r"New USB device strings"), "identity", "info"),
  (re.compile(r"(Product|Manufacturer|SerialNumber): (.*)"), "string", "info"),
  (re.compile(r"USB disconnect, device number (\d+)"), "disconnect", "warn"),
  (re.compile(r"reset (\S+) USB device number (\d+) using"), "reset", "warn"),
  (re.compile(r"over-?current", re.I), "overcurrent", "error"),
  (re.compile(r"device-initiated U[12]|LPM"), "power", "info"),    # benign "Disable of device-initiated U1 failed."
  (re.compile(r"connect-debounce failed|unable to enumerate USB device|Cannot enable|cannot reset|cannot enable|disabled by hub|device not accepting address|"
              r"Device not responding to setup|device descriptor read|unable to read config|can't set config|config index \d+ descriptor|Not enough bandwidth|"
              r"babble|hub_ext_port_status failed|port reset|error -\d+|failed|timed out|timeout", re.I), "error", "error"),
  (re.compile(r"U[12] failed|LPM|autosuspend|suspend|resume|power", re.I), "power", "info"),
  (re.compile(r"usbfs:"), "usbfs", "info"),
]
ERRNO_RE = re.compile(r"error (-?\d+)")


def parse_kmsg(raw):
  """`/dev/kmsg` record `pri,seq,ts_us,flags;text` (continuation lines start with a space and are cut) -> dict or None."""
  if isinstance(raw, bytes):
    raw = raw.decode("utf-8", "replace")
  m = KMSG_RE.match(raw)
  if not m:
    return None
  pri, seq, ts, _flags, text = m.groups()
  return {"level": int(pri) & 7, "seq": int(seq), "k_us": int(ts), "text": text.split("\n", 1)[0].rstrip()}


def port_of(text):
  """-> (device path or None, message text). `usb usb1-port1` is the device `1-1`, `usb 1-1-port2` the device `1-1.2`; a hub line that names a port
  is that port's device (`hub 1-0:1.0: unable to enumerate USB device on port 1` -> `1-1`)."""
  m = DEV_RE.fullmatch(text)
  if m:
    return m.group(1), m.group(2)
  m = ROOTPORT_RE.fullmatch(text)
  if m:
    return f"{m.group(1)}-{m.group(2)}", m.group(3)
  m = HUBPORT_RE.fullmatch(text)
  if m:
    return f"{m.group(1)}.{m.group(2)}", m.group(3)
  m = HUB_RE.fullmatch(text)
  if m:
    pm = HUB_PORT_TEXT.search(m.group(2))
    if pm:
      n = pm.group(1) or pm.group(2)
      hub = m.group(1)
      bus, _, rest = hub.partition("-")
      return (f"{bus}-{n}" if rest == "0" else f"{hub}.{n}"), m.group(2)
  return None, text


def classify(msg):
  """-> (event, severity, extra fields) of one message text (the part after the device prefix)."""
  for rx, ev, sev in RULES:
    m = rx.search(msg)
    if m:
      extra = {}
      e = ERRNO_RE.search(msg)
      if e:
        extra["err"] = int(e.group(1))
      if ev == "enum_start":
        extra.update(speed=m.group(1), num=int(m.group(2)))
      elif ev == "identity" and m.re.groups >= 2:
        extra.update(vid=m.group(1).lower(), pid=m.group(2).lower())
      elif ev == "string":
        extra.update(key=m.group(1), val=m.group(2).strip())
      elif ev in ("disconnect", "reset"):
        extra.update(num=int(m.group(m.re.groups)))
      return ev, sev, extra
  return "other", "info", {}


class PortTracker:
  """Whose port a kernel line is on (see the module doc). `feed` returns the records that are ready; `flush_due` the held ones whose time ran out."""

  def __init__(self, known_serials=lambda: (), resolver=lambda path: None):
    # resolver(path) -> True (a pod's device is there now), False (another device), None (nothing there / unknown): the sysfs view. This kernel prints
    # no `New USB device found` / `Product:` lines (checked on the comma), so the kernel log alone cannot tell whose port a line is on.
    self.resolver = resolver
    self.state = {}          # device path -> "pod" | "other"
    self.held = {}           # device path -> [first_bt, [records]]
    self.hubs = {}           # device path of a hub upstream of a pod -> bt it was last on a pod's path
    self.known_serials = known_serials

  def _pod_string(self, key, val):
    if key in ("Product", "Manufacturer"):
      return pod_isolation.is_pod_usb(0, 0, manufacturer=val if key == "Manufacturer" else "", product=val if key == "Product" else "")
    return val in self.known_serials() and pod_isolation.is_pod_serial(val)

  @staticmethod
  def ancestors(path):
    """`1-1.2.3` -> ['1-1.2', '1-1']: the hub devices a pod at that port hangs behind (a pod on a root port has none; the root hub is a host line)."""
    bus, _, rest = path.partition("-")
    parts = rest.split(".")
    return [f"{bus}-{'.'.join(parts[:i])}" for i in range(len(parts) - 1, 0, -1)]

  def note_pod(self, path, bt):
    """The pod is (or was just) at `path`: its upstream hubs are on a pod's path for HUB_KEEP_NS from now."""
    for h in self.ancestors(path):
      self.hubs[h] = bt

  def is_hub(self, path, bt):
    t = self.hubs.get(path)
    if t is None:
      return False
    if bt - t > HUB_KEEP_NS:
      del self.hubs[path]
      return False
    return True

  def _release(self, path, dev):
    h = self.held.pop(path, None)
    out = []
    for r in (h[1] if h else []):
      if dev != "pod" and (r.get("hist") or r["ev"] in ("string", "identity")):
        continue                       # another device's identity and anything from the history of an unresolved port is not the pod folder's business
      r["dev"] = dev
      out.append(r)
    return out

  def feed(self, kr, bt, hist=False):
    """kr: parse_kmsg dict; bt: CLOCK_BOOTTIME ns at the read. -> list of records to write."""
    path, msg = port_of(kr["text"])
    hubself = None
    if path is None:
      m = HUBSELF_RE.fullmatch(kr["text"])      # a hub's own line (no port named): kept when that hub is upstream of a pod
      if m and self.is_hub(m.group(1), bt):
        hubself, msg = m.group(1), m.group(2)
    elif self.is_hub(path, bt):
      hubself = path
    ev, sev, extra = classify(msg)
    rec = {"src": "kern", "bt": None if hist else bt, "k": kr["k_us"], "q": kr["seq"], "ev": ev, "sev": sev, "txt": msg[:TEXT_MAX], **extra}
    if hist:
      rec["hist"] = 1
    if hubself is not None:
      if ev in ("string", "identity") or (ev == "other" and not HOST_ERR.search(msg)):
        return []
      rec.update(dev="hub", port=hubself)
      return [rec]
    if path is None:
      if hist:
        return []                                      # boot-time probe chatter of the host controller
      if HOST_RE.match(kr["text"]) and HOST_ERR.search(msg):
        rec["dev"] = "host"
        return [rec]
      return []
    rec["port"] = path
    out = []
    if ev == "enum_start":
      out += self._release(path, "unknown")           # the previous enumeration never identified itself
      self.state.pop(path, None)
      self.held[path] = [bt, [rec]]
      return out
    st = self.state.get(path)
    ident = None                                       # True pod, False other, None unknown
    if ev == "identity" and "vid" in rec:
      ident = pod_isolation.is_pod_usb(int(rec["vid"], 16), int(rec["pid"], 16))
    elif ev == "string":
      ident = True if self._pod_string(rec["key"], rec["val"]) else None
    if st == "pod" or (st is None and ident is True):
      if ident is False:
        self.state[path] = "other"
        return out
      self.state[path] = "pod"
      self.note_pod(path, bt)
      out += self._release(path, "pod")
      rec["dev"] = "pod"
      out.append(rec)
      return out
    if st == "other":
      if ident is True:
        self.state[path] = "pod"
        self.note_pod(path, bt)
        rec["dev"] = "pod"
        return [rec]
      return out
    # unknown port
    if ident is False:
      self.state[path] = "other"
      self.held.pop(path, None)
      return out
    if path not in self.held and not PORT_FAIL.search(msg):
      return out             # no enumeration seen and not a port-level failure: a device we know nothing about is not the pod folder's business
    h = self.held.setdefault(path, [bt, []])
    h[1].append(rec)
    v = self.resolver(path)
    if v is True:
      self.state[path] = "pod"
      self.note_pod(path, bt)
      return out + self._release(path, "pod")
    if v is False:
      self.state[path] = "other"
      self.held.pop(path, None)
    return out

  def flush_due(self, bt):
    out = []
    for path in [p for p, h in self.held.items() if bt - h[0] >= HOLD_NS]:
      v = self.resolver(path)
      if v is False:
        self.state[path] = "other"
        self.held.pop(path, None)
        continue
      if v is True:
        self.state[path] = "pod"
        self.note_pod(path, bt)
      out += self._release(path, "pod" if v else "unknown")
    return out
