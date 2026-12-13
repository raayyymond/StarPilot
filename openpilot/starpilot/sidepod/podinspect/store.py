"""Routes, segments and one pass over a segment's log: pod messages become plain dicts, in log order."""
import contextvars
import os
import re
from collections import OrderedDict

from openpilot.common.hardware.hw import Paths
from openpilot.tools.lib.logreader import LogReader

SCHEMA_VERSION = 1
SEG_DIR = re.compile(r"^(?P<route>.+)--(?P<seg>\d+)$")
LOG_NAMES = ("rlog.zst", "rlog.bz2", "rlog", "qlog.zst", "qlog.bz2", "qlog")
CAMS = {"lf": ("left", 0), "lr": ("left", 1), "rf": ("right", 0), "rr": ("right", 1)}
KIND_NAMES = {"frame": "frameMeta", "det": "detections", "lane": "lanes", "video": "video", "imu": "imu"}
EVENT_KIND = {"podLinkState": "link", "podFrame": "frame", "podDetections": "det", "podLanes": "lane", "podImu": "imu",
              "podEncodeIdx": "video", "podTracks": "tracks"}
VIDEO_EXT = {"h265": "hevc", "h264": "h264"}


class InspectError(Exception):
  def __init__(self, code, message):
    super().__init__(message)
    self.code, self.message = code, message


def cam_name(side, cam):
  return ("l" if side == "left" else "r" if side == "right" else "?") + ("f" if cam == 0 else "r")


def log_root(root=None):
  return str(root) if root else Paths.log_root()


def _log_file(seg_dir):
  for name in LOG_NAMES:
    p = os.path.join(seg_dir, name)
    if os.path.isfile(p):
      return p
  return None


def list_routes(root):
  """{route: {segment number: directory}} of everything that looks like `<route>--<n>`."""
  routes = {}
  try:
    entries = list(os.scandir(root))
  except OSError as e:
    raise InspectError("no_root", f"cannot read log root {root}: {e.strerror}") from e
  for e in entries:
    m = SEG_DIR.match(e.name)
    if m and e.is_dir():
      routes.setdefault(m["route"], {})[int(m["seg"])] = e.path
  return routes


class Selection:
  """A route and the subset of its segments that a command works on."""

  def __init__(self, root, route, dirs, segs):
    self.root, self.route, self.dirs, self.segs = root, route, dirs, segs  # dirs: all segments of the route

  def log_path(self, seg):
    return _log_file(self.dirs[seg])

  def signature(self):
    sig = []
    for s in self.segs:
      p = self.log_path(s)
      st = os.stat(p) if p else None
      sig.append((s, st.st_mtime_ns, st.st_size) if st else (s, 0, 0))
    return (self.route, tuple(sig))


# The CLI accepts the path of a segment directory as a route spec; a network request must not (the spec is then looked up relative to
# the server's working directory): the HTTP adapter runs its requests with this switched off.
ALLOW_PATHS = contextvars.ContextVar("podinspect_allow_paths", default=True)


def select(spec, root=None):
  """`route`, `route/N`, `route/A:B` (B excluded), or (unless ALLOW_PATHS is off) the path of a route / segment directory."""
  root = log_root(root)
  spec = spec.rstrip("/")
  if ALLOW_PATHS.get() and os.path.isdir(spec):  # segment directory or a directory holding segment directories
    path = os.path.abspath(spec)
    m = SEG_DIR.match(os.path.basename(path))
    if m and _log_file(path) is not None:
      routes = list_routes(os.path.dirname(path))
      return Selection(os.path.dirname(path), m["route"], routes[m["route"]], [int(m["seg"])])
  routes = list_routes(root)
  name, _, sel = spec.partition("/")
  if name not in routes:  # also accept a segment directory name
    m = SEG_DIR.match(name)
    if m and m["route"] in routes and int(m["seg"]) in routes[m["route"]] and not sel:
      name, sel = m["route"], m["seg"]
    else:
      raise InspectError("route_not_found", f"route {name!r} not found under {root}")
  dirs = routes[name]
  have = sorted(s for s, d in dirs.items() if _log_file(d))
  try:
    if not sel:
      segs = have
    elif ":" in sel:
      a, b = sel.split(":")
      segs = [s for s in have if int(a or 0) <= s < (int(b) if b else 1 << 30)]
    else:
      segs = [s for s in have if s == int(sel)]
  except ValueError as e:
    raise InspectError("bad_spec", f"bad segment selector {sel!r}") from e
  if not segs:
    raise InspectError("no_logs", f"no log files for {spec!r} under {root}")
  return Selection(root, name, dirs, segs)


# timeFlags bit names (cereal PodFrame.timeFlags, design 5.7): one bit per term that is NOT calibrated
TIME_FLAG_NAMES = ("asymmetryUncalibrated", "sofUncalibrated", "rowTimingUncalibrated", "exposureUncertain", "videoFrameIdUnverified",
                   "imuInt1Uncalibrated", "imuGroupDelayFromDatasheet", "clockModelUnverified", "clockModelViolated")


def uncalibrated_terms(flags):
  return [n for i, n in enumerate(TIME_FLAG_NAMES) if flags >> i & 1]


# ---- parsing -------------------------------------------------------------------------------------------------

def _frame(f, t):
  return {"k": "frame", "t": t, "pod": f.pod, "side": str(f.side), "cam": f.cam, "fid": f.frameId, "flags": f.flags,
          "seq": f.seq, "sof_p": f.sofPodNs, "isp_p": f.ispPodNs, "tx_p": f.txPodNs, "conv": f.timesConverted,
          "sof": f.sofNs, "isp": f.ispNs, "tx": f.txNs, "mid": f.midExposureNs, "rx": f.rxNs, "pub": f.pubNs,
          "exp_us": f.exposureUs, "gain": round(f.gain, 3), "w": f.width, "h": f.height, "sync": str(f.syncState),
          "bound": f.syncBoundNs, "sbound": f.stampBoundNs, "tflags": f.timeFlags}


def _model(kind, f, t):
  n = len(f.detections) if kind == "det" else len(f.lines)
  return {"k": kind, "t": t, "pod": f.pod, "side": str(f.side), "cam": f.cam, "fid": f.frameId, "model": f.modelId,
          "flags": f.flags, "seq": f.seq, "sof_p": f.sofPodNs, "done_p": f.donePodNs, "tx_p": f.txPodNs,
          "conv": f.timesConverted, "mid_ok": f.midExposureValid, "sof": f.sofNs, "mid": f.midExposureNs,
          "done": f.doneNs, "tx": f.txNs, "rx": f.rxNs, "pub": f.pubNs, "sync": str(f.syncState),
          "bound": f.syncBoundNs, "sbound": f.stampBoundNs, "tflags": f.timeFlags, "n": n}


def _imu(f, t):
  ticks = list(f.sampleTicks)
  ns = list(f.sampleNs)
  return {"k": "imu", "t": t, "pod": f.pod, "side": str(f.side), "batch": f.batchSeq, "seq": f.seq, "tick_int": f.tickInt,
          "int_p": f.intPodNs, "tx_p": f.txPodNs, "conv": f.timesConverted, "int": f.intNs, "tx": f.txNs, "rx": f.rxNs,
          "pub": f.pubNs, "sync": str(f.syncState), "bound": f.syncBoundNs, "sbound": f.stampBoundNs, "tflags": f.timeFlags, "n": len(ticks),
          "tick0": ticks[0] if ticks else 0, "tick1": ticks[-1] if ticks else 0, "tick_ps": f.tickPeriodPs,
          "overruns": f.fifoOverruns, "ns0": ns[0] if ns else 0, "ns1": ns[-1] if ns else 0}


def _video(f, t):
  return {"k": "video", "t": t, "pod": f.pod, "side": str(f.side), "cam": f.cam, "fid": f.frameId, "au": f.auSeq,
          "seq": f.seq, "codec": str(f.codec), "flags": f.flags, "written": f.written, "segnum": f.segmentNum,
          "offset": f.fileOffset, "length": f.length, "w": f.width, "h": f.height, "sof_p": f.sofPodNs,
          "enc_p": f.encPodNs, "tx_p": f.txPodNs, "conv": f.timesConverted, "mid_ok": f.midExposureValid, "sof": f.sofNs,
          "mid": f.midExposureNs, "enc": f.encNs, "tx": f.txNs, "rx": f.rxNs, "written_ns": f.writtenNs,
          "sync": str(f.syncState), "bound": f.syncBoundNs, "sbound": f.stampBoundNs, "tflags": f.timeFlags, "pub": f.pubNs}


def _link(f, t):
  d = f.to_dict()
  d["k"], d["t"] = "link", t
  return d


def _tracks(f, t):
  d = f.to_dict()
  d["k"], d["t"] = "tracks", t
  return d


_PARSERS = {"podFrame": _frame, "podImu": _imu, "podEncodeIdx": _video, "podLinkState": _link, "podTracks": _tracks}


class SegmentData:
  """Rows of one segment in log order. `events` (only when kept) serves payload lookups for the frame view."""

  def __init__(self, seg, path, keep_events=False):
    self.seg, self.path, self.rows, self.events, self.n_events = seg, path, [], None, 0
    self.t_first = None
    self.t_last = None
    self.t_log_first = None
    self._payloads = None
    kept = [] if keep_events else None
    for ev in LogReader(path, only_union_types=True):
      self.n_events += 1
      t = ev.logMonoTime
      if self.t_log_first is None:
        self.t_log_first = t
      w = ev.which()
      kind = EVENT_KIND.get(w)
      if kind is None:
        continue
      f = getattr(ev, w)
      if w == "podDetections":
        row = _model("det", f, t)
      elif w == "podLanes":
        row = _model("lane", f, t)
      else:
        row = _PARSERS[w](f, t)
      self.rows.append(row)
      if self.t_first is None:
        self.t_first = t
      self.t_last = t
      if kept is not None and kind in ("det", "lane"):
        kept.append(ev)
    self.events = kept

  def payload(self, kind, pod, cam, fid):
    """The detection / lane list of one frame, from the kept events."""
    if self.events is None:
      return None
    if self._payloads is None:
      self._payloads = {}
      for ev in self.events:
        w = ev.which()
        f = getattr(ev, w)
        self._payloads[("det" if w == "podDetections" else "lane", f.pod, f.cam, f.frameId)] = ev
    ev = self._payloads.get((kind, pod, cam, fid))
    if ev is None:
      return None
    if kind == "det":
      return [{"score": round(d.score, 4), "cls": str(d.cls), "kp": list(zip(d.kpX, d.kpY, d.kpVisibility))}
              for d in ev.podDetections.detections]
    return [{"kind": str(ln.kind), "score": round(ln.score, 4), "xs": list(ln.xs), "ys": list(ln.ys)}
            for ln in ev.podLanes.lines]


_CACHE = OrderedDict()  # (path, mtime_ns, size) -> SegmentData; small on purpose, a segment of rows is some MB
CACHE_SIZE = 3


def load_segment(sel, seg, keep_events=False):
  path = sel.log_path(seg)
  if path is None:
    raise InspectError("no_logs", f"segment {seg} has no log")
  st = os.stat(path)
  key = (path, st.st_mtime_ns, st.st_size)
  data = _CACHE.get(key)
  if data is None or (keep_events and data.events is None):
    data = SegmentData(seg, path, keep_events)
    _CACHE[key] = data
    while len(_CACHE) > CACHE_SIZE:
      _CACHE.popitem(last=False)
  _CACHE.move_to_end(key)
  return data


_T0 = {}


def route_t0(sel):
  """Route time zero: the first event of the route's first segment (comma CLOCK_BOOTTIME ns)."""
  first = min(s for s, d in sel.dirs.items() if _log_file(d))
  p = _log_file(sel.dirs[first])
  st = os.stat(p)
  key = (p, st.st_mtime_ns, st.st_size)
  if key not in _T0:
    for ev in LogReader(p, only_union_types=True):
      _T0[key] = ev.logMonoTime
      break
    else:
      _T0[key] = 0
  return _T0[key]


def video_path(sel, segnum, side, cam, codec):
  d = sel.dirs.get(segnum)
  return os.path.join(d, f"pod_{cam_name(side, cam)}.{VIDEO_EXT.get(codec, 'hevc')}") if d else None
