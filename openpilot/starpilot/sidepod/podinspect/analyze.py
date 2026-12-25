"""One streaming pass over a route's pod messages: loss accounting (design 3.5), latency stages and jitter (5.5),
presence, link-state series and the raw up-samples the offline clock refit (5.3) needs.

Segments are read one at a time and dropped; only compact accumulators stay (arrays of latencies, event lists).
"""
import bisect
from array import array
from collections import OrderedDict, defaultdict

import numpy as np

from openpilot.starpilot.sidepod.podinspect.store import KIND_NAMES, cam_name, load_segment, positions_in, route_t0

BIN_NS = 500_000_000            # 5.3: bins of 0.5 s
GRACE_NS = 250_000_000          # frames this close to the end of the data may still lack their DET / LANE
PRESENCE_GAP_S = {"frame": 0.25, "det": 0.25, "lane": 0.25, "video": 0.25, "imu": 0.1}
SYNC_SENTINEL = (1 << 64) - 1   # boundNs of a pod that has no clock model yet (UINT64_MAX): not a bound
FAULT_NAMES = ("cam0", "cam1", "isp", "encoder", "npu", "imu", "overtemp", "mem_low", "watchdog", "clock_adj")   # pl_fault_bits, bit 0 .. 9


def fault_names(bits):
  """names of the set fault bits (link/podlink.h pl_fault_bits); a bit this tool does not know is written bitN"""
  return [FAULT_NAMES[i] if i < len(FAULT_NAMES) else f"bit{i}" for i in range(bits.bit_length()) if bits >> i & 1]


CONVERTED = ("locked", "holdover")   # sync states whose bound means something and whose messages carry comma-clock times
RESOLVE_NS = 5_000_000_000      # a frame older than this (log time) without its DET / LANE part is missing for good
SEVERITY = {"sync_never_locked": "error", "frame_id_gap": "error", "missing_detections": "error", "missing_lanes": "error", "au_seq_gap": "error",
            "batch_seq_gap": "error", "tick_discontinuity": "error", "rt_seq_gap": "error", "crc_errors": "error",
            "pod_disconnect": "error", "stream_stale": "error", "fault": "error", "sync_lost": "error",
            "pod_overtemp_protection": "warn", "pod_temp_near_limit": "warn", "sync_holdover": "warn", "sync_step": "warn", "video_not_written": "warn", "writer_dropped": "warn",
            "video_before_keyframe": "warn", "video_never_written": "warn", "video_start_late": "warn", "video_end_late": "warn",
            "video_before_start_inside": "warn", "resyncs": "warn", "times_not_converted": "warn", "recovery": "warn"}
# Units a camera received but did not write because its recording had not started (preStart: not a loss) are expected only in two windows of
# a route. Anything outside them is a hole that "before start" would otherwise hide: no grant for the whole drive, the first file open failing,
# a segment folder that never appears, a pod that never sends a key frame (a camera that records nothing shows lost = 0). The window lengths:
#  start: a camera's first written unit may come at most this long after its first received unit: 3.0 s = 2.0 s for the grant (podlinkd looks every
#         0.2 s while it is missing, kGrantWaitGapNs, and podlogd starts after podlinkd and touches the grant on its first pass; 2.0 s with
#         start-up margin) + 1.0 s for one key interval (the pod's default video_gop 20 at 20 frames/s: the key frame the file opens on; the
#         pod is asked for one at the route start). A longer configured gop is not known to the inspector.
#  end:   units after the camera's last written unit are the route's tail; podlinkd follows the route at 2 Hz (0.5 s) and podlogd keeps logging
#         for DRIVE_END_GRACE_S = 1.5 s after the route is gone, so no tail unit is logged later than 2.0 s after the last written one.
VIDEO_START_WINDOW_S = 3.0
VIDEO_END_WINDOW_S = 2.0
LOSS_DELTAS = {"rtSeqGaps": "rt_seq_gap", "crcErrors": "crc_errors", "resyncs": "resyncs", "writerDropped": "writer_dropped",
               "videoBeforeKeyframe": "video_before_keyframe"}
# Pod chip temperature (health.cpuTempC) and its over-temperature protection (health.throttleLevel 0..3). THE one place for the numbers:
# the protection steps in at the three limits below (deg C); a pod within NEAR_MARGIN_C of the first one is reported.
PROTECTION_LIMITS_C = (95.0, 100.0, 105.0)
NEAR_MARGIN_C = 10.0
TEMP_BINS = 120                 # points of the temperature course (for the page's plot)
STALE_GRACE_NS = 2_000_000_000  # a stream is not stale in the first 2 s after the link came up / the mode became active
ROW_CAP_NS = 2_000_000_000      # a link-state row stands for at most this long (the same cap as the state shares)
HEALTH_STALE_NS = 12_000_000_000   # a health reading older than this (row log time - health.rxNs, both CLOCK_BOOTTIME of the comma) is no reading;
                                # the pod sends one per second, one per 5 s in low power
NO_RX = (0, (1 << 64) - 1)       # rxNs without a value (the link program's arrival clock call failed; earlier builds: the map refused the stamp)

MAP_COUNTERS = ("mapReadingsDropped", "mapConvertRefused", "rxStampMissing", "mapArrivalConversions", "mapUnconverted")   # sync counters of the receive-time fix


def rx_valid(rx):
  """True when a receive time (rxNs) holds a value: not 0 and not the UINT64_MAX "no value" marker. The ONE place that decides it."""
  return rx is not None and rx not in NO_RX
T_NONE, T_OK, T_DISC = 0, 1, 2  # row kind: connected without a reading / with a reading / pod not connected


def temp_reading(health, age_ns=0):
  """THE no-reading rule. A row has NO reading when its health block has `valid` false, or a temperature of exactly 0 (the pod sends 0 when
  it cannot read its sensor; the first rows of a session are not valid), or the reading is older than HEALTH_STALE_NS (`age_ns`: the link
  program keeps the last health valid until a disconnect, so a pod that stops sending health would show its last value forever).
  No reading is never 0 C and never in the minimum / median / maximum. Seconds are counted on the row's log time (a row stands for the gap
  to the next row, at most ROW_CAP_NS); between two readings the last reading is held (up to the stale limit: low power sends one per 5 s).
  -> the temperature in deg C, or None."""
  t = health.get("cpuTempC") or 0
  return float(t) if health.get("valid") and t != 0 and age_ns <= HEALTH_STALE_NS else None


STAGES = ("capture", "ml_det", "ml_lane", "ml_link_det", "ml_link_lane", "encode", "video_link", "publish", "link", "total")


def counter_delta(prev, v, baseline):
  """Increase of a pod counter between two readings. The first reading of a session is an increase from zero unless it is the first
  reading of the data (`baseline`: part of it happened before the route); a smaller value is a reset (the pod restarted): the new value
  is the increase since then."""
  if prev is None:
    return 0 if baseline else v
  return v - prev if v >= prev else v


class Stream:
  def __init__(self, kind, pod, cam, side):
    self.kind, self.pod, self.cam, self.side = kind, pod, cam, side
    self.positions = None           # the recording's camera positions (store.positions)
    self.count = self.unconverted = self.bytes = self.keyframes = self.flagged = 0
    self.t_first = self.t_last = None
    self.lost = defaultdict(int)
    self.before_start = 0           # video: units not written because the camera had not started recording yet (preStart); not a loss
    self.n_written = 0              # video: units in a file
    self.t_written_first = self.t_written_last = None   # video: log times of the first / last written unit
    self.pre_t, self.pre_seg = array("q"), array("i")   # video: log time and segment of every preStart unit (judged against the windows at the end)
    self.pre_head = self.pre_tail = self.pre_mid = 0    # video: preStart units before the first / after the last / between written units
    self.pre_head_s = self.pre_tail_s = 0.0             # ... and the time they span, back from the first / on from the last written unit
    self.first_unconv_t = self.first_unconv_seg = None  # the first unconverted message after the pod's first lock (time of the finding)
    self.lat = defaultdict(lambda: array("d"))
    self.sof_d, self.rx_d = array("d"), array("d")
    self.tot_t, self.jit_t = array("d"), array("d")   # times of the total-latency samples / of the arrival differences
    self.presence = []
    self.sync_counts = defaultdict(int)
    self.last_id = self.last_sof = self.last_rx = None
    self.epoch = 0
    self.dt = None   # imu: ticks per sample
    self.last_tick = None
    self.unconverted_prelock = 0   # of `unconverted`: before the pod's first lock (expected, reported as information)
    self.replaced = self.counter = self.missing_raw = 0   # model streams: missing frames the pod's mlReplaced counter explains (book_replaced)
    self.tflag_counts = defaultdict(int)   # timeFlags bit index -> messages of this stream with the bit set (every stamped kind)

  @property
  def name(self):
    return f"{cam_name(self.side, self.cam, self.positions)}" if self.cam >= 0 else f"pod{self.pod}"

  def seen(self, r, t, rx, sof_p, kind, t_pres=None):
    # t_pres: the time presence, first / last time and arrival gaps are kept in, when it is not the log time. An IMU batch held by podlinkd for the IMU
    # clock is logged when it is published (up to ~1.4 s after it arrived): its receive time (rxNs, the same clock) is when the stream was really there.
    self.count += 1
    if t_pres is not None:
      t = t_pres
    if self.t_first is None:
      self.t_first = t
    gap = PRESENCE_GAP_S[kind] * 1e9
    if self.presence and t - self.presence[-1][1] <= gap:
      self.presence[-1][1] = t
    else:
      self.presence.append([t, t])
    if self.last_sof is not None:
      self.sof_d.append(sof_p - self.last_sof)
      if rx_valid(rx) and rx_valid(self.last_rx):
        self.rx_d.append(rx - self.last_rx)
      self.jit_t.append(t)
    self.last_sof, self.last_rx, self.t_last = sof_p, rx, t
    self.sync_counts[r["sync"]] += 1
    tf = r.get("tflags", 0)
    for i in range(tf.bit_length()):
      if tf >> i & 1:
        self.tflag_counts[i] += 1

  def stage(self, name, ns, t):
    self.lat[name].append(ns)
    if name == "total":
      self.tot_t.append(t)


class Pod:
  def __init__(self, slot):
    self.slot = slot
    self.side = "unassigned"
    self.info = {}
    self.series = []          # (t, state, offset, drift_ppb, tref, bound, sigma, session_index)
    self.shares = defaultdict(float)
    self.states = []          # [state, t0, t1]
    self.sessions = []        # session ids in order of appearance
    self.cameras = []
    self.loss_prev = {}
    self.loss_total = defaultdict(int)
    self.bins = {}            # bin -> [max up-sample (ns, detrended to the bin centre), n, session index]; from the receive stamps (BOOTTIME)
    self.rbins = {}           # the same from the estimator's own recorded bins (link clock = the clock of the live estimate); preferred when present
    self.replaced = defaultdict(int)   # (cam, model 0 detector / 1 lane) -> frames the pod replaced by design (health.mlReplaced, summed over sessions)
    self.repl_prev = {}       # counter index -> last value of this session
    self.repl_baseline = False   # the first health of the data is a baseline (the counter's earlier part is not this route's)
    self.tt, self.tc, self.tl, self.tk = array("q"), array("f"), array("b"), array("b")   # temperature rows: time, deg C, level, kind
    self.level = None         # last protection level of a valid health block
    self.max_level = 0
    self.level_changes = []   # (t, from, to); the first valid level is a change only when it is above 0 (from None)
    self.near_seen = False
    self.health_tok, self.health_tok_t = None, 0   # (rxNs, uptimeS) of the last health message and the row time it first appeared
    self.n_readings = 0       # distinct health messages with a reading (the link-state message repeats each one)
    self.last_row = None
    self.connected = None
    self.disc_since = None
    self.holdover_since = None
    self.fault_bits = 0
    self.fault_since = None
    self.recovery = None
    self.stale = {}           # (kind, cam) -> (since, never_started)
    self.up_t = None          # log time the link last came up / the pod last became active (start-up grace of stream_stale)
    self.link_ups = 0
    self.max_bound = 0        # over rows whose state is locked / holdover and whose bound is not the sentinel
    self.first_lock = None    # log time of the first link-state row with sync state locked
    self.session_locked = False   # the current pod session has had a locked row (A4 counts a not-locked row only after that)
    self.rows_connected = 0   # link-state rows while connected
    self.rows_after_lock = 0  # ... of which at or after the first lock of their pod session (the lock row itself included)
    self.rows_unconverted = 0 # link-state rows after the session's first lock that are not locked / holdover or have the sentinel bound (a loss of lock inside a session counts; the re-lock after a link-up or a pod restart does not: A2 bounds that)
    self.map_counts = {}      # the link program's receive-time / clock-map counters (cumulative, newest value), present only in newer recordings


class Analysis:
  def __init__(self, sel):
    self.sel = sel
    self.positions = {}                   # (side, wire camera) -> "f" | "r", from the link rows (store.positions_in)
    self.t0 = route_t0(sel)
    self.pods = {}
    self.streams = OrderedDict()
    self.events = []
    self.seg_info = {}        # seg -> {"t_first", "t_last", "messages"}
    self.fr = defaultdict(OrderedDict)    # (pod, cam) -> {(epoch, fid): (isp, conv)}
    self.queues = {}                      # (pod, cam) -> FrameQueue: frames not yet checked for their DET / LANE part
    self.runs = {}                        # (kind, pod, cam) -> the open run of missing frames [t, seg, n, first frame id]
    self.det_seen = defaultdict(set)      # (kind, pod, cam) -> {(epoch, fid)} of parts whose frame is not resolved yet
    self.t_end = 0
    self.n_rows = 0
    links = []
    for seg in sel.segs:
      data = load_segment(sel, seg)
      self.seg_info[seg] = {"t_first": data.t_first, "t_last": data.t_last, "messages": len(data.rows), "events": data.n_events}
      for r in data.rows:
        getattr(self, "_" + r["k"])(r, seg)
      self.n_rows += len(data.rows)
      links += [r for r in data.rows if r["k"] == "link"]
      if data.t_last:
        self.t_end = max(self.t_end, data.t_last)
    self.positions = positions_in(links)
    for s in self.streams.values():
      s.positions = self.positions
    self._finalize()

  # ---- helpers ----------------------------------------------------------------------------------------------
  def rel(self, t):
    return round((t - self.t0) / 1e9, 6)

  def pod(self, slot):
    if slot not in self.pods:
      self.pods[slot] = Pod(slot)
    return self.pods[slot]

  def stream(self, kind, pod, cam, side):
    key = (kind, pod, cam)
    if key not in self.streams:
      self.streams[key] = Stream(kind, pod, cam, side)
    return self.streams[key]

  def event(self, code, pod, cam, seg, t, n=1, **detail):
    self.events.append({"code": code, "severity": SEVERITY[code], "pod": pod, "cam": cam, "seg": seg, "t": t, "n": n, **detail})

  def _up_sample(self, r):
    """One-sided bound on pod-minus-comma offset: u = t_tx(pod) - t_rx(comma) <= theta (5.3). Binned, detrended."""
    p = self.pod(r["pod"])
    if not rx_valid(r["rx"]) or not r["tx_p"] or not p.series:
      return
    b = p.series[-1][3] * 1e-9
    k = r["rx"] // BIN_NS
    u = r["tx_p"] - r["rx"] - b * (r["rx"] - (k * BIN_NS + BIN_NS // 2))
    cur = p.bins.get(k)
    if cur is None:
      p.bins[k] = [u, 1, len(p.sessions) - 1]
    else:
      cur[0] = max(cur[0], u)
      cur[1] += 1

  def _rbins(self, p, sync):
    b = sync.get("driftPpb", 0.0) * 1e-9
    for e in sync.get("bins", []):
      if not e.get("hasUp") or not e.get("upRxNs"):
        continue
      tu, k = e["upRxNs"], e["upRxNs"] // BIN_NS
      u = e["upMaxNs"] - b * (tu - (k * BIN_NS + BIN_NS // 2))
      cur = p.rbins.get(k)
      if cur is None:
        p.rbins[k] = [u, max(1, e.get("upCount", 1)), len(p.sessions) - 1]
      else:
        cur[0] = max(cur[0], u)
        cur[1] += max(1, e.get("upCount", 1))

  def _unconverted(self, s, r, seg=None):
    s.unconverted += 1
    first = self.pod(r["pod"]).first_lock
    # "before the first lock" is a message of a pod that has no clock model: its OWN sync state says so (not locked / holdover) and it
    # was received before the pod's first lock. A message that carries a locked state is never pre-lock, whatever the order of the rows in the
    # file (podlog writes the first IMU rows before the first link-state row) and whatever its time.
    if r.get("sync", "init") not in CONVERTED and (first is None or r["t"] < first):
      s.unconverted_prelock += 1
    elif s.first_unconv_t is None:
      s.first_unconv_t, s.first_unconv_seg = r["t"], seg

  def _epoch_check(self, s, ident, seg, t, code):
    """Advance the id of a stream; returns the number of ids lost (a decrease is a restart: new epoch, nothing lost)."""
    lost = 0
    if s.last_id is not None:
      if ident <= s.last_id:
        s.epoch += 1
      elif ident > s.last_id + 1:
        lost = ident - s.last_id - 1
        s.lost[code] += lost
        self.event(code, s.pod, s.cam, seg, t, lost, after=s.last_id)
    s.last_id = ident
    return lost

  # ---- message handlers -------------------------------------------------------------------------------------
  def _frame(self, r, seg):
    s = self.stream("frame", r["pod"], r["cam"], r["side"])
    p = self.pod(r["pod"])
    if p.side == "unassigned":
      p.side = r["side"]
    s.seen(r, r["t"], r["rx"], r["sof_p"], "frame")
    s.flagged += r["flags"] & 1
    self._epoch_check(s, r["fid"], seg, r["t"], "frame_id_gap")
    key = (s.epoch, r["fid"])
    q = self.queues.get((r["pod"], r["cam"]))
    if q is None:
      q = self.queues[(r["pod"], r["cam"])] = FrameQueue()
    q.add(s.epoch, r["fid"], r["t"], seg)
    self._resolve(r["pod"], r["cam"], r["t"] - RESOLVE_NS)
    fr = self.fr[(r["pod"], r["cam"])]
    fr[key] = (r["isp"], r["conv"])
    if len(fr) > 600:
      fr.popitem(last=False)
    if r["conv"]:
      s.stage("capture", r["isp"] - r["mid"], r["t"])
      if rx_valid(r["rx"]):
        s.stage("link", r["rx"] - r["tx"], r["t"])
        s.stage("publish", r["pub"] - r["rx"], r["t"])
      s.stage("total", r["pub"] - r["mid"], r["t"])
    else:
      self._unconverted(s, r, seg)
    self._up_sample(r)

  def _model(self, r, seg, kind):
    s = self.stream(kind, r["pod"], r["cam"], r["side"])
    s.seen(r, r["t"], r["rx"], r["sof_p"], kind)
    fs = self.streams.get(("frame", r["pod"], r["cam"]))
    key = (fs.epoch if fs else 0, r["fid"])
    self.det_seen[(kind, r["pod"], r["cam"])].add(key)
    if not r["conv"]:
      self._unconverted(s, r, seg)
      return
    fr = self.fr[(r["pod"], r["cam"])].get(key)
    if fr and fr[1]:
      s.stage("ml_" + kind, r["done"] - fr[0], r["t"])
    if rx_valid(r["rx"]):
      s.stage("ml_link_" + kind, r["rx"] - r["done"], r["t"])
      s.stage("link", r["rx"] - r["tx"], r["t"])
      s.stage("publish", r["pub"] - r["rx"], r["t"])
    if r["mid_ok"]:
      s.stage("total", r["pub"] - r["mid"], r["t"])

  def _det(self, r, seg):
    self._model(r, seg, "det")

  def _lane(self, r, seg):
    self._model(r, seg, "lane")

  def _video(self, r, seg):
    s = self.stream("video", r["pod"], r["cam"], r["side"])
    s.seen(r, r["t"], r["rx"], r["sof_p"], "video")
    self._epoch_check(s, r["au"], seg, r["t"], "au_seq_gap")
    if r["written"]:
      s.bytes += r["length"]
      s.n_written += 1
      if s.t_written_first is None:
        s.t_written_first = r["t"]
      s.t_written_last = r["t"]
    elif r.get("pre"):
      s.before_start += 1          # the camera's recording had not started (no segment, no grant yet, before its first keyframe): judged in _book_video
      s.pre_t.append(r["t"])
      s.pre_seg.append(seg)
    else:
      s.lost["not_written"] += 1
      self.event("video_not_written", r["pod"], r["cam"], seg, r["t"], 1, frame_id=r["fid"])
    s.keyframes += r["flags"] & 1
    if not r["conv"]:
      self._unconverted(s, r, seg)
      return
    fs = self.streams.get(("frame", r["pod"], r["cam"]))
    fr = self.fr[(r["pod"], r["cam"])].get((fs.epoch if fs else 0, r["fid"]))
    if fr and fr[1]:
      s.stage("encode", r["enc"] - fr[0], r["t"])
    if rx_valid(r["rx"]):
      s.stage("video_link", r["rx"] - r["enc"], r["t"])
      s.stage("link", r["rx"] - r["tx"], r["t"])
      s.stage("publish", r["pub"] - r["rx"], r["t"])
    if r["mid_ok"]:
      s.stage("total", r["pub"] - r["mid"], r["t"])

  def _imu(self, r, seg):
    s = self.stream("imu", r["pod"], -1, r["side"])
    s.seen(r, r["t"], r["rx"], r["int_p"], "imu", r["rx"] if rx_valid(r["rx"]) else None)
    if r["n"] > 1:
      s.dt = (r["tick1"] - r["tick0"]) / (r["n"] - 1)
    if s.last_id is not None and r["batch"] == s.last_id + 1 and s.dt and s.last_tick is not None:
      jump = (r["tick0"] - s.last_tick) % (1 << 32)
      if abs(jump - s.dt) > 0.5 * s.dt:
        s.lost["tick_discontinuity"] += 1
        self.event("tick_discontinuity", r["pod"], -1, seg, r["t"], 1, ticks=jump, expected=round(s.dt, 1))
    self._epoch_check(s, r["batch"], seg, r["t"], "batch_seq_gap")
    s.last_tick = r["tick1"]
    if r["conv"]:
      if rx_valid(r["rx"]):
        s.stage("link", r["rx"] - r["tx"], r["t"])
        s.stage("publish", r["pub"] - r["rx"], r["t"])
      s.stage("total", r["pub"] - r["ns1"], r["t"])
    else:
      self._unconverted(s, r, seg)
    self._up_sample(r)

  def _tracks(self, r, seg):
    pass

  def _link(self, r, seg):
    t = r["t"]
    for q in r.get("pods", []):
      p = self.pod(q.get("slot", 0))
      sync, loss = q.get("sync", {}), q.get("loss", {})
      if q.get("side", "unassigned") != "unassigned":
        p.side = q["side"]
      info = {k: q.get(k) for k in ("serial", "name", "swVersion", "protoVersion", "protoMinor", "hwRev", "bootCount",
                                    "listedInPreferences", "calibrationPresent", "usbSpeed")}
      p.info.update({k: v for k, v in info.items() if v is not None})
      if q.get("cameras"):
        p.cameras = q["cameras"]
      session = q.get("sessionId", 0)
      first = not p.sessions
      new_session = session not in p.sessions
      if new_session:
        p.sessions.append(session)
        p.session_locked = False   # a new session starts without a clock model: its own first lock comes first
        if len(p.sessions) > 1:  # the pod restarted: every id stream starts again
          for s in self.streams.values():
            if s.pod == p.slot:
              s.last_id = s.last_sof = s.last_rx = s.last_tick = None
              s.epoch += 1
        p.loss_prev = {}
        p.repl_prev = {}
        p.repl_baseline = first
      if q.get("linkUpCount", 0) > p.link_ups:
        p.link_ups = q["linkUpCount"]
      # connection
      conn = q.get("connected", False)
      if not conn and p.disc_since is None:
        p.disc_since = t
      elif conn and p.disc_since is not None:
        self.event("pod_disconnect", p.slot, None, seg, p.disc_since, 1, duration_s=round((t - p.disc_since) / 1e9, 3))
        p.disc_since = None
      prev_conn = p.connected
      p.connected = conn
      state = q.get("state", "unknown") if conn else "disconnected"
      prev_state = p.states[-1][0] if p.states else None
      if (conn and not prev_conn) or (state == "active" and prev_state != "active"):
        p.up_t = t   # the link came up / the pod became active: its streams start now (STALE_GRACE_NS)
      if p.states and p.states[-1][0] == state:
        p.states[-1][2] = t
      else:
        p.states.append([state, t, t])
      if p.last_row is not None:
        p.shares[p.last_row[0]] += min(t - p.last_row[1], 2_000_000_000)
      p.last_row = (state if conn else "disconnected", t)
      for k in MAP_COUNTERS:   # absent in recordings of older builds
        if k in sync:
          p.map_counts[k] = sync[k]
      # sync
      sstate = sync.get("state", "init")
      if conn:
        bound = sync.get("boundNs", 0)
        p.series.append((t, sstate, sync.get("offsetNs", 0), sync.get("driftPpb", 0.0), sync.get("tRefNs", 0),
                         bound, sync.get("sigmaNs", 0.0), len(p.sessions) - 1))
        p.rows_connected += 1
        if sstate == "locked":
          p.session_locked = True
          if p.first_lock is None:
            p.first_lock = t
        after_lock = p.session_locked
        p.rows_after_lock += after_lock
        if sstate in CONVERTED and bound != SYNC_SENTINEL:   # an unconverted row has no bound: the sentinel is not a number to take a maximum of
          p.max_bound = max(p.max_bound, bound)
        elif after_lock:
          p.rows_unconverted += 1
      if conn:   # the estimator's own up-sample bins: the same clock as the live estimate (rows above are in the log's time, bins in the link clock)
        self._rbins(p, sync)
      health = q.get("health") or {}
      self._temp_row(p, t, seg, conn, health)
      if conn and health.get("valid") and health.get("mlReplaced"):
        for i, v in enumerate(health["mlReplaced"]):
          p.replaced[(i // 2, i % 2)] += counter_delta(p.repl_prev.get(i), v, p.repl_baseline)
          p.repl_prev[i] = v
        p.repl_baseline = False
      else:   # disconnected, or a row without a health reading: the counter goes on counting through the gap, the frames of the gap are not
        p.repl_prev = {}          # recorded (missing ids only count frames whose FRAME_META arrived): the next reading is a new starting point
        p.repl_baseline = True
      self._episode(p, "holdover_since", conn and sstate == "holdover", "sync_holdover", seg, t)
      if conn and sstate == "lost" and (len(p.series) < 2 or p.series[-2][1] != "lost"):
        self.event("sync_lost", p.slot, None, seg, t, 1, bound_ns=sync.get("boundNs", 0))
      # faults and recovery
      # fault bits are the pod's own report: only a row that carries a real pod state has one. The comma publishes a placeholder row (state
      # unknown, faultBits 0) before the pod's first state of a session, and a disconnected row has no report: neither opens or closes a span,
      # so one fault that stays set across a reconnect is one span.
      if conn and state != "unknown":
        bits = q.get("faultBits", 0) or 0
        if bits and not p.fault_bits:
          p.fault_since = t
        elif p.fault_bits and not bits:
          self.event("fault", p.slot, None, seg, p.fault_since, 1, bits=p.fault_bits, names=fault_names(p.fault_bits),
                     duration_s=round((t - p.fault_since) / 1e9, 3))
        p.fault_bits = bits
      step = q.get("recoveryStep", "none")
      if step != "none" and step != p.recovery:
        self.event("recovery", p.slot, None, seg, t, 1, step=step)
      p.recovery = step
      # stale streams
      for st in q.get("streams", []):
        key = (st.get("kind", "frameMeta"), st.get("cam", -1))
        if st.get("stale"):
          # A stream is not stale within STALE_GRACE_NS after the link came up / the pod became active (its first frame comes after
          # about 1.2 s; the link program flags the stream 0.3 s after the config, 8 false findings at 1.0 s in the real recording).
          # Past the grace a stream that never delivered a message (totalCount 0) is reported as well, marked never_started.
          if p.up_t is not None and t - p.up_t < STALE_GRACE_NS:
            continue
          if key not in p.stale:
            p.stale[key] = (t, st.get("totalCount") == 0)
        elif key in p.stale:
          since, never = p.stale.pop(key)
          extra = {"never_started": True} if never else {}
          self.event("stream_stale", p.slot, key[1] if key[1] >= 0 else None, seg, since, 1, stream=key[0],
                     duration_s=round((t - since) / 1e9, 3), **extra)
      # online loss counters (cleared by a new session)
      for name in (*LOSS_DELTAS, "frameIdGaps", "missingDetections", "missingLanes", "auSeqGaps", "batchSeqGaps",
                   "tickDiscontinuities"):
        v = loss.get(name, 0)
        prev = p.loss_prev.get(name)
        # the first row of the data is a baseline; a new session starts from zero; a smaller value is a reset
        d = (0 if first else v) if prev is None else (v - prev if v >= prev else v)
        p.loss_prev[name] = v
        p.loss_total[name] += d
        if d and name in LOSS_DELTAS:
          self.event(LOSS_DELTAS[name], p.slot, None, seg, t, d, source="podLinkState")

  def _temp_row(self, p, t, seg, conn, health):
    fresh = False
    if conn and health.get("valid"):
      rx, tok = health.get("rxNs", 0), (health.get("rxNs", 0), health.get("uptimeS", 0))   # one token per health message
      if tok != p.health_tok:
        p.health_tok, p.health_tok_t = tok, t
        fresh = True
      # rxNs and the row's log time are both the comma's CLOCK_BOOTTIME; without an rxNs the age is the time since the token last changed
      age = t - rx if rx_valid(rx) else t - p.health_tok_t
    else:
      age = 0
      if not conn:
        p.health_tok = None
    temp = temp_reading(health, age) if conn else None
    if temp is not None and fresh:
      p.n_readings += 1
    level = int(health.get("throttleLevel") or 0)
    live = conn and health.get("valid") and age <= HEALTH_STALE_NS
    p.tt.append(t), p.tc.append(temp or 0.0), p.tl.append(level if live else 0)
    p.tk.append(T_DISC if not conn else T_OK if temp is not None else T_NONE)
    if live:
      if level != (p.level or 0):
        p.level_changes.append((t, p.level, level))
        if level > (p.level or 0):
          self.event("pod_overtemp_protection", p.slot, None, seg, t, 1, level=level)
      p.level = level
      p.max_level = max(p.max_level, level)
    if temp is not None and temp >= PROTECTION_LIMITS_C[0] - NEAR_MARGIN_C and not p.near_seen:
      p.near_seen = True
      self.event("pod_temp_near_limit", p.slot, None, seg, t, 1, temp_c=round(temp, 1))

  def temperature(self, slot, limit=0):
    """The pod's temperature document: summary of the rows with a reading (see temp_reading), time at or above each protection limit,
    protection level changes, seconds of connected rows without a reading, and the course binned to TEMP_BINS (maximum per bin)."""
    p = self.pods[slot]
    changes = [{"t": self.rel(t), "from": a, "to": b} for t, a, b in p.level_changes]
    doc = {"limits_c": list(PROTECTION_LIMITS_C), "near_margin_c": NEAR_MARGIN_C, "readings": 0, "no_reading_s": 0.0, "min_c": None,
           "median_c": None, "max_c": None, "time_at_or_above_s": {f"{x:g}": 0.0 for x in PROTECTION_LIMITS_C}, "max_level": p.max_level,
           "level_changes": changes[:limit] if limit else changes, "series": None}
    if not len(p.tt):
      return doc
    t = np.frombuffer(p.tt, dtype=np.int64)
    temp = np.frombuffer(p.tc, dtype=np.float32).astype(np.float64)
    kind, level = np.frombuffer(p.tk, dtype=np.int8), np.frombuffer(p.tl, dtype=np.int8)
    dt = np.minimum(np.diff(t, append=t[-1]), ROW_CAP_NS) / 1e9
    ok = kind == T_OK
    doc["no_reading_s"] = round(float(dt[kind == T_NONE].sum()), 3)
    if ok.any():
      v = temp[ok]
      doc.update(readings=p.n_readings, min_c=round(float(v.min()), 1), median_c=round(float(np.median(v)), 1), max_c=round(float(v.max()), 1))
      for x in PROTECTION_LIMITS_C:
        doc["time_at_or_above_s"][f"{x:g}"] = round(float(dt[ok & (temp >= x)].sum()), 3)
    if t[-1] > t[0]:
      width = (t[-1] - t[0]) / TEMP_BINS
      b = np.minimum(((t - t[0]) // width).astype(int), TEMP_BINS - 1)
      course, lv = [None] * TEMP_BINS, [None] * TEMP_BINS
      for i in np.unique(b):
        m = b == i
        if (m & ok).any():
          course[i] = round(float(temp[m & ok].max()), 1)
        if (m & (kind != T_DISC)).any():
          lv[i] = int(level[m & (kind != T_DISC)].max())
      doc["series"] = {"t0": self.rel(int(t[0])), "bin_s": round(width / 1e9, 6), "temp_max_c": course, "level_max": lv}
    return doc

  def _episode(self, p, attr, active, code, seg, t):
    since = getattr(p, attr)
    if active and since is None:
      setattr(p, attr, t)
    elif not active and since is not None:
      self.event(code, p.slot, None, seg, since, 1, duration_s=round((t - since) / 1e9, 3))
      setattr(p, attr, None)

  # ---- frames without their detection / lane part, checked as the data streams past ------------------------------------
  def _flush(self, run_key, run):
    kind, pod, cam = run_key
    self.event("missing_detections" if kind == "det" else "missing_lanes", pod, cam, run[1], run[0], run[2], first_frame_id=run[3])
    del self.runs[run_key]

  def _resolve(self, pod, cam, upto):
    """Decide, for the frames of one camera that are older than `upto` (log time; None = end of the data, where frames in the last
    GRACE_NS may still lack their parts and are not counted), whether their DET / LANE part arrived.  A model that never produced
    anything on this camera is absent, not lost: its frames wait (compact arrays) until its first message shows it exists."""
    q = self.queues[(pod, cam)]
    for kind in ("det", "lane"):
      sk = (kind, pod, cam)
      if sk not in self.streams:
        continue
      seen, s = self.det_seen[sk], self.streams[sk]
      head = q.head[kind]
      while head < len(q.t) and (upto is None or q.t[head] <= upto):
        key, t, seg = (q.epoch[head], q.fid[head]), q.t[head], q.seg[head]
        head += 1
        if (upto is None and t > self.t_end - GRACE_NS) or key in seen:
          seen.discard(key)
          if sk in self.runs:
            self._flush(sk, self.runs[sk])
          continue
        s.lost["missing"] += 1
        if sk in self.runs:
          self.runs[sk][2] += 1
        else:
          self.runs[sk] = [t, seg, 1, key[1]]
      q.head[kind] = head
    q.trim()

  # ---- end of data ------------------------------------------------------------------------------------------
  def _finalize(self):
    for p in self.pods.values():   # episodes still open at the end of the data
      end = p.series[-1][0] if p.series else self.t_end
      seg = self.sel.segs[-1]
      self._episode(p, "holdover_since", False, "sync_holdover", seg, end)
      if p.disc_since is not None:
        self.event("pod_disconnect", p.slot, None, seg, p.disc_since, 1, duration_s=round((end - p.disc_since) / 1e9, 3), open=True)
      if p.fault_bits:
        self.event("fault", p.slot, None, seg, p.fault_since, 1, bits=p.fault_bits, names=fault_names(p.fault_bits), open=True)
      for key, (since, never) in p.stale.items():
        extra = {"never_started": True} if never else {}
        self.event("stream_stale", p.slot, key[1] if key[1] >= 0 else None, seg, since, 1, stream=key[0], open=True, **extra)
    for (pod, cam) in self.queues:   # FRAME_META without DET / LANE (3.5): what the streaming check could not decide yet
      self._resolve(pod, cam, None)
    for run_key, run in list(self.runs.items()):
      self._flush(run_key, run)
    for (pod, p) in self.pods.items():
      # messages before the pod's first lock are expected (no clock model yet): information, not a finding; findings start after it
      mine = [s for s in self.streams.values() if s.pod == pod]
      n = sum(s.unconverted - s.unconverted_prelock for s in mine)
      if n:   # timed at the first such message (it used to be the end of the data, so first_t came out as the run length)
        firsts = [(s.first_unconv_t, s.first_unconv_seg) for s in mine if s.first_unconv_t is not None]
        t, seg = min(firsts) if firsts else (self.t_end, self.sel.segs[0])
        self.event("times_not_converted", pod, None, seg, t, n)
      if p.rows_connected and p.first_lock is None:
        self.event("sync_never_locked", pod, None, self.sel.segs[0], p.series[0][0], 1, rows=p.rows_connected)
    self._book_replaced()
    self._book_video()
    self.events.sort(key=lambda e: e["t"])

  def _book_video(self):
    """Judge the units a camera did not write because its recording had not started (preStart) against the two windows where that is
    expected (VIDEO_START_WINDOW_S before the first written unit, VIDEO_END_WINDOW_S after the last one). Outside them it is a finding:
      video_never_written        the camera received units in this route and wrote none (count = units received)
      video_start_late           its first written unit came later than the start window after its first received unit (count = pre-start units
                                 older than the window)
      video_end_late             pre-start units later than the end window after its last written unit
      video_before_start_inside  pre-start units between two written units (the recorder makes that impossible: a recorder fault)
    The per-stream counters (pre_head / pre_tail / pre_mid and their spans) go into the stream's summary either way."""
    lim_s, lim_e = int(VIDEO_START_WINDOW_S * 1e9), int(VIDEO_END_WINDOW_S * 1e9)
    for (kind, pod, cam), s in self.streams.items():
      if kind != "video":
        continue
      if s.n_written == 0:
        if s.count:
          seg = s.pre_seg[0] if len(s.pre_seg) else self.sel.segs[0]
          self.event("video_never_written", pod, cam, seg, s.t_first, s.count, pre_start=s.before_start)
        continue
      w0, w1 = s.t_written_first, s.t_written_last
      for t, seg in zip(s.pre_t, s.pre_seg):
        if t <= w0:
          s.pre_head += 1
          s.pre_head_s = max(s.pre_head_s, (w0 - t) / 1e9)
        elif t >= w1:
          s.pre_tail += 1
          s.pre_tail_s = max(s.pre_tail_s, (t - w1) / 1e9)
        else:
          s.pre_mid += 1
      late_head = [(t, g) for t, g in zip(s.pre_t, s.pre_seg) if t <= w0 and w0 - t > lim_s]
      late_tail = [(t, g) for t, g in zip(s.pre_t, s.pre_seg) if t >= w1 and t - w1 > lim_e]
      mid = [(t, g) for t, g in zip(s.pre_t, s.pre_seg) if w0 < t < w1]
      if late_head:
        self.event("video_start_late", pod, cam, late_head[0][1], late_head[0][0], len(late_head), span_s=round(s.pre_head_s, 3),
                   limit_s=VIDEO_START_WINDOW_S)
      if late_tail:
        self.event("video_end_late", pod, cam, late_tail[0][1], late_tail[0][0], len(late_tail), span_s=round(s.pre_tail_s, 3),
                   limit_s=VIDEO_END_WINDOW_S)
      if mid:
        self.event("video_before_start_inside", pod, cam, mid[0][1], mid[0][0], len(mid))

  def _book_replaced(self):
    """The pod replaces a waiting model input by a newer frame when its processor is busy (design: latest frame wins) and counts it in
    health.mlReplaced: those outputs are missing BY DESIGN. Per stream, `s.replaced` = min(missing, counter); only the rest stays missing
    (and a finding). The counter is a total: the events are reduced oldest first (which frames were replaced is not recorded)."""
    for (kind, pod, cam), s in self.streams.items():
      if kind not in ("det", "lane") or pod not in self.pods:
        continue
      s.counter = self.pods[pod].replaced.get((cam, 0 if kind == "det" else 1), 0)
      s.missing_raw = s.lost.get("missing", 0)
      s.replaced = min(s.missing_raw, s.counter)
      if s.replaced:
        s.lost["missing"] -= s.replaced
        if not s.lost["missing"]:
          del s.lost["missing"]
      if not s.replaced:
        continue
      code, left = "missing_detections" if kind == "det" else "missing_lanes", s.replaced
      mine = sorted((e for e in self.events if e["code"] == code and e["pod"] == pod and e["cam"] == cam), key=lambda e: e["t"])
      for e in mine:   # which frames were replaced is not recorded: what is left over has no frame times
        cut = min(left, e["n"])
        e["n"] -= cut
        left -= cut
      rest = [e for e in mine if e["n"] > 0]
      if rest:   # one event, flagged: N of M not separable in time (the time kept here only orders it)
        rest[0].update(n=sum(e["n"] for e in rest), untimed=True, of=s.missing_raw)
        rest[0].pop("first_frame_id", None)
      self.events = [e for e in self.events if e["n"] > 0 and (e is rest[0] if e in rest else True) or e not in mine]

  # ---- views ------------------------------------------------------------------------------------------------
  def findings(self):
    agg = OrderedDict()
    for e in self.events:
      cam = e["cam"] if e["cam"] is not None and e["cam"] >= 0 else None   # the IMU has no camera
      key = (e["code"], e["pod"], cam, e.get("stream"))
      a = agg.setdefault(key, {"code": e["code"], "severity": e["severity"], "pod": e["pod"], "cam": cam,
                               "count": 0, "occurrences": 0, "first_t": self.rel(e["t"]), "segments": set()})
      if e.get("stream"):
        a["stream"] = e["stream"]
      if "level" in e:   # pod_overtemp_protection: the highest level reached and when each rise happened
        a["level"] = max(a.get("level", 0), e["level"])
        a.setdefault("times", []).append(self.rel(e["t"]))
      if "temp_c" in e:
        a["temp_c"] = e["temp_c"]
      if e["code"] == "fault":   # which bits were set (all spans of this pod together) and for how long
        a["fault_bits"] = a.get("fault_bits", 0) | e["bits"]
        a["names"] = fault_names(a["fault_bits"])
        a["duration_s"] = round(a.get("duration_s", 0.0) + e.get("duration_s", 0.0), 3)
        if e.get("open"):
          a["open"] = True
      if e.get("never_started"):   # stream_stale: the stream never delivered a message in this session (the start-up grace is over)
        a["never_started"] = True
      if e.get("untimed"):
        a["first_t"] = None
        a["note"] = f"{e['n']} of {e['of']} not separable in time (replaced frames are not recorded)"
      a["count"] += e["n"]
      a["occurrences"] += 1
      a["segments"].add(e["seg"])
    out = []
    for a in agg.values():
      a["segments"] = sorted(a["segments"])
      out.append(a)
    return out

  def segment_health(self):
    rank = {"warn": 1, "error": 2}
    worst = {s: 0 for s in self.sel.segs}
    counts = {s: defaultdict(int) for s in self.sel.segs}
    for e in self.events:
      worst[e["seg"]] = max(worst.get(e["seg"], 0), rank[e["severity"]])
      counts[e["seg"]][e["code"]] += e["n"]
    names = ("ok", "warn", "bad")
    return [{"segment": s, "health": names[worst[s]], "counts": dict(counts[s]), **{k: v for k, v in self.seg_info[s].items()
             if k == "messages"}} for s in self.sel.segs]


class FrameQueue:
  """frame ids of one camera in arrival order, as typed arrays (about 24 bytes a frame), with a read position per checked kind.
  The checked prefix is dropped as soon as every kind that exists has passed it."""

  def __init__(self):
    self.epoch, self.fid, self.t, self.seg = array("i"), array("q"), array("q"), array("i")
    self.head = {"det": 0, "lane": 0}

  def add(self, epoch, fid, t, seg):
    self.epoch.append(epoch)
    self.fid.append(fid)
    self.t.append(t)
    self.seg.append(seg)

  def trim(self, min_drop=4096):
    n = min(self.head.values())
    if n >= min_drop:
      for a in (self.epoch, self.fid, self.t, self.seg):
        del a[:n]
      self.head = {k: v - n for k, v in self.head.items()}


def qstats(arr_ns):
  """Latency summary in milliseconds."""
  if not len(arr_ns):
    return None
  a = np.frombuffer(arr_ns, dtype=np.float64) / 1e6
  q = np.percentile(a, [50, 95, 99])
  return {"n": int(a.size), "min": round(float(a.min()), 4), "p50": round(float(q[0]), 4), "p95": round(float(q[1]), 4),
          "p99": round(float(q[2]), 4), "max": round(float(a.max()), 4)}


def jitter(diffs_ns):
  """Standard deviation and max deviation (us) of successive differences about their median period; gaps excluded."""
  if len(diffs_ns) < 3:
    return None
  d = np.frombuffer(diffs_ns, dtype=np.float64)
  nominal = float(np.median(d))
  d = d[d < 1.5 * nominal]
  dev = d - nominal
  return {"nominal_ms": round(nominal / 1e6, 4), "std_us": round(float(dev.std()) / 1e3, 2),
          "max_us": round(float(np.abs(dev).max()) / 1e3, 2), "n": int(d.size)}
