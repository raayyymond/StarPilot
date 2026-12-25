"""Deterministic fake side-pod route for the inspector's tests and for trying the Galaxy page.

`make_fake_route(root, ...)` writes the pod log tree `<pod root>/<route>--<n>/podlog.zst` + `segment.json` (+ `pod_lf|lr|rf|rr.hevc`, or
`.h264`; the layout of podlog/UPLOADS.md) and a stock `<root>/<route>--<n>/rlog.zst` with stock messages only (carState); `layout="legacy"`
writes an OLD recording instead: the pod messages and the video inside the stock segment directory, the rlog holding them. The pod
root is `pod_root`, else POD_LOG_ROOT, else `<root>/../podlog`. It holds the messages of two pods x
two cameras at 20 Hz plus IMU at 100 Hz, tracks at 20 Hz and the 2 Hz link state, from a scripted scene (cars passing in
the adjacent lanes, lane lines) seen by pinhole cameras. Timestamps have the structure of design section 5: pod stamps
on a pod clock that is offset / drifting against the comma clock (known truth), converted once with an online sync model
that is deliberately a little wrong, per-stage latencies from fixed-seed log-normal / exponential distributions.

Defects are injected on a schedule and their ground truth is returned in `FakeRoute.truth` (route-relative seconds, ids):
dropped frames (frame_id gaps), RT sequence gaps (online counter), frames without DET / LANE, video queue drops (au_seq
gap) and an unwritten unit, an IMU batch gap and a tick discontinuity, a sync holdover, a pod disconnect + reconnect
(session change, frame ids restart, one second with unconverted stamps), a stale lane stream. `defects=False` makes a
clean route; `prelock_s` starts both pods without a clock model for that many seconds (state init, bound = UINT64_MAX, unconverted
stamps), as before the first lock of a real route. The picture of every frame carries its pod, camera and frame id as 8x8 pixel bit blocks in the top rows
(`read_barcode`), so tests can prove that the frame found for a time is the frame it claims to be.
"""
import json
from fractions import Fraction
import os
from dataclasses import dataclass, field

import numpy as np
import pytest
import zstandard as zstd

from openpilot.cereal import messaging

T0 = 1_000_000_000_000                     # comma CLOCK_BOOTTIME of the scene start, ns
POD_SERIAL = {0: "PODL0001", 1: "PODR0002"}
POD_SIDE = {0: "left", 1: "right"}
CAM_NAME = {(0, 0): "lf", (0, 1): "lr", (1, 0): "rf", (1, 1): "rr"}
# pod clock = comma clock + A + B x + C x^2, x = seconds since T0
CLOCK = {0: {"A": 5_000_000_000_000, "B": 23_000.0, "C": 9.0}, 1: {"A": 7_300_000_000_000, "B": -17_000.0, "C": -6.0}}
ONLINE_BIAS_NS = {0: 30_000.0, 1: 20_000.0}          # the online estimate's constant error (asymmetry)
ONLINE_SIGMA_NS, ONLINE_DRIFT_SIGMA_PPB = 12_000.0, 300.0
SYNC_SENTINEL = (1 << 64) - 1                          # boundNs while there is no clock model
UP_MIN_NS = 160_000                                    # the link's minimum up delay (the refit cannot see it)
LINE_NS, ROW0_NS, ROWS = 15_000, 2_000_000, 1
F_PX = 80.0
MOUNT = {0: (2.5, 1.0, 0.9), 1: (2.5, -1.0, 0.9)}      # pod position in the vehicle frame
YAW = {(0, 0): 45.0, (0, 1): 135.0, (1, 0): -45.0, (1, 1): -135.0}
PITCH_DOWN = 30.0
CARS = [  # id, y, x(t), length: relative to the ego, which drives 20 m/s
  (1, 3.5, lambda t: -50 + 4.0 * t), (2, -3.5, lambda t: 60 - 3.0 * t),
  (3, 3.5, lambda t: 30 - 0.8 * t), (4, -3.5, lambda t: -35 + 2.0 * t)]
LANE_Y = {"left": [(1.75, "lane"), (5.25, "lane"), (7.5, "roadEdge")], "right": [(-1.75, "lane"), (-5.25, "lane"), (-7.5, "roadEdge")]}
STATIONS = [float(x) for x in range(-10, 55, 5)]


@dataclass
class FakeRoute:
  root: str
  route: str
  t0_ns: int                                  # the first event of the route = the inspector's time zero
  segment_s: float
  n_segments: int
  dirs: list
  truth: dict
  latency: dict = field(default_factory=dict)  # (pod, cam, stream) -> stage -> ns array (true values, converted frames only)
  calib: str = ""
  pod_root: str = ""
  stock_dirs: list = field(default_factory=list)
  layout: str = "podlog"
  codec: str = "h265"
  led: dict = field(default_factory=dict)

  def rel(self, ns):
    return (ns - self.t0_ns) / 1e9


# ---- scene and pictures ---------------------------------------------------------------------------------------------

def cam_axes(pod, cam):
  psi, phi = np.radians(YAW[(pod, cam)]), np.radians(PITCH_DOWN)
  d = np.array([np.cos(psi) * np.cos(phi), np.sin(psi) * np.cos(phi), -np.sin(phi)])
  r = np.array([np.sin(psi), -np.cos(psi), 0.0])
  return d, r, np.cross(d, r)


def project(pod, cam, pts, w, h):
  """vehicle-frame points (n, 3) -> pixels (n, 2) and camera depth (n,)"""
  d, r, dn = cam_axes(pod, cam)
  v = np.asarray(pts, float) - np.array(MOUNT[pod])
  z = v @ d
  with np.errstate(divide="ignore", invalid="ignore"):
    u = F_PX * (v @ r) / z + w / 2
    vv = F_PX * (v @ dn) / z + h / 2
  return np.stack([u, vv], 1), z


def scene_cars(t):
  return [{"id": i, "x": x(t), "y": y, "heading": 0.0, "length": 4.5, "width": 1.8, "speed": 20.0 + (x(t + 0.1) - x(t)) * 10} for i, y, x in CARS]


def detections(pod, cam, t, w, h):
  out = []
  for c in scene_cars(t):
    cx, cy, L, W = c["x"], c["y"], c["length"], c["width"]
    if (cy > 0) != (pod == 0):
      continue
    corners = [(cx + L / 2, cy + W / 2, 0), (cx + L / 2, cy - W / 2, 0), (cx - L / 2, cy - W / 2, 0), (cx - L / 2, cy + W / 2, 0), (cx, cy, 0.75)]
    px, z = project(pod, cam, corners, w, h)
    if (z < 0.5).any() or np.hypot(cx - MOUNT[pod][0], cy - MOUNT[pod][1]) > 45:
      continue
    inside = (px[:, 0] > -30) & (px[:, 0] < w + 30) & (px[:, 1] > -30) & (px[:, 1] < h + 30)
    if not inside[4]:
      continue
    out.append({"id": c["id"], "px": px, "score": 0.95 - np.hypot(cx, cy) / 120, "vis": ((px[:, 0] >= 0) & (px[:, 0] < w) & (px[:, 1] >= 0) & (px[:, 1] < h))})
  return sorted(out, key=lambda d: -d["score"])


def lane_lines(pod, cam, w, h):
  out = []
  xs = np.arange(-15.0, 60.0, 0.5)
  for y, kind in LANE_Y[POD_SIDE[pod]]:
    px, z = project(pod, cam, np.stack([xs, np.full_like(xs, y), np.zeros_like(xs)], 1), w, h)
    ok = (z > 0.5) & (px[:, 0] >= 0) & (px[:, 0] < w) & (px[:, 1] >= 0) & (px[:, 1] < h)
    if ok.sum() >= 3:
      out.append({"kind": kind, "xs": px[ok, 0], "ys": px[ok, 1]})
  return out


def render(pod, cam, fid, t, w, h, led_row=None):
  from PIL import Image, ImageDraw
  img = Image.new("RGB", (w, h), (90, 90, 95))
  d = ImageDraw.Draw(img)
  d_ax, _, _ = cam_axes(pod, cam)
  far, _ = project(pod, cam, [np.array(MOUNT[pod]) + 1000 * np.array([d_ax[0], d_ax[1], 0.0])], w, h)
  d.rectangle([0, 0, w, max(0, int(far[0, 1]))], fill=(110, 140, 190))
  for ln in lane_lines(pod, cam, w, h):
    d.line(list(zip(ln["xs"], ln["ys"])), fill=(235, 235, 235) if ln["kind"] == "lane" else (230, 160, 60), width=2)
  for det in detections(pod, cam, t, w, h):
    d.polygon([tuple(p) for p in det["px"][:4]], fill=(40 + 50 * det["id"], 60, 200 - 30 * det["id"]))
  bits = [(fid >> i) & 1 for i in range(16)]
  bits2 = [pod & 1, cam & 1, (fid >> 16) & 1, 1] + [0] * 12
  for row, bs in enumerate((bits, bits2)):
    for i, b in enumerate(bs):
      d.rectangle([8 * i, 8 * row, 8 * i + 7, 8 * row + 7], fill=(255, 255, 255) if b else (0, 0, 0))
  d.text((4, 20), f"{CAM_NAME[(pod, cam)]} f{fid}", fill=(255, 255, 0))
  arr = np.asarray(img).copy()
  if led_row is not None:
    arr[led_row:, :, :] = 255
  return arr


def read_barcode(img):
  """(pod, cam, frame id) drawn into a decoded picture by `render`."""
  g = np.asarray(img, float).mean(axis=2)
  bit = lambda row, i: int(g[8 * row + 2:8 * row + 6, 8 * i + 2:8 * i + 6].mean() > 128)   # noqa: E731
  fid = sum(bit(0, i) << i for i in range(16)) + (bit(1, 2) << 16)
  return bit(1, 0), bit(1, 1), fid


# ---- video ----------------------------------------------------------------------------------------------------------

def encode_group(frames, codec, w, h):
  """One encoder session: list of RGB arrays -> list of access unit byte strings (each IDR carries parameter sets)."""
  import av
  name, opts = ("libx265", {"x265-params": "keyint=10:min-keyint=10:bframes=0:scenecut=0:open-gop=0:repeat-headers=1:log-level=none",
                            "preset": "ultrafast", "tune": "zerolatency", "crf": "20"}) if codec == "h265" else \
    ("libx264", {"x264-params": "keyint=10:min-keyint=10:bframes=0:scenecut=0:repeat-headers=1:annexb=1", "preset": "ultrafast",
                 "tune": "zerolatency", "crf": "20"})
  ctx = av.CodecContext.create(name, "w")
  ctx.width, ctx.height, ctx.pix_fmt, ctx.time_base, ctx.framerate = w, h, "yuv420p", Fraction(1, 20), Fraction(20, 1)
  ctx.options = opts
  ctx.open()
  aus = []
  for i, arr in enumerate(frames):
    fr = av.VideoFrame.from_ndarray(arr, format="rgb24")
    fr.pts = i
    aus += [bytes(p) for p in ctx.encode(fr)]
  aus += [bytes(p) for p in ctx.encode(None)]
  assert len(aus) == len(frames), (len(aus), len(frames))
  return aus


# ---- the route ------------------------------------------------------------------------------------------------------

def make_fake_route(root, route="0000002a--0123456789", n_segments=3, segment_s=10.0, seed=7, video=True, codec="h265",
                    defects=True, led_frames=None, width=320, height=208, hz=20, prelock_s=0.0, layout="podlog", pod_root=None,
                    boot_ppm=0.0, sync_bins=False, online_noise=1.0, online_step=None, online_drift_error_ppb=0.0, drop_ids=None,
                    ml_replaced=None, disc_same_session=False, pod_temp=None, link_map_counters=None, stream_override=None,
                    reverse_positions=False):
  """Timing-fix options (all off by default): `boot_ppm` writes the frame / IMU receive stamps on a BOOTTIME clock that runs this many ppm
  off the link clock the estimator works in (the real comma: the system corrects BOOTTIME's rate); `sync_bins` records the estimator's own
  up-sample bins (link clock) in podLinkState; `online_noise` scales the online estimate's random error; `online_step=(pod, t_s, ns)`
  is a real sync error: the online offset jumps by ns at t_s; `drop_ids={(pod, cam, "det"|"lane"): {frame ids}}` adds missing model
  outputs; `ml_replaced={(pod, cam, "det"|"lane"): total}` is the pod's mlReplaced counter, 0 for the first third of the route, then total; `pod_temp(pod, t_s) -> (cpuTempC, throttleLevel, valid)`
  sets the health temperature and protection level of the link-state rows; `stream_override(pod, kind, cam, t_s) -> (stale, totalCount) | None` replaces the stale flag
  and the since-session-start message count of one stream in the link-state rows (start-up and never-started streams)."""
  # the name podlinkd gives a camera's video: from the position the pod announces for it (`reverse_positions`: camera 0 is the rear one)
  file_name = {(pod, cam): CAM_NAME[(pod, cam ^ int(reverse_positions))] for pod, cam in CAM_NAME}
  if video:
    try:
      import av  # noqa: F401
    except ImportError:
      from openpilot.starpilot.sidepod.tests.strict import skip_missing_tool
      skip_missing_tool("PyAV (av) encodes the fake route's video: the inspector and its tests are a PC tool, the comma has no av")
  rng = np.random.default_rng(seed)
  os.makedirs(root, exist_ok=True)
  boot = lambda t: T0 + int(round((t - T0) * (1 + boot_ppm * 1e-6)))   # noqa: E731
  D, per = n_segments * segment_s, int(round(1e9 / hz))
  N = int(D * hz)
  seg_ns = int(segment_s * 1e9)
  fps_seg = int(round(segment_s * hz))
  rel = lambda s: T0 + int(round(s * 1e9))   # noqa: E731
  # ---- schedule of defects (route seconds from the scene start / ids) ----
  S = dict(disc=(14.0, 16.5), holdover=(5.0, 8.0), stale=(22.0, 23.2), init_s=1.0) if defects else dict(disc=(1e9, 1e9), holdover=(1e9, 1e9), stale=(1e9, 1e9), init_s=1.0)
  lost_frames = {(0, 0): {250, 251}, (1, 1): {133}} if defects else {}
  no_det = {(0, 1): {250}} if defects else {}
  no_lane = {(1, 0): {40}} if defects else {}
  rt_gap = {0: (9.0, 2)} if defects else {}                     # pod, (time, messages lost)
  imu_gap_batch, imu_tick_batch = ({0: 1500}, {1: 700}) if defects else ({}, {})
  au_drop = {(0, 0): (1, 0, [47, 48, 49])} if defects else {}    # (file segment, session) group index of the dropped AUs
  au_unwritten = {(1, 1): (0, 0, [29])} if defects else {}
  led_frames, led_edges = led_frames or {}, []
  for (dp, dc, dk), ids in (drop_ids or {}).items():
    (no_det if dk == "det" else no_lane).setdefault((dp, dc), set()).update(ids)

  def theta(pod, t):
    x = (t - T0) / 1e9
    c = CLOCK[pod]
    return c["A"] + c["B"] * x + c["C"] * x * x

  def pod_time(pod, t):
    return int(round(t + theta(pod, t)))

  # ---- online sync model per pod and 0.5 s epoch ----
  n_ep = int(D * 2) + 2
  noise = rng.standard_normal((n_ep, 2, 2))
  models = {}
  for pod in (0, 1):
    last = None
    for j in range(n_ep):
      te = T0 + j * 500_000_000
      xs = (te - T0) / 1e9
      ts = xs
      disc = S["disc"][0] <= ts < S["disc"][1] and pod == 1
      init = pod == 1 and S["disc"][1] <= ts < S["disc"][1] + S["init_s"]
      hold = pod == 0 and S["holdover"][0] <= ts < S["holdover"][1]
      if ts < prelock_s or init:      # no clock model yet: unconverted stamps and the UINT64_MAX sentinel as the bound
        models[(pod, j)] = {"state": "init", "a": 0, "b": 0.0, "tref": 0, "bound": SYNC_SENTINEL, "sigma": 0.0, "conv": False}
      elif disc:
        models[(pod, j)] = {**last, "state": "lost"}
      elif hold:
        models[(pod, j)] = {**last, "state": "holdover", "bound": last["bound"] + int(20_000 * (ts - S["holdover"][0] + 0.5)), "conv": True}
      else:
        b_ppb = CLOCK[pod]["B"] + 2 * CLOCK[pod]["C"] * xs + online_drift_error_ppb + online_noise * ONLINE_DRIFT_SIGMA_PPB * noise[j, pod, 1]
        last = {"state": "locked", "a": int(round(theta(pod, te) + ONLINE_BIAS_NS[pod] + online_noise * ONLINE_SIGMA_NS * noise[j, pod, 0]
                                                                      + (online_step[2] if online_step and online_step[0] == pod and xs >= online_step[1] else 0))), "b": b_ppb,
                "tref": te, "bound": 90_000 + int(5_000 * abs(noise[j, pod, 1])), "sigma": 25_000.0, "conv": True}
        models[(pod, j)] = last

  def model_at(pod, t_true):
    return models[(pod, int((t_true - T0) // 500_000_000))]

  def conv(pod, pod_ns, t_true):
    m = model_at(pod, t_true)
    if not m["conv"]:
      return 0
    b = m["b"] * 1e-9
    return int(round((pod_ns - m["a"] + b * m["tref"]) / (1 + b)))

  events = []   # (pub_ns, order, message)
  lat, counts = {}, {}
  truth = {"frame_id_gaps": {}, "frames_lost": {}, "missing_detections": {}, "missing_lanes": {}, "au_seq_gaps": {}, "video_not_written": {},
           "batch_seq_gaps": {}, "tick_discontinuities": {}, "rt_seq_gaps": {}, "holdover": [], "disconnects": [], "stale": [],
           "unconverted": {0: 0, 1: 0}, "counts": counts, "clock": {p: dict(CLOCK[p], online_bias_ns=ONLINE_BIAS_NS[p], up_min_ns=UP_MIN_NS) for p in (0, 1)},
           "sessions": {0: [11], 1: [21, 22] if defects else [21]}, "link_ups": {0: 1, 1: 2 if defects else 1}}
  if defects:
    truth["holdover"].append({"pod": 0, "t0": S["holdover"][0], "t1": S["holdover"][1]})
    truth["disconnects"].append({"pod": 1, "t0": S["disc"][0], "t1": S["disc"][1]})
    truth["stale"].append({"pod": 1, "kind": "lanes", "cam": 0, "t0": S["stale"][0], "t1": S["stale"][1]})
    truth["rt_seq_gaps"][0] = rt_gap[0][1]
  order = [0]
  loss_marks = {0: [], 1: []}   # (true time, counter name, n) for the online counters

  def add(pub, msg):
    order[0] += 1
    msg.logMonoTime = int(pub)
    events.append((int(pub), order[0], msg))

  def active(pod, ts):
    return not (pod == 1 and S["disc"][0] <= ts < S["disc"][1])

  def lognorm(median, sigma, z):
    return median * float(np.exp(sigma * z))

  def stage(key, name, ns):
    lat.setdefault(key, {}).setdefault(name, []).append(ns)

  rt_seq = {0: 0, 1: 0}
  bulk_seq = {0: 0, 1: 0}
  video_aus = {}      # (pod, cam) -> list of AU dicts in emission order
  gen = {"w": width, "h": height}
  restart_k = {}      # pod -> first frame index of its second session
  if defects:
    restart_k[1] = int(np.ceil(S["disc"][1] * hz))
  for pod in (0, 1):
    for cam in (0, 1):
      key = (pod, cam)
      rnd = rng.standard_normal((N, 8))
      ex = rng.exponential(1.0, (N, 8))
      spike = rng.random((N, 4)) < 0.015
      expo = rng.uniform(2_000_000, 8_000_000, N)
      jit = rng.normal(0, 30_000, N) + (rng.random(N) < 0.01) * rng.uniform(100_000, 500_000, N)
      gaps, au_seq, last_fid, pending_gap = [], 0, None, None
      for k in range(N):
        ts = k / hz
        if not active(pod, ts):
          continue
        sess = 1 if (pod in restart_k and k >= restart_k[pod]) else 0
        fid = k - restart_k[pod] if sess else k
        if sess and fid == 0:
          au_seq, last_fid, pending_gap = 0, None, None
        sof = T0 + 500_000_000 + k * per + cam * 17_000_000 + pod * 5_000_000 + int(jit[k])
        exp_ns = int(expo[k])
        mid = sof + ROW0_NS + (height // 2) * LINE_NS * ROWS - exp_ns // 2
        isp = mid + int(lognorm(33e6, 0.12, rnd[k, 0]))
        ftx = isp + 50_000 + int(60_000 * ex[k, 0])
        frx = ftx + UP_MIN_NS + int(60_000 * ex[k, 1]) + (1_500_000 if spike[k, 0] else 0)
        fpub = frx + 40_000 + int(30_000 * ex[k, 2])
        lost = k in lost_frames.get(key, ())
        if lost:
          pending_gap = pending_gap or [last_fid, 0]
          pending_gap[1] += 1
          truth["frames_lost"][key] = truth["frames_lost"].get(key, 0) + 1
          continue
        missing_before = pending_gap is not None
        if pending_gap:
          gaps.append(pending_gap)
          pending_gap = None
        last_fid = fid
        if key == (0, 0) and fid in led_frames:
          led_edges.append(pod_time(0, sof) + ROW0_NS + led_frames[fid] * LINE_NS * ROWS)
        tconv = model_at(pod, frx)["conv"]
        sync_state = model_at(pod, frx)["state"]
        bound = model_at(pod, frx)["bound"]
        seq_bump = 1 + (rng.random() < 0.3)
        if pod in rt_gap and ts >= rt_gap[pod][0] and "rt_gap_done" not in gen:
          seq_bump += rt_gap[pod][1]
          gen["rt_gap_done"] = True
          loss_marks[pod].append((frx, "rtSeqGaps", rt_gap[pod][1]))
        rt_seq[pod] += seq_bump

        def stamp(ns, tt=frx):
          return conv(pod, pod_time(pod, ns), tt)

        m = messaging.new_message("podFrame")
        f = m.podFrame
        f.version, f.pod, f.side, f.cam, f.frameId = 1, pod, POD_SIDE[pod], cam, fid
        f.flags = 2 | int(missing_before)
        f.seq = rt_seq[pod]
        f.sofPodNs, f.ispPodNs, f.txPodNs = pod_time(pod, sof), pod_time(pod, isp), pod_time(pod, ftx)
        f.timesConverted = tconv
        if tconv:
          f.sofNs, f.ispNs, f.txNs, f.midExposureNs = stamp(sof), stamp(isp), stamp(ftx), stamp(mid)
        f.rxNs, f.pubNs = boot(frx), fpub
        f.exposureUs, f.gain, f.width, f.height = exp_ns // 1000, 4.0, width, height
        f.syncState, f.syncBoundNs = sync_state, bound
        add(fpub, m)
        counts[("frame", pod, cam)] = counts.get(("frame", pod, cam), 0) + 1
        if tconv:
          for nm, v in (("capture", isp - mid), ("link", frx - ftx), ("publish", fpub - frx), ("total", fpub - mid)):
            stage((pod, cam, "frame"), nm, v)
        else:
          truth["unconverted"][pod] += 1
        # detections and lanes
        for kind, med, sg, zi in (("det", 14e6, 0.2, 3), ("lane", 17e6, 0.2, 4)):
          done = isp + int(lognorm(med, sg, rnd[k, zi]))
          tx = done + int(150_000 * ex[k, 3 if kind == "det" else 4])
          rx = tx + UP_MIN_NS + 40_000 + int(80_000 * ex[k, 5 if kind == "det" else 6]) + (1_000_000 if spike[k, 1 if kind == "det" else 2] else 0)
          pub = rx + 50_000 + int(30_000 * ex[k, 7])
          missing = (kind == "det" and fid in no_det.get(key, ())) or (kind == "lane" and fid in no_lane.get(key, ())) or \
                    (kind == "lane" and key == (1, 0) and S["stale"][0] <= ts < S["stale"][1])
          if missing:
            tr = truth["missing_detections" if kind == "det" else "missing_lanes"]
            tr[key] = tr.get(key, 0) + 1
            continue
          rt_seq[pod] += 1 + (rng.random() < 0.3)
          mm = messaging.new_message("podDetections" if kind == "det" else "podLanes")
          g = mm.podDetections if kind == "det" else mm.podLanes
          g.version, g.pod, g.side, g.cam, g.frameId, g.modelId, g.seq = 1, pod, POD_SIDE[pod], cam, fid, 0xA0 + zi, rt_seq[pod]
          g.sofPodNs, g.donePodNs, g.txPodNs = pod_time(pod, sof), pod_time(pod, done), pod_time(pod, tx)
          mrx = model_at(pod, rx)
          tc = mrx["conv"]
          g.timesConverted, g.midExposureValid = tc, tc and tconv
          if tc:
            g.sofNs, g.doneNs, g.txNs = stamp(sof, rx), stamp(done, rx), stamp(tx, rx)
            g.midExposureNs = stamp(mid, rx) if tconv else 0
          g.rxNs, g.pubNs, g.syncState, g.syncBoundNs = rx, pub, mrx["state"], mrx["bound"]
          t_scene = ts
          if kind == "det":
            dl = detections(pod, cam, t_scene, width, height)
            ds = g.init("detections", len(dl))
            for dd, o in zip(ds, dl):
              dd.score, dd.cls, dd.anchor = float(o["score"]), "car", o["id"]
              dd.kpX, dd.kpY, dd.kpVisibility = [float(v) for v in o["px"][:, 0]], [float(v) for v in o["px"][:, 1]], [1.0 if v else 0.4 for v in o["vis"]]
          else:
            ll = lane_lines(pod, cam, width, height)
            ls = g.init("lines", len(ll))
            for dd, o in zip(ls, ll):
              dd.kind, dd.score = o["kind"], 0.9
              dd.xs, dd.ys = [float(v) for v in o["xs"]], [float(v) for v in o["ys"]]
          add(pub, mm)
          counts[(kind, pod, cam)] = counts.get((kind, pod, cam), 0) + 1
          if tc:
            for nm, v in (("ml_link_" + kind, rx - done), ("link", rx - tx), ("publish", pub - rx)):
              stage((pod, cam, kind), nm, v)
            if tconv:
              stage((pod, cam, kind), "ml_" + kind, done - isp)
              stage((pod, cam, kind), "total", pub - mid)
          else:
            truth["unconverted"][pod] += 1
        # video access unit
        if video:
          enc = isp + int(lognorm(11e6, 0.15, rnd[k, 5]))
          vtx = enc + int(1_200_000 * ex[k, 4])
          vrx = vtx + 2_000_000 + int(1_000_000 * ex[k, 6]) + (4_000_000 if spike[k, 3] else 0)
          written = vrx + 300_000
          video_aus.setdefault(key, []).append({"fid": fid, "k": k, "sess": sess, "au": au_seq, "t": ts, "enc": enc, "tx": vtx, "rx": vrx,
                                                "written": written, "pub": written + 50_000, "sof": sof, "mid": mid, "isp": isp,
                                                "tconv": model_at(pod, vrx)["conv"], "fconv": tconv, "sync": model_at(pod, vrx)["state"],
                                                "bound": model_at(pod, vrx)["bound"], "seg": min(n_segments - 1, k // fps_seg)})
          au_seq += 1
      truth["frame_id_gaps"][key] = [(a, b) for a, b in gaps if b]
      truth["frames_lost"].setdefault(key, 0)
  for k_ in ("missing_detections", "missing_lanes"):
    for pod in (0, 1):
      for cam in (0, 1):
        truth[k_].setdefault((pod, cam), 0)
  # ---- video files ----
  assert layout in ("podlog", "legacy")
  pod_root = str(pod_root or os.environ.get("POD_LOG_ROOT") or os.path.join(os.path.dirname(str(root)), "podlog"))
  stock_dirs = [os.path.join(root, f"{route}--{s}") for s in range(n_segments)]
  out_dirs = [os.path.join(pod_root, f"{route}--{s}") for s in range(n_segments)] if layout == "podlog" else stock_dirs
  for d in stock_dirs + out_dirs:
    os.makedirs(d, exist_ok=True)
  if video:
    ext = "hevc" if codec == "h265" else "h264"
    for key, aus in video_aus.items():
      pod, cam = key
      groups = {}
      for a in aus:
        groups.setdefault((a["seg"], a["sess"]), []).append(a)
      for (fs, sess), grp in sorted(groups.items()):   # one encoder session per (file, pod session); files are appended to
        frames = [render(pod, cam, a["fid"], a["t"], width, height, (led_frames.get(a["fid"]) if key == (0, 0) else None)) for a in grp]
        blobs = encode_group(frames, codec, width, height)
        path = os.path.join(out_dirs[fs], f"pod_{file_name[key]}.{ext}")
        pos = os.path.getsize(path) if os.path.exists(path) else 0
        drop, unw = au_drop.get(key, (-1, -1, [])), au_unwritten.get(key, (-1, -1, []))
        with open(path, "ab") as fh:
          for i, (a, blob) in enumerate(zip(grp, blobs)):
            a["flags"] = (1 | 2) if i % 10 == 0 else 0
            a["state"] = "dropped" if (fs, sess) == drop[:2] and i in drop[2] else \
                         "unwritten" if (fs, sess) == unw[:2] and i in unw[2] else "ok"
            if a["state"] == "ok":
              a["offset"], a["len"] = pos, len(blob)
              fh.write(blob)
              pos += len(blob)
      prev_dropped, gap_list = False, []
      for a in aus:
        if a["state"] == "dropped":   # lost in the pod's video queue: never reaches the comma, leaves an au_seq gap
          if gap_list and gap_list[-1][2] == a["au"] - 1:
            gap_list[-1][1] += 1
            gap_list[-1][2] = a["au"]
          else:
            gap_list.append([a["au"] - 1, 1, a["au"]])
          prev_dropped = True
          continue
        bulk_seq[pod] += 1
        m = messaging.new_message("podEncodeIdx")
        f = m.podEncodeIdx
        f.version, f.pod, f.side, f.cam, f.frameId, f.auSeq, f.seq = 1, pod, POD_SIDE[pod], cam, a["fid"], a["au"], bulk_seq[pod]
        f.codec = codec
        f.flags = a["flags"] | (4 if prev_dropped else 0)
        prev_dropped = False
        f.written = a["state"] == "ok"
        f.segmentNum = a["seg"] if f.written else -1
        if f.written:
          f.fileOffset, f.length = a["offset"], a["len"]
        f.width, f.height = width, height
        f.sofPodNs, f.encPodNs, f.txPodNs = pod_time(pod, a["sof"]), pod_time(pod, a["enc"]), pod_time(pod, a["tx"])
        both = a["tconv"] and a["fconv"]
        f.timesConverted, f.midExposureValid = a["tconv"], both
        if a["tconv"]:
          f.sofNs, f.encNs, f.txNs = (conv(pod, pod_time(pod, a[x]), a["rx"]) for x in ("sof", "enc", "tx"))
          f.midExposureNs = conv(pod, pod_time(pod, a["mid"]), a["rx"]) if both else 0
        f.rxNs, f.writtenNs, f.pubNs, f.syncState, f.syncBoundNs = a["rx"], a["written"], a["pub"], a["sync"], a["bound"]
        add(a["pub"], m)
        counts[("video", pod, cam)] = counts.get(("video", pod, cam), 0) + 1
        if a["tconv"]:
          for nm, v in (("video_link", a["rx"] - a["enc"]), ("link", a["rx"] - a["tx"]), ("publish", a["pub"] - a["rx"])):
            stage((pod, cam, "video"), nm, v)
          if both:
            stage((pod, cam, "video"), "encode", a["enc"] - a["isp"])
            stage((pod, cam, "video"), "total", a["pub"] - a["mid"])
        else:
          truth["unconverted"][pod] += 1
        if a["state"] == "unwritten":
          truth["video_not_written"][key] = truth["video_not_written"].get(key, 0) + 1
      truth["au_seq_gaps"][key] = [(a, b) for a, b, _ in gap_list]
  # ---- IMU ----
  for pod in (0, 1):
    nb = int(D * 100)
    r = rng.standard_normal((nb, 3))
    e = rng.exponential(1.0, nb)
    sess_start = int(np.ceil(S["disc"][1] * 100)) if (defects and pod == 1) else None
    tick_off, gap_lost, ticks_disc = 0, 0, 0
    for j in range(nb):
      ts = j / 100
      if not active(pod, ts):
        continue
      sess = sess_start is not None and j >= sess_start
      bseq = j - sess_start if sess else j
      if sess and bseq == 0:
        tick_off = 0
      if imu_gap_batch.get(pod) == j:
        gap_lost += 1
        continue
      if imu_tick_batch.get(pod) == j:
        tick_off += 1000
        ticks_disc += 1
      tx = T0 + 500_000_000 + j * 10_000_000 + 3_000_000 + int(r[j, 0] * 20_000)
      rx = tx + UP_MIN_NS + int(60_000 * e[j])
      pub = rx + 45_000 + int(20_000 * e[j])
      tconv = model_at(pod, rx)["conv"]
      rt_seq[pod] += 1 + (rng.random() < 0.3)
      m = messaging.new_message("podImu")
      f = m.podImu
      f.version, f.pod, f.side, f.batchSeq, f.seq, f.gyroFs, f.accelFs = 1, pod, POD_SIDE[pod], bseq, rt_seq[pod], 2, 1
      times = [tx - 300_000 - (3 - i) * 2_500_000 for i in range(4)]
      ticks = [((pod_time(pod, t) // 25_000) + tick_off) & 0xFFFFFFFF for t in times]
      f.tickInt, f.intPodNs, f.tickPeriodPs, f.groupDelayUs = ticks[-1], pod_time(pod, tx - 100_000), 25_000_000, 300
      f.txPodNs, f.timesConverted = pod_time(pod, tx), tconv
      if tconv:
        f.intNs, f.txNs = conv(pod, pod_time(pod, tx - 100_000), rx), conv(pod, pod_time(pod, tx), rx)
        f.sampleNs = [conv(pod, pod_time(pod, t), rx) for t in times]
      f.rxNs, f.pubNs, f.syncState, f.syncBoundNs = boot(rx), pub, model_at(pod, rx)["state"], model_at(pod, rx)["bound"]
      f.sampleTicks = ticks
      f.gyro = [float(0.01 * r[j, i % 3]) for i in range(12)]
      f.accel = [float(9.81 if i % 3 == 2 else 0.0) for i in range(12)]
      add(pub, m)
      counts[("imu", pod, -1)] = counts.get(("imu", pod, -1), 0) + 1
      if tconv:
        for nm, v in (("link", rx - tx), ("publish", pub - rx), ("total", pub - times[-1])):
          stage((pod, -1, "imu"), nm, v)
      else:
        truth["unconverted"][pod] += 1
    if defects:
      truth["batch_seq_gaps"][pod] = gap_lost
      truth["tick_discontinuities"][pod] = ticks_disc
  # ---- tracks ----
  for j in range(int(D * 20)):
    ts = j / 20
    m = messaging.new_message("podTracks")
    f = m.podTracks
    f.version, f.validTimeNs = 1, T0 + 500_000_000 + j * 50_000_000
    cars = scene_cars(ts)
    tr = f.init("tracks", len(cars))
    for o, c in zip(tr, cars):
      o.id, o.x, o.y, o.heading, o.length, o.width, o.speed, o.existence = c["id"], c["x"], c["y"], 0.0, 4.5, 1.8, c["speed"], 0.95
      o.classProbs = [0.9, 0.05, 0.02, 0.02, 0.01]
      o.nearestX, o.nearestY = float(np.clip(0, c["x"] - 2.25, c["x"] + 2.25)), float(np.clip(0, c["y"] - 0.9, c["y"] + 0.9))
      o.seenByMask = 1 << ((0 if c["y"] > 0 else 1) * 2)
      o.lastMeasurementNs = f.validTimeNs - 30_000_000
      o.covariance = [0.1 if a == b else 0.0 for a in range(4) for b in range(4)]
    f.laneStationsM = STATIONS
    lb = f.init("laneBoundaries", 6)
    for i, (o, (y, kind)) in enumerate(zip(lb, LANE_Y["left"] + LANE_Y["right"])):
      o.id, o.kind, o.existence = i + 1, kind, 0.9
      o.y = [float(y)] * len(STATIONS)
      o.variance = [0.05] * len(STATIONS)
    for side_name, zone in (("left", f.left), ("right", f.right)):
      occ = [c["id"] for c in cars if (c["y"] > 0) == (side_name == "left") and -5.6 - 2.25 < c["x"] < 2.6 + 2.25]
      pod_gone = side_name == "right" and S["disc"][0] <= ts < S["disc"][1]
      if ts < 0.5:
        zone.state, zone.reason = "unknown", "warmup"
      elif pod_gone:
        zone.state, zone.reason = "unknown", "disconnected"
      else:
        zone.state, zone.probability = ("occupied", 0.9) if occ else ("free", 0.02)
        zone.occupyingIds = occ
      zone.sinceNs = f.validTimeNs
    f.health.measurementsUsed, f.health.podsUsed = 100 + j, 3
    add(f.validTimeNs + 25_000_000, m)
    counts[("tracks", 0, -1)] = counts.get(("tracks", 0, -1), 0) + 1
  # ---- link state (2 Hz) ----
  cum = {p: {} for p in (0, 1)}
  stream_defs = [("frameMeta", 0), ("frameMeta", 1), ("detections", 0), ("detections", 1), ("lanes", 0), ("lanes", 1), ("video", 0), ("video", 1), ("imu", -1)]
  for j in range(int(D * 2)):
    te = T0 + 250_000_000 + j * 500_000_000
    ts = (te - T0) / 1e9
    m = messaging.new_message("podLinkState")
    f = m.podLinkState
    f.version, f.commaAdjtimexFreq = 1, 0
    pods = f.init("pods", 2)
    for pod, q in enumerate(pods):
      mod = model_at(pod, te)
      conn = active(pod, ts)
      sess = 1 if (pod == 1 and defects and ts >= S["disc"][1]) else 0
      q.slot, q.connected, q.serial, q.side, q.name = pod, conn, POD_SERIAL[pod], POD_SIDE[pod], f"pod-{POD_SIDE[pod]}"
      q.listedInPreferences, q.calibrationPresent, q.swVersion, q.protoVersion = True, True, "0.1.0", 2
      q.sessionId = truth["sessions"][pod][sess if len(truth["sessions"][pod]) > 1 and not disc_same_session else 0]
      q.state = "active" if conn else "unknown"
      stale = pod == 1 and defects and S["stale"][0] + 0.3 <= ts < S["stale"][1]
      q.faultBits = 4 if stale else 0
      q.linkUpCount = 1 + sess
      q.recoveryStep = "resendConfig" if (pod == 1 and defects and S["disc"][0] + 1.0 <= ts < S["disc"][1]) else "none"
      q.lastRxNs = te
      q.health.valid, q.health.camFps = conn, [20.0, 20.0]
      if pod_temp:   # (pod, route second) -> (cpuTempC, throttleLevel, valid); without it the health block has no temperature (0 C = no reading)
        temp, lvl, ok, *rx = pod_temp(pod, ts)   # optional 4th value: route second the health message arrived (default: now, a new message per row)
        q.health.cpuTempC, q.health.throttleLevel, q.health.valid = temp, lvl, ok
        q.health.rxNs = T0 + int(round((rx[0] if rx else ts) * 1e9))
      if ml_replaced:
        def repl(v):   # an int: 0 for the first third of the route, then v; a list of (from second, value) steps: the counter at that time
          return v if isinstance(v, int) and ts >= D / 3 else 0 if isinstance(v, int) else max([x for t_, x in v if ts >= t_], default=0)
        q.health.mlReplaced = [repl(ml_replaced.get((pod, c, kd), 0)) for c in (0, 1) for kd in ("det", "lane")]
      s = q.sync
      s.state, s.offsetNs, s.driftPpb, s.tRefNs, s.boundNs, s.sigmaNs = mod["state"], mod["a"], float(mod["b"]), mod["tref"], mod["bound"], float(mod["sigma"])
      s.exchanges = 1000
      for nm_, v in (link_map_counters or {}).items():   # sync.mapReadingsDropped etc. (cumulative, constant here)
        setattr(s, nm_, v)
      if sync_bins and conn and mod["conv"]:   # one raw up-sample bin per link state, link clock: u = t_tx(pod) - t_rx(comma)
        tu = te - 300_000_000
        b = s.init("bins", 1)[0]
        b.tBinNs, b.hasUp, b.upCount, b.accepted = tu - 100_000_000, True, 10, True
        b.upMaxNs, b.upRxNs = int(theta(pod, tu)) - UP_MIN_NS - (j * 7919 % 5) * 1000, tu
      cams = q.init("cameras", 2)
      for ci, cm in enumerate(cams):
        cm.cam, cm.position, cm.running, cm.width, cm.height, cm.fps = ci, "forward" if (ci == 0) != reverse_positions else "rear", True, width, height, hz
        cm.lineTimeNs, cm.sofToRow0Ns, cm.rowsPerOutputRowQ8, cm.name = LINE_NS, ROW0_NS, 256 * ROWS, "fake"
      sts = q.init("streams", len(stream_defs))
      for st, (kind, cam) in zip(sts, stream_defs):
        st.kind, st.cam, st.measuredHz = kind, cam, 20.0
        st.stale = bool(stale and kind == "lanes" and cam == 0)
        ov = stream_override(pod, kind, cam, ts) if stream_override else None
        if ov is not None:
          st.stale, st.totalCount = bool(ov[0]), int(ov[1])
      # online loss counters: the marks before this link state; they restart with a new session
      lo = q.loss
      lost_now = {"rtSeqGaps": sum(n for t_, nm, n in loss_marks[pod] if nm == "rtSeqGaps" and t_ <= te)}
      for nm_, v in lost_now.items():
        setattr(lo, nm_, v)
    add(te, m)
  # ---- write the logs ----
  events.sort(key=lambda e: (e[0], e[1]))
  t0 = events[0][0]
  per_seg = [[] for _ in range(n_segments)]
  for pub, _, msg in events:
    per_seg[min(n_segments - 1, int((pub - T0) // seg_ns))].append(msg.to_bytes())
  for i, (d, blobs) in enumerate(zip(out_dirs, per_seg)):
    if layout == "podlog":
      with open(os.path.join(d, "podlog.zst"), "wb") as fh:
        fh.write(zstd.ZstdCompressor(level=3).compress(b"".join(blobs)))
      with open(os.path.join(d, "segment.json"), "w") as fh:
        json.dump({"route": route, "segment": i, "version": 1}, fh)
      stock = messaging.new_message("carState")          # the stock log: stock messages only, no pod message
      stock.logMonoTime = T0 + i * seg_ns
      blobs = [stock.to_bytes()]
      d = stock_dirs[i]
    with open(os.path.join(d, "rlog.zst"), "wb") as fh:
      fh.write(zstd.ZstdCompressor(level=3).compress(b"".join(blobs)))
  # ---- calibration for the projected-track overlay ----
  cal = {"cameras": {}}
  for (pod, cam), name in file_name.items():
    d, r, dn = cam_axes(pod, cam)
    cal["cameras"][name] = {"K": [[F_PX, 0, width / 2], [0, F_PX, height / 2], [0, 0, 1]],
                            "T_cam_to_vehicle": [[float(r[i]), float(dn[i]), float(d[i]), MOUNT[pod][i]] for i in range(3)]}
  calib = os.path.join(root, "calib.json")
  with open(calib, "w") as fh:
    json.dump(cal, fh)
  # ---- truth in route-relative seconds, latency arrays ----
  fr = FakeRoute(root=str(root), route=route, t0_ns=t0, segment_s=segment_s, n_segments=n_segments, dirs=out_dirs, pod_root=pod_root, stock_dirs=stock_dirs, layout=layout, truth=truth,
                 latency={k: {n: np.array(v, float) for n, v in d.items()} for k, d in lat.items()}, calib=calib, codec=codec)
  off = (T0 - t0) / 1e9
  for lst in ("holdover", "disconnects", "stale"):
    for e in truth[lst]:
      e["t0"], e["t1"] = e["t0"] + off, e["t1"] + off
  fr.led = {"rows": dict(led_frames), "edges_pod_ns": led_edges}
  return fr


@pytest.fixture(scope="module")
def pod_root_env(tmp_path_factory):
  """One pod log root for a test module (POD_LOG_ROOT): fake routes of the module's fixtures must have different route names."""
  mp = pytest.MonkeyPatch()
  root = tmp_path_factory.mktemp("podlog")
  mp.setenv("POD_LOG_ROOT", str(root))
  yield root
  mp.undo()
