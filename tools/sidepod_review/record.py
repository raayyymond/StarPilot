"""One recorded route for the review tool: per-minute tables cached from the logs, the picture index, the profile and the video.

  <cache>/g1/head_<minute>.pkl   picture positions and our speed (read on every open)
  <cache>/g1/body_<minute>.pkl   model outputs and the comma's model / radar messages (read when a moment needs them)
Nothing here reads positions, VIN, serials or wall-clock time.  All times in `core` and `data` are seconds since time zero = the first
event of the first pod segment (as podinspect counts); the tables in the cache keep the comma boot clock.
"""
import bisect
import collections
import json
import math
import os
import pickle

import numpy as np

import replay
import runs
from openpilot.starpilot.sidepod import calibration, ownmask
from openpilot.starpilot.sidepod.podcal import frames as F

VERSION = 3
PANES = {"front": [960, 540], "rear": [960, 540], "top": [497, 1080]}
RADAR_PICTURE_LIMIT = 0.1       # s: the rear picture shown with a front picture is at most this far from it
STEP = 0.05                     # s: moments where neither camera has a picture
GAP = 0.15
BODIES = 4                      # minutes of model outputs kept in memory


class Cancelled(Exception):
  pass


# ---- reading one minute ---------------------------------------------------------------------------------------

def time_zero(rec):
  """THE time zero of a recording (ns, comma boot clock): the first event of the first segment that has a pod log, else the first
  carState.  The video, the strips, the event list and the lead rows all count from it; minutes before it have no pod pictures."""
  for n in sorted(rec.segments):
    for f in rec.segments[n]["pod"]:
      for m in replay.read(f):
        return m.logMonoTime
  for n in sorted(rec.segments):
    if rec.segments[n]["stock"]:
      for m in replay.read(rec.segments[n]["stock"]):
        if m.which() == "carState":
          return m.logMonoTime
  return 0


class CommaClock:
  """When the camera picture behind a comma message was taken (boot clock, s): modelV2 describes the picture of its timestampEof,
  about 55 ms before the message is logged; radarState is made from the model message its mdMonoTime names."""

  def __init__(self):
    self.models, self.lags = {}, []

  def model(self, event):
    logged, eof = event.logMonoTime * 1e-9, event.modelV2.timestampEof * 1e-9
    if eof:
      self.lags.append(logged - eof)
    self.models[event.logMonoTime] = eof or logged
    return eof or logged

  def radar(self, logged_ns, model_ns):
    """call after all model() calls; a model message that was not read (the minute before) is dated by the usual delay."""
    if model_ns in self.models:
      return self.models[model_ns]
    return (model_ns or logged_ns) * 1e-9 - (float(np.median(self.lags)) if self.lags else 0.0)

def _extract(seg):
  """seg = {"pod": [files], "stock": file or None} -> (head, body)."""
  head = dict(first=None, pictures=[], mid={}, car=[], gyro=[], n_points=0)
  body = dict(det={}, lane={}, mdl=[], radar=[], points=[])
  for f in seg["pod"]:
    for m in replay.read(f):
      w = m.which()
      if head["first"] is None:
        head["first"] = m.logMonoTime
      if w == "podEncodeIdx":
        b = m.podEncodeIdx
        if b.written:
          side, cam, fid = str(b.side), int(b.cam), int(b.frameId)
          head["pictures"].append((side, cam, int(b.segmentNum), int(b.fileOffset), int(b.length), fid, int(b.flags & 1),
                                   b.midExposureNs if b.midExposureValid else 0))
      elif w == "podFrame":
        b = m.podFrame
        if b.midExposureValid:
          head["mid"][(str(b.side), int(b.cam), int(b.frameId))] = b.midExposureNs
      elif w == "podDetections":
        b = m.podDetections
        body["det"][(str(b.side), int(b.cam), int(b.frameId))] = [(str(d.cls), d.score, list(d.kpX), list(d.kpY)) for d in b.detections]
      elif w == "podLanes":
        b = m.podLanes
        body["lane"][(str(b.side), int(b.cam), int(b.frameId))] = [(str(x.kind), x.score, list(x.xs), list(x.ys)) for x in b.lines]
  clock, radar = CommaClock(), []
  if seg["stock"]:
    for m in replay.read(seg["stock"]):
      w = m.which()
      t = m.logMonoTime * 1e-9
      if w == "carState":
        head["car"].append((t, m.carState.vEgo))
      elif w == "gyroscope":                    # turn rate, left positive (carState.yawRate is not filled on every car)
        v = F.device_from_sensord(list(m.gyroscope.gyroUncalibrated.v))
        head["gyro"].append((t, -float(v[2])))
      elif w == "modelV2":
        d, picture = m.modelV2, clock.model(m)
        if not len(d.laneLines):
          continue
        lead = d.leadsV3[0] if len(d.leadsV3) else None
        body["mdl"].append((picture, np.array(d.laneLines[0].x, np.float32), [np.array(x.y, np.float32) for x in d.laneLines],
                            list(d.laneLineProbs), [np.array(x.y, np.float32) for x in d.roadEdges], list(d.roadEdgeStds),
                            None if lead is None else (lead.prob, lead.x[0], lead.y[0], lead.v[0])))
      elif w == "radarState":
        r = m.radarState
        radar.append((m.logMonoTime, r.mdMonoTime, [(n, x.dRel, x.yRel, x.vLead, x.modelProb, bool(x.radar))
                                  for n, x in ((1, r.leadOne), (2, r.leadTwo)) if x.present]))
      elif w == "radarTracks":
        pts = [(p.trackId, p.dRel, p.yRel, p.vRel) for p in m.radarTracks.points]
        body["points"].append((t, pts))
        head["n_points"] += len(pts)
  body["radar"] = [(clock.radar(logged, model), leads) for logged, model, leads in radar]
  head["car"].sort()
  head["gyro"].sort()
  for k in ("mdl", "radar", "points"):
    body[k].sort(key=lambda r: r[0])
  return head, body


def _signature(seg):
  out = [VERSION]
  for f in (*seg["pod"], seg["stock"]):
    if f:
      st = os.stat(f)
      out.append((os.path.basename(f), st.st_size, st.st_mtime_ns))
  return out


def _load(path, sig):
  """a cache file of ours, or None when absent, half written or from other input."""
  try:
    with open(path, "rb") as f:
      doc = pickle.load(f)
    return doc["data"] if doc["sig"] == sig else None
  except (OSError, EOFError, pickle.UnpicklingError, KeyError, TypeError, ValueError):
    return None


def _save(path, sig, data):
  os.makedirs(os.path.dirname(path), exist_ok=True)
  tmp = f"{path}.{os.getpid()}.tmp"
  with open(tmp, "wb") as f:
    pickle.dump({"sig": sig, "data": data}, f, protocol=4)
  os.replace(tmp, path)


# ---- video ----------------------------------------------------------------------------------------------------

class Decoder:
  """one camera: picture i of the table -> av.VideoFrame.  Only the bytes the log names are read; going on by one picture decodes one."""

  def __init__(self, rec, cam):
    self.rec, self.cam = rec, cam
    self.ctx = None
    self.seg = self.next = None
    self.ready = {}

  def _packet(self, f, i):
    import av
    _, _, off, length, _, _ = self.rec.core["cameras"][self.cam]["pictures"][i]
    f.seek(off)
    data = f.read(length)
    if len(data) != length or not data.startswith((b"\0\0\1", b"\0\0\0\1")):
      return None
    p = av.Packet(data)
    p.pts = p.dts = i
    return p

  def frame(self, i):
    import av
    pics = self.rec.core["cameras"][self.cam]["pictures"]
    seg = pics[i][1]
    k = i                                       # the key picture at or before i, same file
    while k > 0 and not pics[k][5] and pics[k - 1][1] == seg:
      k -= 1
    if self.ctx is None or seg != self.seg or (i not in self.ready and (i < self.next or k > self.next)):
      self.ctx = av.CodecContext.create("hevc", "r")
      self.ctx.thread_count = 1
      self.seg, self.next, self.ready = seg, k, {}
    flushed = False
    try:
      with open(self.rec.video_path(self.cam, seg), "rb") as f:
        while i not in self.ready:
          if self.next < len(pics) and pics[self.next][1] == seg:
            p = self._packet(f, self.next)
            if p is None:                       # the file does not hold what the log says: show nothing
              self.ctx = None
              return None
            self.next += 1
          else:
            p = None
          for fr in self.ctx.decode(p):
            self.ready[fr.pts] = fr
          if p is None:
            flushed = True
            break
    except (OSError, av.FFmpegError):
      self.ctx = None
      return None
    out = self.ready.get(i)
    self.ready = {j: v for j, v in self.ready.items() if j >= i}
    if flushed:
      self.ctx = None                           # a flushed decoder takes no more
    return out


# ---- the recording --------------------------------------------------------------------------------------------

class Rec:
  def __init__(self, folder, route, g2, cache, heads, profile, has_profile):
    self.folder, self.route, self.g2, self.cache = folder, route, g2, cache
    self.profile = profile
    self.side = profile["side"]
    self.comma_x = float(profile.get("comma_x", 1.4))
    self.comma_x_source = str(profile.get("comma_x_source", "assumed"))
    car = profile["car"]
    front = car["wheelbase"] + car["front_overhang"]
    self.ego_front, self.ego_rear, self.ego_half = front, front - car["length"], car["width"] / 2
    self.own_car_box = replay.own_car_box(car)
    self._bodies = collections.OrderedDict()
    self._own = {}
    self._sigs = {}
    notes = []
    if not has_profile:
      notes.append("front / rear not confirmed")

    # which recorded camera looks where
    self.cams = {}                                   # view -> {"name", "wire", "cal", "circle"}
    for name, c in profile["cameras"].items():
      if name[0] == self.side[0] and name[1] in "fr":
        self.cams[c["looks"]] = dict(name=name, wire=0 if name[1] == "f" else 1, cal=int(c["cal"]), circle=c.get("circle"))

    self.models = {}                                 # view -> calibration.CameraModel
    cal_path = profile.get("calibration")
    if cal_path:
      try:
        with open(cal_path) as f:
          cal = calibration.parse(json.load(f))
        self.models = {v: cal.cameras[c["cal"]] for v, c in self.cams.items()}
      except (OSError, ValueError, KeyError) as e:
        notes.append(f"calibration unusable ({type(e).__name__}): overlays projected into the pictures are off")
    else:
      notes.append("no calibration file: overlays projected into the pictures are off")

    self._assemble(heads, notes)

  def _assemble(self, heads, notes):
    numbers = sorted(heads)
    t0 = next((heads[n]["first"] for n in numbers if heads[n]["first"] is not None), None)
    car = sorted(c for n in numbers for c in heads[n]["car"])
    if t0 is None:
      t0 = int(car[0][0] * 1e9) if car else 0
    self.t0 = t0 * 1e-9
    self.n_points = sum(heads[n]["n_points"] for n in numbers)
    self.car = np.array(car, np.float64).reshape(-1, 2)
    self.gyro = np.array(sorted(g for n in numbers for g in heads[n]["gyro"]), np.float64).reshape(-1, 2)
    mid = {}
    for n in numbers:
      mid.update(heads[n]["mid"])

    cameras = {}
    wire_view = {c["wire"]: v for v, c in self.cams.items()}
    rows = {v: [] for v in self.cams}
    # the first pod log can name a picture or two of the minute before it: without that minute's video they are not in the recording
    first = min((n for n in numbers if self.g2.segments[n]["pod"]), default=0)
    def gone(view, segment):
      return segment < first and not os.path.isfile(os.path.join(self.g2.pod_root, f"{self.route}--{segment}", f"pod_{self.cams[view]['name']}.hevc"))
    for n in numbers:
      for side, cam, segment, off, length, fid, key, ns in heads[n]["pictures"]:
        ns = mid.get((side, cam, fid)) or ns
        if side == self.side and cam in wire_view and ns and not gone(wire_view[cam], segment):
          rows[wire_view[cam]].append([round((ns - t0) * 1e-9, 4), segment, off, length, fid, key])
    for view in ("front", "rear"):
      if view in rows:
        rows[view].sort()
        cameras[view] = {"title": view.upper(), "width": 1920, "height": 1080, "file": f"pod_{self.cams[view]['name']}.hevc",
                         "wire": self.cams[view]["wire"], "pictures": rows[view]}
    times = {v: [r[0] for r in c["pictures"]] for v, c in cameras.items()}

    # minutes each table covers, comma boot clock
    self.spans = []
    for n in numbers:
      c = heads[n]["car"]
      if c:
        self.spans.append((c[0][0], c[-1][0], n))

    def near(view, t):
      ts = times.get(view, [])
      i = bisect.bisect_left(ts, t)
      c = [j for j in (i - 1, i) if 0 <= j < len(ts) and abs(ts[j] - t) <= RADAR_PICTURE_LIMIT]
      return min(c, key=lambda j: abs(ts[j] - t)) if c else None

    moments = [[t, i, near("rear", t)] for i, t in enumerate(times.get("front", []))]
    moments += [[t, None, j] for j, t in enumerate(times.get("rear", [])) if near("front", t) is None]
    moments.sort(key=lambda m: m[0])
    car_rel = [[round(t - self.t0, 3), round(v, 3)] for t, v in car]
    end = max([x[-1][0] for x in (moments, car_rel) if x] or [0.0])
    filled, prev = [], 0.0
    for m in moments + [[end, None, None]]:
      while m[0] - prev > GAP:
        prev = round(prev + STEP, 4)
        filled.append([prev, None, None])
      prev = m[0]
    moments = sorted(moments + filled, key=lambda m: m[0])

    missing = []
    for view, ts in times.items():
      for a, b in zip([0.0, *ts], [*ts, end]):
        if b - a > 0.5:
          missing.append([a, b, f"{view} picture"])
    moving = []
    for t, v in car_rel:
      if v > 0.5:
        if moving and t - moving[-1][1] < 0.5:
          moving[-1][1] = t
        else:
          moving.append([t, t])
    if not len(self.car):
      notes.append("no stock logs: no speed, comma lanes or leads")
    else:
      notes.append(f"comma camera {self.comma_x:g} m ahead of the rear axle: {self.comma_x_source}")
    gone = [n for n in self.g2.missing["segments"]]
    if gone:
      notes.append("minutes missing: " + ", ".join(map(str, gone)))
    self.core = {"duration_s": end, "t0_ns": t0, "cameras": cameras, "moments": moments, "panes": PANES, "notes": notes,
                 "moving": moving, "missing": missing}
    self.data = {"car": car_rel}
    self.decoders = {v: Decoder(self, v) for v in cameras}

  # ---- tables
  def body(self, n):
    """model outputs and comma messages of minute n."""
    if n in self._bodies:
      self._bodies.move_to_end(n)
      return self._bodies[n]
    seg = self.g2.segments.get(n)
    if seg is None:
      return None
    d = os.path.join(self.cache, "g1")
    sig = self._sigs[n]
    body = _load(os.path.join(d, f"body_{n}.pkl"), sig)
    if body is None:
      head, body = _extract(seg)
      _save(os.path.join(d, f"body_{n}.pkl"), sig, body)
    self._bodies[n] = body
    while len(self._bodies) > BODIES:
      self._bodies.popitem(last=False)
    return body

  def own_car(self, view, front_x=None, rear_x=None):
    """-> (the service's `ownmask.OwnCar` of this camera, its outline, its front / rear edge line), or None without a calibration.
    front_x, rear_x: the edges of our car the run used (else the profile's car)."""
    model = self.models.get(view)
    if model is None:
      return None
    key = (view, front_x, rear_x)
    if key not in self._own:
      own = ownmask.build(model, np.c_[model.rotation(), np.array(model.position)], self.side,
                          self.ego_front if front_x is None else front_x, self.ego_rear if rear_x is None else rear_x)
      self._own[key] = (own, own.outline(), own.bumper_line())
    return self._own[key]

  def outputs(self, view, i):
    """(detections or None, lane lines or None) of picture i: same camera and same frame id, never by time."""
    pic = self.core["cameras"][view]["pictures"][i]
    key = (self.side, self.cams[view]["wire"], pic[4])
    out = [None, None]
    for n in (pic[1], pic[1] + 1, pic[1] - 1):       # an output can be logged in the next minute
      body = self.body(n)
      if body is None:
        continue
      for k, name in enumerate(("det", "lane")):
        if out[k] is None:
          out[k] = body[name].get(key)
      if out[0] is not None and out[1] is not None:
        break
    return out

  def message(self, kind, t, limit=0.1):
    """the "mdl" / "radar" / "points" message nearest to comma time t, at most `limit` away."""
    best = None
    for a, b, n in self.spans:
      if a - limit <= t <= b + limit:
        rows = self.body(n)[kind]
        i = bisect.bisect_left(rows, t, key=lambda r: r[0])
        for j in (i - 1, i):
          if 0 <= j < len(rows) and abs(rows[j][0] - t) <= limit and (best is None or abs(rows[j][0] - t) < abs(best[0] - t)):
            best = rows[j]
    return best

  def speed(self, t):
    """m/s at t seconds since time zero, None outside the stock logs."""
    e = self.ego(t + self.t0)
    return None if e is None else e[0]

  def ego(self, at):
    """(speed, turn rate) of our car at comma time `at`."""
    c = self.car
    if not len(c) or at < c[0, 0] - 0.5 or at > c[-1, 0] + 0.5:
      return None
    g = self.gyro
    a, b = bisect.bisect_left(g[:, 0], at - 0.05), bisect.bisect_right(g[:, 0], at + 0.05)
    return float(np.interp(at, c[:, 0], c[:, 1])), float(g[a:b, 1].mean()) if b > a else 0.0

  # ---- pictures
  def video_path(self, cam, seg):
    return os.path.join(self.g2.pod_root, f"{self.route}--{int(seg)}", self.core["cameras"][cam]["file"])

  def frame(self, cam, i):
    return self.decoders[cam].frame(i)

  def frame_rgb(self, cam, i, size=None):
    """HxWx3 uint8 (size = (w, h) scales in the video library), or None."""
    fr = self.frame(cam, i)
    if fr is None:
      return None
    if size:
      return fr.reformat(width=size[0], height=size[1], format="rgb24", interpolation="BILINEAR").to_ndarray()
    return fr.to_ndarray(format="rgb24")


def open_recording(folder, route, cache, progress=None, cancel=None):
  """index of one route; minutes not in the cache (or changed) are read from the logs."""
  folder, cache = str(folder), str(cache)
  g2 = replay.find_recording(folder, route)
  d = os.path.join(cache, "g1")
  heads, sigs = {}, {}
  numbers = sorted(g2.segments)
  for k, n in enumerate(numbers):
    if cancel and cancel():
      raise Cancelled()
    seg = g2.segments[n]
    sig = sigs[n] = _signature(seg)
    head = _load(os.path.join(d, f"head_{n}.pkl"), sig)
    if head is None:
      if progress:
        progress(k / len(numbers), f"reading minute {k + 1} of {len(numbers)}")
      head, body = _extract(seg)
      _save(os.path.join(d, f"body_{n}.pkl"), sig, body)
      _save(os.path.join(d, f"head_{n}.pkl"), sig, head)
    heads[n] = head
  has_profile = os.path.isfile(os.path.join(cache, "profile.json"))
  profile = runs.load_profile(g2, cache)
  rec = Rec(folder, g2.route, g2, cache, heads, profile, has_profile)
  rec._sigs = sigs
  if progress:
    progress(1.0, "ready")
  return rec
