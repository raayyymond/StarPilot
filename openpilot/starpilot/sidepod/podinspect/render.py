"""The frame view: find the access unit of a camera nearest a time, decode it, draw detections / lanes / tracks on it.

HEVC files go through the fork's `FrameReader` (ffmpeg); any other codec falls back to PyAV, so the library does not
depend on the codec the pods are set to. Picture and overlays are plain RGB arrays / PIL images; the CLI saves PNG, the
Galaxy page asks for JPEG.
"""
import bisect
import io
import json
import os
from collections import OrderedDict

import numpy as np

from openpilot.starpilot.sidepod.podinspect.store import (CAMS, InspectError, cam_of, load_segment, positions, route_t0,
                                                              uncalibrated_terms, video_path)

LANE_COLORS = {"lane": (0, 220, 255), "roadEdge": (255, 150, 0)}
DET_COLOR, TRACK_COLOR = (60, 255, 80), (255, 60, 220)


class _Hevc:
  def __init__(self, path):
    from openpilot.tools.lib.framereader import FrameReader
    self.fr = FrameReader(path)
    self.w, self.h, self.n = self.fr.w, self.fr.h, self.fr.frame_count
    self.starts = self.fr.decoder.index[:-1, 1].astype(np.int64)   # byte offset of the first slice of each frame

  def index_for(self, offset, length, rank):
    i = int(np.searchsorted(self.starts, offset + length, "left")) - 1
    return i if 0 <= i < self.n and self.starts[i] >= offset - 2 else None

  def get(self, i):
    return self.fr.get(i)


class _Av:
  """Any other codec: decode the whole file once with PyAV (small files; this is the fallback path)."""

  def __init__(self, path):
    import av
    with av.open(path) as c:
      self.frames = [f.to_ndarray(format="rgb24") for f in c.decode(video=0)]
    self.n = len(self.frames)
    self.h, self.w = self.frames[0].shape[:2] if self.n else (0, 0)

  def index_for(self, offset, length, rank):
    return rank if rank < self.n else None

  def get(self, i):
    return self.frames[i]


_READERS = OrderedDict()


def open_video(path):
  st = os.stat(path)
  key = (path, st.st_mtime_ns, st.st_size)
  if key not in _READERS:
    _READERS[key] = _Hevc(path) if path.endswith(".hevc") else _Av(path)
    while len(_READERS) > 6:
      _READERS.popitem(last=False)
  _READERS.move_to_end(key)
  return _READERS[key]


# ---- locating -----------------------------------------------------------------------------------------------------

def _rows(sel, segs, kind, pod_side, cam):
  out = []
  for s in segs:
    if s in sel.dirs and sel.log_path(s):
      out += [r for r in load_segment(sel, s).rows if r["k"] == kind and r["side"] == pod_side and r["cam"] == cam]
  return out


def _segment_for(sel, t_abs):
  """Index (into sel.segs) of the segment whose messages contain t_abs, walking from a guess of one minute each."""
  i = min(len(sel.segs) - 1, max(0, int((t_abs - route_t0(sel)) // 60_000_000_000) - sel.segs[0]))
  for _ in range(len(sel.segs)):
    d = load_segment(sel, sel.segs[i])
    if d.t_first is None:
      return i
    if t_abs < d.t_first and i > 0:
      i -= 1
    elif t_abs > d.t_last and i < len(sel.segs) - 1:
      i += 1
    else:
      return i
  return i


def locate(sel, cam, t_rel):
  """The nearest picture of camera `cam` (lf / lr / rf / rr) to route time t_rel (s): its rows and neighbours."""
  if cam not in CAMS:
    raise InspectError("bad_camera", f"camera must be one of {', '.join(CAMS)}")
  side, c = cam_of(cam, positions(sel))
  t_abs = route_t0(sel) + int(t_rel * 1e9)
  i = _segment_for(sel, t_abs)
  near = [s for s in sel.segs[max(0, i - 1):i + 2]]
  vids = [r for r in _rows(sel, near, "video", side, c)]
  frames = _rows(sel, near, "frame", side, c)
  key = lambda r: r["mid"] if r["conv"] and r["mid"] else r["t"]   # noqa: E731
  vids_ok = [r for r in vids if r["written"]]
  pool = vids_ok or frames
  if not pool:
    raise InspectError("no_frames", f"no {cam} frames near t={t_rel}s")
  pool.sort(key=key)
  keys = [key(r) for r in pool]
  j = bisect.bisect_left(keys, t_abs)
  j = min(range(max(0, j - 1), min(len(pool), j + 1)), key=lambda x: abs(keys[x] - t_abs))
  row = pool[j]
  same = [f for f in frames if f["fid"] == row["fid"] and f["pod"] == row["pod"]]   # ids repeat after a pod restart
  frow = min(same, key=lambda f: abs(f["t"] - row["t"])) if same else None
  return {"row": row, "frame_row": frow, "pool": pool, "keys": keys, "index": j, "t0": route_t0(sel),
          "video_rows": vids_ok, "near_segs": near, "has_video": bool(vids_ok), "key": key}


def _calibration(path, cam):
  """Optional pinhole calibration (--calib FILE): {"cameras": {"lf": {"K": 3x3, "T_cam_to_vehicle": 3x4}, ...}}.
  Sensor pixels, vehicle frame as podTracks. The device's per-serial calibration files are not read here."""
  try:
    with open(path) as f:
      return json.load(f).get("cameras", {}).get(cam)
  except (OSError, ValueError):
    return None


def project_track(calib, tr):
  """Footprint of one published track, projected to pixels; None if it is behind the camera."""
  K = np.asarray(calib["K"], float)
  T = np.asarray(calib["T_cam_to_vehicle"], float)
  R, t = T[:, :3], T[:, 3]
  c, s = np.cos(tr["heading"]), np.sin(tr["heading"])
  pts = []
  for dx, dy in ((1, 1), (1, -1), (-1, -1), (-1, 1)):
    lx, ly = dx * tr["length"] / 2, dy * tr["width"] / 2
    p = np.array([tr["x"] + c * lx - s * ly, tr["y"] + s * lx + c * ly, 0.0])
    pc = R.T @ (p - t)
    if pc[2] < 0.3:
      return None
    pts.append((K[0, 0] * pc[0] / pc[2] + K[0, 2], K[1, 1] * pc[1] / pc[2] + K[1, 2]))
  return pts


# ---- rendering ----------------------------------------------------------------------------------------------------

def _meta(loc, cam):
  row, frow, t0 = loc["row"], loc["frame_row"], loc["t0"]
  j, keys = loc["index"], loc["keys"]
  meta = {"cam": cam, "pod": row["pod"], "side": CAMS[cam][0], "frame_id": row["fid"], "video": False, "overlays": {}, "notes": [],
          "t": round((loc["key"](row) - t0) / 1e9, 6),
          "prev_t": round((keys[j - 1] - t0) / 1e9, 6) if j > 0 else None,
          "next_t": round((keys[j + 1] - t0) / 1e9, 6) if j + 1 < len(keys) else None}
  if frow:
    meta.update(sync=frow["sync"], sync_bound_us=round(frow["bound"] / 1e3, 1), exposure_us=frow["exp_us"], width=frow["w"], height=frow["h"],
                stamp_bound_us=round(frow.get("sbound", 0) / 1e3, 1), time_flags=frow.get("tflags", 0),
                not_calibrated=uncalibrated_terms(frow.get("tflags", 0)))
  # the row shown (frame, detections, lanes or video) has its own timeFlags: its stamps are not the frame message's
  meta.update(row_kind=row["k"], row_time_flags=row.get("tflags", 0), row_not_calibrated=uncalibrated_terms(row.get("tflags", 0)))
  return meta


def frame_info(sel, cam, t_rel):
  """Which frame is nearest t_rel, and its neighbours' times; nothing is decoded."""
  loc = locate(sel, cam, t_rel)
  meta = _meta(loc, cam)
  meta["video"] = loc["has_video"]
  return meta


def render_frame(sel, cam, t_rel, overlays=("dets", "lanes"), width=None, calib_path=None, tracks=None):
  """-> (PIL image, meta dict). `tracks`: list of track dicts of that moment (for the projected overlay)."""
  from PIL import Image, ImageDraw
  loc = locate(sel, cam, t_rel)
  row, frow = loc["row"], loc["frame_row"]
  side, c = cam_of(cam, positions(sel))
  meta = _meta(loc, cam)
  notes = meta["notes"]
  img = None
  if loc["has_video"] and row["k"] == "video":
    path = video_path(sel, row["segnum"], side, c, row["codec"])
    meta.update(segment=row["segnum"], file=os.path.basename(path or ""), offset=row["offset"], length=row["length"])
    if path and os.path.isfile(path):
      try:
        vid = open_video(path)
        rank = sum(1 for v in loc["video_rows"] if v["segnum"] == row["segnum"] and v["offset"] < row["offset"])
        idx = vid.index_for(row["offset"], row["length"], rank)
        if idx is None:
          notes.append("video index does not contain this access unit")
        else:
          img = Image.fromarray(vid.get(idx))
          meta.update(video=True, frame_index=int(idx))
      except Exception as e:   # a damaged file must not take the page down
        notes.append(f"video could not be decoded: {type(e).__name__}")
    else:
      notes.append(f"video file {os.path.basename(path or '?')} is missing")
  elif not loc["has_video"]:
    notes.append("no video index for this camera")
  fw = (frow or {}).get("w") or (img.width if img else 320)
  fh = (frow or {}).get("h") or (img.height if img else 208)
  if img is None:
    img = Image.new("RGB", (fw, fh), (40, 40, 40))
  if width and width != img.width:
    img = img.resize((int(width), max(1, round(img.height * width / img.width))), Image.BILINEAR)
  sx, sy = img.width / fw, img.height / fh
  d = ImageDraw.Draw(img)
  seg_data = None
  need_payload = any(o in overlays for o in ("dets", "lanes"))
  if need_payload:
    for s in loc["near_segs"]:
      sd = load_segment(sel, s, keep_events=True)
      if any(r["k"] in ("det", "lane") and r["fid"] == row["fid"] and r["pod"] == row["pod"] and r["cam"] == c for r in sd.rows):
        seg_data = sd
        break
  if "dets" in overlays:
    dets = seg_data.payload("det", row["pod"], c, row["fid"]) if seg_data else None
    meta["overlays"]["dets"] = None if dets is None else len(dets)
    for det in dets or []:
      kp = [(x * sx, y * sy) for x, y, _ in det["kp"]]
      d.polygon(kp[:4], outline=DET_COLOR)
      d.ellipse([kp[4][0] - 2, kp[4][1] - 2, kp[4][0] + 2, kp[4][1] + 2], outline=DET_COLOR)
      for (x, y), (_, _, vis) in zip(kp, det["kp"]):
        d.rectangle([x - 1, y - 1, x + 1, y + 1], fill=DET_COLOR if vis > 0.5 else (255, 255, 0))
      d.text((kp[0][0] + 3, kp[0][1] - 11), f"{det['cls']} {det['score']:.2f}", fill=DET_COLOR)
    if dets is None:
      notes.append("no detections message for this frame")
  if "lanes" in overlays:
    lanes = seg_data.payload("lane", row["pod"], c, row["fid"]) if seg_data else None
    meta["overlays"]["lanes"] = None if lanes is None else len(lanes)
    for ln in lanes or []:
      pts = [(x * sx, y * sy) for x, y in zip(ln["xs"], ln["ys"])]
      if len(pts) > 1:
        d.line(pts, fill=LANE_COLORS.get(ln["kind"], (255, 255, 255)), width=2)
    if lanes is None:
      notes.append("no lanes message for this frame")
  if "tracks" in overlays:
    cal = _calibration(calib_path, cam) if calib_path else None
    n = 0
    if cal and tracks:
      for tr in tracks:
        pts = project_track(cal, tr)
        if pts:
          d.polygon([(x * sx, y * sy) for x, y in pts], outline=TRACK_COLOR)
          n += 1
      meta["overlays"]["tracks"] = n
    else:
      meta["overlays"]["tracks"] = None
      notes.append("tracks not projected: " + ("no tracks at this time" if cal else "no calibration (use --calib FILE)"))
  label = f"{cam} #{row['fid']} t={meta['t']:.3f}s" + (f" {frow['sync']} +-{frow['bound'] / 1e3:.0f}us" if frow else "")
  d.text((3, img.height - 12), label, fill=(255, 255, 255))
  return img, meta


def encode(img, fmt="png", quality=80):
  buf = io.BytesIO()
  if fmt in ("jpg", "jpeg"):
    img.save(buf, "JPEG", quality=quality)
  else:
    img.save(buf, "PNG")
  return buf.getvalue()
