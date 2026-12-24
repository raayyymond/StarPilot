"""The reference painter: the drawing commands of layers.py with PIL, and the composite picture / video (top view, two pictures, side column).

The privacy rule holds by construction: nothing here is given a position, identity, route name or clock time; the only time written is
seconds into the recording, and the video carries no metadata of ours.
"""
import bisect
import functools
import math
import os
import queue
import threading
from fractions import Fraction

import av
import matplotlib
import numpy as np
from PIL import Image, ImageDraw, ImageFont

import layers
import selfcheck
from record import Cancelled

W, H = 1920, 1080
TOP_W, PANE_W, PANE_H = 497, 960, 540
SIDE_X = TOP_W + PANE_W
CRF = 29
# name -> (width, height, x264 quality, bit/s ceiling or None).  720p: 3.4 Mbit/s is at most about 26 MB per minute
SIZES = {"1080p": (W, H, CRF, None), "720p": (1280, 720, 27, 3_400_000)}
_GAMMA = np.array([min(255, int(255 * (i / 255) ** 0.8)) for i in range(256)], np.uint8)      # night pictures, export only
_FONTS = {}


def font(size, bold=True):
  k = (size, bold)
  if k not in _FONTS:
    name = "DejaVuSans-Bold.ttf" if bold else "DejaVuSans.ttf"
    _FONTS[k] = ImageFont.truetype(os.path.join(matplotlib.get_data_path(), "fonts", "ttf", name), size)
  return _FONTS[k]


@functools.lru_cache(maxsize=4096)
def _sprite(text, colour, size):
  """outlined text drawn once (most labels stay the same for many pictures) -> (RGBA image, its offset from the text position)."""
  f = font(size)
  x0, y0, x1, y1 = (int(v) for v in f.getbbox(text, stroke_width=3))
  img = Image.new("RGBA", (max(x1 - x0, 1), max(y1 - y0, 1)))
  ImageDraw.Draw(img).text((-x0, -y0), text, font=f, fill=colour, stroke_width=3, stroke_fill=(0, 0, 0))
  return img, (x0, y0)


def label(img, xy, text, colour, size=24):
  sprite, (dx, dy) = _sprite(text, colour, size)
  img.paste(sprite, (round(xy[0]) + dx, round(xy[1]) + dy), sprite)


def polyline(draw, pts, colour, width=4, dash=None):
  """pts [(x, y)]; dash = (on, off) in pixels, running on over the corners."""
  if len(pts) < 2:
    return
  if not dash:
    draw.line(pts, fill=colour, width=width, joint="curve")
    return
  on, per, phase = dash[0], sum(dash), 0.0
  for (x0, y0), (x1, y1) in zip(pts[:-1], pts[1:]):
    n = math.hypot(x1 - x0, y1 - y0)
    s = 0.0
    while s < n:
      m = (phase + s) % per
      step = max(min((on - m) if m < on else (per - m), n - s), 0.5)
      if m < on:
        a, b = s / n, (s + step) / n
        draw.line([(x0 + (x1 - x0) * a, y0 + (y1 - y0) * a), (x0 + (x1 - x0) * b, y0 + (y1 - y0) * b)], fill=colour, width=width)
      s += step
    phase += n


def _pairs(flat):
  return list(zip(flat[0::2], flat[1::2]))


def paint(img, cmds):
  draw = ImageDraw.Draw(img)
  for c in cmds:
    kind = c[0]
    if kind == "line":
      polyline(draw, _pairs(c[1]), c[2], c[3], c[4])
    elif kind == "polygon":
      pts = _pairs(c[1])
      if c[2]:
        draw.polygon(pts, fill=c[2])
      if c[3]:
        draw.line(pts + pts[:2], fill=c[3], width=c[4], joint="curve")
    elif kind == "circle":
      _, x, y, r, colour = c[:5]
      draw.ellipse([x - r, y - r, x + r, y + r], fill=colour)
    elif kind == "text":
      label(img, (c[1], c[2]), c[3], c[4], c[5])


def paint_pane(img, moment, pane, names):
  for layer in layers.LAYERS:
    if layer["name"] in names:
      paint(img, moment["layers"].get(layer["name"], {}).get(pane, []))


# ---------------------------------------------------------------- side column
def side_column(draw, rec, moment, names, comma_input=False, stale="", calcheck=""):
  x = 18
  draw.text((x, 14), f"t = {moment['t']:.1f} s", font=font(52), fill=(255, 255, 255))
  v = moment["info"]["speed"]
  draw.text((x, 80), "no speed" if v is None else f"{v:.1f} m/s", font=font(52), fill=(255, 255, 255))
  if v is not None:
    draw.text((x, 142), f"{v * 3.6:.0f} km/h  {v * 2.23694:.0f} mph", font=font(32), fill=(200, 200, 200))
  state = moment["info"]["zone"] or "no data"
  col = {"occupied": (210, 40, 40), "free": (30, 130, 60)}.get(state, (100, 100, 100))
  draw.rounded_rectangle([x, 192, 445, 260], radius=10, fill=col)
  draw.text((x + 12, 208), f"{rec.side.upper()} ZONE: {state.upper()}", font=font(32), fill=(255, 255, 255))
  rows = names if "legend" in names else set()      # without the legend only the key rows go; what the video rests on always stays
  y = 282

  def row(key, text, kind, colour, sub=None):
    nonlocal y
    if key not in rows:
      return
    if kind == "line":
      draw.line([(x, y + 15), (x + 62, y + 15)], fill=colour, width=8)
    elif kind == "dash":
      polyline(draw, [(x, y + 15), (x + 62, y + 15)], colour, 6, (14, 10))
    elif kind == "box":
      draw.rectangle([x + 6, y + 3, x + 56, y + 28], outline=colour, width=4)
    elif kind == "faded":
      polyline(draw, [(x + 6, y + 3), (x + 56, y + 3), (x + 56, y + 28), (x + 6, y + 28), (x + 6, y + 3)], colour, 3, (8, 6))
    elif kind == "dot":
      draw.ellipse([x + 24, y + 9, x + 38, y + 23], fill=colour, outline=(255, 255, 255))
    else:
      draw.polygon([(x + 31, y + 2), (x + 45, y + 16), (x + 31, y + 30), (x + 17, y + 16)], outline=colour, width=4)
    draw.text((x + 78, y), text, font=font(27), fill=(240, 240, 240))
    y += 36
    if sub:
      draw.text((x + 78, y - 2), sub, font=font(21, False), fill=(175, 175, 175))
      y += 26 * (1 + sub.count("\n"))

  row("tracks", "tracked car", "box", layers.CLASS_COL[0], "#number, speed; tick = way")
  row("tracks", "rider / person", "box", layers.CLASS_COL[2])
  row("tracks", "not seen now", "faded", "#3c9646")
  row("tracker_lanes", "tracker lane", "line", layers.C_LANE)
  row("tracker_lanes", "tracker road edge", "line", layers.C_EDGE)
  row("comma_lanes", "comma lane", "dash", layers.C_COMMA)
  row("comma_lanes", "comma road edge", "dash", layers.C_COMMA_EDGE)
  row("comma_lead", "comma model lead", "dash", layers.C_LEAD, f"reference; p {layers.LEAD_PROB} and up")
  row("radar_state", "radarState lead", "diamond", layers.C_RADAR, "reference")
  row("radar_tracks", "raw radar point", "dot", layers.C_RADAR,
      f"{rec.n_points} radar points in this recording" if rec.n_points else "no radar points in this recording")
  row("filtered", "filtered out", "faded", layers.C_FILTERED, "lens edge / inside our car /\nbad covariance")
  row("det", "raw detection", "box", layers.C_DET, f"pictures; score {layers.DET_SCORE} and up")
  row("lane_model", "raw lane / edge", "line", layers.C_LANE, "pictures; thin, blue / orange")

  # bottom: what the comma positions rest on, then the recording's note from its profile
  lines = [(f"comma camera {rec.comma_x:g} m: {rec.comma_x_source}", (255, 200, 90), 21)] if len(rec.car) else []
  note = str(rec.profile.get("note") or "")
  if comma_input and names & {"comma_lanes", "img_tracker_lanes", "tracker_lanes"}:
    note = "Comma lanes were an input to this tracker run: agreement proves nothing. " + note
  words, cur = note.split(), ""
  for w in words:
    if cur and draw.textlength(cur + " " + w, font=font(23)) > W - SIDE_X - 2 * x:
      lines.append((cur, (255, 200, 90), 23))
      cur = w
    else:
      cur = (cur + " " + w).strip()
  if cur:
    lines.append((cur, (255, 200, 90), 23))
  if stale:
    lines.append((f"tracker run: {stale.upper()}", (255, 120, 120), 23))
  colour = (255, 80, 80) if calcheck == "failed" else (190, 190, 190) if calcheck == "no gross error" else (255, 200, 90)
  lines += [(words, colour, 27 if calcheck == "failed" else 23) for words in selfcheck.HEADLINE.get(calcheck, ())]
  yy = H - 8
  for text, colour, size in reversed(lines):
    yy -= size + 8
    draw.text((x, yy), text, font=font(size), fill=colour)


# ---------------------------------------------------------------- composite
def compose(rec, moment, names, comma_input=False, stale="", calcheck=""):
  """the 1920x1080 picture of one moment (layers.moment) with these layers."""
  names = set(names)
  img = Image.new("RGB", (W, H), (18, 18, 20))
  top = Image.new("RGB", (TOP_W, H), (28, 30, 34))
  paint_pane(top, moment, "top", names)
  if moment["messages"]["top"] and "tracks" in names:
    label(top, (90, 500), moment["messages"]["top"], "#ff7878", 26)
  img.paste(top, (0, 0))
  for view, y0, words in (("front", 0, "(looks forward)"), ("rear", PANE_H, "(looks backward)")):
    info = moment["info"].get(view)
    arr = rec.frame_rgb(view, info["i"], (PANE_W, PANE_H)) if info and "pictures" in names else None
    lost = info is None or (arr is None and "pictures" in names)
    if arr is not None:
      pane = Image.fromarray(_GAMMA[arr])
    else:
      pane = Image.new("RGB", (PANE_W, PANE_H), (40, 0, 0) if lost else (0, 0, 0))
    if not lost:
      paint_pane(pane, moment, view, names)
    label(pane, (10, 6), f"{view.upper()}  {words}" + (": NO PICTURE" if lost else ""), "#ffffff", 32)
    img.paste(pane, (TOP_W, y0))
  draw = ImageDraw.Draw(img)
  draw.line([(TOP_W, PANE_H), (SIDE_X, PANE_H)], fill=(255, 255, 255), width=3)
  label(img, (80, 6), "TOP VIEW, forward = up", "#ffffff", 24)
  side = Image.new("RGB", (W - SIDE_X, H), (18, 18, 20))
  side_column(ImageDraw.Draw(side), rec, moment, names, comma_input, stale, calcheck)
  img.paste(side, (SIDE_X, 0))
  return img


def _comma_input(stats):
  return bool(stats and (stats.get("settings") or {}).get("comma_lanes"))


def render(rec, i, names, steps=None, stats=None, raw=False, zoom=1.0):
  """moment i as a picture."""
  return compose(rec, layers.moments(rec, i, 1, steps, stats, raw, zoom)[0], names, _comma_input(stats), (stats or {}).get("stale", ""),
                 selfcheck.verdict(stats.get("selfcheck")) if stats else "")


def export(rec, t0, t1, names, steps, path, fps=20, progress=None, cancel=None, stats=None, raw=False, size="1080p", zoom=1.0):
  """t0 .. t1 as an H.264 mp4, silent; progress(fraction, text), cancel() -> True stops with record.Cancelled.
  size "720p": 1280x720 with the bit rate held down (SIZES), for sending to someone."""
  times = [m[0] for m in rec.core["moments"]]
  n = max(1, int(round((t1 - t0) * fps)))
  w, h, crf, rate = SIZES[size]
  last, frame = None, None
  todo = queue.Queue(maxsize=4)
  failed = []

  def encode(c, s):                                  # its own thread: drawing the next picture and encoding this one run side by side
    try:
      for yuv, k in iter(todo.get, None):
        f = av.VideoFrame.from_ndarray(yuv, format="yuv420p")
        f.pts, f.time_base = k, Fraction(1, fps)
        for p in s.encode(f):
          c.mux(p)
      for p in s.encode():
        c.mux(p)
    except Exception as ex:
      failed.append(ex)
      while todo.get() is not None:
        pass

  with av.open(path, "w", format="mp4", options={"movflags": "faststart"}) as c:
    s = c.add_stream("libx264", rate=fps)
    s.width, s.height, s.pix_fmt = w, h, "yuv420p"
    s.options = {"crf": str(crf), "preset": "veryfast", "threads": "2"}
    if rate:
      s.options.update(maxrate=str(rate), bufsize=str(rate))
    worker = threading.Thread(target=encode, args=(c, s), daemon=True)
    worker.start()
    try:
      for k in range(n):
        if failed:
          break
        if cancel and cancel():
          raise Cancelled()
        t = t0 + k / fps
        j = bisect.bisect_left(times, t)
        i = min((x for x in (j - 1, j) if 0 <= x < len(times)), key=lambda x: abs(times[x] - t))
        if i != last:
          img = av.VideoFrame.from_image(render(rec, i, names, steps, stats, raw, zoom))
          last, frame = i, img.reformat(width=w, height=h, format="yuv420p", interpolation="BICUBIC").to_ndarray()
        todo.put((frame, k))
        if progress:
          progress((k + 1) / n, f"picture {k + 1} of {n}")
    finally:
      todo.put(None)
      worker.join()
    if failed:
      raise failed[0]
