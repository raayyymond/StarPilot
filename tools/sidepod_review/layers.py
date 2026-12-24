"""What is drawn at one moment, as a list of drawing commands per layer and pane (CONTRACT.md, "Drawing commands").

A layer is `layer(canvas, d, view)`: moment data in, calls on the canvas out.  Nothing here touches pixels, so the page (web/paint.js) and
the export (paint.py) draw exactly the same things.  Coordinates are pane pixels (record.PANES), vehicle frame x forward / y left from
the rear axle, times seconds since time zero.
"""
import bisect
import math

import numpy as np

import selfcheck

from replay import EDGE_FRAC                          # the replay's lens-edge filter
from replay import podtrackd

RADAR_TO_CAMERA = 1.52             # openpilot radard.py: dRel of a vision lead is the model's x minus this
MATCH_S = 0.1                      # tracker step / comma message this close to the picture, else the layer is empty
DET_SCORE, LINE_SCORE, COMMA_PROB, COMMA_EDGE_STD, LEAD_PROB = 0.2, 0.5, 0.3, 4.0, 0.2
TRACK_X0 = -20.0                   # tracker lanes: one value per metre from here

CLASS_NAMES = ["car", "truck", "rider", "person", "2-wheeler"]
CLASS_COL = ["#46ff5a", "#beff00", "#ff78ff", "#ff50be", "#aa8cff"]
DET_CLASS = {"car": "car", "largeVehicle": "truck", "rider": "rider", "pedestrian": "person", "parkedTwoWheeler": "2-wheeler"}
C_DET, C_LANE, C_EDGE = "#ffeb00", "#00cdff", "#ff8c00"
C_COMMA, C_COMMA_EDGE, C_LEAD, C_RADAR = "#ebebeb", "#ff5a78", "#ff5aff", "#ff2828"
C_FILTERED = "#9696a5"
C_OWN = "#ff28d2"


def _layer(name, panes, label, group, default=True):
  return {"name": name, "panes": panes, "label": label, "group": group, "default": default}


CAMS = ["front", "rear"]
# the order here is the draw order
LAYERS = [
  _layer("pictures", CAMS, "camera pictures", "Pictures"),
  _layer("grid", ["top"], "metre grid", "Top view"),
  _layer("tracker_lanes", ["top"], "tracker lanes", "Top view"),
  _layer("comma_lanes", ["top"], "comma lanes", "Reference"),
  _layer("ego", ["top"], "our car", "Top view"),
  _layer("comma_lead", ["top"], "comma model lead", "Reference"),
  _layer("radar_state", ["top"], "radarState leads", "Reference", False),
  _layer("filtered", ["front", "rear", "top"], "what the replay filters remove", "Top view"),
  _layer("tracks", ["top"], "tracks", "Top view"),
  _layer("radar_tracks", ["top"], "raw radar", "Reference", False),
  _layer("lane_model", CAMS, "lanes", "Pictures"),
  _layer("det", CAMS, f"detections (score {DET_SCORE} and up)", "Pictures"),
  _layer("own_mask", CAMS, "our own car: outline and ignored boxes", "Pictures"),
  _layer("img_tracker_lanes", CAMS, "tracker lanes", "Pictures", False),
  _layer("img_leads", CAMS, "comma leads", "Pictures", False),
  _layer("img_tracks", CAMS, "tracks", "Pictures"),
  _layer("legend", ["top"], "legend (export)", "Top view"),
]


def shade(colour, f):
  return "#" + "".join(f"{int(int(colour[i:i + 2], 16) * f):02x}" for i in (1, 3, 5))


def _n(v):
  return round(float(v), 1)


class Canvas:
  """collects the commands of one layer on one pane."""

  def __init__(self):
    self.cmds = []

  def line(self, points, colour, width, dash=None, ref=None):
    """polyline through (x, y) points; None breaks it."""
    run = []
    for p in [*points, None]:
      if p is not None:
        run += [_n(p[0]), _n(p[1])]
        continue
      if len(run) >= 4:
        self.cmds.append(["line", run, colour, width, list(dash) if dash else None, ref])
      run = []

  def polygon(self, points, fill=None, outline=None, width=1, ref=None):
    self.cmds.append(["polygon", [_n(v) for p in points for v in p], fill, outline, width, ref])

  def circle(self, x, y, r, colour, ref=None):
    self.cmds.append(["circle", _n(x), _n(y), r, colour, ref])

  def text(self, x, y, string, colour, size, ref=None):
    self.cmds.append(["text", _n(x), _n(y), string, colour, size, ref])


ZOOMS = (1.0, 1.5, 2.0, 3.0)          # how much further out the top view can look
ZOOM_MAX = 4.0


class TopView:
  """vehicle metres -> pixels of the top pane.  zoom 1: 15 m left .. 8 m right, 20 m behind .. 30 m ahead; zoom n shows n times as
  far in every direction, with our car at the same place in the pane."""
  w, h = 497, 1080

  def __init__(self, zoom=1.0):
    zoom = min(max(float(zoom), 1.0), ZOOM_MAX)
    self.zoom = zoom
    self.ox, self.oy = 15.0 * self.h / 50.0, 30.0 * self.h / 50.0        # the pane pixel of the rear-axle centre
    self.s = self.h / 50.0 / zoom
    self.x_lo, self.x_hi = (self.oy - self.h) / self.s, self.oy / self.s
    self.y_lo, self.y_hi = (self.ox - self.w) / self.s, self.ox / self.s

  def px(self, x, y):
    return (self.ox - y * self.s, self.oy - x * self.s)

  def inside(self, x, y):
    return self.x_lo < x < self.x_hi and self.y_lo < y < self.y_hi


class CamView:
  """camera pane: source pixels, or vehicle points projected with the calibration."""

  def __init__(self, model, w=960, h=540):
    self.model, self.w, self.h = model, w, h
    self.sx, self.sy = (w / 1920, h / 1080) if model is None else (w / model.width, h / model.height)
    if model is not None:
      self.R, self.p0 = model.rotation(), np.array(model.position)
      self.lim = math.radians(model.lens.max_field_deg)

  def src(self, u, v):
    return (u * self.sx, v * self.sy)

  def points(self, pts):
    """[(x, y[, z]) or None] -> [pane pixel or None]; None outside the lens field or far off the picture."""
    out = [None] * len(pts)
    if self.model is None:
      return out
    idx = [i for i, p in enumerate(pts) if p is not None]
    if not idx:
      return out
    a = np.array([(*pts[i], 0.0)[:3] for i in idx], np.float64)
    r = (a - self.p0) @ self.R
    rxy = np.hypot(r[:, 0], r[:, 1])
    theta = np.arctan2(rxy, r[:, 2])
    lens, m = self.model.lens, self.model
    k = np.where(rxy < 1e-12, 0.0, m._theta_d(theta) / np.maximum(rxy, 1e-12))
    u, v = lens.fx * k * r[:, 0] + lens.cx, lens.fy * k * r[:, 1] + lens.cy
    ok = (theta <= self.lim) & (u > -50) & (u < m.width + 50) & (v > -50) & (v < m.height + 50)
    for j, i in enumerate(idx):
      if ok[j]:
        out[i] = (float(u[j]) * self.sx, float(v[j]) * self.sy)
    return out

  def point(self, x, y, z=0.0):
    return self.points([(x, y, z)])[0]

  def visible(self, p):
    return p is not None and 0 <= p[0] < self.w and 0 <= p[1] < self.h


def rect_corners(x, y, heading, length, width, step=2):
  c, s = math.cos(heading), math.sin(heading)
  base = [(length / 2, width / 2), (length / 2, -width / 2), (-length / 2, -width / 2), (-length / 2, width / 2), (length / 2, width / 2)]
  pts = []
  for (a0, b0), (a1, b1) in zip(base[:-1], base[1:]):
    for f in np.linspace(0, 1, step):
      a, b = a0 + (a1 - a0) * f, b0 + (b1 - b0) * f
      pts.append((float(x + a * c - b * s), float(y + a * s + b * c)))
  return pts


# ---------------------------------------------------------------- camera layers
def lead_position(sample, source, comma_x, front):
  """-> (x of the lead's rear, y left, speed, p, "vision" or "radar") in our frame.  Model lead: camera position on our car + model x.
  radarState from vision: comma_x + dRel + 1.52 (the same car, one position); from radar: front bumper + dRel."""
  if source == "model":
    _, p, x, y, v = sample
    return comma_x + x, -y, v, p, "vision"
  _, p, d_rel, y_rel, v, radar = sample
  if radar:
    return front + d_rel, y_rel, v, p, "radar"
  return comma_x + d_rel + RADAR_TO_CAMERA, y_rel, v, p, "vision"


def layer_det(c, filtered, d, view, pane):
  circle = d["circle"]
  for j, (cls, score, kx, ky) in enumerate(d["det"] or []):
    if score < DET_SCORE or len(kx) < 4:
      continue
    gone = bool(d["edge_mask"] and circle and len(kx) == 5 and math.hypot(kx[4] - circle[0], ky[4] - circle[1]) > EDGE_FRAC * circle[2])
    cv, col, ref = (filtered, C_FILTERED, f"det:{pane}:{j}") if gone else (c, C_DET, f"det:{pane}:{j}")
    q = [view.src(u, v) for u, v in zip(kx[:4], ky[:4])]
    cv.line(q + [q[0]], col, 2, (6, 5) if gone else None, ref)
    if len(kx) == 5:
      cv.circle(*view.src(kx[4], ky[4]), 3, col, ref)
    x, y = min(p[0] for p in q), max(p[1] for p in q)
    cv.text(x, y + 1, f"{DET_CLASS.get(cls, cls)} {score:.2f}" + (" lens edge" if gone else ""), col, 16 if gone else 18, ref)
    d["refs"][ref] = {"class": DET_CLASS.get(cls, cls), "score": round(float(score), 3), "camera": pane, "frame_id": d["frame_id"],
                      "lens_edge": gone}


def layer_own_mask(c, d, view):
  """the outline of our own car and, over the detections, the boxes the service ignores (its own rule, `ownmask.OwnCar.ignores`)."""
  if d["own"] is None:
    return
  own, outline, bumper = d["own"]
  for line in outline:
    c.line([view.src(u, v) for u, v in line], C_OWN, 6)
  for line in bumper:
    c.line([view.src(u, v) for u, v in line], C_OWN, 3, (14, 9))
  circle, n = d["circle"], 0
  for cls, score, kx, ky in d["det"] or []:
    if score < DET_SCORE or len(kx) != 5 or not own.ignores(podtrackd.CLASSES.get(cls), kx, ky):
      continue
    if d["edge_mask"] and circle and math.hypot(kx[4] - circle[0], ky[4] - circle[1]) > EDGE_FRAC * circle[2]:
      continue                                       # already removed at the lens edge: it never reaches the rule
    n += 1
    q = [view.src(u, v) for u, v in zip(kx[:4], ky[:4])]
    c.line(q + [q[0]], C_OWN, 5, (10, 6))
    c.circle(*view.src(kx[4], ky[4]), 6, C_OWN)
    x, y = min(p[0] for p in q), min(p[1] for p in q)
    c.text(min(max(x, 0), view.w - 170), min(max(y - 24, 0), view.h - 24), "ON OUR CAR", C_OWN, 22)
  if outline:
    c.text(8, view.h - 30, f"outline of our car; {n} box{'' if n == 1 else 'es'} ignored", C_OWN, 20)


def own_car_of(rec, view, stats):
  """the outline to draw with a run: none for a stored run computed without the rule (also one from before it existed); no run: the rule as
  the comma would apply it."""
  if stats is None:
    return rec.own_car(view)
  if not stats.get("own_mask", False):
    return None
  return rec.own_car(view, stats.get("own_car_bumper_x"), stats.get("own_car_rear_x"))


def layer_lane_model(c, d, view):
  for kind, score, xs, ys in d["lane"] or []:
    if score >= LINE_SCORE:
      col = C_LANE if kind == "lane" else C_EDGE
      pts = [view.src(u, v) for u, v in zip(xs, ys)]
      c.line(pts, col, 3)
      if pts:
        c.text(*pts[len(pts) // 2], "lane" if kind == "lane" else "edge", col, 18)


def in_box(box, x, y):
  return box[0] <= x <= box[1] and abs(y) < box[2]


def removed_tracks(step):
  """[(track, why)] the replay took out of this step's tracks (runs computed before they were stored have none)."""
  if step is None:
    return []
  return [(q, why) for key, why in (("tr_removed", "filtered"), ("tr_dropped", "bad covariance")) for q in step.get(key, ())]


def track_ref(d, q, why=None):
  tid, x, y, hd, ln, wd, spd, p_exist, cls = q[:9]
  ref = {"id": int(tid), "class": CLASS_NAMES[min(int(cls), len(CLASS_COL) - 1)], "x": round(float(x), 2), "y": round(float(y), 2),
         "heading": round(float(hd), 3), "speed": round(float(spd), 2), "length": round(float(ln), 2),
         "width": round(float(wd), 2), "p_exist": round(float(p_exist), 3), "state": str(q[9]),
         "seen_by": [str(s) for s in q[10]] if isinstance(q[10], (tuple, list)) else [],
         "shift_s": round(d["step"]["shift"][0], 3)}
  if len(q) > 12:
    ref.update(sigma_x=round(float(q[11]), 2), sigma_y=round(float(q[12]), 2))
  if why:
    ref["removed"] = why
  d["refs"][f"track:{tid}"] = ref


def layer_img_tracks(c, filtered, d, view):
  rear, front, half = d["ego_box"]
  for q, why in [(q, None) for q in d["tracks"]] + removed_tracks(d["step"]):
    tid, x, y, hd, ln, wd, spd, _, cls = q[:9]
    gone = why is not None or in_box(d["own_car_box"], x, y)
    if why:
      track_ref(d, q, why)
    cls = min(int(cls), len(CLASS_COL) - 1)
    col = C_FILTERED if gone else CLASS_COL[cls] if q[10] else shade(CLASS_COL[cls], 0.5)
    cv, ref = filtered if gone else c, f"track:{tid}"
    pts = view.points([None if rear < p[0] < front and abs(p[1]) < half else p for p in rect_corners(x, y, hd, ln, wd, 9)])
    cv.line(pts, col, 2 if gone else 4, (8, 7) if gone else None, ref)
    ok = [p for p in pts if view.visible(p)]
    if len(ok) > 4:
      top = min(ok, key=lambda p: p[1])
      cv.text(top[0] - 20, max(top[1] - 30, 40), f"#{tid}", col, 24, ref)


def _lane_points(step, key):
  """tracker lane lines / edges of a step, moved to the picture's time: [[(x, y) or None]]."""
  out = []
  dt, v, w = step["shift"]
  for y, known in step[key]:
    pts = []
    for i, (yy, k) in enumerate(zip(y, known)):
      x = TRACK_X0 + i
      pts.append((x + (-v + w * float(yy)) * dt, float(yy) - w * x * dt) if k else None)
    out.append(pts)
  return out


def layer_img_tracker_lanes(c, d, view):
  if d["step"] is None:
    return
  for key, col in (("lanes", C_LANE), ("edges", C_EDGE)):
    for pts in _lane_points(d["step"], key):
      c.line(view.points(pts), col, 6, (24, 10))


def layer_img_leads(c, d, view):
  """both comma leads: a line under the lead's rear and a post up from it (1.4 m), where the camera sees it."""
  for leads, colour, dy, tag in ((d["model_leads"], C_LEAD, 0, "model"), (d["state_leads"], C_RADAR, 26, "state")):
    for x, y, _, text, ref in leads:
      c.line(view.points([(x, y + f) for f in np.linspace(-0.93, 0.93, 9)]), colour, 4, None, ref)
      for side in (-0.93, 0.93):
        c.line(view.points([(x, y + side, z) for z in np.linspace(0, 1.4, 8)]), colour, 3, (8, 6), ref)
      top = view.point(x, y, 1.4)
      if view.visible(top):
        c.text(top[0] - 40, max(top[1] - 30 - dy, 42), f"{tag} {x - d['front']:.0f}m p{text.split(' p')[-1]}", colour, 20, ref)


# ---------------------------------------------------------------- top-view layers
def layer_grid(c, d, view):
  step = 5 if view.zoom < 2 else 10

  def marks(lo, hi):
    return range(math.ceil((lo - 1e-6) / step) * step, int(math.floor(hi + 1e-6)) + 1, step)
  for x in marks(view.x_lo, view.x_hi):
    c.line([view.px(x, view.y_hi), view.px(x, view.y_lo)], "#505050" if x else "#828282", 1)
    c.text(6, view.px(x, 0)[1] - (24 if x > view.x_lo + 0.5 else 26), f"{x} m", "#aaaaaa", 20)
  for y in marks(view.y_lo + 2.9, view.y_hi):
    c.line([view.px(view.x_hi, y), view.px(view.x_lo, y)], "#505050", 1)
  b = (475.2, 1043.3)                                          # the scale bar keeps its place in the pane
  a = (b[0] - step * view.s, b[1])
  c.line([a, b], "#ffffff", 6)
  for p in (a, b):
    c.line([(p[0], p[1] - 10), (p[0], p[1] + 10)], "#ffffff", 4)
  c.text(a[0] + 20, a[1] + 10, f"{step} m", "#ffffff", 26)


def layer_ego(c, d, view):
  rear, front, h = d["ego_box"]
  half = [(front, 0.48 * h), (front - 0.12, 0.77 * h), (front - 0.45, 0.95 * h), (front - 1.0, h), (0.0, h), (rear + 0.45, 0.97 * h),
          (rear + 0.1, 0.81 * h), (rear, 0.54 * h)]
  body, glass = "#697382", "#283241"
  c.polygon([view.px(x, y) for x, y in half] + [view.px(x, -y) for x, y in reversed(half)], body, "#ffffff", 3)
  for x0, x1, a, b in ((front - 1.42, front - 2.17, 0.84 * h, 0.71 * h), (rear + 1.18, rear + 0.68, 0.71 * h, 0.8 * h)):
    c.polygon([view.px(x0, a), view.px(x0, -a), view.px(x1, -b), view.px(x1, b)], glass)
  for s in (1, -1):                                                          # mirrors
    c.polygon([view.px(front - 1.57, s * h), view.px(front - 1.77, s * (h + 0.2)), view.px(front - 1.92, s * (h + 0.18)),
               view.px(front - 1.82, s * h)], body)
  if d["lens"] is not None:
    p = view.px(*d["lens"])
    c.circle(*p, 7, "#000000")
    c.circle(*p, 6, C_DET)
  c.text(view.px(0.95, 0.45)[0], view.px(1.3, 0)[1], "US", "#ffffff", 24)


def layer_tracker_lanes(c, d, view):
  if d["step"] is None:
    return
  for key, col, wd in (("lanes", C_LANE, 6), ("edges", C_EDGE, 7)):
    for pts in _lane_points(d["step"], key):
      c.line([view.px(*p) if p is not None and view.x_lo - 1e-6 <= p[0] <= view.x_hi + 1e-6 else None for p in pts], col, wd)


def layer_comma_lanes(c, d, view):
  m = d["mdl"]
  if m is None:
    return
  _, x, lanes, probs, edges, stds, _ = m
  dt, v, w = d["mdl_shift"]
  keep = x <= view.x_hi
  lines = [(y, C_COMMA) for y, p in zip(lanes, probs) if p >= COMMA_PROB] + [(y, C_COMMA_EDGE) for y, s in zip(edges, stds) if s <= COMMA_EDGE_STD]
  for y, col in lines:
    pts = []
    for a, b in zip(x[keep], y[keep]):
      px, py = float(a) + d["comma_x"], -float(b)                             # model frame: y to the right
      px, py = px + (-v + w * py) * dt, py - w * px * dt
      if px <= view.x_hi:
        pts.append(view.px(px, py))
    c.line(pts, col, 4, (14, 12))


def draw_leads(c, view, d, leads, colour, row, diamond):
  for x, y, v, text, ref in leads:
    text = f"{text} {x - d['front']:.0f}m {v:.0f}m/s"
    if x > view.x_hi - 1:                       # off the top of the view: a marker at the edge, same side
      cx = min(max(view.px(view.x_hi - 1, y)[0], 20), view.w - 20)
      c.polygon([(cx, 34), (cx + 12, 54), (cx - 12, 54)], None, colour, 4, ref)
      c.text(8, 58 + row * 26, "ahead: " + text, colour, 20, ref)
      row += 1
      continue
    if diamond:
      cx, cy = view.px(x, y)
      c.polygon([(cx, cy - 14), (cx + 14, cy), (cx, cy + 14), (cx - 14, cy)], None, colour, 4, ref)
      c.text(8, cy + 2, text, colour, 20, ref)
    else:
      c.line([view.px(*p) for p in rect_corners(x + 2.4, y, 0.0, 4.8, 1.85)], colour, 4, (10, 8), ref)
      c.text(8, view.px(x + 4.8, y)[1] - 4, text, colour, 20, ref)


def layer_comma_lead(c, d, view):
  draw_leads(c, view, d, d["model_leads"], C_LEAD, 0, False)


def layer_radar_state(c, d, view):
  draw_leads(c, view, d, d["state_leads"], C_RADAR, 1, True)


def layer_radar_tracks(c, d, view):
  for tid, x, y, vrel in d["points"]:
    if view.inside(x, y):
      ref, p = f"radar:{tid}", view.px(x, y)
      c.line([p, view.px(x + 0.5 * vrel, y)], C_RADAR, 3, None, ref)
      c.circle(*p, 7, "#ffffff", ref)
      c.circle(*p, 6, C_RADAR, ref)
      d["refs"][ref] = {"id": tid, "x": round(x, 2), "y": round(y, 2), "v_rel": round(vrel, 2)}


def layer_tracks(c, filtered, d, view):
  if d["step"] is None:
    return
  for q in d["step"]["tr"]:
    tid, x, y, hd, ln, wd, spd, p_exist, cls = q[:9]
    seen = bool(q[10])
    cls = min(int(cls), len(CLASS_COL) - 1)
    col = CLASS_COL[cls] if seen else shade(CLASS_COL[cls], 0.45)
    ref = f"track:{tid}"
    pts = [view.px(*p) for p in rect_corners(x, y, hd, ln, wd)]
    track_ref(d, q)
    if in_box(d["own_car_box"], x, y):          # what the replay's own-car filter removes: faint
      draw_removed(filtered, view, d, q, "filtered")
      continue
    if seen:
      c.polygon(pts, shade(col, 0.25), None, 1, ref)
      c.line(pts, col, 4, None, ref)
    else:
      c.line(pts, col, 3, (8, 6), ref)
    centre = view.px(x, y)
    way = math.copysign(ln / 2 + 0.8, spd)
    if abs(spd) >= 1.0:       # tick: which way it moves over the ground
      c.line([centre, view.px(x + math.cos(hd) * way, y + math.sin(hd) * way)], "#ffffff" if seen else col, 4, None, ref)
    text = f"#{tid} " + ("" if cls == 0 else CLASS_NAMES[cls] + " ") + f"{abs(spd):.0f}m/s"
    if view.inside(x, y):
      c.text(min(centre[0] + 6, view.w - 120), centre[1] - 12, text, col, 22, ref)
  for q, why in removed_tracks(d["step"]):
    track_ref(d, q, why)
    draw_removed(filtered, view, d, q, why)


def draw_removed(filtered, view, d, q, why):
  tid, x, y, hd, ln, wd = q[:6]
  ref = f"track:{tid}"
  pts = [view.px(*p) for p in rect_corners(x, y, hd, ln, wd)]
  filtered.line(pts, C_FILTERED, 2, (5, 5), ref)
  filtered.text(min(pts[0][0], view.w - 120), view.px(d["ego_box"][0], 0)[1] + 4, f"#{tid} {why}", C_FILTERED, 18, ref)


# ---------------------------------------------------------------- moment data
_STEP_TIMES = {}


def _step_times(steps):
  key = id(steps)
  hit = _STEP_TIMES.get(key)
  if hit is None or hit[0] is not steps:
    _STEP_TIMES.clear()
    hit = _STEP_TIMES[key] = (steps, [s["t"] for s in steps])
  return hit[1]


def step_at(rec, steps, at, raw=False):
  """the tracker step nearest comma time `at` (at most MATCH_S away), its tracks moved to that instant (raw: as the tracker wrote
  them, no shift); None without one."""
  if not steps:
    return None
  times = _step_times(steps)
  i = bisect.bisect_left(times, at)
  near = [j for j in (i - 1, i) if 0 <= j < len(times) and abs(times[j] - at) <= MATCH_S]
  if not near:
    return None
  r = steps[min(near, key=lambda j: abs(times[j] - at))]
  dt = 0.0 if raw else at - r["t"]
  v, w = r.get("v") or 0.0, r.get("turn", r.get("yaw_rate")) or 0.0

  def move(tracks):
    return [(q[0], q[1] + (q[6] * math.cos(q[3]) - v + w * q[2]) * dt, q[2] + (q[6] * math.sin(q[3]) - w * q[1]) * dt, q[3] - w * dt,
             *q[4:]) for q in tracks]
  return dict(r, tr=move(r["tr"]), shift=(dt, v, w), **{k: move(r[k]) for k in ("tr_removed", "tr_dropped") if k in r})


def _ego_shift(rec, t_message, at, raw=False):
  if raw:
    return (0.0, 0.0, 0.0)
  e = rec.ego(at)
  return (at - t_message, *(e or (0.0, 0.0)))


def moment_data(rec, t, steps=None, stats=None, raw=False):
  """what the top view and the lead layers need at t seconds since time zero."""
  at = t + rec.t0
  step = step_at(rec, steps, at, raw)
  m = rec.message("mdl", at)
  radar = rec.message("radar", at)
  pts = rec.message("points", at)
  d = dict(t=t, step=step, mdl=m, comma_x=rec.comma_x, front=rec.ego_front, ego_box=(rec.ego_rear, rec.ego_front, rec.ego_half),
           own_car_box=rec.own_car_box, edge_mask=False if stats is None else bool(stats.get("edge_mask", True)), refs={},
           mdl_shift=(0.0, 0.0, 0.0), model_leads=[], state_leads=[], points=[], lead_text=None, lens=None)
  if rec.models:
    p = np.mean([rec.models[k].position[:2] for k in rec.models], axis=0)
    d["lens"] = (float(p[0]), float(p[1]))

  def moved(x, y, v_lead, shift):
    dt, v, w = shift
    return x + (v_lead - v + w * y) * dt, y - w * x * dt

  if m is not None:
    d["mdl_shift"] = _ego_shift(rec, m[0], at, raw)
    lead = m[6]
    if lead is not None and lead[0] >= LEAD_PROB:
      x, y, v, p, _ = lead_position((None, *lead), "model", rec.comma_x, rec.ego_front)
      x, y = moved(x, y, v, d["mdl_shift"])
      d["model_leads"] = [(x, y, v, f"model p{p:.2f}", "lead:model")]
      d["refs"]["lead:model"] = {"source": "model", "kind": "vision", "p": round(float(p), 3), "distance_m": round(x - rec.ego_front, 2),
                                 "side_m": round(y, 2), "speed": round(float(v), 2), "comma_camera": rec.comma_x_source}
      d["lead_text"] = f"lead {x - rec.ego_front:.1f} m, p {p:.2f}, vision"
  if radar is not None:
    shift = _ego_shift(rec, radar[0], at, raw)
    same = {}
    for n, dRel, yRel, v, p, is_radar in radar[1]:      # leadOne and leadTwo are often the same car: one mark, both numbers
      same.setdefault((dRel, yRel, v, p, is_radar), []).append(str(n))
    model = m[6] if m is not None else None
    for (dRel, yRel, v, p, is_radar), n in same.items():
      copy = not is_radar and model is not None and abs(model[1] - dRel - RADAR_TO_CAMERA) < 0.3 and abs(model[2] + yRel) < 0.3
      src = "radar" if is_radar else "copy of model lead" if copy else "vision"
      x, y = lead_position((None, p, dRel, yRel, v, is_radar), "radarState", rec.comma_x, rec.ego_front)[:2]
      x, y = moved(x, y, v, shift)
      ref = f"lead:state{n[0]}"
      d["state_leads"].append((x, y, v, f"state{'+'.join(n)} {src} p{p:.2f}", ref))
      d["refs"][ref] = {"source": "radarState", "kind": src, "p": round(float(p), 3), "distance_m": round(x - rec.ego_front, 2),
                        "side_m": round(y, 2), "speed": round(float(v), 2)}
  if pts is not None:
    dt = 0.0 if raw else at - pts[0]
    d["points"] = [(tid, rec.ego_front + dRel + vRel * dt, yRel, vRel) for tid, dRel, yRel, vRel in pts[1]]
  return d


TOP_LAYERS = [("grid", layer_grid), ("tracker_lanes", layer_tracker_lanes), ("comma_lanes", layer_comma_lanes), ("ego", layer_ego),
              ("comma_lead", layer_comma_lead), ("radar_state", layer_radar_state), ("tracks", None), ("radar_tracks", layer_radar_tracks)]


def moment(rec, i, t, pictures, steps=None, stats=None, raw=False, zoom=1.0):
  """one moment in the shape of CONTRACT.md "moments".  pictures = {"front": picture index or None, "rear": ...}."""
  d = moment_data(rec, t, steps, stats, raw)
  layers = {x["name"]: {p: [] for p in x["panes"]} for x in LAYERS if x["name"] not in ("pictures", "legend")}
  fault = "" if d["step"] is None else selfcheck.step_fault(d["step"])
  messages = {"front": None, "rear": None, "top": "no tracker output" if d["step"] is None else f"BROKEN OUTPUT: {fault}" if fault else None}
  speed = rec.speed(t)
  zone = None if d["step"] is None else d["step"]["zone"].get(rec.side)
  info = {"speed": None if speed is None else round(speed, 2), "zone": None if zone is None else str(zone[0]), "lead": d["lead_text"]}

  def put(name, pane, canvas):
    if canvas.cmds:
      layers[name][pane] = canvas.cmds

  filtered = Canvas()
  top = TopView(zoom)
  for name, fn in TOP_LAYERS:
    c = Canvas()
    if name == "tracks":
      layer_tracks(c, filtered, d, top)
    else:
      fn(c, d, top)
    put(name, "top", c)
  put("filtered", "top", filtered)

  for pane in ("front", "rear"):
    pi = pictures.get(pane)
    info[pane] = None
    if pi is None or pane not in rec.core["cameras"]:
      messages[pane] = "no picture"
      continue
    pic = rec.core["cameras"][pane]["pictures"][pi]
    info[pane] = {"i": pi, "frame_id": pic[4]}
    det, lane = rec.outputs(pane, pi)
    if det is None and lane is None:
      messages[pane] = "no model output for this picture"
    # tracks and comma data as they were when this picture was taken
    p = d if abs(pic[0] - t) < 1e-6 else moment_data(rec, pic[0], steps, stats, raw)
    p.update(det=det, lane=lane, frame_id=pic[4], circle=rec.cams[pane]["circle"], tracks=p["step"]["tr"] if p["step"] else [],
             refs=d["refs"], own=own_car_of(rec, pane, stats))
    model = rec.models.get(pane)
    view = CamView(model, *rec.core["panes"][pane])
    filtered = Canvas()
    for name, fn in (("lane_model", layer_lane_model), ("det", None), ("own_mask", layer_own_mask), ("img_tracker_lanes", layer_img_tracker_lanes),
                     ("img_leads", layer_img_leads), ("img_tracks", None)):
      c = Canvas()
      if name == "det":
        layer_det(c, filtered, p, view, pane)
      elif name == "img_tracks":
        if model is not None:
          layer_img_tracks(c, filtered, p, view)
      elif name == "lane_model" or model is not None:
        fn(c, p, view)
      put(name, pane, c)
    put("filtered", pane, filtered)

  return {"i": i, "t": t, "info": info, "messages": messages, "layers": layers, "refs": d["refs"]}


def moments(rec, start, n, steps=None, stats=None, raw=False, zoom=1.0):
  """moments start .. start + n - 1.  steps, stats: a tracker run (runs.load_run), or None."""
  out = []
  table = rec.core["moments"]
  for i in range(max(start, 0), min(start + n, len(table))):
    t, fi, ri = table[i]
    out.append(moment(rec, i, t, {"front": fi, "rear": ri}, steps, stats, raw, zoom))
  return out
