"""Our own car in a pod camera picture, and the rule that ignores vehicle detections lying on it (design owncar-mask, version 1).

Outline: everything inboard of the body plane, the plane through the lens parallel to the side of our car (the pod sits on the body, so
what is on the car side of that plane is our car or lies behind it).  It needs only the lens and the pod mounting angles of the
calibration in force: no car dimensions, no learning; a right pod is the mirror image.  A camera whose calibration is not usable (none,
or "pod moved": status recalibrating) has no outline and nothing is ignored.

Rule: a vehicle box (car, largeVehicle) is ignored when its centre or at least 2 of its 4 corners are on our car; a person, rider or
two-wheeler only when the centre is.  The plane also covers our own lane ahead of and behind us, and a vehicle partly in that lane can
reach into the zone (which extends behind our rear edge): a box whose centre lies on the road ahead of our front bumper (forward camera)
or behind our rear edge (rear camera) is never ignored.

A withheld box is not proof that the road is empty (`evidence_against_free`): podtrackd does not say `free` on a side while such boxes keep
reaching into its zone (both versions of the rule).

Pixels are SENSOR pixels, as the pod sends them.  The mask has 1 / SCALE of the sensor size; a point outside the picture is not on our car.
"""
from dataclasses import dataclass
from functools import lru_cache
import json
import math
import os
import stat

import numpy as np

from openpilot.starpilot.sidepod.podcal.lens import rising_end

SCALE = 4                        # sensor pixels per mask pixel
VEHICLES = (0, 1)                # car, largeVehicle (the CLASSES numbers of podtrackd)
CORNERS_ON_CAR = 2               # design: 2, not 1 (1 would ignore real cars close beside us)
CENTRE = 4                       # keypoints 0..3 are the corners, 4 is the centre
ROAD_MIN_DOWN = 0.012            # a ray must point down at least this much (unit ray z) to have a road point
# withheld boxes that reach into the zone: this many within the window stop `free` (podtrackd)
WITHHELD_SCORE = 0.3
WITHHELD_BOXES = 3
WITHHELD_WINDOW_S = 0.5


def mask_cell(u, v, width, height, shape):
  """the mask cell (row, column) of a sensor pixel, or None outside the picture.  The cell is the one whose pixel centres (4 j .. 4 j + 3)
  the point is nearest to, and a tie between two cells goes to the one nearer the middle column on both halves of the picture, so that a mirrored pixel on a
  mirrored mask gives the same answer (the right pod is the left one mirrored; rounding down did not)."""
  if not (-0.5 <= u <= width - 0.5 and 0 <= v < height):      # also False for NaN
    return None
  x = (u + 0.5) / SCALE
  j = math.floor(x) if u < 0.5 * (width - 1) else math.ceil(x) - 1
  i = math.floor((v + 0.5) / SCALE)
  return (i, min(max(j, 0), shape[1] - 1)) if i < shape[0] else None


@lru_cache(maxsize=8)
def lens_rays(width, height, fx, fy, cx, cy, k):
  """unit rays (h, w, 3) in the camera frame of the mask pixel centres; NaN where the lens model has no angle.  Once per lens."""
  u = (np.arange(width // SCALE) + 0.5) * SCALE - 0.5
  v = (np.arange(height // SCALE) + 0.5) * SCALE - 0.5
  xd, yd = np.meshgrid((u - cx) / fx, (v - cy) / fy)
  rd = np.hypot(xd, yd)

  def poly(t):
    t2 = t * t
    return t * (1 + t2 * (k[0] + t2 * (k[1] + t2 * (k[2] + t2 * k[3]))))

  end = rising_end(k)
  th = np.minimum(rd, end)
  for _ in range(20):
    t2 = th * th
    slope = 1 + t2 * (3 * k[0] + t2 * (5 * k[1] + t2 * (7 * k[2] + t2 * 9 * k[3])))
    th = np.clip(th - (poly(th) - rd) / np.maximum(slope, 1e-3), 0.0, end)
  s = np.sin(th) / np.maximum(rd, 1e-12)
  rays = np.stack([s * xd, s * yd, np.cos(th)], axis=-1)
  rays[~(np.abs(poly(th) - rd) < 1e-6)] = np.nan
  return rays


class OwnCar:
  """our own car as one camera sees it: built once per calibration of that camera."""

  def __init__(self, model, T_cam_to_vehicle, side, front_bumper_x=None, rear_bumper_x=None):
    """model: the lens (`calibration.CameraModel`); T_cam_to_vehicle: the 3 x 4 mounting in force; side: "left" / "right";
    front_bumper_x (forward camera) / rear_bumper_x (rear camera): our front and rear edge, m in the vehicle frame (`build`)."""
    T = np.asarray(T_cam_to_vehicle, float)
    self.model, self.R, self.p = model, T[:, :3], T[:, 3]
    self.sign = 1.0 if side == "left" else -1.0
    self.front_bumper_x, self.rear_bumper_x = front_bumper_x, rear_bumper_x
    self.width, self.height = model.width, model.height
    lens = model.lens
    rays = lens_rays(model.width, model.height, lens.fx, lens.fy, lens.cx, lens.cy, tuple(lens.k))
    with np.errstate(invalid="ignore"):
      self.mask = self.sign * (rays @ self.R[1]) < 0.0       # the ray goes from the lens towards the car side; False for NaN

  def road_point(self, u, v):
    """-> (x, y, lens angle) of the road point the pixel sees, or None (at or above the horizon, or beyond the lens model)."""
    return road_point(self.model, self.R, self.p, u, v)

  def on_car(self, u, v):
    c = mask_cell(u, v, self.width, self.height, self.mask.shape)
    return c is not None and bool(self.mask[c])

  def _beyond_our_ends(self, u, v):
    """True when the road point of the pixel lies ahead of our front edge (forward camera) or behind our rear edge (rear camera)."""
    front = self.front_bumper_x is not None
    edge = self.front_bumper_x if front else self.rear_bumper_x
    if edge is None:
      return False
    ray, _ = self.model.pixel_to_ray(float(u), float(v))
    d = self.R @ ray
    way = 1.0 if front else -1.0
    if not d[2] < -1e-6:                                     # at or above the horizon: infinitely far that way
      return bool(way * d[0] > 0.0)
    return bool(way * (self.p[0] + d[0] * self.p[2] / -d[2] - edge) > 0.0)

  def ignores(self, cls, kx, ky):
    """True when this detection (class number, 5 keypoint x and y in sensor pixels) is to be ignored.  Malformed arrays: False."""
    if len(kx) != 5 or len(ky) != 5:
      return False
    hit = self.on_car(kx[CENTRE], ky[CENTRE])
    if not hit and cls in VEHICLES:
      hit = sum(self.on_car(kx[i], ky[i]) for i in range(CENTRE)) >= CORNERS_ON_CAR
    if hit and self._beyond_our_ends(kx[CENTRE], ky[CENTRE]):
      return False
    return hit

  # ---- for pictures (review tool)
  def _picture_lines(self, directions):
    """vehicle-frame directions from the lens -> polylines [[(u, v), ...]] of the parts that fall inside the picture."""
    limit = min(math.radians(100.0), rising_end(tuple(self.model.lens.k)))
    lines, cur = [], []
    for d in directions:
      c = self.R.T @ d
      u, v = self.model.ray_to_pixel(c)
      if math.atan2(math.hypot(c[0], c[1]), c[2]) <= limit and 0 <= u < self.width and 0 <= v < self.height:
        cur.append((float(u), float(v)))
      else:
        lines.append(cur)
        cur = []
    lines.append(cur)
    return [p for p in lines if len(p) >= 2]

  def outline(self):
    """the edge of the masked region in sensor pixels."""
    return self._picture_lines(np.array((math.cos(a), 0.0, math.sin(a))) for a in np.radians(np.arange(-180.0, 180.5, 0.5)))

  def bumper_line(self):
    """the road line level with our front (forward camera) or rear (rear camera) edge, on the car side of the plane; [] without one."""
    edge = self.front_bumper_x if self.front_bumper_x is not None else self.rear_bumper_x
    if edge is None:
      return []
    out = [np.array((edge - self.p[0], -self.sign * y, -self.p[2])) for y in np.arange(0.0, 8.0, 0.1)]
    return self._picture_lines(d / np.linalg.norm(d) for d in out)


def road_point(model, R, p, u, v):
  """the road point (x, y, lens angle) seen by the pixel of a camera mounted at rotation R, position p, or None."""
  ray, theta = model.pixel_to_ray(float(u), float(v))
  d = R @ ray
  if not d[2] < -ROAD_MIN_DOWN:
    return None
  s = p[2] / -d[2]
  return p[0] + s * d[0], p[1] + s * d[1], theta


def evidence_against_free(own, cls, score, kx, ky, reason, side, zone):
  """True when a box the own-car filter has withheld still speaks against an empty zone: a vehicle box (score at least WITHHELD_SCORE) with a
  road corner inside the zone of `side` that is only partly ours.

  own: the `OwnCar` or `OwnCarFilter` of the camera; reason: None for the version 1 rule, else the `Verdict.reason` of the outline filter;
  zone: the ego car's `ZoneConfig`.  Our own body and door handle ("body", "handle") never count.  An "inside our car" box counts when its
  centre lies beside our side (not on our car).  Under the version 1 rule a withheld box with a corner in the zone is partly off our car by
  construction: the zone starts outboard of the body plane, so a box wholly on the car side has no corner there."""
  if own is None or cls not in VEHICLES or not score >= WITHHELD_SCORE or reason in ("", "body", "handle"):
    return False
  if len(kx) != 5 or len(ky) != 5:
    return False
  sign = 1.0 if side == "left" else -1.0
  if reason == "inside":
    g = own.road_point(kx[CENTRE], ky[CENTRE])
    if g is None or not sign * g[1] > zone.ego_half_width:
      return False
  x0, x1, (y0, y1) = zone.bsz(1 if side == "left" else -1)
  for i in range(CENTRE):
    g = own.road_point(kx[i], ky[i])
    if g is not None and x0 <= g[0] <= x1 and y0 <= g[1] <= y1:
      return True
  return False


def build(model, T_cam_to_vehicle, side, front_x, rear_x):
  """the ONE constructor with both ends of our car (service and review tool): a forward camera gets the front edge, a rear one the rear."""
  forward = bool(np.asarray(T_cam_to_vehicle, float)[0, 2] > 0.0)
  return OwnCar(model, T_cam_to_vehicle, side, front_x if forward else None, None if forward else rear_x)


def for_camera(spec, zone):
  """-> `OwnCar` of a `calsnap.CamSpec` (zone: the ego car `ZoneConfig` of the snapshot), or None: no valid calibration, nothing ignored."""
  if spec is None or not spec.usable:
    return None
  return build(spec.model, spec.calib.T_cam_to_vehicle, spec.side,
               None if zone is None else zone.ego_front, None if zone is None else zone.ego_rear)


# ======================================================================== version 2: outline per (side, view) from calibration data
# Nothing here knows which side the pod is on: side, view, body polygons and the handle region are data, so a right pod needs only its own
# entries in the outline file.
#
# THE OUTLINE FILE describes one real car with one pod mounting.  It is calibration data of that device and does NOT belong in this
# repository: it is `body_outlines.json` in the calibration folder (preferences.calibration_dir()), read once at start by podtrackd.
# Format (examples/body_outlines_synthetic.json is a made-up example):
#   {"version": 1, "outlines": [{"side": "left" | "right", "view": "front" | "rear", "width": W, "height": H,
#                                "polygons": [[[u, v], ...], ...],                       our own car, sensor pixels
#                                "handle": {"box": [u0, v0, u1, v1], "maxWidth": px, "growPx": px, "growRadius": px},   optional
#                                "car": "free text"}]}                                                                optional
# Refused as a whole (version 1 rule, one log line): anything else, a file over MAX_OUTLINE_BYTES, more than MAX_VIEW_POINTS corners in a
# view, an outline as grown for lines over MAX_BODY_SHARE of the picture, a handle region over MAX_HANDLE_SHARE of it.
#
# Three answers per detection:
#   CLEAR    may start, confirm and feed a track
#   PARTIAL  a real vehicle possibly partly hidden by our body (centre on the body, 2 or more corners off it): may only FEED a confirmed
#            track whose last CLEAR box is at most PARTIAL_FEED_S old; never starts or confirms, does not refresh that time
#   OWN      our body, our door handle, a light or reflection of ours: the tracker never sees it
# Without an outline entry for a camera the daemon keeps the version 1 rule above, unchanged.
CLEAR, PARTIAL, OWN = 0, 1, 2
PARTIAL_FEED_S = 1.0
VIEW_NAMES = ("front", "rear")
OUTLINE_FILE = "body_outlines.json"        # in the calibration folder (preferences.calibration_dir()), next to the pod calibrations
MAX_OUTLINE_BYTES = 65536
MAX_VIEW_POINTS = 512                      # polygon corners of one (side, view), all polygons together
MAX_BODY_SHARE = 0.5                       # of the picture: an outline (as grown for lines) covering more is a mistake, not our car ...
MAX_HANDLE_SHARE = 0.05                    # ... and so is a handle region (box plus growPx) larger than this
LINE_MARGIN_PX = 12.0                      # lines are cut this far off the outline
CORNERS_OWN = 3                            # corners on the body that make a box ours whatever its centre says
CENTRE_TRUST_RAD = 1.15                    # beyond this lens angle a road point is too poor to call a box "inside our car"
HANDLE_STILL_S = 1.0                       # a box in the handle region is the handle only after it has stayed this long ...
HANDLE_STILL_PX = 8.0                      # ... with its centre less than this far from where it was first seen ...
HANDLE_GAP_S = 1.0                         # ... with no longer break between sightings (the detector does not give it in every picture)
HANDLE_SPOTS = 8


@dataclass(frozen=True)
class Verdict:
  level: int          # CLEAR / PARTIAL / OWN
  reason: str         # "", "body", "partial", "handle", "inside"


@dataclass(frozen=True)
class Handle:
  """a part of our own car the detector mistakes for a small far car (door handle).  Sensor pixels."""
  box: tuple          # (u0, v0, u1, v1): where the handle's boxes are centred ...
  max_width: float    # ... and at most this wide
  grow_px: float      # margin of the handle region around `box`; the LINE cut also grows the body outline by this much ...
  grow_radius: float  # ... within this distance of the box centre (only there: growing everywhere hides road)

  def holds(self, kx, ky):
    """True when the whole box (all 5 keypoints) lies in the handle region."""
    u0, v0, u1, v1 = self.box
    g = self.grow_px
    return (max(kx[:CENTRE]) - min(kx[:CENTRE]) <= self.max_width and
            all(u0 - g <= u <= u1 + g for u in kx) and all(v0 - g <= v <= v1 + g for v in ky))


class StillSpots:
  """one camera: how long boxes in the handle region have kept one place in the picture."""

  def __init__(self):
    self.spots = []          # [u, v, first seen, last seen], u and v of the first sighting

  def seen(self, t, u, v):
    """record one box -> True when it has kept its place for HANDLE_STILL_S."""
    self.spots = [s for s in self.spots if abs(t - s[3]) <= HANDLE_GAP_S]
    best, best_d = None, HANDLE_STILL_PX
    for s in self.spots:
      d = math.hypot(u - s[0], v - s[1])
      if d < best_d:
        best, best_d = s, d
    if best is None:
      if len(self.spots) >= HANDLE_SPOTS:
        self.spots.remove(min(self.spots, key=lambda s: s[3]))
      self.spots.append([u, v, t, t])
      return False
    best[3] = max(best[3], t)
    return t - best[2] >= HANDLE_STILL_S


@dataclass(frozen=True)
class OutlineView:
  side: str           # "left" / "right"
  view: str           # "front" / "rear": which way the camera looks
  width: int
  height: int
  polygons: tuple     # ((u, v), ...) per polygon, sensor pixels: our own car
  handle: Handle | None = None


@dataclass(frozen=True)
class Footprint:
  """our car on the road for the "a vehicle cannot stand in our own car" rule: rear edge, front edge (x, m), half width."""
  x_rear: float
  x_front: float
  half_width: float
  margin_rear: float = 0.37     # margins of the rule around the car
  margin_front: float = 0.13
  margin_side: float = 0.67

  def contains(self, x, y):
    return self.x_rear - self.margin_rear <= x <= self.x_front + self.margin_front and abs(y) <= self.half_width + self.margin_side


class Outlines:
  def __init__(self, views=()):
    self.views = {(o.side, o.view): o for o in views}

  def view(self, side, view):
    return self.views.get((side, view))


def _finite(v):
  if type(v) not in (int, float) or not -1e5 <= v <= 1e5:      # also refuses NaN, infinities and integers too large for a float
    raise ValueError("outline: bad number")
  return float(v)


def _check_share(view):
  """ValueError when the outline or the handle region covers more of the picture than our own car plausibly can."""
  u, v = np.meshgrid((np.arange(120) + 0.5) * view.width / 120, (np.arange(68) + 0.5) * view.height / 68)      # coarse: any picture size
  share = float(_covered(view, u, v, LINE_MARGIN_PX, True).mean())
  if share > MAX_BODY_SHARE:
    raise ValueError(f"outline: {view.side} {view.view} covers {100 * share:.0f} % of the picture (limit {100 * MAX_BODY_SHARE:.0f} %)")
  h = view.handle
  if h is not None:
    u0, v0, u1, v1 = h.box
    g = h.grow_px
    area = max(0.0, min(u1 + g, view.width) - max(u0 - g, 0.0)) * max(0.0, min(v1 + g, view.height) - max(v0 - g, 0.0))
    if area > MAX_HANDLE_SHARE * view.width * view.height:
      raise ValueError(f"outline: {view.side} {view.view} handle region is larger than {100 * MAX_HANDLE_SHARE:.0f} % of the picture")


def parse_outlines(doc):
  """strict version 1 outline document -> `Outlines`.  ValueError for anything unexpected."""
  if type(doc) is not dict or doc.get("version") != 1 or set(doc) != {"version", "outlines"} or type(doc["outlines"]) is not list:
    raise ValueError("outline: not a version 1 document")
  out = []
  for o in doc["outlines"]:
    if type(o) is not dict or not {"side", "view", "width", "height", "polygons"} <= set(o) <= {"side", "view", "width", "height", "polygons", "handle", "car"}:
      raise ValueError("outline: unexpected keys")
    if o["side"] not in ("left", "right") or o["view"] not in VIEW_NAMES or any((q.side, q.view) == (o["side"], o["view"]) for q in out):
      raise ValueError("outline: bad or repeated side / view")
    w, h = o["width"], o["height"]
    if type(w) is not int or type(h) is not int or not (16 <= w <= 8192 and 16 <= h <= 8192):
      raise ValueError("outline: bad size")
    polys = tuple(tuple((_finite(u), _finite(v)) for u, v in p) for p in o["polygons"])
    if not polys or any(not 3 <= len(p) <= 256 for p in polys) or len(polys) > 16 or sum(map(len, polys)) > MAX_VIEW_POINTS:
      raise ValueError("outline: bad polygon")
    handle = None
    if o.get("handle") is not None:
      d = o["handle"]
      if set(d) != {"box", "maxWidth", "growPx", "growRadius"} or len(d["box"]) != 4:
        raise ValueError("outline: bad handle")
      handle = Handle(tuple(_finite(v) for v in d["box"]), _finite(d["maxWidth"]), _finite(d["growPx"]), _finite(d["growRadius"]))
    out.append(OutlineView(o["side"], o["view"], w, h, polys, handle))
    _check_share(out[-1])
  return Outlines(out)


def load_outlines(source):
  """source: a document (dict) or a path -> `Outlines`.  OSError when the file cannot be read; ValueError for EVERY other problem, whatever
  the file holds (a number too large for a float, very deep nesting, ...): nothing else may reach the daemon."""
  try:
    if not isinstance(source, dict):
      if not stat.S_ISREG(os.stat(source).st_mode):      # a pipe or a device could block or never end
        raise ValueError("outline: not a regular file")
      with open(source, "rb") as f:
        raw = f.read(MAX_OUTLINE_BYTES + 1)
      if len(raw) > MAX_OUTLINE_BYTES:
        raise ValueError("outline: file too large")
      source = json.loads(raw)
    return parse_outlines(source)
  except (OSError, ValueError):
    raise
  except Exception as e:
    raise ValueError(f"outline: {type(e).__name__}") from e


def _inside_and_distance(u, v, polygon):
  """for point arrays: (even-odd inside, distance to the polygon's edge)."""
  inside = np.zeros(u.shape, bool)
  dist = np.full(u.shape, np.inf)
  for (au, av), (bu, bv) in zip(polygon, polygon[1:] + polygon[:1], strict=True):
    if av != bv:
      inside ^= ((av > v) != (bv > v)) & (u < au + (v - av) * (bu - au) / (bv - av))
    du, dv = bu - au, bv - av
    t = np.clip(((u - au) * du + (v - av) * dv) / max(du * du + dv * dv, 1e-12), 0.0, 1.0)
    dist = np.minimum(dist, np.hypot(u - au - t * du, v - av - t * dv))
  return inside, dist


def _covered(outline, u, v, margin, handle_growth):
  """for point arrays: inside the polygons, within `margin` of one, or (handle_growth) in the grown part at the handle."""
  mask, dist = np.zeros(u.shape, bool), np.full(u.shape, np.inf)
  for p in outline.polygons:
    i, d = _inside_and_distance(u, v, p)
    mask |= i
    dist = np.minimum(dist, d)
  grown = mask | (dist <= margin)
  h = outline.handle
  if h is not None and handle_growth:
    cu, cv = 0.5 * (h.box[0] + h.box[2]), 0.5 * (h.box[1] + h.box[3])
    grown |= (dist <= margin + h.grow_px) & (np.hypot(u - cu, v - cv) <= h.grow_radius)
  return grown


class BodyMask:
  """the outline of one camera as a bit map of 1 / SCALE of the sensor size (the table the C++ port holds)."""

  def __init__(self, outline, margin=0.0, handle_growth=True):
    u = (np.arange(outline.width // SCALE) + 0.5) * SCALE - 0.5
    v = (np.arange(outline.height // SCALE) + 0.5) * SCALE - 0.5
    u, v = np.meshgrid(u, v)
    self.mask = _covered(outline, u, v, margin, handle_growth)
    self.width, self.height = outline.width, outline.height

  def on_body(self, u, v):
    c = mask_cell(u, v, self.width, self.height, self.mask.shape)
    return c is not None and bool(self.mask[c])


class OwnCarFilter:
  """everything about our own car for ONE camera with an outline: boxes -> `Verdict`, line points -> the pieces off our body."""

  def __init__(self, outline, model, footprint, line_margin_px=LINE_MARGIN_PX):
    """outline: `OutlineView`; model: `calibration.CameraModel` in force; footprint: `Footprint` or None."""
    if (outline.width, outline.height) != (model.width, model.height):
      raise ValueError("outline and lens are for different picture sizes")
    self.outline, self.model, self.footprint = outline, model, footprint
    self.body = BodyMask(outline, handle_growth=False)     # boxes: the traced car only (the handle has its own rule)
    self.line_body = BodyMask(outline, line_margin_px)
    self.handle_spots = StillSpots()
    self.R, self.p = model.rotation(), np.array(model.position, float)

  def road_point(self, u, v):
    """-> (x, y, lens angle) of the road point the pixel sees, or None (at or above the horizon, or beyond the lens model)."""
    return road_point(self.model, self.R, self.p, u, v)

  def box(self, t, cls, kx, ky, speed=0.0, yaw_rate=0.0):
    """t: picture time, s; cls: class number; kx, ky: the 5 keypoints (FL FR RR RL centre) in sensor pixels.  speed and yaw_rate are not
    used (callers pass them).  Call once per detection, in picture time order per camera.  Malformed arrays: CLEAR (the converter that
    follows counts and drops them)."""
    if len(kx) != 5 or len(ky) != 5 or not all(math.isfinite(a) for a in (*kx, *ky)):
      return Verdict(CLEAR, "")
    u, v = float(kx[CENTRE]), float(ky[CENTRE])
    h = self.outline.handle
    if h is not None and h.holds(kx, ky) and self.handle_spots.seen(t, u, v):
      return Verdict(OWN, "handle")
    vehicle = cls in VEHICLES
    if vehicle and self.footprint is not None:
      g = self.road_point(u, v)
      if g is not None and g[2] <= CENTRE_TRUST_RAD and self.footprint.contains(g[0], g[1]):
        return Verdict(OWN, "inside")
    centre = self.body.on_body(u, v)
    if not vehicle:
      return Verdict(OWN, "body") if centre else Verdict(CLEAR, "")
    corners = sum(self.body.on_body(kx[i], ky[i]) for i in range(CENTRE))
    if corners >= CORNERS_OWN:
      return Verdict(OWN, "body")
    return Verdict(PARTIAL, "partial") if centre else Verdict(CLEAR, "")

  def line(self, us, vs):
    """line points (sensor px, in the decoder's order) -> list of index arrays, each a run of at least 2 points off our body.
    The line is cut where it enters our body, not dropped."""
    off = [not self.line_body.on_body(u, v) for u, v in zip(us, vs, strict=True)]
    pieces, start = [], None
    for i, ok in enumerate([*off, False]):
      if ok and start is None:
        start = i
      elif not ok and start is not None:
        if i - start >= 2:
          pieces.append(np.arange(start, i))
        start = None
    return pieces


def filter_for_camera(spec, zone, outlines, side):
  """-> `OwnCarFilter` for a `calsnap.CamSpec`, or None (no usable calibration, no outline for this side and view, other picture size):
  the caller then uses `for_camera` (the version 1 rule)."""
  if outlines is None or spec is None or not spec.usable:
    return None
  view = VIEW_NAMES[0] if float(np.asarray(spec.calib.T_cam_to_vehicle, float)[0, 2]) > 0.0 else VIEW_NAMES[1]
  outline = outlines.view(side, view)
  if outline is None or (outline.width, outline.height) != (spec.model.width, spec.model.height):
    return None
  footprint = None if zone is None else Footprint(zone.ego_rear, zone.ego_front, zone.ego_half_width)
  return OwnCarFilter(outline, spec.model, footprint)
