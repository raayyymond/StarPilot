"""The front end of one pod for the world tracker: own-car rule (ownmask.OwnCarFilter, trk-impl-12), measurement (track/measure.py,
trk-impl-12), what each camera can see (views.py).  Nothing here keeps tracker state."""
from dataclasses import replace

import numpy as np

from .. import measure as ME
from ...ownmask import CENTRE, OWN, Footprint, OwnCarFilter, VEHICLES, VIEW_NAMES
from .config import WorldConfig
from .rules import ZoneRules
from .views import line_rays, view_fn


class PodFrontEnd:
  def __init__(self, models, zone, outlines, side, cfg=None, world_cfg=None, rules=None):
    """models: (front, rear) calibration.CameraModel (None: that camera is not there); zone: our car's ZoneConfig; outlines: ownmask.Outlines; side: 'left' / 'right'."""
    self.models, self.side, self.cfg = tuple(models), side, cfg or ME.MeasureConfig()
    self.zone, self.rules = zone, rules or ZoneRules()
    self.withheld = [0, 0]            # per view: boxes of the newest picture that were withheld and reach into the zone (rules.py 3c)
    foot = Footprint(zone.ego_rear, zone.ego_front, zone.ego_half_width)
    if self.rules.inside_margin is not None:
      foot = replace(foot, margin_side=self.rules.inside_margin)
    self.filters = []
    for view, model in zip(VIEW_NAMES, self.models, strict=True):
      if model is None:
        self.filters.append(None)
        continue
      outline = outlines.view(side, view)
      if outline is None:
        raise ValueError(f"no body outline for {side} {view}")
      self.filters.append(OwnCarFilter(outline, model, foot))
    self.world_cfg = world_cfg or WorldConfig()
    self.views = [None if m is None else view_fn(m, self.world_cfg) for m in self.models]

  def cam_id(self, k):
    return (self.side, VIEW_NAMES[k])

  def origin(self, k):
    p = self.models[k].position
    return float(p[0]), float(p[1])

  def boxes(self, k, t, detections, speed, yaw_rate):
    """detections: (cls, score, kx, ky, vis) of ONE picture, sensor pixels, in the order the pod sent them -> BoxMeas list (own car left out)."""
    out = []
    self.withheld[k] = 0
    for cls, score, kx, ky, vis in detections:
      v = self.filters[k].box(t, cls, kx, ky, speed, yaw_rate)
      self.withheld[k] += self.speaks_against_empty(k, cls, score, kx, ky, v.reason)
      if v.level == OWN:
        continue
      m = ME.measure(self.models[k], cls, score, kx, ky, vis, self.cfg, own=v.level)
      if m is not None:
        out.append(m)
    return out

  def speaks_against_empty(self, k, cls, score, kx, ky, reason):
    """the rule of ownmask.evidence_against_free (branch e2e-withheld): a vehicle box that is only partly ours, or "inside our car" with its
    centre beside our side, and that has a road corner in the zone.  Our own body and door handle never count."""
    if reason not in ("partial", "inside") or cls not in VEHICLES or not score >= self.rules.withheld_score:
      return False
    f, sign = self.filters[k], 1.0 if self.side == "left" else -1.0
    if reason == "inside":
      g = f.road_point(kx[CENTRE], ky[CENTRE])
      if g is None or not sign * g[1] > self.zone.ego_half_width:
        return False
    x0, x1, (y0, y1) = self.zone.bsz(1 if self.side == "left" else -1)
    for i in range(CENTRE):
      g = f.road_point(kx[i], ky[i])
      if g is not None and x0 <= g[0] <= x1 and y0 <= g[1] <= y1:
        return True
    return False

  def rays(self, k, lines):
    """lines: (us, vs) point arrays of one picture -> (az, R) of the parts off our body, for "seen empty"."""
    az, rng = [], []
    for us, vs in lines:
      if len(us) < 2:
        continue
      i = np.linspace(0, len(us) - 1, 4 * len(us))
      u, v = np.interp(i, np.arange(len(us)), us), np.interp(i, np.arange(len(vs)), vs)
      for piece in self.filters[k].line(u, v):
        a, r = line_rays(self.models[k], u[piece], v[piece], self.world_cfg)
        az.append(a)
        rng.append(r)
    return (np.concatenate(az), np.concatenate(rng)) if az else (np.zeros(0), np.zeros(0))

  def placer(self, m, heading, length, width):
    return ME.centre_from_corners(m, heading, length, width, self.cfg)
