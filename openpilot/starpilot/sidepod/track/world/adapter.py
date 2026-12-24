"""The front end of one pod for the world tracker: own-car rule (ownmask.OwnCarFilter, trk-impl-12), measurement (track/measure.py,
trk-impl-12), what each camera can see (views.py).  Nothing here keeps tracker state."""
import numpy as np

from .. import measure as ME
from ...ownmask import OWN, Footprint, OwnCarFilter, VIEW_NAMES
from .config import WorldConfig
from .views import line_rays, view_fn


class PodFrontEnd:
  def __init__(self, models, zone, outlines, side, cfg=None, world_cfg=None):
    """models: (front, rear) calibration.CameraModel (None: that camera is not there); zone: our car's ZoneConfig; outlines: ownmask.Outlines; side: 'left' / 'right'."""
    self.models, self.side, self.cfg = tuple(models), side, cfg or ME.MeasureConfig()
    foot = Footprint(zone.ego_rear, zone.ego_front, zone.ego_half_width)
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
    for cls, score, kx, ky, vis in detections:
      v = self.filters[k].box(t, cls, kx, ky, speed, yaw_rate)
      if v.level == OWN:
        continue
      m = ME.measure(self.models[k], cls, score, kx, ky, vis, self.cfg, own=v.level)
      if m is not None:
        out.append(m)
    return out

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
