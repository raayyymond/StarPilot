"""The front end in front of the reference tracker: our handle, tail-light glow and body boxes never start, confirm or feed a track."""
import math

import numpy as np
import pytest

from openpilot.starpilot.sidepod import calibration, ownmask as OM
from openpilot.starpilot.sidepod.tests.test_owncar_filter import HANDLE_AT, kp, mir, mirrored_outline_doc, outlines
from openpilot.starpilot.sidepod.tests.test_ownmask import CAR, document, mirrored
from openpilot.starpilot.sidepod.track.world import Picture, WorldTracker
from openpilot.starpilot.sidepod.track.world.adapter import PodFrontEnd
from openpilot.starpilot.sidepod.track.zone import ZoneConfig

ZCFG = ZoneConfig(ego_front=3.77, ego_rear=-1.13, ego_half_width=0.93)


def front_end(side):
  doc = document() if side == "left" else mirrored(document())
  o = outlines() if side == "left" else OM.load_outlines(mirrored_outline_doc())
  cams = calibration.parse(doc).cameras
  return PodFrontEnd((cams[0], cams[1]), ZCFG, o, side)


def glow(f, side):
  g = np.array([1.0, 1.0 if side == "left" else -1.0, 0.0])
  d = f.filters[1].R.T @ (g - f.filters[1].p)
  return f.models[1].ray_to_pixel(d / np.linalg.norm(d))


def det(centre, half):
  kx, ky = kp(centre, half=half)
  return (CAR, 0.9, kx, ky, [1.0] * 5)


@pytest.mark.parametrize("side", ["left", "right"])
@pytest.mark.parametrize("what", ["handle", "glow", "door"])
def test_own_boxes_never_reach_the_tracker(side, what):
  f = front_end(side)
  d = {"handle": det(mir(HANDLE_AT, side), (8, 2)), "glow": det(glow(f, side), (130, 35)), "door": det(mir((1300, 950), side), (30, 4))}[what]
  trk = WorldTracker(ZCFG, sides=(side,))
  for k in range(100):
    t = 0.05 * k
    boxes = f.boxes(1, t, [d], 10.0, 0.0)
    assert boxes == []
    trk.frame(Picture(t, f.cam_id(1), f.origin(1), (10.0 * t, 0.0, 0.0), 10.0, boxes, f.views[1], f.rays(1, []), f.placer, None))
  assert trk.tracks == [] and trk.answers[side].state == "unknown"


def test_a_car_on_the_road_passes_the_front_end():
  f = front_end("left")
  far = f.filters[1].R.T @ (np.array([-12.0, 2.8, 0.0]) - f.filters[1].p)
  u, v = f.models[1].ray_to_pixel(far / np.linalg.norm(far))
  boxes = f.boxes(1, 0.0, [det((u, v), (20, 6))], 10.0, 0.0)
  assert len(boxes) == 1 and boxes[0].own == OM.CLEAR and math.exp(boxes[0].lr) > 8
