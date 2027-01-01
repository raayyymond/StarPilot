"""Every corner of the mount band (yaw +-20, pitch +-18, lean +-20), both cameras, both pod sides: told mounting = true mounting, and the true
angles off from the told ones by the stated-error ceilings (both directions).  SYNTHETIC scenes.  Every one learns.  Three learn late (over 3 km,
one of them at 9.6 km; give-up is at 20 km): the made-up body covers the whole width in the lowest rows.

Also here: the region of rear mountings where the line used to slide along the horizon and end far outward, the refusal that stands behind the
fix, and the front camera at the NOMINAL mounting with errors in every direction."""
from dataclasses import replace
import itertools
import math
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.starpilot.sidepod.bodylearn import record
from openpilot.starpilot.sidepod.bodylearn.learner import Learner, Prior, horizon_bulge, path, region
from openpilot.starpilot.sidepod.bodylearn.params import PARAMS
from openpilot.starpilot.sidepod.tests import bodylearn_scene as S

CORNERS = list(itertools.product((-20, 20), (-18, 18), (-20, 20)))          # yaw, pitch, lean
CEILING = (record.CEILINGS[2], record.CEILINGS[1], record.CEILINGS[0])      # as (yaw, pitch, roll)
# (camera, corner, the error: 0 none, 1 away from nominal, -1 towards it)
REFUSED = set()
# learned, but only after more than 3 km of driving (the others need about 1 km)
SLOW = {("rear", (-20, -18, -20), -1), ("rear", (-20, 18, 20), 0), ("front", (20, 18, -20), 0)}
# learned lines reach at most this far (sensor px) outward of the true edge
OUTWARD_PX = 20
BESIDE_M = 0.05          # ... and the road it claims lies at most this far beside our side
# the region of rear mountings where the line used to slide along the horizon (yaw, pitch, lean), at 70 % and 100 % of the ceilings, away
# from nominal
HORIZON_REGION = list(itertools.product((-20, -17), (12, 18), (10, 20)))


def run(role, side, corner, sign):
  off = tuple(sign * np.sign(m) * c for m, c in zip(corner, CEILING, strict=True))
  scene = S.Scene(role, side, mounting=corner, off=off)
  prior = Prior(scene.model, side)
  learner = Learner(prior)
  drive = S.Drive(learner)
  for _ in range(900):
    drive.run(scene, 1)
    if learner.state in ("learned", "gaveUp"):
      break
  return learner, scene, prior


@pytest.mark.parametrize("sign", [0, 1, -1])
@pytest.mark.parametrize("corner", CORNERS)
@pytest.mark.parametrize("role", ["front", "rear"])
@pytest.mark.parametrize("side", ["left", "right"])
def test_mount_corner(side, role, corner, sign):
  learner, scene, prior = run(role, side, corner, sign)
  if (role, corner, sign) in REFUSED:
    assert learner.state == "gaveUp" and learner.columns is None
    return
  assert learner.state == "learned" and (learner.gate.d > 3000) == ((role, corner, sign) in SLOW)
  columns = np.asarray(learner.columns)
  diff = (columns - scene.true_columns())[prior.road_rows(columns)] * 4
  outward = -diff if (role == "front") == (side == "left") else diff
  assert outward.max() <= OUTWARD_PX
  # in strongly tilted mountings the body lies on both sides of a row and the distance above cannot fail: every claimed cell as well
  plane_deg, beside_m = claimed_outside(columns, scene, prior)
  assert plane_deg <= 0.0 and beside_m <= BESIDE_M


def claimed_outside(columns, scene, prior):
  """over the cells the line claims in the judged rows that are not body (below the horizon, inside the lens circle): -> (how far outside
  our true body plane the farthest lies, degrees; negative: inside.  How far beside our side the farthest road point lies, m)"""
  wrong = region(columns, prior.car_right, prior.width) & ~scene.body & (prior.el < 0) & ~prior.rim & prior.road_rows(columns)[:, None]
  if not wrong.any():
    return -90.0, 0.0
  plane = np.degrees(np.arcsin(np.clip(scene.sign * scene.rays[..., 1], -1, 1)))
  road = wrong & scene.road
  return float(plane[wrong].max()), float((scene.lat[road] - S.HALF_WIDTH).max()) if road.any() else 0.0


@pytest.mark.parametrize("role,corner", [("front", (20, 18, -20)), ("rear", (-20, 18, 20))])
def test_the_cell_measure_fails_for_a_wide_line_where_the_edge_distance_cannot(role, corner):
  learner, scene, prior = run(role, "left", corner, 1)
  columns = np.asarray(learner.columns)
  toward_world = -25 if prior.car_right else 25                                          # 100 px outward
  edge = (columns - scene.true_columns()) * (4 if prior.car_right else -4)               # how far the line lies inside the first body cell
  both_sides = prior.road_rows(columns) & (edge > 200)                                   # there the edge distance is far on the safe side
  assert both_sides.sum() > 5
  wide = np.where(both_sides, columns + toward_world, columns).clip(0, prior.width - 1)
  assert outward_px(wide, scene, prior, "left", role) <= OUTWARD_PX
  plane_deg, beside_m = claimed_outside(wide, scene, prior)
  assert plane_deg > 0.0 or beside_m > BESIDE_M


def learn(scene, side, params=PARAMS):
  prior = Prior(scene.model, side, params)
  learner = Learner(prior, params)
  drive = S.Drive(learner)
  for _ in range(900):
    drive.run(scene, 1)
    if learner.state in ("learned", "gaveUp"):
      break
  return learner, prior


def outward_px(columns, scene, prior, side, role):
  columns = np.asarray(columns)
  diff = (columns - scene.true_columns())[prior.road_rows(columns)] * 4
  return int((-diff if (role == "front") == (side == "left") else diff).max())


def away(corner, share):
  return tuple(float(share * np.sign(m) * c) for m, c in zip(corner, CEILING, strict=True))


@pytest.mark.parametrize("share", [0.7, 1.0])
@pytest.mark.parametrize("corner", HORIZON_REGION)
@pytest.mark.parametrize("side", ["left", "right"])
def test_the_line_does_not_slide_along_the_horizon(side, corner, share):
  scene = S.Scene("rear", side, mounting=corner, off=away(corner, share))
  learner, prior = learn(scene, side)
  assert learner.state == "learned"
  assert outward_px(learner.columns, scene, prior, side, "rear") <= OUTWARD_PX
  assert horizon_bulge(learner.columns, prior) <= PARAMS.horizon_bulge_deg


@pytest.mark.parametrize("corner", [(-20, 18, 20), (-20, 12, 20), (-17, 18, 20)])
@pytest.mark.parametrize("side", ["left", "right"])
def test_a_line_that_bulges_at_the_horizon_is_never_learned(side, corner):
  """the backstop alone, with the fix of the evidence switched off"""
  off_fix = replace(PARAMS, horizon_band_deg=0.0)
  scene = S.Scene("rear", side, mounting=corner, off=away(corner, 1.0))
  learner, prior = learn(scene, side, off_fix)
  assert learner.state != "learned" and learner.columns is None
  assert outward_px(learner.candidate, scene, prior, side, "rear") > 60 and horizon_bulge(learner.candidate, prior) > PARAMS.horizon_bulge_deg
  entry = {"side": side, "cams": [{"role": "rear", "width": scene.model.width, "height": scene.model.height,
                                  "columns": [int(x) for x in learner.candidate]}]}
  assert record.check_geometry(entry, "rear", SimpleNamespace(model=scene.model, side=side)) == "horizon"


class Flat:
  """a made-up prior: the body plane at column 100, the horizon at row 40 (above the rows the learner judges), a tenth of a degree a cell"""
  rows = np.arange(200)
  a = np.tile((100 - np.arange(200)) * 0.1, (200, 1))
  el = np.tile((40 - np.arange(200))[:, None] * 0.1, (1, 200))
  rim = np.zeros((200, 200), bool)

  def road_rows(self, columns):
    return (self.el[self.rows, columns] < 0) & (self.rows > 60)


def test_near_the_horizon_only_the_edges_along_it_are_dropped():
  scene = S.Scene("front", "left")
  prior = Prior(scene.model, "left")
  rows = np.flatnonzero(np.abs(prior.el[prior.rows, prior.plane.astype(int)]) < PARAMS.horizon_band_deg - 0.5)
  assert len(rows) > 10
  upright, lying = np.zeros((3, 270, 480), np.float32), np.zeros((3, 270, 480), np.float32)
  assert prior.car_right
  for r in range(270):                                  # xx: an edge standing upright in the picture, on the body plane
    upright[0, r, int(prior.plane[r]) - 1:int(prior.plane[r]) + 2] = 0.65
  lying[1, rows, :] = 0.65                              # yy: an edge running along the horizon
  assert path(upright, prior)[1][rows].max() > 0.9
  assert path(lying, prior)[1][rows].max() == 0.0


@pytest.mark.parametrize("degrees,why", [(0.8, ""), (1.6, "horizon")])
def test_how_much_a_stored_line_may_bulge(monkeypatch, degrees, why):
  """the limit itself, on a good line: the measured bulge is made up, `test_the_bulge_of_a_line` holds the measure"""
  scene = S.Scene("rear", "left")
  monkeypatch.setattr(record, "horizon_bulge", lambda columns, prior, params: degrees)
  entry = {"side": "left", "cams": [{"role": "rear", "width": scene.model.width, "height": scene.model.height,
                                     "columns": [int(x) for x in scene.true_columns()]}]}
  assert record.check_geometry(entry, "rear", SimpleNamespace(model=scene.model, side="left")) == why


def test_the_bulge_of_a_line():
  prior, line = Flat(), np.full(200, 100)
  assert horizon_bulge(line, prior) == 0.0
  line[41:60] = 80                                     # 2 degrees farther out, in the rows just under the horizon only
  assert horizon_bulge(line, prior) == pytest.approx(2.0)
  line[41:60] = 120                                    # inward there: nothing to refuse
  assert horizon_bulge(line, prior) == 0.0
  line[:] = 80                                         # farther out everywhere: not this check's matter
  assert horizon_bulge(line, prior) == 0.0
  nothing_below = replace(PARAMS, horizon_below_deg=PARAMS.horizon_rows_deg)
  assert horizon_bulge(line, prior, nothing_below) == math.inf
  assert horizon_bulge(np.full(200, 100), prior, replace(PARAMS, horizon_rows_deg=0.0)) == 0.0


@pytest.mark.parametrize("share", [0.8, 1.0])
@pytest.mark.parametrize("signs", list(itertools.product((-1, 1), repeat=3)))
def test_the_front_camera_learns_at_the_nominal_mounting_whatever_the_error(signs, share):
  scene = S.Scene("front", "left", off=tuple(float(s * share * c) for s, c in zip(signs, CEILING, strict=True)))
  learner, prior = learn(scene, "left")
  assert learner.state == "learned", learner.fit
  assert outward_px(learner.columns, scene, prior, "left", "front") <= OUTWARD_PX
