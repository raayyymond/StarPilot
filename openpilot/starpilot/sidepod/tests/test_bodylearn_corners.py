"""Every corner of the mount band (yaw +-20, pitch +-18, lean +-20), both cameras, both pod sides: told mounting = true mounting, and the true
angles off from the told ones by the stated-error ceilings (both directions).  SYNTHETIC scenes.  The table of corners that do NOT learn is
pinned: each ends `gaveUp`, so nothing is cut there.  A change that moves a corner into or out of the table must be looked at.

Why they refuse: all are front-camera corners with the angles off by the full ceilings: the free line against the body plane leaves
`front_fit_min/max_deg` (about -3.3 to -4.1, or +1.2).  Two rear-camera corners learn late: at yaw -20 / pitch +18 / lean +20 the made-up
body covers the whole width in the lowest rows, so there is no edge there and the two halves of the evidence take long to agree."""
import itertools

import numpy as np
import pytest

from openpilot.starpilot.sidepod.bodylearn import record
from openpilot.starpilot.sidepod.bodylearn.learner import Learner, Prior
from openpilot.starpilot.sidepod.tests import bodylearn_scene as S

CORNERS = list(itertools.product((-20, 20), (-18, 18), (-20, 20)))          # yaw, pitch, lean
CEILING = (record.CEILINGS[2], record.CEILINGS[1], record.CEILINGS[0])      # as (yaw, pitch, roll)
# (camera, corner, the error: 0 none, 1 away from nominal, -1 towards it)
REFUSED = {
  ("front", (-20, -18, -20), -1), ("front", (-20, 18, -20), -1), ("front", (20, -18, -20), 1), ("front", (20, -18, -20), -1),
  ("front", (20, -18, 20), 1), ("front", (20, -18, 20), -1), ("front", (20, 18, -20), 1),
}
# learned, but only after more than 3 km of driving (the others need about 1 km)
SLOW = {("rear", (-20, -18, -20), -1), ("rear", (-20, 18, 20), 0), ("front", (20, 18, -20), 0)}
# learned, but the line reaches this far (sensor px) outward of the true edge; all others: at most OUTWARD_PX
WIDE = {("rear", (-20, 18, 20), 1): 100}
OUTWARD_PX = 20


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
  assert outward.max() <= WIDE.get((role, corner, sign), OUTWARD_PX)
