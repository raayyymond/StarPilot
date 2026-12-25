"""Full simulated drives of a pod that differs from the calibrator's built-in assumptions (podcal_odd.py): with what is true about it the
calibrator works, with any one of the three parts wrong it does not."""
import functools
import math

import numpy as np
import pytest

from openpilot.starpilot.sidepod.podcal.facade import PodCalibrator
from openpilot.starpilot.sidepod.podcal.lens import Lens
from openpilot.starpilot.sidepod.tests import podcal_odd as odd
from openpilot.starpilot.sidepod.tests import podcal_sim as ps

LENSES = tuple(Lens(c["w"], c["h"], c["f"], c["f"], c["cx"], c["cy"], (c["k1"], c["k2"], 0.0, 0.0), odd.CAL_FIELD_DEG) for c in odd.LENSES)
AXES = np.array(odd.AXES).reshape(3, 3)
TRUE = {"body_from_imu": AXES, "lenses": LENSES, "flip": odd.FLIP}
ASSUMED = {"nothing": {}, "true": TRUE,
           "axes": TRUE | {"body_from_imu": None},       # one part wrong at a time: the built-in value in its place
           "order": TRUE | {"flip": 0},
           "lens": TRUE | {"lenses": None}}


@functools.cache
def drive(side, assumed):
  """assumed: a key of ASSUMED; "nothing" = a calibrator that is told nothing about the pod"""
  cal = PodCalibrator("P0", **ASSUMED[assumed])
  return ps.drive(odd.scenario(side), {"P0": cal}), cal


def pods(res):
  return [out["P0"] for _, out in res.steps]


def calibrated(res):
  return [p for p in pods(res) if p.status.name == "calibrated"]


def test_without_its_record_the_odd_pod_never_calibrates():
  res, _ = drive("left", "nothing")
  assert len(pods(res)) > 4 * odd.DRIVE_S - 8
  assert not calibrated(res)
  assert all(c.trustedRangeM == 0.0 for p in pods(res) for c in p.cameras)


@pytest.mark.parametrize("side", ["left", "right"])
def test_with_its_record_the_odd_pod_calibrates(side):
  res, _ = drive(side, "true")
  s = ps.summary(res, "P0")
  assert s["status"] == "calibrated" and s["side"] == side and s["confirmed"]
  err = np.abs(s["err"])
  assert (err <= 3.0 * s["sigma"]).all() and int((err <= 2.0 * s["sigma"]).sum()) >= 2      # the existing accuracy bar (design 10.1)
  assert min(s["ranges"]) > 0.0


@pytest.mark.parametrize("side", ["left", "right"])
def test_each_published_camera_points_where_that_wire_camera_really_looks(side):
  res, _ = drive(side, "true")
  spec = res.specs[0]
  t, out = res.steps[-1]
  p = out["P0"]
  assert p.status.name == "calibrated"
  assert sorted(c.physical for c in p.cameras) == [0, 1]
  for cam in p.cameras:
    slot = cam.physical ^ spec.flip
    assert cam.role == ps.role_true(side, slot)
    true = res.world.r_vb(spec, t) @ ps.camera_axes(math.radians(45.0 if slot == 0 else 135.0), math.radians(30.0))
    published = np.array(cam.vehicleFromCamera).reshape(3, 3)
    for axis in range(3):
      assert math.degrees(math.acos(min(1.0, float(published[:, axis] @ true[:, axis])))) < 3.0, (cam.physical, axis)


@pytest.mark.parametrize("part", ["axes", "order"])
def test_axes_or_camera_order_wrong_alone_never_calibrates(part):
  res, _ = drive("left", part)
  assert not calibrated(res)
  assert all(c.trustedRangeM == 0.0 for p in pods(res) for c in p.cameras)


def test_the_wrong_lens_alone_rejects_the_lane_blocks():
  """the attitude comes from the motion sensors, so it survives a wrong lens; the lane blocks, which read pixels, do not"""
  _, true = drive("left", "true")
  _, wrong = drive("left", "lens")
  accepted = lambda cal: len(cal.pair_deltas) - cal.stats.get("pairRejected", 0)       # noqa: E731
  assert len(true.pair_deltas) >= 1 and len(wrong.pair_deltas) >= 1
  assert accepted(true) == len(true.pair_deltas)
  assert accepted(wrong) == 0


pytestmark = pytest.mark.montecarlo
