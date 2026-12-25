"""The optional `podRecord` of a pod's calibration file (every rule broken once), and what the calibrator assumes from it and from the
pod's link state."""
import copy
import math
from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.starpilot.sidepod import calibration
from openpilot.starpilot.sidepod.podcal import record
from openpilot.starpilot.sidepod.podcal.frames import body_from_camera
from openpilot.starpilot.sidepod.podcal.lens import Lens
from openpilot.starpilot.sidepod.tests import podcal_odd as odd
from openpilot.starpilot.sidepod.tests.test_podtrackd_util import example_document


def odd_document(serial="P0", side="left", flip=odd.FLIP, block=True, imu=True):
  """the calibration file of the made-up odd pod: its lenses, its camera order in the yaws, its chip axes"""
  doc = example_document(serial, side, provenance="measured")
  body = np.array(odd.AXES).reshape(3, 3)
  sign = 1.0 if side == "left" else -1.0
  slots = [cam ^ flip for cam in (0, 1)]
  for cam, entry in enumerate(doc["cameras"]):
    lens = odd.LENSES[cam]
    entry["width"], entry["height"] = lens["w"], lens["h"]
    entry["lens"] = {"fx": lens["f"], "fy": lens["f"], "cx": lens["cx"], "cy": lens["cy"], "k": [lens["k1"], lens["k2"], 0.0, 0.0],
                     "maxFieldDeg": 50.0}
    # the body slot seen from the left; a right pod is the same pod turned half round, its slot 0 is the rear of the car
    entry["extrinsics"]["yawDeg"] = sign * (45.0, 135.0)[slots[cam] if side == "left" else 1 - slots[cam]]
    if imu:
      entry["imuToCamera"] = [float(x) for x in (body_from_camera(slots[cam]).T @ body).ravel()]
  if block:
    doc["podRecord"] = {"bodyFromImu": list(odd.AXES), "calFieldDeg": odd.CAL_FIELD_DEG}
  return doc


SIZES = {0: (1600, 1000), 1: (1600, 1000)}


# ======================================================================================== the block
@pytest.mark.parametrize("side", ["left", "right"])
@pytest.mark.parametrize("flip", [0, 1])
def test_a_valid_block_is_used(side, flip):
  cal = calibration.parse(odd_document(side=side, flip=flip))
  assert cal.pod_record_error == ""
  assert cal.pod_record == calibration.PodRecordFields(odd.AXES, odd.CAL_FIELD_DEG, flip)


def test_a_file_without_a_block_has_none_and_no_reason():
  cal = calibration.parse(odd_document(block=False))
  assert cal.pod_record is None and cal.pod_record_error == ""


def break_keys_extra(d):
  d["podRecord"]["other"] = 1


def break_keys_missing(d):
  del d["podRecord"]["calFieldDeg"]


def break_keys_type(d):
  d["podRecord"] = [1, 2]


def break_cameras_one(d):
  del d["cameras"][1]


def break_cameras_sides(d):
  d["cameras"][1]["extrinsics"]["position"][1] = -1.0


def break_yaw_both_forward(d):
  d["cameras"][0]["extrinsics"]["yawDeg"] = d["cameras"][1]["extrinsics"]["yawDeg"] = 45.0


def break_yaw_far(d):
  d["cameras"][0]["extrinsics"]["yawDeg"] = 90.0


def break_body_short(d):
  d["podRecord"]["bodyFromImu"] = d["podRecord"]["bodyFromImu"][:8]


def break_body_text(d):
  d["podRecord"]["bodyFromImu"][0] = "0"


def break_body_nan(d):
  d["podRecord"]["bodyFromImu"][0] = math.nan


def break_body_huge(d):
  d["podRecord"]["bodyFromImu"][0] = 10 ** 400


def break_body_scaled(d):
  d["podRecord"]["bodyFromImu"] = [0.9 * x for x in d["podRecord"]["bodyFromImu"]]


def break_body_mirrored(d):
  d["podRecord"]["bodyFromImu"][:3] = [-x for x in d["podRecord"]["bodyFromImu"][:3]]


def break_field_low(d):
  d["podRecord"]["calFieldDeg"] = 54.9


def break_field_high(d):
  d["podRecord"]["calFieldDeg"] = 89.1


def break_field_type(d):
  d["podRecord"]["calFieldDeg"] = True


def break_lens_curve(d):
  d["cameras"][1]["lens"]["k"] = [-0.2, 0.0, 0.0, 0.0]          # stops rising near 74 degrees: inside a 80 degree field
  d["podRecord"]["calFieldDeg"] = 80.0


def break_imu_missing(d):
  del d["cameras"][1]["imuToCamera"]


def break_imu_disagrees(d):
  a = math.radians(11.0)
  turn = np.array([[math.cos(a), -math.sin(a), 0.0], [math.sin(a), math.cos(a), 0.0], [0.0, 0.0, 1.0]])
  m = turn @ np.array(d["cameras"][0]["imuToCamera"]).reshape(3, 3)
  d["cameras"][0]["imuToCamera"] = [float(x) for x in m.ravel()]


@pytest.mark.parametrize("breaker, why", [
  (break_keys_extra, "keys"), (break_keys_missing, "keys"), (break_keys_type, "keys"), (break_cameras_one, "cameras"),
  (break_cameras_sides, "cameras"), (break_yaw_both_forward, "yaw"), (break_yaw_far, "yaw"), (break_body_short, "bodyFromImu"),
  (break_body_text, "bodyFromImu"), (break_body_nan, "bodyFromImu"), (break_body_huge, "bodyFromImu"), (break_body_scaled, "bodyFromImu"),
  (break_body_mirrored, "bodyFromImu"), (break_field_low, "calFieldDeg"), (break_field_high, "calFieldDeg"),
  (break_field_type, "calFieldDeg"), (break_lens_curve, "lensCurve"), (break_imu_missing, "imuToCamera"),
  (break_imu_disagrees, "imuToCamera")])
def test_a_broken_block_is_refused_alone(breaker, why):
  doc = odd_document()
  breaker(doc)
  cal = calibration.parse(doc)                                  # the cameras of the file still load: the tracker keeps them
  assert cal.cameras and cal.pod_record is None
  assert cal.pod_record_error == why
  assert record.from_calibration(cal, odd.FLIP, {}) == (record.Assumptions(flip=odd.FLIP), why)


# ======================================================================================== what is assumed
def test_with_the_block_the_axes_and_both_lenses_come_from_the_file():
  got, why = record.from_calibration(calibration.parse(odd_document()), odd.FLIP, SIZES)
  assert why == ""
  lenses = tuple(Lens(c["w"], c["h"], c["f"], c["f"], c["cx"], c["cy"], (c["k1"], c["k2"], 0.0, 0.0), odd.CAL_FIELD_DEG) for c in odd.LENSES)
  assert got == record.Assumptions(odd.AXES, lenses, odd.FLIP)
  args = got.calibrator_args()
  assert np.array_equal(args["body_from_imu"], np.array(odd.AXES).reshape(3, 3)) and args["lenses"] == lenses
  assert args["flip"] == odd.FLIP and args["basis"] == got.basis() != 0


def test_a_file_of_another_picture_size_is_refused():
  cal = calibration.parse(odd_document())
  assert record.from_calibration(cal, odd.FLIP, {0: (1600, 1000), 1: (1920, 1080)}) == (record.Assumptions(flip=odd.FLIP), "size")
  assert record.from_calibration(cal, odd.FLIP, {0: (1600, 1000)})[1] == ""      # a camera that announces no size is not judged


def test_a_file_that_states_the_other_camera_order_than_the_pod_is_refused():
  cal = calibration.parse(odd_document(flip=1))
  assert record.from_calibration(cal, 0, SIZES) == (record.Assumptions(flip=0), "order")
  assert record.from_calibration(calibration.parse(odd_document(flip=0)), 1, SIZES) == (record.Assumptions(flip=1), "order")


def test_the_camera_order_applies_without_any_file():
  assert record.from_calibration(None, 0, {}) == (record.DEFAULT, "")
  assert record.from_calibration(None, 1, {}) == (record.Assumptions(flip=1), "")


def test_the_checksum_is_zero_only_for_the_built_in_values_and_tells_the_parts_apart():
  lenses = (Lens(), Lens())
  assert record.DEFAULT.basis() == 0 == record.Assumptions((1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0), lenses, 0).basis()
  other = Lens(1600, 1000, 700.0, 700.0, 800.0, 500.0)
  seen = [record.Assumptions(flip=1), record.Assumptions(odd.AXES), record.Assumptions(lenses=(other, Lens())),
          record.Assumptions(lenses=(Lens(), other)), record.Assumptions(odd.AXES, flip=1)]
  values = [a.basis() for a in seen]
  assert 0 not in values and len(set(values)) == len(values)
  assert values == [copy.deepcopy(a).basis() for a in seen]


# ======================================================================================== the camera order from the link
def link(side=None, cameras=((0, "forward"), (1, "rear")), size=(1600, 1000)):
  return NS(effectiveConfig=NS(valid=side is not None, side=side or 0),
            cameras=[NS(cam=c, position=p, width=size[0], height=size[1]) for c, p in cameras])


FORWARD_0, REAR_0 = ((0, "forward"), (1, "rear")), ((0, "rear"), (1, "forward"))


@pytest.mark.parametrize("side, cameras, flip", [
  (1, FORWARD_0, 0), (2, FORWARD_0, 1), (0, FORWARD_0, 0),       # an unset side counts as left, as in the pod
  (1, REAR_0, 1), (2, REAR_0, 0), (0, REAR_0, 1), (1, FORWARD_0[::-1], 0),
])
def test_camera_order_from_the_announced_positions_and_the_applied_side(side, cameras, flip):
  assert record.flip_from_link(link(side, cameras)) == flip


@pytest.mark.parametrize("lp", [
  link(None), link(3), link(1, ()), link(1, ((0, "forward"),)), link(1, ((0, "forward"), (1, "forward"))),
  link(1, ((0, "rear"), (1, "rear"))), link(1, ((0, "forward"), (0, "rear"))), link(1, ((0, "forward"), (2, "rear"))),
  link(1, ((0, "forward"), (1, "up"))), NS(),
])
def test_a_message_that_does_not_say_the_order_says_nothing(lp):
  assert record.flip_from_link(lp) is None


def test_announced_sizes():
  assert record.sizes_from_link(link(1)) == {0: (1600, 1000), 1: (1600, 1000)}
  assert record.sizes_from_link(link(1, size=(0, 0))) == {} == record.sizes_from_link(NS())
