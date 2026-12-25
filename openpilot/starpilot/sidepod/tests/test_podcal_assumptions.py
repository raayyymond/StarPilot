"""The calibrator's boundary between wire cameras and body slots, the lens per camera, and the checksum kept with a learned calibration."""
import json
import zlib

import numpy as np
import pytest

from openpilot.starpilot.sidepod.podcal import frames, store
from openpilot.starpilot.sidepod.podcal.facade import PodCalibrator
from openpilot.starpilot.sidepod.podcal.lane_direction import LaneLine
from openpilot.starpilot.sidepod.podcal.lens import Lens

A, B = Lens(1600, 1000, 700.0, 700.0, 800.0, 500.0), Lens(1600, 1000, 730.0, 730.0, 800.0, 500.0)


def test_a_calibrator_given_nothing_uses_one_built_in_lens_and_no_swap():
  cal = PodCalibrator("P0")
  assert (cal.flip, cal.basis, cal.lenses) == (0, 0, None)
  assert cal._lens(0) == cal._lens(1) == Lens()


@pytest.mark.parametrize("side", ["left", "right"])
@pytest.mark.parametrize("flip", [0, 1])
def test_each_wire_cameras_frames_are_read_with_its_own_lens(side, flip):
  cal = PodCalibrator("P0", lenses=(A, B), flip=flip)
  cal.decider.side = side
  cal.step(1.0)
  for wire, lens in ((0, A), (1, B)):
    cal.feed_pod_lanes(1.0 + 0.01 * wire, wire, [LaneLine(0, 0.9, np.array([[10.0, 10.0], [20.0, 20.0]]))])
    role = frames.role_of_physical(side, wire ^ flip)
    assert cal.acc[role].lens == lens and cal.coarse[role].lens == lens


@pytest.mark.parametrize("flip", [0, 1])
def test_the_published_cameras_name_the_wire_camera_also_before_the_side_is_known(flip):
  out = PodCalibrator("P0", flip=flip).step(1.0)
  assert out.side == "unknown"
  assert [(c.role, c.physical) for c in out.cameras] == [(0, flip), (1, 1 - flip)]


def record(basis=0, crc=0):
  return store.PodRecord("P0", crc, (0.0, 0.0, -1.0), (0.0, 0.0, 0.0), tuple(np.eye(3).ravel()), (0.01, 0.01, 0.01), 5, 2, basis)


def test_a_record_learned_under_the_built_in_assumptions_is_stored_as_before():
  raw = store.dumps([record()])
  assert set(json.loads(raw)["pods"][0]) == {"serial", "factoryCrc", "gRefB", "eRef", "rWB", "sigma", "nA1", "nA2"}
  assert store.loads(raw)[0]["P0"].basis == 0


def test_the_checksum_is_stored_and_read_back():
  raw = store.dumps([record(basis=0xfeedbeef)])
  assert json.loads(raw)["pods"][0]["basis"] == 0xfeedbeef
  assert store.loads(raw)[0]["P0"].basis == 0xfeedbeef


@pytest.mark.parametrize("bad", [0, -1, 2 ** 32, "7", 1.5, True, None])
def test_a_bad_checksum_voids_the_store(bad):
  doc = json.loads(store.dumps([record(basis=5)]))
  doc["pods"][0]["basis"] = bad
  body = {k: doc[k] for k in ("version", "car", "pods")}
  doc["crc"] = zlib.crc32(store._canon(body).encode())
  records, why = store.loads(json.dumps(doc).encode())
  assert records == {} and why


@pytest.mark.parametrize("stored, assumed, taken", [(0, 0, True), (7, 7, True), (0, 7, False), (7, 0, False), (7, 8, False)])
def test_a_calibration_is_taken_over_only_under_the_assumptions_it_was_learned_with(stored, assumed, taken):
  cal = PodCalibrator("P0", basis=assumed)
  assert cal.restore(record(basis=stored)) is taken
