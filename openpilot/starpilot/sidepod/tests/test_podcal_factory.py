"""podcal/factory.py: the 288-byte factory record parsed and checked on the comma (a second check after podlinkd's)."""
import math
import struct

import pytest

from openpilot.starpilot.sidepod.podcal import factory as fac
from openpilot.starpilot.sidepod.tests import factory_util as fu


def test_the_golden_record_parses_to_the_numbers_of_the_design_vector():
  r = fac.parse(fu.golden(), serial=fu.GOLDEN_SERIAL)
  assert r.serial == "0123456789ABCDEF" and r.jig_id == "BOOTH-P1-R1" and r.source == fac.SOURCE_JIG
  assert r.crc == struct.unpack_from("<I", fu.golden(), 284)[0] == 0x106CC903
  c0, c1 = r.cams
  assert (c0.width, c0.height) == (1920, 1280) and math.isclose(c0.fx, 816.25) and math.isclose(c0.cx, 961.5)
  assert math.isclose(c1.fy, 811.75) and math.isclose(c0.valid_field_deg, 81.5)
  assert math.isclose(r.cam1_from_cam0_rvec[1], 1.5707964, rel_tol=1e-6) and math.isclose(r.accel_rest[1], -9.75)
  assert math.isclose(math.hypot(*c0.up[:2], c0.up[2]) ** 2, 0.25 ** 2 + 0.5 ** 2 + 0.8125 ** 2)


def test_serial_is_optional_but_binds_when_given():
  fac.parse(fu.golden())
  with pytest.raises(fac.FactoryError) as e:
    fac.parse(fu.golden(), serial="ANOTHER")
  assert e.value.reason == "serial"
  with pytest.raises(fac.FactoryError):
    fac.parse(fu.golden(), serial="0123456789ABCDE")          # a prefix is not the serial


@pytest.mark.parametrize("make,reason", [
  (lambda: fu.golden()[:287], "size"),
  (lambda: fu.golden() + b"\x00", "size"),
  (lambda: b"", "size"),
  (lambda: fu.flip(fu.golden(), 0, 1, True), "magic"),
  (lambda: fu.record_for(fu.GOLDEN_SERIAL, version=2), "version"),
  (lambda: fu.flip(fu.golden(), 6, 1, True), "version"),             # size field 289
  (lambda: fu.flip(fu.golden(), 100), "crc"),                       # one flipped bit in a lens number
  (lambda: fu.flip(fu.golden(), 284, 1), "crc"),
  (lambda: fu.flip(fu.golden(), 57, 3, True), "content"),           # n_cams 1
  (lambda: fu.flip(fu.golden(), 58, 7, True), "content"),           # source 6
  (lambda: fu.flip(fu.golden(), 56, 3, True), "content"),           # lens model
])
def test_every_defect_is_refused_with_its_reason(make, reason):
  with pytest.raises(fac.FactoryError) as e:
    fac.parse(make())
  assert e.value.reason == reason


def test_non_finite_and_non_positive_lens_numbers_are_refused():
  b = bytearray(fu.golden())
  struct.pack_into("<f", b, 64 + 4, float("nan"))                  # cam0 fx
  with pytest.raises(fac.FactoryError) as e:
    fac.parse(fu.refresh_crc(b))
  assert e.value.reason == "content"
  b = bytearray(fu.golden())
  struct.pack_into("<f", b, 132 + 8, 0.0)                          # cam1 fy (fx is at +4, fy at +8)
  with pytest.raises(fac.FactoryError):
    fac.parse(fu.refresh_crc(b))


def test_source_label_is_the_jig_id_for_a_real_record_and_design_for_a_stub():
  assert fac.source_label(fac.parse(fu.golden())) == "BOOTH-P1-R1"
  assert fac.source_label(fac.parse(fu.record_for("X1", source=2))) == fac.DESIGN_LABEL == "design"
  assert fac.source_label(fac.parse(fu.record_for("X1", source=3))) == "design"          # bench = development: treated as the stub
  b = bytearray(fu.golden())
  b[32:44] = b"design".ljust(12, b"\x00")                           # a real jig record may not claim to be the stub
  assert fac.source_label(fac.parse(fu.refresh_crc(b))) == "jig"
  b[32:44] = b"\x00" * 12
  assert fac.source_label(fac.parse(fu.refresh_crc(b))) == "jig"
