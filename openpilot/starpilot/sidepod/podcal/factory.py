"""The pod's factory record, comma side (design: ppusb/docs/POD_FACTORY_CAL.md section 5 and 3.7; POD_CALIBRATION_DESIGN.md 5.3).

288 bytes, little-endian, packed, IEEE f32, written once in the factory jig and stored in the pod; it reaches the comma in the pod's HELLO, is
checked by podlinkd and published in `PodLinkState.Pod.factoryRecord`.  This module reads it again (a second, independent check: the calibration
must not trust an upstream flag for the one input that decides whether a blind-spot zone may read `free`).  Pure Python, no cereal.

What the calibration takes from it today is only `source_label` and `crc` (the library keeps its design lens; the intrinsics are parsed so that the
step that lets the lane geometry use them has its input, but nothing here changes the library's numbers).

offset  size  field
 0      4     magic "PFCR"        4  2  version = 1      6  2  size = 288
 8      24    serial (NUL padded) 32 12 jig_id (NUL padded)
 44     4     booth_hash          48 4  tool_version     52 4  unix_time_s
 56     1,1,1,1  lens_model (1 = KB4), n_cams (2), source (1 jig, 2 design stub, 3 bench), flags
 60     2,2   imu_temp_c100, soc_temp_c10
 64,132 68    cam[0], cam[1]: u16 width, height; f32 fx fy cx cy; f32 k[4]; f32 valid_field_deg, rms_px, max_px, heldout_rms_px;
              u16 n_points; u8 coverage_pct; u8 n_panels; f32 up[3]
 200    12,12 cam1_from_cam0 rvec (rad), t (m)         224 12,12 accel_rest (m/s^2), gyro_bias (rad/s)
 248..271      IMU statistics, offsets                 272 12 reserved (zero)       284 4  crc32 (zlib / IEEE 802.3) of bytes 0..283
"""
from dataclasses import dataclass
import math
import struct
import zlib

SIZE = 288
VERSION = 1
SOURCE_JIG, SOURCE_DESIGN, SOURCE_BENCH = 1, 2, 3
DESIGN_LABEL = "design"          # factorySource of a stub record (calibration design 5.3): the 1.0 deg floor on pitch and yaw applies
_HEAD = struct.Struct("<4sHH24s12sIIIBBBBhh")
_CAM = struct.Struct("<HH4f4f4fHBB3f")
_TAIL = struct.Struct("<3f3f3f3fffHHBBHiI12s")
assert _HEAD.size == 64 and _CAM.size == 68 and _TAIL.size == 84


class FactoryError(ValueError):
  """a record that must not be used; `.reason` is one of size, magic, version, crc, serial, content"""

  def __init__(self, reason, detail=""):
    super().__init__(f"{reason}: {detail}" if detail else reason)
    self.reason = reason


@dataclass(frozen=True)
class CamLens:
  width: int
  height: int
  fx: float
  fy: float
  cx: float
  cy: float
  k: tuple
  valid_field_deg: float
  rms_px: float
  up: tuple


@dataclass(frozen=True)
class FactoryRecord:
  serial: str
  jig_id: str
  source: int
  crc: int
  unix_time_s: int
  cams: tuple                  # CamLens per physical camera (0, 1)
  cam1_from_cam0_rvec: tuple
  cam1_from_cam0_t: tuple
  accel_rest: tuple
  gyro_bias: tuple


def _text(b):
  try:
    return b.split(b"\x00", 1)[0].decode("ascii")
  except UnicodeDecodeError as ex:
    raise FactoryError("content", "non-ASCII text") from ex


def parse(raw, serial=None):
  """bytes -> FactoryRecord; raises FactoryError.  With `serial` the record must carry exactly that serial (the record is bound to its unit)."""
  raw = bytes(raw)
  if len(raw) != SIZE:
    raise FactoryError("size", f"{len(raw)} bytes")
  if raw[:4] != b"PFCR":
    raise FactoryError("magic")
  ver, size = struct.unpack_from("<HH", raw, 4)
  if ver != VERSION or size != SIZE:
    raise FactoryError("version", f"version {ver}, size {size}")
  crc = struct.unpack_from("<I", raw, 284)[0]
  if crc != zlib.crc32(raw[:284]) & 0xFFFFFFFF:
    raise FactoryError("crc")
  h = _HEAD.unpack_from(raw, 0)
  rec_serial = _text(h[3])
  if serial is not None and rec_serial != serial:
    raise FactoryError("serial", f"record of {rec_serial!r}")
  lens_model, n_cams, source = h[8], h[9], h[10]
  if lens_model != 1 or n_cams != 2 or source not in (SOURCE_JIG, SOURCE_DESIGN, SOURCE_BENCH):
    raise FactoryError("content", f"lens_model {lens_model}, n_cams {n_cams}, source {source}")
  cams = []
  for off in (64, 132):
    c = _CAM.unpack_from(raw, off)
    cams.append(CamLens(c[0], c[1], c[2], c[3], c[4], c[5], tuple(c[6:10]), c[10], c[11], tuple(c[17:20])))
  t = _TAIL.unpack_from(raw, 200)
  vals = [x for c in cams for x in (c.fx, c.fy, c.cx, c.cy, c.valid_field_deg, *c.k, *c.up)] + list(t[:12])
  if not all(math.isfinite(x) for x in vals) or not all(c.width > 0 and c.height > 0 and c.fx > 0 and c.fy > 0 for c in cams):
    raise FactoryError("content", "non-finite or non-positive lens number")
  return FactoryRecord(rec_serial, _text(h[4]), source, crc, h[7], tuple(cams), tuple(t[0:3]), tuple(t[3:6]), tuple(t[6:9]), tuple(t[9:12]))


def source_label(rec):
  """`factorySource` of the calibration for this record: "design" for a stub (source 2) or bench (3) record, else the jig id (a real record)"""
  if rec.source != SOURCE_JIG:
    return DESIGN_LABEL
  jig = rec.jig_id.strip()
  return jig if jig and jig != DESIGN_LABEL else "jig"
