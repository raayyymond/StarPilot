"""Test helper: the golden factory record of POD_FACTORY_CAL.md section 5 (ppusb/factory/golden/record_golden.hex) and variants of it.  No tests here."""
import struct
import zlib

GOLDEN_SERIAL = "0123456789ABCDEF"
_HEX = ("5046435201002001303132333435363738394142434445460000000000000000"
        "424f4f54482d50312d523100bebafeca00000100400b1c6b01020100350cc401"
        "8007000500104c4400e04b440060704400901f44000000bdcdcc4c3c000080bb"
        "cdcc1c3a0000a3420000003e0000403f0000403ed20460030000803e000000bf"
        "0000503f8007000500004b4400f04a4400b06f44006020443333f3bc5839343c"
        "b37b72bbe02d103a0080a0420000103e0000503f0000503ea4045e03000080be"
        "000000bf0000503f00000000db0fc93f000000000000803d000000000000003d"
        "0000003e00001cc10000003f6f12833a6f1203bb6f12033a0000c03f8fc2f53c"
        "f000d007020208000cfeffff983a000000000000000000000000000003c96c10")


def golden():
  b = bytes.fromhex(_HEX)
  assert len(b) == 288 and struct.unpack_from("<I", b, 284)[0] == zlib.crc32(b[:284]) & 0xFFFFFFFF
  return b


def refresh_crc(b):
  b = bytearray(b)
  struct.pack_into("<I", b, 284, zlib.crc32(bytes(b[:284])) & 0xFFFFFFFF)
  return bytes(b)


def record_for(serial, source=1, version=1):
  """the golden record for another unit: serial replaced, `source` set, crc refreshed (what link/tests/fakepod.cpp serves)"""
  b = bytearray(golden())
  b[8:32] = serial.encode().ljust(24, b"\x00")
  b[58] = source
  struct.pack_into("<H", b, 4, version)
  return refresh_crc(b)


def lens_changed(b, factor=1.15):
  """the first camera's fx scaled (a lens block that does not describe this unit); the crc is NOT refreshed here"""
  b = bytearray(b)
  fx = struct.unpack_from("<f", b, 68)[0]
  struct.pack_into("<f", b, 68, fx * factor)
  return bytes(b)


def flip(b, off, mask=0x10, fix_crc=False):
  """one corrupted byte (the crc is left alone unless fix_crc)"""
  b = bytearray(b)
  b[off] ^= mask
  return refresh_crc(b) if fix_crc else bytes(b)
