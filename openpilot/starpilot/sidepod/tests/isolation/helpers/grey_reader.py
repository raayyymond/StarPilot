"""A second reader of the grey picture file, written from the layout's text and not from the writer (it imports nothing of this project), so
that writer and layout cannot drift together.

The file is <serial>.<camera>.pic in a folder of mode 0700, itself of mode 0600. All numbers little endian; byte offsets:
  0 the four bytes PGRY      4 u16 version, 1            6 u16 header length, 48       8 u8 camera (0, 1)
  9 u8 status, always 0     10 u8 brightness form (0 limited, 1 full)                 11 u8 zero
 12 u32 frame number        16 u32 request number of the .req file                    20 u64 capture time, comma boot ns
 28 u16 width               30 u16 height               32 u32 crc32 of the picture  36 u16 time uncertainty, 0.1 ms (0 = not stated)
 38..47 zero                48 the picture, width * height bytes
The request file <serial>.<camera>.req is 20 bytes: PGRQ, u16 version 1, u16 camera, u32 request number, u64 comma boot ns.
"""
import os
import zlib


def request_bytes(camera: int, number: int, t_ns: int) -> bytes:
  return b"PGRQ" + (1).to_bytes(2, "little") + camera.to_bytes(2, "little") + number.to_bytes(4, "little") + t_ns.to_bytes(8, "little")


def read_picture(path) -> dict:
  """-> the header's values and "pixels"; ValueError for anything the text above does not allow."""
  fd = os.open(path, os.O_RDONLY | os.O_NOFOLLOW)
  try:
    mode = os.fstat(fd).st_mode & 0o7777
    with os.fdopen(os.dup(fd), "rb") as f:
      raw = f.read()
  finally:
    os.close(fd)

  def num(offset: int, size: int) -> int:
    return int.from_bytes(raw[offset:offset + size], "little")

  def need(ok: bool, what: str):
    if not ok:
      raise ValueError(f"grey picture file: {what}")

  need(mode == 0o600, f"mode {mode:o}")
  need(len(raw) >= 48 and raw[:4] == b"PGRY", "no PGRY header")
  need(num(4, 2) == 1 and num(6, 2) == 48, "version or header length")
  need(num(8, 1) in (0, 1) and num(9, 1) == 0 and num(10, 1) in (0, 1) and num(11, 1) == 0, "camera, status or brightness form")
  need(raw[38:48] == bytes(10), "reserved bytes")
  width, height, pixels = num(28, 2), num(30, 2), raw[48:]
  need(width > 0 and height > 0 and len(pixels) == width * height, "length")
  need(zlib.crc32(pixels) == num(32, 4), "crc32")
  return {"camera": num(8, 1), "range": num(10, 1), "frame_id": num(12, 4), "request": num(16, 4), "t_ns": num(20, 8),
          "width": width, "height": height, "uncertainty": num(36, 2), "pixels": pixels}
