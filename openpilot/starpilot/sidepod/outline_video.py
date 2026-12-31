"""One recorded key picture of a pod video file -> a small grey picture, for the outline learner.  Fail closed: anything unexpected
gives None.  Only the off-by-default bring-up source calls it (`outline_source.RecordedPictures`)."""
import os
import stat
import subprocess

import numpy as np

CODECS = {"h265": "hevc", "h264": "h264"}
CAM_XATTR = "user.sidepod.cam"        # podlinkd marks every video file with its camera number
MAX_UNIT_BYTES = 4 * 2 ** 20
TIMEOUT_S = 1.0                       # one small decode; longer means something is wrong


def ffmpeg_path():
  try:
    import ffmpeg
    return os.path.join(ffmpeg.BIN_DIR, "ffmpeg")
  except Exception:
    return "ffmpeg"


def read_unit(path, offset, length, cam):
  """-> the bytes of one access unit, else None"""
  if not (0 < length <= MAX_UNIT_BYTES and offset >= 0):
    return None
  try:
    fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK)
  except OSError:
    return None
  try:
    st = os.fstat(fd)
    if not stat.S_ISREG(st.st_mode) or offset + length > st.st_size:
      return None
    try:
      if os.getxattr(fd, CAM_XATTR) != str(cam).encode():
        return None                        # the other camera's file
    except OSError:
      pass                                 # a filesystem without attributes: podlinkd then does not mark either
    data = os.pread(fd, length, offset)
  except OSError:
    return None
  finally:
    os.close(fd)
  if len(data) != length or not data.startswith((b"\x00\x00\x00\x01", b"\x00\x00\x01")):
    return None
  return data


def decode_key_picture(path, offset, length, codec, cam, width, height):
  """-> (uint8 (height, width): the brightness plane as recorded, NOT stretched; True if the video is marked full range), else None.
  The caller stretches (`outline_source.from_camera`).  The whole picture is shrunk (area average), nothing is cropped."""
  fmt = CODECS.get(codec)
  data = read_unit(path, offset, length, cam) if fmt else None
  if data is None:
    return None
  args = [ffmpeg_path(), "-hide_banner", "-nostats", "-loglevel", "info", "-threads", "1", "-f", fmt, "-i", "pipe:0", "-an", "-frames:v", "1",
          "-vf", f"scale={width}:{height}:flags=area", "-threads", "1", "-f", "rawvideo", "pipe:1"]
  try:
    run = subprocess.run(args, input=data, capture_output=True, timeout=TIMEOUT_S, check=True)
  except (OSError, subprocess.SubprocessError):
    return None
  out = run.stdout
  # the mark, from the decoder's line about its input, e.g. "... Video: hevc (Main), yuvj420p(pc), ..."
  stream = next((line for line in run.stderr.split(b"\n") if b"Video:" in line), None)
  if stream is None:
    return None
  if len(out) != width * height + 2 * ((width + 1) // 2) * ((height + 1) // 2):      # 4:2:0 as decoded: no format or range conversion
    return None
  return np.frombuffer(out, np.uint8, width * height).reshape(height, width), b"(pc" in stream or b"yuvj" in stream
