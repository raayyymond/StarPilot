"""THE PICTURE SOURCE of the outline learner: the one replaceable part of `podoutlined`.

THE LEARNER'S INPUT, stated here and nowhere else: uint8 grey of (height/4, width/4), the whole picture area-averaged, nothing cropped, in
FULL RANGE made from the camera's limited-range brightness plane: 16 -> 0, 235 -> 255, clipped (a marked range is not trusted to hold:
values outside it are cut to 0 or 255, never wrapped).  The stretch is applied at most once, in `load` of a source, by `from_camera`.
What says whether it is applied: a pod picture's brightness-form header; for the bring-up source the video's range mark.  A picture said
to be full range is taken as it is.  A wrong mark in the other direction (camera values taken as full range) is only a brightness scale,
which the evidence does not depend on.

Pictures are irregular and droppable.  Each carries its CAPTURE time (comma boot time); the process takes speed, road and angles of that
time, never of the arrival.  A source may hand over only its newest, and `load` returning None is normal.

The interface:
  want(cameras, now_ns)     the (serial, wire camera) that want a picture now
  take(key, now_ns)         -> Shot or None
  load(shot, width, height) -> the learner's input, or None
  drop(serial), clear()
  on_link_state(msg), on_encode(msg, now_ns)    for a source that watches the recorder

Two sources:
  `PodGreyPictures`    THE PRODUCT PATH: the pod sends a small grey picture on request.  The link daemon hands it over in a small file in
                       memory; this side asks with a small request file.  The layout below is the WORKING DRAFT agreed with the link side
                       (binding only once their feature is reviewed); everything that knows it is in this module.
  `RecordedPictures`   OFF BY DEFAULT, for development and bring-up only: decodes recorded key pictures with ffmpeg, at most one in
                       `DECODE_EVERY_NS` for the whole process.
"""
from dataclasses import dataclass
import os
import re
import struct
import zlib

import numpy as np

from openpilot.starpilot.sidepod import outline_video
from openpilot.starpilot.sidepod.podcal import outline_status
from openpilot.starpilot.sidepod.podcal import seat as seat_mod

GREY_DIR = "/dev/shm/sidepod_grey"
# little endian.  Request: magic, version, wire camera, request number, comma boot time ns
REQUEST = struct.Struct("<4sHHIQ")
REQUEST_MAGIC = b"PGRQ"
# picture: magic, version, header bytes, camera, status, brightness form, 0, frame, request number, CAPTURE time (comma boot ns), width,
# height, crc32 of the picture; padded to HEADER_BYTES, then width x height bytes.  Bytes 36-37 are the link side's (capture-time
# uncertainty, 0.1 ms, 0 = not stated): not read here, any value accepted
PICTURE = struct.Struct("<4sHHBBBBIIQHHI")
PICTURE_MAGIC = b"PGRY"
VERSION = 1
HEADER_BYTES = 48
MAX_PICTURE_BYTES = HEADER_BYTES + 480 * 320
FORM_CAMERA, FORM_FULL = 0, 1         # brightness form: the camera's limited range / full range already
REQUEST_AGAIN_NS = 900_000_000        # an unanswered request is made anew after this
MAX_AGE_NS = 2_000_000_000            # a picture captured longer ago than this is no picture
MAX_AHEAD_NS = 200_000_000            # ... and one stamped further ahead of now than this has a wrong time: it must not be remembered
DECODE_EVERY_NS = 7_500_000_000       # the bring-up decoder: 8 pictures a minute at most, over all cameras
_DIRECTORY = re.compile(r"[^/\\]+--(0|[1-9][0-9]{0,5})")
_FILE = re.compile(r"pod_[lr][fr]\.(hevc|h264)")


def grey_dir():
  """the hand-over folder; with `OPENPILOT_PREFIX` set it gets that suffix (several test worlds share one PC)"""
  prefix = os.environ.get("OPENPILOT_PREFIX")
  return f"{GREY_DIR}_{prefix}" if prefix else GREY_DIR


def from_camera(plane):
  """shrunk camera brightness values (uint8, limited range) -> the learner's input"""
  return np.clip((plane.astype(np.float32) - 16.0) * (255.0 / 219.0) + 0.5, 0, 255).astype(np.uint8)


@dataclass
class Shot:
  t_ns: int                           # capture, comma boot time
  cam: int
  data: object                        # what `load` of the source needs
  size: tuple                         # (width, height) of the picture or video it comes from


class PodGreyPictures:
  """the pod's small grey pictures, handed over by the link daemon"""

  def __init__(self, directory=None, count=lambda key: None):
    self.directory, self.count = grey_dir() if directory is None else directory, count
    self.asked = {}                     # key -> when
    self.taken = {}                     # key -> capture time of the newest picture taken
    self.number = 0

  def _path(self, key, kind):
    serial, cam = key
    if not seat_mod._SERIAL.fullmatch(serial) or cam not in (0, 1):
      raise ValueError("key")
    return os.path.join(self.directory, f"{serial}.{cam}.{kind}")

  def _remove(self, key):
    self.asked.pop(key, None)
    try:
      os.unlink(self._path(key, "req"))
    except (OSError, ValueError):
      pass

  def want(self, cameras, now_ns):
    for key in [k for k in self.asked if k not in cameras]:
      self._remove(key)
    for key in cameras:
      if now_ns - self.asked.get(key, -REQUEST_AGAIN_NS) < REQUEST_AGAIN_NS:
        continue
      try:
        os.makedirs(self.directory, mode=0o700, exist_ok=True)
        path = self._path(key, "req")
        self.number = (self.number + 1) & 0xffffffff
        fd = os.open(path + ".tmp", os.O_WRONLY | os.O_CREAT | os.O_TRUNC | os.O_NOFOLLOW, 0o600)
        try:
          os.write(fd, REQUEST.pack(REQUEST_MAGIC, VERSION, key[1], self.number, now_ns))
        finally:
          os.close(fd)
        os.replace(path + ".tmp", path)
        self.asked[key] = now_ns
      except (OSError, ValueError):
        self.count("requestUnwritable")

  def take(self, key, now_ns):
    """the newest picture of this camera, once"""
    try:
      fd = os.open(self._path(key, "pic"), os.O_RDONLY | os.O_NONBLOCK | os.O_NOFOLLOW)
    except (OSError, ValueError):
      return None
    try:
      st = os.fstat(fd)
      if not outline_status.safe_file(st) or st.st_mode & 0o077:
        self.count("greyUnsafe")
        return None
      data = os.read(fd, MAX_PICTURE_BYTES + 1)
    except OSError:
      return None
    finally:
      os.close(fd)
    if len(data) < HEADER_BYTES or len(data) > MAX_PICTURE_BYTES:
      self.count("greyRefused")
      return None
    magic, version, header, cam, status, form, _, _, _, t_ns, width, height, crc = PICTURE.unpack_from(data)
    if magic != PICTURE_MAGIC or version != VERSION or header != HEADER_BYTES or cam != key[1] or t_ns <= self.taken.get(key, -1):
      if magic != PICTURE_MAGIC or version != VERSION or header != HEADER_BYTES or cam != key[1]:
        self.count("greyRefused")
      return None
    if t_ns - now_ns > MAX_AHEAD_NS:    # before `taken`: every good picture after it would count as already seen
      self.count("greyFuture")
      return None
    self.taken[key] = t_ns
    if key in self.asked:               # answered: the next request may follow at once; the file is still ours to remove
      self.asked[key] = -REQUEST_AGAIN_NS
    if now_ns - t_ns > MAX_AGE_NS:
      self.count("greyOld")
      return None
    pixels = data[HEADER_BYTES:]
    if status != 0:
      self.count("greyDropped")
      return None
    if form not in (FORM_CAMERA, FORM_FULL) or len(pixels) != width * height or zlib.crc32(pixels) != crc:
      self.count("greyRefused")
      return None
    return Shot(t_ns, cam, (form, pixels), (width, height))

  def load(self, shot, width, height):
    if shot.size != (width, height):
      return None
    form, pixels = shot.data
    plane = np.frombuffer(pixels, np.uint8).reshape(height, width)
    return from_camera(plane) if form == FORM_CAMERA else plane

  def drop(self, serial):
    for key in [k for k in self.asked if k[0] == serial]:
      self._remove(key)

  def clear(self):
    for key in list(self.asked):
      self._remove(key)

  def on_link_state(self, msg):
    pass

  def on_encode(self, msg, now_ns):
    pass


class RecordedPictures:
  """BRING-UP ONLY.  Notes where the newest recorded key picture of each wanted camera lies (`podEncodeIdx`, `podLinkState`) and decodes it."""

  def __init__(self, root, decode=outline_video.decode_key_picture, count=lambda key: None):
    self.root, self.decode, self.count = root, decode, count
    self.slots = {}
    self.route, self.paths = "", {}     # (slot, wire camera, segment) -> video file
    self.wanted = set()
    self.newest = {}                    # (serial, wire camera) -> (place, t_ns, offset, length, codec, size)
    self.next_ns = 0

  def clear(self):
    self.wanted, self.newest = set(), {}

  def drop(self, serial):
    for key in [k for k in self.newest if k[0] == serial]:
      del self.newest[key]

  def want(self, cameras, now_ns):
    self.wanted = set(cameras)
    for key in [k for k in self.newest if k not in self.wanted]:       # not needed: nothing is held or decoded
      del self.newest[key]

  def take(self, key, now_ns):
    got = self.newest.get(key)
    if got is None or now_ns < self.next_ns:
      return None
    place, t_ns, offset, length, codec, size = got
    path = self.paths.get(place)
    if path is None:
      return None
    del self.newest[key]
    self.next_ns = now_ns + DECODE_EVERY_NS
    return Shot(t_ns, place[1], (path, offset, length, codec), size)

  def load(self, shot, width, height):
    if shot.size[0] * height != shot.size[1] * width:          # a cropped video would put the outline elsewhere
      self.count("videoShape")
      return None
    path, offset, length, codec = shot.data
    got = self.decode(path, offset, length, codec, shot.cam, width, height)
    if got is None:
      return None
    plane, full = got
    return plane if full else from_camera(plane)

  def on_link_state(self, msg):
    for lp in msg.podLinkState.pods:
      serial, slot = str(lp.serial), int(lp.slot)
      self.slots[slot] = serial
      rec = lp.recording
      directory = str(rec.directory)
      if not _DIRECTORY.fullmatch(directory):
        continue
      route, _, number = directory.rpartition("--")
      if route != self.route:
        self.route, self.paths, self.newest = route, {}, {}       # a segment number of another drive must not find this drive's file
      for cam, name in enumerate(rec.files):
        name = str(name)
        if cam > 1 or not _FILE.fullmatch(name):
          continue
        self.paths.setdefault((slot, cam, int(number)), os.path.join(self.root, directory, name))

  def on_encode(self, msg, now_ns):
    m = msg.podEncodeIdx
    if not m.written or int(m.flags) & 3 != 3 or int(m.segmentNum) < 0:
      return
    serial, cam, codec = self.slots.get(int(m.pod)), int(m.cam), str(m.codec)
    if (serial, cam) not in self.wanted or codec not in outline_video.CODECS:
      return
    t_ns = int(m.midExposureNs) or int(m.rxNs) or now_ns
    if t_ns - now_ns > MAX_AHEAD_NS:
      self.count("greyFuture")
      return
    self.newest[(serial, cam)] = ((int(m.pod), cam, int(m.segmentNum)), t_ns, int(m.fileOffset),
                                  int(m.length), codec, (int(m.width), int(m.height)))
