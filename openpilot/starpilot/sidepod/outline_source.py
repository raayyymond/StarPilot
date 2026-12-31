"""THE PICTURE SOURCE of the outline learner: the one replaceable part of `podoutlined`.  Which source it will be is not decided yet; this
one reads the pod's recorded video and delivers only while the car STANDS, so the learner does not yet learn while driving.

THE LEARNER'S INPUT, stated here and nowhere else: uint8 grey of (height/4, width/4), the whole picture area-averaged, nothing cropped, in
FULL RANGE made from the camera's limited-range brightness plane: 16 -> 0, 235 -> 255, clipped.  The stretch is applied once, inside the
source, by `from_camera`: every source hands it the camera's own shrunk values (a video decoder's brightness plane, or what a pod sends).
How the video is marked does not matter.

Pictures may be irregular and dropped: each carries the time, speed and condition of its CAPTURE, a source may hand over only its newest,
and `load` returning None is normal.  Road without a delivered picture does not count towards giving up.

What the learner process needs from a source:
  on_link_state(msg), on_encode(msg, now_ns, speed, condition)   the messages it may watch (speed None: no fresh speed)
  ready(speed, standstill, fresh) -> may pictures be delivered now
  waiting() -> the (serial, wire camera) that have something; take(key) -> Shot or None
  load(shot, width, height) -> uint8 (height, width) grey, or None (the picture did not arrive)
  drop(serial), clear()

A `Shot` carries the condition in force when its picture was taken (`cond.key`, `cond.rotation`), its time, speed and whatever the source
needs to load it.
"""
from collections import deque
from dataclasses import dataclass
import os
import re

import numpy as np

from openpilot.starpilot.sidepod import outline_video

QUEUE_MAX = 4000                      # noted pictures per camera; the oldest go first
STAND_SPEED = 0.3                     # m/s: below this, and `standstill`, the car stands
_DIRECTORY = re.compile(r"[^/\\]+--(0|[1-9][0-9]{0,5})")
_FILE = re.compile(r"pod_[lr][fr]\.(hevc|h264)")


def from_camera(plane):
  """shrunk camera brightness values (uint8, limited range) -> the learner's input"""
  return np.clip((plane.astype(np.float32) - 16.0) * (255.0 / 219.0) + 0.5, 0, 255).astype(np.uint8)


@dataclass
class Shot:
  cond: object
  t: float
  speed: float
  place: tuple                        # (slot, wire camera, segment number) until the file is known
  offset: int
  length: int
  codec: str
  path: str | None


class RecordedPictures:
  """notes where recorded key pictures lie (`podEncodeIdx`, `podLinkState`) and decodes them later"""

  def __init__(self, root, decode=outline_video.decode_key_picture, count=lambda key: None):
    self.root, self.decode, self.count = root, decode, count
    self.slots = {}
    self.route, self.paths = "", {}     # (slot, wire camera, segment) -> video file
    self.queues = {}                    # (serial, wire camera) -> deque of Shot

  def clear(self):
    self.queues = {}

  def drop(self, serial):
    for key in [k for k in self.queues if k[0] == serial]:
      del self.queues[key]

  def waiting(self):
    return [k for k, q in self.queues.items() if q]

  def take(self, key):
    q = self.queues.get(key)
    return q.popleft() if q else None

  def ready(self, speed, standstill, fresh):
    return fresh and standstill and speed < STAND_SPEED

  def load(self, shot, width, height):
    if shot.path is None:
      return None
    plane = self.decode(shot.path, shot.offset, shot.length, shot.codec, shot.place[1], width, height)
    return None if plane is None else from_camera(plane)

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
        self.route, self.paths = route, {}
        for q in self.queues.values():             # a segment number of another drive must not find this drive's file
          for shot in q:
            if shot.path is None:
              shot.place = (-1, -1, -1)
      segment = int(number)
      for cam, name in enumerate(rec.files):
        name = str(name)
        if cam > 1 or not _FILE.fullmatch(name) or (slot, cam, segment) in self.paths:
          continue
        path = self.paths[(slot, cam, segment)] = os.path.join(self.root, directory, name)
        for q in self.queues.values():
          for shot in q:
            if shot.path is None and shot.place == (slot, cam, segment):
              shot.path = path

  def on_encode(self, msg, now_ns, speed, condition):
    """note one recorded key picture, when everything is right at this moment.  `condition(serial, cam, now_ns)` -> Condition or None"""
    m = msg.podEncodeIdx
    if speed is None or not m.written or int(m.flags) & 3 != 3 or int(m.segmentNum) < 0:
      return
    serial, cam = self.slots.get(int(m.pod)), int(m.cam)
    codec = str(m.codec)
    if serial is None or cam not in (0, 1) or codec not in outline_video.CODECS:
      return
    cond = condition(serial, cam, now_ns)
    if cond is None:
      return
    if int(m.width) * cond.key.height != int(m.height) * cond.key.width:          # a cropped video would put the outline elsewhere
      self.count("videoShape")
      return
    place = (int(m.pod), cam, int(m.segmentNum))
    q = self.queues.get((serial, cam))
    if q is None:
      q = self.queues[(serial, cam)] = deque(maxlen=QUEUE_MAX)
    t = (int(m.midExposureNs) or int(m.rxNs) or now_ns) / 1e9
    q.append(Shot(cond, t, speed, place, int(m.fileOffset), int(m.length), codec, self.paths.get(place)))
