#!/usr/bin/env python3
"""Made-up speed and context for a PARKED run of the pod's outline learner (podcalibd, which writes the real ones, runs only while the car is
started).  Writes the two input files of podlinkd/outline.h: `ego` 4 times a second and `<serial>.context` every 2 s.

  outline_feed.py SERIAL [SERIAL ...] [--seconds S] [--side left|right]

Refuses in a release and while the car is started.  The context carries the test seat TEST_SEAT, which podcalibd must never use.  The switch
(SidePodOutlineLearner) is not touched: set it for the run and restore it.
"""
import argparse
import os
import struct
import sys
import time

from openpilot.common.params import Params
from openpilot.starpilot.sidepod import release

TEST_SEAT = 0xFFFFFFFF
EGO = struct.Struct("<HHIQQII")                        # pl_ego_state; the time is filled in by podlinkd
CONTEXT = struct.Struct("<HHBBBBQ7II")                 # the head of pl_outline_context
CAMERA = struct.Struct("<9f3f3f8fHHBBBBI")             # pl_outline_context_cam
ROTATIONS = ((0, 0, 1, -1, 0, 0, 0, -1, 0), (0, 0, -1, 1, 0, 0, 0, -1, 0))   # wire camera 0 forward, 1 rear


def folder():
  prefix = os.environ.get("OPENPILOT_PREFIX", "")
  return "/dev/shm/sidepod_outline" + (f"_{prefix}" if prefix else "")


def ego_body(road_mm, speed_mm_s=0):
  return EGO.pack(1, 1, speed_mm_s, 0, road_mm, 0, 0)


def context_body(side):
  head = CONTEXT.pack(1, 1, 0, side, 3, 0, 0, TEST_SEAT, 1, 1, 0, 0, 1, 1, 0)
  cams = [CAMERA.pack(*ROTATIONS[i], 0.0, 0.9, 1.0, 1.0, 1.0, 1.0, 600.0, 600.0, 960.0, 540.0, 0.0, 0.0, 0.0, 0.0, 1920, 1080, i, 0, 0, 0, 0)
          for i in range(2)]
  return head + b"".join(cams)


def write(directory, name, magic, body, t_ns):
  tmp = os.path.join(directory, name + ".tmp")
  try:
    os.unlink(tmp)
  except FileNotFoundError:
    pass
  fd = os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_EXCL | os.O_NOFOLLOW, 0o600)
  try:
    os.fchmod(fd, 0o600)
    os.write(fd, struct.pack("<4sHHQ", magic, 1, 0, t_ns) + body)
  finally:
    os.close(fd)
  os.replace(tmp, os.path.join(directory, name))


def refusal(params):
  """why the tool may not run now, or None"""
  if release.release_file_present():
    return "refused: this is a release"
  if params.get_bool("IsOffroad") is not True:
    return "refused: the car is started (or that is not known)"
  return None


def main(argv=None):
  ap = argparse.ArgumentParser(description=__doc__.split("\n", 1)[0])
  ap.add_argument("serial", nargs="+")
  ap.add_argument("--seconds", type=float, default=60.0)
  ap.add_argument("--side", choices=("left", "right"), default="left")
  args = ap.parse_args(argv)
  params = Params()
  why = refusal(params)
  if why:
    print(why, file=sys.stderr)
    return 2
  if any(not s or len(s) > 64 or not all(c.isascii() and (c.isalnum() or c in "_-") for c in s) for s in args.serial):
    print("refused: not a pod serial", file=sys.stderr)
    return 2
  directory = folder()
  os.makedirs(directory, mode=0o700, exist_ok=True)
  end, turn = time.monotonic() + args.seconds, 0
  try:
    while time.monotonic() < end:
      why = refusal(params)
      if why:
        print(why, file=sys.stderr)
        return 2
      t = time.clock_gettime_ns(time.CLOCK_BOOTTIME)
      if turn % 8 == 0:
        for serial in args.serial:
          write(directory, f"{serial}.context", b"PCTX", context_body(1 if args.side == "left" else 2), t)
      write(directory, "ego", b"PEGO", ego_body(turn * 100), t)
      turn += 1
      time.sleep(0.25)
  finally:
    for name in ["ego", *[f"{s}.context" for s in args.serial]]:
      try:
        os.unlink(os.path.join(directory, name))
      except FileNotFoundError:
        pass
  return 0


if __name__ == "__main__":
  sys.exit(main())
