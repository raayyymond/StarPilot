"""World helper: a stand-in for the outline learner, a pod process (SIDEPOD_PROC=1). It asks for pictures of both cameras of every pod by
writing request files, reads what comes back with grey_reader.py, and keeps FACTS only (counts and whether the marker was there): no picture
and no byte of one leaves the memory folder. At the end it removes its own request files, as the learner does.

It also plays the other writer the switch opens: the speed and context files of the outline learner that runs on the pod
(podlinkd/outline.h), and notes which status / line files podlinkd wrote for it (names only).

usage: grey_learner.py <facts.json> <seconds> <serial>...      (stopped early with SIGTERM)
"""
import json
import os
import signal
import sys
import time
from pathlib import Path

from openpilot.starpilot.sidepod.tests.isolation.helpers.grey_reader import read_picture, request_bytes
from openpilot.starpilot.sidepod.tools import outline_feed

MARK = b"FAKEPOD-GREY-PIC"
EVERY_S = 0.9


def folder() -> Path:
  prefix = os.environ.get("OPENPILOT_PREFIX", "")
  return Path("/dev/shm/sidepod_grey" + ("_" + prefix if prefix else ""))


def write_whole(path: Path, data: bytes):
  tmp = path.with_name(path.name + ".tmp")
  fd = os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
  try:
    os.fchmod(fd, 0o600)
    os.write(fd, data)
  finally:
    os.close(fd)
  os.replace(tmp, path)


def main():
  out, seconds, serials = Path(sys.argv[1]), float(sys.argv[2]), sys.argv[3:]
  stop = []
  signal.signal(signal.SIGTERM, lambda *_: stop.append(1))
  where = folder()
  where.mkdir(mode=0o700, exist_ok=True)
  os.chmod(where, 0o700)
  outline = Path(outline_feed.folder())
  outline.mkdir(mode=0o700, exist_ok=True)
  os.chmod(outline, 0o700)
  facts = {"requests": 0, "pictures": {}, "bad": [], "marked": True, "outline": []}
  next_ego, turn = 0.0, 0
  seen: dict[str, int] = {}
  number, next_ask, t_end = 0, 0.0, time.monotonic() + seconds
  try:
    while not stop and time.monotonic() < t_end:
      if time.monotonic() >= next_ego:
        next_ego = time.monotonic() + 0.25
        t = time.clock_gettime_ns(time.CLOCK_BOOTTIME)
        if turn % 8 == 0:
          for serial in serials:
            outline_feed.write(str(outline), f"{serial}.context", b"PCTX", outline_feed.context_body(1), t)
        turn += 1
        outline_feed.write(str(outline), "ego", b"PEGO", outline_feed.ego_body(turn), t)
        names = sorted(p.name for p in outline.glob("*.outline"))
        if not set(names) <= set(facts["outline"]):
          facts["outline"] = sorted(set(facts["outline"]) | set(names))
          write_whole(out, json.dumps(facts).encode())
      if time.monotonic() >= next_ask:
        next_ask = time.monotonic() + EVERY_S
        for serial in serials:
          for camera in (0, 1):
            number += 1
            write_whole(where / f"{serial}.{camera}.req", request_bytes(camera, number, time.clock_gettime_ns(time.CLOCK_BOOTTIME)))
            facts["requests"] += 1
      for serial in serials:
        for camera in (0, 1):
          key = f"{serial}.{camera}"
          try:
            p = read_picture(where / f"{key}.pic")
          except FileNotFoundError:
            continue
          except (OSError, ValueError) as e:
            facts["bad"].append(str(e))
            continue
          if p["camera"] != camera:
            facts["bad"].append(f"camera {p['camera']} in the file of camera {camera}")
            continue
          if p["frame_id"] != seen.get(key):
            seen[key] = p["frame_id"]
            facts["pictures"][key] = facts["pictures"].get(key, 0) + 1
            facts["marked"] = facts["marked"] and p["pixels"].startswith(MARK)
            write_whole(out, json.dumps(facts).encode())
      time.sleep(0.05)
  finally:
    for serial in serials:
      for camera in (0, 1):
        (where / f"{serial}.{camera}.req").unlink(missing_ok=True)
      (outline / f"{serial}.context").unlink(missing_ok=True)
    (outline / "ego").unlink(missing_ok=True)
    write_whole(out, json.dumps(facts).encode())


if __name__ == "__main__":
  main()
