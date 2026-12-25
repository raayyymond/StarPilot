#!/usr/bin/env python3
"""Snapshot of what produced a pod recording, taken on the comma at the start and at the end of a drive (../DRIVE_DAY.md).

  python3 -B -m openpilot.starpilot.sidepod.tools.drive_snapshot make-sheet     # once: the owner's numbers, to fill in
  python3 -B -m openpilot.starpilot.sidepod.tools.drive_snapshot start | end

podlogd also runs it by itself (podlog/autosnap.py): start, every 10 minutes (`periodic`) and end of every route.

Safe while driving: low priority, a few seconds, reads only (no params, no msgq socket, nothing of the stock system is opened but folder
NAMES of the stock log root), and it writes ONE file, `<pod root>/drive/<route>/snapshot_<start|end>_<UTC>.json`. What cannot be read is
null and named with its reason in "missing"; nothing is guessed.
"""
import os
import sys

if __name__ == "__main__":                      # before the slow imports: marked as a pod process and at low priority
  if "SIDEPOD_PROC" not in os.environ:          # the marker is read from the environment given at exec: start again with it
    os.execve(sys.executable, [sys.executable, "-B", "-m", "openpilot.starpilot.sidepod.tools.drive_snapshot", *sys.argv[1:]],
              {**os.environ, "SIDEPOD_PROC": "1"})
  os.nice(10)

import argparse
import hashlib
import json
import math
import re
import subprocess
import time
from pathlib import Path
from types import SimpleNamespace

sys.dont_write_bytecode = True

from openpilot.common.hardware.hw import Paths
from openpilot.starpilot.sidepod import preferences
from openpilot.starpilot.sidepod.podlog import podlogd
from openpilot.starpilot.sidepod.podlog.paths import pod_log_root
from openpilot.starpilot.sidepod.preferences import CALIBRATION_DIR

CODE_TREE = Path(__file__).resolve().parents[4]
STAMP_PATH = "/data/sidepod-wt/DEPLOY_STAMP"
SHEET_PATH = "/data/sidepod-wt/drive_sheet.txt"
ACTIVE_S = 15.0                      # a drive is being recorded if its pod segment got data this recently
PRESET_KBPS = {"off": 0, "record": 4000, "high": 12000, "max": 80000}   # video kbit/s per camera: preset_kbps of podlinkd/prefs.cc
CAM_KBPS_MIN, CAM_KBPS_MAX = 250, 80000                                  # PL_CFG_KBPS_MIN / _MAX of link/podlink.h
TAIL_FRAMES = 40                     # zstd frames (at most 1 s each) read back from the end of a log
PROGRAMS = ("podlinkd",)
# what "uncommitted changes" looks at: hand-written sources. A build rewrites tracked products (libraries, generated code), which would make
# every built tree "dirty" and hide the one edited file among them
SOURCES = ("*.py", "*.cc", "*.cpp", "*.h", "*.hpp", "*.capnp", "*.sh", ":(exclude)*c_generated_code/*", ":(exclude)*models/generated/*")

SHEET_NUMBERS = ("height_forward_start_cm", "height_rear_start_cm", "height_forward_end_cm", "height_rear_end_cm",
                 "lens_to_front_wheel_cm", "lens_outward_cm")
SHEET_TEXT = ("lens_ahead_or_behind_wheel", "car_side", "forward_camera", "enclosure_version", "imu_as_readme", "pictures_turned",
              "lens_file_forward", "lens_sha256_forward", "lens_file_rear", "lens_sha256_rear", "notes")
SHEET_END_ONLY = ("height_forward_end_cm", "height_rear_end_cm")
SHEET_TEMPLATE = """# Numbers for the drive. Write the value after '='. Leave a line empty if you do not know it: never guess.
# Height: middle of the lens straight down to the ground, car parked level. cm, to the half.
height_forward_start_cm =
height_rear_start_cm =
# fill these two in at the END of the drive, before the pod is touched
height_forward_end_cm =
height_rear_end_cm =
# horizontal distance along the car, forward camera lens to the centre of the front wheel
lens_to_front_wheel_cm =
# ahead or behind (is the lens ahead of the wheel centre, or behind it)
lens_ahead_or_behind_wheel =
# lens outward from the body surface
lens_outward_cm =
# left or right
car_side =
# H3 or H4: the camera that looks forward
forward_camera =
# printed enclosure: v8, v9 or v10
enclosure_version =
# yes or no: IMU mounted as the README says (parts side to the car, wire edge up)
imu_as_readme =
# none or both-flips: are the pictures turned in the sensor (the cameras are mounted upright on the car: none)
pictures_turned = none
# lens calibration result files and their sha256 (PowerShell: Get-FileHash <file>)
lens_file_forward =
lens_sha256_forward =
lens_file_rear =
lens_sha256_rear =
notes =
"""


def clean(v):
  """capnp to_dict() output -> JSON: bytes as hex, not-finite floats as null."""
  if isinstance(v, dict):
    return {k: clean(x) for k, x in v.items()}
  if isinstance(v, (list, tuple)):
    return [clean(x) for x in v]
  if isinstance(v, (bytes, bytearray)):
    return bytes(v).hex()
  if isinstance(v, float) and not math.isfinite(v):
    return None
  return v


class Missing(dict):
  """{dotted name: why it is null}"""
  def why(self, name: str, reason: str):
    self[name] = reason
    return None


def read_sheet(path: str, when: str, missing: Missing) -> dict:
  values = dict.fromkeys(SHEET_NUMBERS + SHEET_TEXT)
  try:
    with open(path, encoding="utf-8-sig") as f:
      lines = f.read().splitlines()
  except (OSError, UnicodeDecodeError) as e:
    missing.why("sheet", f"cannot read {path}: {e}")
    return {"path": path, "values": values, "unknownLines": []}
  unknown, given = [], {}
  for line in lines:
    line = line.strip()
    if not line or line.startswith("#"):
      continue
    key, eq, value = line.partition("=")
    if eq and key.strip() in values:
      given[key.strip()] = value.strip()
    else:
      unknown.append(line)
  for key in values:
    text = given.get(key, "")
    if not text:
      if key != "notes" and not (when != "end" and key in SHEET_END_ONLY):
        missing.why(f"sheet.{key}", "not filled in")
      continue
    if key in SHEET_NUMBERS:
      try:
        number = float(text.replace(",", "."))
      except ValueError:
        number = math.nan
      values[key] = number if math.isfinite(number) else missing.why(f"sheet.{key}", f"not a number: {text!r}")
    elif key.startswith("lens_sha256"):
      values[key] = text.lower() if re.fullmatch(r"[0-9a-fA-F]{64}", text) else missing.why(f"sheet.{key}", "not a sha256 (64 hex digits)")
    else:
      values[key] = text
  return {"path": path, "values": values, "unknownLines": unknown}


def sha256_file(path) -> str:
  h = hashlib.sha256()
  with open(path, "rb") as f:
    while chunk := f.read(1 << 20):
      h.update(chunk)
  return h.hexdigest()


def clocks() -> dict:
  """The comma's clocks at one moment (pod stamps use BOOTTIME; stock messages from Python programs use MONOTONIC)."""
  mono0 = time.clock_gettime_ns(time.CLOCK_MONOTONIC)
  boot = time.clock_gettime_ns(time.CLOCK_BOOTTIME)
  wall = time.time_ns()
  mono1 = time.clock_gettime_ns(time.CLOCK_MONOTONIC)
  mono = (mono0 + mono1) // 2
  return {"bootNs": boot, "monoNs": mono, "wallNs": wall, "bootMinusMonoNs": boot - mono, "wallMinusBootNs": wall - boot,
          "readSpreadNs": mono1 - mono0}


def git(tree: Path, *args: str) -> tuple[str | None, str]:
  """-> (output, "") or (None, why). Read-only: no lock is taken, so the index is not rewritten."""
  try:
    r = subprocess.run(["git", "-C", str(tree), *args], capture_output=True, text=True, timeout=10,
                       env={**os.environ, "GIT_OPTIONAL_LOCKS": "0"})
  except (OSError, UnicodeDecodeError, subprocess.TimeoutExpired) as e:
    return None, str(e)[:200]
  return (r.stdout, "") if r.returncode == 0 else (None, r.stderr.strip()[:200])


def git_state(tree: Path, missing: Missing) -> dict:
  """The commit of the code tree and whether tracked SOURCE files (SOURCES) differ from it (the Python programs run from those files)."""
  head, why = git(tree, "rev-parse", "HEAD")
  out = {"gitHead": head.strip() if head else missing.why("comma.gitHead", why), "gitSourcesDirty": None, "gitSourcesChanged": [], "gitSourcesScope": list(SOURCES)}
  status, why = git(tree, "status", "--porcelain", "--untracked-files=no", "--", *SOURCES)
  if status is None:
    missing.why("comma.gitSourcesDirty", why)
  else:
    lines = status.splitlines()
    out.update(gitSourcesDirty=bool(lines), gitSourcesChanged=[ln[3:] for ln in lines[:20]])
  return out


def deploy_stamp(path: str, tree: Path, missing: Missing) -> str | None:
  """The stamp of the side folder, only when the code that runs IS in that folder (an installed tree is named by its git commit)."""
  folder = Path(path).resolve().parent
  if not Path(tree).resolve().is_relative_to(folder):
    return missing.why("comma.deployStamp", f"the running code ({tree}) is not in {folder}: see gitHead")
  try:
    with open(path, encoding="utf-8") as f:
      return f.readline().strip() or missing.why("comma.deployStamp", f"{path} is empty")
  except (OSError, UnicodeDecodeError) as e:
    return missing.why("comma.deployStamp", str(e))


def running_programs(proc: str, missing: Missing) -> dict:
  """The pod programs that run right now: which file, and its hash (that is the code that records, whatever the checkout says)."""
  found = {}
  for pid in os.listdir(proc) if os.path.isdir(proc) else []:
    if not pid.isdigit():
      continue
    try:
      exe = os.readlink(os.path.join(proc, pid, "exe"))
      name = os.path.basename(exe.removesuffix(" (deleted)"))
      if name in PROGRAMS:
        found[name] = {"path": exe, "sha256": sha256_file(os.path.join(proc, pid, "exe"))}
    except OSError:
      continue
  for name in PROGRAMS:
    if name not in found:
      found[name] = missing.why(f"comma.running.{name}", "not running")
  return found


def recordings(pod_root: str) -> list[tuple[float, str, str]]:
  """(mtime, segment folder, log file) of every pod log file, newest first."""
  out = []
  for name in podlogd.segment_dirs(pod_root):
    for path in podlogd.log_files(os.path.join(pod_root, name)):
      try:
        out.append((os.stat(path).st_mtime, name, path))
      except OSError:
        pass
  return sorted(out, reverse=True)


def tail_events(path: str, want: set, frames: int = TAIL_FRAMES) -> dict:
  """The newest event of each (service, camera) in `want`, reading zstd frames from the END of one pod log."""
  import zstandard as zstd
  from openpilot.cereal import log
  try:
    with open(path, "rb") as f:
      data = f.read()
  except OSError:
    return {}
  found, end = {}, len(data)
  for _ in range(frames):
    pos = data.rfind(podlogd.ZSTD_MAGIC, 0, end)
    if pos < 0:
      break
    end = pos
    try:
      d = zstd.ZstdDecompressor().decompressobj()
      out = d.decompress(data[pos:])
      if not d.eof:                                # the frame being written now
        continue
      events = list(log.Event.read_multiple_bytes(out))
    except Exception:  # noqa: BLE001 - a damaged frame, or the magic bytes inside compressed data
      continue
    for ev in reversed(events):
      which = ev.which()
      if which in want:
        key = (which, getattr(ev, which).cam if which != "podLinkState" else 0)
        if key not in found:
          found[key] = getattr(ev, which).to_dict()
    if want <= {k[0] for k in found} and len(found) >= 5:      # link + two cameras of each model
      break
  return found


def pod_report(files: list, now: float, missing: Missing) -> dict:
  """What the pod says about itself (podLinkState: build, settings, clock, health) and which models ran (podDetections / podLanes)."""
  want = {"podLinkState", "podDetections", "podLanes"}
  found, origin, age, source = {}, {}, None, None
  for mtime, _, path in files[:4]:
    got = tail_events(path, want - {k[0] for k in found})
    if ("podLinkState", 0) in got:
      age, source = now - mtime, path
    for k, v in got.items():
      if k not in found:
        found[k] = v
        origin[k] = (path, round(now - mtime, 1))
    if want <= {k[0] for k in found}:
      break
  link = found.get(("podLinkState", 0))
  out = {"source": source, "ageS": None if age is None else round(age, 1), "commaAdjtimexFreq": None, "pods": None, "models": []}
  if link is None:
    missing.why("pod.pods", "no podLinkState in the newest pod logs")
  else:
    out["commaAdjtimexFreq"] = link.get("commaAdjtimexFreq")
    pods = []
    for p in link.get("pods", []):
      p.get("sync", {}).pop("bins", None)
      p.pop("factoryRecord", None)
      pods.append(p)
    out["pods"] = clean(pods)
    for p in out["pods"]:
      if not (p.get("appSha256Head") or "").strip("0"):
        missing.why("pod.programHash", f"the pod reports version {p.get('swVersion')!r} and no program hash (all zero)")
  for (which, cam), msg in sorted(found.items()):
    if which != "podLinkState":
      out["models"].append({"service": which, "cam": cam, "modelIdSha256Head": msg.get("modelId", 0).to_bytes(4, "little").hex(),
                            "source": origin[(which, cam)][0], "ageS": origin[(which, cam)][1]})
  if not out["models"]:
    missing.why("pod.models", "no detections or lane messages in the newest pod logs")
  missing.why("pod.modelSha256", "only the first 4 bytes of each model's sha256 reach the comma")
  missing.why("pod.pictureFlip", "the pod does not report it: see sheet.pictures_turned")
  return out


def recording_state(pod_root: str, stock_root: str, files: list, when: str, now: float, missing: Missing, wanted: str | None = None) -> dict:
  """The pod segment (and its stock twin, by NAME only) that is being written; for `end`, else the last one of a drive.
  `wanted`: the route, when the caller (podlogd) knows it."""
  routes = [(mtime, name) for mtime, name, _ in files if not name.startswith("offroad_") and (wanted is None or name.rpartition("--")[0] == wanted)]
  out = {"route": None, "segment": None, "segmentDir": None, "active": False, "ageS": None, "videoFiles": {}, "stockSegment": None}
  if not routes:
    missing.why("recording.route", f"the pod root has no segment of route {wanted}" if wanted else "the pod root has no drive segment")
    return out
  mtime, name = routes[0]
  seg = os.path.join(pod_root, name)
  try:
    videos = {f: os.path.getsize(os.path.join(seg, f)) for f in sorted(os.listdir(seg)) if f.endswith(".hevc")}
    mtime = max([mtime] + [os.stat(os.path.join(seg, f)).st_mtime for f in videos])
  except OSError:
    videos = {}
  age = now - mtime
  if age > ACTIVE_S and when == "start" and wanted is None:
    missing.why("recording.route", f"no drive is being recorded (newest, {name}, is {age:.0f} s old): ignition on?")
    return out
  m = podlogd.SEGMENT_RE.fullmatch(name)
  route = m.group(1)
  out.update(route=route, segment=int(m.group(2)), segmentDir=name, active=age <= ACTIVE_S and not (wanted and when == "end"), ageS=round(age, 1), videoFiles=videos)
  try:
    segments = [int(s.group(2)) for n in os.listdir(stock_root) if (s := podlogd.SEGMENT_RE.fullmatch(n)) and s.group(1) == route]
  except OSError:
    segments = []
  if segments:
    out["stockSegment"] = f"{route}--{max(segments)}"
  else:
    missing.why("recording.stockSegment", "the stock log root has no segment of this route")
  return out


def video_rate(pods: list | None, pod_root: str, missing: Missing) -> tuple[int, int, str]:
  """-> (video kbit/s of all cameras together, pods counted, where that comes from).

  What the connected pods report they run (podLinkState effectiveConfig), when every one of them sends video. Else what the comma would tell
  them: the saved preferences (the manager's copy in the pod root; params are not read), else the default preset, shared over the link budget
  as podlinkd does it (compute_config of podlinkd/prefs.cc). No pod connected counts as one."""
  connected = [p for p in pods or [] if p.get("connected")]
  running = []
  for p in connected:
    e = p.get("effectiveConfig") or {}
    cams = e.get("videoKbps") or []
    kbps = sum(k for i, k in enumerate(cams[:2]) if e.get("streams", 0) & (1 << i))
    if e.get("valid") and e.get("mode") == 1 and kbps:
      running.append(kbps)
  if connected and len(running) == len(connected):
    return sum(running), len(connected), "the running configuration the pods report"
  try:
    prefs = preferences.decode(preferences._read_copy(os.path.join(pod_root, preferences.LAST_GOOD_NAME)))
  except OSError:
    prefs = None
  source = "the saved preferences"
  if prefs is None:
    prefs, source = preferences.Preferences(), "the default preset"
    missing.why("disk.videoRate", "no running pod configuration and no saved preferences copy: the default preset is assumed")
  listed = [p for p in connected if p.get("listedInPreferences")] or connected
  n = max(1, len(listed))
  preset = PRESET_KBPS[prefs.video]
  if prefs.video == "max" and any(p.get("protoMinor") == 0 for p in listed):
    preset = 25000                                                  # what podlinkd sends a pod of protocol minor 0
  share = (prefs.link_budget_kbps - 2000 * n) // (2 * n)
  kbps = max(min(preset, share, CAM_KBPS_MAX), CAM_KBPS_MIN) if preset and share >= CAM_KBPS_MIN else 0
  return 2 * n * kbps, n, source


def disk(pod_root: str, missing: Missing, statvfs=os.statvfs, pods: list | None = None) -> dict:
  """Free space, the recorder's limit (by podlogd's own rule) and the minutes of video that fit in it at the configured video rate."""
  probe = pod_root if os.path.isdir(pod_root) else os.path.dirname(pod_root)
  try:
    st = statvfs(probe)
    recorder = SimpleNamespace(root=probe, statvfs=statvfs, cap=podlogd.DEFAULT_CAP_BYTES, guaranteed=podlogd.GUARANTEED_BYTES,
                               margin=podlogd.MARGIN_BYTES + podlogd.OVERSHOOT_BYTES)
    limit, free = podlogd.PodLog.limit_and_free(recorder)
  except OSError as e:
    missing.why("disk", str(e))
    return {"totalBytes": None, "freeBytes": None, "podLimitBytes": None, "podUsedBytes": None, "videoKbps": None, "videoPods": None,
            "videoRateFrom": None, "limitMinutes": None}
  kbps, count, source = video_rate(pods, pod_root, missing)
  return {"totalBytes": st.f_blocks * st.f_frsize, "freeBytes": free, "podLimitBytes": limit,
          "podUsedBytes": sum(podlogd.dir_bytes(os.path.join(pod_root, n)) for n in podlogd.segment_dirs(pod_root)),
          "videoKbps": kbps, "videoPods": count, "videoRateFrom": source,
          "limitMinutes": round(limit / (kbps * 1000 / 8 * 60)) if kbps else None}    # None: no video is recorded


def temperatures(sys_root: str, missing: Missing) -> dict:
  base = os.path.join(sys_root, "class", "thermal")
  out = {}
  for zone in sorted(os.listdir(base)) if os.path.isdir(base) else []:
    try:
      with open(os.path.join(base, zone, "type")) as f:
        kind = f.read().strip()
      with open(os.path.join(base, zone, "temp")) as f:
        out[f"{zone}:{kind}"] = int(f.read()) / 1000
    except (OSError, ValueError):
      continue
  if not out:
    missing.why("comma.temperaturesC", f"no readable thermal zone under {base}")
  return out


def calibration_files(folder: str) -> dict:
  try:
    return {n: sha256_file(os.path.join(folder, n)) for n in sorted(os.listdir(folder)) if n.endswith(".json")}
  except OSError:
    return {}


def snapshot(a) -> dict:
  missing = Missing()
  moment = clocks()
  now = moment["wallNs"] / 1e9
  files = recordings(a.pod_root)
  pod = pod_report(files, now, missing)
  return {
    "version": 1,
    "when": a.when,
    "utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime(now)),
    "clocks": moment,
    "comma": {"deployStamp": deploy_stamp(a.stamp, a.code_tree, missing), "codeTree": str(a.code_tree), **git_state(a.code_tree, missing),
              "running": running_programs(a.proc, missing), "temperaturesC": temperatures(a.sys, missing),
              "calibrationFolder": calibration_files(a.calibration_dir)},
    "recording": recording_state(a.pod_root, a.stock_root, files, a.when, now, missing, a.route),
    "pod": pod,
    "disk": disk(a.pod_root, missing, pods=pod["pods"]),
    "sheet": read_sheet(a.sheet, a.when, missing),
    "missing": missing,
  }


def write(pod_root: str, snap: dict) -> str:
  folder = os.path.join(pod_root, "drive", snap["recording"]["route"] or "no-route")
  os.makedirs(folder, exist_ok=True)
  stem = f"snapshot_{snap['when']}_{time.strftime('%Y%m%d-%H%M%S', time.gmtime(snap['clocks']['wallNs'] / 1e9))}"
  path = os.path.join(folder, stem + ".json")
  n = 1
  while os.path.exists(path):
    path, n = os.path.join(folder, f"{stem}-{n}.json"), n + 1
  with open(path + ".tmp", "w") as f:
    json.dump(snap, f, indent=1, allow_nan=False)
    f.flush()
    os.fsync(f.fileno())                        # a power cut soon after must not leave an empty file
  os.replace(path + ".tmp", path)
  for d in (folder, os.path.dirname(folder), pod_root):        # the new name, and the folders it may have made
    fd = os.open(d, os.O_RDONLY | os.O_DIRECTORY)
    try:
      os.fsync(fd)
    finally:
      os.close(fd)
  return path


def summary(snap: dict) -> list[str]:
  """What to look at before driving off. A line that starts with `!!` needs attention."""
  r, d, pods = snap["recording"], snap["disk"], snap["pod"]["pods"] or []
  out = []
  if r["active"]:
    out.append(f"   recording {r['segmentDir']}, video files: {len(r['videoFiles'])}")
    if len(r["videoFiles"]) < 2 or not all(r["videoFiles"].values()):
      out.append("!! not both cameras are writing video (run again in a few seconds)")
  else:
    out.append("!! no drive is being recorded now" + (" (expected after ignition off)" if snap["when"] == "end" else ""))
  age = snap["pod"]["ageS"]
  if not any(p.get("connected") for p in pods) or age is None or age > ACTIVE_S:
    out.append(f"!! no fresh report from a connected pod (age: {age} s)")
  for p in pods:
    if not p.get("connected"):
      continue
    health, sync = p.get("health", {}), p.get("sync", {})
    out.append(f"   pod {p.get('serial')} side {p.get('side')} state {p.get('state')} fault bits {p.get('faultBits')}, clock {sync.get('state')}, " +
               f"pod cpu {health.get('cpuTempC') or 0:.0f} C")
    out.append("   rates: " + ", ".join(f"{s.get('kind')} {s.get('cam')}: {s.get('measuredHz') or 0:.0f} Hz" for s in p.get("streams", [])))
    good = {(s.get("kind"), s.get("cam")) for s in p.get("streams", []) if (s.get("measuredHz") or 0) >= 15}
    slow = [f"{kind} {cam}" for kind in ("video", "detections", "lanes") for cam in (0, 1) if (kind, cam) not in good]
    if slow:
      out.append("!! missing or slow: " + ", ".join(slow) + (" (lanes run only when the pod's side is set)" if "lanes 0" in slow else ""))
    if p.get("faultBits"):
      out.append("!! the pod reports a fault")
  if d["podLimitBytes"] is None:
    out.append("!! disk space could not be read")
  else:
    if d["limitMinutes"] is None:
      out.append(f"   free {d['freeBytes'] / 1e9:.1f} GB, no video is recorded (by {d['videoRateFrom']})")
    else:
      out.append(f"   free {d['freeBytes'] / 1e9:.1f} GB, the recorder keeps the last {d['limitMinutes']} minutes (older pod data is deleted): " +
                 f"{d['videoPods']} pod(s), {d['videoKbps'] / 1000:.0f} Mbit/s of video, by {d['videoRateFrom']}")
    if d["podLimitBytes"] < podlogd.POD_LIMIT_BYTES:
      out.append("!! low disk: keep parked time + drive shorter than that, or free space first")
  hot = [f"{k} {v:.0f} C" for k, v in snap["comma"]["temperaturesC"].items() if v >= 80]
  if hot:
    out.append("!! comma is hot: " + ", ".join(hot))
  empty = [k.removeprefix("sheet.") for k in snap["missing"] if k.startswith("sheet")]
  if empty:
    out.append("!! sheet, not filled in or not readable: " + ", ".join(empty))
  return out


def main(argv=None) -> int:
  p = argparse.ArgumentParser(description=__doc__.split("\n", 1)[0])
  p.add_argument("when", choices=("start", "periodic", "end", "make-sheet"))
  p.add_argument("--route", default=None, help="the route recorded (given by podlogd); default: the newest segment")
  p.add_argument("--sheet", default=SHEET_PATH)
  p.add_argument("--pod-root", default=None)
  p.add_argument("--stock-root", default=None)
  p.add_argument("--stamp", default=STAMP_PATH)
  p.add_argument("--code-tree", default=CODE_TREE, type=Path)
  p.add_argument("--calibration-dir", default=CALIBRATION_DIR)
  p.add_argument("--proc", default="/proc")
  p.add_argument("--sys", default="/sys")
  a = p.parse_args(argv)
  if a.when == "make-sheet":
    os.makedirs(os.path.dirname(os.path.abspath(a.sheet)), exist_ok=True)
    try:
      with open(a.sheet, "x") as f:
        f.write(SHEET_TEMPLATE)
    except FileExistsError:
      print(f"{a.sheet} exists already: left as it is")
      return 0
    print(f"wrote {a.sheet}")
    return 0
  a.pod_root = a.pod_root or pod_log_root()
  a.stock_root = a.stock_root or Paths.log_root()
  snap = snapshot(a)
  path = write(a.pod_root, snap)
  print("\n".join(summary(snap)))
  print(f"saved {path}")
  return 0


if __name__ == "__main__":
  sys.exit(main())
