"""The two drive-day tools (tools/drive_snapshot.py, tools/drive_copy.py) on fake device trees; no device, no ssh."""
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import time
from types import SimpleNamespace

import pytest
import zstandard as zstd

from openpilot.cereal import messaging
from openpilot.starpilot.sidepod import preferences
from openpilot.starpilot.sidepod.podlog import autosnap
from openpilot.starpilot.sidepod.podlog import podlogd
from openpilot.starpilot.sidepod.podlog.podlogd import PodLog
from openpilot.starpilot.sidepod.tools import drive_copy as C
from openpilot.starpilot.sidepod.tools import drive_snapshot as S

ROUTE = "00000012--abcdef0123"


def frame(*msgs) -> bytes:
  return zstd.ZstdCompressor().compress(b"".join(m.to_bytes() for m in msgs))


def link_msg(cpu=55.0):
  msg = messaging.new_message("podLinkState")
  pod = msg.podLinkState.init("pods", 1)[0]
  pod.serial, pod.connected, pod.swVersion, pod.appSha256Head = "0123456789abcdef", True, "podd 1.0 (rk)", bytes(8)
  pod.factoryRecord = b"SECRETRECORD"
  pod.health.cpuTempC = cpu
  pod.sync.offsetNs = 1234
  pod.sync.init("bins", 1)
  return msg


def det_msg(cam):
  msg = messaging.new_message("podDetections")
  msg.podDetections.cam, msg.podDetections.modelId = cam, int.from_bytes(bytes.fromhex("a1b2c3d4"), "little")
  return msg


def put(path, data=b"", age=0.0):
  path.parent.mkdir(parents=True, exist_ok=True)
  path.write_bytes(data)
  os.utime(path, (time.time() - age, time.time() - age))


@pytest.fixture
def device(tmp_path):
  pod, stock = tmp_path / "podlog", tmp_path / "realdata"
  for n in (0, 1):
    seg = pod / f"{ROUTE}--{n}"
    age = 0 if n else 90
    log = frame(link_msg(40.0)) + frame(link_msg(), det_msg(0), det_msg(1)) + frame(link_msg(99.0))[:-7]   # the last frame is being written
    put(seg / "podlog.0.zst", log, age)
    put(seg / "pod_lf.hevc", b"L" * 3000, age)
    put(seg / "pod_lr.hevc", b"R" * 2000, age)
    for name in ("rlog.zst", "qlog.zst", "fcamera.hevc", "qcamera.ts"):
      put(stock / f"{ROUTE}--{n}" / name, name.encode() * 100, age)
  put(tmp_path / "STAMP", b"ca77528ca2\n")
  put(tmp_path / "sys/class/thermal/thermal_zone0/type", b"cpu0\n")
  put(tmp_path / "sys/class/thermal/thermal_zone0/temp", b"61500\n")
  return SimpleNamespace(tmp=tmp_path, pod=pod, stock=stock, sheet=tmp_path / "sheet.txt")


def snap(d, when, **extra):
  args = {"--sheet": d.sheet, "--pod-root": d.pod, "--stock-root": d.stock, "--stamp": d.tmp / "STAMP", "--sys": d.tmp / "sys",
          "--proc": d.tmp / "proc", "--calibration-dir": d.tmp / "nocal", "--code-tree": d.tmp, **extra}
  before = set(d.tmp.rglob("*"))
  assert S.main([when, *[str(x) for kv in args.items() for x in kv]]) == 0
  new = [p for p in set(d.tmp.rglob("*")) - before if p.is_file()]
  assert len(new) == 1, new                                                    # the one output file and nothing else
  return new[0], json.loads(new[0].read_text())


def test_snapshot_records_the_drive_and_names_what_is_missing(device, capsys):
  d = device
  d.sheet.write_text("height_forward_start_cm = 91,5\nheight_rear_start_cm = about 90\ncar_side = left\n"
                     "lens_sha256_forward = " + "AB" * 32 + "\nlens_sha256_rear = 1234\nsomething else\n")
  path, s = snap(d, "start")
  assert path.parent == d.pod / "drive" / ROUTE and path.name.startswith("snapshot_start_")
  assert s["comma"]["deployStamp"] == "ca77528ca2" and s["comma"]["gitHead"] is None and "comma.gitHead" in s["missing"]
  assert s["comma"]["temperaturesC"] == {"thermal_zone0:cpu0": 61.5}
  assert s["comma"]["running"]["podlinkd"] is None and s["missing"]["comma.running.podlinkd"] == "not running"
  r = s["recording"]
  assert (r["segmentDir"], r["stockSegment"], r["active"]) == (f"{ROUTE}--1", f"{ROUTE}--1", True)
  assert r["videoFiles"] == {"pod_lf.hevc": 3000, "pod_lr.hevc": 2000}
  pod = s["pod"]["pods"][0]
  assert pod["health"]["cpuTempC"] == 55.0 and pod["sync"]["offsetNs"] == 1234       # the newest COMPLETE frame
  assert pod["appSha256Head"] == "00" * 8 and "pod.programHash" in s["missing"]
  assert "factoryRecord" not in pod and "bins" not in pod["sync"]
  assert [(m["cam"], m["modelIdSha256Head"]) for m in s["pod"]["models"]] == [(0, "a1b2c3d4"), (1, "a1b2c3d4")]
  assert all(m["source"].endswith(f"{ROUTE}--1/podlog.0.zst") and m["ageS"] < 15 for m in s["pod"]["models"])
  c = s["clocks"]
  assert c["bootMinusMonoNs"] == c["bootNs"] - c["monoNs"] and c["wallMinusBootNs"] == c["wallNs"] - c["bootNs"]
  assert s["disk"]["freeBytes"] > 0 and s["disk"]["podLimitBytes"] > 0 and s["disk"]["podUsedBytes"] > 5000
  v = s["sheet"]["values"]
  assert v["height_forward_start_cm"] == 91.5 and v["height_rear_start_cm"] is None and v["lens_sha256_forward"] == "ab" * 32
  assert s["missing"]["sheet.height_rear_start_cm"].startswith("not a number") and "sheet.lens_sha256_rear" in s["missing"]
  assert s["sheet"]["unknownLines"] == ["something else"]
  assert "sheet.height_forward_end_cm" not in s["missing"]
  out = capsys.readouterr().out
  assert f"recording {ROUTE}--1, video files: 2" in out and "!! sheet" in out
  assert "!! missing or slow: video 0, video 1, detections 0" in out


def test_stamp_only_for_the_folder_that_runs_and_a_damaged_one_costs_nothing_else(device):
  d = device
  put(d.tmp / "side" / "DEPLOY_STAMP", b"0123456789\n")
  _, s = snap(d, "start", **{"--stamp": d.tmp / "side" / "DEPLOY_STAMP"})          # the code tree is elsewhere (installed)
  assert s["comma"]["deployStamp"] is None and "not in" in s["missing"]["comma.deployStamp"]
  _, s = snap(d, "start", **{"--stamp": d.tmp / "side" / "DEPLOY_STAMP", "--code-tree": d.tmp / "side" / "src"})
  assert s["comma"]["deployStamp"] == "0123456789"
  put(d.tmp / "STAMP", b"\xff\xfe\x00")
  _, s = snap(d, "start")
  assert s["comma"]["deployStamp"] is None and "comma.deployStamp" in s["missing"] and s["recording"]["route"] == ROUTE


def test_snapshot_says_whether_source_files_have_uncommitted_changes(device):
  d = device
  tree_ = d.tmp / "code"
  products = ["lib/a.so", "x/c_generated_code/gen.h", "y/models/generated/car.cpp"]     # tracked, rewritten by a build
  sources = ["a.py", "link/msg.hpp"]
  for name in products + sources:
    put(tree_ / name, b"1\n")
  env = {**os.environ, "GIT_AUTHOR_NAME": "t", "GIT_AUTHOR_EMAIL": "t@t", "GIT_COMMITTER_NAME": "t", "GIT_COMMITTER_EMAIL": "t@t"}
  for args in (["init", "-q"], ["add", "."], ["commit", "-q", "-m", "t"]):
    subprocess.run(["git", "-C", str(tree_), *args], check=True, env=env)
  for name in products:
    (tree_ / name).write_text("built\n")
  _, s = snap(d, "start", **{"--code-tree": tree_})
  assert s["comma"]["gitSourcesDirty"] is False and s["comma"]["gitSourcesChanged"] == [] and len(s["comma"]["gitHead"]) == 40
  for name in sources:
    (tree_ / name).write_text("2\n")
  _, s = snap(d, "start", **{"--code-tree": tree_})
  assert s["comma"]["gitSourcesDirty"] is True and s["comma"]["gitSourcesChanged"] == sources
  assert "*.py" in s["comma"]["gitSourcesScope"]


def test_snapshot_start_without_a_recording_claims_no_route_and_end_keeps_the_last_one(device):
  d = device
  for p in (d.pod / f"{ROUTE}--1").iterdir():
    os.utime(p, (time.time() - 300, time.time() - 300))
  for p in (d.pod / f"{ROUTE}--0").iterdir():
    os.utime(p, (time.time() - 400, time.time() - 400))
  path, s = snap(d, "start")
  assert s["recording"]["route"] is None and path.parent.name == "no-route" and "ignition" in s["missing"]["recording.route"]
  assert "sheet" in s["missing"]                                                     # no sheet file at all
  path, s = snap(d, "end")
  assert s["recording"]["route"] == ROUTE and s["recording"]["active"] is False and s["recording"]["ageS"] >= 290
  assert "sheet.height_forward_end_cm" not in s["missing"] and s["pod"]["ageS"] >= 290


def test_snapshot_on_an_empty_device_is_all_nulls_with_reasons(tmp_path):
  d = SimpleNamespace(tmp=tmp_path, pod=tmp_path / "podlog", stock=tmp_path / "realdata", sheet=tmp_path / "sheet.txt")
  d.pod.mkdir()
  _, s = snap(d, "start")
  assert s["recording"]["route"] is None and s["pod"]["pods"] is None and s["comma"]["deployStamp"] is None
  assert {"recording.route", "pod.pods", "pod.models", "comma.deployStamp", "comma.temperaturesC", "sheet"} <= set(s["missing"])


def test_make_sheet_never_overwrites(tmp_path):
  sheet = tmp_path / "sheet.txt"
  assert S.main(["make-sheet", "--sheet", str(sheet)]) == 0
  missing = S.Missing()
  values = S.read_sheet(str(sheet), "end", missing)
  assert values["unknownLines"] == []
  assert {k: v for k, v in values["values"].items() if v is not None} == {"pictures_turned": "none"}
  assert set(S.SHEET_NUMBERS + S.SHEET_TEXT) == {ln.split("=")[0].strip() for ln in S.SHEET_TEMPLATE.splitlines() if not ln.startswith("#")}
  sheet.write_text("car_side = left\n")
  assert S.main(["make-sheet", "--sheet", str(sheet)]) == 0 and sheet.read_text() == "car_side = left\n"


# ---------------------------------------------------------------------------------------------------- snapshots by themselves

class Child:
  def __init__(self, command, **kw):
    self.command, self.kw, self.rc, self.killed = command, kw, None, False

  def poll(self):
    return self.rc

  def kill(self):
    self.killed, self.rc = True, -9


def recorder(d, route, clock):
  """A real PodLog that follows `route["name"]`, with snapshot children that are only recorded."""
  children = []

  def popen(command, **kw):
    children.append(Child(command, **kw))
    return children[-1]

  log = PodLog(str(d.pod), str(d.stock), [], lambda: route["name"], sockets=[], clock=clock)
  log.snapshots = autosnap.DriveSnapshots(str(d.pod), str(d.stock), clock=clock, popen=popen)
  return log, children


def test_the_recorder_starts_snapshots_at_the_start_every_ten_minutes_and_at_the_end(tmp_path):
  d = SimpleNamespace(pod=tmp_path / "podlog", stock=tmp_path / "realdata")
  put(d.stock / f"{ROUTE}--0" / "rlog.zst")
  route, now = {"name": ""}, [1000.0]
  log, children = recorder(d, route, lambda: now[0])

  def run(seconds):
    for _ in range(int(seconds / 0.5)):
      now[0] += 0.5
      log.step()
      if children and children[-1].rc is None and not children[-1].killed:
        children[-1].rc = 0

  def told():
    return [(c.command[4], c.command[6]) for c in children]

  run(60)
  assert told() == []                                                  # offroad: nothing
  route["name"] = ROUTE
  run(19)
  assert told() == []
  run(2)
  assert told() == [("start", ROUTE)]
  run(600)
  run(600)
  assert told() == [("start", ROUTE), ("periodic", ROUTE), ("periodic", ROUTE)]
  route["name"] = ""
  run(5)
  assert told()[-1] == ("end", ROUTE) and len(children) == 4
  run(1300)
  assert len(children) == 4
  c = children[0]
  assert c.command[1:4] == ["-B", "-m", autosnap.TOOL] and c.command[7:] == ["--pod-root", str(d.pod), "--stock-root", str(d.stock)]
  assert c.kw["stdout"] == autosnap.subprocess.DEVNULL and c.kw["stderr"].name == str(d.pod / "log" / autosnap.ERROR_LOG)


def test_a_hanging_snapshot_neither_blocks_the_recorder_nor_piles_up(tmp_path):
  d = SimpleNamespace(pod=tmp_path / "podlog", stock=tmp_path / "realdata")
  route, now = {"name": ROUTE}, [0.0]
  log, children = recorder(d, route, lambda: now[0])
  log.step()
  now[0] = 25.0
  log.step()                                                           # start: this child never ends
  route["name"] = ""
  for t in (26.0, 29.0, 60.0):
    now[0] = t
    log.step()
  assert len(children) == 1 and not children[0].killed
  now[0] = 25.0 + autosnap.TIMEOUT_S
  log.step()
  assert children[0].killed
  log.step()
  assert [c.command[4] for c in children] == ["start", "end"]


def test_a_snapshot_that_cannot_start_leaves_the_recorder_running(tmp_path):
  d = SimpleNamespace(pod=tmp_path / "podlog", stock=tmp_path / "realdata")
  route, now = {"name": ROUTE}, [0.0]
  log, _ = recorder(d, route, lambda: now[0])

  def fail(*a, **k):
    raise OSError("no memory")

  log.snapshots.popen = fail
  log.step()
  for now[0] in (25.0, 30.0):
    log.step()
  assert log.route == ROUTE                                            # no exception left step()


def test_nothing_is_started_where_the_tool_is_not_installed(tmp_path, monkeypatch):
  assert autosnap.DriveSnapshots.if_installed("p", "s") is not None
  monkeypatch.setattr(autosnap, "TOOL", "openpilot.starpilot.sidepod.tools.not_here")
  assert autosnap.DriveSnapshots.if_installed("p", "s") is None


def test_the_real_child_writes_the_snapshot_of_the_route_it_was_given(device):
  d = device
  snaps = autosnap.DriveSnapshots(str(d.pod), str(d.stock))
  snaps.route = ROUTE
  snaps.step("")                                                       # the drive ended
  assert snaps.child.wait(60) == 0, (d.pod / "log" / autosnap.ERROR_LOG).read_text()
  (path,) = (d.pod / "drive" / ROUTE).glob("snapshot_end_*.json")
  s = json.loads(path.read_text())
  assert s["recording"]["route"] == ROUTE and s["recording"]["active"] is False and s["pod"]["pods"][0]["connected"]


# ---------------------------------------------------------------------------------------------------------------- copy-off

@pytest.fixture
def drive(device):
  d = device
  ssh = d.tmp / "fake-ssh"                                  # runs the command here instead of on a comma, and keeps a list
  ssh.write_text(f'#!/bin/sh\nfor last; do :; done\necho "$last" >> {d.tmp}/ssh.log\necho more >> {d.pod}/log/podlog.txt\nexec sh -c "$last"\n')
  ssh.chmod(0o755)
  put(d.pod / "log" / "podlog.txt", b"start\n")                        # grows while it is being copied
  put(d.pod / "drive" / ROUTE / "snapshot_start_20260101-000000.json", b"{}", 100)
  put(d.pod / "00000001--old0000000--0" / "podlog.0.zst", b"old", 7200)     # an earlier bench recording
  put(d.stock / "00000001--old0000000--0" / "rlog.zst", b"old", 7200)
  for p in [*d.pod.rglob("*"), *d.stock.rglob("*")]:
    if p.is_file() and p.parts[-2].startswith(ROUTE + "--"):
      os.utime(p, (time.time() - 60, time.time() - 60))
  put(d.sheet, b"car_side = left\n", 100)
  d.dest = d.tmp / "pc"
  d.argv = ["--dest", str(d.dest), "--ssh", str(ssh), "--pod-root", str(d.pod), "--stock-root", str(d.stock),
            "--sheet", str(d.sheet)]
  return d


def tree(root):
  return {str(p.relative_to(root)): (p.stat().st_size, p.stat().st_mtime_ns) for p in root.rglob("*") if p.is_file()}


def test_copy_takes_the_drive_with_logs_only_and_leaves_the_comma_alone(drive, capsys):
  d = drive
  before = tree(d.pod), tree(d.stock)
  assert C.main(d.argv) == 0
  grown = "log/podlog.txt"
  after = {k: v for k, v in tree(d.pod).items() if k != grown}
  assert (after, tree(d.stock)) == ({k: v for k, v in before[0].items() if k != grown}, before[1])
  copied = (d.dest / "pod" / grown).read_bytes()
  assert copied.startswith(b"start\n") and (d.pod / grown).read_bytes().startswith(copied)
  got = set(tree(d.dest))
  assert got == {"manifest.json", "pod/log/podlog.txt", "sheet/sheet.txt", f"pod/drive/{ROUTE}/snapshot_start_20260101-000000.json",
                 *(f"pod/{ROUTE}--{n}/{f}" for n in (0, 1) for f in ("podlog.0.zst", "pod_lf.hevc", "pod_lr.hevc")),
                 *(f"stock/{ROUTE}--{n}/{f}" for n in (0, 1) for f in ("rlog.zst", "qlog.zst"))}
  for f in json.loads((d.dest / "manifest.json").read_text())["files"]:
    source = {"pod": d.pod, "stock": d.stock, "sheet": d.tmp}[f["side"]] / f["path"]
    copy = (d.dest / f["side"] / f["path"]).read_bytes()
    assert copy == source.read_bytes()[:f["size"]] and f["sha256"] == hashlib.sha256(copy).hexdigest()
  assert "MB" in capsys.readouterr().out
  log = (d.tmp / "ssh.log").read_text()
  assert "camera" not in log and not any(w in log.split() for w in ("rm", "mv", "cp", "dd", "tee"))


def test_copy_resumes_a_half_file_and_skips_finished_ones(drive):
  d = drive
  name = f"pod/{ROUTE}--0/pod_lf.hevc"
  put(d.dest / (name + ".part"), b"L" * 1000)
  put(d.dest / f"pod/{ROUTE}--0/pod_lr.hevc", b"R" * 2000)
  put(d.dest / f"pod/{ROUTE}--1/pod_lf.hevc.part", b"x" * 1000)          # a wrong half file: fetched again from the start
  assert C.main(d.argv) == 0
  assert (d.dest / name).read_bytes() == b"L" * 3000 and (d.dest / f"pod/{ROUTE}--1/pod_lf.hevc").read_bytes() == b"L" * 3000
  log = (d.tmp / "ssh.log").read_text().splitlines()
  reads = [ln for ln in log if ln.startswith("nice python3 - read ")]
  assert any(ln.endswith(f"{ROUTE}--0/pod_lf.hevc 1000 3000") for ln in reads)
  assert not any(f"{ROUTE}--0/pod_lr.hevc" in ln for ln in reads)


def test_copy_refuses_without_space_or_while_recording(drive, monkeypatch, capsys):
  d = drive
  monkeypatch.setattr(C.shutil, "disk_usage", lambda p: SimpleNamespace(free=1000))
  assert C.main(d.argv) == 1
  assert "not enough space" in capsys.readouterr().err and tree(d.dest) == {}
  monkeypatch.undo()
  os.utime(d.pod / f"{ROUTE}--1" / "pod_lf.hevc")
  assert C.main(d.argv) == 1
  assert "still being recorded" in capsys.readouterr().err and tree(d.dest) == {}


@pytest.mark.parametrize("change", ["deleted", "shortened", "shortened before the transfer"])
def test_copy_never_calls_a_lost_or_cut_file_verified(drive, monkeypatch, capsys, change):
  d = drive
  victim = d.pod / f"{ROUTE}--1" / "pod_lr.hevc"

  def spoil():
    victim.unlink() if change == "deleted" else victim.write_bytes(b"R" * 500)

  if change == "shortened before the transfer":          # after the hash was taken
    real = C.Comma.read

    def read(self, path, offset, size, out):
      if path == str(victim):
        spoil()
      real(self, path, offset, size, out)

    monkeypatch.setattr(C.Comma, "read", read)
  else:                                                  # after the listing
    real = C.Comma.listing

    def listing(self, *a):
      out = real(self, *a)
      spoil()
      return out

    monkeypatch.setattr(C.Comma, "listing", listing)
  assert C.main(d.argv) == 1
  err = capsys.readouterr().err
  assert "pod_lr.hevc" in err
  assert not (d.dest / "pod" / f"{ROUTE}--1" / "pod_lr.hevc").exists() and not (d.dest / "manifest.json").exists()


def test_copy_refuses_any_live_drive_and_says_what_a_wrong_clock_left_out(drive, capsys):
  d = drive
  later = d.pod / "00000013--later00000--0" / "podlog.0.zst"
  put(later, b"x", 50000)                                # recorded after the drive, dated hours before it
  assert C.main([*d.argv, "--list"]) == 0
  out = capsys.readouterr().out
  assert "WARNING: 00000013--later00000 is left out" in out and "earlier route(s), the newest 00000001--old0000000" in out
  os.utime(later)
  assert C.main([*d.argv, "--route", "00000001--old0000000"]) == 1
  assert "still being recorded (00000013--later00000" in capsys.readouterr().err and tree(d.dest) == {}


def test_copy_route_choice(drive, capsys):
  d = drive
  assert C.main([*d.argv, "--route", "00000001--old0000000"]) == 0
  assert "pod/00000001--old0000000--0/podlog.0.zst" in tree(d.dest)
  assert not any(ROUTE + "--" in p for p in tree(d.dest))
  for p in (d.pod / "drive").rglob("*.json"):
    p.unlink()
  assert C.main(d.argv) == 1 and "--route" in capsys.readouterr().err
  assert C.main([*d.argv, "--list"]) == 1


def test_copy_rejects_a_path_that_leaves_the_target(tmp_path):
  with pytest.raises(RuntimeError):
    C.local_path(tmp_path, {"side": "pod", "path": "a/../../x"})


# ---------------------------------------------------------------------------- the pod tree's space limit (36 GB) and what yields to what
GIB = 2**30
COMMA_DISK_GIB = 83                                    # about the comma 4's data partition (89 GB)


def _fs(free_gib):
  return lambda path: SimpleNamespace(f_blocks=COMMA_DISK_GIB * GIB, f_bavail=int(free_gib * GIB), f_frsize=1)


def _segments(root, route, n, mtime):
  for i in range(n):
    d = root / f"{route}--{i}"
    d.mkdir(parents=True)
    (d / "pod_lf.hevc").write_bytes(b"v" * 1000)
    os.utime(d, (mtime + i, mtime + i))


def _left(root):
  return sorted(p.name for p in root.iterdir() if p.is_dir())


def _log(tmp_path, free_gib, **kw):
  return PodLog(str(tmp_path / "pod"), str(tmp_path / "stock"), [], lambda: "", sockets=[], statvfs=_fs(free_gib), **kw)


# 60 GiB free: room above the stock floor. 8.3 GiB: at the floor (10 %), where the disk sits once stock recordings have filled it.
@pytest.mark.parametrize("free_gib", [60, 8.3])
def test_the_pod_limit_is_36_gb_with_room_and_at_the_stock_floor(tmp_path, free_gib):
  assert _log(tmp_path, free_gib).limit_and_free()[0] == 36_000_000_000 == podlogd.POD_LIMIT_BYTES


def test_the_oldest_drives_go_first_and_the_drive_in_progress_last(tmp_path):
  pod = tmp_path / "pod"
  _segments(pod, "old", 2, 1000)
  _segments(pod, "newer", 2, 2000)
  _segments(pod, "now", 3, 10)                         # the comma's clock was wrong: the drive in progress looks oldest
  log = _log(tmp_path, 60, cap_bytes=5000, guaranteed_bytes=5000)
  log.route = "now"
  assert log.retention() == 2 and _left(pod) == ["newer--0", "newer--1", "now--0", "now--1", "now--2"]
  log.cap = log.guaranteed = 2000                      # only the drive in progress is left to give: its oldest segments
  assert log.retention() == 3 and _left(pod) == ["now--1", "now--2"]


def test_pod_data_yields_before_the_stock_out_of_space_alert(tmp_path):
  pod = tmp_path / "pod"
  _segments(pod, "old", 4, 1000)
  floor = podlogd.yield_floor(COMMA_DISK_GIB * GIB)
  assert COMMA_DISK_GIB * GIB * 0.07 < floor < podlogd.stock_floor(COMMA_DISK_GIB * GIB)
  log = _log(tmp_path, floor / GIB + 0.1)
  assert log.retention() == 0 and log.granted          # under the stock floor, above the yield floor: the stock deleter's job
  log.statvfs = _fs((floor - 1500) / GIB)              # 1500 bytes short: the two oldest segments give way, nothing is granted
  assert log.retention() == 2 and _left(pod) == ["old--2", "old--3"] and not log.granted
  log.statvfs = _fs(1)                                 # nothing else frees space: every pod segment gives way
  assert log.retention() == 2 and _left(pod) == [] and not log.granted



def test_a_stop_request_ends_a_long_deletion_list_after_at_most_one_more_deletion(tmp_path, monkeypatch):
  pod = tmp_path / "pod"
  _segments(pod, "old", 8, 1000)
  log = _log(tmp_path, 60, cap_bytes=1, guaranteed_bytes=1)      # over the limit by every segment: all of them are on the list
  deleted, stop = [], []
  log.stop_fn = lambda: bool(stop)
  real = PodLog._delete

  def delete(path):
    ok = real(path)
    deleted.append(os.path.basename(path))
    if len(deleted) == 2:
      stop.append(1)                                             # the stop request arrives during the second deletion
    return ok

  monkeypatch.setattr(log, "_delete", delete)
  assert log.retention() == 2 and deleted == ["old--0", "old--1"]
  assert _left(pod) == [f"old--{i}" for i in range(2, 8)]        # what is left is whole
  assert all((pod / n / "pod_lf.hevc").stat().st_size == 1000 for n in _left(pod))
  assert not log.granted and not (pod / podlogd.GRANT_NAME).exists()
  assert log.retention() == 0 and len(deleted) == 2              # still stopping: nothing more
  stop.clear()
  assert log.retention() == 6 and _left(pod) == []


def _pods(n, kbps=None, **extra):
  """Made-up podLinkState pods; `kbps`: what each camera of a pod that is sending video reports."""
  run = {"effectiveConfig": {"valid": True, "mode": 1, "streams": 3, "videoKbps": [kbps, kbps]}} if kbps else {}
  return [{"connected": True, "listedInPreferences": True, "protoMinor": 1, **run, **extra} for _ in range(n)]


def _estimate(tmp_path, pods, video=None, budget=164000):
  if video:
    doc = preferences.Preferences(enabled=True, video=video, link_budget_kbps=budget)
    (tmp_path / preferences.LAST_GOOD_NAME).write_bytes(preferences.encode(doc))
  return S.disk(str(tmp_path), S.Missing(), statvfs=_fs(60), pods=pods)


# 36 GB; a camera at N Mbit/s writes N / 8 MB a second
@pytest.mark.parametrize("video,pods,kbps,minutes", [
  ("record", 1, 8000, 600), ("record", 2, 16000, 300),
  ("max", 1, 160000, 30),
  ("max", 2, 160000, 30),        # two pods share the link: 40 Mbit/s per camera, the same total as one pod
])
def test_the_minutes_left_follow_the_saved_quality_and_the_number_of_pods(tmp_path, video, pods, kbps, minutes):
  d = _estimate(tmp_path, _pods(pods), video)
  assert (d["videoKbps"], d["videoPods"], d["limitMinutes"], d["videoRateFrom"]) == (kbps, pods, minutes, "the saved preferences")


@pytest.mark.parametrize("cam_kbps,pods,minutes", [(4000, 1, 600), (4000, 2, 300), (80000, 1, 30), (80000, 2, 15)])
def test_the_minutes_left_use_what_the_pods_report_they_run(tmp_path, cam_kbps, pods, minutes):
  d = _estimate(tmp_path, _pods(pods, cam_kbps), "high")           # what runs wins over what is saved
  assert d["limitMinutes"] == minutes and d["videoRateFrom"] == "the running configuration the pods report"


def test_the_minutes_left_without_preferences_or_video(tmp_path):
  missing = S.Missing()
  d = S.disk(str(tmp_path), missing, statvfs=_fs(60))
  assert (d["videoPods"], d["limitMinutes"], d["videoRateFrom"]) == (1, 600, "the default preset") and "disk.videoRate" in missing
  assert _estimate(tmp_path, _pods(1, protoMinor=0), "max")["videoKbps"] == 50000       # an older pod gets 25 Mbit/s a camera
  d = _estimate(tmp_path, _pods(1), "off")
  assert d["videoKbps"] == 0 and d["limitMinutes"] is None and d["podLimitBytes"] == podlogd.POD_LIMIT_BYTES


def test_the_preset_table_is_the_one_of_podlinkd():
  src = (Path(S.__file__).resolve().parents[1] / "podlinkd" / "prefs.cc").read_text()
  found = {name: int(kbps) for name, kbps in re.findall(r'video == "(\w+)"\) return (\d+);', src)}
  assert found == {k: v for k, v in S.PRESET_KBPS.items() if v}


# podlogd's real main(), in its own process. Only two things are replaced: the extras that would start other work (USB record, snapshots), and
# `_delete`, which sends this process the stop signal during the first deletion.
MAIN_DRIVER = """
import os, signal
from openpilot.starpilot.sidepod.podlog import autosnap, podlogd, usbevents

usbevents.UsbEventLog = autosnap.DriveSnapshots = None
real = podlogd.PodLog._delete

def delete(path):
  print("deleting", os.path.basename(path), flush=True)
  signal.raise_signal(signal.SIGTERM)
  return real(path)

podlogd.PodLog._delete = staticmethod(delete)
podlogd.main()
print("stopped", flush=True)
"""


def test_the_stop_signal_of_podlogd_main_reaches_the_deletion_loop(tmp_path):
  pod = tmp_path / "pod"
  _segments(pod, "old", 8, 1000)
  for i in range(8):                                  # sparse files: far over the 36 GB limit without using the disk
    os.truncate(pod / f"old--{i}" / "pod_lf.hevc", 10 * 10**9)
    os.utime(pod / f"old--{i}", (1000 + i, 1000 + i))
  env = {**os.environ, "SIDEPOD_PROC": "1", "POD_LOG_ROOT": str(pod), "LOG_ROOT": str(tmp_path / "stock"),
         "PARAMS_ROOT": str(tmp_path / "params"), "OPENPILOT_PREFIX": f"stopmain{os.getpid()}"}
  shm = Path("/dev/shm") / f"msgq_{env['OPENPILOT_PREFIX']}"     # msgq needs its folder to exist
  shm.mkdir(exist_ok=True)
  try:                                                # a main() that never gets to a deletion would loop for ever: the time limit fails it
    r = subprocess.run([sys.executable, "-c", MAIN_DRIVER], env=env, capture_output=True, text=True, timeout=60)
  finally:
    shutil.rmtree(shm, ignore_errors=True)
  assert r.returncode == 0, r.stderr[-4000:]
  assert r.stdout.splitlines() == ["deleting old--0", "stopped"]
  assert [n for n in _left(pod) if n != "log"] == [f"old--{i}" for i in range(1, 8)]     # log/: the pod processes' own log


@pytest.mark.parametrize("streams,kbps,minutes", [(1, 4000, 1200), (2, 12000, 400)])      # bit 0: camera 0 sends video, bit 1: camera 1
def test_a_camera_stream_that_is_off_is_not_counted(tmp_path, streams, kbps, minutes):
  pods = _pods(1, effectiveConfig={"valid": True, "mode": 1, "streams": streams, "videoKbps": [4000, 12000]})
  d = _estimate(tmp_path, pods)
  assert (d["videoKbps"], d["limitMinutes"], d["videoRateFrom"]) == (kbps, minutes, "the running configuration the pods report")
