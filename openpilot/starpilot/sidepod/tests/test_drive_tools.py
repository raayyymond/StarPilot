"""The two drive-day tools (tools/drive_snapshot.py, tools/drive_copy.py) on fake device trees; no device, no ssh."""
import hashlib
import json
import os
import time
from types import SimpleNamespace

import pytest
import zstandard as zstd

from openpilot.cereal import messaging
from openpilot.starpilot.sidepod.tools import drive_copy as C
from openpilot.starpilot.sidepod.tools import drive_snapshot as S

ROUTE = "00000012--abcdef0123"


def frame(*msgs) -> bytes:
  return zstd.ZstdCompressor().compress(b"".join(m.to_bytes() for m in msgs))


def link_msg(cpu=55.0):
  msg = messaging.new_message("podLinkState")
  pod = msg.podLinkState.init("pods", 1)[0]
  pod.serial, pod.connected, pod.swVersion, pod.appSha256Head = "172d1b7bb0b77399", True, "podd 1.0 (rk)", bytes(8)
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
  assert values["unknownLines"] == [] and all(v is None for v in values["values"].values())
  assert set(S.SHEET_NUMBERS + S.SHEET_TEXT) == {ln.split("=")[0].strip() for ln in S.SHEET_TEMPLATE.splitlines() if not ln.startswith("#")}
  sheet.write_text("car_side = left\n")
  assert S.main(["make-sheet", "--sheet", str(sheet)]) == 0 and sheet.read_text() == "car_side = left\n"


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
  d.dest = d.tmp / "pc"
  d.argv = ["--dest", str(d.dest), "--ssh", str(ssh), "--pod-root", str(d.pod), "--stock-root", str(d.stock)]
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
  assert got == {"manifest.json", "pod/log/podlog.txt", f"pod/drive/{ROUTE}/snapshot_start_20260101-000000.json",
                 *(f"pod/{ROUTE}--{n}/{f}" for n in (0, 1) for f in ("podlog.0.zst", "pod_lf.hevc", "pod_lr.hevc")),
                 *(f"stock/{ROUTE}--{n}/{f}" for n in (0, 1) for f in ("rlog.zst", "qlog.zst"))}
  for f in json.loads((d.dest / "manifest.json").read_text())["files"]:
    source = (d.pod if f["side"] == "pod" else d.stock) / f["path"]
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
  tails = [ln for ln in log if ln.startswith("nice tail")]
  assert any("-c +1001 " in ln and f"{ROUTE}--0/pod_lf.hevc" in ln for ln in tails)
  assert not any(f"{ROUTE}--0/pod_lr.hevc" in ln for ln in tails)


def test_copy_refuses_without_space_or_while_recording(drive, monkeypatch, capsys):
  d = drive
  monkeypatch.setattr(C.shutil, "disk_usage", lambda p: SimpleNamespace(free=1000))
  assert C.main(d.argv) == 1
  assert "not enough space" in capsys.readouterr().err and tree(d.dest) == {}
  monkeypatch.undo()
  os.utime(d.pod / f"{ROUTE}--1" / "pod_lf.hevc")
  assert C.main(d.argv) == 1
  assert "still being recorded" in capsys.readouterr().err and tree(d.dest) == {}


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
