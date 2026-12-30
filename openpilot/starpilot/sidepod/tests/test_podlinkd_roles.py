"""A right pod learns its side only when its streams start: its first HELLO calls camera 0 the forward one, then a second HELLO of the SAME
session corrects the camera list (podd.cpp: `send_hello` when the configured side differs).  The simulated pod is built here from a patched copy
of the vendored fakepod.cpp (the vendored file itself is not changed): positions follow the learned side, it learns it from an ACTIVE
configuration (FAKEPOD_ROLES_ON_START) or on the stdin command "roles N", and the last byte of every video unit names its camera."""
import os
import subprocess
import time

import pytest

from openpilot.starpilot.sidepod.podcal import record
from openpilot.starpilot.sidepod.tests.cxx import cxx_command
from openpilot.starpilot.sidepod.tests.test_podlinkd_util import LINK_DIR, make_bench, podlinkd_bin, fakepod_bin, prefs_doc, seg_dir  # noqa: F401

ROUTE = "2026-12-12--13-00-00"
NO_MARKS = ("--fault-no-xattr",)                             # a filesystem without file attributes: only the recorder's memory is left
MARK = "user.sidepod.cam"
PATCHES = (
  ("    void send_hello(Session& s) {\n", "    static inline std::atomic<int> role_side{0};\n\n    void send_hello(Session& s) {\n"),
  ("h.sensors[i].position = static_cast<uint8_t>(i);", "h.sensors[i].position = static_cast<uint8_t>(role_side.load() == 2 ? 1 - i : i);"),
  ("                    send_config_state(s, r);\n                    break;\n",
   "                    send_config_state(s, r);\n"
   "                    if (getenv(\"FAKEPOD_ROLES_ON_START\") && r.ok() && c.mode == PL_MODE_ACTIVE && role_side.load() != c.side) {\n"
   "                        role_side = c.side; send_hello(s);\n"
   "                    }\n"
   "                    break;\n"),
  ("        Session* s = ss;\n        if (k == \"delay\"",
   "        Session* s = ss;\n        if (k == \"roles\" && n >= 2) { role_side = static_cast<int>(a); if (s) send_hello(*s); say(\"ok roles\"); return; }\n"
   "        if (k == \"delay\""),
  ("video_kbps[cam]) * 125u / c.cam_fps * (key && c.video_gop > 1 ? 6u : 1u);\n                        const size_t len = make_au(au.data(), std::min(want, au.size()), key, c.video_codec, fid);\n",
   "video_kbps[cam]) * 125u / c.cam_fps * (key && c.video_gop > 1 ? 6u : 1u);\n                        const size_t len = make_au(au.data(), std::min(want, au.size()), key, c.video_codec, fid);\n"
   "                        au[len - 1] = static_cast<uint8_t>(0xC0 | cam);\n"),
)


@pytest.fixture(scope="module")
def rolepod_bin(tmp_path_factory):
  src = (LINK_DIR / "tests" / "fakepod.cpp").read_text()
  for old, new in PATCHES:
    assert src.count(old) == 1, old
    src = src.replace(old, new)
  d = tmp_path_factory.mktemp("rolepod")
  (d / "rolepod.cpp").write_text(src)
  r = subprocess.run([*cxx_command(), "-std=c++17", "-O2", "-pthread", "-iquote", str(LINK_DIR / "tests"), "-o", str(d / "rolepod"),
                      str(d / "rolepod.cpp")], capture_output=True, text=True)
  assert r.returncode == 0, r.stderr[-4000:]
  return str(d / "rolepod")


def _bench(make_bench, rolepod_bin, side, before_start=None, args=(), video="record"):
  b = make_bench()
  b.daemon_args = list(args)
  b.fakepod_bin = rolepod_bin
  b.add_pod("PA")
  b.set_prefs(prefs_doc({"PA": side}, video=video))
  b.set_onroad(True, ROUTE)
  d0 = seg_dir(b.logroot, ROUTE, 0)
  if before_start:
    before_start(b, d0)
  b.start()
  b.wait_active("PA")
  return b, d0


def _positions(b):
  return {int(c.cam): str(c.position) for c in b.pod_state("PA").cameras}


def _wait_positions(b, want):
  b.wait_for(lambda: _positions(b) == want, 10.0, f"camera positions {want}")


def _files(b, directory, segment):
  """{file name: camera}: every file of the segment holds the units of exactly one camera, the written index entries of which tile it"""
  recs = [e.podEncodeIdx for _, e in b.collector.events("podEncodeIdx")]
  recs = [x for x in recs if x.written and x.segmentNum == segment]
  out = {}
  for f in sorted(p for p in directory.glob("pod_*.hevc") if p.is_file()):
    data = f.read_bytes()
    cams = []
    for cam in (0, 1):                                      # can this camera's entries, unit after unit, make up the whole file?
      mine = sorted((x.fileOffset, x.length) for x in recs if x.cam == cam and x.fileOffset + x.length <= len(data)
                    and data[x.fileOffset + x.length - 1] == 0xC0 | cam and data[x.fileOffset:x.fileOffset + 3] in (b"\0\0\0", b"\0\0\1"))
      reached = {0}
      for off, n in mine:
        if off in reached:
          reached.add(off + n)
      if data and len(data) in reached:
        cams.append(cam)
    assert len(cams) == 1, f"{f.name}: its {len(data)} bytes are not the units of one camera ({cams})"
    out[f.name] = cams[0]
  return out


def _stop(b):
  b.daemon.stop()
  time.sleep(0.3)


def test_right_pod_camera_list_follows_the_second_hello_of_the_session(make_bench, rolepod_bin, monkeypatch):
  monkeypatch.setenv("FAKEPOD_ROLES_ON_START", "1")
  b, _ = _bench(make_bench, rolepod_bin, "right")
  _wait_positions(b, {0: "rear", 1: "forward"})
  lp = b.pod_state("PA")
  assert record.flip_from_link(lp) == 0                     # the order a right pod is meant to have; 1 = the stale list
  assert len({p.sessionId for _, e in b.collector.events("podLinkState") for p in e.podLinkState.pods if p.serial == "PA"}) == 1


def test_right_pod_files_are_named_by_the_corrected_list(make_bench, rolepod_bin, monkeypatch):
  monkeypatch.setenv("FAKEPOD_ROLES_ON_START", "1")
  b, d0 = _bench(make_bench, rolepod_bin, "right")
  time.sleep(2.0)
  d1 = seg_dir(b.logroot, ROUTE, 1)
  time.sleep(3.0)
  _stop(b)
  assert _files(b, d1, 1) == {"pod_rr.hevc": 0, "pod_rf.hevc": 1}
  _files(b, d0, 0)                                          # whatever the first files were called, each is one camera's


def test_a_correction_after_the_files_are_open_renames_from_the_next_segment(make_bench, rolepod_bin):
  b, d0 = _bench(make_bench, rolepod_bin, "right")
  time.sleep(2.5)
  b.pods[0].cmd("roles 2")
  _wait_positions(b, {0: "rear", 1: "forward"})
  time.sleep(2.0)
  d1 = seg_dir(b.logroot, ROUTE, 1)
  time.sleep(3.0)
  _stop(b)
  assert _files(b, d0, 0) == {"pod_rf.hevc": 0, "pod_rr.hevc": 1}     # open files keep their names: nothing is renamed or mixed
  assert _files(b, d1, 1) == {"pod_rr.hevc": 0, "pod_rf.hevc": 1}
  for cam in (0, 1):                                        # no frame lost or counted twice across the second HELLO
    ids = [e.podFrame.frameId for _, e in b.collector.events("podFrame") if e.podFrame.cam == cam]
    assert len(ids) > 60 and all(y == x + 1 for x, y in zip(ids, ids[1:], strict=False)), cam


def test_files_reopened_in_the_same_segment_keep_their_names(make_bench, rolepod_bin):
  """a lapsed space grant closes both files; reopened after the correction they must not append to each other's file"""
  b, d0 = _bench(make_bench, rolepod_bin, "right", args=NO_MARKS)
  time.sleep(2.5)
  b.grant.pause(age_s=60)
  time.sleep(2.0)
  b.pods[0].cmd("roles 2")
  _wait_positions(b, {0: "rear", 1: "forward"})
  time.sleep(2.0)                                           # the held pictures now all date from after the correction
  b.grant.resume()
  time.sleep(3.0)
  _stop(b)
  assert _files(b, d0, 0) == {"pod_rf.hevc": 0, "pod_rr.hevc": 1}


def test_a_camera_that_opens_late_does_not_take_the_other_ones_name(make_bench, rolepod_bin):
  """camera 1 cannot open its first file (a directory is in the way) until after the correction, which gives it camera 0's old name"""
  b, d0 = _bench(make_bench, rolepod_bin, "right", before_start=lambda _, d: (d / "pod_rr.hevc").mkdir(), args=NO_MARKS)
  time.sleep(2.0)
  b.pods[0].cmd("roles 2")
  _wait_positions(b, {0: "rear", 1: "forward"})
  (d0 / "pod_rr.hevc").rmdir()
  b.wait_for(lambda: (d0 / "pod_rr.hevc").is_file() and (d0 / "pod_rr.hevc").stat().st_size > 0, 20.0, "camera 1's file")
  time.sleep(1.0)
  _stop(b)
  assert _files(b, d0, 0) == {"pod_rf.hevc": 0, "pod_rr.hevc": 1}


def test_left_pod_is_unchanged(make_bench, rolepod_bin, monkeypatch):
  monkeypatch.setenv("FAKEPOD_ROLES_ON_START", "1")
  b, d0 = _bench(make_bench, rolepod_bin, "left")
  time.sleep(2.0)
  assert _positions(b) == {0: "forward", 1: "rear"} and record.flip_from_link(b.pod_state("PA")) == 0
  _stop(b)
  assert _files(b, d0, 0) == {"pod_lf.hevc": 0, "pod_lr.hevc": 1}


def test_a_reopened_camera_keeps_its_name_while_the_other_has_none(make_bench, rolepod_bin):
  """camera 1 has not opened in the segment; after the correction and a grant lapse camera 0 still writes the file it began"""
  b, d0 = _bench(make_bench, rolepod_bin, "right", before_start=lambda _, d: (d / "pod_rr.hevc").mkdir(), args=NO_MARKS)
  time.sleep(2.0)
  b.pods[0].cmd("roles 2")
  _wait_positions(b, {0: "rear", 1: "forward"})
  b.grant.pause(age_s=60)
  time.sleep(2.5)
  size = (d0 / "pod_rf.hevc").stat().st_size
  b.grant.resume()
  b.wait_for(lambda: (d0 / "pod_rf.hevc").stat().st_size > size, 10.0, "camera 0 writing its file again")
  (d0 / "pod_rr.hevc").rmdir()
  b.wait_for(lambda: (d0 / "pod_rr.hevc").is_file() and (d0 / "pod_rr.hevc").stat().st_size > 0, 40.0, "camera 1's file")
  time.sleep(1.0)
  _stop(b)
  assert _files(b, d0, 0) == {"pod_rf.hevc": 0, "pod_rr.hevc": 1}


def test_held_pictures_are_named_by_what_the_pod_says_now(make_bench, rolepod_bin):
  """nothing is open yet (no grant) and every picture is a keyframe, so about one second is held: resumed just after the correction, the oldest
  held picture dates from before it"""
  b, d0 = _bench(make_bench, rolepod_bin, "right", before_start=lambda b, _: b.grant.pause(age_s=60), video="max")
  time.sleep(2.0)
  b.pods[0].cmd("roles 2")
  time.sleep(0.3)
  b.grant.resume()
  time.sleep(2.0)
  _stop(b)
  assert _files(b, d0, 0) == {"pod_rr.hevc": 0, "pod_rf.hevc": 1}


@pytest.mark.parametrize("args", [(), NO_MARKS], ids=["marks", "no_marks"])
def test_a_side_change_within_a_segment_never_puts_both_cameras_in_one_file(make_bench, rolepod_bin, args):
  """camera 1 cannot open (directories in the way) until the side setting has become right and the pod has corrected its list: it then asks for
  "rf" while camera 0 still writes "lf"; then both files are reopened"""
  b, d0 = _bench(make_bench, rolepod_bin, "left", before_start=lambda _, d: [(d / n).mkdir() for n in ("pod_lr.hevc", "pod_rr.hevc")], args=args)
  time.sleep(2.0)
  b.set_prefs(prefs_doc({"PA": "right"}, video="record"))
  time.sleep(1.0)
  b.pods[0].cmd("roles 2")
  _wait_positions(b, {0: "rear", 1: "forward"})
  (d0 / "pod_rr.hevc").rmdir()
  b.wait_for(lambda: any(p.is_file() and p.stat().st_size > 0 for p in d0.glob("pod_r*.hevc")), 40.0, "camera 1's file")
  b.grant.pause(age_s=60)
  time.sleep(2.5)
  b.grant.resume()
  time.sleep(3.0)
  (d0 / "pod_lr.hevc").rmdir()
  _stop(b)
  assert _files(b, d0, 0) == {"pod_lf.hevc": 0, "pod_rf.hevc": 0, "pod_rr.hevc": 1}


def _swapped_segment(make_bench, rolepod_bin, args=()):
  b, d0 = _bench(make_bench, rolepod_bin, "right", args=args)
  time.sleep(2.5)
  b.pods[0].cmd("roles 2")
  _wait_positions(b, {0: "rear", 1: "forward"})
  return b, d0


def _restart(b):
  b.daemon.stop()
  time.sleep(0.5)
  b.daemon.start()
  time.sleep(1.0)
  b.wait_active("PA", 30)
  time.sleep(4.0)


def test_a_restart_in_a_swapped_segment_keeps_the_cameras_apart(make_bench, rolepod_bin):
  b, d0 = _swapped_segment(make_bench, rolepod_bin)
  _restart(b)
  _stop(b)
  assert _files(b, d0, 0) == {"pod_rf.hevc": 0, "pod_rr.hevc": 1}     # each camera went on in the file marked for it
  assert [os.getxattr(d0 / n, MARK) for n in ("pod_rf.hevc", "pod_rr.hevc")] == [b"0", b"1"]


def test_a_replug_in_a_swapped_segment_keeps_the_cameras_apart(make_bench, rolepod_bin):
  b, d0 = _swapped_segment(make_bench, rolepod_bin)
  up = b.pod_state("PA").linkUpCount
  b.pods[0].cmd("disconnect")
  b.wait_for(lambda: b.pod_state("PA").linkUpCount > up and b.pod_state("PA").connected, 30, "the link up again")
  b.wait_active("PA", 30)
  time.sleep(3.0)
  _stop(b)
  assert _files(b, d0, 0) == {"pod_rf.hevc": 0, "pod_rr.hevc": 1}


def test_without_file_attributes_recording_goes_on_as_before_and_says_so_once(make_bench, rolepod_bin):
  b, d0 = _swapped_segment(make_bench, rolepod_bin, args=NO_MARKS)
  _restart(b)                                               # the case only a mark covers: the names are not checked, nothing fails
  sizes = {p.name: p.stat().st_size for p in d0.glob("pod_*.hevc")}
  time.sleep(1.5)
  assert all(p.stat().st_size > sizes[p.name] for p in d0.glob("pod_*.hevc")) and len(sizes) == 2
  assert b.pod_state("PA").recording.diskErrors == 0
  _stop(b)
  assert not any(MARK in os.listxattr(p) for p in d0.glob("pod_*.hevc"))
  assert 1 <= (b.dir / "daemon.log").read_text(errors="replace").count("cannot mark video files") <= 2     # once per daemon process


def test_an_unmarked_file_is_appended_to_as_before(make_bench, rolepod_bin):
  b, d0 = _bench(make_bench, rolepod_bin, "left", before_start=lambda _, d: (d / "pod_lf.hevc").write_bytes(b"from before"))
  b.wait_for(lambda: (d0 / "pod_lf.hevc").stat().st_size > 100000, 20.0, "camera 0 writing")
  _stop(b)
  assert (d0 / "pod_lf.hevc").read_bytes().startswith(b"from before") and MARK not in os.listxattr(d0 / "pod_lf.hevc")


def _marked_file(path, data, mark):
  path.write_bytes(data)
  os.setxattr(path, MARK, mark)


def _units_after(b, path, segment, cam, start):
  """the bytes of `path` from `start` on are this camera's units of this segment, one after the other, to the end"""
  data = path.read_bytes()
  lengths = {e.podEncodeIdx.fileOffset: e.podEncodeIdx.length for _, e in b.collector.events("podEncodeIdx")
             if e.podEncodeIdx.written and e.podEncodeIdx.segmentNum == segment and e.podEncodeIdx.cam == cam}
  pos = start
  while pos in lengths and data[pos + lengths[pos] - 1] == 0xC0 | cam:
    pos += lengths[pos]
  return pos == len(data) > start


def _size(path):
  return path.stat().st_size if path.is_file() else 0


def test_both_names_marked_for_the_other_camera_leave_it_without_video_until_the_next_segment(make_bench, rolepod_bin):
  """camera 0 finds both names of segment 1 marked for camera 1: it writes neither, shows as a disk error, and records again from segment 2.
  The wait for the longest back-off (30 s) is real: the delay has no test setting."""
  b, d0 = _bench(make_bench, rolepod_bin, "left")
  b.wait_for(lambda: _size(d0 / "pod_lf.hevc") and _size(d0 / "pod_lr.hevc"), 20.0, "both cameras recording")
  staged = b.logroot / "staged"                             # made aside and renamed: the recorder sees the files with their marks
  staged.mkdir()
  for name in ("pod_lf.hevc", "pod_lr.hevc"):
    _marked_file(staged / name, b"other", b"1")
  d1 = b.logroot / f"{ROUTE}--1"
  staged.rename(d1)
  rec = lambda: b.pod_state("PA").recording                 # noqa: E731
  b.wait_for(lambda: rec().diskErrors >= 1, 10.0, "the failure in the link state")
  assert rec().backingOff and list(rec().files)[0] == "" and list(rec().files)[1] == "pod_lr.hevc"
  dropped, size = rec().dropped, _size(d1 / "pod_lr.hevc")
  b.wait_for(lambda: rec().diskErrors >= 6, 45.0, "the back-off at its longest")        # after 1, 2, 4, 8 and 16 s
  assert rec().diskErrors == 6 and rec().dropped > dropped and _size(d1 / "pod_lr.hevc") > size
  d2 = seg_dir(b.logroot, ROUTE, 2)                         # the worst moment: just after a failed try
  t0 = time.monotonic()
  b.wait_for(lambda: _size(d2 / "pod_lr.hevc"), 5.0, "camera 1 in the next segment at once")
  b.wait_for(lambda: _size(d2 / "pod_lf.hevc"), 40.0, "camera 0 again")
  gap = time.monotonic() - t0
  print(f"camera 0 without video for {gap:.1f} s into the next segment")
  assert 25.0 < gap < 31.5, gap                             # the rest of the segment, then up to the 30 s back-off
  time.sleep(1.0)
  assert rec().diskErrors == 6 and not rec().backingOff and list(rec().files) == ["pod_lf.hevc", "pod_lr.hevc"]
  _stop(b)
  other = [e.podEncodeIdx for _, e in b.collector.events("podEncodeIdx") if e.podEncodeIdx.cam == 1]
  first = next(i for i, x in enumerate(other) if x.written)
  assert all(x.written for x in other[first:]) and {x.segmentNum for x in other[first:]} == {0, 1, 2}     # the other camera lost nothing
  assert (d1 / "pod_lf.hevc").read_bytes() == b"other" and [os.getxattr(d1 / n, MARK) for n in ("pod_lf.hevc", "pod_lr.hevc")] == [b"1", b"1"]
  assert (d1 / "pod_lr.hevc").read_bytes().startswith(b"other") and _units_after(b, d1 / "pod_lr.hevc", 1, 1, 5)
  assert _files(b, d2, 2) == {"pod_lf.hevc": 0, "pod_lr.hevc": 1}
  assert [os.getxattr(d2 / n, MARK) for n in ("pod_lf.hevc", "pod_lr.hevc")] == [b"0", b"1"]


def test_a_name_marked_for_the_other_camera_is_left_for_the_free_one(make_bench, rolepod_bin):
  b, d0 = _bench(make_bench, rolepod_bin, "left", before_start=lambda _, d: _marked_file(d / "pod_lf.hevc", b"other", b"1"))
  b.wait_for(lambda: _size(d0 / "pod_lr.hevc") > 100000 and _size(d0 / "pod_lf.hevc") > 100000, 20.0, "both cameras writing")
  assert b.pod_state("PA").recording.diskErrors == 0
  _stop(b)
  assert [os.getxattr(d0 / n, MARK) for n in ("pod_lf.hevc", "pod_lr.hevc")] == [b"1", b"0"]
  assert _units_after(b, d0 / "pod_lr.hevc", 0, 0, 0)       # camera 0 took the free name
  assert (d0 / "pod_lf.hevc").read_bytes().startswith(b"other") and _units_after(b, d0 / "pod_lf.hevc", 0, 1, 5)     # camera 1: its own mark


def test_a_mark_that_is_no_camera_number_counts_as_no_mark(make_bench, rolepod_bin):
  """anything but the one byte "0" or "1" is read as unmarked: the file is appended to under its name, and the value is left as it is"""
  def before(_, d):
    _marked_file(d / "pod_lf.hevc", b"other", b"7")
    _marked_file(d / "pod_lr.hevc", b"other", b"10")
  b, d0 = _bench(make_bench, rolepod_bin, "left", before_start=before)
  b.wait_for(lambda: _size(d0 / "pod_lr.hevc") > 100000 and _size(d0 / "pod_lf.hevc") > 100000, 20.0, "both cameras writing")
  assert b.pod_state("PA").recording.diskErrors == 0
  _stop(b)
  assert [os.getxattr(d0 / n, MARK) for n in ("pod_lf.hevc", "pod_lr.hevc")] == [b"7", b"10"]
  for cam, name in enumerate(("pod_lf.hevc", "pod_lr.hevc")):
    assert (d0 / name).read_bytes().startswith(b"other") and _units_after(b, d0 / name, 0, cam, 5)
