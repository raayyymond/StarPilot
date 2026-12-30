"""A right pod learns its side only when its streams start: its first HELLO calls camera 0 the forward one, then a second HELLO of the SAME
session corrects the camera list (podd.cpp: `send_hello` when the configured side differs).  The simulated pod is built here from a patched copy
of the vendored fakepod.cpp (the vendored file itself is not changed): positions follow the learned side, it learns it from an ACTIVE
configuration (FAKEPOD_ROLES_ON_START) or on the stdin command "roles N", and the last byte of every video unit names its camera."""
import subprocess
import time

import pytest

from openpilot.starpilot.sidepod.podcal import record
from openpilot.starpilot.sidepod.tests.cxx import cxx_command
from openpilot.starpilot.sidepod.tests.test_podlinkd_util import LINK_DIR, make_bench, podlinkd_bin, fakepod_bin, prefs_doc, seg_dir  # noqa: F401

ROUTE = "2026-12-12--13-00-00"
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


def _bench(make_bench, rolepod_bin, side, before_start=None):
  b = make_bench()
  b.fakepod_bin = rolepod_bin
  b.add_pod("PA")
  b.set_prefs(prefs_doc({"PA": side}, video="record"))
  b.set_onroad(True, ROUTE)
  d0 = seg_dir(b.logroot, ROUTE, 0)
  if before_start:
    before_start(d0)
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
    for cam in (0, 1):
      mine = sorted((x.fileOffset, x.length) for x in recs if x.cam == cam and x.fileOffset + x.length <= len(data)
                    and data[x.fileOffset + x.length - 1] == 0xC0 | cam)
      end = 0
      for off, n in mine:
        if off != end:
          break
        end += n
      if end == len(data) and end:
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
  b, d0 = _bench(make_bench, rolepod_bin, "right")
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
  b, d0 = _bench(make_bench, rolepod_bin, "right", before_start=lambda d: (d / "pod_rr.hevc").mkdir())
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
