"""podlinkd recording: segment directories, keyframe starts, byte ranges of podEncodeIdx, locks, disk stall."""
import fcntl
import os
import time

from openpilot.starpilot.sidepod.tests.test_podlinkd_util import make_bench, podlinkd_bin, fakepod_bin, prefs_doc, seg_dir  # noqa: F401

ROUTE = "2026-12-12--13-00-00"
START = (b"\x00\x00\x00\x01", b"\x00\x00\x01")


def _onroad_bench(make_bench, **pod_opts):
  b = make_bench()
  b.add_pod("PA", **pod_opts)
  b.set_prefs(prefs_doc({"PA": "left"}, video="record"))
  b.set_onroad(True, ROUTE)
  d0 = seg_dir(b.logroot, ROUTE, 0)
  return b, d0


def test_segments_rotate_and_every_index_record_reads_back_its_access_unit(make_bench):
  b, d0 = _onroad_bench(make_bench)
  b.start()
  b.wait_active("PA")
  time.sleep(4.0)
  d1 = seg_dir(b.logroot, ROUTE, 1)                           # the logger rotated
  time.sleep(4.0)
  b.daemon.stop()
  time.sleep(0.3)
  files = {(s, cam): d / f"pod_l{cam}.hevc" for s, d in ((0, d0), (1, d1)) for cam in "fr"}
  for k, f in files.items():
    assert f.exists() and f.stat().st_size > 0, k
    assert f.read_bytes()[:4] == START[0] or f.read_bytes()[:3] == START[1], k      # begins at a keyframe unit
  assert not list(b.logroot.rglob("*.lock")) and not list(b.logroot.rglob("*.lock*"))
  evs = [e.podEncodeIdx for _, e in b.collector.events("podEncodeIdx")]
  assert evs
  segs, nbytes = set(), {}
  for x in evs:
    if not x.written:
      assert x.segmentNum == -1
      continue
    segs.add(x.segmentNum)
    f = files[(x.segmentNum, "f" if x.cam == 0 else "r")]
    data = f.read_bytes()
    assert x.fileOffset + x.length <= len(data)
    assert data[x.fileOffset:x.fileOffset + 4] == START[0] or data[x.fileOffset:x.fileOffset + 3] == START[1]
    nbytes[f] = nbytes.get(f, 0) + x.length
  assert segs == {0, 1}
  for f, n in nbytes.items():                                   # the index covers the whole file, contiguously
    assert n == f.stat().st_size, (f, n, f.stat().st_size)


def test_segment_directory_is_share_locked_and_a_deleter_cannot_take_it(make_bench):
  b, d0 = _onroad_bench(make_bench)
  b.start()
  b.wait_active("PA")
  time.sleep(2.0)
  fd = os.open(d0, os.O_RDONLY)
  try:
    try:
      fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
      got = True
    except BlockingIOError:
      got = False
    assert not got, "the daemon must hold LOCK_SH on the segment directory while writing"
    fcntl.flock(fd, fcntl.LOCK_SH | fcntl.LOCK_NB)             # shared locks coexist
  finally:
    os.close(fd)
  b.daemon.stop()
  fd = os.open(d0, os.O_RDONLY)
  try:
    fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)             # released when the daemon is gone
  finally:
    os.close(fd)


def test_locked_directory_is_skipped_then_used(make_bench):
  b, d0 = _onroad_bench(make_bench)
  fd = os.open(d0, os.O_RDONLY)
  fcntl.flock(fd, fcntl.LOCK_EX)                                # a deleter is working on segment 0
  try:
    b.start()
    b.wait_active("PA")
    time.sleep(2.0)
    assert not list(d0.glob("pod_*.hevc"))
  finally:
    os.close(fd)
  d1 = seg_dir(b.logroot, ROUTE, 1)
  time.sleep(3.0)
  assert (d1 / "pod_lf.hevc").exists()


def test_disk_stall_drops_video_only_and_ml_latency_holds(make_bench):
  b, d0 = _onroad_bench(make_bench)
  b.daemon_args = ["--fault-write-delay-ms", "400"]
  b.start()
  b.wait_active("PA")
  time.sleep(3.0)
  n0 = b.collector.count("podDetections")
  t0 = time.monotonic()
  time.sleep(8.0)
  dt = time.monotonic() - t0
  rate = (b.collector.count("podDetections") - n0) / dt
  assert rate > 34, rate                                        # 2 x 20 Hz, undisturbed by the writer
  p = b.pod_state("PA")
  assert p.loss.writerDropped > 0
  det = [s for s in p.streams if s.kind == "detections"]
  assert all(s.total.p99Ns < 20_000_000 for s in det), [s.total.p99Ns for s in det]
  evs = [e.podEncodeIdx for _, e in b.collector.events("podEncodeIdx")]
  assert any(not x.written for x in evs)
  assert p.state == "active"
