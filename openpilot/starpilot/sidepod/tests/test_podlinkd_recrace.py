"""podlinkd recorder start/stop race (M1): a recording loses no video unit at its start or end when the pod is already streaming.

Rule under test (recorder.cc, "pre-roll"): a camera without a file (no segment directory yet, route not known yet, directory locked) holds its
units from the last keyframe with parameter sets (at most 2 MiB per camera); the file opens at that keyframe and the held units are written first.
A unit is reported `written = false` only when it is really lost: before any keyframe, replaced by a newer keyframe while nothing could take it,
over the bound, queue full / no grant, or the file can not be opened."""
import fcntl
import os
import time

import pytest

from openpilot.starpilot.sidepod.tests.test_podlinkd_util import make_bench, podlinkd_bin, fakepod_bin, prefs_doc, seg_dir, check_files_decodable  # noqa: F401

ROUTE = "2026-12-20--10-00-00"
RX_INVALID = 2**64 - 1


def _boot_ns():
  return time.clock_gettime_ns(time.CLOCK_BOOTTIME)


def _streams(b):
  per = {}
  for _, e in b.collector.events("podEncodeIdx"):
    x = e.podEncodeIdx
    per.setdefault((x.pod, x.cam), []).append(x)
  for v in per.values():
    v.sort(key=lambda u: u.auSeq)
  return per


def _wait_mid_gop(b, frac=0.35, gop_s=1.0):
  """Sleep until the next point  of a group of pictures after a keyframe (phase from the received keyframes of camera 0 of pod 0), so
  the target appears well inside a group and the last keyframe before it is not a coin flip."""
  keys = [u.rxNs for u in _streams(b).get((0, 0), []) if (u.flags & 3) == 3 and u.rxNs != RX_INVALID]
  assert keys, "no keyframe seen yet"
  gop = int(gop_s * 1e9)
  phase = (_boot_ns() - max(keys)) % gop
  time.sleep(((int(frac * gop) - phase) % gop) / 1e9)


def _assert_no_loss(b, n_streams, t_target_ns=None):
  """Every stream: the first written unit is a keyframe with parameter sets; no unit after it is unwritten (start, gaps and end); and no unit that
  was received after the recording target existed (t_target_ns, CLOCK_BOOTTIME) is unwritten."""
  per = _streams(b)
  assert len(per) == n_streams, sorted(per)
  for key, units in per.items():
    written = [u for u in units if u.written]
    assert written, key
    first = written[0]
    assert (first.flags & 3) == 3, (key, first.auSeq, first.flags)
    assert first.fileOffset == 0, (key, first.fileOffset)
    after = [u.auSeq for u in units if not u.written and u.auSeq > first.auSeq]
    assert not after, (key, "unwritten after the first written unit", after)
    if t_target_ns is not None:
      # the keyframe that began the group of pictures in progress when the target appeared is the first unit of the file (pre-roll)
      before = [u for u in units if (u.flags & 3) == 3 and u.rxNs != RX_INVALID and u.rxNs < t_target_ns]
      assert before and first.auSeq <= max(u.auSeq for u in before), (key, first.auSeq, [u.auSeq for u in before][-3:])
      valid = [u for u in units if u.rxNs != RX_INVALID and u.rxNs >= t_target_ns]
      assert len(valid) > 20, (key, len(valid))
      lost = [u.auSeq for u in valid if not u.written]
      assert not lost, (key, "received after the target existed, not written", lost)


@pytest.mark.parametrize("pods", [1, 2])
def test_segment_appears_after_the_pod_is_already_streaming(make_bench, pods):
  b = make_bench()
  sides = {"PA": "left", "PB": "right"}
  for s in list(sides)[:pods]:
    b.add_pod(s)
  b.set_prefs(prefs_doc({s: sides[s] for s in list(sides)[:pods]}, video="record"))
  b.set_onroad(True, ROUTE)                                     # the route is known, its first segment directory is not there yet
  b.start()
  for s in list(sides)[:pods]:
    b.wait_active(s)
  time.sleep(3.5)                                               # streaming for a while: the recorder has no target
  _wait_mid_gop(b)
  t_dir = _boot_ns()
  d0 = seg_dir(b.logroot, ROUTE, 0)
  time.sleep(3.0)
  b.daemon.stop()
  time.sleep(0.3)
  _assert_no_loss(b, 2 * pods, t_dir)
  names = {"PA": "l", "PB": "r"}
  check_files_decodable(b, lambda x: d0 / f"pod_{names['PA' if x.pod == 0 else 'PB']}{'f' if x.cam == 0 else 'r'}.hevc")


def test_route_becomes_known_after_the_pod_is_already_streaming(make_bench):
  b = make_bench()
  b.add_pod("PA")
  b.set_prefs(prefs_doc({"PA": "left"}, video="record"))
  d0 = seg_dir(b.logroot, ROUTE, 0)
  b.set_onroad(False)
  b.start()
  b.wait_active("PA")
  time.sleep(3.5)
  _wait_mid_gop(b)
  t_route = _boot_ns()
  b.set_onroad(True, ROUTE)
  time.sleep(4.0)
  b.daemon.stop()
  time.sleep(0.3)
  _assert_no_loss(b, 2, t_route)
  check_files_decodable(b, lambda x: d0 / f"pod_l{'f' if x.cam == 0 else 'r'}.hevc")


def test_recording_starts_before_the_pod_streams(make_bench):
  b = make_bench()
  b.add_pod("PA")
  b.set_prefs(prefs_doc({"PA": "left"}, video="record"))
  d0 = seg_dir(b.logroot, ROUTE, 0)
  b.set_onroad(True, ROUTE)
  b.start()
  b.wait_active("PA")
  time.sleep(3.0)
  b.daemon.stop()
  time.sleep(0.3)
  _assert_no_loss(b, 2)
  check_files_decodable(b, lambda x: d0 / f"pod_l{'f' if x.cam == 0 else 'r'}.hevc")


def test_stop_mid_stream_writes_every_received_unit(make_bench):
  b = make_bench()
  b.add_pod("PA")
  b.set_prefs(prefs_doc({"PA": "left"}, video="record"))
  d0 = seg_dir(b.logroot, ROUTE, 0)
  b.set_onroad(True, ROUTE)
  b.start()
  b.wait_active("PA")
  time.sleep(3.3)
  b.daemon.stop()                                               # SIGTERM in the middle of a group of pictures
  time.sleep(0.3)
  _assert_no_loss(b, 2)
  for (pod, cam), units in _streams(b).items():
    assert units[-1].written, (pod, cam, units[-1].auSeq)       # the last unit received is in the file
  check_files_decodable(b, lambda x: d0 / f"pod_l{'f' if x.cam == 0 else 'r'}.hevc")


def test_stop_with_units_still_queued_writes_them_all(make_bench):
  """The writer is slower than the pod (30 ms per write, 40 units/s), so units are queued when SIGTERM arrives; they must still be written
  and indexed. Without the drain at stop they are neither."""
  b = make_bench()
  b.daemon_args = ["--fault-write-delay-ms", "30"]
  b.add_pod("PA")
  b.set_prefs(prefs_doc({"PA": "left"}, video="record"))
  d0 = seg_dir(b.logroot, ROUTE, 0)
  b.set_onroad(True, ROUTE)
  b.start()
  b.wait_active("PA")
  b.wait_for(lambda: b.pod_state("PA").recording.queueDepth >= 12, 20, "units queued behind the slow writer")
  n_before = b.collector.count("podEncodeIdx")
  depth = b.pod_state("PA").recording.queueDepth
  b.daemon.stop(timeout=20)
  time.sleep(0.3)
  n_after = b.collector.count("podEncodeIdx")
  assert n_after - n_before >= depth // 2, (n_before, n_after, depth)       # the queued units got their index entries (and files) at stop
  files = {(0, cam): d0 / f"pod_l{'f' if cam == 0 else 'r'}.hevc" for cam in (0, 1)}
  check_files_decodable(b, lambda x: files[(0, x.cam)])


def test_hold_overflow_is_reported_and_a_large_keyframe_still_opens_the_file(make_bench):
  """Hold limit 1 byte (--fault-hold-bytes): nothing but a lone keyframe can be held. A target that appears mid-group loses that group, and
  every lost unit is reported written = false; the next keyframe arrives with the target present, opens the file directly although it alone
  exceeds the limit, and nothing is lost from there on."""
  b = make_bench()
  b.daemon_args = ["--fault-hold-bytes", "1"]
  b.add_pod("PA")
  b.set_prefs(prefs_doc({"PA": "left"}, video="record"))
  b.set_onroad(True, ROUTE)
  b.start()
  b.wait_active("PA")
  time.sleep(3.5)
  _wait_mid_gop(b)
  d0 = seg_dir(b.logroot, ROUTE, 0)
  t_dir = _boot_ns()
  time.sleep(3.0)
  b.daemon.stop()
  time.sleep(0.3)
  per = _streams(b)
  assert len(per) == 2
  for key, units in per.items():
    written = [u for u in units if u.written]
    assert written, key                                                   # opened on a keyframe larger than the limit
    first = written[0]
    assert (first.flags & 3) == 3 and first.fileOffset == 0, key
    assert first.rxNs >= t_dir, key                                       # no pre-roll: it could not be held
    assert [u.auSeq for u in units if not u.written and u.auSeq > first.auSeq] == [], key
    assert sum(1 for u in units if not u.written and u.rxNs != RX_INVALID and u.rxNs < t_dir) > 5, key   # the lost start is reported
  check_files_decodable(b, lambda x: d0 / f"pod_l{'f' if x.cam == 0 else 'r'}.hevc")


def test_segment_rotation_loses_no_unit(make_bench):
  b = make_bench()
  b.add_pod("PA")
  b.set_prefs(prefs_doc({"PA": "left"}, video="record"))
  d0 = seg_dir(b.logroot, ROUTE, 0)
  b.set_onroad(True, ROUTE)
  b.start()
  b.wait_active("PA")
  time.sleep(3.5)
  _wait_mid_gop(b)
  t_rot = _boot_ns()
  d1 = seg_dir(b.logroot, ROUTE, 1)
  time.sleep(3.0)
  b.daemon.stop()
  time.sleep(0.3)
  _assert_no_loss(b, 2, t_rot)
  segs = {x.segmentNum for units in _streams(b).values() for x in units if x.written}
  assert segs == {0, 1}, segs
  check_files_decodable(b, lambda x: (d0 if x.segmentNum == 0 else d1) / f"pod_l{'f' if x.cam == 0 else 'r'}.hevc")


def test_real_losses_are_still_reported_unwritten(make_bench):
  """The segment directory is locked for the whole run (a deleter working on it): nothing can be written, so the units are reported
  `written = false` (what the inspector turns into video_not_written), the held pre-roll stays bounded and no file appears."""
  b = make_bench()
  b.add_pod("PA")
  b.set_prefs(prefs_doc({"PA": "left"}, video="record"))
  d0 = seg_dir(b.logroot, ROUTE, 0)
  b.set_onroad(True, ROUTE)
  fd = os.open(d0, os.O_RDONLY)
  fcntl.flock(fd, fcntl.LOCK_EX)
  try:
    b.start()
    b.wait_active("PA")
    time.sleep(4.0)
    assert not list(d0.glob("pod_*.hevc"))
    per = _streams(b)
    assert len(per) == 2
    for key, units in per.items():
      assert not any(u.written for u in units), key
      assert sum(1 for u in units if not u.written) > 20, key   # keyframes replaced the held group of pictures: reported, not silent
  finally:
    os.close(fd)
