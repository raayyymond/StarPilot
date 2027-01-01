"""podlinkd recorder start/stop race (M1): a recording loses no video unit at its start or end when the pod is already streaming.

Rule under test (recorder.cc, "pre-roll"): a camera without a file (no segment directory yet, route not known yet, directory locked, no space
grant yet) holds its units from the last keyframe with parameter sets (bounded); the file opens at that keyframe and the held units are written
first. A unit is reported `written = false` when it is not in a file: before any keyframe, replaced by a newer keyframe while nothing could take
it, over the bound, queue full, or the file can not be opened. Before the camera's first file of the route such a unit is pre-start
(`preStart = true`, counted in recording.notStarted, not a loss); after it, a loss (counted in recording.dropped / before-keyframe)."""
import fcntl
import os
import subprocess
import time
from pathlib import Path

import capnproto
import pytest

from openpilot.starpilot.sidepod.tests.cxx import cxx_command
from openpilot.starpilot.sidepod.tests.test_podlinkd_util import LINK_DIR, make_bench, podlinkd_bin, fakepod_bin, prefs_doc, seg_dir, check_files_decodable  # noqa: F401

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
      assert all(u.preStart for u in units if not u.written), key   # nothing was ever written: outside the recording, flagged as such
    assert b.pod_state("PA").recording.dropped == 0 and b.pod_state("PA").recording.notStarted > 40
  finally:
    os.close(fd)


@pytest.mark.parametrize("grant_after_s", [0.4, 1.7])
def test_device_start_order_grant_after_the_pod_streams(make_bench, grant_after_s):
  """The start order of dr1-smoke on the comma (2026-12-21): the route and its first segment directory exist, podlinkd starts BEFORE podlogd
  has touched the grant file (the file left by the last session is stale), the pod connects and streams at once, and the grant appears a
  moment later (podlogd's first pass). podlinkd used to refuse every unit while the grant was missing (Submit::NoGrant): the first 4 / 3
  units of the two cameras were lost and counted as writer drops. Now they are held from the last keyframe and written when the grant
  appears; a group of pictures replaced before that is pre-start (flagged preStart, counted in notStarted), never a loss."""
  b = make_bench()
  b.add_pod("PA")
  b.set_prefs(prefs_doc({"PA": "left"}, video="record"))
  d0 = seg_dir(b.logroot, ROUTE, 0)
  b.set_onroad(True, ROUTE)
  b.grant.pause(age_s=60)                                       # the previous session's grant file: too old
  b.start()
  b.wait_active("PA")
  time.sleep(grant_after_s)
  t_grant = _boot_ns()
  b.grant.resume()
  time.sleep(3.0)
  b.daemon.stop()
  time.sleep(0.3)
  _assert_no_loss(b, 2)
  per = _streams(b)
  for key, units in per.items():
    written = [u for u in units if u.written]
    lost = [u.auSeq for u in units if not u.written and not u.preStart]
    assert not lost, (key, "not written and not pre-start", lost)
    # every unit received after the grant appeared is in the file, and so is the group of pictures in progress at that moment
    late = [u.auSeq for u in units if u.rxNs != RX_INVALID and u.rxNs >= t_grant + 300_000_000 and not u.written]
    assert not late, (key, late)
    assert written[0].rxNs < t_grant + 300_000_000, key        # the file started from the held keyframe, at most one grant poll (200 ms) late
  p = b.pod_state("PA")
  assert p.recording.dropped == 0 and p.loss.writerDropped == 0, (p.recording.dropped, p.loss.writerDropped)
  assert p.recording.granted
  check_files_decodable(b, lambda x: d0 / f"pod_l{'f' if x.cam == 0 else 'r'}.hevc")


# ---- a camera that never records: the four ways it can happen, each seen by the inspector as a finding (not as "lost = 0")

def _assert_nothing_written_and_inspected(b, monkeypatch, n_streams=2):
  """Every unit received is flagged preStart, none is written, no loss counter moves; the inspector turns each camera into video_never_written."""
  from openpilot.starpilot.sidepod.tests.prestart_util import analysis_of, units_from_index
  per = _streams(b)
  assert len(per) == n_streams
  for key, units in per.items():
    assert len(units) > 20, key
    assert not any(u.written for u in units), key
    assert all(u.preStart for u in units), key
  p = b.pod_state("PA")
  assert p.recording.dropped == 0 and p.recording.notStarted > 40
  a = analysis_of({cam: units_from_index(units) for (pod, cam), units in per.items()}, monkeypatch)
  found = {f["cam"]: f for f in a.findings() if f["code"] == "video_never_written"}
  assert set(found) == {0, 1}, a.findings()
  for cam, units in ((c, u) for (_, c), u in per.items()):
    assert found[cam]["count"] == len(units)
    assert a.streams[("video", 0, cam)].lost.get("not_written", 0) == 0     # the loss counters alone would have shown nothing


def test_never_recorded_no_grant_all_drive(make_bench, monkeypatch):
  """Cause 1: the grant is stale for the whole drive (podlogd dead, or under 1 GiB free)."""
  b = make_bench()
  b.add_pod("PA")
  b.set_prefs(prefs_doc({"PA": "left"}, video="record"))
  seg_dir(b.logroot, ROUTE, 0)
  b.set_onroad(True, ROUTE)
  b.grant.pause(age_s=60)
  b.start()
  b.wait_active("PA")
  time.sleep(4.0)
  b.daemon.stop()
  time.sleep(0.3)
  assert not b.pod_state("PA").recording.granted
  _assert_nothing_written_and_inspected(b, monkeypatch)


def test_never_recorded_first_open_fails(make_bench, monkeypatch):
  """Cause 2: the first open of the file fails every time (here: the file name is a directory). Only recording.diskErrors shows it otherwise."""
  b = make_bench()
  b.add_pod("PA")
  b.set_prefs(prefs_doc({"PA": "left"}, video="record"))
  d0 = seg_dir(b.logroot, ROUTE, 0)
  for n in ("pod_lf.hevc", "pod_lr.hevc"):
    (d0 / n).mkdir()
  b.set_onroad(True, ROUTE)
  b.start()
  b.wait_active("PA")
  time.sleep(4.0)
  b.daemon.stop()
  time.sleep(0.3)
  assert b.pod_state("PA").recording.diskErrors >= 1
  _assert_nothing_written_and_inspected(b, monkeypatch)


def test_never_recorded_segment_folder_never_appears(make_bench, monkeypatch):
  """Cause 3: the route is known, its segment directory is never created."""
  b = make_bench()
  b.add_pod("PA")
  b.set_prefs(prefs_doc({"PA": "left"}, video="record"))
  b.set_onroad(True, ROUTE)
  b.start()
  b.wait_active("PA")
  time.sleep(4.0)
  b.daemon.stop()
  time.sleep(0.3)
  _assert_nothing_written_and_inspected(b, monkeypatch)


def test_never_recorded_pod_sends_no_key_frame(make_bench, monkeypatch):
  """Cause 4: the pod never sends a key frame (its encoder gives none, whatever the comma asks for): the recorder cannot open a file."""
  b = make_bench()
  b.add_pod("PA", no_key=1)
  b.set_prefs(prefs_doc({"PA": "left"}, video="record"))
  seg_dir(b.logroot, ROUTE, 0)
  b.set_onroad(True, ROUTE)
  b.start()
  b.wait_active("PA")
  time.sleep(4.0)
  b.daemon.stop()
  time.sleep(0.3)
  _assert_nothing_written_and_inspected(b, monkeypatch)


# ---- the queue at the end of a session and at stop (recorder_race.cpp: the recorder alone, its writer held on purpose) -----------------
@pytest.fixture(scope="module")
def recorder_race(tmp_path_factory):
  root = LINK_DIR.parents[3]
  out = tmp_path_factory.mktemp("recorder_race") / "recorder_race"
  includes = [LINK_DIR.parent / "podlinkd", root, root / "openpilot", root / "msgq_repo", root / "openpilot/cereal/gen/cpp", capnproto.INCLUDE_DIR]
  subprocess.run([*cxx_command(), "-std=c++1z", "-O1", "-pthread", *[f"-I{i}" for i in includes], "-o", str(out),
                  str(LINK_DIR.parent / "tests" / "recorder_race.cpp")], check=True)
  return str(out)


@pytest.mark.parametrize("mode", ["gone", "slow"])
def test_the_recorder_empties_its_queue_before_it_closes(recorder_race, tmp_path, mode):
  """gone: what was queued before the pod went away is in the file. slow: at stop the queue is written for a bounded time, the rest is reported."""
  r = subprocess.run([recorder_race, mode, str(tmp_path)], capture_output=True, text=True, timeout=60)
  assert r.returncode == 0, r.stdout


def test_the_product_daemon_has_no_writer_stall_point(podlinkd_bin):
  sidepod = LINK_DIR.parent
  sources = [f for f in sidepod.rglob("*") if f.is_file() and "tests" not in f.relative_to(sidepod).parts and (f.suffix in (".h", ".py") or f.name == "SConscript")]
  assert not [str(f) for f in sources if b"PODLINKD_TEST_WRITER_STALL" in f.read_bytes()]          # nothing defines it for a product build
  assert b"PODLINKD_TEST_WRITER_STALL" not in Path(podlinkd_bin).read_bytes()
