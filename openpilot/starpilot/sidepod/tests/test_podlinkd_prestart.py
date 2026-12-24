"""The video podlinkd holds while it has no segment folder or no space grant (podlinkd/prehold.h): about the last second whatever the keyframe
interval, within a byte limit, and every picture given up is flagged "before start" (not a loss). The C++ unit tests of the rule, and the daemon
against the simulated pod."""
import subprocess
import time
from pathlib import Path

import pytest

from openpilot.common.basedir import BASEDIR
from openpilot.starpilot.sidepod.tests.cxx import cxx_command
from openpilot.starpilot.sidepod.tests.test_podlinkd_review_fixes import _limited_daemon
from openpilot.starpilot.sidepod.tests.test_podlinkd_util import make_bench, podlinkd_bin, fakepod_bin, prefs_doc, seg_dir, check_files_decodable  # noqa: F401

SIDEPOD = Path(BASEDIR) / "openpilot" / "starpilot" / "sidepod"
ROUTE = "2026-12-20--10-00-00"
CAP = 12 << 20            # per camera, podlinkd/prehold.h
RX_INVALID = 2**64 - 1


def test_prehold_cpp_tests(tmp_path):
  cxx = cxx_command()
  assert cxx, "no C++ compiler (CXX, c++, g++, clang++)"
  exe = tmp_path / "prehold_tests"
  srcs = [SIDEPOD / "link" / "tests" / "main.cpp", SIDEPOD / "podlinkd" / "tests" / "test_prehold.cpp"]
  r = subprocess.run([*cxx, "-std=c++17", "-O1", "-Wall", "-Wextra", "-pthread", "-o", str(exe), *map(str, srcs)], capture_output=True, text=True)
  assert r.returncode == 0, r.stderr[-4000:]
  r = subprocess.run([str(exe)], capture_output=True, text=True, timeout=120)
  assert r.returncode == 0, r.stdout[-4000:] + r.stderr[-2000:]
  assert "0 failures" in r.stdout and "prehold_byte_cap_four_cameras_at_80_mbit" in r.stdout


def _late_segment(make_bench, pods, video, budget=120000, **pod_opts):
  """The pods stream for 3.5 s with the route known, then its first segment folder appears. -> (bench, folder, time it appeared,
  {(pod, cam): index entries in au order})."""
  b = make_bench()
  sides = {"PA": "left", "PB": "right"}
  names = list(sides)[:pods]
  for s in names:
    b.add_pod(s, **pod_opts)
  b.set_prefs(prefs_doc({s: sides[s] for s in names}, video=video, budget=budget))
  b.set_onroad(True, ROUTE)
  b.start()
  for s in names:
    b.wait_active(s)
  time.sleep(3.5)
  if video != "max":
    keys = [e.podEncodeIdx.rxNs for _, e in b.collector.events("podEncodeIdx") if e.podEncodeIdx.cam == 0 and e.podEncodeIdx.pod == 0
            and (e.podEncodeIdx.flags & 3) == 3 and e.podEncodeIdx.rxNs != RX_INVALID]
    if keys:   # (index entries of held units come when they are given up, one group late: the phase is the same)
      time.sleep((int(0.4e9) - (time.clock_gettime_ns(time.CLOCK_BOOTTIME) - max(keys))) % 1_000_000_000 / 1e9)
  t_dir = time.clock_gettime_ns(time.CLOCK_BOOTTIME)
  d0 = seg_dir(b.logroot, ROUTE, 0)
  time.sleep(2.0)
  b.daemon.stop()
  time.sleep(0.3)
  per = {}
  for _, e in b.collector.events("podEncodeIdx"):
    x = e.podEncodeIdx
    per.setdefault((x.pod, x.cam), []).append(x)
  for v in per.values():
    v.sort(key=lambda u: u.auSeq)
  assert len(per) == 2 * pods, sorted(per)
  return b, d0, t_dir, per


def _check_counts(b, per, pods):
  """Every picture is indexed once: flagged "before start" up to the first written one, written from there on, none counted as lost."""
  for key, units in per.items():
    assert [u.auSeq for u in units] == list(range(units[0].auSeq, units[0].auSeq + len(units))), key
    n_pre = sum(1 for u in units if u.preStart)
    assert n_pre > 20 and all(u.preStart and not u.written for u in units[:n_pre]), key
    assert all(u.written and not u.preStart for u in units[n_pre:]), key
    first = units[n_pre]
    assert (first.flags & 3) == 3 and first.fileOffset == 0, key
  for i, s in enumerate(["PA", "PB"][:pods]):
    st = b.pod_state(s)
    n_pre = sum(1 for (p, _), units in per.items() if p == i for u in units if u.preStart)
    assert st.recording.dropped == 0 and st.loss.writerDropped == 0, (s, st.recording.dropped, st.loss.writerDropped)
    # the state is published twice a second and the last one may be older than the last give-up: none happens after the folder appeared
    assert st.recording.notStarted == n_pre, (s, st.recording.notStarted, n_pre)


def _files(d0):
  return lambda x: d0 / f"pod_{'lr'[x.pod]}{'f' if x.cam == 0 else 'r'}.hevc"


def test_all_keyframe_video_keeps_about_a_second_before_the_folder(make_bench):
  b, d0, t_dir, per = _late_segment(make_bench, 1, "max")
  _check_counts(b, per, 1)
  for key, units in per.items():
    held = [u for u in units if u.written and u.rxNs < t_dir]
    assert 16 <= len(held) <= 21, (key, len(held))                            # about 20 (the simulated pod's capture stamps jitter); one picture before this rule
    assert 0.75 < (t_dir - held[0].rxNs) / 1e9 < 1.1, (key, (t_dir - held[0].rxNs) / 1e9)
  check_files_decodable(b, _files(d0))


def test_default_quality_still_starts_at_the_newest_keyframe(make_bench):
  b, d0, t_dir, per = _late_segment(make_bench, 1, "record")
  _check_counts(b, per, 1)
  for key, units in per.items():
    first = next(u for u in units if u.written)
    newest = max(u.auSeq for u in units if (u.flags & 3) == 3 and u.rxNs < t_dir)
    assert first.auSeq == newest, (key, first.auSeq, newest)
  check_files_decodable(b, _files(d0))


def test_two_pods_at_80_mbit_keep_about_a_second_each_camera(make_bench):
  b, d0, t_dir, per = _late_segment(make_bench, 2, "max", budget=320000)
  _check_counts(b, per, 2)
  for key, units in per.items():
    held = [u for u in units if u.written and u.rxNs < t_dir]
    assert units[-1].length == 493_750, (key, units[-1].length)               # the most two pods can get: 79 Mbit/s each camera (budget 320000)
    assert 16 <= len(held) <= 21 and sum(u.length for u in held) <= CAP, (key, len(held))
  check_files_decodable(b, _files(d0))


def test_byte_cap_holds_when_the_pictures_are_too_big_for_a_second(make_bench):
  """900 kB pictures, 18 MB a camera-second: 13 fit in the 12 MiB of a camera, the newest ones."""
  b, d0, t_dir, per = _late_segment(make_bench, 1, "max", budget=320000, au_bytes=900_000)
  _check_counts(b, per, 1)
  for key, units in per.items():
    held = [u for u in units if u.written and u.rxNs < t_dir]
    # up to 13 held, and one more may have been received before the folder appeared and reached the writer after it (the cap itself is
    # checked exactly in the C++ test)
    assert 11 <= len(held) <= 14, (key, len(held))
  check_files_decodable(b, _files(d0))


def test_codec_change_while_holding_puts_one_codec_in_each_file(make_bench):
  """H.265 -> H.264 shortly before the folder appears: the held H.265 pictures are given up (before start), the file that opens is H.264 only."""
  b = make_bench()
  b.add_pod("PA")
  prefs = lambda **kw: prefs_doc({"PA": "left"}, video="max", budget=320000, **kw)
  b.set_prefs(prefs())
  b.set_onroad(True, ROUTE)
  b.start()
  b.wait_active("PA")
  time.sleep(2.0)
  b.set_prefs(prefs(codec="h264"))
  b.pods[0].wait_out("codec=1 ")                      # the pod runs H.264 now
  time.sleep(0.3)                                     # less than the kept span: H.265 pictures would still be held without the rule
  d0 = seg_dir(b.logroot, ROUTE, 0)
  time.sleep(2.0)
  b.daemon.stop()
  time.sleep(0.3)
  assert sorted(f.name for f in d0.glob("pod_*")) == ["pod_lf.h264", "pod_lr.h264"]
  per = {}
  for _, e in b.collector.events("podEncodeIdx"):
    per.setdefault(e.podEncodeIdx.cam, []).append(e.podEncodeIdx)
  for cam, units in per.items():
    units.sort(key=lambda u: u.auSeq)
    assert [u.auSeq for u in units] == list(range(units[0].auSeq, units[-1].auSeq + 1)), cam       # each picture indexed once
    assert {str(u.codec) for u in units if u.written} == {"h264"}, cam
    n_pre = sum(1 for u in units if u.preStart)
    assert n_pre > 0 and all(u.preStart and not u.written for u in units[:n_pre]) and all(u.written for u in units[n_pre:]), cam
  p = b.pod_state("PA")
  assert p.recording.dropped == 0 and p.loss.writerDropped == 0
  check_files_decodable(b, lambda x: d0 / f"pod_l{'f' if x.cam == 0 else 'r'}.h264")


@pytest.mark.parametrize("video,kib", [("max", 3000), ("record", 300)])
def test_held_pictures_left_after_a_failed_write_are_counted(make_bench, video, kib):
  """The file size limit makes a write fail while the held pictures are written: the rest of them are losses, in the index and in `dropped`
  (the unit whose write failed is counted in partialWrites instead, and later pictures that wait for a keyframe in videoBeforeKeyframe)."""
  b = make_bench()
  _limited_daemon(b, kib)
  b.add_pod("PA")
  b.set_prefs(prefs_doc({"PA": "left"}, video=video, budget=320000))
  b.set_onroad(True, ROUTE)
  b.start()
  b.wait_active("PA")
  time.sleep(3.8)
  seg_dir(b.logroot, ROUTE, 0)
  time.sleep(2.0)
  states = b.collector.events("podLinkState")
  t_state, pod = states[-1][1].logMonoTime, states[-1][1].podLinkState.pods[0]
  st, no_key = pod.recording, pod.loss.videoBeforeKeyframe
  time.sleep(0.3)
  lost = [e.podEncodeIdx for _, e in b.collector.events("podEncodeIdx") if not e.podEncodeIdx.written and not e.podEncodeIdx.preStart]
  n_hi = sum(1 for u in lost if u.pubNs <= t_state)
  n_lo = sum(1 for u in lost if u.pubNs <= t_state - 600_000_000)
  assert st.partialWrites >= 1 and n_lo > 0, (st.partialWrites, n_lo)
  counted = st.dropped + st.partialWrites + no_key
  assert n_lo <= counted <= n_hi and st.dropped > 0, (n_lo, st.dropped, st.partialWrites, no_key, n_hi)
