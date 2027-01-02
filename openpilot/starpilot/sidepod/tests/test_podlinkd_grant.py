"""podlinkd and the upload isolation (design ppusb/docs/POD_UPLOAD_ISOLATION.md): the process marker and the video grant.

Marker: podlinkd exits 2 unless SIDEPOD_PROC=1 is in its environment, before it opens anything.
Grant: `<log root>/.grant` is touched by podlogd on every pass that grants; the recorder looks at its mtime once per second and writes
video only while it is younger than 10 s. Otherwise video units are dropped and counted (podLinkState recording.dropped and
loss.writerDropped; the podEncodeIdx entry says written = false); ML, IMU and state messages are not affected. When the grant returns, the
recorder opens new files at the next keyframe with parameter sets (it asks the pod for one), so every file stays decodable.
Test default (tests/test_podlinkd_util.py): every Bench starts a GrantKeeper that refreshes the grant like podlogd does.
"""
import os
import re
import subprocess
import time

from openpilot.starpilot.sidepod.tests.test_podlinkd_util import (  # noqa: F401
  make_bench, podlinkd_bin, fakepod_bin, prefs_doc, seg_dir, check_files_decodable, POD_MARKER)

ROUTE = "2026-12-13--10-00-00"


def _env_without_marker():
  env = dict(os.environ)
  env.pop("SIDEPOD_PROC", None)
  return env


def not_from_other_workers(names):
  """The /dev/shm entries that another test worker's bench cannot have made: its own are msgq_plb<pid>x<n>, sidepod_grey_plb<pid>x<n> and sidepod_outline_plb<pid>x<n>."""
  other = re.compile(r"(msgq_|sidepod_grey_|sidepod_outline_)plb(\d+)x\d+")
  return [n for n in names if not (m := other.fullmatch(n)) or int(m.group(2)) == os.getpid()]


def test_only_other_workers_entries_are_ignored():
  me = os.getpid()
  others = [f"msgq_plb{me + 1}x3", f"sidepod_grey_plb{me + 1}x3", f"sidepod_outline_plb{me + 1}x3"]
  mine = [f"msgq_plb{me}x1", f"sidepod_grey_plb{me}x1", f"sidepod_outline_plb{me}x1", f"sidepod_grey_plmk{me}", "sidepod_grey", "msgq_plmk1"]
  assert not_from_other_workers(others) == []
  assert not_from_other_workers(mine) == mine


# ---------------------------------------------------------------- the marker
def test_marker_absent_exits_2_and_opens_nothing(podlinkd_bin, tmp_path):
  logroot = tmp_path / "logs"
  logroot.mkdir()
  before = set(os.listdir("/dev/shm"))
  for args in (["--transport", "usb", "--log-root", str(logroot)],
               ["--transport", f"unix:{tmp_path}/pod0", "--log-root", str(logroot), "--calibration-dir", str(tmp_path / "cal"), "--record-dir", str(tmp_path / "rec")],
               ["--check-prefs", str(tmp_path / "nothing.json")]):
    for env in (_env_without_marker(), {**os.environ, "SIDEPOD_PROC": "0"}, {**os.environ, "SIDEPOD_PROC": ""}):
      t0 = time.monotonic()
      r = subprocess.run([podlinkd_bin, *args], capture_output=True, text=True, timeout=10, env={**env, "OPENPILOT_PREFIX": f"plmk{os.getpid()}", "PARAMS_ROOT": str(tmp_path / "params")})
      assert r.returncode == 2, (args, r.returncode, r.stdout, r.stderr)
      assert "SIDEPOD_PROC" in r.stderr
      assert time.monotonic() - t0 < 2.0
  assert sorted(os.listdir(tmp_path)) == ["logs"], os.listdir(tmp_path)            # no record dir, no params, no socket, no file
  assert os.listdir(logroot) == []
  # no msgq files of this daemon (it runs with the prefix plmk<pid>). Other test workers on the machine create their own msgq_plb<pid>x<n> and
  # sidepod_grey_plb<pid>x<n> entries in
  # /dev/shm at any time: those are not ours and are ignored; anything else new, and any entry of this worker's own bench prefix, fails the test.
  new = set(os.listdir("/dev/shm")) - before
  assert not not_from_other_workers(new), new
  assert not os.path.exists(f"/dev/shm/msgq_plmk{os.getpid()}")
  assert not [n for n in os.listdir("/tmp") if n.startswith(f"plmk{os.getpid()}") or f"plmk{os.getpid()}" in n]    # no unix socket


def test_marker_present_starts_as_before(make_bench):
  b = make_bench()
  b.add_pod("PA")
  b.set_prefs(prefs_doc({"PA": "left"}, video="off"))
  b.start()
  b.wait_active("PA")
  assert b.daemon.alive()
  assert b.collector.count("podDetections") > 0


# ---------------------------------------------------------------- the grant
def _recording_bench(make_bench):
  b = make_bench()
  b.add_pod("PA")
  b.set_prefs(prefs_doc({"PA": "left"}, video="record"))
  b.set_onroad(True, ROUTE)
  d0 = seg_dir(b.logroot, ROUTE, 0)
  return b, d0


def _video_bytes(d):
  return sum(f.stat().st_size for f in d.glob("pod_*"))


def test_fresh_grant_video_is_written(make_bench):
  b, d0 = _recording_bench(make_bench)
  b.start()
  b.wait_active("PA")
  b.wait_for(lambda: _video_bytes(d0) > 0, 15, "video bytes")
  time.sleep(3.0)
  b.daemon.stop()
  time.sleep(0.3)
  assert b.pod_state("PA").recording.dropped == 0
  evs = [e.podEncodeIdx for _, e in b.collector.events("podEncodeIdx")]
  assert any(x.written for x in evs)
  check_files_decodable(b, lambda x: d0 / f"pod_l{'f' if x.cam == 0 else 'r'}.hevc")


def test_stale_or_missing_grant_writes_no_video_counts_the_drops_and_ml_imu_state_go_on(make_bench):
  for mode in ("missing", "old", "stops"):
    b, d0 = _recording_bench(make_bench)
    if mode == "missing":
      b.grant.remove()
    elif mode == "old":
      b.grant.pause(age_s=60)
    b.start()
    b.wait_active("PA")
    if mode == "stops":
      b.wait_for(lambda: _video_bytes(d0) > 0, 15, "video while the grant is fresh")
      b.grant.pause()                                              # podlogd stops: the file now ages
      time.sleep(11.5)
      size = _video_bytes(d0)
      d_before = b.pod_state("PA").recording.dropped
      time.sleep(4.0)
      assert _video_bytes(d0) == size, "video bytes written after the grant was older than 10 s"
      assert b.pod_state("PA").recording.dropped > d_before
    n0 = {s: b.collector.count(s) for s in ("podDetections", "podLanes", "podImu", "podLinkState", "podFrame")}
    t0 = time.monotonic()
    time.sleep(8.0)
    dt = time.monotonic() - t0
    rate = {s: (b.collector.count(s) - n0[s]) / dt for s in n0}
    assert rate["podDetections"] > 34 and rate["podLanes"] > 34 and rate["podImu"] > 40 and rate["podFrame"] > 34, (mode, rate)
    assert 1.5 < rate["podLinkState"] < 2.5, (mode, rate)
    p = b.pod_state("PA")
    assert p.state == "active"
    assert not p.recording.granted, mode
    evs = [e.podEncodeIdx for _, e in b.collector.events("podEncodeIdx")]
    assert evs and not any(x.written for x in evs[-20:])            # every unit of the silent period is published as not written
    if mode != "stops":
      # never granted: the cameras never started recording; the units are pre-start (reported, flagged), not losses (dr1-smoke, recrace2)
      assert _video_bytes(d0) == 0, (mode, [f.name for f in d0.iterdir()])
      assert p.recording.dropped == 0 and p.loss.writerDropped == 0, (mode, p.recording.dropped, p.loss.writerDropped)
      assert p.recording.notStarted > 0, mode
      assert all(x.preStart for x in evs if not x.written), mode
    else:
      # the grant lapsed after the cameras had started: a loss, counted and flagged as such
      assert p.recording.dropped > 0, (mode, p.recording.dropped)
      assert not any(x.preStart for x in evs[-20:]), mode
    assert p.recording.diskErrors == 0
    det = [s for s in p.streams if s.kind == "detections"]
    assert all(s.total.p99Ns < 20_000_000 for s in det), (mode, [s.total.p99Ns for s in det])
    b.close()


def test_grant_returns_recording_restarts_at_a_keyframe_and_the_files_decode(make_bench):
  b, d0 = _recording_bench(make_bench)
  b.start()
  b.wait_active("PA")
  b.wait_for(lambda: _video_bytes(d0) > 0, 15, "video")
  time.sleep(2.0)
  b.grant.pause()
  time.sleep(12.0)                                                  # the grant is older than 10 s: files closed, units dropped
  frozen = {f.name: f.stat().st_size for f in d0.glob("pod_*")}
  time.sleep(2.0)
  assert {f.name: f.stat().st_size for f in d0.glob("pod_*")} == frozen
  assert b.pod_state("PA").recording.dropped > 0
  b.grant.resume()
  b.wait_for(lambda: any(f.stat().st_size > frozen.get(f.name, 0) for f in d0.glob("pod_*")), 10, "video after the grant returned")
  time.sleep(3.0)
  b.daemon.stop()
  time.sleep(0.3)
  for f in d0.glob("pod_*"):
    assert f.stat().st_size > frozen[f.name], f.name                # both cameras came back
  restarts = check_files_decodable(b, lambda x: d0 / f"pod_l{'f' if x.cam == 0 else 'r'}.hevc")
  assert restarts >= 2                                              # one per camera: the gap shows in the units and the first unit after it is a keyframe
