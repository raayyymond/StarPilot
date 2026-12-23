"""podlinkd fixes of the outside review: strict preferences (shared corpus), link budget over connected pods, per-message sync
bound and the unconverted convention, recording (route+segment locks, partial writes, disk-error back-off) and the new
status fields of podLinkState."""
# ruff: noqa: C408
import json
import os
from pathlib import Path
import stat
import subprocess
import sys
import time

import pytest

from openpilot.starpilot.sidepod.tests.test_podlinkd_basic import last_ok
from openpilot.starpilot.sidepod.tests.test_podlinkd_util import make_bench, podlinkd_bin, fakepod_bin, prefs_doc, conversion_errors, seg_dir, step_timeline, held_messages, audit_video_units, TF_CLOCK_MODEL_VIOLATED, POD_MARKER  # noqa: F401

CORPUS = json.loads((Path(__file__).parent / "prefs_corpus.json").read_text())
U64_MAX = 2**64 - 1
HOUR_NS = 3600 * 10**9


# ---------------------------------------------------------------- preferences: the same corpus as test_preferences.py
@pytest.mark.parametrize("case", CORPUS, ids=[c["name"] for c in CORPUS])
def test_daemon_parser_agrees_with_the_corpus(case, podlinkd_bin, tmp_path):
  f = tmp_path / "doc.json"
  f.write_bytes(case["doc"].encode(case.get("encoding", "utf-8")))
  r = subprocess.run([podlinkd_bin, "--check-prefs", str(f)], capture_output=True, text=True, timeout=20,
                     env=dict(os.environ, **POD_MARKER))
  assert r.stdout.strip() == ("valid" if case["valid"] else "invalid"), (case["name"], r.stdout, r.stderr)


# ---------------------------------------------------------------- link budget
def test_link_budget_is_divided_among_connected_assigned_pods(make_bench):
  b = make_bench()
  pa = b.add_pod("PA")                                       # PB is listed but not connected: PA gets the whole budget
  b.set_prefs(prefs_doc({"PA": "left", "PB": "right"}, video="max", codec="h264", budget=20000))
  b.start()
  try:
    b.wait_for(lambda: (last_ok(pa) or {}).get("mode") == 1, 15, "ACTIVE")
  except AssertionError:
    print("DBG pod", pa.out[-15:], "DBG daemon", (b.dir / "daemon.log").read_text()[-1500:])
    raise
  assert last_ok(pa)["kbps0"] == 9000                        # (20000 - 2000) / (2 * 1)


def test_budget_too_small_for_the_encoder_minimum_gives_no_video(make_bench):
  b = make_bench()
  pa, pb = b.add_pod("PA"), b.add_pod("PB")
  b.set_prefs(prefs_doc({"PA": "left", "PB": "right"}, video="max", budget=5000))   # (5000 - 4000) / 4 = 250: the minimum
  b.start()
  for p in (pa, pb):
    b.wait_for(lambda p=p: (last_ok(p) or {}).get("mode") == 1, 15, "ACTIVE")
  # PA was ACTIVE alone first (share 1500); its re-division to 250 follows PB's connection by a service tick plus a round trip, so wait for it
  b.wait_for(lambda: all((last_ok(p) or {}).get("kbps0") == 250 for p in (pa, pb)), 15, "both 250")
  b.set_prefs(prefs_doc({"PA": "left", "PB": "right"}, video="max", budget=4800))   # 200 < the minimum: no video, ML and IMU only
  b.wait_for(lambda: all((last_ok(p) or {}).get("streams") == 4 | 8 | 16 for p in (pa, pb)), 15, "no video")


# ---------------------------------------------------------------- bound per message and the unconverted convention
def _all_stamped(b, start=0):
  for svc in ("podFrame", "podDetections", "podLanes", "podImu"):
    for _, e in b.collector.events(svc, start):
      yield svc, getattr(e, svc)


def test_every_message_obeys_the_unconverted_convention_and_the_bound_covers_old_stamps(make_bench):
  b = make_bench()
  pod = b.add_pod("PA", offset_ns=HOUR_NS, delay_us=150, down_delay_us=150, jitter_us=40)
  b.set_prefs(prefs_doc({"PA": "left"}, video="off"))
  b.start()
  b.wait_locked("PA")
  time.sleep(6.0)
  n = 0
  for svc, m in _all_stamped(b):
    assert m.timesConverted == (m.syncBoundNs != U64_MAX), (svc, m.timesConverted, m.syncBoundNs)
    n += 1
  assert n > 100
  # the bound belongs to the oldest stamp of the message: every converted stamp, the oldest included, is inside it
  errs = conversion_errors(b, pod.truth, 0, "podFrame", ("sof", "isp", "tx"), 0)
  assert len(errs) > 100 and all(abs(e) <= bd for _, e, bd in errs)
  # a frame message is converted with the bound of its oldest stamp (sof) and that is far below the 5 ms tracker limit
  assert max(bd for _, _, bd in errs) < 5_000_000
  p = b.pod_state("PA")
  assert p.sync.boundNs < 5_000_000 and p.sync.boundNs != U64_MAX


@pytest.mark.parametrize("step_ns", [3_000_000, -3_000_000, 200_000, -200_000])
def test_a_clock_step_is_flagged_and_published_converted_outside_the_bound_only_in_the_blind_window(make_bench, step_ns):
  """A forward step shows in the first one-way message (u = t_tx - t_rx rises above the corridor): no message may be
  outside its bound. A backward step shows only in a SYNC response (d = t2 - t1 falls below the corridor), so messages
  converted in the up to ~one normal SYNC period after the step can be off by the step: that window is documented
  (POD_LINK_DESIGN 5.3) and bounded here at 150 ms. A step smaller than the corridor is not provable (see below)."""
  b = make_bench()
  pod = b.add_pod("PA", offset_ns=HOUR_NS, delay_us=100, down_delay_us=100, jitter_us=10)
  b.set_prefs(prefs_doc({"PA": "left"}, video="off"))
  b.start()
  b.wait_locked("PA")
  time.sleep(4.0)
  n0 = b.collector.count("podFrame")
  if abs(step_ns) >= 1_000_000:
    # Detected, then NOT converted at all while clockModelViolated is set (design 5.3: the estimate is invalid until 60 s after
    # the last violation; it used to relock within 0.2 s and publish wrong times). Forward: caught by the first message after
    # the step; backward: by the next SYNC response (<= 60 ms) or a t_tx regression, so the first unconverted message follows
    # within one SYNC period plus one frame period. Converted again 60 s after the violation, correct again.
    t_detect, t_resume, evs = step_timeline(b, pod, step_ns, n0)
    assert b.pod_state("PA").sync.stepCount >= 1
    assert t_detect is not None and t_detect < 0.25, t_detect
    assert t_resume is not None and 55.0 <= t_resume - t_detect <= 70.0, (t_detect, t_resume)
    held = held_messages(evs)                                                  # by position: one drained batch shares one receive time
    assert len(held) > 500 and all(not m.timesConverted and m.syncBoundNs == U64_MAX for m in held)
    assert all(m.timeFlags & TF_CLOCK_MODEL_VIOLATED for m in held)
    print(f"step {step_ns} ns: detected {t_detect * 1000:.0f} ms after the command, converted again after {t_resume:.1f} s")
  else:
    pod.cmd(f"step {step_ns}")
    time.sleep(6.0)
  errs = conversion_errors(b, pod.truth, 0, "podFrame", ("sof", "tx"), n0)
  assert errs
  bad = [x for x in errs if abs(x[1]) > x[2]]
  if abs(step_ns) < 1_000_000:
    # smaller than the corridor the data cannot show it (design 5.3, test_sync_bound a_step_smaller_than_the_corridor_is_not_provable):
    # the error stays within the step plus the bound until the old bins age out, which is all that can be promised
    assert all(abs(e) <= abs(step_ns) + bd for _, e, bd in errs)
  elif step_ns > 0:
    assert not bad, (step_ns, len(bad), len(errs), bad[:3])
  else:
    assert len(bad) <= 6, (len(bad), bad[:3])                      # at most the messages of one SYNC period
    t_step = pod.truth.raw_to_boot([ts for ts, d in pod.truth._load()[3] if d == step_ns][0])
    for _, e in b.collector.events("podFrame", n0):
      m = e.podFrame
      if m.timesConverted and abs(m.txNs - pod.truth.pod_to_comma(m.txPodNs)) > m.syncBoundNs + pod.truth.tol_pod_to_comma(m.txPodNs):
        assert pod.truth.pod_to_comma(m.txPodNs) - t_step < 150_000_000
  for svc, m in _all_stamped(b, n0):
    assert m.timesConverted == (m.syncBoundNs != U64_MAX)


# ---------------------------------------------------------------- new schema fields, filled
def test_status_fields_are_published(make_bench):
  b = make_bench()
  b.add_pod("PA")
  b.set_prefs(prefs_doc({"PA": "left"}, video="record"))
  b.start()
  b.wait_active("PA")
  b.wait_for(lambda: b.pod_state("PA").effectiveConfig.valid, 15, "effective config")
  p = b.pod_state("PA")
  ec = p.effectiveConfig
  assert ec.mode == 1 and ec.side == 1 and list(ec.videoKbps) == [4000, 4000] and ec.configSeq == p.appliedConfigSeq
  assert p.configStatus == 0 and p.configBadOffset == 0
  assert not p.protocolMismatch and p.daemonProtoVersion == p.protoVersion
  assert not p.recording.active and p.recording.segment == -1       # not onroad: nothing recorded
  frames = [m for svc, m in _all_stamped(b) if svc == "podFrame"]
  assert frames and all(m.midExposureValid == (m.midExposureNs != 0) for m in frames)


def test_streams_without_latency_samples_are_published_as_absent(make_bench):
  b = make_bench()
  b.add_pod("PA")
  b.set_prefs(prefs_doc({"PA": "left"}, video="off"))               # no video: the video streams never carry a latency
  b.start()
  b.wait_active("PA")
  time.sleep(4.0)
  p = b.pod_state("PA")
  by = {(s.kind, s.cam): s for s in p.streams}
  for (kind, cam), s in by.items():
    if kind == "video":
      assert not s.totalValid and not s.linkValid and s.count == 0, (kind, cam)
    if kind == "frameMeta" and s.count > 20:
      assert s.totalValid and s.linkValid, (kind, cam)


def test_a_pod_of_another_protocol_is_flagged_and_left_alone(make_bench):
  b = make_bench()
  pa = b.add_pod("PA", proto_version=9)
  b.set_prefs(prefs_doc({"PA": "left"}, video="record"))
  b.start()
  b.wait_for(lambda: b.state() is not None and len(b.state().pods) > 0 and b.state().pods[0].connected, 15, "connected")
  b.wait_for(lambda: b.state().pods[0].protocolMismatch, 15, "protocol mismatch flag")
  assert b.state().pods[0].protoVersion == 9 and b.state().pods[0].daemonProtoVersion != 9
  time.sleep(1.5)
  assert last_ok(pa) is None                                        # never configured: update needed


# ---------------------------------------------------------------- recording
ROUTE_A = "2026-12-12--13-00-00"
ROUTE_B = "2026-12-12--14-00-00"


def _grows(path, seconds=1.5):
  a = path.stat().st_size if path.exists() else 0
  time.sleep(seconds)
  return (path.stat().st_size if path.exists() else 0) > a


def test_a_new_route_with_the_same_segment_number_gets_its_own_files_and_locks(make_bench):
  b = make_bench()
  b.add_pod("PA")
  b.set_prefs(prefs_doc({"PA": "left"}, video="record"))
  b.set_onroad(True, ROUTE_A)
  da = seg_dir(b.logroot, ROUTE_A, 0)
  b.start()
  b.wait_active("PA")
  time.sleep(2.5)
  fa = da / "pod_lf.hevc"
  assert fa.exists() and fa.stat().st_size > 0
  db = seg_dir(b.logroot, ROUTE_B, 0)                               # same segment number, another route
  b.set_onroad(True, ROUTE_B)
  b.wait_for(lambda: (db / "pod_lf.hevc").exists() and (db / "pod_lf.hevc").stat().st_size > 0, 15, "files in the new route")
  assert _grows(db / "pod_lf.hevc")
  size = fa.stat().st_size
  time.sleep(1.0)
  assert fa.stat().st_size == size                                  # the old route's file is closed
  fd = os.open(da, os.O_RDONLY)                                     # and its directory lock released: a deleter can take it
  try:
    import fcntl
    fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
  finally:
    os.close(fd)


def _limited_daemon(b, kib):
  """A podlinkd that may not write files larger than `kib` KiB (RLIMIT_FSIZE): writes come back short, then EFBIG."""
  real = b.podlinkd_bin
  wrapper = b.dir / "podlinkd_limited"
  wrapper.write_text(f"#!/bin/bash\nulimit -f {kib}\nexec {real} \"$@\"\n")
  wrapper.chmod(wrapper.stat().st_mode | stat.S_IEXEC)
  b.podlinkd_bin = str(wrapper)


def test_a_short_write_is_cut_back_marked_not_written_and_the_error_log_is_throttled(make_bench):
  b = make_bench()
  _limited_daemon(b, 2000)   # the fake keyframe is 937500 bytes, a delta unit 156250: about 7 units fit
  b.add_pod("PA")
  b.set_prefs(prefs_doc({"PA": "left"}, video="max"))
  b.set_onroad(True, ROUTE_A)
  d0 = seg_dir(b.logroot, ROUTE_A, 0)
  b.start()
  b.wait_active("PA")
  b.wait_for(lambda: b.pod_state("PA").recording.partialWrites > 0, 40, "a partial write")
  time.sleep(12.0)
  rec = b.pod_state("PA").recording
  assert rec.diskErrors >= 1 and rec.active and rec.segment == 0
  b.daemon.stop()
  time.sleep(0.3)
  # every byte of every file is covered by the index records marked written: no truncated unit stays at the end of a file
  evs = [e.podEncodeIdx for _, e in b.collector.events("podEncodeIdx")]
  per = {}
  for x in evs:
    if not x.written:
      continue
    f = d0 / f"pod_l{'f' if x.cam == 0 else 'r'}.hevc"
    data = f.read_bytes()
    assert x.fileOffset + x.length <= len(data)
    per.setdefault(f, []).append((x.fileOffset, x.length))
  assert per, (len(evs), [(x.written, x.length, x.flags) for x in evs[:6]], (b.dir / 'daemon.log').read_text()[-800:], [f.stat().st_size for f in d0.iterdir()])
  for f, runs in per.items():
    runs.sort()
    pos = 0
    for off, ln in runs:
      assert off == pos, (f, off, pos)                              # contiguous: nothing unaccounted between units
      pos = off + ln
    assert pos == f.stat().st_size, (f, pos, f.stat().st_size)      # and the file ends at the end of a good unit
  assert any(not x.written for x in evs)
  log = (b.dir / "daemon.log").read_text()
  errors = [ln for ln in log.splitlines() if "failed:" in ln and ("writing a unit" in ln or "opening the recording file" in ln)]
  assert 1 <= len(errors) <= 8, len(errors)                         # 4 cameras-worth at most, once per 30 s each, not once per keyframe


# ---------------------------------------------------------------- video unit ahead of its FRAME_META (design 5.7 follow-up)
def _encode_idx_after_settle(b, record_dir_arg, rt_late_ms, settle=1.0, run=4.0):
  b.daemon_args = ["--record-dir", str(record_dir_arg)]
  b.set_prefs(prefs_doc({"PA": "left"}, video="record"))
  b.start()
  b.wait_locked("PA")
  b.wait_active("PA")
  b.pods[0].cmd(f"rt-late {rt_late_ms}")
  time.sleep(settle)
  n0 = b.collector.count("podEncodeIdx")
  b.idx_n0 = n0
  time.sleep(run)
  return [e.podEncodeIdx for _, e in b.collector.events("podEncodeIdx", n0)], run


def _idle_host():
  """True when the 1-minute load average is under a quarter of the cores: the one thing a test can tell about the machine it runs on."""
  return os.getloadavg()[0] < 0.25 * (os.cpu_count() or 4)


def _check_units(b, rows, share_max, what, never_seen_max=None):
  """The contract of a unit that overtakes its metadata, whatever the load: (1) a time that is published as converted / valid is
  never outside its published bound (a wrong time with a valid flag is the one thing that must never happen); (2) a unit is
  unresolved (midExposureValid false, midExposureNs 0) only for a reason that is its own and visible: its estimate was not valid
  (not converted, flagged), or its FRAME_META had not arrived within the 30 ms hold (it arrived later, or never); (3) the share of
  unresolved units stays below share_max."""
  assert rows
  assert not [r for r in rows if r["wrong"]], [r for r in rows if r["wrong"]][:4]
  unres = [r for r in rows if not r["mid_valid"]]
  for r in unres:
    assert not r["converted"] or r["meta_late_ms"] is None or r["meta_late_ms"] >= 29.0, r   # metadata within the hold but not used: a defect
  for r in rows:
    if r["mid_valid"]:
      assert r["converted"], r
  assert len(unres) <= share_max * len(rows), (what, len(unres), len(rows), unres[:4])
  never_seen = [r for r in rows if r["meta_late_ms"] is None]
  print(f"MEAS {what}: unresolved {len(unres)} of {len(rows)} ({100 * len(unres) / len(rows):.2f} %), metadata never seen {len(never_seen)}")
  if never_seen_max is not None:
    assert len(never_seen) <= never_seen_max, (what, "units whose metadata was never seen", len(never_seen), never_seen[:4])
  return len(unres)


def test_video_unit_that_overtakes_its_metadata_is_indexed_with_the_mid_exposure(make_bench, tmp_path):
  # The fake pod holds each frame's FRAME_META / DET / LANE for 10 ms while the video unit goes at once: the bulk endpoint
  # delivers first. The index entry must still carry the mid-exposure (podlinkd holds the unit up to 30 ms for the metadata).
  # Measured on this 12-core host: idle 0 of 393 units unresolved; 12 busy processes 4 of 393 (hold 31 ms, metadata 32-56 ms
  # late: the fake pod's own thread was starved), 24 busy processes 10 of 373; never a wrong time (test below).
  b = make_bench()
  pod = b.add_pod("PA")
  idx, run = _encode_idx_after_settle(b, tmp_path / "rec", 10)
  assert len(idx) >= 30 * run * 0.8, len(idx)                               # 2 cameras x 20 Hz: nothing lost to the hold
  rows = audit_video_units(b, pod.truth, 0, b.idx_n0)
  # review rpl4 item 4: the untimed share is 2 % on an idle host (0.42 % overall, worst run 1.56 % measured at load 19), 5 % otherwise; every unit's
  # metadata is seen (0 never seen); the per-unit rule inside _check_units stays strict.
  _check_units(b, rows, 0.02 if _idle_host() else 0.05, "10 ms late, idle" if _idle_host() else "10 ms late, loaded host", never_seen_max=0)
  assert all(x.written for x in idx)


def test_video_units_under_cpu_load_are_never_published_with_a_wrong_time(make_bench, tmp_path):
  # Twice as many busy processes as cores: the fake pod and the daemon are starved. Units may miss their 30 ms hold and are then
  # published converted but unresolved (flagged), or unconverted (flagged); none may carry a time outside its bound.
  procs = [subprocess.Popen([sys.executable, "-c", "while True: pass"]) for _ in range(2 * (os.cpu_count() or 4))]
  try:
    b = make_bench()
    pod = b.add_pod("PA")
    idx, run = _encode_idx_after_settle(b, tmp_path / "rec", 10, run=8.0)
    rows = audit_video_units(b, pod.truth, 0, b.idx_n0)
    n_unres = _check_units(b, rows, 0.05, "loaded")                  # review rpl4 item 4: 5 % (was 15 %, which hid scheduler noise AND defects)
    print(f"loaded: {n_unres} of {len(rows)} units unresolved, max hold {max(r['hold_ms'] for r in rows):.0f} ms")
  finally:
    for p in procs:
      p.kill()
      p.wait()


def test_video_unit_whose_metadata_never_arrives_in_time_is_published_unresolved_after_the_wait_bound(make_bench, tmp_path):
  # Metadata 120 ms late: beyond the 30 ms wait bound the unit goes out anyway, midExposureValid false and midExposureNs 0
  # (what was always published when the metadata was unknown); every unit is still written and indexed, and none waited
  # longer than the bound plus scheduling.
  b = make_bench()
  b.add_pod("PA")
  idx, run = _encode_idx_after_settle(b, tmp_path / "rec", 120)
  assert len(idx) >= 30 * run * 0.8, len(idx)
  unresolved = [x for x in idx if not x.midExposureValid]
  assert len(unresolved) >= len(idx) * 0.9, (len(unresolved), len(idx))
  assert all(x.midExposureNs == 0 for x in unresolved)
  assert all(x.timesConverted and x.written for x in idx)
  waits = sorted(x.pubNs - x.rxNs for x in idx)
  # pubNs is taken by the writer thread AFTER the file write, so a wait is hold (30 ms) + writer queue + disk: a disk stall of another
  # process shows as a rare outlier (111 ms seen on the idle host, one unit in ~160), the hold itself as the bulk. A hold that waited
  # for the 120 ms metadata would move the whole distribution: the median and the 90th percentile pin it.
  # review rpl4 item 4: 90th percentile under 40 ms = 30 ms hold + 3 ms check interval + writer (measured p90 31.6 ms, p99 35.0 ms at load 19);
  # the maximum is a SANITY CHECK only (a disk stall of another process or a starved thread shows up there: 86.6 ms and 111 ms were seen).
  p90 = waits[int(len(waits) * 0.9)]
  print(f"MEAS 120 ms late: wait receive -> publish p50 {waits[len(waits) // 2] / 1e6:.1f} p90 {p90 / 1e6:.1f} p99 {waits[int(len(waits) * 0.99)] / 1e6:.1f} max {waits[-1] / 1e6:.1f} ms")
  assert p90 < 40_000_000, waits[-8:]
  assert waits[-1] < 250_000_000, waits[-5:]                               # sanity check only, not a bound of the design
  assert waits[len(waits) // 2] > 25_000_000                                # and they did wait: the bound is real


def test_video_units_held_when_the_session_ends_are_written_counted_and_unresolved(make_bench, tmp_path):
  # Metadata 120 ms late so units wait their 30 ms; the pod restarts (the session ends) while some are held. A held unit is
  # never lost silently: it is written and indexed with the metadata invalid, and the daemon logs how many it flushed.
  b = make_bench()
  pod = b.add_pod("PA")
  b.daemon_args = ["--record-dir", str(tmp_path / "rec")]
  b.set_prefs(prefs_doc({"PA": "left"}, video="record"))
  b.start()
  b.wait_locked("PA")
  b.wait_active("PA")
  pod.cmd("rt-late 120")
  time.sleep(1.0)
  flushed = 0
  for _ in range(14):
    sid = b.pod_state("PA").sessionId
    pod.cmd("restart")
    b.wait_for(lambda: b.pod_state("PA").sessionId != sid and b.pod_state("PA").sync.state == "locked", 30, "new session locked")
    flushed = sum(int(ln.split("session ended with ")[1].split()[0]) for ln in (b.dir / "daemon.log").read_text().splitlines()
                  if "session ended with " in ln and "held video unit" in ln)
    if flushed:
      break
    b.wait_active("PA")
    pod.cmd("rt-late 120")
    time.sleep(0.6)
  assert flushed >= 1, "no session ended with a held unit in 14 tries"
  idx = [e.podEncodeIdx for _, e in b.collector.events("podEncodeIdx")]
  assert idx
  assert any(not x.midExposureValid and x.midExposureNs == 0 for x in idx)


# ---------------------------------------------------------------- asymmetryUncalibrated keyed on a calibration record, not on the value
def _frame_flags(b, n0=0):
  return {e.podFrame.timeFlags for _, e in b.collector.events("podFrame", n0) if e.podFrame.timesConverted}


@pytest.mark.parametrize("calibrated,asym,expect_flag", [(False, 0, True), (False, 250_000, True), (True, 0, False), (True, 250_000, False)])
def test_asymmetry_uncalibrated_follows_the_calibration_record_not_the_value(make_bench, calibrated, asym, expect_flag):
  b = make_bench()
  b.add_pod("PA")
  doc = prefs_doc({"PA": "left"}, video="off", asym=asym)
  doc["asymmetryCalibrated"] = calibrated
  b.set_prefs(doc)
  b.start()
  b.wait_locked("PA")
  time.sleep(2.0)
  frames = [e.podFrame for _, e in b.collector.events("podFrame")]
  conv = [f for f in frames if f.timesConverted]
  # ALMOST ALL frames convert, not just one: a pod stamp the asymmetry allowance moves past the map's last reading is converted
  # (BootMap::convert ahead_ns); without that only ~1 % of frames converted (measured 0-2 % over 20 runs), so "any converted frame"
  # let the regression through half of the time. With the fix 112 of 112 converted in every run.
  assert frames and len(conv) >= 0.8 * len(frames), (len(conv), len(frames))
  flags = {f.timeFlags for f in conv}
  assert all(bool(f & 1) == expect_flag for f in flags), flags   # timeFlags bit 0 = asymmetryUncalibrated
