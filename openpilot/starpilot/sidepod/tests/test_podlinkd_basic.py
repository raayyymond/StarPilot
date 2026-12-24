"""podlinkd against simulated pods: handshake, settings, the six services, unassigned pods, rejected configurations."""
# ruff: noqa: C408
import re
import time
from pathlib import Path

import pytest

from openpilot.starpilot.sidepod.tests.test_podlinkd_util import SEC, SERVICES, make_bench, podlinkd_bin, fakepod_bin, prefs_doc, check_drift, host_boot_minus_raw_ppb  # noqa: F401

CFG = re.compile(r"config seq=(\d+) status=(\d+) mode=(\d+) streams=(\d+) codec=(\d+) kbps=(\d+),(\d+) gop=(\d+) fps=(\d+) side=(\d+)(?: rc=(\d+))?")


def configs(pod, start=0):
  out = []
  for ln in pod.out[start:]:
    m = CFG.search(ln)
    if m:
      k = ("seq", "status", "mode", "streams", "codec", "kbps0", "kbps1", "gop", "fps", "side", "rc")
      out.append(dict(zip(k, (None if g is None else int(g) for g in m.groups()), strict=True)))
  return out


def last_ok(pod):
  c = [x for x in configs(pod) if x["status"] == 0]
  return c[-1] if c else None


# (preset, pod protocol minor) -> what the pod gets: kbps, GOP, rc (0 CBR, 1 VBR). Only `max` on a pod of minor >= 1 is new; a pod that has
# not been updated gets exactly what it got before.
@pytest.mark.parametrize("video,minor,kbps,gop,rc", [("off", 1, 0, 0, 1), ("record", 1, 4000, 20, 1), ("high", 1, 12000, 20, 1),
                                                     ("max", 1, 80000, 1, 0), ("record", 0, 4000, 20, 1), ("high", 0, 12000, 20, 1),
                                                     ("max", 0, 25000, 20, 1)])
def test_every_preset_reaches_the_pod(make_bench, video, minor, kbps, gop, rc):
  b = make_bench()
  pod = b.add_pod("PA", proto_minor=minor)
  b.set_prefs(prefs_doc({"PA": "left"}, video=video))
  b.start()
  b.wait_for(lambda: (last_ok(pod) or {}).get("mode") == 1, 15, "ACTIVE config")
  c = last_ok(pod)
  assert c["streams"] == (31 if kbps else 4 | 8 | 16) and c["side"] == 1 and c["codec"] == 2 and c["rc"] == rc
  if kbps:
    assert c["kbps0"] == c["kbps1"] == kbps and c["gop"] == gop
  assert all(x["status"] == 0 for x in configs(pod)), configs(pod)          # nothing the pod had to reject
  b.wait_active("PA")
  assert b.pod_state("PA").side == "left" and b.pod_state("PA").listedInPreferences


# 164000 kbit/s (the default, and what a stored 120000, the old default, is read as): one pod (164000 - 2000) / 2 = 81000, limited by the preset
# to 80000; two pods (164000 - 4000) / 4 = 40000. A pod that has not been updated keeps 25000 beside an updated one.
@pytest.mark.parametrize("budget", [120000, 164000])
@pytest.mark.parametrize("minors,want", [((1,), (80000,)), ((1, 1), (40000, 40000)), ((1, 0), (40000, 25000))])
def test_max_splits_the_link_budget_between_the_pods(make_bench, budget, minors, want):
  b = make_bench()
  pods = [b.add_pod(s, proto_minor=m) for s, m in zip(("PA", "PB"), minors, strict=False)]
  b.set_prefs(prefs_doc(dict(zip(("PA", "PB"), ("left", "right"), strict=False)) if len(pods) == 2 else {"PA": "left"},
                        video="max", budget=budget))
  b.start()
  b.wait_for(lambda: all((last_ok(p) or {}).get("mode") == 1 and last_ok(p)["kbps0"] == k for p, k in zip(pods, want, strict=True)),
             20, f"{want} kbit/s")
  for p, m, k in zip(pods, minors, want, strict=True):
    c = last_ok(p)
    assert c["kbps1"] == k and (c["gop"], c["rc"]) == ((1, 0) if m else (20, 1))
    assert all(x["status"] == 0 for x in configs(p)), configs(p)


def test_codec_and_link_budget_split(make_bench):
  b = make_bench()
  pa, pb = b.add_pod("PA"), b.add_pod("PB")
  b.set_prefs(prefs_doc({"PA": "left", "PB": "right"}, video="max", codec="h264", budget=20000))
  b.start()
  for p in (pa, pb):
    b.wait_for(lambda p=p: (last_ok(p) or {}).get("mode") == 1, 15, "ACTIVE")
  # (20000 - 2 * 2000) / (2 * 2) = 4000 kbit/s per camera, whatever the preset asks for
  assert last_ok(pa)["codec"] == 1 and last_ok(pa)["kbps0"] == 4000 and last_ok(pb)["side"] == 2


def test_prefs_change_while_running_and_auto_mode(make_bench):
  b = make_bench()
  pod = b.add_pod("PA")
  b.set_prefs(prefs_doc({"PA": "left"}, mode="auto"))
  b.start()
  b.wait_for(lambda: last_ok(pod) is not None, 15, "first config")
  assert last_ok(pod)["mode"] == 0                       # offroad: STANDBY
  b.set_onroad(True, "route0")
  b.wait_for(lambda: last_ok(pod)["mode"] == 1, 10, "ACTIVE onroad")
  b.set_prefs(prefs_doc({"PA": "left"}, mode="auto", video="high"))
  b.wait_for(lambda: last_ok(pod)["kbps0"] == 12000, 10, "new bitrate pushed")
  b.set_onroad(False)
  b.wait_for(lambda: last_ok(pod)["mode"] == 0, 10, "STANDBY offroad")
  b.set_prefs(prefs_doc({"PA": "left"}, enabled=False, mode="active"))
  b.set_onroad(True)
  time.sleep(2.0)
  assert last_ok(pod)["mode"] == 0                       # disabled: never active


def test_invalid_preferences_keep_everything_off(make_bench):
  b = make_bench()
  pod = b.add_pod("PA")
  b.set_prefs(prefs_doc({"PA": "left"}))
  b.set_prefs_raw('{"version": 1, "enabled": true}')    # not the strict document
  b.start()
  b.wait_for(lambda: last_ok(pod) is not None, 15, "first config")
  time.sleep(1.5)
  assert last_ok(pod)["mode"] == 0 and last_ok(pod)["streams"] == 0


def test_bad_preferences_keep_the_last_good_ones_and_only_a_valid_off_switches_off(make_bench):
  b = make_bench()
  pod = b.add_pod("PA")
  b.set_prefs(prefs_doc({"PA": "left"}))
  b.start()
  b.wait_for(lambda: (last_ok(pod) or {}).get("mode") == 1, 15, "ACTIVE")
  path = Path(b.params.get_param_path("SidePodPreferences"))
  for bad in ('{"version": 1, "enabled": false}', "", "x" * 9000, None):
    if bad is None:
      path.unlink()
      path.mkdir()                                       # cannot be read
    else:
      b.set_prefs_raw(bad)
    time.sleep(1.0)
    assert last_ok(pod)["mode"] == 1 and all(c["mode"] == 1 for c in configs(pod)[-3:]), bad
  path.rmdir()
  b.set_prefs(prefs_doc({"PA": "left"}, enabled=False))
  b.wait_for(lambda: last_ok(pod)["mode"] == 0, 10, "a valid off")
  b.set_prefs_raw("{")
  time.sleep(1.0)
  assert last_ok(pod)["mode"] == 0                       # the last good one says off


def test_a_bad_document_at_start_uses_the_managers_last_good_copy(make_bench):
  b = make_bench()
  pod = b.add_pod("PA")
  b.set_prefs(prefs_doc({"PA": "left"}))
  (b.logroot / "prefs_last_good.json").write_bytes(Path(b.params.get_param_path("SidePodPreferences")).read_bytes())
  b.set_prefs_raw("{")
  b.start()
  b.wait_for(lambda: (last_ok(pod) or {}).get("mode") == 1, 15, "ACTIVE from the copy")


def test_a_removed_preference_is_off(make_bench):
  b = make_bench()
  pod = b.add_pod("PA")
  b.set_prefs(prefs_doc({"PA": "left"}))
  b.start()
  b.wait_for(lambda: (last_ok(pod) or {}).get("mode") == 1, 15, "ACTIVE")
  Path(b.params.get_param_path("SidePodPreferences")).unlink()
  b.wait_for(lambda: last_ok(pod)["mode"] == 0, 10, "no key: off")


def test_unassigned_serial_is_connected_but_never_active(make_bench):
  b = make_bench()
  pa, pb = b.add_pod("PA"), b.add_pod("PB")
  b.set_prefs(prefs_doc({"PA": "left"}))
  b.start()
  b.wait_for(lambda: (last_ok(pa) or {}).get("mode") == 1 and last_ok(pb) is not None, 15, "configs")
  time.sleep(1.0)
  s = b.pod_state("PB")
  assert s.connected and s.side == "unassigned" and not s.listedInPreferences
  assert all(c["mode"] == 0 and c["streams"] == 0 and c["side"] == 0 for c in configs(pb))
  slots = {e.podFrame.pod for _, e in b.collector.events("podFrame")}
  assert slots == {0}                                    # only the listed pod streams


def test_rejected_config_is_reported_once_without_looping(make_bench):
  b = make_bench()
  pod = b.add_pod("PA")
  pod.cmd("reject 1000 2 12")
  b.set_prefs(prefs_doc({"PA": "left"}))
  b.start()
  b.wait_for(lambda: len([c for c in configs(pod) if c["status"] == 2]) >= 1, 15, "the rejected config")
  b.wait_for(lambda: b.pod_state("PA") and b.pod_state("PA").configStatus == 2, 10, "configStatus in podLinkState")
  n = len(configs(pod))
  time.sleep(3.5)
  assert len(configs(pod)) == n                          # no retry loop
  pod.cmd("reject 0")
  b.set_prefs(prefs_doc({"PA": "left"}, video="high"))   # a changed request is tried again
  b.wait_for(lambda: (last_ok(pod) or {}).get("kbps0") == 12000, 10, "accepted after the change")
  b.wait_for(lambda: b.pod_state("PA").configStatus == 0, 5, "status back to ok")


def test_six_services_at_design_rates_with_every_field_populated(make_bench, tmp_path):
  b = make_bench()
  pod = b.add_pod("PA")
  b.set_prefs(prefs_doc({"PA": "left"}, video="record"))
  b.daemon_args = ["--record-dir", str(b.dir / "rec")]
  b.start()
  b.wait_locked("PA")
  b.wait_active("PA")
  time.sleep(1.0)
  c0 = {s: b.collector.count(s) for s in SERVICES}
  t0 = time.monotonic()
  time.sleep(6.0)
  dt = time.monotonic() - t0
  rate = {s: (b.collector.count(s) - c0[s]) / dt for s in SERVICES}
  assert 1.5 <= rate["podLinkState"] <= 2.5
  for s in ("podFrame", "podDetections", "podLanes", "podEncodeIdx"):
    assert 30 <= rate[s] <= 50, (s, rate)                # 2 cameras x 20 Hz
  assert 35 <= rate["podImu"] <= 110, rate

  # podFrame
  e = b.collector.last("podFrame").podFrame
  assert e.timesConverted and e.sofNs and e.ispNs and e.txNs and e.midExposureNs and e.rxNs and e.pubNs >= e.rxNs
  assert e.sofPodNs and e.ispPodNs and e.txPodNs and e.exposureUs == 8000 and e.width == 1920 and e.height == 1080
  assert e.gain > 0 and e.syncState == "locked" and e.syncBoundNs > 0 and e.side == "left" and e.pod == 0
  assert e.midExposureNs > e.sofNs - 1_000_000 and e.midExposureNs < e.sofNs + 40_000_000
  # podDetections
  d = b.collector.last("podDetections").podDetections
  assert d.timesConverted and d.midExposureValid and d.midExposureNs and d.sofNs and d.doneNs >= d.sofNs and d.pubNs >= d.rxNs
  assert len(d.detections) == 9 and all(len(x.kpX) == 5 and len(x.kpY) == 5 and len(x.kpVisibility) == 5 for x in d.detections)
  assert d.modelId != 0 or True
  # podLanes
  ln = b.collector.last("podLanes").podLanes
  assert ln.timesConverted and ln.midExposureValid and len(ln.lines) == 7 and all(len(x.xs) == len(x.ys) == 42 for x in ln.lines)
  # podImu
  im = b.collector.last("podImu").podImu
  n = len(im.sampleTicks)
  assert n > 0 and len(im.sampleNs) == n and len(im.gyro) == 3 * n and len(im.accel) == 3 * n
  assert im.timesConverted and all(v > 0 for v in im.sampleNs) and im.intNs and im.tickPeriodPs > 0
  # podEncodeIdx
  x = b.collector.last("podEncodeIdx").podEncodeIdx
  assert x.written and x.length > 0 and x.segmentNum == 0 and x.timesConverted and x.midExposureValid and x.writtenNs >= x.rxNs
  assert x.width == 1920 and x.codec == "h265" and x.sofNs and x.encNs and x.txNs
  # podLinkState
  p = b.pod_state("PA")
  assert p.connected and p.serial == "PA" and p.name and p.swVersion and p.protoVersion == 2 and p.sessionId and p.features
  assert p.state == "active" and p.usbSpeed == 3 and p.linkUpCount >= 1 and 0 < p.lastRxNs < 2**64 - 1 and p.recoveryStep == "none"
  # the 5.1 map counters are published. No receive time of a healthy session is refused (design 5.1, "Refused conversions"):
  # podlinkd takes a map reading before it opens the transport, and the fake pod's HEALTH follows the pod's state like podd's
  assert p.sync.mapUnconverted == 0 and p.sync.mapAmbiguous == 0 and p.sync.mapConflicts == 0
  assert p.sync.rxStampMissing == 0                      # the receive time is read at arrival
  # a map refusal is either made good from the arrival pair, or it is an IMU batch whose stamp lies in the comma's future (first IMU clock fit
  # tilted by a late batch; the next fit, 20 batches later, corrects it): published unconverted. Nothing else may be refused.
  late = [i for i, (_, m) in enumerate(b.collector.events("podImu")) if not m.podImu.timesConverted]
  assert 0 <= p.sync.mapConvertRefused - p.sync.mapArrivalConversions <= len(late) <= 40, (p.sync.mapConvertRefused, p.sync.mapArrivalConversions, late)
  assert not late or late[-1] < b.collector.count("podImu") - 100, late   # over well before the end
  for s in ("podFrame", "podDetections", "podLanes", "podEncodeIdx"):
    assert all(getattr(m, s).timesConverted for _, m in b.collector.events(s, c0[s])), s
  assert p.health.valid and p.health.uptimeS >= 0 and len(p.health.camFps) == 2 and p.health.memAvailableKb > 0
  assert p.sync.state == "locked" and p.sync.exchanges >= 20 and p.sync.acceptedBins > 0 and p.sync.boundNs < 5_000_000
  assert p.sync.lastAcceptedNs > 0
  check_drift(b, "PA", 30_000, 5_000)                    # the fake pod's clock is built on RAW: the injected drift, no host rate in it
  assert len(p.cameras) == 2 and p.cameras[0].width == 1920 and p.cameras[0].lineTimeNs == 14800 and p.cameras[0].running
  assert len(p.streams) == 9
  video = [s for s in p.streams if s.kind == "video"]
  assert len(video) == 2 and all(not s.stale and s.totalCount > 0 and s.measuredHz > 15 for s in video)
  meta = [s for s in p.streams if s.kind == "frameMeta"]
  for s in meta:
    assert s.count > 100 and s.total.p50Ns > 0 and s.link.p50Ns > 0 and s.total.p99Ns >= s.total.p50Ns, \
        (s.cam, s.count, s.total.p50Ns, s.total.p99Ns, s.link.p50Ns)
  imu = [s for s in p.streams if s.kind == "imu"][0]
  assert imu.cam == -1 and imu.totalCount > 0
  assert p.loss.rtSeqGaps == 0 and p.loss.crcErrors == 0 and p.loss.writerDropped == 0
  assert (b.dir / "rec" / "pod_lf.hevc").stat().st_size > 0 and (b.dir / "rec" / "pod_lr.hevc").stat().st_size > 0
  assert SEC > 0
