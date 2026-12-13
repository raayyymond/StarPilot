"""podlinkd soak: two pods at design rates with the max video preset; idle run on the USB transport with no device."""
import os
import subprocess
import time

from openpilot.starpilot.sidepod.tests.test_podlinkd_util import make_bench, podlinkd_bin, fakepod_bin, prefs_doc, POD_MARKER  # noqa: F401

SOAK_S = float(os.environ.get("PODLINKD_SOAK_S", "120"))


def test_two_pod_soak_at_max_video(make_bench):
  b = make_bench()
  b.add_pod("PA", offset_ns=10**12, drift_ppm=30.0, delay_us=200, down_delay_us=200, jitter_us=60)
  b.add_pod("PB", offset_ns=2 * 10**12, drift_ppm=-30.0, delay_us=300, down_delay_us=300, jitter_us=80)
  b.set_prefs(prefs_doc({"PA": "left", "PB": "right"}, video="max"))
  b.daemon_args = ["--record-dir", str(b.dir / "rec")]
  b.start()
  b.wait_locked("PA")
  b.wait_locked("PB")
  b.wait_active("PA")
  b.wait_active("PB")
  time.sleep(10.0)                                             # allocations settle
  rss0, cpu0, t0 = b.daemon.rss_kb(), b.daemon.cpu_seconds(), time.monotonic()
  c0 = {s: b.collector.count(s) for s in ("podFrame", "podDetections", "podLanes", "podImu", "podEncodeIdx")}
  l0 = {s: b.pod_state(s).loss for s in ("PA", "PB")}
  base = {s: (l.missingDetections, l.missingLanes, l.rtSeqGaps, l.crcErrors, l.writerDropped, l.auSeqGaps) for s, l in l0.items()}
  time.sleep(SOAK_S)
  dt = time.monotonic() - t0
  rss1, cpu1 = b.daemon.rss_kb(), b.daemon.cpu_seconds()
  assert b.daemon.alive()
  rate = {s: (b.collector.count(s) - c) / dt for s, c in c0.items()}
  loss = {}
  for s in ("PA", "PB"):
    l = b.pod_state(s).loss
    now = (l.missingDetections, l.missingLanes, l.rtSeqGaps, l.crcErrors, l.writerDropped, l.auSeqGaps)
    loss[s] = tuple(a - c for a, c in zip(now, base[s], strict=True))
    assert b.pod_state(s).state == "active" and b.pod_state(s).sync.state == "locked"
  cpu_pct = 100.0 * (cpu1 - cpu0) / dt
  print(f"\nSOAK {dt:.0f}s samples={ {k: b.collector.count(k) - c0[k] for k in c0} } rates={ {k: round(v, 1) for k, v in rate.items()} } "
        f"rss_kb {rss0}->{rss1} (+{rss1 - rss0}) cpu={cpu_pct:.1f}% of one core loss(missDet,missLane,rtGap,crc,writerDrop,auGap)={loss}")
  assert rate["podFrame"] > 70 and rate["podDetections"] > 70 and rate["podLanes"] > 70
  assert rate["podEncodeIdx"] > 70 and rate["podImu"] > 60
  assert rss1 - rss0 < max(2048, 0.02 * rss0), (rss0, rss1)       # no growth on the receive path
  for s, v in loss.items():
    assert v[0] == 0 and v[1] == 0 and v[2] == 0 and v[3] == 0, (s, v)    # no ML message dropped
  assert cpu_pct < 60.0, cpu_pct


def test_usb_transport_with_no_device_idles_quietly(tmp_path, podlinkd_bin, make_bench):
  b = make_bench()
  b.set_prefs(prefs_doc({"PA": "left"}, video="off"))
  b.daemon_args = []
  b.daemon.proc = subprocess.Popen([podlinkd_bin, "--transport", "usb", "--log-root", str(b.logroot)],
                                   stdout=subprocess.PIPE, stderr=subprocess.STDOUT, env=dict(os.environ, **POD_MARKER))
  try:
    time.sleep(4.0)
    assert b.daemon.proc.poll() is None
    rss0 = b.daemon.rss_kb()
    time.sleep(4.0)
    assert b.daemon.proc.poll() is None and b.daemon.rss_kb() - rss0 < 512
    st = b.state()
    assert st is not None and all(not p.connected for p in st.pods)
  finally:
    b.daemon.proc.terminate()
    b.daemon.proc.wait(10)
