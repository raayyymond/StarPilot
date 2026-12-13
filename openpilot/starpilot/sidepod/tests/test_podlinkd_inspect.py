"""End to end: a simulated two-pod run through podlinkd, written as a route (what loggerd does), read by podinspect."""
import json
import os
import shutil
import subprocess
import sys
import time

import zstandard as zstd

from openpilot.starpilot.sidepod.tests.test_podlinkd_util import make_bench, podlinkd_bin, fakepod_bin, prefs_doc, seg_dir, POD_MARKER  # noqa: F401

ROUTE = "2026-12-12--14-00-00"
HOUR_NS = 3600 * 10**9


# exit code 1 means the route has warnings (messages published before the first lock are unconverted by design)
def _inspect(cmd, root):
  r = subprocess.run([sys.executable, "-m", "openpilot.starpilot.sidepod.podinspect", cmd, ROUTE, "--root", str(root), "--json"],
                     capture_output=True, text=True, timeout=120, env=dict(os.environ, **POD_MARKER))   # the inspector is a pod entry point too
  return r.returncode, json.loads(r.stdout) if r.stdout.strip() else None, r.stderr


def test_podlinkd_route_is_read_by_the_inspector(make_bench, tmp_path):
  b = make_bench()
  b.add_pod("PA", offset_ns=HOUR_NS, drift_ppm=30.0, delay_us=200, down_delay_us=200, jitter_us=60)
  b.add_pod("PB", offset_ns=2 * HOUR_NS, drift_ppm=-30.0, delay_us=300, down_delay_us=300, jitter_us=80)
  b.set_prefs(prefs_doc({"PA": "left", "PB": "right"}, video="record"))
  b.set_onroad(True, ROUTE)
  d0 = seg_dir(b.logroot, ROUTE, 0)
  b.start()
  for s in ("PA", "PB"):
    b.wait_locked(s)
    b.wait_active(s)
  time.sleep(15.0)
  b.daemon.stop()
  items = sorted((x for lst in b.collector.raw.values() for x in lst), key=lambda x: x[0])
  (d0 / "rlog.zst").write_bytes(zstd.ZstdCompressor(level=3).compress(b"".join(m for _, m in items)))
  root = tmp_path / "root"
  shutil.copytree(d0, root / d0.name)

  rc, summary, err = _inspect("summary", root)
  assert rc in (0, 1) and summary is not None, err
  assert len(summary["pods"]) == 2 and {p["side"] for p in summary["pods"]} == {"left", "right"}
  for p in summary["pods"]:
    kinds = {(s["kind"], s["cam_index"]): s for s in p["streams"]}
    for k in ("frameMeta", "detections", "lanes", "video"):
      for cam in (0, 1):
        assert kinds[(k, cam)]["count"] > 200 and 19.0 < kinds[(k, cam)]["rate_hz"] < 21.0, (k, cam, kinds[(k, cam)])
    assert p["loss_online"]["crcErrors"] == 0 and p["loss_online"]["rtSeqGaps"] == 0
    assert p["state_share"]["active"] > 0.8
  rc, streams, err = _inspect("streams", root)
  assert rc in (0, 1) and len(streams["streams"]) >= 16, err
  rc, sync, err = _inspect("sync", root)
  assert rc in (0, 1) and len(sync["pods"]) == 2, err
  for p in sync["pods"]:
    rf = p["refit"]
    assert rf["bins"] > 10 and rf["sessions"], p["serial"]          # the offline fit ran on the published sync.bins
