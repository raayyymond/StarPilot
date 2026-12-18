"""Stop-fast item C1: the preference is polled every 100 ms."""
# ruff: noqa: C408
import time

from openpilot.starpilot.sidepod.tests.test_podlinkd_basic import configs
from openpilot.starpilot.sidepod.tests.test_podlinkd_util import make_bench, podlinkd_bin, fakepod_bin, prefs_doc, host_boot_minus_raw_ppb  # noqa: F401

MS = 1_000_000


def test_preference_write_reaches_the_pod_within_250_ms(make_bench):
  """C1: the preference is polled every 100 ms (was 500 ms), so a write is at the pod about 100-150 ms later at the most."""
  b = make_bench()
  pod = b.add_pod("PA")
  b.set_prefs(prefs_doc({"PA": "left"}, mode="active"))
  b.set_onroad(True, "route0")
  b.start()
  b.wait_active("PA")
  b.settle(1.0)
  delays = []
  for i in range(6):
    want_active = bool(i % 2)
    n_cfg = len([c for c in configs(pod) if c["status"] == 0])
    t_w = time.monotonic_ns()
    b.set_prefs(prefs_doc({"PA": "left"}, mode="active", enabled=want_active))
    t0 = time.monotonic()
    t_cfg = None
    while time.monotonic() - t0 < 5:
      ok = [c for c in configs(pod) if c["status"] == 0]
      if len(ok) > n_cfg and ok[-1]["mode"] == int(want_active):
        t_cfg = time.monotonic_ns()
        break
      time.sleep(0.001)
    assert t_cfg is not None
    delays.append((t_cfg - t_w) / MS)
    b.settle(1.2)
  assert max(delays) < 250, f"preference write to config at the pod (ms): {delays}"
