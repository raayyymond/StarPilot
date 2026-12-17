"""A receive time (rxNs) of UINT64_MAX or 0 is "no value" everywhere the inspector reads one (one helper, analyze.rx_valid)."""
from openpilot.starpilot.sidepod.podinspect import analyze

UINT64_MAX = (1 << 64) - 1


def test_no_value_marker_is_no_value_everywhere_a_receive_time_is_read():
  assert not analyze.rx_valid(UINT64_MAX) and not analyze.rx_valid(0) and not analyze.rx_valid(None)
  assert analyze.rx_valid(123456789)
  s = analyze.Stream("frame", 0, 0, "left")
  row = {"sync": "locked"}
  for t, rx in ((1, 1_000_000), (2, UINT64_MAX), (3, 3_000_000), (4, 4_000_000)):
    s.seen(row, t, rx, t * 50_000_000, "frame")
  # the arrival differences: only between two valid receive times; the marker never makes a 1.8e19 ns "interval"
  assert list(s.rx_d) == [1_000_000.0] and len(s.sof_d) == 3
  assert max(s.rx_d) < 1e12
