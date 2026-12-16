"""The test truth (Truth in test_podlinkd_util.py): mapping RAW to BOOTTIME with the fake pod's (RAW, BOOTTIME) pairs."""
from openpilot.starpilot.sidepod.tests.test_podlinkd_util import Truth


def _truth_file(tmp_path, n_pairs, ppm, step_ns=20_000_000):
  """A truth file with pairs every 20 ms whose boot - raw offset starts at 5 s and grows at ppm."""
  lines = ["1000000000 3600000000000 0.000000"]
  for k in range(n_pairs):
    raw = 1_000_000_000 + k * step_ns
    lines.append(f"B {raw} {raw + 5_000_000_000 + round(ppm * 1e-6 * k * step_ns)}")
  p = tmp_path / "truth0.txt"
  p.write_text("\n".join(lines) + "\n")
  return Truth(p)


def test_raw_to_boot_interpolates_and_extrapolates_with_the_slope_of_the_last_second(tmp_path):
  ppm = 22.0
  tr = _truth_file(tmp_path, 200, ppm)                       # 4 s of pairs
  raw0, last = 1_000_000_000, 1_000_000_000 + 199 * 20_000_000
  want = lambda t: t + 5_000_000_000 + round(ppm * 1e-6 * (t - raw0))
  mid = raw0 + 1_234_567_890
  assert abs(tr.raw_to_boot(mid) - want(mid)) <= 2                       # between two pairs: linear, exact for a constant rate
  for ahead in (5_000_000, 20_000_000, 220_000_000):                     # up to ~ the 200 ms the old podbench refresh left
    t = last + ahead
    assert abs(tr.raw_to_boot(t) - want(t)) <= 5, (ahead, tr.raw_to_boot(t) - want(t))   # holding the last offset flat would be ppm x ahead = 4.8 us at 220 ms
  assert tr.raw_to_boot(raw0 - 10_000_000) == raw0 - 10_000_000 + 5_000_000_000       # before the first pair: its offset
  t = last + 220_000_000
  assert abs((t + 5_000_000_000 + round(ppm * 1e-6 * (last - raw0))) - tr.raw_to_boot(t)) > 4000   # the flat answer would have been wrong by microseconds: the test can tell
  one = _truth_file(tmp_path, 1, ppm)                                     # a single pair: no slope, its offset
  assert one.raw_to_boot(raw0 + 10_000_000) == raw0 + 10_000_000 + 5_000_000_000
