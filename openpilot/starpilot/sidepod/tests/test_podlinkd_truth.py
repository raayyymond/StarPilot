"""The test truth (Truth in test_podlinkd_util.py): mapping RAW to BOOTTIME with the fake pod's (RAW, BOOTTIME) pairs."""
import pytest

from openpilot.starpilot.sidepod.tests.test_podlinkd_util import Truth


def _truth_file(tmp_path, n_pairs, ppm, step_ns=20_000_000, width=lambda k: 600):
  """A truth file (format version 2) with pairs every 20 ms whose boot - raw offset starts at 5 s and grows at ppm; width(k) = bracket of pair k."""
  lines = ["1000000000 3600000000000 0.000000 v2"]
  for k in range(n_pairs):
    raw = 1_000_000_000 + k * step_ns
    lines.append(f"P {raw} {raw + 5_000_000_000 + round(ppm * 1e-6 * k * step_ns)} {width(k)}")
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


def test_tolerance_is_the_width_of_the_pairs_a_lookup_used(tmp_path):
  w = lambda k: 500 + k            # 500, 501, ... ns: every pair has its own width
  tr = _truth_file(tmp_path, 200, 22.0, width=w)
  raw0 = 1_000_000_000
  assert tr.tol_raw_to_boot(raw0 + 20_000_000 * 10 + 5_000_000) == w(10) + w(11)       # interpolation: both pairs
  assert tr.tol_raw_to_boot(raw0 - 1_000_000) == w(0)                                  # before the first pair
  last = raw0 + 199 * 20_000_000
  j = next(k for k in range(200) if raw0 + k * 20_000_000 >= last - 1_000_000_000)
  assert tr.tol_raw_to_boot(last + 50_000_000) == w(199) + w(j)                        # extrapolation: last pair + the one a second earlier
  one = _truth_file(tmp_path, 1, 22.0, width=lambda k: 777)
  assert one.tol_raw_to_boot(raw0 + 10_000_000) == 777


def test_a_slow_clock_source_gives_pairs_that_are_usable_with_their_widths(tmp_path):
  """The comma 4 reads its clocks in 520-2000 ns brackets. The truth must still be there, and the tolerance must cover the width."""
  tr = _truth_file(tmp_path, 100, 22.0, width=lambda k: 520 + (k * 37) % 1500)
  t = 1_000_000_000 + 33_333_333
  assert tr.raw_to_boot(t) > t                       # a pair exists (the 500 ns gate wrote none: "no (RAW, BOOTTIME) pairs")
  assert 1040 <= tr.tol_raw_to_boot(t) <= 4000


def test_an_old_format_truth_file_is_refused_loudly(tmp_path):
  p = tmp_path / "old.txt"
  p.write_text("1000000000 3600000000000 0.000000\nB 1000000000 6000000000\n")        # the 3-token header and "B" lines of the old fake pod
  with pytest.raises(ValueError, match="version 2"):
    Truth(p).raw_to_boot(1_000_000_000)
  p.write_text("1000000000 3600000000000 0.000000 v3\nP 1000000000 6000000000 400\n")
  with pytest.raises(ValueError, match="version 2"):
    Truth(p).raw_to_boot(1_000_000_000)
  p.write_text("1000000000 3600000000000 0.000000 v2\nB 1000000000 6000000000\n")
  with pytest.raises(ValueError, match="old-format"):
    Truth(p).raw_to_boot(1_000_000_000)


def test_the_old_reader_cannot_misread_a_version_2_file(tmp_path):
  """What the pre-pairgate Truth._parsed did with the header: unpack three tokens. A version 2 header has four, so it raises at once."""
  tr = _truth_file(tmp_path, 3, 0.0)
  lines = tr.path.read_text().splitlines()
  with pytest.raises(ValueError):
    origin, offset, drift = lines[0].split()
