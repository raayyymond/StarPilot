"""The test truth (Truth in test_podlinkd_util.py): mapping RAW to BOOTTIME with the fake pod's (RAW, BOOTTIME) pairs."""
import os
import subprocess
import time

import pytest

from openpilot.starpilot.sidepod.tests.test_podlinkd_util import (Truth, PAIR_CEILING_NS, check_pair_stats, extrap_tolerance, fakepod_bin,  # noqa: F401
                                                                   interp_tolerance)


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


def test_tolerance_formulas_hand_computed(tmp_path):
  """The same numbers as rawboot_tolerance_formulas_hand_computed in link/tests/test_clock.cpp (C++ and Python must agree)."""
  assert interp_tolerance(600, 1000) == 500 and interp_tolerance(1000, 600) == 500          # max(w0, w1) / 2
  assert extrap_tolerance(800, 400, 5e7, 1e9) == 430                                        # 800/2 + 5e7 * 1200 / (2e9)
  assert extrap_tolerance(800, 400, 1e8, 2e8) == 700                                        # D = 200 ms is the shortest span that gives a slope
  assert extrap_tolerance(800, 400, 1e8, 1.99e8) == 400                                     # below 200 ms: flat
  # and through a file: pair widths 500 + k ns, 20 ms apart, 200 pairs
  w = lambda k: 500 + k
  tr = _truth_file(tmp_path, 200, 22.0, width=w)
  raw0 = 1_000_000_000
  assert tr.tol_raw_to_boot(raw0 + 20_000_000 * 10 + 5_000_000) == max(w(10), w(11)) / 2
  assert tr.tol_raw_to_boot(raw0 - 1_000_000) == w(0) / 2                                  # before the first pair
  last = raw0 + 199 * 20_000_000
  j = next(k for k in range(200) if raw0 + k * 20_000_000 >= last - 1_000_000_000)
  big_d = last - (raw0 + j * 20_000_000)
  assert tr.tol_raw_to_boot(last + 50_000_000) == pytest.approx(w(199) / 2 + 50_000_000 * (w(199) + w(j)) / (2 * big_d))
  one = _truth_file(tmp_path, 1, 22.0, width=lambda k: 777)
  assert one.tol_raw_to_boot(raw0 + 10_000_000) == 777 / 2                                 # a single pair: flat
  short = _truth_file(tmp_path, 8, 22.0, width=lambda k: 800)                              # 8 pairs span 140 ms < 200 ms: no slope, flat
  assert short.tol_raw_to_boot(raw0 + 8 * 20_000_000) == 400
  assert short.raw_to_boot(raw0 + 300_000_000) == raw0 + 300_000_000 + round(short._parsed()[5][-1])


def test_a_pair_wider_than_the_ceiling_is_refused_not_used(tmp_path):
  tr = _truth_file(tmp_path, 10, 0.0, width=lambda k: 5001 if k == 4 else 600)
  with pytest.raises(ValueError, match="ceiling"):
    tr.raw_to_boot(1_000_000_000 + 30_000_000)
  ok = _truth_file(tmp_path, 10, 0.0, width=lambda k: 5000)                                # exactly at the ceiling is fine
  assert ok.tol_raw_to_boot(1_000_000_000 + 30_000_000) == 2500


def test_pair_stats_check_fails_loudly():
  check_pair_stats(100, 5)                                                                 # 4.8 % skipped: fine
  with pytest.raises(AssertionError, match="more than 5 %"):
    check_pair_stats(100, 6)
  with pytest.raises(AssertionError, match="no .*pairs"):
    check_pair_stats(0, 50)


def _fakepod_pairs(fakepod_bin, tmp_path, inflate):
  env = dict(os.environ)
  env.pop("FAKEPOD_INFLATE_BRACKET_NS", None)
  if inflate:
    env["FAKEPOD_INFLATE_BRACKET_NS"] = inflate
  tf = tmp_path / "t.txt"
  proc = subprocess.Popen([fakepod_bin, "--socket", str(tmp_path / "s"), "--truth-file", str(tf)], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                          stderr=subprocess.STDOUT, text=True, env=env)
  time.sleep(2.0)
  out, _ = proc.communicate("pairstats\nquit\n", timeout=20)
  kv = dict(x.split("=") for x in next(ln for ln in out.splitlines() if ln.startswith("PAIRSTATS")).split()[1:])
  return int(kv["written"]), int(kv["skipped"]), tf


def test_emulated_device_brackets_are_usable_and_above_the_ceiling_fail_loudly(fakepod_bin, tmp_path):
  # the comma 4 (520 ns minimum, ~1 us median): pairs are written, widths honest, at most 5 % skipped
  (tmp_path / "a").mkdir()
  written, skipped, tf = _fakepod_pairs(fakepod_bin, tmp_path / "a", "520,2000")
  check_pair_stats(written, skipped)
  widths = [int(ln.split()[3]) for ln in tf.read_text().splitlines() if ln.startswith("P ")]
  assert widths and min(widths) >= 520 and max(widths) <= PAIR_CEILING_NS
  assert Truth(tf).raw_to_boot(int(next(ln for ln in tf.read_text().splitlines() if ln.startswith("P ")).split()[1])) > 0
  # a clock source slower than the ceiling: no pair can be written; the check says so, it does not skip silently
  (tmp_path / "b").mkdir()
  written, skipped, tf = _fakepod_pairs(fakepod_bin, tmp_path / "b", "6000,9000")
  assert written == 0 and skipped > 0
  with pytest.raises(AssertionError, match="no .*pairs"):
    check_pair_stats(written, skipped)


def test_a_slow_clock_source_gives_pairs_that_are_usable_with_their_widths(tmp_path):
  """The comma 4 reads its clocks in 520-2000 ns brackets. The truth must still be there, and the tolerance must cover the width."""
  tr = _truth_file(tmp_path, 100, 22.0, width=lambda k: 520 + (k * 37) % 1500)
  t = 1_000_000_000 + 33_333_333
  assert tr.raw_to_boot(t) > t                       # a pair exists (the 500 ns gate wrote none: "no (RAW, BOOTTIME) pairs")
  assert 260 <= tr.tol_raw_to_boot(t) <= 1010                 # max(w0, w1) / 2 of two widths in 520..2019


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
