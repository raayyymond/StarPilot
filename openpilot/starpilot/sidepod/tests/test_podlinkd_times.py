"""podlinkd's conversion context (Times, podlinkd/times.h), compiled alone against the vendored link core.

The rule under test (design 5.3 "Conversion"): a message converts ALL its pod stamps with a valid bound, or none; timesConverted
is true exactly when syncBoundNs is a number; the receive time published as rxNs is invalid (UINT64_MAX), not 0, when the BOOTTIME
map does not reach it.
"""
import subprocess

from openpilot.common.basedir import BASEDIR
from openpilot.starpilot.sidepod.tests.cxx import cxx_command
from pathlib import Path

PODLINKD_DIR = Path(BASEDIR) / "openpilot" / "starpilot" / "sidepod" / "podlinkd"

SOURCE = r'''
#include <stdio.h>
#include <time.h>
#include <unistd.h>
#include "TIMES_H"

using namespace podlinkd;
static int64_t raw_now() { timespec ts; clock_gettime(CLOCK_MONOTONIC_RAW, &ts); return int64_t(ts.tv_sec) * 1000000000 + ts.tv_nsec; }
static const int64_t kUs = 1000, kMs = 1000000, kSec = 1000000000, kTheta = 5 * kSec + 123456;

int main() {
    pl::BootMap map;
    const int64_t t0 = raw_now();
    while (raw_now() - t0 < 300 * kMs) { map.sample(); usleep(1000); }
    const int64_t now = raw_now();
    // a good link up to 250 ms ago: theta constant, 150 us each way, an exchange every 20 ms for 12 s
    pl::SyncEstimator est;
    for (int64_t t1 = now - 12 * kSec - 250 * kMs; t1 < now - 250 * kMs; t1 += 20 * kMs) {
        est.add_sync(t1, t1 + 150 * kUs + kTheta, t1 + 170 * kUs + kTheta, t1 + 320 * kUs);
        est.tick(t1 + 320 * kUs);
    }
    Times tm;
    tm.est = est.estimate(now - 200 * kMs);
    tm.ok = tm.est.valid;
    tm.t_rx = now - 150 * kMs;
    tm.map = &map;
    printf("valid valid %d\n", tm.ok);
    int64_t pod[4], boot[4];
    const int64_t good = now - 100 * kMs + kTheta;
    pod[0] = good; pod[1] = good - 30 * kMs; pod[2] = good - 60 * kMs;
    const bool ok3 = tm.convert_all(pod, 3, boot);
    printf("good ok %d bound %llu\n", ok3, (unsigned long long)tm.bound());
    { int64_t eb = 0, ee = 0; map.convert(now - 100 * kMs, &eb, &ee);
      printf("good_err sof_err_ns %lld\n", (long long)(boot[0] - eb)); }
    // one stamp 70 s old (beyond what the estimate can convert): the whole message goes unconverted, in either position
    pod[3] = good - 70 * kSec;
    const bool old_last = tm.convert_all(pod, 4, boot);
    printf("old_last ok %d bound %llu\n", old_last, (unsigned long long)tm.bound());
    int64_t pod2[4] = {good - 70 * kSec, good, good - 30 * kMs, good - 60 * kMs};
    const bool old_first = tm.convert_all(pod2, 4, boot);
    printf("old_first ok %d bound %llu\n", old_first, (unsigned long long)tm.bound());
    // a later good message converts again: the failure of one does not stick
    const bool again = tm.convert_all(pod, 3, boot);
    printf("again ok %d bound_is_number %d\n", again, tm.bound() != UINT64_MAX);
    // no valid estimate
    Times inv = tm;
    inv.ok = false;
    { const bool r = inv.convert_all(pod, 3, boot); printf("invalid ok %d bound %llu\n", r, (unsigned long long)inv.bound()); }
    // an estimate that has not heard of the pod for a minute and a half is not usable for a stamp that far back
    pl::SyncEstimator est_empty;
    Times none;
    none.est = est_empty.estimate(now);
    none.ok = none.est.valid;
    none.t_rx = now;
    none.map = &map;
    { const bool r = none.convert_all(pod, 3, boot); printf("empty ok %d bound %llu\n", r, (unsigned long long)none.bound()); }
    // the receive time: reachable -> a BOOTTIME number; a receive time 30 s back is beyond the 4 s of the map -> invalid, not 0
    printf("rx_reach rx_reach %d\n", tm.rx_boot_ns() != UINT64_MAX && tm.rx_boot_ns() != 0);
    Times far = tm;
    far.t_rx = now - 30 * kSec;
    printf("rx_far_is_invalid rx_far_is_invalid %d is_zero %d\n", far.rx_boot_ns() == UINT64_MAX, far.rx_boot_ns() == 0);
    // a message whose receive time is outside the map is not converted either
    { const bool r = far.convert_all(pod, 3, boot); printf("far ok %d bound %llu\n", r, (unsigned long long)far.bound()); }
    Times nomap = tm;
    nomap.map = nullptr;
    { const bool r = nomap.convert_all(pod, 3, boot); printf("nomap ok %d rx %llu\n", r, (unsigned long long)nomap.rx_boot_ns()); }
    return 0;
}
'''


def _run(tmp_path):
  src = tmp_path / "times_check.cpp"
  src.write_text(SOURCE.replace("TIMES_H", str(PODLINKD_DIR / "times.h")))
  exe = tmp_path / "times_check"
  cxx = cxx_command()
  assert cxx, "no C++ compiler (CXX, c++, g++, clang++)"
  r = subprocess.run([*cxx, "-std=c++17", "-O1", "-pthread", "-o", str(exe), str(src)], capture_output=True, text=True)
  assert r.returncode == 0, r.stderr[-4000:]
  r = subprocess.run([str(exe)], capture_output=True, text=True, timeout=60)
  assert r.returncode == 0, r.stderr
  out = {}
  for line in r.stdout.splitlines():
    k, *rest = line.split()
    out[k] = dict(zip(rest[0::2], rest[1::2], strict=False))
  return out


def test_message_converts_all_stamps_with_a_valid_bound_or_none(tmp_path):
  o = _run(tmp_path)
  u64 = 2**64 - 1
  assert o["valid"]["valid"] == "1"
  assert o["good"]["ok"] == "1" and int(o["good"]["bound"]) not in (0, u64)
  assert abs(int(o["good_err"]["sof_err_ns"])) < 2_000_000                       # converted to the right BOOTTIME instant (loose: a real clock)
  # a stamp the estimate cannot convert takes the whole message with it, wherever it sits in the message
  for case in ("old_last", "old_first", "invalid", "empty", "far", "nomap"):
    assert o[case]["ok"] == "0", case
  for case in ("old_last", "old_first", "invalid", "empty", "far"):
    assert int(o[case]["bound"]) == u64, case                                 # never a converted message with an invalid bound
  assert o["again"]["ok"] == "1" and o["again"]["bound_is_number"] == "1"


def test_receive_time_the_map_does_not_reach_is_invalid_not_zero(tmp_path):
  o = _run(tmp_path)
  assert o["rx_reach"]["rx_reach"] == "1"
  assert o["rx_far_is_invalid"]["rx_far_is_invalid"] == "1" and o["rx_far_is_invalid"]["is_zero"] == "0"
  assert int(o["nomap"]["rx"]) == 2**64 - 1
