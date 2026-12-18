// Comma-only tests of the link program's receive stamps: they need podlinkd/times.h, which the pod does not have. They were part of link/tests/test_rxstamp.cpp
// (a vendored, byte-identical file: MANIFEST.sha256); the shared file is the pod repository's copy again and these two tests, and the one check that
// used the same header inside a shared test, live here. Built and run with the rest of the link program's C++ tests by tools/sidepod_link_cpp.sh.
#include "../times.h"
#include "../../link/clock.hpp"
#include "../../link/tests/test.hpp"

using namespace pl;

namespace {

constexpr int64_t kMs = 1000000, kUs = 1000, kSec = 1000000000;

// RAW is a VirtualClock behind a gate: while  (virtual RAW time) has not passed, every reading advances the clock by
// 3 us (readings 3 us apart: every bracket is wider than the 2 us limit and is thrown out); afterwards by 100 ns.
//  > 0 instead counts a number of slow readings.
struct Kernel {
    VirtualClock v{100 * kSec};
    int64_t slow_until = 0;
    mutable int64_t slow_reads = 0;
    int64_t offs_boot = 9000 * kSec, offs_real = 1700000000 * kSec;
    struct Raw : Clock {
        Kernel& k;
        explicit Raw(Kernel& x) : k(x) {}
        int64_t now_ns() const override {
            const int64_t t = k.v.now_ns();
            if (t < k.slow_until || k.slow_reads > 0) { if (k.slow_reads > 0) k.slow_reads--; k.v.advance(3 * kUs); }
            else k.v.advance(100);
            return t;
        }
    } raw{*this};
    // MONO, BOOT, REALTIME read without moving the clock much (a vDSO read): they follow the virtual RAW time
    struct Mono : Clock { Kernel& k; explicit Mono(Kernel& x) : k(x) {} int64_t now_ns() const override { return k.v.now_ns() + 5000 * kSec; } } mono{*this};
    struct Boot : Clock { Kernel& k; explicit Boot(Kernel& x) : k(x) {} int64_t now_ns() const override { return k.v.now_ns() + 5000 * kSec + k.offs_boot; } } boot{*this};
    struct Real : Clock { Kernel& k; explicit Real(Kernel& x) : k(x) {} int64_t now_ns() const override { return k.v.now_ns() + 5000 * kSec + k.offs_real; } } real{*this};
    int64_t truth_boot(int64_t raw_t) const { return raw_t + 5000 * kSec + offs_boot; }
};

}  // namespace

TEST(rxstamp_receive_time_is_the_arrival_reading_whatever_the_map_does) {
    podlinkd::Times tm;
    BootMap m;                              // never sampled: it refuses everything
    tm.map = &m;
    tm.t_rx = 5 * kSec;
    tm.t_rx_boot = 123456789;
    CHECK_EQ(tm.rx_boot_ns(), 123456789u);  // the old code returned UINT64_MAX here
    int64_t b, e;
    CHECK(!m.convert(tm.t_rx, &b, &e));     // the map did refuse
    tm.t_rx_boot = -1;                      // only a failed clock call gives no value
    CHECK_EQ(tm.rx_boot_ns(), UINT64_MAX);
    CHECK_EQ(BootClock::kNoStamp, -1);
}


// A real clock jump (a suspend) refuses the map's own conversion, but the arrival reading of a message taken in the gap is still there.
TEST(rxstamp_arrival_reading_of_a_message_in_a_clock_jump_gap_is_still_there) {
    Kernel k;
    BootMap m(k.raw, k.mono, k.real, k.boot);
    for (int i = 0; i < 100; i++) { k.v.advance(kMs); m.sample(); }
    k.v.advance(300 * kUs);
    k.offs_boot += 5 * kSec;                         // a suspend: BOOT and REALTIME jump, RAW stands still
    k.offs_real += 5 * kSec;
    k.v.advance(300 * kUs);
    const int64_t post = k.v.now_ns();
    int64_t b, e;
    CHECK(!m.convert(post, &b, &e));
    podlinkd::Times tm;
    tm.map = &m;
    tm.t_rx = post;
    tm.t_rx_boot = k.boot.now_ns();
    CHECK(tm.rx_boot_ns() != UINT64_MAX);
}

// The whole message: pod stamps convert (timesConverted true, bound = estimate bound + e_map of the arrival pair) while the map has no fresh reading.
TEST(rxstamp_times_convert_all_uses_the_arrival_pair_in_a_window_of_bad_readings) {
    Kernel k;
    BootMap m(k.raw, k.mono, k.real, k.boot);
    const int64_t kTheta = 5 * kSec + 123456;
    SyncEstimator est;
    const int64_t t_start = k.v.now_ns();
    for (int64_t t1 = t_start; t1 < t_start + 12 * kSec; t1 += 20 * kMs) {
        est.add_sync(t1, t1 + 150 * kUs + kTheta, t1 + 170 * kUs + kTheta, t1 + 320 * kUs);
        est.tick(t1 + 320 * kUs);
        if (t1 > t_start + 11 * kSec) { k.v.set(t1); m.sample(); }
    }
    k.v.set(t_start + 12 * kSec);
    for (int i = 0; i < 20; i++) { k.v.advance(kMs); m.sample(); }
    k.slow_until = k.v.now_ns() + 40 * kMs;
    k.v.advance(20 * kMs);                                   // 20 ms into the window: the map's newest reading is 20 ms old
    podlinkd::Times tm;
    tm.map = &m;
    tm.t_rx = k.v.now_ns();
    tm.t_rx_boot = k.boot.now_ns();
    tm.t_rx_end = tm.t_rx + 300;
    tm.est = est.estimate(tm.t_rx);
    tm.ok = tm.est.valid;
    CHECK(tm.ok);
    const int64_t stamp_link = tm.t_rx - 2 * kMs;
    int64_t pod[2] = {stamp_link + kTheta, stamp_link - 5 * kMs + kTheta}, boot[2] = {0, 0};
    int64_t b, e;
    CHECK(!m.convert(stamp_link, &b, &e));                   // the map alone refuses (no fresh reading)
    const uint32_t refused0 = m.convert_refused();
    CHECK(tm.convert_all(pod, 2, boot));                     // the message still converts: timesConverted true
    CHECK(tm.bound() != UINT64_MAX);
    CHECK(m.arrival_used() >= 2u);
    CHECK(m.convert_refused() > refused0);
    for (int i = 0; i < 2; i++) CHECK(std::llabs(boot[i] - k.truth_boot(i == 0 ? stamp_link : stamp_link - 5 * kMs)) < 200 * kUs);
    // the arrival BOOTTIME reading failed: no arrival pair, the message is not converted (the bound is then none)
    podlinkd::Times bad = tm;
    bad.t_rx_boot = -1;
    CHECK(!bad.convert_all(pod, 2, boot));
    CHECK_EQ(bad.bound(), UINT64_MAX);
}
