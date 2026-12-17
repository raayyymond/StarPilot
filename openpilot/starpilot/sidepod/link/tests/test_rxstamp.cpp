// The receive time of a message is read on CLOCK_BOOTTIME at arrival and never goes through the BootMap; the map\x27s on-demand readings
// are retried (bounded) when thrown out for timing; a real clock jump still refuses; the counters count. Virtual clocks.
#include "../../podlinkd/times.h"
#include "../clock.hpp"
#include "test.hpp"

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

namespace {
// One arrival: the pair (raw t0, BOOTTIME, raw t1) read back to back with a spread of `spread` ns (virtual clocks do not move while it is read).
struct Arrival { int64_t t0, boot, t1; };
Arrival arrive(Kernel& k, int64_t spread = 300) { return {k.v.now_ns(), k.boot.now_ns(), k.v.now_ns() + spread}; }
}  // namespace

TEST(rxstamp_arrival_pair_converts_during_a_40ms_window_of_bad_readings_with_the_stated_bound) {
    Kernel k;
    BootMap m(k.raw, k.mono, k.real, k.boot);
    for (int i = 0; i < 50; i++) { k.v.advance(kMs); CHECK(m.sample()); }
    k.slow_until = k.v.now_ns() + 40 * kMs;          // readings 3 us apart: every bracket is thrown out
    k.v.advance(10 * kMs);                           // inside the window, the ring's newest entry is 10 ms old
    int refused_by_map = 0, via_arrival = 0;
    for (int i = 0; i < 20; i++) {
        k.v.advance(500 * kUs);
        const Arrival a = arrive(k);
        const int64_t stamp = a.t0 - kMs;            // a pod stamp taken 1 ms before the message arrived
        int64_t b = 0, e = 0;
        if (m.convert(stamp, &b, &e)) continue;      // (the first ones may still lie in the ring)
        refused_by_map++;
        CHECK(m.convert_from_arrival(stamp, a.t0, a.boot, a.t1, 100 * kUs, &b, &e));
        via_arrival++;
        CHECK_EQ(e, 300 / 2 + kMs / 2000 + 1000 + BootMap::kWallJumpNs);   // spread / 2 + |t0 - t| / 2000 + 1 us + 10 us
        CHECK(std::llabs(b - k.truth_boot(stamp)) <= e);
    }
    CHECK(refused_by_map >= 10);
    CHECK_EQ(m.arrival_used(), static_cast<uint32_t>(via_arrival));
    CHECK_EQ(m.convert_refused(), static_cast<uint32_t>(refused_by_map));
    CHECK(m.readings_dropped() > 0);                 // the thrown-out readings are counted
    k.v.set(k.slow_until + 5 * kMs);                 // the window is over: the map converts again, no fallback needed
    int64_t b = 0, e = 0;
    const int64_t t = k.v.now_ns();
    CHECK(m.convert(t, &b, &e));
    CHECK(std::llabs(b - k.truth_boot(t)) <= e);
    CHECK_EQ(m.arrival_used(), static_cast<uint32_t>(via_arrival));
}

TEST(rxstamp_arrival_pair_is_refused_for_an_unseen_suspend_in_the_window) {
    Kernel k;
    BootMap m(k.raw, k.mono, k.real, k.boot);
    for (int i = 0; i < 50; i++) { k.v.advance(kMs); CHECK(m.sample()); }
    k.slow_until = k.v.now_ns() + 40 * kMs;
    k.v.advance(10 * kMs);
    k.offs_boot += 5 * kSec;                         // a suspend while no reading is accepted: the map cannot have seen it
    k.offs_real += 5 * kSec;
    const Arrival a = arrive(k);
    int64_t b = 0, e = 0;
    CHECK(!m.convert(a.t0 - kMs, &b, &e));
    CHECK(!m.convert_from_arrival(a.t0 - kMs, a.t0, a.boot, a.t1, 100 * kUs, &b, &e));   // the arrival offset contradicts the epoch's: refused
    CHECK_EQ(m.arrival_used(), 0u);
    CHECK_EQ(m.convert_refused(), 1u);
}

TEST(rxstamp_arrival_pair_is_refused_for_a_seen_jump_a_missing_boot_reading_a_wide_spread_and_no_epoch) {
    {   // a seen jump: stamps before the new epoch are ambiguous, never converted from the arrival pair
        Kernel k;
        BootMap m(k.raw, k.mono, k.real, k.boot);
        for (int i = 0; i < 100; i++) { k.v.advance(kMs); m.sample(); }
        k.v.advance(300 * kUs);
        const int64_t pre = k.v.now_ns();
        k.offs_boot += 5 * kSec; k.offs_real += 5 * kSec;
        k.v.advance(300 * kUs);
        const Arrival a = arrive(k);
        int64_t b, e;
        CHECK(!m.convert(a.t0, &b, &e));             // the on-demand reading sees the jump
        CHECK_EQ(m.jumps(), 1u);
        CHECK(!m.convert_from_arrival(pre, a.t0, a.boot, a.t1, 100 * kUs, &b, &e));   // before the new epoch's start
        CHECK_EQ(m.arrival_used(), 0u);
        CHECK(m.convert_refused() >= 1u);
    }
    {   // a missing boot reading and a wide spread
        Kernel k;
        BootMap m(k.raw, k.mono, k.real, k.boot);
        for (int i = 0; i < 50; i++) { k.v.advance(kMs); m.sample(); }
        k.slow_until = k.v.now_ns() + 40 * kMs;
        k.v.advance(10 * kMs);
        const Arrival a = arrive(k);
        const int64_t stamp = a.t0 - kMs;
        int64_t b, e;
        CHECK(!m.convert(stamp, &b, &e));
        CHECK(!m.convert_from_arrival(stamp, a.t0, BootClock::kNoStamp, a.t1, 100 * kUs, &b, &e));
        const Arrival w = arrive(k, 60 * kUs);       // 60 us >= the 50 us limit
        CHECK(!m.convert_from_arrival(stamp, w.t0, w.boot, w.t1, 100 * kUs, &b, &e));
        CHECK(m.convert_from_arrival(stamp, a.t0, a.boot, a.t1, 100 * kUs, &b, &e));   // the same stamp with a good pair does convert
        CHECK_EQ(m.arrival_used(), 1u);
        CHECK_EQ(m.convert_refused(), 1u);
    }
    {   // no epoch at all (a map that never had a reading)
        Kernel k;
        BootMap m(k.raw, k.mono, k.real, k.boot);
        const Arrival a = arrive(k);
        int64_t b, e;
        CHECK(!m.convert_from_arrival(a.t0, a.t0, a.boot, a.t1, 100 * kUs, &b, &e));
        CHECK_EQ(m.arrival_used(), 0u);
    }
}

TEST(rxstamp_a_real_clock_jump_still_refuses_and_is_counted) {
    Kernel k;
    BootMap m(k.raw, k.mono, k.real, k.boot);
    for (int i = 0; i < 100; i++) { k.v.advance(kMs); m.sample(); }
    k.v.advance(300 * kUs);
    const int64_t pre = k.v.now_ns();
    k.offs_boot += 5 * kSec;                         // a suspend: BOOT and REALTIME jump, RAW stands still
    k.offs_real += 5 * kSec;
    k.v.advance(300 * kUs);
    const int64_t post = k.v.now_ns();
    int64_t b, e;
    CHECK(!m.convert(post, &b, &e));
    CHECK(!m.convert(pre, &b, &e));
    CHECK_EQ(m.jumps(), 1u);
    CHECK_EQ(m.ambiguous(), 2u);
    CHECK_EQ(m.convert_refused(), 2u);
    k.v.advance(kMs);
    CHECK(m.convert(k.v.now_ns(), &b, &e));         // later stamps convert with the new epoch
    CHECK_EQ(m.convert_refused(), 2u);
    // the arrival reading of a message taken in the gap is still there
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

// A stamp that maps AFTER its own arrival (a pod clock step, a wrong estimate) is never converted from the arrival pair, and neither is one over 1 s away.
TEST(rxstamp_arrival_pair_refuses_a_stamp_in_the_comma_future_and_one_over_1s_away) {
    Kernel k;
    BootMap m(k.raw, k.mono, k.real, k.boot);
    for (int i = 0; i < 50; i++) { k.v.advance(kMs); CHECK(m.sample()); }
    k.slow_until = k.v.now_ns() + 40 * kMs;
    k.v.advance(10 * kMs);
    const Arrival a = arrive(k);
    int64_t b, e;
    CHECK(m.convert_from_arrival(a.t0 - kMs, a.t0, a.boot, a.t1, 100 * kUs, &b, &e));         // in the past: fine
    const uint32_t used = m.arrival_used();
    CHECK(m.convert_from_arrival(a.t1 + 50 * kUs, a.t0, a.boot, a.t1, 100 * kUs, &b, &e));    // within the published bound after arrival: fine
    CHECK(!m.convert_from_arrival(a.t1 + 500 * kUs, a.t0, a.boot, a.t1, 100 * kUs, &b, &e));  // beyond t1 + bound: a stamp from the comma's future
    CHECK(!m.convert_from_arrival(a.t1 + 500 * kMs, a.t0, a.boot, a.t1, 100 * kUs, &b, &e));
    CHECK(!m.convert_from_arrival(a.t0 + 2 * kSec, a.t0, a.boot, a.t1, 10 * kSec, &b, &e));   // over 1 s from the arrival, even with a huge bound
    CHECK(!m.convert_from_arrival(a.t0 - 2 * kSec, a.t0, a.boot, a.t1, 100 * kUs, &b, &e));
    CHECK_EQ(m.arrival_used(), used + 1);
    // a stamp inside the map's good range is not the fallback's business
    CHECK(!m.convert_from_arrival(a.t0 - 30 * kMs, a.t0, a.boot, a.t1, 100 * kUs, &b, &e));
}
