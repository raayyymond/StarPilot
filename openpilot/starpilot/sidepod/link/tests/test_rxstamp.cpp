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

TEST(rxstamp_readings_thrown_out_for_timing_are_retried_within_a_bound) {
    Kernel k;
    BootMap m(k.raw, k.mono, k.real, k.boot);
    for (int i = 0; i < 50; i++) { k.v.advance(kMs); CHECK(m.sample()); }
    const uint32_t d0 = m.readings_dropped();
    k.v.advance(kMs);
    const int64_t stamp = k.v.now_ns() + 1 * kMs;   // newer than the last reading: convert() must take readings
    k.slow_reads = 15;                              // the next 5 checks (3 readings each) are thrown out, the 6th is fine
    int64_t b = 0, e = 0;
    k.v.advance(2 * kMs);
    CHECK(m.convert(stamp, &b, &e));                // 3 tries (the old bound) would have refused it
    CHECK(m.readings_dropped() >= d0 + 5);
    CHECK_EQ(m.convert_refused(), 0u);
    CHECK(std::llabs(b - k.truth_boot(stamp)) <= e);
}

TEST(rxstamp_readings_3us_apart_for_40ms_refuse_the_conversion_and_it_recovers_after) {
    Kernel k;
    BootMap m(k.raw, k.mono, k.real, k.boot);
    for (int i = 0; i < 50; i++) { k.v.advance(kMs); CHECK(m.sample()); }
    k.slow_until = k.v.now_ns() + 40 * kMs;
    // the link thread is busy: stamps arrive during the window; the arrival BOOTTIME readings are direct and never missing
    int refused = 0, taken = 0;
    uint32_t last_dropped = m.readings_dropped();
    for (int i = 0; i < 20; i++) {
        k.v.advance(500 * kUs);
        podlinkd::Times tm;
        tm.map = &m;
        tm.t_rx = k.v.now_ns();
        tm.t_rx_boot = k.boot.now_ns();
        CHECK(tm.rx_boot_ns() != UINT64_MAX);       // never missing
        int64_t b, e;
        if (!m.convert(tm.t_rx, &b, &e)) refused++;
        taken++;
    }
    CHECK(refused > 0);                             // the pod-time conversions of the window fail (the tracker drops those messages)
    CHECK_EQ(m.convert_refused(), static_cast<uint32_t>(refused));
    CHECK(m.readings_dropped() > last_dropped);     // the counter shows the thrown-out readings
    CHECK_EQ(taken, 20);
    k.v.set(k.slow_until + 5 * kMs);                // the window is over
    int64_t b = 0, e = 0;
    const int64_t t = k.v.now_ns();
    CHECK(m.convert(t, &b, &e));                    // conversion recovers
    CHECK(std::llabs(b - k.truth_boot(t)) <= e);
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
