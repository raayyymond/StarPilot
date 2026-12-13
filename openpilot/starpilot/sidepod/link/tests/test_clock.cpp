// Tests of BootMap (link clock -> CLOCK_BOOTTIME, design 5.1) against a fake clock pair in which BOOTTIME is slewed, and of
// the pod-side ClockHealth check behind fault bit 9.
#include <math.h>

#include "../clock.hpp"
#include "../sync.hpp"
#include "test.hpp"

using namespace pl;

namespace {

constexpr int64_t kMs = 1000000, kUs = 1000, kSec = 1000000000;

// BOOTTIME as the kernel's time daemon could steer it: raw + offset + the integral of a rate that is +-500 ppm and flips
// every 0.7 s (the worst case the design budgets: a rate change between two readings).
struct SlewBoot : Clock {
    const VirtualClock& raw;
    int64_t t0;
    int64_t step = 0;
    explicit SlewBoot(const VirtualClock& r) : raw(r), t0(r.now_ns()) {}
    static double integral(int64_t dt) {   // ns of slew accumulated after dt ns
        const int64_t period = 700 * kMs;
        const int64_t full = dt / period, rem = dt % period;
        double acc = 0;
        if (full % 2) acc += 500e-6 * static_cast<double>(period);   // pairs of periods cancel
        acc += ((full % 2) ? -500e-6 : 500e-6) * static_cast<double>(rem);
        return acc;
    }
    int64_t at(int64_t r) const { return r + 9000 * kSec + static_cast<int64_t>(llround(integral(r - t0))) + step; }
    int64_t now_ns() const override { return at(raw.now_ns()); }
};

// A clock that advances by `per_read` ns on every reading (a slow clock_gettime).
struct SlowRead : Clock {
    mutable int64_t t = 0;
    int64_t per_read;
    explicit SlowRead(int64_t p) : per_read(p) {}
    int64_t now_ns() const override { return t += per_read; }
};

struct OffsetClock : Clock {
    const VirtualClock& r;
    int64_t off = 5 * kSec;
    explicit OffsetClock(const VirtualClock& x) : r(x) {}
    int64_t now_ns() const override { return r.now_ns() + off; }
};

}  // namespace

TEST(bootmap_follows_a_slewed_boottime_within_its_stated_error) {
    VirtualClock raw(100 * kSec);
    SlewBoot boot(raw);
    BootMap map(raw, boot);
    int64_t worst = 0, worst_e = 0;
    long checked = 0, exceeded = 0;
    uint64_t rng = 88172645463325252ull;
    for (int tick = 0; tick < 8000; tick++) {          // 8 s of 1 ms service ticks
        raw.advance(kMs);
        map.sample();
        for (int k = 0; k < 4; k++) {                  // stamps between ticks, up to 3.5 s old, and one 0.4 ms newer than the reading
            rng ^= rng << 13; rng ^= rng >> 7; rng ^= rng << 17;
            const int64_t back = k == 0 ? -400 * kUs : static_cast<int64_t>(rng % static_cast<uint64_t>(3500 * kMs));
            const int64_t t = raw.now_ns() - back;
            int64_t got = 0, e = 0;
            if (!map.to_boot(t, &got, &e)) continue;
            const int64_t err = std::llabs(got - boot.at(t));
            checked++;
            if (err > e) exceeded++;
            worst = std::max(worst, err); worst_e = std::max(worst_e, e);
        }
    }
    printf("    bootmap: %ld stamps, worst error %lld ns, largest stated e_map %lld ns, outside %ld\n", checked, static_cast<long long>(worst),
           static_cast<long long>(worst_e), exceeded);
    CHECK(checked > 20000);
    CHECK_EQ(exceeded, 0);
    CHECK(worst_e <= 1500);                           // design: <= 1 us bracket + 0.25 us
    int64_t got, e;
    CHECK(!map.to_boot(raw.now_ns() - 4500 * kMs, &got, &e));   // older than the ring: not convertible
    CHECK(!map.to_boot(raw.now_ns() + 50 * kMs, &got, &e));     // too far ahead of the last reading
}

TEST(bootmap_drops_wide_readings_and_empties_on_a_jump) {
    SlowRead slow(3 * kUs);                            // two reads 3 us apart: no reading is kept
    BootMap m1(slow, slow);
    CHECK(!m1.sample());
    CHECK_EQ(m1.size(), 0u);
    CHECK_EQ(m1.dropped(), 1u);
    int64_t g, e;
    CHECK(!m1.to_boot(0, &g, &e));
    VirtualClock raw(100 * kSec);
    SlewBoot boot(raw);
    BootMap m2(raw, boot);
    for (int i = 0; i < 100; i++) { raw.advance(kMs); m2.sample(); }
    const int64_t old_stamp = raw.now_ns() - 50 * kMs;
    CHECK(m2.to_boot(old_stamp, &g, &e));
    boot.step = 20 * kMs;                              // suspended / stepped: BOOTTIME - RAW jumps by more than 1 ms
    raw.advance(kMs);
    m2.sample();
    CHECK_EQ(m2.jumps(), 1u);
    CHECK(!m2.to_boot(old_stamp, &g, &e));             // the readings before the jump are gone
    CHECK(m2.to_boot(raw.now_ns(), &g, &e));
}

TEST(clockhealth_flags_a_divergence_of_more_than_2us) {
    VirtualClock raw(1000 * kSec);
    OffsetClock mono(raw);
    ClockHealth h(mono, raw);
    CHECK(h.start());
    raw.advance(100 * kMs);
    CHECK(!h.violated());
    mono.off += 1500;                                   // 1.5 us: inside the tolerance
    CHECK(!h.violated());
    mono.off += 1000;                                   // 2.5 us since the start
    CHECK(h.violated() && h.last());
    mono.off -= 2500;                                   // back to the start value: the flag clears
    CHECK(!h.violated());
    mono.off -= 3000;                                   // the other direction
    CHECK(h.violated());
    SlowRead slow(3 * kUs);                             // wide bracket: no reading, no violation
    ClockHealth hs(slow, slow);
    CHECK(!hs.start());
    CHECK(!hs.violated());
}

namespace {
// MONOTONIC as an undisciplined or disciplined kernel could show it: raw + offset + the integral of a rate that can be changed.
struct RateMono : Clock {
    const VirtualClock& raw;
    double rate = 0;                 // dimensionless (5e-10 = the clocksource mult rounding)
    double acc = 0;                  // ns accumulated before `since`
    int64_t since;
    int64_t off = 5 * kSec;
    explicit RateMono(const VirtualClock& r) : raw(r), since(r.now_ns()) {}
    void set_rate(double x) { acc += static_cast<double>(raw.now_ns() - since) * rate; since = raw.now_ns(); rate = x; }
    int64_t now_ns() const override { return raw.now_ns() + off + static_cast<int64_t>(llround(acc + static_cast<double>(raw.now_ns() - since) * rate)); }
};
}  // namespace

TEST(clockhealth_no_false_alarm_from_the_clocksource_rate_difference_over_24_h) {
    VirtualClock raw(1000 * kSec);
    RateMono mono(raw);
    mono.set_rate(5e-10);                               // 2 us after ~69 min: a fixed 2 us tolerance would latch fault bit 9 after about an hour
    ClockHealth h(mono, raw);
    CHECK(h.start());
    long alarms = 0;
    int64_t first_alarm = -1;
    for (int64_t i = 1; i <= 864000; i++) {             // 24 h of checks every 100 ms
        raw.advance(100 * kMs);
        if (h.violated()) { alarms++; if (first_alarm < 0) first_alarm = i; }
    }
    CHECK_EQ(alarms, 0L);
    CHECK(std::llabs(mono.now_ns() - raw.now_ns() - mono.off) > 40000);   // the clocks did drift apart by 43 us: more than a fixed 2 us base would allow
}

TEST(clockhealth_catches_a_slew_a_ntp_step_and_clears_after_the_window) {
    {   // 500 ppm: at the first check after it starts (100 ms: 50 us), certainly within 200 ms
        VirtualClock raw(1000 * kSec);
        RateMono mono(raw);
        ClockHealth h(mono, raw);
        CHECK(h.start());
        for (int i = 0; i < 300; i++) { raw.advance(100 * kMs); CHECK(!h.violated()); }
        mono.set_rate(500e-6);
        int64_t at = -1;
        for (int i = 1; i <= 2 && at < 0; i++) { raw.advance(100 * kMs); if (h.violated()) at = i * 100; }
        CHECK(at > 0 && at <= 200);
    }
    {   // 1 ppm for 60 s (what an NTP daemon would do): alarm once 2 us have built up (2 s), and while it goes on
        VirtualClock raw(1000 * kSec);
        RateMono mono(raw);
        ClockHealth h(mono, raw);
        CHECK(h.start());
        for (int i = 0; i < 300; i++) { raw.advance(100 * kMs); CHECK(!h.violated()); }
        mono.set_rate(1e-6);
        int64_t first = -1;
        bool last = false;
        for (int i = 1; i <= 600; i++) { raw.advance(100 * kMs); last = h.violated(); if (last && first < 0) first = i * 100; }
        CHECK(first > 0 && first <= 2500);
        CHECK(last);
    }
    {   // a step: at once, for the 10 s window, then clear
        VirtualClock raw(1000 * kSec);
        RateMono mono(raw);
        ClockHealth h(mono, raw);
        CHECK(h.start());
        for (int i = 0; i < 300; i++) { raw.advance(100 * kMs); CHECK(!h.violated()); }
        mono.off += 10 * kUs;
        raw.advance(100 * kMs);
        CHECK(h.violated());
        for (int i = 0; i < 50; i++) { raw.advance(100 * kMs); CHECK(h.violated()); }     // still inside the 10 s window
        bool cleared = false;
        for (int i = 0; i < 70 && !cleared; i++) { raw.advance(100 * kMs); cleared = !h.violated(); }
        CHECK(cleared);                                 // the base is refreshed: a step is not a permanent fault
        for (int i = 0; i < 100; i++) { raw.advance(100 * kMs); CHECK(!h.violated()); }
    }
}

TEST(bootmap_convert_samples_on_demand_and_sees_a_suspend_between_ticks) {
    VirtualClock raw(100 * kSec);
    SlewBoot boot(raw);
    BootMap m(raw, boot);
    for (int i = 0; i < 100; i++) { raw.advance(kMs); m.sample(); }
    int64_t g, e;
    // passive conversion: a stamp 5 ms past the newest reading is no longer extrapolated (limit 2 ms)
    raw.advance(5 * kMs);
    CHECK(!m.to_boot(raw.now_ns(), &g, &e));
    // the comma suspends between two ticks: BOOTTIME jumps by 5 s while RAW does not
    boot.step = 5 * kSec;
    const int64_t before = raw.now_ns() - 3 * kMs;       // taken after the last reading: the pre-suspend offset would be silently wrong for it
    CHECK(m.convert(raw.now_ns(), &g, &e));              // the on-demand reading sees the jump and re-reads the map
    CHECK_EQ(m.jumps(), 1u);
    CHECK(std::llabs(g - boot.at(raw.now_ns())) <= e);
    CHECK(!m.convert(before, &g, &e));                   // not convertible: the map was reset
    CHECK(!m.convert(raw.now_ns() - 100 * kMs, &g, &e));
    raw.advance(kMs);
    m.sample();
    CHECK(m.convert(raw.now_ns() - 500 * kUs, &g, &e));
    CHECK(std::llabs(g - boot.at(raw.now_ns() - 500 * kUs)) <= e);
}
