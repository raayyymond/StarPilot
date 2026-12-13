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
