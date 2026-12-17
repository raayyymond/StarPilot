// Tests of BootMap (link clock -> CLOCK_BOOTTIME, design 5.1: RAW -> MONO ring + BOOT - MONO per epoch, suspends and
// wall-clock steps) against a fake kernel, and of the pod-side ClockHealth check behind fault bit 9.
#include <math.h>

#include "../clock.hpp"
#include "../sync.hpp"
#include "test.hpp"

using namespace pl;

namespace {

constexpr int64_t kMs = 1000000, kUs = 1000, kSec = 1000000000;

// The comma's clocks as the kernel keeps them: RAW free-running; MONO = RAW + a slew of +-500 ppm that flips every 0.7 s
// (the worst case the design budgets: a rate change between two readings); BOOT = MONO + offs_boot; REALTIME = MONO +
// offs_real. A suspend moves neither RAW nor MONO and adds the time asleep to offs_boot and offs_real; setting the wall
// clock moves offs_real only.
struct FakeKernel {
    VirtualClock raw;
    int64_t t0;
    int64_t offs_boot = 9000 * kSec, offs_real = 1700000000 * kSec;
    struct Mono : Clock { const FakeKernel& k; explicit Mono(const FakeKernel& x) : k(x) {} int64_t now_ns() const override { return k.mono_at(k.raw.now_ns()); } } mono{*this};
    struct Boot : Clock { const FakeKernel& k; explicit Boot(const FakeKernel& x) : k(x) {} int64_t now_ns() const override { return k.mono_at(k.raw.now_ns()) + k.offs_boot; } } boot{*this};
    struct Real : Clock { const FakeKernel& k; explicit Real(const FakeKernel& x) : k(x) {} int64_t now_ns() const override { return k.mono_at(k.raw.now_ns()) + k.offs_real; } } real{*this};
    FakeKernel() : raw(100 * kSec), t0(raw.now_ns()) {}
    static double integral(int64_t dt) {   // ns of slew accumulated after dt ns
        const int64_t period = 700 * kMs;
        const int64_t full = dt / period, rem = dt % period;
        double acc = 0;
        if (full % 2) acc += 500e-6 * static_cast<double>(period);   // pairs of periods cancel
        acc += ((full % 2) ? -500e-6 : 500e-6) * static_cast<double>(rem);
        return acc;
    }
    int64_t mono_at(int64_t r) const { return r + 5000 * kSec + static_cast<int64_t>(llround(integral(r - t0))); }
    int64_t boot_now() const { return boot.now_ns(); }   // the truth for a stamp taken now
    void suspend(int64_t asleep) { offs_boot += asleep; offs_real += asleep; }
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

TEST(bootmap_follows_a_slewed_clock_within_its_stated_error) {
    FakeKernel k;
    BootMap map(k.raw, k.mono, k.real, k.boot);
    int64_t worst = 0, worst_e = 0;
    long checked = 0, exceeded = 0;
    uint64_t rng = 88172645463325252ull;
    for (int tick = 0; tick < 8000; tick++) {          // 8 s of 1 ms service ticks
        k.raw.advance(kMs);
        map.sample();
        for (int kk = 0; kk < 4; kk++) {               // stamps between ticks, up to 3.5 s old
            rng ^= rng << 13; rng ^= rng >> 7; rng ^= rng << 17;
            const int64_t t = k.raw.now_ns() - static_cast<int64_t>(rng % static_cast<uint64_t>(3500 * kMs));
            int64_t got = 0, e = 0;
            if (!map.to_boot(t, &got, &e)) continue;
            const int64_t err = std::llabs(got - (k.mono_at(t) + k.offs_boot));
            checked++;
            if (err > e) exceeded++;
            worst = std::max(worst, err); worst_e = std::max(worst_e, e);
        }
    }
    printf("    bootmap: %ld stamps, worst error %lld ns, largest stated e_map %lld ns, outside %ld\n", checked, static_cast<long long>(worst),
           static_cast<long long>(worst_e), exceeded);
    CHECK(checked > 20000);
    CHECK_EQ(exceeded, 0);
    CHECK(worst_e <= BootMap::kWallJumpNs + 1500);    // design: bracket / 2 + 0.25 us + 10 us + the widest offset reading
    CHECK_EQ(map.e_off(), 1);                         // instantaneous fake reads: the interval is the +-1 ns rounding
    int64_t got, e;
    CHECK(!map.to_boot(k.raw.now_ns() - 4500 * kMs, &got, &e));   // older than the ring: not convertible
    CHECK(!map.to_boot(k.raw.now_ns() + 50 * kMs, &got, &e));     // newer than the last verified reading
    CHECK(map.convert(k.raw.now_ns(), &got, &e));
}

TEST(bootmap_drops_wide_readings) {
    SlowRead slow(3 * kUs);                            // two reads 3 us apart: no reading is kept
    BootMap m1(slow, slow, slow, slow);
    CHECK(!m1.sample());
    CHECK_EQ(m1.size(), 0u);
    CHECK_EQ(m1.dropped(), 1u);
    int64_t g, e;
    CHECK(!m1.to_boot(0, &g, &e));
    CHECK(!m1.convert(slow.t, &g, &e));
}

TEST(bootmap_a_suspend_starts_a_new_epoch_and_stamps_across_it_are_refused_not_stale) {
    FakeKernel k;
    BootMap m(k.raw, k.mono, k.real, k.boot);
    for (int i = 0; i < 100; i++) { k.raw.advance(kMs); m.sample(); }
    int64_t g, e;
    const int64_t old_stamp = k.raw.now_ns() - 50 * kMs;
    const int64_t old_truth = k.mono_at(old_stamp) + k.offs_boot;
    k.raw.advance(300 * kUs);
    const int64_t pre = k.raw.now_ns();                // taken before the suspend, after the last reading
    k.suspend(5 * kSec);                               // RAW and MONO stand still, BOOTTIME and REALTIME jump
    k.raw.advance(300 * kUs);
    const int64_t post = k.raw.now_ns();               // taken after the resume, before any reading: RAW cannot tell it from `pre`
    CHECK(!m.to_boot(post, &g, &e));                   // the passive conversion never extrapolates past the last verified reading
    CHECK(!m.to_boot(pre, &g, &e));
    CHECK(!m.convert(post, &g, &e));                   // the on-demand reading sees the jump: refused, not converted with the old offset
    CHECK_EQ(m.jumps(), 1u);
    CHECK(!m.convert(pre, &g, &e));
    CHECK_EQ(m.ambiguous(), 2u);                       // two stamps
    for (int i = 0; i < 5; i++) { CHECK(!m.convert(pre, &g, &e)); CHECK(!m.convert(post, &g, &e)); }
    CHECK_EQ(m.ambiguous(), 2u);                       // a consumer retrying them (every snapshot) does not count again
    CHECK(m.convert(old_stamp, &g, &e));               // the previous epoch still converts its own stamps, with its own offset
    CHECK(std::llabs(g - old_truth) <= e);
    k.raw.advance(kMs);
    const int64_t fresh = k.raw.now_ns();
    CHECK(m.convert(fresh, &g, &e));                   // after the new epoch's start: the new offset
    CHECK(std::llabs(g - (k.mono_at(fresh) + k.offs_boot)) <= e);
    CHECK_EQ(m.ring_resets(), 0u);                     // RAW -> MONO is continuous across a suspend
}

// Review finding: a suspend under 1 ms (an aborted suspend, a short s2idle) moved BOOT - MONO without tripping a 1 ms
// REALTIME - MONO test, so stamps converted with the old offset up to ~1 ms off. The test is now 10 us.
TEST(bootmap_a_short_suspend_of_50us_is_seen) {
    FakeKernel k;
    BootMap m(k.raw, k.mono, k.real, k.boot);
    for (int i = 0; i < 100; i++) { k.raw.advance(kMs); m.sample(); }
    int64_t g, e;
    k.raw.advance(300 * kUs);
    const int64_t pre = k.raw.now_ns();
    k.suspend(50 * kUs);
    k.raw.advance(300 * kUs);
    const int64_t post = k.raw.now_ns();
    CHECK(!m.convert(post, &g, &e));                   // seen: refused, not converted 50 us off
    CHECK(!m.convert(pre, &g, &e));
    CHECK_EQ(m.jumps(), 1u);
    k.raw.advance(kMs);
    CHECK(m.convert(k.raw.now_ns(), &g, &e));
    CHECK(std::llabs(g - k.boot_now()) <= e);
}

// The residual: a suspend of 10 us or less is not seen; the bound carries it (+ 10 us), so the stamp is still inside.
TEST(bootmap_a_suspend_too_short_to_see_stays_inside_the_bound) {
    for (int64_t asleep : {1 * kUs, 5 * kUs, 9 * kUs}) {
        FakeKernel k;
        BootMap m(k.raw, k.mono, k.real, k.boot);
        for (int i = 0; i < 100; i++) { k.raw.advance(kMs); m.sample(); }
        int64_t g, e;
        k.raw.advance(300 * kUs);
        const int64_t pre = k.raw.now_ns();
        const int64_t pre_truth = k.boot_now();
        k.suspend(asleep);
        int conv = 0;
        for (int i = 0; i < 150; i++) {                // stamps for 150 ms after it, across the next offset reading
            k.raw.advance(kMs);
            const int64_t t = k.raw.now_ns() - 200 * kUs, truth = k.mono_at(t) + k.offs_boot;
            m.sample();
            if (!m.convert(t, &g, &e)) continue;      // refused (the offset reading saw the move: a conflict): fine
            conv++;
            CHECK(std::llabs(g - truth) <= e);
        }
        CHECK(conv > 140);
        if (m.convert(pre, &g, &e)) CHECK(std::llabs(g - pre_truth) <= e);
        CHECK(e < BootMap::kWallJumpNs + 2 * kUs);
    }
}

// A check (RAW, MONO, RAW, REALTIME, RAW) stretched to 4 us or more by a preemption between its reads is dropped: its
// REALTIME - MONO is no longer a clean 10 us test.
TEST(bootmap_drops_a_stretched_check) {
    FakeKernel k;
    struct PreemptedReal : Clock {
        FakeKernel& k;
        bool slow = false;
        explicit PreemptedReal(FakeKernel& x) : k(x) {}
        int64_t now_ns() const override { if (slow) k.raw.advance(5 * kUs); return k.real.now_ns(); }
    } real(k);
    BootMap m(k.raw, k.mono, real, k.boot);
    for (int i = 0; i < 10; i++) { k.raw.advance(kMs); CHECK(m.sample()); }
    real.slow = true;
    k.raw.advance(kMs);
    CHECK(!m.sample());
    CHECK_EQ(m.check_dropped(), 1u);
    CHECK_EQ(m.dropped(), 0u);
}

TEST(bootmap_a_stamp_ahead_of_the_last_reading_converts_only_within_the_callers_bound) {
    FakeKernel k;
    BootMap m(k.raw, k.mono, k.real, k.boot);
    for (int i = 0; i < 200; i++) { k.raw.advance(kMs); m.sample(); }
    const int64_t now = k.raw.now_ns();
    int64_t g0 = 0, e0 = 0, g = 0, e = 0;
    CHECK(m.convert(now, &g0, &e0));
    const int64_t bound = 300000;                       // 300 us: what a converted stamp is published with (asymmetry allowance inside)
    // ahead by less than the bound: converted, its error (map error + the excess) inside e + bound, e not smaller than at the reading
    for (int64_t ahead : {1000ll, 100000ll, 250000ll, 300000ll}) {
        const int64_t t = now + ahead;
        CHECK(!m.to_boot(t, &g, &e));                   // the plain conversion still refuses it
        CHECK(!m.convert(t, &g, &e));                   // and so does convert() with no tolerance (the default)
        CHECK(m.convert(t, &g, &e, bound));
        CHECK(e >= e0);
        CHECK(std::llabs(g - (k.mono_at(t) + k.offs_boot)) <= e);
    }
    // ahead by more than the bound: refused (a stamp from a stepped pod clock, a broken map)
    CHECK(!m.convert(now + bound + 1, &g, &e, bound));
    CHECK(!m.convert(now + 5 * kMs, &g, &e, bound));    // a forward step of the pod clock of 5 ms
    CHECK(!m.convert(now + 3 * kSec, &g, &e, bound));   // a large forward step
    // nothing changed for older stamps
    CHECK(m.convert(now - 20 * kMs, &g, &e, bound));
    CHECK(std::llabs(g - (k.mono_at(now - 20 * kMs) + k.offs_boot)) <= e);
    CHECK(!m.convert(now - 4500 * kMs, &g, &e, bound));
}

TEST(bootmap_a_wall_clock_step_costs_only_the_stamps_since_the_last_reading) {
    FakeKernel k;
    BootMap m(k.raw, k.mono, k.real, k.boot);
    for (int i = 0; i < 100; i++) { k.raw.advance(kMs); m.sample(); }
    const int64_t old_stamp = k.raw.now_ns() - 20 * kMs;
    k.offs_real += 3 * kSec;                           // `date -s`: REALTIME - MONO jumps, offs_boot does not move
    k.raw.advance(kMs);
    m.sample();
    CHECK_EQ(m.jumps(), 1u);
    int64_t g, e;
    CHECK(m.convert(old_stamp, &g, &e));
    CHECK(std::llabs(g - (k.mono_at(old_stamp) + k.offs_boot)) <= e);
    k.raw.advance(kMs);
    CHECK(m.convert(k.raw.now_ns(), &g, &e));
    CHECK(std::llabs(g - k.boot_now()) <= e);
    CHECK_EQ(m.conflicts(), 0u);
}

TEST(bootmap_an_offset_that_moves_without_a_jump_is_a_conflict_not_a_silent_error) {
    FakeKernel k;
    BootMap m(k.raw, k.mono, k.real, k.boot);
    for (int i = 0; i < 100; i++) { k.raw.advance(kMs); m.sample(); }
    k.offs_boot += 7 * kUs;                            // offs_boot moves while REALTIME - MONO does not (a suspend under the 10 us test)
    for (int i = 0; i < 120 && m.conflicts() == 0; i++) { k.raw.advance(kMs); m.sample(); }
    CHECK_EQ(m.conflicts(), 1u);                       // seen at the next offset reading (<= 100 ms)
    int64_t g, e;
    k.raw.advance(kMs);
    CHECK(m.convert(k.raw.now_ns(), &g, &e));
    CHECK(std::llabs(g - k.boot_now()) <= e);
}

// The property the owner asked for: under random suspends, wall-clock steps and slews, every stamp the map converts
// (stamps converted 0-5 ms after they were taken, as podlinkd does) is within its stated bound of the BOOTTIME it was
// taken at. Stamps that cannot be placed are refused, never converted with a stale offset.
TEST(bootmap_no_stamp_is_ever_converted_with_a_stale_offset) {
    FakeKernel k;
    BootMap m(k.raw, k.mono, k.real, k.boot);
    struct Stamp { int64_t t, truth, due; };
    Stamp q[64];
    size_t qn = 0;
    long converted = 0, refused = 0, outside = 0, suspends = 0, steps = 0;
    uint64_t rng = 0x9E3779B97F4A7C15ull;
    auto rnd = [&](uint64_t n) { rng ^= rng << 13; rng ^= rng >> 7; rng ^= rng << 17; return static_cast<int64_t>(rng % n); };
    for (int tick = 0; tick < 60000; tick++) {         // 60 s of RAW time in 100 us steps, a service tick every 1 ms
        k.raw.advance(100 * kUs);
        if (rnd(4000) == 0) { k.suspend(kMs + rnd(static_cast<uint64_t>(10 * kSec))); suspends++; }
        if (rnd(8000) == 0) { k.offs_real += rnd(static_cast<uint64_t>(20 * kSec)) - 10 * kSec; steps++; }
        if (tick % 10 == 0) m.sample();
        if (qn < 64 && rnd(3) == 0) q[qn++] = Stamp{k.raw.now_ns(), k.boot_now(), k.raw.now_ns() + rnd(static_cast<uint64_t>(5 * kMs))};
        for (size_t i = 0; i < qn;) {
            if (q[i].due > k.raw.now_ns()) { i++; continue; }
            int64_t g = 0, e = 0;
            if (m.convert(q[i].t, &g, &e)) { converted++; if (std::llabs(g - q[i].truth) > e) outside++; }
            else refused++;
            q[i] = q[--qn];
        }
    }
    printf("    bootmap random: %ld suspends, %ld wall steps, %ld converted, %ld refused, %ld outside, %u ambiguous\n", suspends, steps,
           converted, refused, outside, m.ambiguous());
    CHECK(suspends >= 5 && steps >= 3);
    CHECK(converted > 15000);
    CHECK_EQ(outside, 0L);
    CHECK(refused > 0);
    CHECK(refused < converted / 20);                   // refusals are confined to the stretches around a jump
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

#include <string>
#include <vector>

#include "rawboot.hpp"
// A simulated clock source: every reading costs cost() ns of simulated time (so the RAW-BOOTTIME-RAW bracket is the sum of two costs).
namespace {
struct SlowClock {
    int64_t t = 1000000;
    uint64_t rng = 0x2545F4914F6CDD1Dull;
    int64_t lo = 0, hi = 0;              // cost of one reading, ns
    std::vector<int64_t> raws, boots;    // log of the current pair: every RAW reading and the simulated instant of every BOOTTIME reading (the truth)
    int64_t cost() { rng ^= rng << 13; rng ^= rng >> 7; rng ^= rng << 17; return lo + static_cast<int64_t>(rng % static_cast<uint64_t>(hi - lo + 1)); }
    int64_t rd_raw() { const int64_t v = t; raws.push_back(v); t += cost(); return v; }
    int64_t rd_boot() { boots.push_back(t); const int64_t v = t + 7000000000LL; t += cost(); return v; }
};
}  // namespace

TEST(rawboot_pair_selection_keeps_the_tightest_bracket_with_its_width) {
    // scripted RAW reads (raw0, raw1 per try) and BOOT reads; the 3rd try has the smallest gap (200 ns)
    const int64_t raws[] = {1000, 1900, 2000, 2800, 5000, 5200, 6000, 6700};
    const int64_t boots[] = {10, 20, 30, 40};
    int ri = 0, bi = 0;
    auto rd_raw = [&] { return raws[ri++]; };
    auto rd_boot = [&] { return boots[bi++]; };
    rawboot::Pair p = rawboot::best_pair(rd_raw, rd_boot, 4);
    CHECK(p.ok);
    CHECK_EQ(p.raw, 5100LL);   // midpoint of 5000 and 5200
    CHECK_EQ(p.boot, 30LL);
    CHECK_EQ(p.width, 200LL);  // the width travels with the pair
    // the default is 16 tries: a narrow bracket in the 16th try is found
    int n = 0;
    auto rd_raw16 = [&] { const int k = n++; return static_cast<int64_t>(k / 2) * 10000 + ((k % 2) ? (k / 2 == 15 ? 120 : 900) : 0); };
    auto rd_boot0 = [] { return 5LL; };
    p = rawboot::best_pair(rd_raw16, rd_boot0);
    CHECK(p.ok);
    CHECK_EQ(p.width, 120LL);
}

TEST(rawboot_slow_clock_source_still_yields_pairs_with_honest_widths) {
    // the comma 4: the narrowest bracket is 520 ns (two readings of 260 ns), the median ~1 us, nothing near 500 ns
    SlowClock c;
    c.lo = 260; c.hi = 1000;
    int ok = 0;
    int64_t min_w = INT64_MAX, max_w = 0;
    for (int i = 0; i < 2000; i++) {
        c.raws.clear(); c.boots.clear();
        const rawboot::Pair p = rawboot::best_pair([&] { return c.rd_raw(); }, [&] { return c.rd_boot(); });
        c.t += 20000000;
        if (!p.ok) continue;
        ok++;
        min_w = p.width < min_w ? p.width : min_w;
        max_w = p.width > max_w ? p.width : max_w;
        CHECK(p.width >= 520);                                     // the source cannot do better
        CHECK(p.width <= 2000);
        // honest: the true instant of the BOOTTIME read lies within half the width of the pair's RAW midpoint
        int64_t d = INT64_MAX;                                     // the winning try is the one whose RAW midpoint is the pair's time
        for (size_t k = 0; k < c.boots.size(); k++)
            if (c.raws[2 * k] + (c.raws[2 * k + 1] - c.raws[2 * k]) / 2 == p.raw) d = c.boots[k] - p.raw;
        CHECK(d != INT64_MAX);
        CHECK(d >= -(p.width / 2) - 1 && d <= p.width / 2 + 1);
    }
    CHECK_EQ(ok, 2000);                                            // not one pair lost (the old 500 ns gate lost all of them)
    CHECK(min_w >= 520);
    // and a fast source (20-150 ns per reading) gives pairs under 500 ns, as the PC does
    SlowClock f;
    f.lo = 20; f.hi = 150;
    for (int i = 0; i < 200; i++) {
        const rawboot::Pair p = rawboot::best_pair([&] { return f.rd_raw(); }, [&] { return f.rd_boot(); });
        CHECK(p.ok);
        CHECK(p.width < 500);
    }
}

TEST(rawboot_bracket_above_the_ceiling_is_skipped_and_counted) {
    rawboot::Counters cnt;
    SlowClock c;
    c.lo = 30000; c.hi = 40000;                                    // every bracket 60-80 us: above the 5 us ceiling in every try
    for (int i = 0; i < 5; i++) cnt.note(rawboot::best_pair([&] { return c.rd_raw(); }, [&] { return c.rd_boot(); }));
    CHECK_EQ(cnt.written.load(), 0ULL);
    CHECK_EQ(cnt.skipped.load(), 5ULL);
    // exactly at the ceiling is accepted, one ns above is not
    int i = 0;
    const int64_t at[] = {0, rawboot::kCeilingNs};
    CHECK(rawboot::best_pair([&] { return at[i++ % 2]; }, [] { return 0LL; }, 1).ok);
    const int64_t above[] = {0, rawboot::kCeilingNs + 1};
    i = 0;
    CHECK(!rawboot::best_pair([&] { return above[i++ % 2]; }, [] { return 0LL; }, 1).ok);
    // a clock that went backwards (negative width) is not a pair either
    const int64_t back[] = {100, 90};
    i = 0;
    CHECK(!rawboot::best_pair([&] { return back[i++ % 2]; }, [] { return 0LL; }, 1).ok);
    // a preemption in some tries does not cost the pair: the narrowest of the 16 wins
    SlowClock d;
    d.lo = 260; d.hi = 1000;
    int ok = 0;
    for (int k = 0; k < 100; k++) {
        int calls = 0;
        const rawboot::Pair p = rawboot::best_pair([&] { if (++calls % 2 == 0 && calls < 28) d.t += 90000; return d.rd_raw(); }, [&] { return d.rd_boot(); });
        cnt.note(p);
        ok += p.ok ? 1 : 0;
    }
    CHECK_EQ(ok, 100);
    CHECK_EQ(cnt.written.load(), 100ULL);
}

TEST(rawboot_tolerance_formulas_hand_computed) {
    CHECK_NEAR(rawboot::interp_tolerance(600.0, 1000.0), 500.0, 1e-9);          // max(w0, w1) / 2
    CHECK_NEAR(rawboot::interp_tolerance(1000.0, 600.0), 500.0, 1e-9);
    // extrapolation: w_last 800, w_j 400, d = 50 ms past the last pair, D = 1 s: 800/2 + 5e7 * 1200 / (2 * 1e9) = 400 + 30
    CHECK_NEAR(rawboot::extrap_tolerance(800.0, 400.0, 5e7, 1e9), 430.0, 1e-9);
    // D = 200 ms is the shortest span that gives a slope: 400 + 1e8 * 1200 / (2 * 2e8) = 400 + 300
    CHECK_NEAR(rawboot::extrap_tolerance(800.0, 400.0, 1e8, 2e8), 700.0, 1e-9);
    // D below 200 ms: flat, w_last / 2 only
    CHECK_NEAR(rawboot::extrap_tolerance(800.0, 400.0, 1e8, 1.99e8), 400.0, 1e-9);
    CHECK_EQ(rawboot::kCeilingNs, 5000LL);
}

TEST(rawboot_truth_file_lines_are_versioned) {
    char buf[160];
    rawboot::format_header(buf, sizeof buf, 123, -45, 20.5);
    CHECK(std::string(buf) == "123 -45 20.500000 v2\n");   // 4 tokens: the old 3-token reader cannot unpack it
    rawboot::Pair p;
    p.ok = true; p.raw = 1000; p.boot = 5000001000LL; p.width = 640;
    rawboot::format_pair(buf, sizeof buf, p);
    CHECK(std::string(buf) == "P 1000 5000001000 640\n");   // not "B": an old reader ignores the line and then says "no pairs"
}
