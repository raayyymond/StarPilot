// Randomised truth test of BootMap (design 5.1), brought in from the independent review of the two-part map. A simulated
// kernel injects its events (suspend, wall-clock step, slew change, preemption, a stamp taken by "another thread") at
// EVERY clock read, so also inside the map's own brackets; every converted stamp is checked against the true
// CLOCK_BOOTTIME it had, and must lie within the bound the map states. The unit-test binary runs a reduced size (a few
// seconds) at the review's size; -DPL_CLOCK_TRUTH_FULL (make truth) runs 10x that.
#include <stdlib.h>

#include <random>
#include <vector>

#include "../clock.hpp"
#include "test.hpp"

using namespace pl;

namespace {

#ifdef PL_CLOCK_TRUTH_FULL
constexpr long kMul = 10;   // 10x the review size
#else
constexpr long kMul = 1;    // the review size (about 1 s)
#endif

struct World {
    std::mt19937_64 g{12345};
    int64_t raw = 100000000000ll, mono = 5000000000000ll;
    double macc = 0, slew = 0;            // MONO rate - 1
    int64_t offs_boot = 9000000000000ll, offs_real = 1700000000000000000ll;
    double p_pre = 0, p_susp = 0, p_step = 0, p_slew = 0, p_stamp = 0;
    int64_t susp_min = 1000000, susp_max = 10000000000ll;
    double slew_max = 500e-6;
    long suspends = 0, steps = 0, inside_suspends = 0;
    bool in_map = false;
    struct Stamp { int64_t t, truth, due; };
    std::vector<Stamp> stamps;
    double u() { return std::uniform_real_distribution<double>(0, 1)(g); }
    int64_t ri(int64_t a, int64_t b) { return std::uniform_int_distribution<int64_t>(a, b)(g); }
    void adv(int64_t dt) {
        raw += dt;
        macc += static_cast<double>(dt) * slew;
        const int64_t w = static_cast<int64_t>(macc);
        macc -= static_cast<double>(w);
        mono += dt + w;
    }
    void suspend(int64_t d) { offs_boot += d; offs_real += d; suspends++; if (in_map) inside_suspends++; }
    void stamp(int64_t delay) { stamps.push_back({raw, mono + offs_boot, raw + delay}); }
    void hook() {                          // before every clock read
        adv(ri(20, 400));
        if (u() < p_pre) adv(ri(10000, 5000000));
        if (u() < p_susp) suspend(ri(susp_min, susp_max));
        if (u() < p_step) { offs_real += ri(-10000000000ll, 10000000000ll); steps++; }
        if (u() < p_slew) slew = (u() * 2 - 1) * slew_max;
        if (u() < p_stamp) stamp(ri(0, 5000000));
    }
    int64_t read(int k) const {
        switch (k) { case 0: return raw; case 1: return mono; case 2: return mono + offs_real; default: return mono + offs_boot; }
    }
};
World* W = nullptr;
struct C : Clock {
    int k;
    explicit C(int x) : k(x) {}
    int64_t now_ns() const override { W->hook(); return W->read(k); }
};

struct Res { long conv = 0, ref = 0, out = 0; int64_t worst_excess = 0, max_e = 0; };

Res run(const char* name, World& w, long ticks, double p_old) {
    W = &w;
    C raw(0), mono(1), real(2), boot(3);
    BootMap m(raw, mono, real, boot);
    Res r;
    std::vector<World::Stamp> old;
    for (long t = 0; t < ticks; t++) {
        w.adv(w.ri(100000, 900000));
        if (w.u() < w.p_slew * 200) w.slew = (w.u() * 2 - 1) * w.slew_max;   // rate change mid-tick (between ring entries)
        w.stamp(w.ri(0, 5000000));                                         // stamp mid-tick
        w.adv(w.ri(100000, 900000));
        if (w.u() < w.p_pre * 50) w.adv(w.ri(1000000, 20000000));          // late service tick
        if (w.u() < w.p_susp * 20) w.suspend(w.ri(w.susp_min, w.susp_max));  // between ticks too
        if (w.u() < w.p_step * 20) { w.offs_real += w.ri(-10000000000ll, 10000000000ll); w.steps++; }
        w.in_map = true; m.sample(); w.in_map = false;
        for (int i = 0; i < 3; i++) w.stamp(w.ri(0, 5000000));
        if (w.u() < p_old) old.push_back({w.raw, w.mono + w.offs_boot, w.raw + w.ri(0, 3500000000ll)});
        auto process = [&](std::vector<World::Stamp>& v) {
            for (size_t i = 0; i < v.size();) {
                if (v[i].due > w.raw) { i++; continue; }
                const World::Stamp s = v[i]; v[i] = v.back(); v.pop_back();
                int64_t b = 0, e = 0;
                w.in_map = true; const bool ok = m.convert(s.t, &b, &e); w.in_map = false;
                if (!ok) { r.ref++; continue; }
                r.conv++; r.max_e = std::max(r.max_e, e);
                const int64_t err = llabs(b - s.truth);
                if (err > e) { r.out++; r.worst_excess = std::max(r.worst_excess, err - e); }
            }
        };
        process(w.stamps); process(old);
    }
    printf("    truth %s: suspends %ld (inside map calls %ld) steps %ld | converted %ld refused %ld OUTSIDE %ld worst excess %lld ns "
           "max e %lld ns | jumps %u conflicts %u ambiguous %u dropped %u+%u offdrop %u\n",
           name, w.suspends, w.inside_suspends, w.steps, r.conv, r.ref, r.out, static_cast<long long>(r.worst_excess),
           static_cast<long long>(r.max_e), m.jumps(), m.conflicts(), m.ambiguous(), m.dropped(), m.check_dropped(), m.off_dropped());
    W = nullptr;
    return r;
}

// A clock that, at its k-th read (counted over all four), captures a stamp, applies a 5 s suspend or a 3 s wall step,
// and captures a second stamp.
struct Arm : Clock {
    int kind = 0, at = 0, which = 0;
    int* cnt = nullptr;
    int64_t now_ns() const override {
        if ((*cnt)++ == at) {
            W->stamps.clear(); W->stamp(0);
            if (which) W->offs_real += 3000000000ll; else W->suspend(5000000000ll);
            W->adv(50); W->stamp(0);
        }
        W->adv(100);
        return W->read(kind);
    }
};

}  // namespace

TEST(bootmap_truth_realistic_linux) {   // suspends >= 1 ms, wall steps, 500 ppm slews, preemption, events inside brackets
    World w; w.p_pre = 2e-4; w.p_susp = 2e-5; w.p_step = 2e-5; w.p_slew = 1e-3; w.p_stamp = 0.05;
    const Res r = run("A realistic", w, 300000 * kMul, 0.02);
    CHECK_EQ(r.out, 0);
    CHECK(r.conv > 100000 * kMul);
}

TEST(bootmap_truth_heavy_events) {      // the same at 10x the event rates
    World w; w.g.seed(777); w.p_pre = 1e-3; w.p_susp = 2e-4; w.p_step = 2e-4; w.p_slew = 1e-2; w.p_stamp = 0.05;
    const Res r = run("B heavy", w, 200000 * kMul, 0.02);
    CHECK_EQ(r.out, 0);
}

TEST(bootmap_truth_sub_ms_suspends) {   // 1 us .. 1 ms (an aborted suspend, an s2idle wake): seen above 10 us, the rest in the bound
    World w; w.g.seed(99); w.p_susp = 2e-5; w.susp_min = 1000; w.susp_max = 999999; w.p_slew = 1e-3; w.p_stamp = 0.05;
    const Res r = run("C sub-ms suspends", w, 200000 * kMul, 0.0);
    CHECK_EQ(r.out, 0);
}

TEST(bootmap_truth_small_suspends_only) {   // 1 us .. 50 us, often: the residual below the 10 us jump test
    World w; w.g.seed(4242); w.p_susp = 2e-4; w.susp_min = 1000; w.susp_max = 50000; w.p_slew = 1e-3; w.p_stamp = 0.05;
    const Res r = run("C2 1-50 us suspends", w, 100000 * kMul, 0.0);
    CHECK_EQ(r.out, 0);
}

TEST(bootmap_truth_tick_adjust_slew_is_outside_the_model) {   // 83333 ppm (chrony maxslewrate via ADJ_TICK): printed, not
    World w; w.g.seed(5); w.p_slew = 1e-3; w.slew_max = 83333e-6; w.p_stamp = 0.05;   // asserted (design 5.1, assumption A9)
    run("D tick-adjust slew (outside the 500 ppm model)", w, 100000 * kMul, 0.0);
}

TEST(bootmap_truth_event_at_every_read_of_a_call) {   // suspend (5 s) or wall step at read #k of a sample() / convert()
    long bad = 0, conv = 0, ref = 0;
    for (int which = 0; which < 2; which++) for (int k = 0; k < 40; k++) for (int order = 0; order < 2; order++) for (int path = 0; path < 2; path++) {
        World w; W = &w;
        int cnt = 0;
        int64_t b = 0, e = 0;
        Arm ar, am, aw, ab;
        ar.kind = 0; am.kind = 1; aw.kind = 2; ab.kind = 3;
        for (Arm* a : {&ar, &am, &aw, &ab}) { a->cnt = &cnt; a->at = k; a->which = which; }
        BootMap m3(ar, am, aw, ab);
        cnt = -100000;   // warm up without the event
        for (int i = 0; i < 50; i++) { w.adv(1000000); m3.sample(); }
        cnt = 0;
        if (path) m3.sample(); else m3.convert(w.raw, &b, &e);
        for (int extra = 0; extra < 3 && cnt <= k; extra++) { w.adv(300000); m3.sample(); }
        if (w.stamps.size() != 2) { W = nullptr; continue; }
        const World::Stamp s[2] = {w.stamps[0], w.stamps[1]};
        w.stamps.clear();
        cnt = -100000;
        for (int j = 0; j < 2; j++) {
            const World::Stamp& x = s[order ? 1 - j : j];
            if (m3.convert(x.t, &b, &e)) { conv++; if (llabs(b - x.truth) > e) bad++; } else ref++;
        }
        W = nullptr;
    }
    printf("    truth E event at read k: converted %ld refused %ld OUTSIDE %ld\n", conv, ref, bad);
    CHECK_EQ(bad, 0);
    CHECK_EQ(conv + ref, 320);   // a stamp on either side of the event is ambiguous: all refused, none wrong
}
