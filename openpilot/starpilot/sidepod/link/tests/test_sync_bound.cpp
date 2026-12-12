// Tests of the published sync bound (5.3) against a simulated link: at EVERY message from the first valid estimate,
// at t_rx and at stamps 50 ms and 300 ms earlier, the error of the converted time must not exceed bound_at(stamp).
// Also: clock steps are never published as converted after the first sample that contradicts the bound (M1), garbage
// stamps are rejected, a wrong asymmetry constant never breaks the bound. (Port of the reviewer's sim.cpp.)
#include <math.h>

#include <algorithm>
#include <vector>

#include "../sync.hpp"
#include "test.hpp"

using namespace pl;

namespace {

struct Rng {
    uint64_t s;
    explicit Rng(uint64_t seed) : s(seed ? seed : 1) {}
    uint64_t next() { s ^= s << 13; s ^= s >> 7; s ^= s << 17; return s; }
    double uni() { return static_cast<double>(next() >> 11) / 9007199254740992.0; }
    double expo(double mean) { return mean <= 0 ? 0 : -mean * log(1.0 - uni()); }
};

constexpr int64_t kMs = 1000000, kUs = 1000, kSec = 1000000000;

struct Link {
    const char* name = "";
    double drift_ppm = 0;
    double ramp_ppm_per_s = 0;                 // drift changes at this rate
    int64_t offset0 = 5000 * kSec;
    double down_min = 150 * kUs, up_min = 150 * kUs;       // floor of the one-way delays
    double down_noise = 50 * kUs, up_noise = 50 * kUs;      // mean of the exponential excess delay
    double heavy_prob = 0, heavy_ns = 0;                     // heavy tail: with this probability add up to heavy_ns
    int64_t asym_cfg = 0;                                    // asymmetryNs given to the estimator
    int64_t step_at = -1, step_ns = 0;
    uint64_t seed = 1;

    double theta(double t) const {
        double th = static_cast<double>(offset0) + drift_ppm * 1e-6 * t + 0.5 * ramp_ppm_per_s * 1e-6 * t * t / 1e9;
        if (step_at >= 0 && t >= static_cast<double>(step_at)) th += static_cast<double>(step_ns);
        return th;
    }
    int64_t pod(int64_t t) const { return t + static_cast<int64_t>(llround(theta(static_cast<double>(t)))); }
};

struct Ev {
    int64_t t_arr;       // arrival (comma time): when the estimator hears of it
    bool sync;
    int64_t t1, t2, t3;  // SYNC: comma t1, pod t2, pod t3; up sample: t1 = tc of the stamp, t2 = pod stamp
};

std::vector<Ev> make_events(const Link& L, double seconds) {
    Rng rng(L.seed * 7919 + 13);
    SyncSchedule sched(L.seed * 31 + 5);
    auto delay = [&](double mn, double noise) {
        double d = mn + rng.expo(noise);
        if (L.heavy_prob > 0 && rng.uni() < L.heavy_prob) d += rng.uni() * L.heavy_ns;
        return static_cast<int64_t>(d);
    };
    std::vector<Ev> ev;
    const int64_t end = static_cast<int64_t>(seconds * 1e9);
    int64_t t = 0;
    for (int burst = 200; t < end;) {
        const int64_t tc2 = t + delay(L.down_min, L.down_noise);
        const int64_t tc3 = tc2 + 20 * kUs;
        const int64_t tc4 = tc3 + delay(L.up_min, L.up_noise);
        ev.push_back({tc4, true, t, L.pod(tc2), L.pod(tc3)});
        t += burst > 0 ? (burst--, sched.next_interval_ns(SyncSchedule::Burst)) : sched.next_interval_ns(SyncSchedule::Normal);
    }
    for (int64_t tc = 0; tc < end; tc += static_cast<int64_t>(rng.expo(25 * kMs)) + 1) {
        const int64_t rx = tc + delay(L.up_min, L.up_noise);
        ev.push_back({rx, false, tc, L.pod(tc), 0});
    }
    std::stable_sort(ev.begin(), ev.end(), [](const Ev& a, const Ev& b) { return a.t_arr < b.t_arr; });
    return ev;
}

struct Result {
    int64_t first_valid = -1;
    long checked = 0, bad = 0;
    double worst_ratio = 0;       // max |err| / bound
    double max_err = 0;
    double bound_steady_max = 0;  // max bound over the last 20 s
    double bound_steady_mean = 0;
    long nsteady = 0;
    uint32_t steps = 0, violations = 0, garbage = 0;
    SyncEstimate last;
};

// Replay with a check at every message (no steps expected).
Result run_checked(const Link& L, double seconds) {
    SyncEstimator est;
    est.set_asymmetry_ns(L.asym_cfg);
    Result r;
    const std::vector<Ev> ev = make_events(L, seconds);
    for (const Ev& e : ev) {
        est.tick(e.t_arr);
        if (e.sync) est.add_sync(e.t1, e.t2, e.t3, e.t_arr);
        else est.add_up(e.t_arr, e.t2);
        est.tick(e.t_arr);
        const SyncEstimate s = est.estimate(e.t_arr);
        r.last = s;
        if (!s.valid) continue;
        if (r.first_valid < 0) r.first_valid = e.t_arr;
        for (int64_t back : {int64_t(0), 50 * kMs, 300 * kMs}) {
            const int64_t tt = e.t_arr - back;
            const double err = fabs(s.offset_at(tt) - L.theta(static_cast<double>(tt)));
            const double b = static_cast<double>(s.bound_at(tt));
            r.checked++;
            if (err > b) r.bad++;
            r.worst_ratio = std::max(r.worst_ratio, err / std::max(b, 1.0));
            r.max_err = std::max(r.max_err, err);
        }
        if (e.t_arr > static_cast<int64_t>((seconds - 20) * 1e9)) {
            const double b = static_cast<double>(s.bound_ns);
            r.bound_steady_max = std::max(r.bound_steady_max, b);
            r.bound_steady_mean += b;
            r.nsteady++;
        }
    }
    if (r.nsteady) r.bound_steady_mean /= static_cast<double>(r.nsteady);
    r.steps = r.last.steps; r.violations = r.last.violations; r.garbage = r.last.garbage;
    return r;
}

void report(const Link& L, const Result& r) {
    printf("    %-34s drift %+6.1f ppm: first valid %.2f s, checks %ld, bad %ld, max err %.1f us, worst err/bound %.2f, steady bound max %.0f us mean %.0f us\n",
           L.name, L.drift_ppm, static_cast<double>(r.first_valid) / 1e9, r.checked, r.bad, r.max_err / 1e3, r.worst_ratio, r.bound_steady_max / 1e3,
           r.bound_steady_mean / 1e3);
}

void expect_bound(const Link& L, double seconds = 75) {
    const Result r = run_checked(L, seconds);
    report(L, r);
    CHECK(r.first_valid >= 0);
    CHECK(r.first_valid < 6 * kSec);
    CHECK_EQ(r.bad, 0);              // zero samples with |error| > bound
    CHECK_EQ(r.steps, 0);            // and no false clock violation
    CHECK_EQ(r.violations, 0);
}

}  // namespace

TEST(bound_one_sided_constant_delay) {
    for (double ppm : {0.0, 50.0, 100.0, -50.0}) {
        Link a;
        a.name = "down 1000 / up 0 us, constant"; a.drift_ppm = ppm; a.down_min = 1000 * kUs; a.up_min = 0; a.down_noise = a.up_noise = 0;
        expect_bound(a);
        Link b;
        b.name = "down 0 / up 1000 us, constant"; b.drift_ppm = ppm; b.down_min = 0; b.up_min = 1000 * kUs; b.down_noise = b.up_noise = 0;
        expect_bound(b);
        Link c;   // with a little noise on top
        c.name = "down 1000 / up 0 us + noise"; c.drift_ppm = ppm; c.down_min = 1000 * kUs; c.up_min = 0;
        expect_bound(c);
        Link d;
        d.name = "down 0 / up 1000 us + noise"; d.drift_ppm = ppm; d.down_min = 0; d.up_min = 1000 * kUs;
        expect_bound(d);
    }
}

TEST(bound_tight_corridor) {
    for (double ppm : {100.0, -100.0}) {
        Link a;
        a.name = "tight 10/10 us"; a.drift_ppm = ppm; a.down_min = a.up_min = 10 * kUs; a.down_noise = a.up_noise = 5 * kUs;
        expect_bound(a);
        const Result r = run_checked(a, 75);
        CHECK(r.bound_steady_max < 60e3);   // and it is tight: the 5 us of noise + the slope term, not hundreds
    }
}

TEST(bound_symmetric_150_150_is_not_uselessly_loose) {
    for (double ppm : {0.0, 30.0, -80.0}) {
        Link a;
        a.name = "symmetric 150/150 us"; a.drift_ppm = ppm;
        expect_bound(a, 90);
        const Result r = run_checked(a, 90);
        CHECK(r.bound_steady_max < 200e3);
    }
}

TEST(bound_covers_a_wrong_asymmetry_constant) {
    for (int64_t asym : {int64_t(500 * kUs), int64_t(-500 * kUs), int64_t(0)}) {
        for (double ppm : {0.0, 80.0}) {
            Link a;
            a.name = "asymmetryNs set wrong"; a.drift_ppm = ppm; a.asym_cfg = asym;
            expect_bound(a);
            const Result r = run_checked(a, 75);
            if (asym != 0) CHECK(r.bound_steady_max > 400e3);   // the wrong constant is visible as a wider bound
        }
    }
    // a correct constant for a truly asymmetric link tightens the estimate and keeps the bound
    Link c;
    c.name = "asym link, constant calibrated"; c.down_min = 400 * kUs; c.up_min = 100 * kUs; c.asym_cfg = 150 * kUs;
    expect_bound(c);
}

TEST(bound_heavy_tail_delays) {
    for (double ppm : {0.0, 60.0, -100.0}) {
        Link a;
        a.name = "heavy tails"; a.drift_ppm = ppm; a.heavy_prob = 0.05; a.heavy_ns = 8 * kMs;
        a.down_noise = 300 * kUs; a.up_noise = 60 * kUs;
        expect_bound(a);
    }
}

TEST(bound_drift_ramp) {
    for (double ppm : {0.0, 40.0}) {
        Link a;
        a.name = "ramp 0.5 ppm/s"; a.drift_ppm = ppm; a.ramp_ppm_per_s = 0.5;
        expect_bound(a, 100);
        Link b;
        b.name = "ramp -0.5 ppm/s"; b.drift_ppm = ppm; b.ramp_ppm_per_s = -0.5;
        expect_bound(b, 100);
    }
}

TEST(bound_is_per_stamp_and_grows_into_the_past) {
    Link a;
    a.name = "per stamp"; a.drift_ppm = 20;
    SyncEstimator est;
    for (const Ev& e : make_events(a, 30)) {
        est.tick(e.t_arr);
        if (e.sync) est.add_sync(e.t1, e.t2, e.t3, e.t_arr); else est.add_up(e.t_arr, e.t2);
    }
    const SyncEstimate s = est.estimate(30 * kSec);
    CHECK(s.valid);
    CHECK_EQ(s.bound_ns, s.bound_at(30 * kSec));
    // far outside the data the bound must grow by about rho per second, never stay frozen
    CHECK(s.bound_at(30 * kSec - 20 * kSec) > s.bound_at(30 * kSec) + 20 * kUs);
    CHECK(s.bound_at(30 * kSec + 5 * kSec) > s.bound_at(30 * kSec));
    CHECK_EQ(SyncEstimate().bound_at(0), kBoundInvalid);
}

TEST(bound_before_the_first_slope_fit_is_valid) {
    // the first valid estimates come with a flat line: the full 100 ppm drift must be inside the bound
    for (double ppm : {100.0, -100.0}) {
        Link a;
        a.name = "start-up, no slope yet"; a.drift_ppm = ppm; a.down_min = a.up_min = 20 * kUs; a.down_noise = a.up_noise = 5 * kUs;
        const Result r = run_checked(a, 8);
        CHECK(r.first_valid >= 0 && r.first_valid < 4 * kSec);
        CHECK_EQ(r.bad, 0);
    }
}

TEST(negative_width_bin_is_a_violation_not_a_sample) {
    // d below u by far more than the stamp tolerance: "delays are never negative" failed
    SyncEstimator est;
    est.tick(0);
    for (int i = 0; i < 40; i++) {
        const int64_t t1 = i * 25 * kMs;
        // d = theta - 300 us and u = theta + 360 us: width -660 us (the pod stamps say the request arrived before it was sent)
        est.add_sync(t1, t1 + 5000 * kSec - 300 * kUs, t1 + 5000 * kSec + 400 * kUs, t1 + 40 * kUs);
    }
    est.tick(1 * kSec);
    const SyncEstimate e = est.estimate(1 * kSec);
    CHECK(!e.valid);
    CHECK_EQ(e.bins_accepted, 0);
    SyncEstimator::BinRecord b[8];
    const size_t n = est.drain_bins(b, 8);
    CHECK(n >= 1);
    for (size_t i = 0; i < n; i++) CHECK(b[i].violation && !b[i].accepted);
    // three consecutive violating bins reset (steps) like a deviation
    for (int k = 2; k <= 4; k++) {
        for (int i = 0; i < 20; i++) {
            const int64_t t1 = k * kSec + i * 25 * kMs;
            est.add_sync(t1, t1 + 5000 * kSec - 300 * kUs, t1 + 5000 * kSec + 400 * kUs, t1 + 40 * kUs);
        }
        est.tick(k * kSec + 600 * kMs);
        est.tick((k + 1) * kSec);
    }
    CHECK(est.estimate(5 * kSec).violations >= 3);
    CHECK(est.estimate(5 * kSec).steps >= 1);   // the step logic was triggered
}

TEST(garbage_stamps_are_rejected_without_overflow) {
    SyncEstimator est;
    est.add_sync(INT64_MIN, INT64_MAX, INT64_MAX, INT64_MIN);
    est.add_up(5, INT64_MAX);
    est.add_down(-1, 100);
    est.add_up(100, int64_t(1) << 62);
    est.add_down(0, kStampLimit + 1);
    CHECK_EQ(est.estimate(0).garbage, 6);   // 2 (first exchange) + 4 single samples
    CHECK_EQ(stamp_from_wire(UINT64_MAX), -1);
    CHECK_EQ(stamp_from_wire(5), 5);
    CHECK(!stamp_plausible(stamp_from_wire(uint64_t(1) << 63)));
    // the estimator is not poisoned: a clean link still locks and its first sample did not set the base
    Link a;
    a.name = "after garbage";
    for (const Ev& e : make_events(a, 20)) {
        est.tick(e.t_arr);
        if (e.sync) est.add_sync(e.t1, e.t2, e.t3, e.t_arr); else est.add_up(e.t_arr, e.t2);
    }
    const SyncEstimate s = est.estimate(20 * kSec);
    CHECK(s.valid);
    CHECK(fabs(s.offset_at(20 * kSec) - a.theta(20e9)) <= static_cast<double>(s.bound_ns));
    // conversion of absurd stamps does not trap (UBSan runs this test)
    (void)s.pod_to_comma(INT64_MAX);
    (void)s.pod_to_comma(INT64_MIN);
    (void)s.comma_to_pod(INT64_MAX / 2);
}

namespace {

// Replay with a clock step; after the first sample that contradicts the bound in force (judged here from the
// estimate as it was just before the sample) no estimate may be valid with error > bound at t_rx.
struct StepOut { bool flagged = false; long late_bad = 0; long bad_before = 0; uint32_t steps = 0; bool relocked = false; int64_t flag_t = 0; int64_t relock_t = 0; };

StepOut run_step(Link L, double seconds) {
    SyncEstimator est;
    StepOut o;
    const double eps = 2.0 * static_cast<double>(2000);   // test flags only beyond twice the estimator's own tolerance
    for (const Ev& e : make_events(L, seconds)) {
        est.tick(e.t_arr);
        const SyncEstimate pre = est.estimate(e.t_arr);
        if (pre.valid && !o.flagged) {
            // raw samples exactly as the estimator will see them
            auto viol_down = [&](int64_t t1, int64_t t2) { return static_cast<double>(t2 - t1) < pre.offset_at(t1) - static_cast<double>(pre.bound_at(t1)) - eps; };
            auto viol_up = [&](int64_t trx, int64_t ttx) { return static_cast<double>(ttx - trx) > pre.offset_at(trx) + static_cast<double>(pre.bound_at(trx)) + eps; };
            if (e.sync ? (viol_down(e.t1, e.t2) || viol_up(e.t_arr, e.t3)) : viol_up(e.t_arr, e.t2)) { o.flagged = true; o.flag_t = e.t_arr; }
        }
        if (e.sync) est.add_sync(e.t1, e.t2, e.t3, e.t_arr); else est.add_up(e.t_arr, e.t2);
        est.tick(e.t_arr);
        const SyncEstimate s = est.estimate(e.t_arr);
        if (!s.valid) continue;
        const double err = fabs(s.offset_at(e.t_arr) - L.theta(static_cast<double>(e.t_arr)));
        const bool bad = err > static_cast<double>(s.bound_at(e.t_arr));
        if (o.flagged && bad) o.late_bad++;
        if (!o.flagged && bad && e.t_arr < L.step_at) o.bad_before++;
        if (o.flagged && !o.relocked && s.steps > 0) { o.relocked = true; o.relock_t = e.t_arr; }
        o.steps = s.steps;
    }
    return o;
}

}  // namespace

TEST(clock_steps_are_never_published_as_converted_after_the_first_violating_sample) {
    Rng rng(4242);
    int detected = 0, cases = 0;
    for (int64_t step : {int64_t(3 * kMs), int64_t(-3 * kMs), int64_t(200 * kUs), int64_t(-200 * kUs)}) {
        for (int variant = 0; variant < 6; variant++) {
            Link a;
            a.name = "step";
            a.seed = 100 + static_cast<uint64_t>(variant);
            a.drift_ppm = variant % 2 ? 40.0 : -20.0;
            a.step_ns = step;
            a.step_at = static_cast<int64_t>((20.0 + rng.uni() * 40.0) * 1e9);
            // 200 us steps are only provable against a corridor narrower than the step: tight link; 3 ms against both
            if (step == 200 * kUs || step == -200 * kUs || variant >= 3) { a.down_min = a.up_min = 20 * kUs; a.down_noise = a.up_noise = 8 * kUs; }
            const StepOut o = run_step(a, 80);
            cases++;
            detected += o.flagged;
            CHECK_EQ(o.late_bad, 0);       // nothing published as converted with error > bound after the first violating sample
            CHECK_EQ(o.bad_before, 0);
            CHECK(o.flagged);
            CHECK(o.steps >= 1 && o.steps <= 3);
            CHECK(o.relocked);
            if (o.flagged) CHECK(o.flag_t - a.step_at < 300 * kMs);   // contradicted within a few SYNC / camera periods
        }
    }
    printf("    steps: %d/%d cases flagged by a violating sample\n", detected, cases);
}

TEST(a_step_smaller_than_the_corridor_is_not_provable) {
    // 200 us step against symmetric 150/150 us delays: every sample stays inside the old corridor, so nothing can
    // contradict the bound at the sample level; the estimator must still not claim a violation it cannot prove
    Link a;
    a.name = "step inside the corridor"; a.step_ns = -200 * kUs; a.step_at = 30 * kSec;
    const StepOut o = run_step(a, 70);
    CHECK(!o.flagged);
    CHECK_EQ(o.late_bad, 0);   // vacuous by construction; the case documents the limit of what a corridor can prove
}

// ---- SyncClient: the one SYNC driver used by podlinkd and podbench -------------------------------------------------
#include <deque>

namespace {
struct Harness {
    Link L;
    SyncClient sc{9};
    Rng rng{77};
    struct Pend { int64_t t_arr; uint32_t token; uint64_t t2, t3; };
    std::deque<Pend> inflight;
    int64_t extra_delay = 0;   // added to the response path (a slow host)
    int sent_burst = 0, sent_normal = 0, resets = 0, unknown = 0, ok = 0;
    int64_t t_end_burst = 0;
    SyncEstimate last;
    long bad = 0;
    void run(int64_t from, int64_t to, bool check) {
        for (int64_t now = from; now < to; now += kMs) {
            std::deque<Pend> keep;
            while (!inflight.empty()) {
                Pend p = inflight.front();
                inflight.pop_front();
                if (p.t_arr <= now) { const auto r = sc.on_response(p.token, p.t2, p.t3, p.t_arr); ok += r == SyncClient::Rsp::Ok; unknown += r == SyncClient::Rsp::Unknown; }
                else keep.push_back(p);
            }
            inflight.swap(keep);
            if (now % (25 * kMs) == 0) sc.on_one_way(300, now + 150 * kUs, static_cast<uint64_t>(L.pod(now)));
            const bool sent = sc.service(now, false, [&](uint32_t token, int64_t* t1) {
                *t1 = now + 5 * kUs;
                const int64_t tc2 = *t1 + 150 * kUs + static_cast<int64_t>(rng.expo(30 * kUs));
                const int64_t tc3 = tc2 + 20 * kUs;
                inflight.push_back({tc3 + 150 * kUs + extra_delay + static_cast<int64_t>(rng.expo(30 * kUs)), token, static_cast<uint64_t>(L.pod(tc2)), static_cast<uint64_t>(L.pod(tc3))});
                return true;
            });
            if (sent) (now < t_end_burst ? sent_burst : sent_normal)++;
            if (sc.take_reset()) resets++;
            last = sc.estimate(now);
            if (check && last.valid && fabs(last.offset_at(now) - L.theta(static_cast<double>(now))) > static_cast<double>(last.bound_at(now))) bad++;
        }
    }
};
}  // namespace

TEST(syncclient_schedule_burst_then_normal_and_locks) {
    Harness h;
    h.L.drift_ppm = 25;
    h.sc.reset(0);
    h.t_end_burst = 2 * kSec;
    h.run(0, 12 * kSec, true);
    CHECK(h.sent_burst > 120 && h.sent_burst < 300);          // ~100 Hz for 2 s (5-15 ms spacing)
    CHECK(h.sent_normal > 10 * 15 && h.sent_normal < 10 * 26);   // ~20 Hz afterwards
    CHECK(h.last.valid);
    CHECK_EQ(h.bad, 0);
    CHECK_EQ(h.sc.counters().garbage, 0);
    CHECK_EQ(h.resets, 0);
}

TEST(syncclient_token_ring_survives_slow_responses) {
    // 120 ms of extra response delay at 100 Hz keeps ~12 requests in flight: an 8-entry ring (podlinkd's old one)
    // overwrote t1 of the oldest and lost those exchanges
    Harness h;
    h.extra_delay = 120 * kMs;
    h.sc.reset(0);
    h.t_end_burst = 2 * kSec;
    h.run(0, 3 * kSec, false);
    CHECK_EQ(h.unknown, 0);
    CHECK(h.ok > 100);
    // a response whose token was never sent, a repeated token and a garbage stamp are not exchanges
    CHECK(h.sc.on_response(0xDEADBEEF, 1, 2, 3 * kSec) == SyncClient::Rsp::Unknown);
    CHECK(h.sc.on_response(0, 1, 2, 3 * kSec) == SyncClient::Rsp::Unknown);
    h.inflight.clear();
    int64_t t1 = 0;
    uint32_t tok = 0;
    h.sc.service(10 * kSec, false, [&](uint32_t t, int64_t* p) { tok = t; *p = 10 * kSec; (void)t1; return true; });
    CHECK(tok != 0);
    CHECK(h.sc.on_response(tok, UINT64_MAX, 5, 10 * kSec + 300 * kUs) == SyncClient::Rsp::Garbage);   // stamp above the limit
    CHECK(h.sc.on_response(tok, 5, 5, 10 * kSec) == SyncClient::Rsp::Unknown);                        // the token was consumed
}

TEST(syncclient_clock_step_resets_and_restarts_the_burst) {
    Harness h;
    h.L.drift_ppm = -30;
    h.sc.reset(0);
    h.t_end_burst = 2 * kSec;
    h.run(0, 20 * kSec, false);
    CHECK(h.last.valid);
    CHECK_EQ(h.resets, 0);
    h.L.step_at = 20 * kSec;
    h.L.step_ns = 3 * kMs;       // pod clock jumps forward
    h.t_end_burst = int64_t(1) << 60;   // count everything from here as burst (resets restart it)
    h.sent_burst = 0;
    h.run(20 * kSec, 21 * kSec, false);
    CHECK_EQ(h.resets, 1);       // reported exactly once
    CHECK(h.sc.counters().resets == 1);
    CHECK(h.sent_burst > 40);    // burst cadence right after the violation (100 Hz) rather than 20 Hz
    h.run(21 * kSec, 30 * kSec, true);
    CHECK(h.last.valid);
    CHECK_EQ(h.bad, 0);
}

TEST(imu_clock_has_its_own_bound_term_including_the_int1_floor) {
    // INT1 edge = true time + 80 us floor + noise: the envelope sits at the floor, so the mapping is late by the floor
    // and the published bound must say so (it used to cover the comma-pod sync only)
    Rng rng(5);
    ImuClock clk;
    CHECK_EQ(clk.bound_ns(), kBoundInvalid);
    const double period_ps = 21180000.0;
    const uint32_t ticks_per_batch = 472;
    const int64_t floor_ns = 80 * kUs;
    double max_late = 0;
    for (int b = 0; b < 4000; b++) {
        const int64_t n = static_cast<int64_t>(b) * ticks_per_batch;
        const int64_t true_pod = 7000 * kSec + static_cast<int64_t>(static_cast<double>(n) * period_ps / 1000.0);
        clk.observe_batch(static_cast<uint32_t>(n), true_pod + floor_ns + static_cast<int64_t>(rng.expo(100 * kUs)), static_cast<uint32_t>(period_ps));
        if (b > 2000 && clk.valid()) max_late = std::max(max_late, std::fabs(static_cast<double>(clk.sample_pod_time(static_cast<uint32_t>(n), 0) - true_pod)));
    }
    CHECK(clk.valid());
    CHECK(clk.bound_ns() >= 50 * kUs);                 // default floor + slack
    CHECK(max_late > 60e3);                            // the floor really is in the mapping
    clk.set_int1_floor_ns(floor_ns);
    CHECK(static_cast<double>(clk.bound_ns()) >= max_late - 1e3);   // with the floor configured the bound covers it
    clk.set_int1_floor_ns(300 * kUs);
    CHECK(clk.bound_ns() >= 300 * kUs);
}
