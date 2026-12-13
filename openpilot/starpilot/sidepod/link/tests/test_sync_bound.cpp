// Tests of the published sync bound (5.3) against a simulated link, at EVERY message from the first valid estimate:
// the error of the converted time must not exceed bound_at(converted stamp), at t_tx, t_rx - 50 ms, t_rx - 300 ms and
// t_rx + 5 ms. Also: clock steps are discarded and nothing is published as converted after the discard, garbage
// stamps are rejected, a wrong asymmetry constant never breaks the bound, the SyncClient driver (burst on link-up,
// discard, loss and STANDBY -> ACTIVE). The scale test (6 M stamps, 40 scenarios, tightness, detection) is
// test_sync_oracle.cpp; these are the quick per-feature checks.
#include <math.h>

#include <algorithm>
#include <deque>
#include <vector>

#include "../sync.hpp"
#include "synclink.hpp"
#include "test.hpp"

using namespace pl;
using namespace synclink;

namespace {

struct Result {
    int64_t first_valid = -1;
    long checked = 0, bad = 0;
    double worst_ratio = 0;       // max |err| / bound
    double max_err = 0;
    double bound_steady_max = 0;  // max bound over the last 20 s
    double bound_steady_mean = 0;
    long nsteady = 0;
    uint32_t steps = 0, violations = 0, model_violations = 0, tx_regressions = 0, garbage = 0;
    SyncEstimate last;
};

// Replay with a check at every message: the message's own sample is fed first (as podlinkd does), then four stamps are
// converted with the estimate in force.
Result run_checked(const Link& L, double seconds, int64_t asym = 0) {
    SyncEstimator est;
    est.set_asymmetry_ns(asym);
    Result r;
    int64_t next_tick = 0;
    for (const Ev& e : make_events(L, seconds)) {
        while (next_tick <= e.t_arr) { est.tick(next_tick); next_tick += 100 * kMs; }
        feed(est, e);
        const SyncEstimate s = est.estimate(e.t_arr);
        r.last = s;
        if (!s.valid) continue;
        if (r.first_valid < 0) r.first_valid = e.t_arr;
        for (int64_t back : {int64_t(0), 50 * kMs, 300 * kMs, -5 * kMs}) {
            const int64_t ts = back == 0 ? e.tx : e.t_arr - back;
            const SyncEstimate::Conversion cv = s.convert(L.pod(ts));
            const int64_t conv = cv.t_comma;
            const double err = fabs(static_cast<double>(conv - ts));
            const double b = static_cast<double>(cv.bound_ns);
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
    r.model_violations = r.last.model_violations; r.tx_regressions = r.last.tx_regressions;
    return r;
}

void report(const Link& L, const Result& r) {
    printf("    %-34s drift %+6.1f ppm: first valid %.2f s, checks %ld, bad %ld, max err %.1f us, worst err/bound %.2f, steady bound max %.0f us mean %.0f us\n",
           L.name, L.drift_ppm, static_cast<double>(r.first_valid) / 1e9, r.checked, r.bad, r.max_err / 1e3, r.worst_ratio, r.bound_steady_max / 1e3,
           r.bound_steady_mean / 1e3);
}

void expect_bound(const Link& L, double seconds = 75, int64_t asym = 0) {
    const Result r = run_checked(L, seconds, asym);
    report(L, r);
    CHECK(r.first_valid >= 0);
    CHECK(r.first_valid < 1 * kSec);
    CHECK_EQ(r.bad, 0);              // zero stamps with |error| > bound
    CHECK_EQ(r.steps, 0);            // and no false alarm of any check
    CHECK_EQ(r.violations, 0);
    CHECK_EQ(r.model_violations, 0);
    CHECK_EQ(r.tx_regressions, 0);
}

}  // namespace

TEST(bound_one_sided_constant_delay) {
    for (double ppm : {0.0, 50.0, 100.0, -50.0, 180.0}) {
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
        CHECK(r.bound_steady_max < 30e3);   // and it is tight: the corridor + a few us of noise, not hundreds
    }
}

TEST(bound_symmetric_150_150_is_not_uselessly_loose) {
    for (double ppm : {0.0, 30.0, -80.0}) {
        Link a;
        a.name = "symmetric 150/150 us"; a.drift_ppm = ppm;
        expect_bound(a, 90);
        const Result r = run_checked(a, 90);
        CHECK(r.bound_steady_max < 200e3);
        CHECK(r.bound_steady_mean < 1.12 * 150e3);
    }
}

TEST(bound_covers_a_wrong_asymmetry_constant) {
    for (int64_t asym : {int64_t(500 * kUs), int64_t(-500 * kUs), int64_t(0)}) {
        for (double ppm : {0.0, 80.0}) {
            Link a;
            a.name = "asymmetryNs set wrong"; a.drift_ppm = ppm;
            expect_bound(a, 75, asym);
            const Result r = run_checked(a, 75, asym);
            if (asym != 0) CHECK(r.bound_steady_max > 400e3);   // the wrong constant is visible as a wider bound
        }
    }
    // a correct constant for a truly asymmetric link tightens the estimate and keeps the bound
    Link c;
    c.name = "asym link, constant calibrated"; c.down_min = 400 * kUs; c.up_min = 100 * kUs;
    expect_bound(c, 75, 150 * kUs);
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
        Link c;   // the specification: 2 ppm/s from t = 0 on a tight link
        c.name = "ramp 2 ppm/s tight"; c.drift_ppm = ppm - 60; c.ramp_ppm_per_s = 2.0; c.down_min = c.up_min = 10 * kUs; c.down_noise = c.up_noise = 2 * kUs;
        expect_bound(c, 60);
    }
}

TEST(bound_is_per_stamp_and_follows_the_stamps_own_time) {
    Link a;
    a.name = "per stamp"; a.drift_ppm = 20;
    SyncEstimator est;
    replay(est, make_events(a, 30), 30, [&](int64_t) {});
    const SyncEstimate s = est.estimate(30 * kSec);
    CHECK(s.valid);
    CHECK_EQ(s.bound_ns, s.bound_at(30 * kSec));
    // away from the data the bound must grow, never stay frozen; it is not convex, so a consumer takes the maximum over
    // the stamps it converts (checked here only to the extent that every evaluated stamp is covered)
    CHECK(s.bound_at(30 * kSec - 20 * kSec) > s.bound_at(30 * kSec) + 20 * kUs);
    CHECK(s.bound_at(30 * kSec + 5 * kSec) > s.bound_at(30 * kSec));
    for (int64_t ts : {30 * kSec - 300 * kMs, 30 * kSec - 7 * kSec, 30 * kSec + 50 * kMs})
        CHECK(fabs(s.offset_at(ts) - a.theta(static_cast<double>(ts))) <= static_cast<double>(s.bound_at(ts)));
    CHECK_EQ(SyncEstimate().bound_at(0), kBoundInvalid);
}

TEST(bound_of_the_first_exchange_is_true_at_once) {
    // design 5.3 start-up: one down and one up sample already bound theta: bound = (d - u) / 2 + e_q + F x age
    for (double ppm : {150.0, -150.0}) {
        Link a;
        a.drift_ppm = ppm; a.down_min = a.up_min = 20 * kUs;
        SyncEstimator est;
        const int64_t t1 = 3 * kSec, t2c = t1 + 25 * kUs, t3c = t2c + 20 * kUs, t4 = t3c + 30 * kUs;
        est.add_sync(t1, a.pod(t2c), a.pod(t3c), t4);
        const SyncEstimate e = est.estimate(t4);
        CHECK(!e.valid);   // INIT until 20 exchanges ...
        for (int64_t age : {int64_t(0), 10 * kMs, 200 * kMs, 2 * kSec}) {   // ... but the limits are already true
            double U, L;
            CHECK(e.limits(t4 + age, &U, &L));
            const double th = a.theta(static_cast<double>(t4 + age)) - e.base;
            CHECK(L <= th && th <= U);
        }
    }
}

TEST(a_crossed_exchange_is_a_violation_not_a_sample) {
    // d below u by far more than the clock readings allow: "delays are never negative" failed
    SyncEstimator est;
    est.add_sync(1 * kSec, 1 * kSec + 5000 * kSec - 300 * kUs, 1 * kSec + 5000 * kSec + 400 * kUs, 1 * kSec + 40 * kUs);
    const SyncEstimate e = est.estimate(2 * kSec);
    CHECK(!e.valid);
    CHECK_EQ(e.violations, 1);
    CHECK_EQ(e.steps, 1);
    CHECK_EQ(e.state == SyncState::Init, true);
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
    int64_t next_tick = 0;
    for (const Ev& e : make_events(a, 20)) {
        while (next_tick <= e.t_arr) { est.tick(next_tick); next_tick += 100 * kMs; }
        feed(est, e);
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

// Replay with a clock step. Detection = the estimator's epoch advanced. After it, no stamp taken after the step may be
// converted with error > bound.
struct StepOut { bool flagged = false; long late_bad = 0; long bad_before = 0; uint32_t steps = 0; bool valid_at_end = false; int64_t flag_t = 0; };

StepOut run_step(Link L, double seconds) {
    SyncEstimator est;
    StepOut o;
    int64_t next_tick = 0;
    uint32_t epoch = est.epoch();
    for (const Ev& e : make_events(L, seconds)) {
        while (next_tick <= e.t_arr) { est.tick(next_tick); next_tick += 100 * kMs; }
        feed(est, e);
        const SyncEstimate s = est.estimate(e.t_arr);
        if (s.epoch != epoch) { epoch = s.epoch; if (e.t_arr >= L.step_at && !o.flagged) { o.flagged = true; o.flag_t = e.t_arr; } }
        o.steps = s.steps;
        o.valid_at_end = s.valid;     // invalid for 60 s after the discard (check a / c set clockModelViolated), valid again after one clean window
        if (!s.valid) continue;
        for (int64_t ts : {e.tx, e.t_arr - 50 * kMs}) {
            if (ts < L.step_at && e.t_arr >= L.step_at) continue;   // a stamp from before the step converted after it: meaningless
            const SyncEstimate::Conversion cv = s.convert(L.pod(ts));
            const int64_t conv = cv.t_comma;
            const bool bad = fabs(static_cast<double>(conv - ts)) > static_cast<double>(cv.bound_ns);
            if (o.flagged && bad) o.late_bad++;
            if (!o.flagged && bad && e.t_arr < L.step_at) o.bad_before++;
        }
    }
    return o;
}

}  // namespace

TEST(clock_steps_are_discarded_and_never_published_as_converted_afterwards) {
    Rng rng(4242);
    int detected = 0, cases = 0;
    for (int64_t step : {int64_t(3 * kMs), int64_t(-3 * kMs), int64_t(200 * kUs), int64_t(-200 * kUs)}) {
        for (int variant = 0; variant < 6; variant++) {
            Link a;
            a.name = "step";
            a.seed = 100 + static_cast<uint64_t>(variant);
            a.drift_ppm = variant % 2 ? 40.0 : -20.0;
            a.step_ns = step;
            a.step_at = static_cast<int64_t>((10.0 + rng.uni() * 10.0) * 1e9);   // the estimate is invalid for 60 s after a violation: step early, run long
            // 200 us steps are only provable against a corridor narrower than the step: tight link; 3 ms against both
            if (step == 200 * kUs || step == -200 * kUs || variant >= 3) { a.down_min = a.up_min = 20 * kUs; a.down_noise = a.up_noise = 8 * kUs; }
            const StepOut o = run_step(a, 85);
            cases++;
            detected += o.flagged;
            CHECK_EQ(o.late_bad, 0);       // nothing published as converted with error > bound after the discard
            CHECK_EQ(o.bad_before, 0);
            CHECK(o.flagged);
            CHECK(o.steps >= 1 && o.steps <= 3);
            CHECK(o.valid_at_end);
            if (o.flagged) CHECK(o.flag_t - a.step_at < 300 * kMs);   // contradicted within a few SYNC / camera periods
        }
    }
    printf("    steps: %d/%d cases discarded by a violating sample or a t_tx regression\n", detected, cases);
}

TEST(a_step_smaller_than_the_corridor_is_not_provable) {
    // 200 us step against symmetric 150/150 us delays: every sample stays inside the old corridor, so nothing can
    // contradict the limits at the sample level (the camera messages are 25 ms apart: no t_tx regression either); the
    // estimator must not claim a violation it cannot prove
    Link a;
    a.name = "step inside the corridor"; a.step_ns = -200 * kUs; a.step_at = 30 * kSec;
    const StepOut o = run_step(a, 70);
    CHECK(!o.flagged);
    CHECK_EQ(o.steps, 0);
}

// ---- SyncClient: the one SYNC driver used by podlinkd and podbench -------------------------------------------------
namespace {
struct Harness {
    Link L;
    SyncClient sc{9};
    Rng rng{77};
    struct Pend { int64_t t_arr; uint32_t token; uint64_t t2, t3; };
    std::deque<Pend> inflight;
    int64_t extra_delay = 0;   // added to the response path (a slow host)
    bool standby = false;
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
            if (now % (25 * kMs) == 0 && !standby) sc.on_one_way(300, now + 150 * kUs, static_cast<uint64_t>(L.pod(now)));
            const bool sent = sc.service(now, standby, [&](uint32_t token, int64_t* t1) {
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
    CHECK(!h.last.valid && h.last.clock_model_violated);   // check a is a model violation: nothing valid for 60 s after it
    h.run(30 * kSec, 85 * kSec, true);
    CHECK(h.last.valid && !h.last.clock_model_violated);   // then one clean window
    CHECK_EQ(h.bad, 0);
}

TEST(syncclient_bursts_on_standby_to_active_and_only_then) {
    Harness h;
    h.sc.reset(0);
    h.t_end_burst = 2 * kSec;
    h.standby = true;
    h.run(0, 30 * kSec, false);                   // STANDBY: 1 Hz after the link-up burst
    const int in_standby = h.sent_normal;
    CHECK(in_standby >= 20 && in_standby <= 40);
    h.standby = false;                            // CONFIG_SET names ACTIVE
    h.t_end_burst = 32 * kSec;
    h.sent_burst = 0;
    h.run(30 * kSec, 32 * kSec, false);
    CHECK(h.sent_burst > 120 && h.sent_burst < 300);   // SyncClient itself starts the 2 s burst (podlinkd's own call is gone)
    CHECK(h.sc.counters().resets == 0);               // and it is not a discard
    h.sent_burst = h.sent_normal = 0;
    h.t_end_burst = 0;
    h.run(32 * kSec, 40 * kSec, false);
    h.sc.service(40 * kSec, false, [&](uint32_t, int64_t* p) { *p = 40 * kSec; return true; });   // a repeated "ACTIVE" is not a change
    CHECK(h.sent_normal > 8 * 15 && h.sent_normal < 8 * 26);   // 20 Hz: no burst on settings changes while already ACTIVE
    CHECK(h.last.valid);
}

TEST(syncclient_loss_and_pod_clock_fault_reset_and_burst) {
    Harness h;
    h.L.drift_ppm = 40;
    h.sc.reset(0);
    h.t_end_burst = 2 * kSec;
    h.run(0, 20 * kSec, false);
    CHECK(h.last.valid);
    // 11 s of silence (nothing delivered): LOST after 10 s, reported once, burst restarted
    int sent = 0;
    for (int64_t now = 20 * kSec; now < 31 * kSec; now += kMs)
        if (h.sc.service(now, false, [&](uint32_t, int64_t* t1) { *t1 = now; return true; }) && now > 30 * kSec) sent++;
    CHECK(!h.sc.estimate(31 * kSec).valid && h.sc.estimate(31 * kSec).state == SyncState::Lost);
    CHECK(h.sc.take_reset());
    CHECK(!h.sc.take_reset());
    CHECK(sent > 50);                             // 100 Hz burst after the loss (about 100 requests in the last second)
    // pod fault bit 9: discard, burst, flag
    Harness g;
    g.sc.reset(0);
    g.t_end_burst = 2 * kSec;
    g.run(0, 20 * kSec, false);
    CHECK(g.last.valid);
    g.sc.note_pod_clock_fault(20 * kSec);
    CHECK(g.sc.take_reset());
    const SyncEstimate e = g.sc.estimate(20 * kSec);
    CHECK(!e.valid && e.clock_model_violated && e.model_violations == 1 && e.steps == 1);
}

TEST(imu_clock_has_its_own_bound_term_and_no_default_floor) {
    // INT1 edge = true time + 80 us floor + noise: the envelope sits at the floor, so the mapping is late by the floor.
    // Uncalibrated it says so (no number is published for the floor: the 50 us placeholder is gone); calibrated, the
    // floor's centre is subtracted and its half-range is in the bound.
    Rng rng(5);
    ImuClock clk;
    CHECK_EQ(clk.bound_ns(), kBoundInvalid);
    CHECK(!clk.int1_calibrated());
    const double period_ps = 21180000.0;
    const uint32_t ticks_per_batch = 472;
    const int64_t floor_ns = 80 * kUs;
    double max_late = 0, max_late_cal = 0;
    for (int b = 0; b < 4000; b++) {
        const int64_t n = static_cast<int64_t>(b) * ticks_per_batch;
        const int64_t true_pod = 7000 * kSec + static_cast<int64_t>(static_cast<double>(n) * period_ps / 1000.0);
        clk.observe_batch(static_cast<uint32_t>(n), true_pod + floor_ns + static_cast<int64_t>(rng.expo(100 * kUs)), static_cast<uint32_t>(period_ps));
        if (b > 2000 && clk.valid()) max_late = std::max(max_late, std::fabs(static_cast<double>(clk.sample_pod_time(static_cast<uint32_t>(n), 0) - true_pod)));
    }
    CHECK(clk.valid());
    const int64_t unc = clk.bound_ns();
    CHECK(unc >= 21 * kUs && unc < 40 * kUs + clk.envelope().slack_ns());   // slack + one tick (21 us), nothing assumed for the floor
    CHECK(max_late > 60e3);                            // the floor really is in the mapping
    clk.set_int1_floor_ns(floor_ns, 4 * kUs);
    CHECK(clk.int1_calibrated());
    CHECK_EQ(clk.bound_ns(), unc + 4 * kUs);
    for (int b = 3000; b < 3010; b++) {
        const int64_t n = static_cast<int64_t>(b) * ticks_per_batch;
        const int64_t true_pod = 7000 * kSec + static_cast<int64_t>(static_cast<double>(n) * period_ps / 1000.0);
        max_late_cal = std::max(max_late_cal, std::fabs(static_cast<double>(clk.sample_pod_time(static_cast<uint32_t>(n), 0) - true_pod)));
    }
    CHECK(max_late_cal < max_late - 60e3);             // the calibrated centre is applied
    CHECK(max_late_cal <= static_cast<double>(clk.bound_ns()));
}
