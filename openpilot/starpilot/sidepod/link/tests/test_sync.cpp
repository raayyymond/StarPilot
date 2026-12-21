// Unit tests: the set-membership offset estimator (5.3) on synthetic delays, its three checks, SYNC scheduler, IMU lower
// envelope. The bound against an independent truth over millions of stamps is test_sync_oracle.cpp; the per-message
// bound checks and SyncClient tests are in test_sync_bound.cpp.
#include <math.h>

#include <algorithm>
#include <vector>

#include "../sync.hpp"
#include "synclink.hpp"
#include "test.hpp"

using namespace pl;
using namespace synclink;

TEST(sync_locks_and_bound_holds_symmetric_noise) {
    Link L;
    const std::vector<Ev> ev = make_events(L, 70);
    SyncEstimator est;
    double max_err_after_lock = 0;
    bool locked_seen = false;
    int64_t locked_at = 0;
    replay(est, ev, 70, [&](int64_t now) {
        const SyncEstimate e = est.estimate(now);
        if (e.state == SyncState::Locked && !locked_seen) { locked_seen = true; locked_at = now; }
        if (e.valid && now > 10 * kSec) {
            const double err = e.offset_at(now) - L.theta(static_cast<double>(now));
            max_err_after_lock = std::max(max_err_after_lock, fabs(err));
            CHECK(fabs(err) <= static_cast<double>(e.bound_ns));  // the bound is rigorous
        }
    });
    CHECK(locked_seen);
    CHECK(locked_at < 1 * kSec);    // 20 exchanges of the start-up burst
    const SyncEstimate e = est.estimate(70 * kSec);
    CHECK(e.state == SyncState::Locked);
    CHECK(e.bound_ns < 200 * kUs);  // half the 300 us round trip + 5 %
    CHECK(e.sigma_ns < 10 * kUs);
    CHECK(max_err_after_lock < 40 * kUs);
    printf("    symmetric: max error %.1f us, bound %lld us, sigma %lld us\n", max_err_after_lock / 1e3, static_cast<long long>(e.bound_ns / kUs),
           static_cast<long long>(e.sigma_ns / kUs));
}

TEST(sync_asymmetric_noise_and_negative_drift) {
    Link L;
    L.drift_ppm = -80;
    L.down_noise = 600 * kUs;  // busy host: heavy down delays
    L.up_noise = 20 * kUs;
    const std::vector<Ev> ev = make_events(L, 70);
    SyncEstimator est;
    double max_err = 0;
    replay(est, ev, 70, [&](int64_t now) {
        const SyncEstimate e = est.estimate(now);
        if (e.valid && now > 12 * kSec) {
            const double err = e.offset_at(now) - L.theta(static_cast<double>(now));
            max_err = std::max(max_err, fabs(err));
            CHECK(fabs(err) <= static_cast<double>(e.bound_ns));
        }
    });
    const SyncEstimate e = est.estimate(70 * kSec);
    CHECK(e.state == SyncState::Locked);
    CHECK(max_err < 80 * kUs);
    printf("    asymmetric noise: max error %.1f us, bound %lld us\n", max_err / 1e3, static_cast<long long>(e.bound_ns / kUs));
}

TEST(sync_constant_asymmetry_is_invisible_but_inside_bound_and_correctable) {
    Link L;
    L.down_min = 250 * kUs;
    L.up_min = 150 * kUs;  // min down - min up = 100 us -> estimate off by 50 us
    const std::vector<Ev> ev = make_events(L, 40);
    SyncEstimator est;
    replay(est, ev, 40, [&](int64_t) {});
    SyncEstimate e = est.estimate(40 * kSec);
    const double err = e.offset_at(40 * kSec) - L.theta(40e9);
    CHECK_NEAR(err, 50e3, 15e3);
    CHECK(fabs(err) <= static_cast<double>(e.bound_ns));  // the bound includes whatever asymmetry the data shows
    // with the calibrated asymmetry the error disappears (and the bound grows by it: the proof does not know the calibration)
    SyncEstimator est2;
    est2.set_asymmetry_ns(50000);
    replay(est2, ev, 40, [&](int64_t) {});
    const SyncEstimate e2 = est2.estimate(40 * kSec);
    CHECK_NEAR(e2.offset_at(40 * kSec) - L.theta(40e9), 0, 15e3);
    CHECK(e2.bound_ns >= e.bound_ns + 49000);
    CHECK(fabs(e2.offset_at(40 * kSec) - L.theta(40e9)) <= static_cast<double>(e2.bound_ns));
}

TEST(sync_detects_a_clock_step) {
    Link L;
    L.step_at = 40 * kSec;
    L.step_ns = 3 * kMs;
    const std::vector<Ev> ev = make_events(L, 80);
    SyncEstimator est;
    int64_t first_init_after = -1;
    SyncState last = SyncState::Init;
    replay(est, ev, 80, [&](int64_t now) {
        const SyncEstimate e = est.estimate(now);
        if (now > L.step_at && e.state == SyncState::Init && last != SyncState::Init && first_init_after < 0) first_init_after = now;
        last = e.state;
        if (e.valid && now > 70 * kSec) CHECK(fabs(e.offset_at(now) - L.theta(static_cast<double>(now))) <= static_cast<double>(e.bound_ns));
    });
    const SyncEstimate e = est.estimate(80 * kSec);
    CHECK_EQ(e.steps, 1);
    CHECK_EQ(e.violations, 1);
    CHECK(first_init_after > 0 && first_init_after < L.step_at + 300 * kMs);   // the first up sample after the step (ticks are 100 ms apart)
    CHECK(e.state == SyncState::Locked);
    CHECK_NEAR(e.offset_at(80 * kSec) - L.theta(80e9), 0, 40e3);
}

TEST(sync_gap_holdover_then_lost_then_relock) {
    Link L;
    L.gap_from = 40 * kSec;
    L.gap_to = 46 * kSec;  // 6 s without samples: holdover
    const std::vector<Ev> ev = make_events(L, 60);
    SyncEstimator est;
    bool saw_holdover = false;
    int64_t bound_at_start = 0, bound_late = 0;
    replay(est, ev, 60, [&](int64_t now) {
        const SyncEstimate e = est.estimate(now);
        if (now == 40 * kSec + 100 * kMs) bound_at_start = e.bound_ns;
        if (e.state == SyncState::Holdover) {
            saw_holdover = true;
            bound_late = e.bound_ns;
            CHECK(e.valid);
            CHECK(fabs(e.offset_at(now) - L.theta(static_cast<double>(now))) <= static_cast<double>(e.bound_ns));  // extrapolated, still bounded
        }
        if (now > 55 * kSec) CHECK(e.state == SyncState::Locked);
    });
    CHECK(saw_holdover);
    CHECK(bound_late > bound_at_start);  // the bound grew during holdover
    CHECK(bound_late < 600 * kUs);       // design 5.3: about 0.5 ms after 6-7 s without samples on a 300 us corridor
    // a 15 s gap -> LOST, not valid, epoch advances; fresh samples bring it back through INIT to LOCKED
    Link L2;
    L2.gap_from = 30 * kSec;
    L2.gap_to = 45 * kSec;
    const std::vector<Ev> ev2 = make_events(L2, 70);
    SyncEstimator est2;
    bool lost = false;
    uint32_t epoch0 = 0;
    replay(est2, ev2, 70, [&](int64_t now) {
        const SyncEstimate e = est2.estimate(now);
        if (now == 29 * kSec) epoch0 = e.epoch;
        if (e.state == SyncState::Lost) { lost = true; CHECK(!e.valid); CHECK_EQ(e.bound_ns, kBoundInvalid); }
        if (now > 62 * kSec) CHECK(e.state == SyncState::Locked && e.valid);
    });
    CHECK(lost);
    CHECK(est2.estimate(70 * kSec).epoch > epoch0);
}

TEST(sync_new_session_resets) {
    Link L;
    SyncEstimator est;
    replay(est, make_events(L, 20), 20, [&](int64_t) {});
    CHECK(est.estimate(20 * kSec).valid);
    const uint32_t ep = est.epoch();
    est.reset();
    const SyncEstimate e = est.estimate(20 * kSec);
    CHECK(e.state == SyncState::Init && !e.valid && e.exchanges == 0);
    CHECK_EQ(e.bound_ns, kBoundInvalid);
    CHECK(e.epoch == ep + 1);
}

TEST(sync_init_needs_20_exchanges) {
    Link L;
    SyncEstimator est;
    // 10 exchanges: INIT even though the limits already exist
    for (int i = 0; i < 10; i++) {
        const int64_t t1 = i * 40 * kMs;
        est.add_sync(t1, L.pod(t1 + 200 * kUs), L.pod(t1 + 220 * kUs), t1 + 400 * kUs);
    }
    est.tick(2 * kSec);
    SyncEstimate e = est.estimate(2 * kSec);
    CHECK(e.state == SyncState::Init && !e.valid);
    for (int i = 10; i < 25; i++) {
        const int64_t t1 = i * 40 * kMs;
        est.add_sync(t1, L.pod(t1 + 200 * kUs), L.pod(t1 + 220 * kUs), t1 + 400 * kUs);
    }
    est.tick(1100 * kMs);
    est.tick(1200 * kMs);
    e = est.estimate(1200 * kMs);
    CHECK(e.state == SyncState::Locked && e.valid);
}

TEST(sync_phase_beat_randomised_period_removes_bias) {
    // The host polls every 125 us: a SYNC request waits until the next slot. With an exactly periodic request the
    // wait drifts slowly (a beat of ~15 s) and the bin minima inherit it; random periods sample every phase.
    auto run = [](bool random_period, double* max_err, double* mean_abs) {
        Link L;
        L.random_period = random_period;
        L.beat_grid_ns = 125001.0;  // 125.001 us: a few ppm off the 400 microframes of a 50 ms period
        L.down_noise = 5 * kUs;
        L.up_noise = 5 * kUs;
        SyncEstimator est;
        double sum = 0;
        int n = 0;
        *max_err = 0;
        replay(est, make_events(L, 120), 120, [&](int64_t now) {
            const SyncEstimate e = est.estimate(now);
            if (e.valid && now > 20 * kSec) {
                const double err = fabs(e.offset_at(now) - L.theta(static_cast<double>(now)));
                *max_err = std::max(*max_err, err);
                sum += err;
                n++;
            }
        });
        *mean_abs = sum / n;
    };
    double max_r, mean_r, max_f, mean_f;
    run(true, &max_r, &mean_r);
    run(false, &max_f, &mean_f);
    printf("    phase beat: random period max %.1f us (mean %.1f); fixed 50 ms max %.1f us (mean %.1f)\n", max_r / 1e3, mean_r / 1e3,
           max_f / 1e3, mean_f / 1e3);
    // the polling wait is a one-sided delay of up to 125 us on the down path; with random phases the minimum over a
    // bin removes almost all of it; with a fixed period it does not
    // (the estimate is the centre of the feasible interval, not a fit through bin mid-points: a one-sided wait of up to
    // 125 us leaves the centre off by up to half of what the minima still contain; the old fit averaged it down to 20 us)
    CHECK(max_r < 40e3);
    CHECK(max_f > 2 * max_r);
}

TEST(sync_conversion_inverts_and_starts_from_as_of) {
    Link L;
    SyncEstimator est;
    replay(est, make_events(L, 30), 30, [&](int64_t) {});
    const SyncEstimate e = est.estimate(30 * kSec);
    CHECK(e.valid);
    for (int64_t back : {int64_t(0), 50 * kMs, 300 * kMs, 2 * kSec, -5 * kMs}) {
        const int64_t tc = 30 * kSec - back;
        CHECK_NEAR(static_cast<double>(e.pod_to_comma(e.comma_to_pod(tc))), static_cast<double>(tc), 2);   // the fixed point inverts the map
    }
    // an estimate that was never fitted does not trap on absurd stamps
    SyncEstimate none;
    (void)none.pod_to_comma(INT64_MAX);
    CHECK_EQ(none.bound_at(0), kBoundInvalid);
}

TEST(sync_pair_limit_signs_and_numbers) {
    const double K = 3e-6, eq = 100;
    SyncSample up{0, -50, false}, dn{1 * kSec, 150, true};   // theta = 50 ns: u = theta - 100, d = theta + 100
    double v = 0;
    // forward extrapolation to t = 2 s: w_q = 2, w_p = -1: q (positive weight) down, p (negative weight) up -> an upper limit
    CHECK_EQ(sync_pair_limit(up, dn, 2 * kSec, K, eq, &v), 1);
    CHECK_NEAR(v, 350.0 + 3000.0 + 300.0, 1e-6);      // -1 * (-50) + 2 * 150, (K/2) * 2 s * 1 s in ns, e_q * (1 + 2)
    // the mirror pair (older down, newer up) gives a lower limit there, and no upper limit
    SyncSample dn0{0, 150, true}, up1{1 * kSec, -50, false};
    CHECK_EQ(sync_pair_limit(dn0, up1, 2 * kSec, K, eq, &v), -1);
    CHECK_NEAR(v, -1 * 150 + 2 * (-50) - 3000.0 - 300.0, 1e-6);
    // interpolation between two down samples: an upper limit; between a down and an up sample: none
    SyncSample dn2{1 * kSec, 140, true};
    CHECK_EQ(sync_pair_limit(dn0, dn2, 500 * kMs, K, eq, &v), 1);
    CHECK_NEAR(v, 0.5 * 150 + 0.5 * 140 + 0.5 * K * 0.5e9 * 0.5e9 / 1e9 + 100.0, 1e-6);
    CHECK_EQ(sync_pair_limit(dn0, up1, 500 * kMs, K, eq, &v), 0);
    // a baseline under 1 ms gives nothing
    SyncSample close{500 * kUs, 140, true};
    CHECK_EQ(sync_pair_limit(dn0, close, 700 * kUs, K, eq, &v), 0);
}

TEST(sync_check_a_sample_outside_the_limits_discards_the_estimate) {
    Link L;
    const std::vector<Ev> ev = make_events(L, 20);
    SyncEstimator est;
    replay(est, ev, 20, [&](int64_t) {});
    SyncEstimate e = est.estimate(20 * kSec);
    CHECK(e.valid);
    CHECK_EQ(e.steps, 0);
    const uint32_t ep = e.epoch;
    // an up sample 5 ms above the truth (a forward pod clock step) contradicts the upper limits
    est.add_up(20 * kSec + 10 * kMs, L.pod(20 * kSec + 9 * kMs) + 5 * kMs);
    e = est.estimate(20 * kSec + 10 * kMs);
    CHECK_EQ(e.violations, 1);
    CHECK_EQ(e.steps, 1);
    CHECK(e.epoch > ep);
    CHECK(!e.valid && e.state == SyncState::Init);
    // a down sample 5 ms below it (a backward step) contradicts the lower limits
    SyncEstimator est2;
    replay(est2, ev, 20, [&](int64_t) {});
    est2.add_down(20 * kSec + 10 * kMs, L.pod(20 * kSec + 10 * kMs + 150 * kUs) - 5 * kMs);
    CHECK_EQ(est2.estimate(20 * kSec + 11 * kMs).violations, 1);
    // the limits themselves must not cry wolf on honest samples (all of the above is in the oracle at scale)
    SyncEstimator est3;
    replay(est3, ev, 20, [&](int64_t) {});
    CHECK_EQ(est3.estimate(20 * kSec).violations, 0);
}

TEST(sync_check_b_t_tx_regression_discards_the_estimate) {
    Link L;
    const std::vector<Ev> ev = make_events(L, 15);
    SyncEstimator est;
    replay(est, ev, 15, [&](int64_t) {});
    CHECK_EQ(est.estimate(15 * kSec).tx_regressions, 0);
    est.add_up(15 * kSec + 2 * kMs, L.pod(15 * kSec) + 1000);          // a stamp after the newest
    est.add_up(15 * kSec + 4 * kMs, L.pod(15 * kSec) - 2 * kMs);       // 2 ms below the one before: the pod clock stepped back
    const SyncEstimate e = est.estimate(15 * kSec + 4 * kMs);
    CHECK_EQ(e.tx_regressions, 1);
    CHECK_EQ(e.steps, 1);
    CHECK(!e.valid && e.state == SyncState::Init);
    // equal stamps (quantised clock) are not a regression
    SyncEstimator est2;
    est2.add_up(1 * kSec, 5 * kSec);
    est2.add_up(1 * kSec + kMs, 5 * kSec);
    CHECK_EQ(est2.estimate(2 * kSec).tx_regressions, 0);
}

TEST(sync_check_c_model_violation_flag_and_pair_slopes) {
    Link L;
    SyncEstimator est;
    replay(est, make_events(L, 15), 15, [&](int64_t) {});
    SyncEstimate e = est.estimate(15 * kSec);
    CHECK(!e.clock_model_violated && e.valid);
    est.note_model_violation(15 * kSec);                      // pod fault bit 9
    e = est.estimate(15 * kSec + kSec);
    CHECK_EQ(e.model_violations, 1);
    CHECK_EQ(e.steps, 1);
    CHECK(e.clock_model_violated && !e.valid);
    CHECK(est.estimate(15 * kSec + 59 * kSec).clock_model_violated);
    CHECK(!est.estimate(15 * kSec + 61 * kSec).clock_model_violated);   // 60 s, then clean
    // a constant 250 ppm offset (beyond F = 200 ppm): the pair slopes prove it within a few seconds
    Link bad;
    bad.drift_ppm = 250;
    SyncEstimator est2;
    replay(est2, make_events(bad, 30), 30, [&](int64_t) {});
    CHECK(est2.estimate(30 * kSec).model_violations >= 1);
    // 190 ppm (inside the algorithm's margin, beyond the specified 150) is not a violation
    Link ok;
    ok.drift_ppm = 190;
    SyncEstimator est3;
    replay(est3, make_events(ok, 30), 30, [&](int64_t) {});
    const SyncEstimate e3 = est3.estimate(30 * kSec);
    CHECK_EQ(e3.model_violations, 0);
    CHECK_EQ(e3.steps, 0);
    CHECK(e3.valid);
}

namespace {
// A conversion as a consumer does it (PL_LEGACY_API: the pre-fix estimator, which has only pod_to_comma + bound_at: the repro run).
bool conv_of(const SyncEstimate& e, int64_t pod, int64_t* t, int64_t* b) {
#ifdef PL_LEGACY_API
    *t = e.pod_to_comma(pod);
    *b = e.bound_at(*t);
    return *b != kBoundInvalid;
#else
    const SyncEstimate::Conversion c = e.convert(pod);
    *t = c.t_comma; *b = c.bound_ns;
    return c.ok;
#endif
}
}  // namespace

// A backward pod clock step seen first as a t_tx regression (check b) must start the 60 s hold like checks a and c: without it
// the estimate re-locks in about 0.2 s and a frame stamped BEFORE the step that arrives after the re-lock converts 3 ms wrong
// with a bound of tens of microseconds.
TEST(sync_check_b_starts_the_hold_and_a_pre_step_frame_is_never_converted_wrong) {
    Link L;                                             // the pod clock as it was before the step
    Link L2 = L; L2.step_at = 20 * kSec + 3 * kMs; L2.step_ns = -3 * kMs;
    const std::vector<Ev> ev = make_events(L2, 40);
    SyncEstimator est;
    int64_t next_tick = 0;
    size_t i = 0;
    for (; i < ev.size() && ev[i].t_arr < 20 * kSec; i++) {
        while (next_tick <= ev[i].t_arr) { est.tick(next_tick); next_tick += 100 * kMs; }
        feed(est, ev[i]);
    }
    CHECK(est.estimate(20 * kSec).valid);
    const int64_t pre_step_ts = 20 * kSec - 50 * kMs;   // an event just before the step; its pod stamp is on the OLD clock
    const int64_t pre_step_pod = L.pod(pre_step_ts);
    est.add_up(20 * kSec + 2 * kMs, L.pod(20 * kSec) + 1000);
    est.add_up(20 * kSec + 4 * kMs, L.pod(20 * kSec) + 1000 - 2 * kMs);   // below the stamp before it: the pod clock stepped back
    CHECK_EQ(est.estimate(20 * kSec + 4 * kMs).tx_regressions, 1);
    long valid_in_hold = 0, wrong = 0, converted = 0;
    for (; i < ev.size(); i++) {
        if (ev[i].t_arr <= 20 * kSec + 4 * kMs) continue;
        while (next_tick <= ev[i].t_arr) {
            est.tick(next_tick);
            if (next_tick > 20 * kSec + 4 * kMs && next_tick < 20 * kSec + 55 * kSec) {
                const SyncEstimate e = est.estimate(next_tick);
                if (e.valid) valid_in_hold++;
                int64_t t, b;
                if (conv_of(e, pre_step_pod, &t, &b)) {
                    converted++;
                    if (fabs(static_cast<double>(t - pre_step_ts)) > static_cast<double>(b)) {
                        if (!wrong) printf("    first wrong: now %.3f s err %lld ns bound %lld ns\n", static_cast<double>(next_tick) / 1e9, static_cast<long long>(t - pre_step_ts), static_cast<long long>(b));
                        wrong++;
                    }
                }
            }
            next_tick += 100 * kMs;
        }
        feed(est, ev[i]);
    }
    printf("    after a 3 ms backward step: %ld ticks with a valid estimate, %ld conversions of a pre-step stamp, %ld outside their bound\n", valid_in_hold, converted, wrong);
    CHECK_EQ(valid_in_hold, 0L);                         // (i) no conversion is offered during the hold
    CHECK_EQ(wrong, 0L);                                 // (ii) a pre-step stamp is never converted with an error above its bound
    CHECK(est.estimate(20 * kSec + 4 * kMs).clock_model_violated);
}

TEST(sync_old_stamps_convert_with_a_true_bound_up_to_the_window_and_are_invalid_beyond) {
    // the reviewer's two cases: stamp 2 s old on a 10 / 10 us link (error 70.7 us, bound 11.1 us before the fix) and stamps up to 10 s old on 150 / 150
    // (error 1.21 ms, bound 0.40 ms). Every age from 0.1 s to 59 s, at every 100 ms tick from 20 s on.
    for (int tight = 0; tight < 2; tight++) {
        Link L;
        L.drift_ppm = -60; L.ramp_ppm_per_s = 2.0;
        L.seed = 5 + static_cast<uint64_t>(tight);
        if (tight) { L.down_min = L.up_min = 10 * kUs; L.down_noise = L.up_noise = 2 * kUs; }
        SyncEstimator est;
        long n = 0, bad = 0, invalid = 0;
        double worst = 0;
        replay(est, make_events(L, 80), 80, [&](int64_t now) {
            if (now < 20 * kSec) return;
            const SyncEstimate e = est.estimate(now);
            if (!e.valid) return;
            for (double age : {0.1, 1.0, 2.0, 3.0, 5.0, 7.0, 10.0, 20.0, 40.0, 59.0}) {
                const int64_t ts = now - static_cast<int64_t>(age * 1e9);
                int64_t t, b;
                if (!conv_of(e, L.pod(ts), &t, &b)) { invalid++; continue; }
                const double err = fabs(static_cast<double>(t - ts));
                n++;
                if (err > static_cast<double>(b)) bad++;
                worst = std::max(worst, err / static_cast<double>(b));
            }
        });
        printf("    old stamps (%s): %ld conversions, %ld outside the bound, worst error / bound %.3f, %ld published invalid\n", tight ? "10/10" : "150/150", n, bad, worst, invalid);
        CHECK(n > 4000);
        CHECK_EQ(bad, 0L);
        CHECK_EQ(invalid, 0L);
    }
#ifndef PL_LEGACY_API
    // beyond the window (60 s) and for absurd stamps: INVALID, never a number with a bound
    Link L;
    SyncEstimator est;
    replay(est, make_events(L, 90), 90, [&](int64_t) {});
    const SyncEstimate e = est.estimate(90 * kSec);
    CHECK(e.valid);
    CHECK(e.convert(L.pod(90 * kSec - 59 * kSec)).ok);
    const SyncEstimate::Conversion old = e.convert(L.pod(90 * kSec - 61 * kSec));
    CHECK(!old.ok && old.bound_ns == kBoundInvalid);
    CHECK(!e.convert(INT64_MAX).ok);
    CHECK(!e.convert(INT64_MIN).ok);
    CHECK(!e.convert(L.pod(90 * kSec + 61 * kSec)).ok);
    CHECK(!SyncEstimate().convert(5 * kSec).ok);
    // the published bound includes the residual: at a normal stamp it is at most 2 ns of it
    const SyncEstimate::Conversion c = e.convert(L.pod(90 * kSec - 300 * kMs));
    CHECK(c.ok && fabs(c.residual_ns) <= SyncEstimate::kConvergedNs);
    CHECK(c.bound_ns >= static_cast<int64_t>(ceil((fabs(c.residual_ns) + kBoundSlackNs) / (1.0 - e.F))));
#endif
}

TEST(sync_check_a_sets_clock_model_violated_and_the_estimate_is_not_valid_for_60_s) {
    Link L;
    const std::vector<Ev> ev = make_events(L, 20);
    SyncEstimator est;
    replay(est, ev, 20, [&](int64_t) {});
    CHECK(est.estimate(20 * kSec).valid && !est.estimate(20 * kSec).clock_model_violated);
    est.add_up(20 * kSec + 10 * kMs, L.pod(20 * kSec + 9 * kMs) + 5 * kMs);   // a sample outside the limits: check a
    SyncEstimate e = est.estimate(20 * kSec + 10 * kMs);
    CHECK_EQ(e.violations, 1);
    CHECK(e.clock_model_violated);
    CHECK(!e.valid && e.bound_ns == kBoundInvalid);
    CHECK(est.estimate(20 * kSec + 59 * kSec).clock_model_violated);
    CHECK(!est.estimate(20 * kSec + 61 * kSec).clock_model_violated);
    // limits that cross (an exchange that contradicts the others) are check a too
    SyncEstimator est2;
    replay(est2, ev, 20, [&](int64_t) {});
    est2.add_down(20 * kSec + 10 * kMs, L.pod(20 * kSec + 10 * kMs + 150 * kUs) - 5 * kMs);
    e = est2.estimate(20 * kSec + 11 * kMs);
    CHECK_EQ(e.violations, 1);
    CHECK(e.clock_model_violated && !e.valid);
}

TEST(sync_estimate_stays_invalid_while_the_model_is_broken_and_for_60_s_after_the_last_violation) {
    // (1) a pod fault bit 9 at t0 on a healthy link: nothing is valid until t0 + 60 s, the first valid estimate is then built from a window that
    // starts after the violation (every violation discards the window): the clearing rule is "60 s after the LAST violation", nothing shorter.
    Link L;
    const int64_t t0 = 15 * kSec;
    SyncEstimator est;
    bool noted = false;
    int64_t first_valid = -1;
    for (const Ev& e : make_events(L, 100)) {
        if (!noted && e.t_arr >= t0) { est.note_model_violation(e.t_arr); noted = true; }
        feed(est, e);
        if (!noted) continue;
        const SyncEstimate s = est.estimate(e.t_arr);
        if (s.valid && first_valid < 0) first_valid = e.t_arr;
    }
    CHECK(first_valid >= t0 + 60 * kSec && first_valid <= t0 + 62 * kSec);
    // (2) a constant 210 ppm offset on a 10 / 10 link (beyond F): once check c has fired, no estimate is valid for as long as the offset lasts
    Link bad;
    bad.drift_ppm = 210; bad.down_min = bad.up_min = 10 * kUs; bad.down_noise = bad.up_noise = 2 * kUs;
    SyncEstimator est2;
    long valid_after = 0, flagged = 0;
    bool seen = false;
    for (const Ev& e : make_events(bad, 90)) {
        feed(est2, e);
        const SyncEstimate s = est2.estimate(e.t_arr);
        if (s.clock_model_violated) seen = true;
        if (seen) { flagged++; if (s.valid) valid_after++; }
    }
    CHECK(seen);
    CHECK(flagged > 1000);
    CHECK_EQ(valid_after, 0L);
}

TEST(sync_memory_and_work_are_bounded) {
    Link L;
    L.cam_rate_hz = 300;
    SyncEstimator est;
    replay(est, make_events(L, 130), 130, [&](int64_t) {});
    const SyncEstimate e = est.estimate(130 * kSec);
    CHECK(e.npairs <= SyncEstimate::kMaxPairs && e.nsingles <= SyncEstimate::kMaxSingles);
    CHECK(e.npairs > 0 && e.nsingles > 0);
    CHECK(e.bins_held <= 121);          // 120 bins of 0.5 s, whatever the message rate
    CHECK(sizeof(SyncEstimate) < 2560);       // 24 pairs + 32 singles (singles carry the older sample of every pair)
    CHECK(sizeof(SyncEstimator) < 26624);
    printf("    estimator %zu bytes, estimate %zu bytes, %d pairs + %d singles, %u bins\n", sizeof(SyncEstimator), sizeof(SyncEstimate), e.npairs,
           e.nsingles, e.bins_held);
}

TEST(sync_schedule_is_random_in_range) {
    SyncSchedule s(42);
    int64_t sum = 0, mn = INT64_MAX, mx = 0;
    std::vector<int64_t> v;
    for (int i = 0; i < 2000; i++) { const int64_t x = s.next_interval_ns(SyncSchedule::Normal); v.push_back(x); sum += x; mn = std::min(mn, x); mx = std::max(mx, x); }
    CHECK(mn >= 40 * kMs && mx <= 60 * kMs);
    CHECK_NEAR(static_cast<double>(sum) / 2000, 50e6, 1e6);
    CHECK(std::adjacent_find(v.begin(), v.end(), std::not_equal_to<int64_t>()) != v.end());
    for (int i = 0; i < 100; i++) { const int64_t b = s.next_interval_ns(SyncSchedule::Burst); CHECK(b >= 5 * kMs && b <= 15 * kMs); }
    for (int i = 0; i < 100; i++) { const int64_t b = s.next_interval_ns(SyncSchedule::Standby); CHECK(b >= 900 * kMs && b <= 1100 * kMs); }
    CHECK(SyncEstimator::up_eligible(1024));
    CHECK(!SyncEstimator::up_eligible(1025));
}

// First fit of the IMU clock: the batches span >= 1 s of sensor time AND the newest 1 s bin holds >= 20 batches (a one-sample bin has a raw INT1
// latency as its "minimum": thousands of ppm of slope error). Afterwards a refit every 20th batch.
namespace {
struct ImuSim {
    static constexpr double period_ps = 21180000.0;
    uint32_t ticks_per_batch = 944;   // about 20 ms
    ImuClock clk;
    int b = 0;
    static int64_t truth(int64_t n) { return 7000 * kSec + static_cast<int64_t>(static_cast<double>(n) * period_ps / 1000.0); }
    // one batch with the given INT1 latency (ns)
    void step(int64_t latency) {
        const int64_t n = static_cast<int64_t>(b) * ticks_per_batch;
        clk.observe_batch(static_cast<uint32_t>(n), truth(n) + latency, static_cast<uint32_t>(period_ps));
        b++;
    }
};
}  // namespace

TEST(imu_clock_first_fit_needs_one_second_and_twenty_batches_in_the_newest_bin) {
    ImuSim s;
    int first_valid = -1;
    for (int i = 0; i < 200; i++) {
        s.step(30 * kUs);
        if (first_valid < 0 && s.clk.valid()) first_valid = i;
    }
    // bin 1 begins at tick 47214 (1 s / 21.18 us): batch 51 is its first, batch 70 its 20th
    CHECK_EQ(first_valid, 70);
    s.clk.reset();
    CHECK(!s.clk.valid());
    // after a reset the rule starts over from the new first batch
    s.b = 0;
    int again = -1;
    for (int i = 0; i < 200; i++) { s.step(30 * kUs); if (again < 0 && s.clk.valid()) again = i; }
    CHECK_EQ(again, 70);
}

TEST(imu_clock_one_late_sample_at_the_start_of_bin_two_does_not_spoil_the_first_fit) {
    Rng rng(5);
    ImuSim s;
    double worst = 0;
    for (int i = 0; i < 90; i++) {
        // batch 51 (the first of bin 2) is 600 us late, the others 20 us + noise
        const int64_t lat = i == 51 ? 600 * kUs : 20 * kUs + static_cast<int64_t>(rng.expo(40 * kUs));
        s.step(lat);
        if (s.clk.valid()) {
            // error over the whole span already seen, against the line "truth + 20 us"
            for (int k = 0; k <= i; k += 5) {
                const int64_t n = static_cast<int64_t>(k) * s.ticks_per_batch;
                const double est = static_cast<double>(s.clk.sample_pod_time(static_cast<uint32_t>(n), 0));
                worst = std::max(worst, fabs(est - static_cast<double>(ImuSim::truth(n) + 20 * kUs)));
            }
            // the reported bound covers what the fit can be off by
            CHECK(static_cast<double>(s.clk.bound_ns()) >= worst - 20e3);
        }
    }
    CHECK(s.clk.valid());
    printf("    imu first fit with a late sample at the start of bin 2: worst error %.1f us\n", worst / 1e3);
    CHECK(worst < 150e3);
}

// A supported batch period of 100 ms has only 10 batches per 1 s bin, one of 5 ms has 200: the "well populated" test must work for both.
TEST(imu_clock_first_fit_at_100_ms_and_5_ms_batches) {
    {
        ImuSim s;
        s.ticks_per_batch = 4721;   // ~100 ms
        int first_valid = -1;
        for (int i = 0; i < 100; i++) { s.step(30 * kUs); if (first_valid < 0 && s.clk.valid()) first_valid = i; }
        CHECK(first_valid > 0 && first_valid <= 16);     // 1 s of data, then 0.4 s of batches in the newest bin (the 5th)
        CHECK(s.clk.valid());
        CHECK(s.clk.envelope().fit_good_bins() >= 3);   // and the same test calls the later bins well populated: the extra bound term goes away
    }
    {
        ImuSim s;
        s.ticks_per_batch = 236;    // ~5 ms
        int first_valid = -1;
        for (int i = 0; i < 600; i++) { s.step(30 * kUs); if (first_valid < 0 && s.clk.valid()) first_valid = i; }
        CHECK(first_valid >= 200 && first_valid <= 260);   // 1 s = 200 batches, then 20 in the newest bin
    }
}

TEST(imu_clock_bound_for_a_fit_from_two_bins_is_not_one_tick) {
    Rng rng(9);
    ImuSim s;
    for (int i = 0; i < 75; i++) s.step(20 * kUs + static_cast<int64_t>(rng.expo(150 * kUs)));
    CHECK(s.clk.valid());
    CHECK(s.clk.envelope().fit_good_bins() < 3);
    CHECK(s.clk.bound_ns() > 4 * 21180);   // the latency spread of the newest bin (hundreds of us) is in it, not the tick alone
    // with three or more bins and a long run the extra term goes away
    for (int i = 0; i < 400; i++) s.step(20 * kUs + static_cast<int64_t>(rng.expo(150 * kUs)));
    CHECK(s.clk.envelope().fit_good_bins() >= 3);
    CHECK(s.clk.bound_ns() < 400 * kUs);
}

TEST(imu_lower_envelope_tick_clock) {
    // sensor ticks of 21.18 us, pod clock 30 ppm slow against the sensor's idea of time; INT edge late by 20 us + noise
    Rng rng(99);
    const double period_ps = 21180000.0;
    const double pod_per_sensor = 1.0 + 30e-6;
    const int64_t t0_pod = 7000 * kSec;
    ImuClock clk;
    const uint32_t ticks_per_batch = 472;  // about 10 ms
    const uint32_t tick0 = 0xFFFFFFFFu - 100000u;  // wraps during the run
    auto true_pod = [&](int64_t ticks) {
        return t0_pod + static_cast<int64_t>(static_cast<double>(ticks) * period_ps / 1000.0 * pod_per_sensor);
    };
    double max_err = 0;
    for (int b = 0; b < 6000; b++) {  // 60 s of 10 ms batches
        const int64_t n = static_cast<int64_t>(b) * ticks_per_batch;
        const uint32_t tick = tick0 + static_cast<uint32_t>(n);
        const int64_t t_int = true_pod(n) + 20 * kUs + static_cast<int64_t>(rng.expo(150 * kUs));
        clk.observe_batch(tick, t_int, static_cast<uint32_t>(period_ps));
        if (b > 3000 && clk.valid()) {
            const int64_t back = 5 * ticks_per_batch;  // a sample 5 batches earlier
            const int64_t est = clk.sample_pod_time(tick - static_cast<uint32_t>(back), 0);
            max_err = std::max(max_err, fabs(static_cast<double>(est - true_pod(n - back))));
        }
    }
    // one-sided: the estimate is never earlier than the truth by more than the fit noise, and lags it by about the
    // smallest delay (20 us)
    printf("    imu envelope: max error %.1f us\n", max_err / 1e3);
    CHECK(max_err < 80e3);
    CHECK(clk.valid());
    CHECK_NEAR(clk.envelope().beta(), pod_per_sensor, 5e-6);
}

TEST(tick_unwrapper_handles_wrap) {
    TickUnwrapper u;
    CHECK_EQ(u.unwrap(0xFFFFFF00u), 0xFFFFFF00ll);
    CHECK_EQ(u.unwrap(0xFFFFFFF0u), 0xFFFFFFF0ll);
    CHECK_EQ(u.unwrap(0x00000010u), 0x100000010ll);
    CHECK_EQ(u.unwrap(0x00000005u), 0x100000005ll);  // slightly backward is fine
    CHECK_EQ(u.unwrap(0x00001000u), 0x100001000ll);
}

TEST(estimator_reports_closed_bins_raw) {
    SyncEstimator est;
    // 10 s of exchanges at 20 ms: d = theta + 150 us (+ spread), u = theta - 150 us; theta = 1e12 ns constant
    const int64_t theta = 1000 * kSec;
    SyncEstimator::BinRecord got[64];
    size_t ngot = 0;
    for (int64_t t = 0; t < 10 * kSec; t += 20 * kMs) {
        const int64_t j = (t / (20 * kMs)) % 7 * kUs;
        est.add_sync(t, t + theta + 150 * kUs + j, t + theta + 170 * kUs, t + 320 * kUs + j);
        est.tick(t);
        SyncEstimator::BinRecord tmp[16];
        const size_t k = est.drain_bins(tmp, 16);
        for (size_t i = 0; i < k && ngot < 64; i++) got[ngot++] = tmp[i];
    }
    CHECK(ngot >= 15);
    bool idx_increasing = true, all_acc = true, counts_ok = true;
    for (size_t i = 0; i < ngot; i++) {
        if (i && got[i].idx <= got[i - 1].idx) idx_increasing = false;
        all_acc = all_acc && got[i].accepted && !got[i].violation;   // accepted = the bin holds both a down and an up winner
        if (!got[i].has_d || !got[i].has_u || got[i].nd < 20 || got[i].nu < 20) counts_ok = false;
        CHECK_EQ(got[i].t_start_ns, got[i].idx * 500 * kMs);
        CHECK(got[i].dd - 0 >= theta);   // raw, not detrended: d is above the true offset
        CHECK(got[i].uu <= theta);       // and u below it
    }
    CHECK(idx_increasing);
    CHECK(all_acc);
    CHECK(counts_ok);
    CHECK_EQ(est.drain_bins(got, 64), 0u);   // each bin is reported once
}
