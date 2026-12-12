// Unit tests: the offset / drift estimator (5.3) on synthetic delays, SYNC scheduler, IMU lower envelope.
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

// A synthetic link: pod clock = comma clock + theta(t), theta(t) = offset0 + drift * t (+ steps).
struct Sim {
    double drift_ppm = 30;
    int64_t offset0 = 5000 * kSec;
    int64_t down_min = 150 * kUs, up_min = 150 * kUs;       // floor of one-way delay
    double down_noise = 100 * kUs, up_noise = 100 * kUs;    // mean of the exponential excess delay
    bool random_period = true;
    int64_t fixed_period = 50 * kMs;
    double beat_grid_ns = 0;                                 // >0: SYNC down delay includes the wait to the next polling slot
    int64_t step_at = -1, step_ns = 0;                       // pod clock step
    int64_t gap_from = -1, gap_to = -1;                      // no samples inside [gap_from, gap_to)
    double cam_rate_hz = 40;                                 // camera-driven up samples (2 cameras x 20 Hz)

    Rng rng{12345};
    SyncSchedule sched{777};

    double theta(int64_t t) const {
        double th = static_cast<double>(offset0) + drift_ppm * 1e-6 * static_cast<double>(t);
        if (step_at >= 0 && t >= step_at) th += static_cast<double>(step_ns);
        return th;
    }
    int64_t pod_stamp(int64_t t_comma) const { return t_comma + static_cast<int64_t>(llround(theta(t_comma))); }
    bool in_gap(int64_t t) const { return gap_from >= 0 && t >= gap_from && t < gap_to; }

    // Run to `seconds`, ticking every 100 ms; calls check(now) after every tick.
    template <class F> void run(SyncEstimator& est, double seconds, F check) {
        const int64_t end = static_cast<int64_t>(seconds * 1e9);
        int64_t t_sync = 0, t_cam = 0, t_tick = 0;
        int burst_left = 200;
        while (t_tick <= end) {
            const int64_t next = std::min({t_sync, t_cam, t_tick});
            if (next == t_sync) {
                const int64_t t1 = t_sync;
                if (!in_gap(t1)) {
                    double dd = static_cast<double>(down_min) + rng.expo(down_noise);
                    if (beat_grid_ns > 0) dd += beat_grid_ns - fmod(static_cast<double>(t1), beat_grid_ns);
                    const int64_t tc2 = t1 + static_cast<int64_t>(dd);
                    const int64_t tc3 = tc2 + 20 * kUs;
                    const int64_t tc4 = tc3 + up_min + static_cast<int64_t>(rng.expo(up_noise));
                    est.add_sync(t1, pod_stamp(tc2), pod_stamp(tc3), tc4);
                }
                int64_t iv;
                if (burst_left > 0) { burst_left--; iv = sched.next_interval_ns(SyncSchedule::Burst); }
                else iv = random_period ? sched.next_interval_ns(SyncSchedule::Normal) : fixed_period;
                t_sync += iv;
            } else if (next == t_cam) {
                const int64_t tc = t_cam;
                if (!in_gap(tc)) {
                    const int64_t rx = tc + up_min + static_cast<int64_t>(rng.expo(up_noise));
                    est.add_up(rx, pod_stamp(tc));
                }
                t_cam += static_cast<int64_t>(rng.expo(1e9 / cam_rate_hz)) + 1;
            } else {
                est.tick(t_tick);
                check(t_tick);
                t_tick += 100 * kMs;
            }
        }
    }
};

}  // namespace

TEST(sync_locks_and_bound_holds_symmetric_noise) {
    Sim sim;
    SyncEstimator est;
    double max_err_after_lock = 0;
    bool locked_seen = false;
    int64_t locked_at = 0;
    sim.run(est, 70, [&](int64_t now) {
        const SyncEstimate e = est.estimate(now);
        if (e.state == SyncState::Locked && !locked_seen) { locked_seen = true; locked_at = now; }
        if (e.valid && now > 10 * kSec) {
            const double err = e.offset_at(now) - sim.theta(now);
            max_err_after_lock = std::max(max_err_after_lock, fabs(err));
            CHECK(fabs(err) <= static_cast<double>(e.bound_ns));  // the bound is rigorous
        }
    });
    CHECK(locked_seen);
    CHECK(locked_at < 4 * kSec);
    const SyncEstimate e = est.estimate(70 * kSec);
    CHECK(e.state == SyncState::Locked);
    CHECK(e.bound_ns < 400 * kUs);
    CHECK(e.sigma_ns < 60 * kUs);
    CHECK_NEAR(e.drift, 30e-6, 2e-6);
    CHECK(max_err_after_lock < 60 * kUs);
    printf("    symmetric: max error %.1f us, bound %lld us, sigma %lld us, drift %.2f ppm\n", max_err_after_lock / 1e3,
           static_cast<long long>(e.bound_ns / kUs), static_cast<long long>(e.sigma_ns / kUs), e.drift * 1e6);
}

TEST(sync_asymmetric_noise_and_negative_drift) {
    Sim sim;
    sim.drift_ppm = -80;
    sim.down_noise = 600 * kUs;  // busy host: heavy down delays
    sim.up_noise = 20 * kUs;
    SyncEstimator est;
    double max_err = 0;
    sim.run(est, 70, [&](int64_t now) {
        const SyncEstimate e = est.estimate(now);
        if (e.valid && now > 12 * kSec) {
            const double err = e.offset_at(now) - sim.theta(now);
            max_err = std::max(max_err, fabs(err));
            CHECK(fabs(err) <= static_cast<double>(e.bound_ns));
        }
    });
    const SyncEstimate e = est.estimate(70 * kSec);
    CHECK(e.state == SyncState::Locked);
    CHECK_NEAR(e.drift, -80e-6, 3e-6);
    CHECK(max_err < 80 * kUs);
    printf("    asymmetric noise: max error %.1f us, bound %lld us\n", max_err / 1e3, static_cast<long long>(e.bound_ns / kUs));
}

TEST(sync_constant_asymmetry_is_invisible_but_inside_bound_and_correctable) {
    Sim sim;
    sim.down_min = 250 * kUs;
    sim.up_min = 150 * kUs;  // min down - min up = 100 us -> estimate off by 50 us
    SyncEstimator est;
    sim.run(est, 40, [&](int64_t) {});
    SyncEstimate e = est.estimate(40 * kSec);
    const double err = e.offset_at(40 * kSec) - sim.theta(40 * kSec);
    CHECK_NEAR(err, 50e3, 15e3);
    CHECK(fabs(err) <= static_cast<double>(e.bound_ns));  // the bound includes whatever asymmetry the data shows
    // with the calibrated asymmetry the error disappears
    SyncEstimator est2;
    est2.set_asymmetry_ns(50000);
    Sim sim2 = sim;
    sim2.rng = Rng(12345);
    sim2.run(est2, 40, [&](int64_t) {});
    e = est2.estimate(40 * kSec);
    CHECK_NEAR(e.offset_at(40 * kSec) - sim2.theta(40 * kSec), 0, 15e3);
}

TEST(sync_detects_a_clock_step) {
    Sim sim;
    sim.step_at = 40 * kSec;
    sim.step_ns = 3 * kMs;
    SyncEstimator est;
    int64_t first_init_after = -1;
    SyncState last = SyncState::Init;
    sim.run(est, 80, [&](int64_t now) {
        const SyncEstimate e = est.estimate(now);
        if (now > sim.step_at && e.state == SyncState::Init && last != SyncState::Init && first_init_after < 0) first_init_after = now;
        last = e.state;
        if (e.valid && now > 70 * kSec) CHECK(fabs(e.offset_at(now) - sim.theta(now)) <= static_cast<double>(e.bound_ns));
    });
    const SyncEstimate e = est.estimate(80 * kSec);
    CHECK_EQ(e.steps, 1);
    CHECK(first_init_after > 0 && first_init_after < sim.step_at + 4 * kSec);  // declared within three bins plus latency
    CHECK(e.state == SyncState::Locked);
    CHECK_NEAR(e.offset_at(80 * kSec) - sim.theta(80 * kSec), 0, 80e3);
}

TEST(sync_gap_holdover_then_lost_then_relock) {
    Sim sim;
    sim.gap_from = 40 * kSec;
    sim.gap_to = 46 * kSec;  // 6 s without samples: holdover
    SyncEstimator est;
    bool saw_holdover = false;
    int64_t bound_at_start = 0, bound_late = 0;
    sim.run(est, 60, [&](int64_t now) {
        const SyncEstimate e = est.estimate(now);
        if (now == 40 * kSec + 100 * kMs) bound_at_start = e.bound_ns;
        if (e.state == SyncState::Holdover) {
            saw_holdover = true;
            bound_late = e.bound_ns;
            CHECK(e.valid);
            CHECK(fabs(e.offset_at(now) - sim.theta(now)) <= static_cast<double>(e.bound_ns));  // extrapolated, still bounded
        }
        if (now > 55 * kSec) CHECK(e.state == SyncState::Locked);
    });
    CHECK(saw_holdover);
    CHECK(bound_late > bound_at_start);  // the bound grew during holdover
    // a 15 s gap -> LOST, not valid; fresh samples bring it back through INIT to LOCKED
    Sim sim2;
    sim2.gap_from = 30 * kSec;
    sim2.gap_to = 45 * kSec;
    SyncEstimator est2;
    bool lost = false;
    sim2.run(est2, 70, [&](int64_t now) {
        const SyncEstimate e = est2.estimate(now);
        if (e.state == SyncState::Lost) { lost = true; CHECK(!e.valid); CHECK_EQ(e.bound_ns, kBoundInvalid); }
        if (now > 62 * kSec) CHECK(e.state == SyncState::Locked && e.valid);
    });
    CHECK(lost);
}

TEST(sync_new_session_resets) {
    Sim sim;
    SyncEstimator est;
    sim.run(est, 20, [&](int64_t) {});
    CHECK(est.estimate(20 * kSec).valid);
    est.reset();
    const SyncEstimate e = est.estimate(20 * kSec);
    CHECK(e.state == SyncState::Init && !e.valid && e.exchanges == 0);
    CHECK_EQ(e.bound_ns, kBoundInvalid);
}

TEST(sync_init_needs_20_exchanges) {
    Sim sim;
    sim.cam_rate_hz = 1000;
    SyncEstimator est;
    // feed only 10 exchanges worth of time: INIT even though bins exist
    for (int i = 0; i < 10; i++) {
        const int64_t t1 = i * 40 * kMs;
        est.add_sync(t1, sim.pod_stamp(t1 + 200 * kUs), sim.pod_stamp(t1 + 220 * kUs), t1 + 400 * kUs);
    }
    est.tick(2 * kSec);
    SyncEstimate e = est.estimate(2 * kSec);
    CHECK(e.state == SyncState::Init && !e.valid);
    for (int i = 10; i < 25; i++) {
        const int64_t t1 = i * 40 * kMs;
        est.add_sync(t1, sim.pod_stamp(t1 + 200 * kUs), sim.pod_stamp(t1 + 220 * kUs), t1 + 400 * kUs);
    }
    est.tick(2500 * kMs);
    est.tick(3 * kSec);
    e = est.estimate(3 * kSec);
    CHECK(e.state == SyncState::Locked && e.valid);
}

TEST(sync_phase_beat_randomised_period_removes_bias) {
    // The host polls every 125 us: a SYNC request waits until the next slot. With an exactly periodic request the
    // wait drifts slowly (a beat of ~15 s) and the bin minima inherit it; random periods sample every phase.
    auto run = [](bool random_period, double* max_err, double* mean_abs) {
        Sim sim;
        sim.random_period = random_period;
        sim.beat_grid_ns = 125001.0;  // 125.001 us: a few ppm off the 400 microframes of a 50 ms period
        sim.down_noise = 5 * kUs;
        sim.up_noise = 5 * kUs;
        sim.cam_rate_hz = 40;
        SyncEstimator est;
        double sum = 0;
        int n = 0;
        *max_err = 0;
        sim.run(est, 120, [&](int64_t now) {
            const SyncEstimate e = est.estimate(now);
            if (e.valid && now > 20 * kSec) {
                const double err = fabs(e.offset_at(now) - sim.theta(now) + (random_period ? 0 : 0));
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
    // bin removes almost all of it (the true error is then a few us); with a fixed period it does not
    CHECK(max_r < 20e3);
    CHECK(max_f > 2 * max_r);
}

TEST(sync_conversion_is_non_circular_and_inverts) {
    SyncEstimate e;
    e.offset_ns = 5e12 + 123456.0;
    e.drift = 2e-3;  // exaggerated drift to expose any circularity
    e.t_ref_ns = 100 * kSec;
    for (int64_t tc : {int64_t(0), 50 * kSec, 100 * kSec, 1000 * kSec}) {
        const int64_t tp = e.comma_to_pod(tc);
        CHECK_NEAR(e.pod_to_comma(tp), tc, 2);
    }
    // closed form: t_c = (t_p - a + b t_ref) / (1 + b) with a taken at t_ref
    const int64_t tp = 7000 * kSec;
    const double closed = (static_cast<double>(tp) - e.offset_ns + e.drift * static_cast<double>(e.t_ref_ns)) / (1.0 + e.drift);
    CHECK_NEAR(static_cast<double>(e.pod_to_comma(tp)), closed, 4);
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
    uint32_t n = 0;
    SyncEstimator::BinRecord got[64];
    size_t ngot = 0;
    for (int64_t t = 0; t < 10 * kSec; t += 20 * kMs) {
        const int64_t j = (t / (20 * kMs)) % 7 * kUs;
        est.add_sync(t, t + theta + 150 * kUs + j, t + theta + 170 * kUs, t + 320 * kUs + j);
        est.tick(t);
        n++;
        SyncEstimator::BinRecord tmp[16];
        const size_t k = est.drain_bins(tmp, 16);
        for (size_t i = 0; i < k && ngot < 64; i++) got[ngot++] = tmp[i];
    }
    CHECK(ngot >= 15);
    bool idx_increasing = true, any_acc = false, counts_ok = true;
    for (size_t i = 0; i < ngot; i++) {
        if (i && got[i].idx <= got[i - 1].idx) idx_increasing = false;
        any_acc = any_acc || got[i].accepted;
        if (!got[i].has_d || !got[i].has_u || got[i].nd < 20 || got[i].nu < 20) counts_ok = false;
        CHECK_EQ(got[i].t_start_ns, got[i].idx * 500 * kMs);
        CHECK(got[i].dd - 0 >= theta);   // raw, not detrended: d is above the true offset
    }
    CHECK(idx_increasing);
    CHECK(any_acc);
    CHECK(counts_ok);
    (void)n;
    CHECK_EQ(est.drain_bins(got, 64), 0u);   // each bin is reported once
}
