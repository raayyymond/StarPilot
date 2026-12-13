// synclink.hpp - a small causal link model for the estimator's unit tests (the oracle, test_sync_oracle.cpp, has its
// own and shares nothing with this): a pod clock theta(t) = offset0 + drift t + ramp, one-way delays = minimum +
// exponential excess (+ optional heavy tail), a SYNC exchange every 5-15 ms (burst) then 40-60 ms, camera-driven
// one-way messages, and the messages delivered to the estimator in ARRIVAL order with the up direction FIFO (so the pod
// t_tx stamps arrive in order, as one transmit thread and one endpoint make them).
#ifndef PL_TEST_SYNCLINK_HPP
#define PL_TEST_SYNCLINK_HPP

#include <math.h>
#include <stdint.h>

#include <algorithm>
#include <vector>

#include "../sync.hpp"

namespace synclink {

constexpr int64_t kMs = 1000000, kUs = 1000, kSec = 1000000000;

struct Rng {
    uint64_t s;
    explicit Rng(uint64_t seed) : s(seed ? seed : 1) {}
    uint64_t next() { s ^= s << 13; s ^= s >> 7; s ^= s << 17; return s; }
    double uni() { return static_cast<double>(next() >> 11) / 9007199254740992.0; }
    double expo(double mean) { return mean <= 0 ? 0 : -mean * log(1.0 - uni()); }
};

struct Link {
    const char* name = "";
    double drift_ppm = 30;
    double ramp_ppm_per_s = 0;
    int64_t offset0 = 5000 * kSec;
    int64_t down_min = 150 * kUs, up_min = 150 * kUs;       // floor of the one-way delays
    double down_noise = 50 * kUs, up_noise = 50 * kUs;      // mean of the exponential excess delay
    double heavy_prob = 0, heavy_ns = 0;                    // heavy tail: with this probability add up to heavy_ns
    double beat_grid_ns = 0;                                // > 0: the down delay includes the wait to the next polling slot
    bool random_period = true;
    int64_t fixed_period = 50 * kMs;
    double cam_rate_hz = 40;
    int64_t step_at = -1, step_ns = 0;                      // pod clock step
    int64_t gap_from = -1, gap_to = -1;                     // nothing is sent inside [gap_from, gap_to)
    uint64_t seed = 1;

    double theta(double t) const {
        double th = static_cast<double>(offset0) + drift_ppm * 1e-6 * t + 0.5 * ramp_ppm_per_s * 1e-6 * t * t / 1e9;
        if (step_at >= 0 && t >= static_cast<double>(step_at)) th += static_cast<double>(step_ns);
        return th;
    }
    int64_t pod(int64_t t) const { return t + static_cast<int64_t>(llround(theta(static_cast<double>(t)))); }
    bool in_gap(int64_t t) const { return gap_from >= 0 && t >= gap_from && t < gap_to; }
};

// One arrival at the comma. sync: t1 (comma), t2, t3 (pod), t_arr = t4. one-way: t_arr = t_rx, t2 = the pod t_tx stamp,
// tx = the true comma time of the transmission (for the conversion checks).
struct Ev {
    int64_t t_arr;
    bool sync;
    int64_t t1, t2, t3;
    int64_t tx;
};

inline std::vector<Ev> make_events(const Link& L, double seconds, int burst_requests = 200) {
    Rng rng(L.seed * 7919 + 13);
    pl::SyncSchedule sched(L.seed * 31 + 5);
    auto delay = [&](double mn, double noise) {
        double d = mn + rng.expo(noise);
        if (L.heavy_prob > 0 && rng.uni() < L.heavy_prob) d += rng.uni() * L.heavy_ns;
        return static_cast<int64_t>(d);
    };
    struct Up { int64_t tx; bool sync; int64_t t1, t2c; };
    std::vector<Up> ups;
    const int64_t end = static_cast<int64_t>(seconds * 1e9);
    int64_t t = 0;
    for (int burst = burst_requests; t < end;) {
        if (!L.in_gap(t)) {
            double dd = static_cast<double>(L.down_min) + rng.expo(L.down_noise);
            if (L.beat_grid_ns > 0) dd += L.beat_grid_ns - fmod(static_cast<double>(t), L.beat_grid_ns);
            const int64_t t2c = t + static_cast<int64_t>(dd);
            ups.push_back({t2c + 20 * kUs, true, t, t2c});
        }
        const int64_t iv = burst > 0 ? (burst--, sched.next_interval_ns(pl::SyncSchedule::Burst))
                                     : (L.random_period ? sched.next_interval_ns(pl::SyncSchedule::Normal) : L.fixed_period);
        t += iv;
    }
    for (int64_t tc = 0; tc < end; tc += static_cast<int64_t>(rng.expo(1e9 / L.cam_rate_hz)) + 1)
        if (!L.in_gap(tc)) ups.push_back({tc, false, 0, 0});
    std::stable_sort(ups.begin(), ups.end(), [](const Up& a, const Up& b) { return a.tx < b.tx; });
    std::vector<Ev> ev;
    int64_t last_rx = 0;
    for (const Up& u : ups) {
        const int64_t rx = std::max(u.tx + delay(static_cast<double>(L.up_min), L.up_noise), last_rx + 1);
        last_rx = rx;
        if (u.sync) ev.push_back({rx, true, u.t1, L.pod(u.t2c), L.pod(u.tx), u.tx});
        else ev.push_back({rx, false, 0, L.pod(u.tx), 0, u.tx});
    }
    return ev;
}

inline void feed(pl::SyncEstimator& est, const Ev& e) {
    if (e.sync) est.add_sync(e.t1, e.t2, e.t3, e.t_arr); else est.add_up(e.t_arr, e.t2);
}

// Feed all events in arrival order, ticking every 100 ms; check(now) after every tick and every event is not called:
// per-event checks belong in the callers.
template <class F> void replay(pl::SyncEstimator& est, const std::vector<Ev>& ev, double seconds, F tick_check) {
    int64_t next_tick = 0;
    for (const Ev& e : ev) {
        while (next_tick <= e.t_arr) { est.tick(next_tick); tick_check(next_tick); next_tick += 100 * kMs; }
        feed(est, e);
    }
    for (; next_tick <= static_cast<int64_t>(seconds * 1e9); next_tick += 100 * kMs) { est.tick(next_tick); tick_check(next_tick); }
}

}  // namespace synclink

#endif
