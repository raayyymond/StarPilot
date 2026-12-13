// test_sync_oracle.cpp - the sync oracle (design 9): every converted stamp against its published bound, against an
// independent truth. Written against SyncClient's public interface only: this file has its own event-driven link, its
// own clock model (theta(t) in closed form: the integral of the scenario's frequency), its own random numbers and
// bookkeeping, and shares no code with the estimator it checks. Ported from the reviewer's sim3.cpp.
//
// SyncClient is driven the way podlinkd drives it: one-way messages at about 300 Hz with random spacing (the
// camera-driven messages), SYNC through service(), responses through on_response(), the message's own sample fed
// before its stamps are converted. For every received message four stamps are converted with the estimate in force
// (the message's t_tx, t_rx - 50 ms, t_rx - 300 ms, t_rx + 5 ms) and |converted - true| is compared with bound_at() of
// the converted stamp. Clock readings are quantised (pod 24 MHz, comma 19.2 MHz) and the links are FIFO per direction.
//
// Two builds: `make test` compiles the fast subset (scenarios flagged fast, a few seconds), `make oracle` compiles
// -DPL_ORACLE_FULL: the whole list (about 6 M converted stamps) and prints the per-scenario table.
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <algorithm>
#include <queue>
#include <string>
#include <vector>

#include "../sync.hpp"
#include "test.hpp"

using namespace pl;

namespace {
namespace oracle {

constexpr int64_t US = 1000, MS = 1000000, S = 1000000000;
constexpr int64_t T0 = 5000 * S;             // comma boot time at the start of every scenario
constexpr int64_t kPodTick = 42, kCommaTick = 52;   // 24 MHz and 19.2 MHz counters, rounded down

// Counters that exist only in the set-membership estimator (the repro run against the old estimator replaces these
// two lines with 0u).
inline uint32_t model_violations_of(const SyncEstimate& e) { return e.model_violations; }
inline uint32_t tx_regressions_of(const SyncEstimate& e) { return e.tx_regressions; }

struct Rng {
    uint64_t s;
    explicit Rng(uint64_t x) : s(x ? x : 1) {}
    uint64_t next() { s ^= s << 13; s ^= s >> 7; s ^= s << 17; return s; }
    double uni() { return static_cast<double>(next() >> 11) / 9007199254740992.0; }
    double expo(double mean) { return mean <= 0 ? 0 : -mean * log(1 - uni()); }
    double pareto(double xm, double a) { return xm * (pow(1 - uni(), -1.0 / a) - 1.0); }
};

enum class Kind { InModel, StepPlus, StepMinus, StepSmall, Ramp4, Offset250 };

struct Sc {
    std::string name;
    Kind kind = Kind::InModel;
    int fast_secs = 0;                 // > 0: part of the fast subset (make test), run this long
    double secs = 90;
    int64_t dmin = 150 * US, umin = 150 * US;   // minimum one-way delays (down = comma -> pod)
    double dj = 30 * US, uj = 30 * US;          // mean of the exponential excess delay
    bool heavy = false;                         // Pareto jitter instead
    double ppm0 = 0;                            // frequency offset at t = 0
    double ramp = 0, ramp_from = 0, ramp_to = 0;   // ppm/s over [from, to) seconds
    double sin_amp = 0, sin_period = 120;       // sinusoidal frequency, ppm / s
    int64_t asym = 0;                           // asymmetryNs given to the estimator
    double gap_from = -1, gap_to = -1;          // no messages in this window
    double burst_secs = 2;
    bool cams = true;
    double standby_secs = 0;                    // STANDBY (1 Hz SYNC, no one-way messages) for this long, then ACTIVE
    double step_at = -1;                        // seconds
    int64_t step_ns = 0;
    // pass rules
    double tight_mult = 0, tight_add_us = 0;   // mean bound at t_tx stamps (after 20 s, LOCKED) <= mult * floor + add
    double err_mean_us = 0, err_max_us = 0;    // estimate error at t_tx stamps, symmetric links
    double hold_end_max_us = 0;                // bound at the last tick of a gap that did not lose the estimate
    double hold_last_max_us = 0;               // bound just before LOST
    bool expect_lost = false;
    bool tight_link = false;                   // (kind Ramp4) 10 / 10 link
};

struct Res {
    long n = 0, viol = 0;
    double first_viol = -1, last_viol = -1, worst_ratio = 0, worst_excess_ns = -1e18;
    long nss = 0;
    double sum_b = 0, max_b = 0, sum_e = 0, max_e = 0;
    uint32_t steps = 0, violations = 0, model_viol = 0, tx_reg = 0, epoch_changes = 0;
    double first_valid_s = -1;
    double gap_end_bound_us = -1, gap_last_bound_us = -1;
    bool gap_lost = false, gap_relocked = false;
    double detect_s = -1;                      // rx time of the discard that follows a step, seconds after the step
    bool first_post_step_discarded = false, first_post_step_seen = false;
    long viol_in_window = 0, viol_after_window = 0, viol_before = 0;
    long sent_first_second_after_standby = -1;
    double max_bound_after_standby_us = 0;
};

struct Ev {
    int64_t t;
    int type;                    // 0 cam tx, 1 SYNC_RSP tx, 2 cam rx, 3 SYNC_RSP rx
    int64_t tx_true, stamp, t2;
    uint32_t tok;
    uint64_t seq;
    bool operator<(const Ev& o) const { return t != o.t ? t > o.t : seq > o.seq; }
};

inline int64_t floordiv(int64_t a, int64_t b) { int64_t q = a / b; if ((a % b != 0) && ((a < 0) != (b < 0))) q--; return q; }

Res run(const Sc& sc, double secs, uint64_t seed) {
    Rng r(seed);
    // frequency offset (ppm) at scenario time ts, and its integral theta (ns): the truth
    auto theta = [&](int64_t t) {
        const double ts = static_cast<double>(t - T0) / 1e9;
        double a = sc.ppm0 * ts;
        if (sc.ramp != 0 && ts > sc.ramp_from) {
            const double x = std::min(ts, sc.ramp_to) - sc.ramp_from;
            a += 0.5 * sc.ramp * x * x + (ts > sc.ramp_to ? sc.ramp * (sc.ramp_to - sc.ramp_from) * (ts - sc.ramp_to) : 0.0);
        }
        if (sc.sin_amp != 0) a += sc.sin_amp * sc.sin_period / (2 * M_PI) * (1 - cos(2 * M_PI * ts / sc.sin_period));
        double th = 3.0 * 3600 * 1e9 + 123456 + a * 1e3;      // ppm * s = 1e3 ns
        if (sc.step_at >= 0 && ts >= sc.step_at) th += static_cast<double>(sc.step_ns);
        return th;
    };
    auto pod_read = [&](int64_t t) { return floordiv(t + static_cast<int64_t>(llround(theta(t))), kPodTick) * kPodTick; };
    auto rd = [&](int64_t t) { return floordiv(t, kCommaTick) * kCommaTick; };
    auto jit = [&](double m) { return sc.heavy ? r.pareto(m * 0.5, 1.5) : r.expo(m); };
    auto in_gap = [&](int64_t t) { const double ts = static_cast<double>(t - T0) / 1e9; return ts >= sc.gap_from && ts < sc.gap_to; };
    auto standby_at = [&](int64_t t) { return static_cast<double>(t - T0) / 1e9 < sc.standby_secs; };
    const int64_t step_true = sc.step_at >= 0 ? T0 + static_cast<int64_t>(sc.step_at * 1e9) : INT64_MAX;
    const double floor_ns = static_cast<double>(sc.dmin + sc.umin) / 2.0;

    SyncClient cl(0x1234567ull ^ seed, SyncParams(), static_cast<int64_t>(sc.burst_secs * 1e9));
    cl.set_asymmetry_ns(sc.asym);
    cl.reset(T0);
    uint32_t epoch_prev = cl.estimate(T0).epoch;

    Res o;
    uint64_t seq = 0;
    std::priority_queue<Ev> q;
    q.push({T0 + 1, 0, 0, 0, 0, 0, seq++});
    int64_t last_up_rx = 0, last_down_rx = 0;
    const int64_t end = T0 + static_cast<int64_t>(secs * 1e9);
    int64_t now = T0, last_gap_valid = 0;
    bool was_standby = sc.standby_secs > 0, post_standby_done = false;
    int64_t standby_end = T0 + static_cast<int64_t>(sc.standby_secs * 1e9);
    uint64_t sent_at_standby_end = 0;
    int gap_tick = 0;

    auto check_stamp = [&](const SyncEstimate& est, int64_t pod_stamp, int64_t ts, int64_t rx_t, bool ss_stamp) {
        const int64_t conv = est.pod_to_comma(pod_stamp);
        const double err = fabs(static_cast<double>(conv - ts));
        const double b = static_cast<double>(est.bound_at(conv));
        if (ts < step_true && rx_t >= step_true) return;     // a stamp from before a step, converted after it: no meaning
        o.n++;
        const bool bad = err > b;
        if (bad) {
            o.viol++;
            const double tt = static_cast<double>(rx_t - T0) / 1e9;
            if (o.first_viol < 0) o.first_viol = tt;
            o.last_viol = tt;
            if (ts >= step_true) { if (o.detect_s < 0) o.viol_in_window++; else o.viol_after_window++; }
        }
        o.worst_ratio = std::max(o.worst_ratio, err / b);
        o.worst_excess_ns = std::max(o.worst_excess_ns, err - b);
        if (ss_stamp) { o.nss++; o.sum_b += b; o.max_b = std::max(o.max_b, b); o.sum_e += err; o.max_e = std::max(o.max_e, err); }
    };

    while (now < end) {
        int64_t tn = now + 1 * MS;
        if (!q.empty()) tn = std::min(tn, q.top().t);
        now = tn;
        while (!q.empty() && q.top().t <= now) {
            const Ev e = q.top();
            q.pop();
            if (e.type == 0) {                              // a camera-driven message leaves the pod
                q.push({e.t + static_cast<int64_t>(r.expo(1e9 / 300.0)) + 1, 0, 0, 0, 0, 0, seq++});
                if (sc.cams && !standby_at(e.t) && !in_gap(e.t)) {
                    const int64_t rx = std::max(e.t + sc.umin + static_cast<int64_t>(jit(sc.uj)), last_up_rx + 1);
                    last_up_rx = rx;
                    q.push({rx, 2, e.t, pod_read(e.t), 0, 0, seq++});
                }
                continue;
            }
            if (e.type == 1) {                              // a SYNC_RSP leaves the pod
                const int64_t rx = std::max(e.t + sc.umin + static_cast<int64_t>(jit(sc.uj)), last_up_rx + 1);
                last_up_rx = rx;
                q.push({rx, 3, e.t, pod_read(e.t), e.t2, e.tok, seq++});
                continue;
            }
            // a message arrives at the comma: feed its sample first, then convert (as podlinkd does)
            const int64_t rx_read = rd(e.t);
            if (e.type == 3) cl.on_response(e.tok, static_cast<uint64_t>(e.t2), static_cast<uint64_t>(e.stamp), rx_read);
            else cl.on_one_way(200, rx_read, static_cast<uint64_t>(e.stamp));
            const SyncEstimate est = cl.estimate(rx_read);
            if (est.epoch != epoch_prev) {
                o.epoch_changes++;
                if (e.t >= step_true && o.detect_s < 0) o.detect_s = static_cast<double>(e.t - step_true) / 1e9;
                if (e.tx_true >= step_true && !o.first_post_step_seen) { o.first_post_step_seen = true; o.first_post_step_discarded = true; }
                epoch_prev = est.epoch;
            }
            if (e.tx_true >= step_true && !o.first_post_step_seen) o.first_post_step_seen = true;
            if (!est.valid) continue;
            if (o.first_valid_s < 0) o.first_valid_s = static_cast<double>(e.t - T0) / 1e9;
            const double tt = static_cast<double>(e.t - T0) / 1e9;
            const bool ss = tt > 20 && tt > sc.standby_secs + 20 && est.state == SyncState::Locked && !in_gap(e.t) &&
                            !(sc.gap_from >= 0 && tt < sc.gap_to + 20);
            check_stamp(est, e.stamp, e.tx_true, e.t, ss);
            check_stamp(est, pod_read(e.t - 50 * MS), e.t - 50 * MS, e.t, false);
            check_stamp(est, pod_read(e.t - 300 * MS), e.t - 300 * MS, e.t, false);
            check_stamp(est, pod_read(e.t + 5 * MS), e.t + 5 * MS, e.t, false);
            if (post_standby_done && e.t - standby_end > S / 2 && e.t - standby_end < 15 * S)
                o.max_bound_after_standby_us = std::max(o.max_bound_after_standby_us, static_cast<double>(est.bound_at(rx_read)) / 1e3);
        }
        const bool sb = standby_at(now);
        if (was_standby && !sb) { was_standby = false; post_standby_done = true; sent_at_standby_end = cl.counters().sent; }
        if (post_standby_done && o.sent_first_second_after_standby < 0 && now - standby_end >= S)
            o.sent_first_second_after_standby = static_cast<long>(cl.counters().sent - sent_at_standby_end);
        if (in_gap(now)) {                                   // holdover: probe the published bound and check stamps
            const SyncEstimate est = cl.estimate(rd(now));
            if (est.valid) {
                o.gap_last_bound_us = static_cast<double>(est.bound_at(rd(now))) / 1e3;
                last_gap_valid = now;
                if (++gap_tick % 10 == 0) check_stamp(est, pod_read(now), now, now, false);
            } else if (last_gap_valid) o.gap_lost = true;
        } else if (sc.gap_to > 0 && o.gap_end_bound_us < 0 && static_cast<double>(now - T0) / 1e9 >= sc.gap_to) {
            o.gap_end_bound_us = o.gap_last_bound_us;
        }
        if (sc.gap_to > 0 && o.gap_lost && !in_gap(now) && !o.gap_relocked) {
            const SyncEstimate est = cl.estimate(rd(now));
            if (est.valid) o.gap_relocked = true;
        }
        const int64_t nr = rd(now);
        cl.service(nr, sb, [&](uint32_t tok, int64_t* t1) {
            *t1 = nr;
            if (in_gap(now)) return true;                  // the request is lost
            const int64_t t2c = std::max(now + sc.dmin + static_cast<int64_t>(jit(sc.dj)), last_down_rx + 1);
            last_down_rx = t2c;
            const int64_t tx = t2c + 20 * US;               // the pod answers 20 us later
            q.push({tx, 1, 0, 0, pod_read(t2c), tok, seq++});
            return true;
        });
    }
    const SyncEstimate fe = cl.estimate(rd(end));
    o.steps = fe.steps; o.violations = fe.violations; o.model_viol = model_violations_of(fe); o.tx_reg = tx_regressions_of(fe);
    (void)floor_ns;
    return o;
}

// ---- the scenario list (design 9) --------------------------------------------------------------------------------
std::vector<Sc> scenarios() {
    std::vector<Sc> v;
    char buf[96];
    // Offset (A2)
    for (double ppm : {0.0, 50.0, -50.0, 100.0, -100.0, 150.0, -150.0, 187.5, -187.5}) {
        for (int dir = 0; dir < 2; dir++) {
            Sc a;
            snprintf(buf, sizeof buf, "offset %s %+.1f ppm", dir ? "0/1000" : "1000/0", ppm);
            a.name = buf;
            a.dmin = dir ? 0 : 1000 * US; a.umin = dir ? 1000 * US : 0; a.dj = a.uj = 20 * US; a.ppm0 = ppm;
            a.tight_mult = 1.05;
            if ((ppm == 150 && dir == 0) || (ppm == -187.5 && dir == 1)) a.fast_secs = 60;
            v.push_back(a);
        }
    }
    for (double ppm : {100.0, -100.0, 150.0, -150.0, 187.5, -187.5}) {
        Sc a;
        snprintf(buf, sizeof buf, "offset 10/10 %+.1f ppm", ppm);
        a.name = buf;
        a.dmin = a.umin = 10 * US; a.dj = a.uj = 2 * US; a.ppm0 = ppm; a.tight_add_us = 3;
        if (ppm == 187.5) a.fast_secs = 60;
        v.push_back(a);
    }
    // Plain links
    { Sc a; a.name = "plain 150/150 j30 +30 ppm"; a.secs = 120; a.ppm0 = 30; a.tight_mult = 1.10; a.fast_secs = 90; v.push_back(a); }
    { Sc a; a.name = "plain 100/100 j40 (bench-like)"; a.secs = 120; a.dmin = a.umin = 100 * US; a.dj = a.uj = 40 * US; a.ppm0 = 30; a.tight_mult = 1.12; v.push_back(a); }
    { Sc a; a.name = "heavy-tail (Pareto) 150/150"; a.heavy = true; a.ppm0 = 50; a.fast_secs = 60; v.push_back(a); }
    { Sc a; a.name = "asymmetryNs +500 us on a symmetric link"; a.asym = 500 * US; a.ppm0 = 40; a.fast_secs = 60; v.push_back(a); }
    { Sc a; a.name = "asymmetryNs -500 us on a symmetric link"; a.asym = -500 * US; a.ppm0 = 40; v.push_back(a); }
    // Noiseless links: the truth sits exactly on the corridor edge, so error / bound is as close to 1 as it gets
    { Sc a; a.name = "noiseless 1000/0 -100 ppm"; a.dmin = 1000 * US; a.umin = 0; a.dj = a.uj = 0; a.ppm0 = -100; a.secs = 60; v.push_back(a); }
    { Sc a; a.name = "noiseless 10/10 +150 ppm"; a.dmin = a.umin = 10 * US; a.dj = a.uj = 0; a.ppm0 = 150; a.secs = 60; v.push_back(a); }
    { Sc a; a.name = "noiseless 150/150 ramp 2 ppm/s"; a.dj = a.uj = 0; a.ramp = 2; a.ramp_from = 10; a.ramp_to = 50; a.ppm0 = -40; a.secs = 60; v.push_back(a); }
    // Ramps (A3)
    for (int tight = 0; tight < 2; tight++) {
        const char* lk = tight ? "10/10" : "150/150";
        struct R { double rate, from, to, p0; int secs; } rs[] = {{0.5, 0, 120, -30, 120}, {2.0, 20, 80, -60, 100}, {2.5, 20, 80, -75, 100}};
        for (const R& x : rs) {
            Sc a;
            snprintf(buf, sizeof buf, "ramp %.1f ppm/s %s", x.rate, lk);
            a.name = buf;
            a.ramp = x.rate; a.ramp_from = x.from; a.ramp_to = x.to; a.ppm0 = x.p0; a.secs = x.secs;
            if (tight) { a.dmin = a.umin = 10 * US; a.dj = a.uj = 2 * US; a.tight_add_us = 3; }
            else a.tight_mult = 1.10;
            if (x.rate == 2.0) {
                a.fast_secs = 100;
                if (tight) a.err_max_us = 5; else { a.err_mean_us = 6; a.err_max_us = 25; }
            }
            v.push_back(a);
        }
    }
    // Thermal cycling
    for (int tight = 0; tight < 2; tight++) {
        for (double amp : {38.0, 47.7}) {
            Sc a;
            snprintf(buf, sizeof buf, "thermal %.1f ppm / 120 s %s", amp, tight ? "10/10" : "150/150");
            a.name = buf;
            a.sin_amp = amp; a.secs = 240;
            if (tight) { a.dmin = a.umin = 10 * US; a.dj = a.uj = 2 * US; a.tight_add_us = 3; }
            else a.tight_mult = 1.10;
            if (tight && amp == 38.0) a.fast_secs = 130;
            v.push_back(a);
        }
    }
    // Gaps
    { Sc a; a.name = "gap 7 s (holdover)"; a.ppm0 = 50; a.gap_from = 30; a.gap_to = 37; a.secs = 70; a.hold_end_max_us = 600; a.fast_secs = 70; v.push_back(a); }
    { Sc a; a.name = "gap 15 s (lost, relock)"; a.ppm0 = 50; a.gap_from = 30; a.gap_to = 45; a.secs = 80; a.hold_last_max_us = 1300; a.expect_lost = true; v.push_back(a); }
    { Sc a; a.name = "gap 15 s inside a 2 ppm/s ramp"; a.ppm0 = 50; a.ramp = 2; a.ramp_from = 25; a.ramp_to = 50; a.gap_from = 30; a.gap_to = 45; a.secs = 80;
      a.hold_last_max_us = 1300; a.expect_lost = true; v.push_back(a); }
    // Schedules
    { Sc a; a.name = "burst only 150/150 (30 s)"; a.ppm0 = 80; a.burst_secs = 30; a.cams = false; a.secs = 30; a.fast_secs = 30; v.push_back(a); }
    { Sc a; a.name = "burst only 10/10 (30 s)"; a.dmin = a.umin = 10 * US; a.dj = a.uj = 2 * US; a.ppm0 = 100; a.burst_secs = 30; a.cams = false; a.secs = 30; v.push_back(a); }
    { Sc a; a.name = "standby 60 s, then active 150/150"; a.ppm0 = 40; a.standby_secs = 60; a.secs = 100; a.fast_secs = 100; v.push_back(a); }
    { Sc a; a.name = "standby 60 s, then active 10/10"; a.dmin = a.umin = 10 * US; a.dj = a.uj = 2 * US; a.ppm0 = -60; a.standby_secs = 60; a.secs = 100; v.push_back(a); }
    // Outside the model
    { Sc a; a.name = "OUT step +1 ms"; a.kind = Kind::StepPlus; a.ppm0 = 20; a.step_at = 40; a.step_ns = 1 * MS; a.secs = 60; a.fast_secs = 60; v.push_back(a); }
    { Sc a; a.name = "OUT step -1 ms"; a.kind = Kind::StepMinus; a.ppm0 = 20; a.step_at = 40; a.step_ns = -1 * MS; a.secs = 60; a.fast_secs = 60; v.push_back(a); }
    { Sc a; a.name = "OUT step -200 us"; a.kind = Kind::StepSmall; a.ppm0 = 20; a.step_at = 40; a.step_ns = -200 * US; a.secs = 60; v.push_back(a); }
    for (int tight = 0; tight < 2; tight++) {
        Sc a;
        a.name = tight ? "OUT ramp 4 ppm/s 10/10" : "OUT ramp 4 ppm/s 150/150";
        a.kind = Kind::Ramp4; a.tight_link = tight; a.ramp = 4; a.ramp_from = 20; a.ramp_to = 60; a.ppm0 = -80; a.secs = 100;
        if (tight) { a.dmin = a.umin = 10 * US; a.dj = a.uj = 2 * US; a.fast_secs = 100; }
        v.push_back(a);
    }
    for (int tight = 0; tight < 2; tight++) {
        Sc a;
        a.name = tight ? "OUT offset 250 ppm 10/10" : "OUT offset 250 ppm 150/150";
        a.kind = Kind::Offset250; a.ppm0 = 250; a.secs = 60;
        if (tight) { a.dmin = a.umin = 10 * US; a.dj = a.uj = 2 * US; }
        v.push_back(a);
    }
    return v;
}

#define OCHECK(sc, cond)                                                                    \
    do {                                                                                    \
        CHECK(cond);                                                                        \
        if (!(cond)) printf("      scenario \"%s\": violated: %s\n", (sc).name.c_str(), #cond); \
    } while (0)

void judge(const Sc& sc, const Res& o, double secs) {
    const double floor_us = static_cast<double>(sc.dmin + sc.umin) / 2e3;
    const double mean_b = o.nss ? o.sum_b / static_cast<double>(o.nss) / 1e3 : -1, mean_e = o.nss ? o.sum_e / static_cast<double>(o.nss) / 1e3 : -1;
    printf("  %-42s %8ld %6ld %8.1f %8.1f %7.0f %6.3f %7.1f %7.1f %7.3f  s%u v%u m%u r%u\n", sc.name.c_str(), o.n, o.viol, mean_b, o.max_b / 1e3,
           floor_us, floor_us > 0 && mean_b > 0 ? mean_b / floor_us : 0.0, mean_e, o.max_e / 1e3, o.worst_ratio, o.steps, o.violations, o.model_viol, o.tx_reg);
    if (sc.kind == Kind::InModel) {
        OCHECK(sc, o.n > 0);
        OCHECK(sc, o.viol == 0);                                                    // rule 1
        OCHECK(sc, o.steps == 0 && o.violations == 0 && o.model_viol == 0 && o.tx_reg == 0);   // rule 2
        OCHECK(sc, o.first_valid_s >= 0 && o.first_valid_s < 1.0);                  // LOCKED / valid after about 0.2 s
        if (sc.gap_from < 0 && sc.standby_secs == 0 && secs >= 40 && (sc.tight_mult > 0 || sc.tight_add_us > 0)) {
            OCHECK(sc, o.nss > 1000);
            if (sc.tight_mult > 0) OCHECK(sc, mean_b <= sc.tight_mult * floor_us);   // rule 3
            else OCHECK(sc, mean_b <= floor_us + sc.tight_add_us);
        }
        if (sc.err_mean_us > 0) OCHECK(sc, mean_e <= sc.err_mean_us);               // rule 4
        if (sc.err_max_us > 0) OCHECK(sc, o.max_e / 1e3 <= sc.err_max_us);
        if (sc.gap_from >= 0) {                                                     // rule 5
            if (sc.hold_end_max_us > 0) OCHECK(sc, o.gap_end_bound_us > 0 && o.gap_end_bound_us <= sc.hold_end_max_us);
            if (sc.hold_last_max_us > 0) OCHECK(sc, o.gap_last_bound_us > 0 && o.gap_last_bound_us <= sc.hold_last_max_us);
            OCHECK(sc, o.gap_lost == sc.expect_lost);
            if (sc.expect_lost) OCHECK(sc, o.gap_relocked);
        }
        if (sc.gap_from >= 0) printf("      gap: bound at the end %.0f us, last before LOST %.0f us, lost %d, relocked %d\n", o.gap_end_bound_us, o.gap_last_bound_us, o.gap_lost, o.gap_relocked);
        if (sc.standby_secs > 0) {                                                  // burst on STANDBY -> ACTIVE, inside SyncClient
            printf("      standby: %ld requests in the first second after ACTIVE, max bound 0.5-15 s after %.0f us, first valid %.2f s\n", o.sent_first_second_after_standby, o.max_bound_after_standby_us, o.first_valid_s);
            OCHECK(sc, o.sent_first_second_after_standby >= 80);
            OCHECK(sc, o.max_bound_after_standby_us > 0 && o.max_bound_after_standby_us <= 250);
        }
        return;
    }
    switch (sc.kind) {
        case Kind::StepPlus:      // discarded at the first up sample after the step
            OCHECK(sc, o.first_post_step_discarded);
            OCHECK(sc, o.viol_after_window == 0);
            break;
        case Kind::StepMinus:     // discarded within 70 ms; stamps outside the bound only inside that window
            OCHECK(sc, o.detect_s >= 0 && o.detect_s <= 0.071);
            OCHECK(sc, o.viol_after_window == 0);
            break;
        case Kind::StepSmall:     // not detectable: printed, not gated
            printf("      -200 us step: %ld of %ld stamps outside the bound (not gated), detected: %s\n", o.viol, o.n, o.detect_s >= 0 ? "yes" : "no");
            break;
        case Kind::Ramp4:
            if (sc.tight_link) OCHECK(sc, o.violations + o.model_viol >= 1);
            else OCHECK(sc, o.viol == 0);
            break;
        case Kind::Offset250: OCHECK(sc, o.model_viol >= 1 || o.viol == 0); break;
        default: break;
    }
}

void run_all(bool full) {
    const std::vector<Sc> v = scenarios();
    long total = 0, total_viol = 0, total_in = 0, viol_in = 0;
    printf("  %-42s %8s %6s %8s %8s %7s %6s %7s %7s %7s\n", "scenario", "stamps", "viol", "mean_b", "max_b", "floor", "b/fl", "mean_e", "max_e", "e/b");
    int idx = 0;
    for (const Sc& sc : v) {
        idx++;
        double secs = sc.secs;
        if (!full) { if (sc.fast_secs <= 0) continue; secs = std::min<double>(sc.secs, sc.fast_secs); }
        static const uint64_t seed_extra = getenv("PL_ORACLE_SEED") ? strtoull(getenv("PL_ORACLE_SEED"), nullptr, 10) : 0;   // other jitter, same pass rules
        const Res o = run(sc, secs, 777 + 7919ull * static_cast<uint64_t>(idx) + 104729ull * seed_extra);
        judge(sc, o, secs);
        total += o.n; total_viol += o.viol;
        if (sc.kind == Kind::InModel) { total_in += o.n; viol_in += o.viol; }
    }
    printf("  TOTAL stamps %ld (in-model %ld), outside the bound: %ld in-model, %ld all (out-of-model scenarios included)\n", total, total_in, viol_in, total_viol);
    CHECK(viol_in == 0);
    CHECK(total_in >= (full ? 3000000L : 100000L));
}

}  // namespace oracle
}  // namespace

#ifdef PL_ORACLE_FULL
TEST(sync_oracle_full) { oracle::run_all(true); }
#else
TEST(sync_oracle_fast) { oracle::run_all(false); }
#endif
