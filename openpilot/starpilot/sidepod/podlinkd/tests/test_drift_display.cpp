// Comma-only tests of the pod clock's drift: what the DISPLAYED figure (SyncEstimate::drift, published as sync.driftPpb) is and is not, and what holds
// under delay on a busy machine: the offset every conversion uses stays inside its bound, and the raw bins published for a refit give the drift.
// Built and run by tools/sidepod_link_cpp.sh together with link/tests (virtual clocks: the same result on any machine).
#include "../../link/sync.hpp"
#include "../../link/tests/test.hpp"

#include <math.h>

#include <algorithm>
#include <vector>

using namespace pl;

namespace {

constexpr int64_t kMs = 1000000, kUs = 1000, kSec = 1000000000, kBin = 500 * kMs;
constexpr int64_t kStart = 100 * kSec + 460 * kMs;   // the link comes up 40 ms before the end of a bin: its first bin holds 4 exchanges

struct Result { double shown_ppb = 0, refit_ppb = 0, worst_ns = 0; bool in_bound = true; };

// The link-up burst (100 Hz for 2 s), then 20 Hz, for `seconds`; one-way delays 350..450 us; every sample of bin number late_bin (0 = the first) is
// held up by late_down / late_up more.
Result run(double drift_ppb, double seconds, int64_t late_bin = -1, int64_t late_down = 0, int64_t late_up = 0) {
    uint64_t s = 88172645463325252ull;
    auto jitter = [&s] { s ^= s << 13; s ^= s >> 7; s ^= s << 17; return static_cast<int64_t>(s % 100000); };
    auto theta = [&](int64_t t) { return 3000 * kSec + static_cast<int64_t>(llround(drift_ppb * 1e-9 * static_cast<double>(t - kStart))); };
    SyncEstimator est;
    std::vector<SyncEstimator::BinRecord> bins;
    Result r;
    int64_t t = kStart;
    for (; t < kStart + static_cast<int64_t>(seconds * 1e9); t += t < kStart + 2 * kSec ? 10 * kMs : 50 * kMs) {
        const bool late = t / kBin - kStart / kBin == late_bin;
        const int64_t rx = t + 350 * kUs + jitter() + (late ? late_down : 0), tx = rx + 20 * kUs;
        const int64_t t4 = tx + 350 * kUs + jitter() + (late ? late_up : 0);
        est.add_sync(t, rx + theta(rx), tx + theta(tx), t4);
        est.tick(t4);
        SyncEstimator::BinRecord b[8];
        for (size_t n; (n = est.drain_bins(b, 8)) > 0;) bins.insert(bins.end(), b, b + n);
        const SyncEstimate e = est.estimate(t4);
        if (!e.valid) continue;
        const double err = fabs(e.offset_at(t4) - static_cast<double>(theta(t4)));
        r.worst_ns = std::max(r.worst_ns, err);
        r.in_bound = r.in_bound && err <= static_cast<double>(e.bound_ns);
    }
    r.shown_ppb = est.estimate(t).drift * 1e9;
    std::vector<double> sl;   // the refit: the median slope between the middles of two bins at least 1 s apart
    for (size_t i = 0; i < bins.size(); i++) for (size_t j = i + 1; j < bins.size(); j++) {
        const auto &a = bins[i], &b = bins[j];
        const double dt = 0.5 * static_cast<double>((b.td - a.td) + (b.tu - a.tu));
        if (a.accepted && b.accepted && dt >= 1e9) sl.push_back(0.5 * static_cast<double>((b.dd - a.dd) + (b.uu - a.uu)) / dt * 1e9);
    }
    if (!sl.empty()) { std::nth_element(sl.begin(), sl.begin() + static_cast<long>(sl.size() / 2), sl.end()); r.refit_ppb = sl[sl.size() / 2]; }
    return r;
}

}  // namespace

TEST(drift_display_is_the_injected_drift_on_an_even_link) {
    for (double d : {-100000.0, -50000.0, 0.0, 30000.0, 50000.0, 100000.0}) {
        const Result r = run(d, 9);
        CHECK_NEAR(r.shown_ppb, d, 2000);
        CHECK_NEAR(r.refit_ppb, d, 3000);
        CHECK(r.in_bound);
    }
}

// The failure of test_podlinkd_time on a loaded PC: -23,328 ppb shown for -50,000 injected.
TEST(drift_display_is_tilted_by_one_late_bin_but_offset_and_refit_are_not) {
    const Result even = run(-50000, 9);
    for (int dir = 0; dir < 2; dir++) {
        const Result r = run(-50000, 9, 0, dir ? 0 : 1700 * kUs, dir ? 1700 * kUs : 0);
        CHECK(fabs(r.shown_ppb + 50000) > 15000);          // if this fails the display fit became robust: then test_podlinkd_util.check_drift may assert it
        CHECK_NEAR(r.refit_ppb, -50000, 3000);
        CHECK(r.in_bound);
        CHECK(r.worst_ns <= even.worst_ns + 20 * kUs);     // the offset, which conversions use, does not notice
    }
    CHECK_NEAR(run(-50000, 60, 0, 0, 1700 * kUs).shown_ppb, -50000, 2000);   // a full window dilutes the late bin
}
