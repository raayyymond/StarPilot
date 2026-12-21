// sync.hpp - time synchronisation (design 5.3): the set-membership offset estimator with a published bound that is a
// theorem under the clock model of 5.1, the SYNC request scheduler, and the one-sided lower-envelope fit that maps the
// IMU's tick counter to pod time.
//
// Everything is a pure function of the timestamps supplied by the caller (no clock is read here), so it is
// deterministic under test. Time arguments are int64 nanoseconds; "comma" = the comma link clock (CLOCK_MONOTONIC_RAW),
// "pod" = the pod's CLOCK_MONOTONIC. theta(t) = pod - comma, t in comma time.
//
// THE MODEL (design 5.1; the bound holds under these and nothing else):
//   A1 theta is continuous (neither clock steps)   A2 |theta'| <= F (200 ppm used, 150 specified)
//   A3 |theta''| <= K (3 ppm/s used, 2 specified)    A4 delays >= 0 and a clock reading is at most e_q (100 ns) low.
//
// THE ESTIMATOR (5.3). Every down sample (d = t2 - t1: theta <= d + e_q) and every up sample (u = t_tx - t_rx:
// theta >= u - e_q) is a one-sided statement about theta at one instant. From A2, one sample bounds theta everywhere:
//     down i:  theta(t) <= d_i + e_q + F |t - t_i|        up j:  theta(t) >= u_j - e_q - F |t - t_j|
// From A3, two samples p, q (T = t_q - t_p >= 1 ms) bound theta everywhere, inside or outside [t_p, t_q]: the straight
// line through the true values w_p theta_p + w_q theta_q (w_q = (t - t_p) / T, w_p = 1 - w_q) differs from theta by at
// most (K / 2) |t - t_p| |t - t_q|, and theta_p, theta_q are bounded by their samples on the side the sign of their
// weight requires (a positive weight needs a down sample for an upper limit, a negative one an up sample):
//     theta(t) <= w_p y_p + w_q y_q + (K / 2) |t - t_p| |t - t_q| + e_q (|w_p| + |w_q|)     (lower limit: kinds exchanged,
//                                                                                              last two terms subtracted)
// U(t) = lowest upper limit, L(t) = highest lower limit. The truth lies in [L(t), U(t)] for ANY t. est(t) = centre
// minus the configured asymmetry, bound(t) = half-width + |asymmetry| + 2 ns. No fit, no slope, no rho, no acceptance
// threshold, no holdover constant: a loose sample loses the minimum, and ageing is inside the formulas.
//
// CONTINUITY. U(t) and L(t) are continuous in t: a pair term exists only on the side of its samples where the signs of
// its weights fit the kinds, and at the edge of that region (t = t_p or t_q) it equals the single-sample limit of that
// sample, so the term list also carries the single-sample limits of BOTH samples of every selected pair (not only of
// the newest bins). Without them a pair term whose older sample is not among the newest bins vanished discontinuously
// as t crossed that sample, est(t) jumped by up to 1.4 ms and a conversion of a stamp older than ~2 s landed where no
// fixed point exists (error up to 35 x the bound).
//
// BOUNDED MEMORY AND WORK. Stored: 120 bins of 0.5 s x (1 down + 1 up sample) = at most 240 samples (+ 2 for the open
// bin), one SyncEstimate (24 pairs + 32 singles), the 32 not yet drained BinRecords. About 20 KB in all, no allocation.
// Per sample: one bin update + one evaluation of at most 56 terms. Per rebuild (every 20 ms and after every SYNC
// response): at most 8 x 240 = 1,920 pair candidates at each of 3 instants = 5,760 limit evaluations plus 1,920
// slope checks, about 0.1 ms. Per estimate(t) / bound_at(t) / offset_at(t): at most 56 term evaluations; a conversion
// (convert(), at most 16 fixed-point rounds, normally 2 - 3) up to 112 per round; estimate() copies the term list
// (about 2 KB).
#ifndef PL_SYNC_HPP
#define PL_SYNC_HPP

#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include <algorithm>

namespace pl {

enum class SyncState : uint8_t { Init = 0, Locked = 1, Holdover = 2, Lost = 3 };
inline const char* sync_state_name(SyncState s) {
    switch (s) { case SyncState::Init: return "INIT"; case SyncState::Locked: return "LOCKED";
                 case SyncState::Holdover: return "HOLDOVER"; default: return "LOST"; }
}
constexpr int64_t kBoundInvalid = INT64_MAX;
// Added to every bound: the stamps are integers (each rounded by up to 0.5 ns), so a noiseless corridor can be exceeded by 1 ns.
constexpr double kBoundSlackNs = 2.0;

// Stamps (either clock, nanoseconds) outside [0, kStampLimit] are garbage: rejected before any arithmetic, so that
// the difference of two accepted stamps can never overflow an int64. 2^61 ns = 73 years.
constexpr int64_t kStampLimit = int64_t(1) << 61;
inline bool stamp_plausible(int64_t t) { return t >= 0 && t <= kStampLimit; }
// A u64 stamp from the wire as int64; anything above kStampLimit becomes -1 (implausible: the estimator rejects it).
inline int64_t stamp_from_wire(uint64_t v) { return v <= static_cast<uint64_t>(kStampLimit) ? static_cast<int64_t>(v) : -1; }

// One bin winner: a down sample (y = d = t2 - t1, taken at comma time t = t1) or an up sample (y = u = t_tx - t_rx,
// taken at t = t_rx), y relative to the estimator's base (the first sample after a reset).
struct SyncSample { int64_t t = 0; double y = 0; bool down = false; };
struct SyncPair { SyncSample p, q; };   // p older than q

// Limit of the pair (p older, q newer) on theta(t) (design 5.3 item 2). Returns +1 and the upper limit, -1 and the lower
// limit, or 0 when the pair gives none at t (the kinds do not fit the signs of the weights, or the baseline is under 1 ms).
inline int sync_pair_limit(const SyncSample& p, const SyncSample& q, int64_t t, double K, double eq, double* v) {
    const double T = static_cast<double>(q.t - p.t);
    if (!(T >= 1e6)) return 0;
    const double dp = static_cast<double>(t) - static_cast<double>(p.t), dq = static_cast<double>(t) - static_cast<double>(q.t);
    const double wq = dp / T, wp = -dq / T;
    const double V = wp * p.y + wq * q.y;
    const double R = 0.5 * K * fabs(dp) * fabs(dq) / 1e9 + eq * (fabs(wp) + fabs(wq));
    if ((wp >= 0 ? p.down : !p.down) && (wq >= 0 ? q.down : !q.down)) { *v = V + R; return 1; }
    if ((wp >= 0 ? !p.down : p.down) && (wq >= 0 ? !q.down : q.down)) { *v = V - R; return -1; }
    return 0;
}

// Snapshot of the estimator: the term list and the constants it was built with. offset_at / bound_at evaluate the terms
// at the stamp's own time, and every term is checked for the sign rule at that time, so a term chosen for "now" is
// never used where it is not valid. bound_at is NOT convex in t: a consumer that converts several stamps takes the
// maximum of bound_at over the stamps it converts, not over the two ends of their span.
struct SyncEstimate {
    static constexpr int kMaxPairs = 24, kMaxSingles = 32;   // singles: the newest bins' samples (8) + the older sample of each pair
    using Sample = SyncSample;
    using Pair = SyncPair;
    SyncState state = SyncState::Init;
    bool valid = false;           // usable: LOCKED or HOLDOVER, with limits on both sides
    double offset_ns = 0;         // DISPLAY LINE ONLY (do not convert with it): est(t_ref_ns) ...
    double drift = 0;             // ... and the mean of the best upper and lower pair slopes (dimensionless, 50 ppm = 5e-5)
    int64_t t_ref_ns = 0;         // comma time of the last rebuild
    int64_t bound_ns = kBoundInvalid;  // bound_at(as_of_ns), kBoundInvalid if not valid
    int64_t sigma_ns = 0;         // the estimate's own noise: RMS (10 s) of how much est(t) of one instant changed between rebuilds
    uint32_t exchanges = 0;       // SYNC exchanges since the last reset / discard / loss
    uint32_t steps = 0;           // estimate discarded by check a, b or c (never by LOST), since construction
    uint32_t violations = 0;      // check a: sample outside the limits in force, or limits that cross
    uint32_t model_violations = 0;  // check c: pod fault bit 9, or pair slopes proving an offset beyond F
    uint32_t tx_regressions = 0;  // check b: t_tx of a message below that of the message before it
    uint32_t garbage = 0;         // implausible stamps rejected since construction
    uint32_t epoch = 0;           // bumped whenever the estimate is discarded (reset, step, loss): never compare conversions of different epochs
    bool clock_model_violated = false;   // check a or c fired within the last 60 s (timeFlags.clockModelViolated). While it is set the
                                         // estimate is NOT valid: it clears 60 s after the last violation (every violation discards
                                         // the window, so what is trusted afterwards is exactly one clean window) or on reset()
    uint32_t bins_held = 0;       // bins of the window holding at least one sample
    int64_t last_sample_ns = 0;   // comma time of the newest sample (0 = none yet)
    int64_t as_of_ns = 0;         // the time estimate() was taken for (starting point of the conversion's fixed point)
    // the terms
    double base = 0;              // y values are relative to this (ns)
    double asym = 0;              // configured asymmetry (ns), subtracted from the estimate, added to the bound
    double F = 200e-6, K = 3e-6, eq = 100.0;
    int npairs = 0, nsingles = 0;
    Pair pairs[kMaxPairs];
    Sample singles[kMaxSingles];

    // U(t), L(t) in y units (relative to base). False if one side has no term valid at t.
    bool limits(int64_t t, double* U, double* L) const {
        double u = 1e300, l = -1e300;
        for (int i = 0; i < nsingles; i++) {
            const Sample& s = singles[i];
            const double w = F * fabs(static_cast<double>(t) - static_cast<double>(s.t));
            if (s.down) u = std::min(u, s.y + eq + w); else l = std::max(l, s.y - eq - w);
        }
        for (int i = 0; i < npairs; i++) {
            double v;
            const int k = sync_pair_limit(pairs[i].p, pairs[i].q, t, K, eq, &v);
            if (k > 0) u = std::min(u, v); else if (k < 0) l = std::max(l, v);
        }
        *U = u; *L = l;
        return u < 1e299 && l > -1e299;
    }
    // est(t): theta at comma time t (pod - comma), the configured asymmetry already subtracted.
    double offset_at(int64_t t_comma) const {
        double U, L;
        if (!limits(t_comma, &U, &L)) return offset_ns + drift * (static_cast<double>(t_comma) - static_cast<double>(t_ref_ns));   // no limit on one side: display line
        return base + 0.5 * (U + L) - asym;
    }
    // Bound on the CONVERSION error at the stamp: |pod_to_comma(pod stamp of an event at t) - t| <= bound_at(converted
    // stamp). |est(t) - theta(t)| <= (U - L) / 2 + |asym| for every t, and the conversion is the fixed point
    // t* = t_p - est(t*) of the true map t = t_p - theta(t): |t* - t| <= bound(t*) + F |t* - t|, hence the factor
    // 1 / (1 - F) (+0.02 %). kBoundInvalid if not valid.
    int64_t bound_at(int64_t t_comma) const {
        if (!valid) return kBoundInvalid;
        double U, L;
        if (!limits(t_comma, &U, &L)) return kBoundInvalid;
        return bound_of(U, L);
    }
    int64_t bound_of(double U, double L) const {
        const double b = (std::max(0.5 * (U - L), 0.0) + fabs(asym) + kBoundSlackNs) / (1.0 - F);
        return b < 1e18 ? static_cast<int64_t>(ceil(b)) : kBoundInvalid;
    }
    // Pod time -> comma time with its published bound. The conversion is the fixed point t* = t_pod - est(t*) of the
    // true map t = t_pod - theta(t). Start at t = as_of; each round sets t = t_pod - round(est(t)); stop when the
    // RESIDUAL r = t - t_pod + est(t) (exact, in ns, rounding included) is within kConvergedNs (2 ns), after at most
    // kMaxRounds (16) rounds (each round shrinks the distance to the fixed point by the slope of est, normally 2e-4:
    // 2 - 3 rounds). The error against the true time t of the event:
    //   t* - t = [theta(t) - theta(t*)] + [theta(t*) - est(t*)] + r  =>  |t* - t| <= (halfwidth(t*) + |asym| + 2 + |r|) / (1 - F)
    // and that is the published bound_ns (rounded up), so it stays a bound whatever r is. The conversion is INVALID
    // (ok = false, bound_ns = kBoundInvalid) if: the estimate is not valid; there is no limit on one side at a time
    // visited; |r| does not reach kConvergedNs in kMaxRounds rounds; or t* is more than kMaxStampAgeNs (60 s, the window
    // the estimate is built from) from as_of. Stamps older than that are not converted: the window holds no samples
    // there. Saturating, so that absurd stamps cannot overflow.
    static constexpr double kConvergedNs = 2.0;
    static constexpr int kMaxRounds = 16;
    static constexpr int64_t kMaxStampAgeNs = 60000000000ll;
    struct Conversion {
        bool ok = false;
        int64_t t_comma = 0;            // t* (best effort also when !ok)
        double residual_ns = 0;         // r at t*
        int64_t bound_ns = kBoundInvalid;
    };
    Conversion convert(int64_t t_pod) const {
        Conversion c;
        int64_t t = as_of_ns;
        c.t_comma = sat_add(t_pod, -rounded_offset(t));          // best effort for an invalid result
        if (!valid) return c;
        double U = 0, L = 0, r = 0;
        bool done = false;
        for (int i = 0; i < kMaxRounds && !done; i++) {
            const int64_t tn = sat_add(t_pod, -rounded_offset(t));
            c.t_comma = tn;
            int64_t age, dd;
            if (__builtin_sub_overflow(tn, as_of_ns, &age) || age > kMaxStampAgeNs || age < -kMaxStampAgeNs) return c;
            if (__builtin_sub_overflow(tn, t_pod, &dd) || !limits(tn, &U, &L)) return c;
            r = static_cast<double>(dd) + base + 0.5 * (U + L) - asym;
            t = tn;
            done = fabs(r) <= kConvergedNs;
        }
        if (!done) return c;
        const double b = (std::max(0.5 * (U - L), 0.0) + fabs(asym) + kBoundSlackNs + fabs(r)) / (1.0 - F);
        if (!(b < 1e18)) return c;
        c.ok = true; c.residual_ns = r; c.bound_ns = static_cast<int64_t>(ceil(b));
        return c;
    }
    // The converted time alone (see convert(); says nothing about validity: use convert() whenever a bound is needed).
    int64_t pod_to_comma(int64_t t_pod) const { return convert(t_pod).t_comma; }
    // Comma time -> pod time.
    int64_t comma_to_pod(int64_t t_comma) const { return sat_add(t_comma, rounded_offset(t_comma)); }

 private:
    int64_t rounded_offset(int64_t t) const {
        const double o = offset_at(t);
        return o > 4e18 ? static_cast<int64_t>(4e18) : o < -4e18 ? -static_cast<int64_t>(4e18) : static_cast<int64_t>(llround(o));
    }
    static int64_t sat_add(int64_t a, int64_t b) {
        int64_t r;
        if (__builtin_add_overflow(a, b, &r)) return b > 0 ? INT64_MAX : INT64_MIN;
        return r;
    }
};

// Tunables of the estimator; defaults are the values of design 5.1 / 5.3.
struct SyncParams {
    double F = 200e-6;                       // frequency offset limit used (specified 150 ppm)
    double K = 3e-6;                         // drift-rate limit used, 1/s (specified 2 ppm/s)
    double eq = 100.0;                       // ns: a clock reading is at most this below the true time
    int64_t bin_ns = 500000000;              // bin width
    int window_bins = 120;                   // 60 s
    int newest_bins = 4;                     // the "newer" sample of a pair comes from these (2 s)
    int64_t rebuild_ns = 20000000;           // term list rebuilt at least this often (and after every SYNC response)
    int64_t back1_ns = 100000000, back2_ns = 300000000;   // the other two instants the terms are chosen for
    int64_t violation_tol_ns = 2000;         // a sample this far outside the limits in force is a violation
    int64_t holdover_after_ns = 2000000000;
    int64_t lost_after_ns = 10000000000;
    int64_t lost_bound_ns = 5000000;
    int64_t model_flag_ns = 60000000000;     // timeFlags.clockModelViolated stays this long after check c
    uint32_t init_exchanges = 20;
};

class SyncEstimator {
 public:
    using Params = SyncParams;
    static constexpr int kRing = 128;
    static constexpr int kBest = 4;      // lowest upper / highest lower limits kept per instant

    explicit SyncEstimator(const Params& p = Params()) : p_(p) { cur_.F = p.F; cur_.K = p.K; cur_.eq = p.eq; reset(); }

    // Forget everything (new pod session_id, link re-established). The counters and the asymmetry setting are kept;
    // the epoch advances.
    void reset() {
        clear_all();
        model_until_ = 0;
        state_ = SyncState::Init;
        npend_ = 0; reported_ = INT64_MIN;
        epoch_++;
    }
    // Calibrated constant asymmetry (5.3): subtracted from the estimate, added to the bound. Default 0. The limits do
    // not depend on it, so any value keeps the bound a bound; a wrong value shows up as a wider bound.
    void set_asymmetry_ns(int64_t ns) { cur_.asym = static_cast<double>(ns); }

    // One SYNC exchange: t1 = request t_tx (comma), t2 = pod rx stamp, t3 = response t_tx (pod), t4 = comma rx.
    void add_sync(int64_t t1, int64_t t2, int64_t t3, int64_t t4) {
        exchanges_++;
        add_down(t1, t2);
        add_up(t4, t3);
        rebuild(t4);
    }
    // Down sample d = t2 - t1 >= theta, taken at comma time t1. A sample below L(t1) - 2 us contradicts the limits in
    // force: check a (the estimate is discarded before it can be used again).
    void add_down(int64_t t1_comma, int64_t t2_pod) {
        if (!stamp_plausible(t1_comma) || !stamp_plausible(t2_pod)) { garbage_++; return; }
        add(true, t1_comma, t2_pod - t1_comma);
    }
    // Up sample u = t_tx - t_rx <= theta, taken at comma time t_rx. Only for messages of one packet (wire <= 1024).
    // Check b: t_tx lower than that of the previous such message (one transmit thread, one endpoint) is a pod clock step; it starts the 60 s model hold.
    void add_up(int64_t t_rx_comma, int64_t t_tx_pod) {
        if (!stamp_plausible(t_rx_comma) || !stamp_plausible(t_tx_pod)) { garbage_++; return; }
        if (have_last_tx_ && t_tx_pod < last_tx_) {   // a pod clock step: discard AND hold, like checks a and c (frames stamped before the
            tx_regressions_++;                       // step must not convert after a quick re-lock)
            model_until_ = std::max(model_until_, t_rx_comma + p_.model_flag_ns);
            discard();
        }
        last_tx_ = t_tx_pod; have_last_tx_ = true;
        add(false, t_rx_comma, t_tx_pod - t_rx_comma);
    }
    // True if a message of this wire length qualifies as an up sample.
    static bool up_eligible(size_t wire_len) { return wire_len <= 1024; }
    // Check c from outside: pod fault bit 9 (the pod's clock check found MONOTONIC disciplined). Discards the estimate
    // and flags the clock model as violated for 60 s.
    void note_model_violation(int64_t now) {
        model_viol_++;
        model_until_ = now + p_.model_flag_ns;
        discard();
    }

    // Raw record of one closed bin (for offline re-estimation): the winning (lowest) down sample d = t2 - t1 taken at
    // comma time td, the winning (highest) up sample u = t_tx - t_rx taken at comma time tu, how many samples of each
    // kind fell in the bin. `accepted` = the bin holds both a down and an up sample; `violation` is always false (kept
    // for the schema). Values are not detrended.
    struct BinRecord {
        int64_t idx = 0, t_start_ns = 0;
        bool has_d = false, has_u = false, accepted = false;
        int64_t td = 0, dd = 0, tu = 0, uu = 0;
        uint32_t nd = 0, nu = 0;
        bool violation = false;
    };
    // Move the bins closed since the last call into out (oldest first, at most cap); returns how many. At most 32
    // are kept between calls (the oldest are dropped).
    size_t drain_bins(BinRecord* out, size_t cap) {
        const size_t n = std::min<size_t>(cap, npend_);
        for (size_t i = 0; i < n; i++) out[i] = pend_[i];
        for (size_t i = n; i < npend_; i++) pend_[i - n] = pend_[i];
        npend_ -= n;
        return n;
    }

    // Call as often as convenient with the current comma time (the service tick): reports closed bins, rebuilds the
    // term list every 20 ms, runs the state labels (HOLDOVER after 2 s without a sample; LOST after 10 s or when
    // bound(now) exceeds 5 ms: bins cleared, epoch incremented).
    void tick(int64_t now) {
        close_bins(now);
        if (have_base_ && now - last_rb_ >= p_.rebuild_ns) rebuild(now);
        if (state_ == SyncState::Locked || state_ == SyncState::Holdover) {
            if (lost_at(now)) lose(); else state_ = now - last_sample_ns_ > p_.holdover_after_ns ? SyncState::Holdover : SyncState::Locked;
        }
    }

    uint32_t steps() const { return steps_; }
    uint32_t epoch() const { return epoch_; }
    uint32_t garbage() const { return garbage_; }
    // Current estimate as of comma time now.
    SyncEstimate estimate(int64_t now) const {
        SyncEstimate r = cur_;
        r.exchanges = exchanges_;
        r.steps = steps_; r.violations = violations_; r.model_violations = model_viol_; r.tx_regressions = tx_regressions_;
        r.garbage = garbage_; r.epoch = epoch_;
        r.clock_model_violated = model_until_ != 0 && now < model_until_;
        r.last_sample_ns = last_sample_ns_;
        r.bins_held = bins_held();
        r.sigma_ns = static_cast<int64_t>(llround(sqrt(msq_)));
        r.as_of_ns = now;
        SyncState st = state_;
        double U = 0, L = 0;
        const bool have = r.limits(now, &U, &L);
        int64_t b = have ? r.bound_of(U, L) : kBoundInvalid;
        if (st == SyncState::Locked || st == SyncState::Holdover) {
            st = now - last_sample_ns_ > p_.holdover_after_ns ? SyncState::Holdover : SyncState::Locked;
            if (lost_at(now) || (have && b > p_.lost_bound_ns)) st = SyncState::Lost;
        }
        r.state = st;
        // while the model is known to be broken (check a or c within the last 60 s) the estimate must not look valid
        r.valid = (st == SyncState::Locked || st == SyncState::Holdover) && have && b != kBoundInvalid && !r.clock_model_violated;
        r.bound_ns = r.valid ? b : kBoundInvalid;
        return r;
    }

 private:
    struct Bin {
        int64_t idx = INT64_MIN;
        bool has_d = false, has_u = false;
        SyncSample d, u;
        double kd = 0, ku = 0, bsel = 0;   // detrended keys (selection only: which sample wins never affects validity)
        int64_t raw_d = 0, raw_u = 0;
        uint32_t nd = 0, nu = 0;
    };
    struct Cand { double v; int ip, iq; };

    static int64_t fdiv(int64_t a, int64_t b) { int64_t q = a / b; if ((a % b != 0) && ((a < 0) != (b < 0))) q--; return q; }
    static size_t slot(int64_t idx) { return static_cast<size_t>(((idx % kRing) + kRing) % kRing); }

    void clear_all() {
        for (auto& b : bins_) b = Bin();
        have_base_ = false; base_ = 0; bsel_ = 0; drift_disp_ = 0; have_disp_ = false;
        newest_idx_ = INT64_MIN;
        have_last_tx_ = false; last_tx_ = 0;
        exchanges_ = 0;
        cur_.npairs = cur_.nsingles = 0;
        cur_.offset_ns = cur_.drift = 0; cur_.t_ref_ns = 0; cur_.base = 0;
        last_rb_ = 0; prev_rb_ = -1;
        last_sample_ns_ = 0;
        msq_ = 0;
    }
    uint32_t bins_held() const {
        uint32_t n = 0;
        for (const Bin& b : bins_) if (b.idx != INT64_MIN && newest_idx_ != INT64_MIN && b.idx > newest_idx_ - p_.window_bins && (b.has_d || b.has_u)) n++;
        return n;
    }
    bool lost_at(int64_t now) const {
        if (now - last_sample_ns_ > p_.lost_after_ns) return true;
        double U, L;
        return cur_.limits(now, &U, &L) && cur_.bound_of(U, L) > p_.lost_bound_ns;
    }
    // The estimate is discarded: a violation, a regression, a model violation. Start over exactly as at start-up.
    void discard() {
        steps_++;
        clear_all();
        state_ = SyncState::Init;
        epoch_++;
    }
    void lose() {
        clear_all();
        state_ = SyncState::Lost;
        epoch_++;
    }

    void add(bool down, int64_t t, int64_t raw) {
        if (!have_base_) { base_ = raw; have_base_ = true; cur_.base = static_cast<double>(base_); }
        double y = static_cast<double>(raw - base_);
        if (cur_.npairs + cur_.nsingles > 0) {                  // check a: against the limits in force at the sample's own time
            double U, L;
            if (cur_.limits(t, &U, &L)) {
                const double tol = static_cast<double>(p_.violation_tol_ns);
                if (down ? y < L - tol : y > U + tol) {
                    violations_++;
                    model_until_ = std::max(model_until_, t + p_.model_flag_ns);   // check a is a model violation like check c
                    discard();
                    base_ = raw; have_base_ = true; cur_.base = static_cast<double>(base_); y = 0;
                }
            }
        }
        if (state_ == SyncState::Lost) state_ = SyncState::Init;
        if (t > last_sample_ns_) last_sample_ns_ = t;
        const int64_t idx = fdiv(t, p_.bin_ns);
        if (newest_idx_ != INT64_MIN && idx <= newest_idx_ - p_.window_bins) return;   // too old
        if (idx > newest_idx_) newest_idx_ = idx;
        Bin& b = bins_[slot(idx)];
        if (b.idx != idx) { b = Bin(); b.idx = idx; b.bsel = bsel_; }
        const double key = y - b.bsel * static_cast<double>(t - idx * p_.bin_ns);
        if (down) {
            b.nd++;
            if (!b.has_d || key < b.kd) { b.has_d = true; b.kd = key; b.d.t = t; b.d.y = y; b.d.down = true; b.raw_d = raw; }
        } else {
            b.nu++;
            if (!b.has_u || key > b.ku) { b.has_u = true; b.ku = key; b.u.t = t; b.u.y = y; b.u.down = false; b.raw_u = raw; }
        }
    }

    // Report the bins that closed (their index is below the one `now` is in), once each.
    void close_bins(int64_t now) {
        const int64_t cur = fdiv(now, p_.bin_ns);
        const int64_t from = std::max<int64_t>({reported_ + 1, cur - p_.window_bins, 0});
        for (int64_t i = from; i < cur; i++) {
            const Bin& b = bins_[slot(i)];
            if (b.idx != i) continue;
            BinRecord r;
            r.idx = i; r.t_start_ns = i * p_.bin_ns; r.has_d = b.has_d; r.has_u = b.has_u; r.accepted = b.has_d && b.has_u;
            r.td = b.d.t; r.dd = b.raw_d; r.tu = b.u.t; r.uu = b.raw_u; r.nd = b.nd; r.nu = b.nu;
            if (npend_ == kPend) { for (size_t k = 1; k < kPend; k++) pend_[k - 1] = pend_[k]; npend_--; }
            pend_[npend_++] = r;
        }
        if (cur - 1 > reported_) reported_ = cur - 1;
    }

    static void insert_best(Cand* arr, int* n, const Cand& c, bool lower_better) {
        int pos = *n;
        while (pos > 0 && (lower_better ? c.v < arr[pos - 1].v : c.v > arr[pos - 1].v)) pos--;
        if (pos >= kBest) return;
        if (*n < kBest) (*n)++;
        for (int k = *n - 1; k > pos; k--) arr[k] = arr[k - 1];
        arr[pos] = c;
    }
    static bool same(const SyncPair& a, const SyncPair& b) {
        return a.p.t == b.p.t && a.q.t == b.q.t && a.p.down == b.p.down && a.q.down == b.q.down;
    }

    // Rebuild the term list at comma time `now` (design 5.3): the newer sample q from the newest bins, the older p from
    // any bin; at each of three instants (now, now - 100 ms, now - 300 ms) the 4 lowest upper and 4 highest lower
    // limits are kept (at most 24 pairs), plus the single-sample limits of the newest bins (at most 8).
    void rebuild(int64_t now) {
        last_rb_ = now;
        if (newest_idx_ == INT64_MIN) { cur_.npairs = cur_.nsingles = 0; return; }
        SyncSample all[2 * kRing], nw[8];
        int na = 0, nn = 0;
        const int nmax_new = static_cast<int>(sizeof(nw) / sizeof(nw[0]));
        for (int64_t i = std::max<int64_t>(newest_idx_ - p_.window_bins + 1, 0); i <= newest_idx_; i++) {
            const Bin& b = bins_[slot(i)];
            if (b.idx != i) continue;
            const bool is_new = i > newest_idx_ - p_.newest_bins;
            if (b.has_d) { all[na++] = b.d; if (is_new && nn < nmax_new) nw[nn++] = b.d; }
            if (b.has_u) { all[na++] = b.u; if (is_new && nn < nmax_new) nw[nn++] = b.u; }
        }
        SyncEstimate next = cur_;
        next.npairs = 0;
        next.nsingles = nn;
        for (int i = 0; i < nn; i++) next.singles[i] = nw[i];
        // check c: the pair slopes. An up sample p and a later down sample q: theta_q - theta_p <= y_q - y_p + 2 e_q, so
        // the mean slope is at most that over T; below -F the offset left the model. A down p and a later up q: the
        // mean slope is at least (y_q - y_p - 2 e_q) / T; above F the same.
        for (int iq = 0; iq < nn; iq++) {
            for (int ip = 0; ip < na; ip++) {
                const double T = static_cast<double>(nw[iq].t - all[ip].t);
                if (!(T >= 1e6) || all[ip].down == nw[iq].down) continue;
                const double dy = nw[iq].y - all[ip].y;
                if ((!all[ip].down && dy + 2 * p_.eq + kBoundSlackNs < -p_.F * T) || (all[ip].down && dy - 2 * p_.eq - kBoundSlackNs > p_.F * T)) {
                    model_viol_++;
                    model_until_ = now + p_.model_flag_ns;
                    discard();
                    return;
                }
            }
        }
        // The displayed drift, and the detrending of the next bins' selection keys (never validity): the mean of the least-squares
        // slopes through the down winners and through the up winners of the window (pair slopes over a few ms are far too noisy).
        double ls[2] = {0, 0};
        bool have_ls[2] = {false, false};
        for (int dn = 0; dn < 2; dn++) {
            double n = 0, st = 0, sy = 0, stt = 0, sty = 0, tmin = 1e300, tmax = -1e300;
            const double y0 = na ? all[0].y : 0;
            for (int i = 0; i < na; i++) {
                if (all[i].down != (dn == 0)) continue;
                const double t = static_cast<double>(all[i].t - now), y = all[i].y - y0;
                n++; st += t; sy += y; stt += t * t; sty += t * y;
                tmin = std::min(tmin, t); tmax = std::max(tmax, t);
            }
            const double den = n * stt - st * st;
            if (n >= 4 && tmax - tmin >= 3e9 && den > 0) {
                ls[dn] = (n * sty - st * sy) / den;
                have_ls[dn] = std::fabs(ls[dn]) <= p_.F;
            }
        }
        const int64_t backs[3] = {0, p_.back1_ns, p_.back2_ns};
        double slope_hi = 0, slope_lo = 0;
        bool have_hi = false, have_lo = false;
        for (int bi = 0; bi < 3; bi++) {
            const int64_t te = now - backs[bi];
            Cand up[kBest], lo[kBest];
            int nup = 0, nlo = 0;
            for (int iq = 0; iq < nn; iq++) {
                for (int ip = 0; ip < na; ip++) {
                    if (all[ip].t >= nw[iq].t) continue;
                    double v;
                    const int k = sync_pair_limit(all[ip], nw[iq], te, p_.K, p_.eq, &v);
                    if (k > 0) insert_best(up, &nup, Cand{v, ip, iq}, true);
                    else if (k < 0) insert_best(lo, &nlo, Cand{v, ip, iq}, false);
                }
            }
            if (bi == 0) {
                if (nup) { const SyncSample& a = all[up[0].ip]; const SyncSample& b = nw[up[0].iq]; slope_hi = (b.y - a.y) / static_cast<double>(b.t - a.t); have_hi = true; }
                if (nlo) { const SyncSample& a = all[lo[0].ip]; const SyncSample& b = nw[lo[0].iq]; slope_lo = (b.y - a.y) / static_cast<double>(b.t - a.t); have_lo = true; }
            }
            for (int pass = 0; pass < 2; pass++) {
                const Cand* c = pass ? lo : up;
                const int n = pass ? nlo : nup;
                for (int i = 0; i < n; i++) {
                    const SyncPair pr{all[c[i].ip], nw[c[i].iq]};
                    bool dup = false;
                    for (int k = 0; k < next.npairs; k++) if (same(next.pairs[k], pr)) { dup = true; break; }
                    if (!dup && next.npairs < SyncEstimate::kMaxPairs) next.pairs[next.npairs++] = pr;
                }
            }
        }
        // continuity: the single-sample limits of both samples of every selected pair (see the header comment)
        for (int k = 0, np = next.npairs; k < np; k++) {
            for (int e = 0; e < 2; e++) {
                const SyncSample& s = e ? next.pairs[k].q : next.pairs[k].p;
                bool have = false;
                for (int j = 0; j < next.nsingles; j++) if (next.singles[j].t == s.t && next.singles[j].down == s.down) { have = true; break; }
                if (!have && next.nsingles < SyncEstimate::kMaxSingles) next.singles[next.nsingles++] = s;
            }
        }
        if (have_ls[0] || have_ls[1]) {
            const double sl = have_ls[0] && have_ls[1] ? 0.5 * (ls[0] + ls[1]) : have_ls[0] ? ls[0] : ls[1];
            bsel_ = sl;
            drift_disp_ = sl;
            have_disp_ = true;
        } else if (have_hi && have_lo) {
            bsel_ = 0.5 * (slope_hi + slope_lo);
            // fallback until a window of 3 s exists: the best pair slopes (noisy; the display line carries no accuracy claim)
            drift_disp_ = bsel_;
            have_disp_ = true;
        }
        double U, L;
        if (next.limits(now, &U, &L) && L > U + kBoundSlackNs) {   // check a: limits that cross
            violations_++;
            model_until_ = now + p_.model_flag_ns;
            discard();
            return;
        }
        // the estimate's own noise: how much est(t) of the previous rebuild's instant changed with this rebuild
        double U0, L0, U1, L1;
        if (prev_rb_ >= 0 && cur_.limits(prev_rb_, &U0, &L0) && next.limits(prev_rb_, &U1, &L1)) {
            const double dv = 0.5 * ((U1 + L1) - (U0 + L0));
            const double dt = static_cast<double>(now - prev_rb_) / 1e9;
            const double a = exp(-dt / 5.0);        // time constant 5 s: the mean age of a 10 s window
            msq_ = a * msq_ + (1 - a) * dv * dv;
        }
        next.t_ref_ns = now;
        next.drift = have_disp_ ? drift_disp_ : cur_.drift;
        next.offset_ns = (U < 1e299 && L > -1e299) ? next.base + 0.5 * (U + L) - next.asym : cur_.offset_ns;
        cur_ = next;
        prev_rb_ = now;
        if (state_ == SyncState::Init && exchanges_ >= p_.init_exchanges && cur_.nsingles > 0) {
            if (cur_.limits(now, &U, &L)) state_ = SyncState::Locked;
        }
    }

    static constexpr size_t kPend = 32;
    BinRecord pend_[kPend];
    size_t npend_ = 0;
    int64_t reported_ = INT64_MIN;
    Params p_;
    Bin bins_[kRing];
    SyncEstimate cur_;
    bool have_base_ = false, have_last_tx_ = false;
    int64_t base_ = 0, last_tx_ = 0, newest_idx_ = INT64_MIN, last_rb_ = 0, prev_rb_ = -1, last_sample_ns_ = 0, model_until_ = 0;
    double bsel_ = 0, msq_ = 0, drift_disp_ = 0;
    bool have_disp_ = false;
    SyncState state_ = SyncState::Init;
    uint32_t exchanges_ = 0, steps_ = 0, violations_ = 0, model_viol_ = 0, tx_regressions_ = 0, garbage_ = 0, epoch_ = 0;
};

// ---- SYNC request scheduler ---------------------------------------------------------------------------------
// Random periods so the request phase never locks to the host's 125 us polling (5.3): uniform 40-60 ms
// normally, 5-15 ms during the link-up burst (100 Hz for 2 s), 0.9-1.1 s in STANDBY (nominal 1 Hz).
class SyncSchedule {
 public:
    enum Mode { Normal, Burst, Standby };
    explicit SyncSchedule(uint64_t seed = 0x2545F4914F6CDD1Dull) : s_(seed ? seed : 1) {}
    // Interval to the next request, nanoseconds.
    int64_t next_interval_ns(Mode m) {
        const int64_t lo = m == Burst ? 5000000 : m == Standby ? 900000000 : 40000000;
        const int64_t hi = m == Burst ? 15000000 : m == Standby ? 1100000000 : 60000000;
        return lo + static_cast<int64_t>(rnd() % static_cast<uint64_t>(hi - lo + 1));
    }

 private:
    uint64_t rnd() { s_ ^= s_ << 13; s_ ^= s_ >> 7; s_ ^= s_ << 17; return s_; }
    uint64_t s_;
};

// ---- SyncClient: the one SYNC driver (comma / host side) -------------------------------------------------------
// Everything both podlinkd and podbench need to run the time sync, so that the bench measures what production does:
// the request schedule (burst after link-up, after any discard or loss of the estimate, and on STANDBY -> ACTIVE;
// normal; standby), the token ring that remembers t1 (the t_tx stamp the transport put into the header of each request)
// until its response arrives, feeding the SYNC exchanges and the one-packet up samples into one SyncEstimator (which
// does the plausibility and consistency checks itself, so every user gets the same ones).
//
//   SyncClient sc;                                  // per link session
//   sc.service(now, standby, [&](uint32_t token, int64_t* t1) {   // sends SYNC_REQ(token, now); t1 = header stamp
//       return send_sync_req(token, now, t1); });
//   on SYNC_RSP:   sc.on_response(token, t2_ns, hdr.t_tx_ns, rx.t_rx_ns);
//   on any other one-packet message from the pod:   sc.on_one_way(rx.wire_len, rx.t_rx_ns, hdr.t_tx_ns);
//   on pod fault bit 9 (clock check):   sc.note_pod_clock_fault(now);
//   feed the message's own sample FIRST, then sc.estimate(now) and convert its stamps;
//   if (sc.take_reset()) { the estimate was discarded: restart IMU clock, jitter chains ... }
class SyncClient {
 public:
    static constexpr int kTokens = 64;
    enum class Rsp { Ok, Unknown, Garbage };
    struct Counters { uint64_t sent = 0, responses = 0, unknown = 0, garbage = 0, resets = 0; };

    explicit SyncClient(uint64_t seed = 0x2545F4914F6CDD1Dull, const SyncParams& p = SyncParams(), int64_t burst_ns = 2000000000ll)
        : est_(p), sched_(seed), burst_ns_(burst_ns) {}

    // New link session (new pod session_id, reconnect): everything starts over; a burst of requests begins now.
    void reset(int64_t now) {
        est_.reset();
        clear_tokens();
        last_epoch_ = est_.epoch();
        reset_pending_ = false;
        prev_standby_ = false;
        restart_burst(now);
    }
    // Next request at once, then 100 Hz for burst_ns.
    void restart_burst(int64_t now) { burst_until_ = now + burst_ns_; next_ = now; }
    void set_asymmetry_ns(int64_t ns) { est_.set_asymmetry_ns(ns); }
    // Pod fault bit 9 (check c): discards the estimate, flags clockModelViolated for 60 s, bursts.
    void note_pod_clock_fault(int64_t now) { est_.note_model_violation(now); note_resets(now); }

    // Run the estimator's bin logic and send the next request if one is due. send(token, &t1) must transmit a SYNC_REQ
    // carrying the token and set *t1 to the t_tx stamp of that frame (comma clock); it returns false if nothing was
    // sent. Returns true if a request was sent. A change of `standby` from true to false starts the burst.
    template <class Send> bool service(int64_t now, bool standby, Send&& send) {
        est_.tick(now);
        note_resets(now);
        if (prev_standby_ && !standby) restart_burst(now);
        prev_standby_ = standby;
        if (now < next_) return false;
        const SyncSchedule::Mode mode = now < burst_until_ ? SyncSchedule::Burst : (standby ? SyncSchedule::Standby : SyncSchedule::Normal);
        next_ = now + sched_.next_interval_ns(mode);
        if (++token_ == 0) token_ = 1;
        int64_t t1 = 0;
        if (!send(token_, &t1)) return false;
        ring_[token_ % kTokens] = {token_, t1};
        cnt_.sent++;
        return true;
    }
    // A SYNC_RSP: t2 = pod rx stamp of the request (payload), t3 = pod t_tx of the response (header), t4 = comma rx.
    // If t1_out is given it receives the request's t1 (for round-trip statistics).
    Rsp on_response(uint32_t token, uint64_t t2_pod, uint64_t t3_pod, int64_t t4_comma, int64_t* t1_out = nullptr) {
        Slot& sl = ring_[token % kTokens];
        if (token == 0 || sl.token != token) { cnt_.unknown++; return Rsp::Unknown; }
        const int64_t t1 = sl.t1;
        sl.token = 0;
        if (t1_out) *t1_out = t1;
        const int64_t t2 = stamp_from_wire(t2_pod), t3 = stamp_from_wire(t3_pod);
        if (!stamp_plausible(t1) || !stamp_plausible(t4_comma) || t2 < 0 || t3 < 0) { cnt_.garbage++; return Rsp::Garbage; }
        est_.add_sync(t1, t2, t3, t4_comma);   // the estimator checks the exchange against the limits in force
        cnt_.responses++;
        note_resets(t4_comma);
        return Rsp::Ok;
    }
    // Any other message of one packet from the pod (not SYNC_RSP): its t_tx - t_rx is a one-way up sample.
    void on_one_way(size_t wire_len, int64_t t_rx_comma, uint64_t t_tx_pod) {
        if (!SyncEstimator::up_eligible(wire_len)) return;
        est_.add_up(t_rx_comma, stamp_from_wire(t_tx_pod));
        note_resets(t_rx_comma);
    }
    // True once after the estimate was discarded by a violation, a t_tx regression, a model violation or a loss (not by
    // reset()). Consumers drop what depends on the old conversion (IMU clock, jitter chains).
    bool take_reset() { const bool r = reset_pending_; reset_pending_ = false; return r; }

    SyncEstimate estimate(int64_t now) const { return est_.estimate(now); }
    const SyncEstimator& estimator() const { return est_; }
    SyncEstimator& estimator() { return est_; }
    const Counters& counters() const { return cnt_; }

 private:
    struct Slot { uint32_t token = 0; int64_t t1 = 0; };
    void clear_tokens() { for (auto& x : ring_) x = Slot(); }
    // The estimator discards itself (violation, regression, model violation) or loses the lock: start over quickly (burst).
    void note_resets(int64_t now) {
        if (est_.epoch() != last_epoch_) {
            last_epoch_ = est_.epoch();
            reset_pending_ = true;
            cnt_.resets++;
            restart_burst(now);
        }
    }

    SyncEstimator est_;
    SyncSchedule sched_;
    int64_t burst_ns_, burst_until_ = 0, next_ = 0;
    uint32_t token_ = 0, last_epoch_ = 0;
    bool reset_pending_ = false, prev_standby_ = false;
    Slot ring_[kTokens];
    Counters cnt_;
};

// ---- IMU tick clock: one-sided lower-envelope fit ------------------------------------------------------------
// Unwrap a free-running u32 counter into a monotonically growing int64.
class TickUnwrapper {
 public:
    // Next counter reading (successive readings must be less than 2^31 ticks apart).
    int64_t unwrap(uint32_t t) {
        if (!init_) { init_ = true; cur_ = t; last_ = t; return cur_; }
        cur_ += static_cast<int32_t>(t - last_);
        last_ = t;
        return cur_;
    }
    void reset() { init_ = false; cur_ = 0; last_ = 0; }

 private:
    bool init_ = false;
    uint32_t last_ = 0;
    int64_t cur_ = 0;
};

// Fit pod_time = alpha + beta * x from samples (x = sensor time, y = pod time of the INT1 edge) where every y is
// late by an unknown non-negative delay: the line is the LOWER ENVELOPE (per 1 s bin the minimum residual, a line
// through those minima, then lowered until no bin minimum is below it). Pure function of the supplied samples.
class LowerEnvelope {
 public:
    explicit LowerEnvelope(int64_t bin_ns = 1000000000, int window_bins = 60) : bin_ns_(bin_ns), nb_(window_bins) { reset(); }
    void reset() { for (auto& b : bins_) b = Bin(); have_ = have_x0_ = false; alpha_ = 0; beta_ = 1.0; slack_ = 0; fit_spread_ = 0; fit_bins_ = fit_good_ = 0; x0_ = y0_ = 0; newest_ = INT64_MIN; }
    // Add a sample: x in sensor nanoseconds (unwrapped tick * tick period), y = pod ns of the INT edge.
    void add(int64_t x, int64_t y) {
        if (!have_x0_) { x0_ = x; y0_ = y; have_x0_ = true; }
        const int64_t idx = x / bin_ns_;
        if (newest_ != INT64_MIN && idx <= newest_ - nb_) return;
        if (idx > newest_) newest_ = idx;
        Bin& b = bins_[static_cast<size_t>(idx % kRing)];
        if (b.idx != idx) b = Bin(), b.idx = idx;
        const double r = static_cast<double>(y - y0_) - beta_ * static_cast<double>(x - x0_);
        if (!b.has || r < b.r) { b.has = true; b.r = r; b.x = x; b.y = y; }
        if (b.n == 0) { b.rmax = r; b.xlo = b.xhi = x; }
        else { if (r > b.rmax) b.rmax = r; if (x < b.xlo) b.xlo = x; if (x > b.xhi) b.xhi = x; }
        b.n++;
    }
    // The newest bin is well populated (see populated()).
    bool newest_populated() const {
        if (newest_ == INT64_MIN) return false;
        const Bin& b = bins_[static_cast<size_t>(newest_ % kRing)];
        return b.idx == newest_ && populated(b);
    }
    // Refit from the stored bin minima. Returns false until two bins exist.
    bool fit() {
        double xs[kRing], ys[kRing];
        int n = 0, good = 0;
        double spread = 0;
        for (int64_t i = newest_ - nb_ + 1; i <= newest_; i++) {
            if (i < 0) continue;
            const Bin& b = bins_[static_cast<size_t>(i % kRing)];
            if (b.idx != i || !b.has) continue;
            xs[n] = static_cast<double>(b.x - x0_);
            ys[n] = static_cast<double>(b.y - y0_);
            if (populated(b)) { good++; spread = std::max(spread, b.rmax - b.r); }
            n++;
        }
        if (n < 2) return false;
        {
            // the largest spread of a well-populated bin of the fit (the newest bin may have just begun, with a spread of nothing)
            const Bin& nb = bins_[static_cast<size_t>(newest_ % kRing)];
            fit_spread_ = good ? spread : (nb.idx == newest_ && nb.has ? nb.rmax - nb.r : 0);
            fit_bins_ = n;
            fit_good_ = good;
        }
        double mx = 0, my = 0;
        for (int i = 0; i < n; i++) { mx += xs[i]; my += ys[i]; }
        mx /= n; my /= n;
        double sxx = 0, sxy = 0;
        for (int i = 0; i < n; i++) { sxx += (xs[i] - mx) * (xs[i] - mx); sxy += (xs[i] - mx) * (ys[i] - my); }
        if (sxx <= 0) return false;
        const double beta = sxy / sxx;
        double low = 1e300, high = -1e300;
        for (int i = 0; i < n; i++) { const double res = ys[i] - beta * xs[i]; low = std::min(low, res); high = std::max(high, res); }
        beta_ = beta;
        alpha_ = low;  // lowest bin minimum: every bin minimum lies on or above the line
        slack_ = high - low;  // how far the highest bin minimum sits above the envelope (the sensor's oscillator drift shows up here)
        have_ = true;
        return true;
    }
    bool valid() const { return have_; }
    // Pod time of sensor time x (ns), per the envelope.
    int64_t map(int64_t x) const { return y0_ + static_cast<int64_t>(llround(alpha_ + beta_ * static_cast<double>(x - x0_))); }
    double beta() const { return beta_; }
    // Bins the last fit used, and the spread (ns) of the newest bin at that time (see ImuClock::bound_ns).
    int fit_bins() const { return fit_bins_; }
    // ... of which well populated (>= kGoodBin samples): the partial first bin of a session holds a few samples whose minimum is a raw latency.
    int fit_good_bins() const { return fit_good_; }
    int64_t fit_spread_ns() const { return static_cast<int64_t>(llround(fit_spread_)); }
    // Largest distance of a bin minimum above the line, ns: a measure of how tight the envelope is.
    int64_t slack_ns() const { return static_cast<int64_t>(llround(slack_)); }

 private:
    struct Bin { int64_t idx = INT64_MIN; bool has = false; double r = 0, rmax = 0; int n = 0; int64_t x = 0, y = 0, xlo = 0, xhi = 0; };
    // A bin whose minimum can be trusted as a latency floor: >= kGoodBin samples, or samples spread over >= kGoodSpanNs of sensor time (a batch period of
    // 100 ms gives only 10 samples per 1 s bin).
    static bool populated(const Bin& b) { return b.n >= kGoodBin || b.xhi - b.xlo >= kGoodSpanNs; }
    static constexpr int kRing = 128;
    int64_t bin_ns_;
    int nb_;
    Bin bins_[kRing];
    bool have_ = false, have_x0_ = false;
    double alpha_ = 0, beta_ = 1.0, slack_ = 0, fit_spread_ = 0;
    int fit_bins_ = 0, fit_good_ = 0;
    static constexpr int kGoodBin = 20;
    static constexpr int64_t kGoodSpanNs = 400000000;
    int64_t x0_ = 0, y0_ = 0, newest_ = INT64_MIN;
};

// IMU sample times: ticks -> pod time (envelope over the INT1 edges), minus the filter group delay and, once measured,
// the INT1 latency floor. Feed one observation per batch; sample_pod_time() then gives each record's pod time. Convert
// to comma time with SyncEstimate::pod_to_comma.
class ImuClock {
 public:
    // tick_int / t_int_ns / tick_period_ps come from the batch header.
    void observe_batch(uint32_t tick_int, int64_t t_int_ns, uint32_t tick_period_ps) {
        period_ps_ = tick_period_ps;
        const int64_t x = ticks_to_ns(unwrap_.unwrap(tick_int));
        env_.add(x, t_int_ns);
        if (!have_first_) { have_first_ = true; x_first_ = x; }
        // First fit: only when the batches span at least 1 s of sensor time AND the newest 1 s bin is well populated (>= 20 batches, or batches over >= 0.4 s). A
        // bin with one sample has a "minimum" that is one raw INT1 latency (up to hundreds of us late), and the line through two minima
        // 1 s or less apart turns that into a slope error of thousands of ppm. Tried on every batch until it succeeds; afterwards refit every 20th batch.
        if (!env_.valid()) {
            if (x - x_first_ >= 1000000000 && env_.newest_populated()) { since_fit_ = 0; env_.fit(); }
        } else if (++since_fit_ >= 20) { since_fit_ = 0; env_.fit(); }
    }
    // Pod time of a record's tick (call after observe_batch of the same or a later batch), group delay removed. Until
    // the INT1 floor is calibrated no correction is applied (the time is then late by the floor, one-sided, and says
    // so: timeFlags.imuInt1Uncalibrated); afterwards the floor's centre is subtracted.
    int64_t sample_pod_time(uint32_t tick, uint16_t group_delay_us) {
        TickUnwrapper probe = unwrap_;
        return env_.map(ticks_to_ns(probe.unwrap(tick))) - static_cast<int64_t>(group_delay_us) * 1000 - (int1_calibrated_ ? int1_floor_ns_ : 0);
    }
    bool valid() const { return env_.valid(); }
    // The IMU clock's own bound term (ns), reported in stampBoundNs (never in syncBoundNs): the largest distance of a
    // 1 s bin minimum above the envelope (so drift of the sensor's oscillator widens it) + one tick of quantisation +
    // the half-range of the INT1 floor once measured (design 5.6 step 5). kBoundInvalid until the envelope has been fitted.
    // The INT1 floor itself is NOT guessed: there is no default (the old 50 us placeholder was never measured).
    void set_int1_floor_ns(int64_t centre_ns, int64_t half_range_ns) {
        int1_floor_ns_ = centre_ns < 0 ? 0 : centre_ns;
        int1_half_range_ns_ = half_range_ns < 0 ? 0 : half_range_ns;
        int1_calibrated_ = true;
    }
    bool int1_calibrated() const { return int1_calibrated_; }
    // A fit from fewer than 3 well-populated bins (>= 20 samples or >= 0.4 s of batches each; two bins pass exactly through their minima, so their slack is 0 whatever the error (this was the case before the first-fit rule
    // too: 21 us was reported for any two-bin fit)). Its real error is the excess of those minima over the true floor, which the slack cannot
    // see. Honest term for that case: twice the spread (highest - lowest residual) of the well-populated bins of the fit (largest): each of
    // the two minima can be late by about the latency range seen in that bin, and the line through them carries both ends' errors.
    int64_t bound_ns() const {
        if (!env_.valid()) return kBoundInvalid;
        const int64_t few_bins = env_.fit_good_bins() < 3 ? 2 * env_.fit_spread_ns() : 0;
        return env_.slack_ns() + few_bins + tick_ns() + (int1_calibrated_ ? int1_half_range_ns_ : 0);
    }
    const LowerEnvelope& envelope() const { return env_; }
    void reset() { env_.reset(); unwrap_.reset(); since_fit_ = 0; have_first_ = false; x_first_ = 0; }

 private:
    int64_t tick_ns() const { return static_cast<int64_t>(llround(static_cast<double>(period_ps_) / 1000.0)); }
    int64_t ticks_to_ns(int64_t ticks) const {
        return static_cast<int64_t>(static_cast<double>(ticks) * static_cast<double>(period_ps_) / 1000.0);
    }
    LowerEnvelope env_;
    TickUnwrapper unwrap_;
    uint32_t period_ps_ = 21180000;
    int since_fit_ = 0;
    bool have_first_ = false;
    int64_t x_first_ = 0;
    bool int1_calibrated_ = false;
    int64_t int1_floor_ns_ = 0, int1_half_range_ns_ = 0;
};

}  // namespace pl
#endif
