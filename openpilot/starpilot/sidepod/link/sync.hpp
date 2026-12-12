// sync.hpp - time synchronisation (section 5.3): the offset + drift estimator with a rigorous bound, the SYNC
// request scheduler, and the one-sided lower-envelope fit that maps the IMU's tick counter to pod time.
//
// Everything is a pure function of the timestamps supplied by the caller (no clock is read here), so it is
// deterministic under test. Time arguments are int64 nanoseconds; "comma" = the reference clock, "pod" = the
// pod's CLOCK_MONOTONIC. theta(t) = pod - comma = a + b (t - t_ref), t in comma time.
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

// Snapshot of the estimator.
//
// THE BOUND (design 5.3). est(t) = offset_at(t) = A + B (t - t_ref), the configured asymmetry already subtracted.
// For every accepted bin i of the newest bound_bins bins the estimator keeps the one-sided margins of the bin's two
// winning raw samples against est: L_i = d_i - est(td_i) (a down sample is never earlier than the truth, so the truth
// is at most d_i) and U_i = est(tu_i) - u_i (an up sample is never later, so the truth is at least u_i). Then
//     bound(t) = min_i max(U_i + rho |t - tu_i|, L_i + rho |t - td_i|)      (+ holdover growth)
// holds for ANY comma time t, because |est(t) - truth(t)| is bounded by that expression for each i separately.
// rho limits how much the slope of est may differ from the truth's: 100 ppm until a slope has been fitted, afterwards
// the endpoint spread (E_first + E_last) / (t_last - t_first) of the fit window plus 1 ppm for temperature / slew
// (E_i = max(L_i, U_i) + 100 ppm * |td_i - tu_i|). The data decide the margins, so the bound stays a bound whatever
// asymmetry constant is configured. It is evaluated for the stamp that is converted (bound_at), not once at fit time.
struct SyncEstimate {
    static constexpr int kMaxTerms = 16;
    struct Term { int64_t td = 0, tu = 0; double lo = 0, up = 0; };   // lo = L_i, up = U_i (ns)
    SyncState state = SyncState::Init;
    bool valid = false;           // offset usable: LOCKED or HOLDOVER
    double offset_ns = 0;         // theta at t_ref (pod - comma), asymmetry correction applied
    double drift = 0;             // b, dimensionless (50 ppm = 5e-5)
    int64_t t_ref_ns = 0;         // comma time of the fit
    int64_t bound_ns = kBoundInvalid;  // bound_at(as_of_ns): the estimate is within this of the truth unless a clock misbehaves
    int64_t sigma_ns = 0;         // RMS of bin mid-points about the line (expected error)
    uint32_t exchanges = 0;       // SYNC exchanges since the last reset / step / loss
    uint32_t bins_accepted = 0;   // bins used by the last fit
    uint32_t steps = 0;           // clock steps / violations that discarded the estimate since construction
    uint32_t bins_rejected = 0;   // bins of the last fit's window rejected as too wide
    int64_t last_accept_ns = 0;   // comma time at the end of the newest accepted bin (0 = none yet)
    uint32_t violations = 0;      // clock-violation events since construction: samples outside the bound, negative-width bins
    uint32_t garbage = 0;         // implausible stamps rejected since construction
    uint32_t epoch = 0;           // bumped whenever the estimate is discarded (reset, step, loss): never compare conversions of different epochs
    // bound terms (see above)
    int nterms = 0;
    Term terms[kMaxTerms];
    double rho = 1e-4;
    int64_t as_of_ns = 0;         // the time estimate() was taken for (holdover growth counts up to here)
    int64_t hold_after_ns = 2000000000;
    double hold_growth_ns_per_s = 20000.0;
    // theta at comma time t.
    double offset_at(int64_t t_comma) const { return offset_ns + drift * (static_cast<double>(t_comma) - static_cast<double>(t_ref_ns)); }
    // Bound on |offset_at(t) - theta(t)| for a stamp at comma time t_comma, as of as_of_ns. kBoundInvalid if not valid.
    int64_t bound_at(int64_t t_comma) const {
        if (!valid || nterms == 0) return kBoundInvalid;
        double best = 1e300;
        const double t = static_cast<double>(t_comma);
        for (int i = 0; i < nterms; i++) {
            const Term& k = terms[i];
            best = std::min(best, std::max(k.up + rho * fabs(t - static_cast<double>(k.tu)), k.lo + rho * fabs(t - static_cast<double>(k.td))));
        }
        best = std::max(best, 0.0) + kBoundSlackNs;
        const int64_t since = as_of_ns - last_accept_ns;
        if (since > hold_after_ns) best += hold_growth_ns_per_s * static_cast<double>(since - hold_after_ns) / 1e9;
        if (!(best < 1e18)) return kBoundInvalid;
        return static_cast<int64_t>(ceil(best));
    }
    // Pod time -> comma time, non-circular: t_c = (t_p - a + b t_ref) / (1 + b), written relative to t_ref.
    int64_t pod_to_comma(int64_t t_pod) const {
        return t_ref_ns + static_cast<int64_t>(llround((static_cast<double>(t_pod) - static_cast<double>(t_ref_ns) - offset_ns) / (1.0 + drift)));
    }
    // Comma time -> pod time.
    int64_t comma_to_pod(int64_t t_comma) const { return t_comma + static_cast<int64_t>(llround(offset_at(t_comma))); }
};

// Tunables of the estimator; defaults are the values of section 5.3.
struct SyncParams {
    int64_t bin_ns = 500000000;            // bin width, also the update period
    int window_bins = 120;                 // 60 s
    double width_pct = 0.10;               // percentile of bin widths used as the width reference
    double width_factor = 2.0;             // accept bins with width <= factor * reference
    int64_t width_floor_ns = 2000;         // reference never below this (degenerate noiseless data)
    int bound_bins = 10;                   // 5 s (at most SyncEstimate::kMaxTerms)
    int64_t holdover_after_ns = 2000000000;
    int64_t lost_after_ns = 10000000000;
    double holdover_growth_ns_per_s = 20000.0;
    int64_t lost_bound_ns = 5000000;
    double step_factor = 5.0;
    int64_t step_floor_ns = 20000;         // 5 x bound uses at least this bound (guards against a lucky tiny bound)
    int step_bins = 3;
    uint32_t init_exchanges = 20;
    int slope_min_bins = 8;                // drift is fitted only with this many accepted bins ...
    int64_t slope_min_span_ns = 4000000000; // ... spanning at least this long; otherwise only the offset is fitted
    double max_drift = 1e-4;               // residual drift rate assumed until a slope has been fitted (100 ppm)
    double rho_extra = 1e-6;               // added to the fitted residual drift rate: temperature / slew (1 ppm)
    // Tolerance of the non-negative-delay test. Both stamps come from CLOCK_MONOTONIC-class clocks read with at most
    // 1 us granularity, so a true one-way delay of ~0 can show as d - u down to about -2 us; anything below
    // -(width_eps_ns + rho |td - tu|) proves the assumption "delays are never negative" failed.
    int64_t width_eps_ns = 2000;
};

class SyncEstimator {
 public:
    using Params = SyncParams;

    explicit SyncEstimator(const Params& p = Params()) : p_(p) { reset(); }

    // Forget everything (new pod session_id, link re-established). steps(), violations() and the asymmetry setting
    // are kept; the epoch advances.
    void reset() {
        for (auto& b : bins_) b = Bin();
        have_base_ = have_fit_ = slope_known_ = false;
        base_ = 0; a_ = 0; b_ = 0; t_ref_ = 0; rho_ = p_.max_drift;
        newest_idx_ = last_cur_ = checked_idx_ = INT64_MIN;
        state_ = SyncState::Init;
        exchanges_ = 0; streak_ = 0; bins_accepted_ = 0; bins_rejected_ = 0; nterms_ = 0;
        fit_bound_ = guard_bound_ = 0; sigma_ = 0; last_accept_ns_ = 0;
        npend_ = 0; reported_ = INT64_MIN;
        epoch_++;
    }
    // Calibrated constant asymmetry (5.3): subtracted from the offset. Default 0. The bound is computed from the data
    // against the corrected estimate, so any value keeps it a bound; a wrong value shows up as a wider bound.
    void set_asymmetry_ns(int64_t ns) {
        const double delta = static_cast<double>(ns - asym_);
        asym_ = ns;
        for (int i = 0; i < nterms_; i++) { terms_[i].lo += delta; terms_[i].up -= delta; }   // est moved by -delta
    }

    // One SYNC exchange: t1 = request t_tx (comma), t2 = pod rx stamp, t3 = response t_tx (pod), t4 = comma rx.
    void add_sync(int64_t t1, int64_t t2, int64_t t3, int64_t t4) {
        exchanges_++;
        add_down(t1, t2);
        add_up(t4, t3);
    }
    // Down sample d = t2 - t1 >= theta, taken at comma time t1. A sample that contradicts the bound of the estimate in
    // force (d below est - bound) proves the pod clock stepped (or the delay assumption failed): the estimate is
    // discarded at once (state INIT, relock).
    void add_down(int64_t t1_comma, int64_t t2_pod) {
        if (!stamp_plausible(t1_comma) || !stamp_plausible(t2_pod)) { garbage_++; return; }
        add(true, t1_comma, t2_pod - t1_comma);
    }
    // Up sample u = t_tx - t_rx <= theta, taken at comma time t_rx. Only for messages of one packet (wire <= 1024).
    void add_up(int64_t t_rx_comma, int64_t t_tx_pod) {
        if (!stamp_plausible(t_rx_comma) || !stamp_plausible(t_tx_pod)) { garbage_++; return; }
        add(false, t_rx_comma, t_tx_pod - t_rx_comma);
    }
    // True if a message of this wire length qualifies as an up sample.
    static bool up_eligible(size_t wire_len) { return wire_len <= 1024; }

    // Raw record of one closed bin (for offline re-fitting): the winning (lowest) down sample d = t2 - t1 taken at
    // comma time td, the winning (highest) up sample u = t_tx - t_rx taken at comma time tu, how many samples of each
    // kind fell in the bin, and whether the fit accepted the bin (violation: negative width, never accepted).
    // Values are not detrended.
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

    // Close finished bins and refit when a new bin has completed (call as often as convenient with the current
    // comma time; it does work at most once per bin).
    void tick(int64_t now) {
        const int64_t cur = fdiv(now, p_.bin_ns);
        if (last_cur_ == INT64_MIN) { last_cur_ = cur; checked_idx_ = cur - 1; }
        if (cur != last_cur_) { last_cur_ = cur; update(now, cur); }
        // state decay (holdover / lost) is time based, evaluate on every call
        const Eval e = eval(now);
        if (e.state == SyncState::Lost && state_ != SyncState::Lost) lose();
        else if (state_ == SyncState::Locked || state_ == SyncState::Holdover) state_ = e.state;
    }

    uint32_t steps() const { return steps_; }
    uint32_t epoch() const { return epoch_; }
    uint32_t garbage() const { return garbage_; }
    // Current estimate as of comma time now (const; bound includes holdover growth).
    SyncEstimate estimate(int64_t now) const {
        SyncEstimate r;
        const Eval e = eval(now);
        r.state = e.state;
        r.valid = have_fit_ && (e.state == SyncState::Locked || e.state == SyncState::Holdover);
        r.offset_ns = have_fit_ ? static_cast<double>(base_) + a_ - static_cast<double>(asym_) : 0.0;
        r.drift = b_;
        r.t_ref_ns = t_ref_;
        r.sigma_ns = static_cast<int64_t>(llround(sigma_));
        r.exchanges = exchanges_;
        r.bins_accepted = bins_accepted_;
        r.steps = steps_;
        r.bins_rejected = bins_rejected_;
        r.last_accept_ns = have_fit_ ? last_accept_ns_ : 0;
        r.violations = violations_;
        r.garbage = garbage_;
        r.epoch = epoch_;
        r.nterms = have_fit_ ? nterms_ : 0;
        for (int i = 0; i < r.nterms; i++) r.terms[i] = terms_[i];
        r.rho = rho_;
        r.as_of_ns = now;
        r.hold_after_ns = p_.holdover_after_ns;
        r.hold_growth_ns_per_s = p_.holdover_growth_ns_per_s;
        r.bound_ns = r.valid ? r.bound_at(now) : kBoundInvalid;
        return r;
    }

 private:
    struct Bin {
        int64_t idx = INT64_MIN;
        bool has_d = false, has_u = false;
        double kd = 0, ku = 0;           // detrended keys (selection)
        int64_t td = 0, dd = 0, tu = 0, uu = 0;  // winning raw samples: comma time, raw d / u
        uint32_t nd = 0, nu = 0;         // samples seen in the bin
    };
    struct Eval { SyncState state; int64_t bound; };
    static constexpr int kRing = 128;

    static int64_t fdiv(int64_t a, int64_t b) { int64_t q = a / b; if ((a % b != 0) && ((a < 0) != (b < 0))) q--; return q; }

    // Bound of the fit in force at comma time t (no holdover growth).
    double core_bound(double t) const {
        double best = 1e300;
        for (int i = 0; i < nterms_; i++)
            best = std::min(best, std::max(terms_[i].up + rho_ * fabs(t - static_cast<double>(terms_[i].tu)),
                                           terms_[i].lo + rho_ * fabs(t - static_cast<double>(terms_[i].td))));
        return std::max(best, 0.0) + kBoundSlackNs;
    }

    void add(bool down, int64_t t, int64_t raw) {
        // consistency with the estimate in force (checked before the sample is binned)
        if (have_fit_ && nterms_ > 0) {
            const double line = a_ + b_ * (static_cast<double>(t) - static_cast<double>(t_ref_)) - static_cast<double>(asym_);   // est - base
            const double x = static_cast<double>(raw - base_);
            const double margin = down ? x - line : line - x;   // how far the sample lies on the allowed side of est
            double bnd = core_bound(static_cast<double>(t));
            const int64_t since = t - last_accept_ns_;
            if (since > p_.holdover_after_ns) bnd += p_.holdover_growth_ns_per_s * static_cast<double>(since - p_.holdover_after_ns) / 1e9;
            if (margin < -(bnd + static_cast<double>(p_.width_eps_ns))) { violations_++; step_detected(); }
        }
        if (!have_base_) { base_ = raw; have_base_ = true; }
        const int64_t idx = fdiv(t, p_.bin_ns);
        if (newest_idx_ != INT64_MIN && idx <= newest_idx_ - p_.window_bins) return;  // too old
        if (idx > newest_idx_) newest_idx_ = idx;
        Bin& b = bins_[static_cast<size_t>(((idx % kRing) + kRing) % kRing)];
        if (b.idx != idx) b = Bin(), b.idx = idx;
        const double key = static_cast<double>(raw - base_) - b_ * static_cast<double>(t - t_ref_);
        if (down) b.nd++; else b.nu++;
        if (down) {
            if (!b.has_d || key < b.kd) { b.has_d = true; b.kd = key; b.td = t; b.dd = raw; }
        } else {
            if (!b.has_u || key > b.ku) { b.has_u = true; b.ku = key; b.tu = t; b.uu = raw; }
        }
    }

    Eval eval(int64_t now) const {
        Eval e{state_, kBoundInvalid};
        if (!have_fit_) return e;
        const int64_t since = now - last_accept_ns_;
        double bnd = core_bound(static_cast<double>(now));
        if (since > p_.holdover_after_ns) bnd += p_.holdover_growth_ns_per_s * static_cast<double>(since - p_.holdover_after_ns) / 1e9;
        e.bound = bnd < 1e18 ? static_cast<int64_t>(ceil(bnd)) : kBoundInvalid;
        if (state_ == SyncState::Locked || state_ == SyncState::Holdover) {
            e.state = since > p_.holdover_after_ns ? SyncState::Holdover : SyncState::Locked;
            if (since > p_.lost_after_ns || e.bound > p_.lost_bound_ns) e.state = SyncState::Lost;
        }
        return e;
    }

    void lose() {
        for (auto& b : bins_) b = Bin();
        have_fit_ = false;
        nterms_ = 0;
        newest_idx_ = INT64_MIN;
        state_ = SyncState::Lost;
        exchanges_ = 0; streak_ = 0; bins_accepted_ = 0;
        epoch_++;
    }

    void step_detected() {
        steps_++;
        for (auto& b : bins_) b = Bin();
        have_fit_ = slope_known_ = false;
        nterms_ = 0;
        newest_idx_ = INT64_MIN;
        have_base_ = false;
        a_ = 0; b_ = 0; rho_ = p_.max_drift;
        state_ = SyncState::Init;
        exchanges_ = 0; streak_ = 0; bins_accepted_ = 0;
        epoch_++;
    }

    // Run the fit of section 5.3 at comma time `now` (bin index cur just started).
    void update(int64_t now, int64_t cur) {
        const int64_t lo = cur - p_.window_bins, hi = cur - 1;
        const double tref_new = static_cast<double>(now);
        struct Row { int64_t idx; double dp, up; bool viol; };
        Row rows[kRing];
        int n = 0;
        for (int64_t i = std::max<int64_t>(lo, 0); i <= hi; i++) {
            const Bin& b = bins_[static_cast<size_t>(i % kRing)];
            if (b.idx != i || !b.has_d || !b.has_u) continue;
            rows[n].idx = i;
            rows[n].dp = static_cast<double>(b.dd - base_) - b_ * (static_cast<double>(b.td) - tref_new);
            rows[n].up = static_cast<double>(b.uu - base_) - b_ * (static_cast<double>(b.tu) - tref_new);
            // a bin whose down sample lies below its up sample (beyond the stamp tolerance and what the unfitted slope
            // can explain over |td - tu|) contradicts "delays are never negative": a clock violation, never accepted
            const double tol = static_cast<double>(p_.width_eps_ns) + rho_ * fabs(static_cast<double>(b.td - b.tu));
            rows[n].viol = rows[n].dp - rows[n].up < -tol;
            n++;
        }
        if (n == 0) return;
        // width reference: p10 of the widths of the non-violating bins
        double w[kRing];
        int nw = 0;
        for (int i = 0; i < n; i++) if (!rows[i].viol) w[nw++] = rows[i].dp - rows[i].up;
        bool acc[kRing];
        int na = 0;
        double thr = 0;
        if (nw > 0) {
            std::sort(w, w + nw);
            double ref = w[static_cast<int>(p_.width_pct * (nw - 1))];
            ref = std::max(ref, static_cast<double>(p_.width_floor_ns));
            thr = p_.width_factor * ref;
        }
        for (int i = 0; i < n; i++) { acc[i] = !rows[i].viol && (rows[i].dp - rows[i].up) <= thr; na += acc[i]; }
        // report every bin that closed since the last fit (raw values, accepted flag)
        for (int64_t i = std::max<int64_t>({lo, 0, reported_ + 1}); i <= hi; i++) {
            const Bin& b = bins_[static_cast<size_t>(i % kRing)];
            if (b.idx != i) continue;
            BinRecord r;
            r.idx = i; r.t_start_ns = i * p_.bin_ns; r.has_d = b.has_d; r.has_u = b.has_u;
            r.td = b.td; r.dd = b.dd; r.tu = b.tu; r.uu = b.uu; r.nd = b.nd; r.nu = b.nu;
            for (int k = 0; k < n; k++) if (rows[k].idx == i) { r.accepted = acc[k]; r.violation = rows[k].viol; }
            if (npend_ == kPend) { for (size_t k = 1; k < kPend; k++) pend_[k - 1] = pend_[k]; npend_--; }
            pend_[npend_++] = r;
        }
        reported_ = hi;
        const double model_now = have_fit_ ? a_ + b_ * (tref_new - static_cast<double>(t_ref_)) : 0.0;
        // step detection on bins that completed since the last update, against the model in force; a violating bin
        // counts as a deviating one
        {
            const double guard = std::max(static_cast<double>(p_.step_floor_ns), guard_bound_);
            for (int i = 0; i < n; i++) {
                if (rows[i].idx <= checked_idx_) continue;
                if (rows[i].viol) { violations_++; streak_++; }
                else if (have_fit_ && acc[i]) {
                    const double dev = 0.5 * (rows[i].dp + rows[i].up) - model_now;
                    if (fabs(dev) > p_.step_factor * guard) streak_++; else streak_ = 0;
                }
                if (streak_ >= p_.step_bins) { step_detected(); return; }
            }
        }
        checked_idx_ = hi;
        if (na == 0) return;
        // OLS through the accepted mid-points
        double sx = 0, sy = 0;
        int64_t first = INT64_MAX, last = INT64_MIN;
        for (int i = 0; i < n; i++) if (acc[i]) {
            sx += (static_cast<double>(rows[i].idx) + 0.5) * static_cast<double>(p_.bin_ns) - tref_new;
            sy += 0.5 * (rows[i].dp + rows[i].up);
            first = std::min(first, rows[i].idx); last = std::max(last, rows[i].idx);
        }
        const double mx = sx / na, my = sy / na;
        double sxx = 0, sxy = 0;
        for (int i = 0; i < n; i++) if (acc[i]) {
            const double x = (static_cast<double>(rows[i].idx) + 0.5) * static_cast<double>(p_.bin_ns) - tref_new - mx;
            sxx += x * x;
            sxy += x * (0.5 * (rows[i].dp + rows[i].up) - my);
        }
        double s = 0;
        const bool slope_ok = na >= p_.slope_min_bins && (last - first) * p_.bin_ns >= p_.slope_min_span_ns && sxx > 0;
        if (slope_ok) s = sxy / sxx;
        const double c = my - s * mx;  // line value at t_ref_new (detrended by the slope in force)
        double ss = 0;
        for (int i = 0; i < n; i++) if (acc[i]) {
            const double x = (static_cast<double>(rows[i].idx) + 0.5) * static_cast<double>(p_.bin_ns) - tref_new;
            const double mid = 0.5 * (rows[i].dp + rows[i].up);
            ss += (mid - (c + s * x)) * (mid - (c + s * x));
        }
        // ---- the new model and its bound terms ---------------------------------------------------------------
        const double nb = b_ + s;                     // total slope after this fit
        const double asym = static_cast<double>(asym_);
        auto margins = [&](int i, double* L, double* U) {
            const Bin& b = bins_[static_cast<size_t>(rows[i].idx % kRing)];
            const double ed = c + nb * (static_cast<double>(b.td) - tref_new) - asym;   // est(td) - base
            const double eu = c + nb * (static_cast<double>(b.tu) - tref_new) - asym;
            *L = static_cast<double>(b.dd - base_) - ed;      // d - est(td)
            *U = eu - static_cast<double>(b.uu - base_);      // est(tu) - u
        };
        double rho = p_.max_drift;
        if (slope_ok || slope_known_) {
            // endpoint spread of the window (E_i bounds |est - truth| at both sample times of bin i, with the slope
            // unknown inside the bin)
            int fi = -1, li = -1;
            for (int i = 0; i < n; i++) if (acc[i]) { if (fi < 0) fi = i; li = i; }
            double Lf, Uf, Ll, Ul;
            margins(fi, &Lf, &Uf); margins(li, &Ll, &Ul);
            const Bin& bf = bins_[static_cast<size_t>(rows[fi].idx % kRing)];
            const Bin& bl = bins_[static_cast<size_t>(rows[li].idx % kRing)];
            const double Ef = std::max(Lf, Uf) + p_.max_drift * fabs(static_cast<double>(bf.td - bf.tu));
            const double El = std::max(Ll, Ul) + p_.max_drift * fabs(static_cast<double>(bl.td - bl.tu));
            const double tf = 0.5 * static_cast<double>(bf.td + bf.tu), tl = 0.5 * static_cast<double>(bl.td + bl.tu);
            const double span = tl - tf;
            if (li != fi && span >= 0.5 * static_cast<double>(p_.slope_min_span_ns)) {
                rho = (std::max(Ef, 0.0) + std::max(El, 0.0)) / span + p_.rho_extra;
                if (!(rho >= p_.rho_extra)) rho = p_.max_drift;
            }
        }
        int nt = 0;
        SyncEstimate::Term tm[SyncEstimate::kMaxTerms];
        const int64_t keep_from = last - std::min(p_.bound_bins, SyncEstimate::kMaxTerms);   // newest bins only: idx > keep_from
        for (int i = 0; i < n; i++) if (acc[i] && rows[i].idx > keep_from) {
            const Bin& b = bins_[static_cast<size_t>(rows[i].idx % kRing)];
            double L, U;
            margins(i, &L, &U);
            tm[nt].td = b.td; tm[nt].tu = b.tu; tm[nt].lo = L; tm[nt].up = U;
            nt++;
        }
        a_ = c;
        b_ = nb;
        t_ref_ = now;
        rho_ = rho;
        if (slope_ok) slope_known_ = true;
        nterms_ = nt;
        for (int i = 0; i < nt; i++) terms_[i] = tm[i];
        have_fit_ = true;
        sigma_ = sqrt(ss / na);
        fit_bound_ = core_bound(tref_new);
        if (streak_ == 0) guard_bound_ = fit_bound_;
        bins_accepted_ = static_cast<uint32_t>(na);
        bins_rejected_ = static_cast<uint32_t>(n - na);
        last_accept_ns_ = (last + 1) * p_.bin_ns;
        if (state_ == SyncState::Lost) state_ = SyncState::Init;
        if (exchanges_ >= p_.init_exchanges && state_ == SyncState::Init) state_ = SyncState::Locked;
        else if (state_ == SyncState::Holdover) state_ = SyncState::Locked;
    }

    static constexpr size_t kPend = 32;
    BinRecord pend_[kPend];
    size_t npend_ = 0;
    int64_t reported_ = INT64_MIN;
    Params p_;
    Bin bins_[kRing];
    bool have_base_ = false, have_fit_ = false, slope_known_ = false;
    int64_t base_ = 0, t_ref_ = 0, asym_ = 0, last_accept_ns_ = 0;
    int64_t newest_idx_ = INT64_MIN, last_cur_ = INT64_MIN, checked_idx_ = INT64_MIN;
    double a_ = 0, b_ = 0, fit_bound_ = 0, guard_bound_ = 0, sigma_ = 0, rho_ = 1e-4;
    SyncEstimate::Term terms_[SyncEstimate::kMaxTerms];
    int nterms_ = 0;
    SyncState state_ = SyncState::Init;
    uint32_t exchanges_ = 0, bins_accepted_ = 0, bins_rejected_ = 0, steps_ = 0, violations_ = 0, garbage_ = 0, epoch_ = 0;
    int streak_ = 0;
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
// the request schedule (burst after link-up and after any clock violation, normal, standby), the token ring that
// remembers t1 (the t_tx stamp the transport put into the header of each request) until its response arrives, feeding
// the SYNC exchanges and the one-packet up samples into one SyncEstimator (which does the plausibility and
// consistency checks itself, so every user gets the same ones).
//
//   SyncClient sc;                                  // per link session
//   sc.service(now, standby, [&](uint32_t token, int64_t* t1) {   // sends SYNC_REQ(token, now); t1 = header stamp
//       return send_sync_req(token, now, t1); });
//   on SYNC_RSP:   sc.on_response(token, t2_ns, hdr.t_tx_ns, rx.t_rx_ns);
//   on any other one-packet message from the pod:   sc.on_one_way(rx.wire_len, rx.t_rx_ns, hdr.t_tx_ns);
//   sc.estimate(now) for conversions; if (sc.take_reset()) { the estimate was discarded: restart IMU clock, jitter chains ... }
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
        last_steps_ = est_.steps();
        reset_pending_ = false;
        restart_burst(now);
    }
    // Next request at once, then 100 Hz for burst_ns.
    void restart_burst(int64_t now) { burst_until_ = now + burst_ns_; next_ = now; }
    void set_asymmetry_ns(int64_t ns) { est_.set_asymmetry_ns(ns); }

    // Run the estimator's bin logic and send the next request if one is due. send(token, &t1) must transmit a SYNC_REQ
    // carrying the token and set *t1 to the t_tx stamp of that frame (comma clock); it returns false if nothing was
    // sent. Returns true if a request was sent.
    template <class Send> bool service(int64_t now, bool standby, Send&& send) {
        est_.tick(now);
        note_resets(now);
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
        est_.add_sync(t1, t2, t3, t4_comma);   // the estimator checks the exchange against the bound in force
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
    // True once after the estimate was discarded by a clock step / violation (not by reset()). Consumers drop what
    // depends on the old conversion (IMU clock, jitter chains).
    bool take_reset() { const bool r = reset_pending_; reset_pending_ = false; return r; }

    SyncEstimate estimate(int64_t now) const { return est_.estimate(now); }
    const SyncEstimator& estimator() const { return est_; }
    SyncEstimator& estimator() { return est_; }
    const Counters& counters() const { return cnt_; }

 private:
    struct Slot { uint32_t token = 0; int64_t t1 = 0; };
    void clear_tokens() { for (auto& x : ring_) x = Slot(); }
    // The estimator discards itself when a sample contradicts its bound: start over quickly (burst).
    void note_resets(int64_t now) {
        if (est_.steps() != last_steps_) {
            last_steps_ = est_.steps();
            reset_pending_ = true;
            cnt_.resets++;
            restart_burst(now);
        }
    }

    SyncEstimator est_;
    SyncSchedule sched_;
    int64_t burst_ns_, burst_until_ = 0, next_ = 0;
    uint32_t token_ = 0, last_steps_ = 0;
    bool reset_pending_ = false;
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
    void reset() { for (auto& b : bins_) b = Bin(); have_ = have_x0_ = false; alpha_ = 0; beta_ = 1.0; slack_ = 0; x0_ = y0_ = 0; newest_ = INT64_MIN; }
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
    }
    // Refit from the stored bin minima. Returns false until two bins exist.
    bool fit() {
        double xs[kRing], ys[kRing];
        int n = 0;
        for (int64_t i = newest_ - nb_ + 1; i <= newest_; i++) {
            if (i < 0) continue;
            const Bin& b = bins_[static_cast<size_t>(i % kRing)];
            if (b.idx != i || !b.has) continue;
            xs[n] = static_cast<double>(b.x - x0_);
            ys[n] = static_cast<double>(b.y - y0_);
            n++;
        }
        if (n < 2) return false;
        double mx = 0, my = 0;
        for (int i = 0; i < n; i++) { mx += xs[i]; my += ys[i]; }
        mx /= n; my /= n;
        double sxx = 0, sxy = 0;
        for (int i = 0; i < n; i++) { sxx += (xs[i] - mx) * (xs[i] - mx); sxy += (xs[i] - mx) * (ys[i] - my); }
        if (sxx <= 0) return false;
        const double beta = sxy / sxx;
        double low = 1e300;
        double res[kRing];
        for (int i = 0; i < n; i++) { res[i] = ys[i] - beta * xs[i]; low = std::min(low, res[i]); }
        beta_ = beta;
        alpha_ = low;  // lowest bin minimum: every bin minimum lies on or above the line
        std::sort(res, res + n);
        slack_ = res[n / 2] - low;  // how far the typical bin minimum sits above the envelope
        have_ = true;
        return true;
    }
    bool valid() const { return have_; }
    // Pod time of sensor time x (ns), per the envelope.
    int64_t map(int64_t x) const { return y0_ + static_cast<int64_t>(llround(alpha_ + beta_ * static_cast<double>(x - x0_))); }
    double beta() const { return beta_; }
    // Median distance of the bin minima above the line, ns: a measure of how tight the envelope is.
    int64_t slack_ns() const { return static_cast<int64_t>(llround(slack_)); }

 private:
    struct Bin { int64_t idx = INT64_MIN; bool has = false; double r = 0; int64_t x = 0, y = 0; };
    static constexpr int kRing = 128;
    int64_t bin_ns_;
    int nb_;
    Bin bins_[kRing];
    bool have_ = false, have_x0_ = false;
    double alpha_ = 0, beta_ = 1.0, slack_ = 0;
    int64_t x0_ = 0, y0_ = 0, newest_ = INT64_MIN;
};

// IMU sample times: ticks -> pod time (envelope over the INT1 edges), minus the filter group delay. Feed one
// observation per batch; sample_pod_time() then gives each record's pod time. Convert to comma time with
// SyncEstimate::pod_to_comma.
class ImuClock {
 public:
    // tick_int / t_int_ns / tick_period_ps come from the batch header.
    void observe_batch(uint32_t tick_int, int64_t t_int_ns, uint32_t tick_period_ps) {
        period_ps_ = tick_period_ps;
        env_.add(ticks_to_ns(unwrap_.unwrap(tick_int)), t_int_ns);
        if (++since_fit_ >= 20) { since_fit_ = 0; env_.fit(); }
    }
    // Pod time of a record's tick (call after observe_batch of the same or a later batch), group delay removed.
    int64_t sample_pod_time(uint32_t tick, uint16_t group_delay_us) {
        TickUnwrapper probe = unwrap_;
        return env_.map(ticks_to_ns(probe.unwrap(tick))) - static_cast<int64_t>(group_delay_us) * 1000;
    }
    bool valid() const { return env_.valid(); }
    // The IMU clock's own bound term (ns): the mapping tick -> pod time is the lower envelope of the INT1 edges, so it
    // inherits the minimum INT1 latency (sensor ready -> edge stamped by the pod: the one delay the envelope cannot see,
    // because every sample has it) and the envelope's slack. int1_floor_ns is a calibrated constant of the hardware
    // (set from the bench measurement of the INT1 path, default kDefaultInt1FloorNs); the slack is measured from the
    // data (median distance of the 1 s minima above the line). Add this to the SyncEstimate bound of the stamp for every
    // IMU sample time: kBoundInvalid until the envelope has been fitted.
    static constexpr int64_t kDefaultInt1FloorNs = 50000;
    void set_int1_floor_ns(int64_t ns) { int1_floor_ns_ = ns < 0 ? 0 : ns; }
    int64_t bound_ns() const { return env_.valid() ? int1_floor_ns_ + env_.slack_ns() : kBoundInvalid; }
    const LowerEnvelope& envelope() const { return env_; }
    void reset() { env_.reset(); unwrap_.reset(); since_fit_ = 0; }

 private:
    int64_t ticks_to_ns(int64_t ticks) const {
        return static_cast<int64_t>(static_cast<double>(ticks) * static_cast<double>(period_ps_) / 1000.0);
    }
    LowerEnvelope env_;
    TickUnwrapper unwrap_;
    uint32_t period_ps_ = 21180000;
    int since_fit_ = 0;
    int64_t int1_floor_ns_ = kDefaultInt1FloorNs;
};

}  // namespace pl
#endif
