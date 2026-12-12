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

// Snapshot of the estimator.
struct SyncEstimate {
    SyncState state = SyncState::Init;
    bool valid = false;           // offset usable: LOCKED or HOLDOVER
    double offset_ns = 0;         // theta at t_ref (pod - comma), asymmetry correction applied
    double drift = 0;             // b, dimensionless (50 ppm = 5e-5)
    int64_t t_ref_ns = 0;         // comma time of the fit
    int64_t bound_ns = kBoundInvalid;  // the estimate is within this of the truth unless a clock misbehaves
    int64_t sigma_ns = 0;         // RMS of bin mid-points about the line (expected error)
    uint32_t exchanges = 0;       // SYNC exchanges since the last reset / step / loss
    uint32_t bins_accepted = 0;   // bins used by the last fit
    uint32_t steps = 0;           // clock steps detected since construction
    uint32_t bins_rejected = 0;   // bins of the last fit's window rejected as too wide
    int64_t last_accept_ns = 0;   // comma time at the end of the newest accepted bin (0 = none yet)
    // theta at comma time t.
    double offset_at(int64_t t_comma) const { return offset_ns + drift * static_cast<double>(t_comma - t_ref_ns); }
    // Pod time -> comma time, non-circular: t_c = (t_p - a + b t_ref) / (1 + b), written relative to t_ref.
    int64_t pod_to_comma(int64_t t_pod) const {
        return t_ref_ns + static_cast<int64_t>(llround((static_cast<double>(t_pod - t_ref_ns) - offset_ns) / (1.0 + drift)));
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
    int bound_bins = 10;                   // 5 s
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
    double max_drift = 1e-4;               // without a fitted slope the bound allows this drift (100 ppm) over the extrapolation span
};

class SyncEstimator {
 public:
    using Params = SyncParams;

    explicit SyncEstimator(const Params& p = Params()) : p_(p) { reset(); }

    // Forget everything (new pod session_id, link re-established). steps() and the asymmetry setting are kept.
    void reset() {
        for (auto& b : bins_) b = Bin();
        have_base_ = have_fit_ = false;
        base_ = 0; a_ = 0; b_ = 0; t_ref_ = 0;
        newest_idx_ = last_cur_ = checked_idx_ = INT64_MIN;
        state_ = SyncState::Init;
        exchanges_ = 0; streak_ = 0; bins_accepted_ = 0; bins_rejected_ = 0;
        fit_bound_ = guard_bound_ = 0; sigma_ = 0; last_accept_ns_ = 0;
        npend_ = 0; reported_ = INT64_MIN;
    }
    // Calibrated constant asymmetry (5.3): subtracted from the offset. Default 0.
    void set_asymmetry_ns(int64_t ns) { asym_ = ns; }

    // One SYNC exchange: t1 = request t_tx (comma), t2 = pod rx stamp, t3 = response t_tx (pod), t4 = comma rx.
    void add_sync(int64_t t1, int64_t t2, int64_t t3, int64_t t4) {
        exchanges_++;
        add_down(t1, t2);
        add_up(t4, t3);
    }
    // Down sample d = t2 - t1 >= theta, taken at comma time t1.
    void add_down(int64_t t1_comma, int64_t t2_pod) { add(true, t1_comma, t2_pod - t1_comma); }
    // Up sample u = t_tx - t_rx <= theta, taken at comma time t_rx. Only for messages of one packet (wire <= 1024).
    void add_up(int64_t t_rx_comma, int64_t t_tx_pod) { add(false, t_rx_comma, t_tx_pod - t_rx_comma); }
    // True if a message of this wire length qualifies as an up sample.
    static bool up_eligible(size_t wire_len) { return wire_len <= 1024; }

    // Raw record of one closed bin (for offline re-fitting): the winning (lowest) down sample d = t2 - t1 taken at
    // comma time td, the winning (highest) up sample u = t_tx - t_rx taken at comma time tu, how many samples of each
    // kind fell in the bin, and whether the fit accepted the bin. Values are not detrended.
    struct BinRecord {
        int64_t idx = 0, t_start_ns = 0;
        bool has_d = false, has_u = false, accepted = false;
        int64_t td = 0, dd = 0, tu = 0, uu = 0;
        uint32_t nd = 0, nu = 0;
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

    // Current estimate as of comma time now (const; bound includes holdover growth).
    SyncEstimate estimate(int64_t now) const {
        SyncEstimate r;
        const Eval e = eval(now);
        r.state = e.state;
        r.valid = have_fit_ && (e.state == SyncState::Locked || e.state == SyncState::Holdover);
        r.offset_ns = have_fit_ ? static_cast<double>(base_) + a_ - static_cast<double>(asym_) : 0.0;
        r.drift = b_;
        r.t_ref_ns = t_ref_;
        r.bound_ns = r.valid ? e.bound : kBoundInvalid;
        r.sigma_ns = static_cast<int64_t>(llround(sigma_));
        r.exchanges = exchanges_;
        r.bins_accepted = bins_accepted_;
        r.steps = steps_;
        r.bins_rejected = bins_rejected_;
        r.last_accept_ns = have_fit_ ? last_accept_ns_ : 0;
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

    void add(bool down, int64_t t, int64_t raw) {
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
        e.bound = static_cast<int64_t>(llround(fit_bound_));
        if (state_ == SyncState::Locked || state_ == SyncState::Holdover) {
            const int64_t since = now - last_accept_ns_;
            if (since > p_.holdover_after_ns) {
                e.state = SyncState::Holdover;
                e.bound += static_cast<int64_t>(p_.holdover_growth_ns_per_s * static_cast<double>(since - p_.holdover_after_ns) / 1e9);
            } else {
                e.state = SyncState::Locked;
            }
            if (since > p_.lost_after_ns || e.bound > p_.lost_bound_ns) e.state = SyncState::Lost;
        }
        return e;
    }

    void lose() {
        for (auto& b : bins_) b = Bin();
        have_fit_ = false;
        newest_idx_ = INT64_MIN;
        state_ = SyncState::Lost;
        exchanges_ = 0; streak_ = 0; bins_accepted_ = 0;
    }

    void step_detected() {
        steps_++;
        for (auto& b : bins_) b = Bin();
        have_fit_ = false;
        newest_idx_ = INT64_MIN;
        have_base_ = false;
        a_ = 0; b_ = 0;
        state_ = SyncState::Init;
        exchanges_ = 0; streak_ = 0; bins_accepted_ = 0;
    }

    // Run the fit of section 5.3 at comma time `now` (bin index cur just started).
    void update(int64_t now, int64_t cur) {
        const int64_t lo = cur - p_.window_bins, hi = cur - 1;
        const double tref_new = static_cast<double>(now);
        struct Row { int64_t idx; double dp, up; };
        Row rows[kRing];
        int n = 0;
        for (int64_t i = std::max<int64_t>(lo, 0); i <= hi; i++) {
            const Bin& b = bins_[static_cast<size_t>(i % kRing)];
            if (b.idx != i || !b.has_d || !b.has_u) continue;
            rows[n].idx = i;
            rows[n].dp = static_cast<double>(b.dd - base_) - b_ * (static_cast<double>(b.td) - tref_new);
            rows[n].up = static_cast<double>(b.uu - base_) - b_ * (static_cast<double>(b.tu) - tref_new);
            n++;
        }
        if (n == 0) return;
        // width reference: p10 of widths
        double w[kRing];
        for (int i = 0; i < n; i++) w[i] = rows[i].dp - rows[i].up;
        std::sort(w, w + n);
        double ref = w[static_cast<int>(p_.width_pct * (n - 1))];
        ref = std::max(ref, static_cast<double>(p_.width_floor_ns));
        const double thr = p_.width_factor * ref;
        bool acc[kRing];
        int na = 0;
        for (int i = 0; i < n; i++) { acc[i] = (rows[i].dp - rows[i].up) <= thr; na += acc[i]; }
        // report every bin that closed since the last fit (raw values, accepted flag)
        for (int64_t i = std::max<int64_t>({lo, 0, reported_ + 1}); i <= hi; i++) {
            const Bin& b = bins_[static_cast<size_t>(i % kRing)];
            if (b.idx != i) continue;
            BinRecord r;
            r.idx = i; r.t_start_ns = i * p_.bin_ns; r.has_d = b.has_d; r.has_u = b.has_u;
            r.td = b.td; r.dd = b.dd; r.tu = b.tu; r.uu = b.uu; r.nd = b.nd; r.nu = b.nu;
            for (int k = 0; k < n; k++) if (rows[k].idx == i) r.accepted = acc[k];
            if (npend_ == kPend) { for (size_t k = 1; k < kPend; k++) pend_[k - 1] = pend_[k]; npend_--; }
            pend_[npend_++] = r;
        }
        reported_ = hi;
        const double model_now = have_fit_ ? a_ + b_ * (tref_new - static_cast<double>(t_ref_)) : 0.0;
        // step detection on bins that completed since the last update, against the model in force
        if (have_fit_) {
            const double guard = std::max(static_cast<double>(p_.step_floor_ns), guard_bound_);
            for (int i = 0; i < n; i++) {
                if (rows[i].idx <= checked_idx_ || !acc[i]) continue;
                const double dev = 0.5 * (rows[i].dp + rows[i].up) - model_now;
                if (fabs(dev) > p_.step_factor * guard) streak_++; else streak_ = 0;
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
        const double c = my - s * mx;  // line value at t_ref_new
        // residuals, sigma and bound
        double ss = 0, bound = 0;
        for (int i = 0; i < n; i++) if (acc[i]) {
            const double x = (static_cast<double>(rows[i].idx) + 0.5) * static_cast<double>(p_.bin_ns) - tref_new;
            const double line = c + s * x;
            const double mid = 0.5 * (rows[i].dp + rows[i].up);
            ss += (mid - line) * (mid - line);
            if (rows[i].idx > last - p_.bound_bins)
                bound = std::max(bound, std::max(rows[i].dp - line, line - rows[i].up));
        }
        if (!slope_ok) bound += p_.max_drift * std::max(0.0, -mx);  // flat line extrapolated from the window centre
        a_ = c;
        b_ += s;
        t_ref_ = now;
        have_fit_ = true;
        sigma_ = sqrt(ss / na);
        fit_bound_ = bound;
        if (streak_ == 0) guard_bound_ = bound;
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
    bool have_base_ = false, have_fit_ = false;
    int64_t base_ = 0, t_ref_ = 0, asym_ = 0, last_accept_ns_ = 0;
    int64_t newest_idx_ = INT64_MIN, last_cur_ = INT64_MIN, checked_idx_ = INT64_MIN;
    double a_ = 0, b_ = 0, fit_bound_ = 0, guard_bound_ = 0, sigma_ = 0;
    SyncState state_ = SyncState::Init;
    uint32_t exchanges_ = 0, bins_accepted_ = 0, bins_rejected_ = 0, steps_ = 0;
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
};

}  // namespace pl
#endif
