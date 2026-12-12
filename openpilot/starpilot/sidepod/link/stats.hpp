// stats.hpp - latency percentiles over a sliding window, period / arrival jitter, and loss accounting (section 3.5).
// Fixed memory, no allocation. Not thread-safe: use from the thread that receives the stream (or lock outside).
#ifndef PL_STATS_HPP
#define PL_STATS_HPP

#include <math.h>
#include <stddef.h>
#include <stdint.h>

#include <algorithm>

namespace pl {

// Result of summarising a Window.
struct Summary {
    uint32_t count = 0;
    double p50 = 0, p95 = 0, p99 = 0, max = 0, min = 0, mean = 0;
    double stddev = 0;   // standard deviation of the values
    double max_abs = 0;  // largest |value| (for deviations)
};

// Sliding time window of (time, value) samples in a ring of N entries: the newest N samples within `span` of now.
// Memory is fixed; if more than N samples arrive inside the span, the oldest are overwritten (the window shortens).
template <size_t N = 2048>
class Window {
 public:
    void add(int64_t t_ns, double v) {
        t_[head_] = t_ns;
        v_[head_] = v;
        head_ = (head_ + 1) % N;
        if (n_ < N) n_++;
    }
    void clear() { n_ = 0; head_ = 0; }
    // Summarise samples with t > now - span (default 10 s). Percentiles are nearest-rank.
    Summary summarize(int64_t now_ns, int64_t span_ns = 10000000000ll) const {
        Summary s;
        size_t m = 0;
        for (size_t i = 0; i < n_; i++) {
            const size_t k = (head_ + N - 1 - i) % N;  // newest first
            if (t_[k] <= now_ns - span_ns) break;
            if (t_[k] > now_ns) continue;
            scratch_[m++] = v_[k];
        }
        if (!m) return s;
        double sum = 0, sq = 0, mx = -1e300, mn = 1e300, ma = 0;
        for (size_t i = 0; i < m; i++) {
            const double v = scratch_[i];
            sum += v; sq += v * v; mx = std::max(mx, v); mn = std::min(mn, v); ma = std::max(ma, fabs(v));
        }
        s.count = static_cast<uint32_t>(m);
        s.mean = sum / static_cast<double>(m);
        s.stddev = sqrt(std::max(0.0, sq / static_cast<double>(m) - s.mean * s.mean));
        s.max = mx; s.min = mn; s.max_abs = ma;
        s.p50 = rank(m, 0.50);
        s.p95 = rank(m, 0.95);
        s.p99 = rank(m, 0.99);
        return s;
    }

 private:
    double rank(size_t m, double p) const {
        size_t k = static_cast<size_t>(ceil(p * static_cast<double>(m)));
        k = k == 0 ? 0 : k - 1;
        std::nth_element(scratch_, scratch_ + k, scratch_ + m);
        return scratch_[k];
    }
    int64_t t_[N] = {};
    double v_[N] = {};
    mutable double scratch_[N] = {};
    size_t head_ = 0, n_ = 0;
};

// ---- loss accounting ----------------------------------------------------------------------------------------
// Counts gaps in a u32 sequence (endpoint seq, frame_id, au_seq, batch_seq). A gap of g = g items lost. A value
// that is not newer (duplicate, reordering, sender restart) is counted as `backward` and the expectation follows it.
class GapCounter {
 public:
    // first_expected: value the first item must have (endpoint seq restarts at 0 after ENABLE); adopt_first
    // ignores the first item's value (a stream joined in the middle).
    explicit GapCounter(bool adopt_first = false) : adopt_(adopt_first) {}
    void reset() { init_ = false; expect_ = 0; received_ = lost_ = backward_ = 0; }
    // Observe the next value; returns the number of items lost just before it.
    uint32_t observe(uint32_t v) {
        received_++;
        uint32_t lost = 0;
        if (!init_) {
            init_ = true;
            if (adopt_) { expect_ = v + 1; return 0; }
        }
        const int32_t d = static_cast<int32_t>(v - expect_);
        if (d > 0) { lost = static_cast<uint32_t>(d); lost_ += lost; } else if (d < 0) backward_++;
        expect_ = v + 1;
        return lost;
    }
    uint64_t received() const { return received_; }
    uint64_t lost() const { return lost_; }
    uint64_t backward() const { return backward_; }

 private:
    bool adopt_, init_ = false;
    uint32_t expect_ = 0;
    uint64_t received_ = 0, lost_ = 0, backward_ = 0;
};

// FRAME_META expected -> DET / LANE result bookkeeping: a frame the settings asked a model to process that never
// got a result ("model skipped it"). Results arrive in order per model, so when the result for frame f arrives
// every still-pending expected frame older than f is missing.
class MlCoverage {
 public:
    // A frame was captured; expected = the settings ask this model to run on it (ml_every, camera mask).
    void on_meta(uint32_t frame_id, bool expected) {
        if (!expected) return;
        if (n_ == kCap) { missing_++; shift(1); }  // pending too long: count and forget the oldest
        id_[n_++] = frame_id;
    }
    void on_result(uint32_t frame_id) {
        size_t k = 0;
        while (k < n_ && static_cast<int32_t>(id_[k] - frame_id) < 0) k++;  // older than the result: missing
        missing_ += k;
        if (k < n_ && id_[k] == frame_id) { k++; done_++; }
        shift(k);
    }
    uint64_t missing() const { return missing_; }
    uint64_t done() const { return done_; }
    size_t pending() const { return n_; }

 private:
    static constexpr size_t kCap = 64;
    void shift(size_t k) { for (size_t i = k; i < n_; i++) id_[i - k] = id_[i]; n_ -= k; }
    uint32_t id_[kCap] = {};
    size_t n_ = 0;
    uint64_t missing_ = 0, done_ = 0;
};

// IMU tick continuity: counts successive samples whose tick difference is far from the expected step.
class TickContinuity {
 public:
    explicit TickContinuity(double expected_step_ticks = 0) : step_(expected_step_ticks) {}
    void set_step(double ticks) { step_ = ticks; }
    void reset() { init_ = false; discontinuities_ = 0; }
    // Observe one sample's tick; a difference outside [0.5, 1.5] x expected is a discontinuity.
    void observe(uint32_t tick) {
        if (init_ && step_ > 0) {
            const double d = static_cast<double>(static_cast<uint32_t>(tick - last_));
            if (d < 0.5 * step_ || d > 1.5 * step_) discontinuities_++;
        }
        last_ = tick;
        init_ = true;
    }
    uint64_t discontinuities() const { return discontinuities_; }

 private:
    double step_;
    bool init_ = false;
    uint32_t last_ = 0;
    uint64_t discontinuities_ = 0;
};

// ---- per-stream statistics ----------------------------------------------------------------------------------
// What the comma publishes per pod and stream (5.5): count, lost, latency percentiles of the total (glass to
// comma) and the link stage, period jitter of t_sof and arrival jitter of t_rx. Times in ns, comma clock.
struct StreamSummary {
    uint64_t count = 0, lost = 0;
    Summary total, link, period_dev, arrival_dev;
};

class StreamStats {
 public:
    // nominal_period_ns: expected spacing of frames (0 = jitter not tracked).
    explicit StreamStats(int64_t nominal_period_ns = 0) : nominal_(nominal_period_ns) {}
    void set_nominal_period(int64_t ns) { nominal_ = ns; }
    // Expected difference of successive frame ids (1; the ML-every-n streams step by n). Period and arrival jitter are
    // only taken between messages that are exactly this far apart.
    void set_id_step(uint32_t step) { id_step_ = step ? step : 1; }
    void reset() { total_.clear(); link_.clear(); pdev_.clear(); adev_.clear(); count_ = lost_ = 0; have_ = false; }
    // Forget the previous message for the jitter statistics (a re-lock, an unconverted stretch).
    void break_chain() { have_ = false; }
    // One received message: t_rx (comma clock), link latency t_rx - t_tx_converted, total latency t_pub - midexposure,
    // t_sof converted to comma time (period jitter). frame_id: the stream's own counter (frame_id, au_seq, batch_seq);
    // epoch: SyncEstimate::epoch of the conversion. Jitter is taken only between consecutive ids of the same epoch: a
    // lost frame or a re-lock would otherwise show as a whole period of jitter.
    void record(int64_t t_rx, int64_t link_ns, int64_t total_ns, int64_t t_sof, uint32_t frame_id, uint32_t epoch) {
        count_++;
        total_.add(t_rx, static_cast<double>(total_ns));
        link_.add(t_rx, static_cast<double>(link_ns));
        if (have_ && nominal_ > 0 && epoch == last_epoch_ && static_cast<uint32_t>(frame_id - last_id_) == id_step_) {
            pdev_.add(t_rx, static_cast<double>((t_sof - last_sof_) - nominal_));
            adev_.add(t_rx, static_cast<double>((t_rx - last_rx_) - nominal_));
        }
        have_ = true;
        last_sof_ = t_sof;
        last_rx_ = t_rx;
        last_id_ = frame_id;
        last_epoch_ = epoch;
    }
    void add_lost(uint64_t n) { lost_ += n; }
    StreamSummary summarize(int64_t now_ns, int64_t span_ns = 10000000000ll) const {
        StreamSummary s;
        s.count = count_; s.lost = lost_;
        s.total = total_.summarize(now_ns, span_ns); s.link = link_.summarize(now_ns, span_ns);
        s.period_dev = pdev_.summarize(now_ns, span_ns); s.arrival_dev = adev_.summarize(now_ns, span_ns);
        return s;
    }

 private:
    Window<1024> total_, link_, pdev_, adev_;
    int64_t nominal_;
    uint64_t count_ = 0, lost_ = 0;
    bool have_ = false;
    int64_t last_sof_ = 0, last_rx_ = 0;
    uint32_t last_id_ = 0, last_epoch_ = 0, id_step_ = 1;
};

}  // namespace pl
#endif
