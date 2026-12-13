// clock.hpp - clock abstraction: CLOCK_BOOTTIME / CLOCK_MONOTONIC on Linux, QueryPerformanceCounter on Windows,
// plus a settable virtual clock and a skewed clock (known offset and drift) for tests and the fake pod.
#ifndef PL_CLOCK_HPP
#define PL_CLOCK_HPP

#include <math.h>
#include <stdint.h>
#include <string.h>

#include <algorithm>
#include <atomic>

#if defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#else
#include <time.h>
#if defined(__linux__)
#include <sys/timex.h>
#include <unistd.h>
#endif
#endif

namespace pl {

// Source of nanosecond timestamps. now_ns() is thread-safe and never goes backwards.
class Clock {
 public:
    virtual ~Clock() = default;
    virtual int64_t now_ns() const = 0;
};

namespace detail {
#if defined(_WIN32)
inline int64_t qpc_ns() {
    static const int64_t freq = [] { LARGE_INTEGER f; QueryPerformanceFrequency(&f); return static_cast<int64_t>(f.QuadPart); }();
    LARGE_INTEGER c;
    QueryPerformanceCounter(&c);
    const int64_t v = static_cast<int64_t>(c.QuadPart);
    return (v / freq) * 1000000000LL + (v % freq) * 1000000000LL / freq;
}
#else
inline int64_t clock_ns(clockid_t id) {
    timespec ts;
    clock_gettime(id, &ts);
    return static_cast<int64_t>(ts.tv_sec) * 1000000000LL + ts.tv_nsec;
}
#endif
}  // namespace detail

// The comma's reference clock: CLOCK_BOOTTIME (Linux) or QueryPerformanceCounter (Windows stand-in).
class BootClock : public Clock {
 public:
    int64_t now_ns() const override {
#if defined(_WIN32)
        return detail::qpc_ns();
#elif defined(CLOCK_BOOTTIME)
        return detail::clock_ns(CLOCK_BOOTTIME);
#else
        return detail::clock_ns(CLOCK_MONOTONIC);
#endif
    }
};

// The pod's clock: CLOCK_MONOTONIC (Linux) or QueryPerformanceCounter (Windows).
class MonoClock : public Clock {
 public:
    int64_t now_ns() const override {
#if defined(_WIN32)
        return detail::qpc_ns();
#else
        return detail::clock_ns(CLOCK_MONOTONIC);
#endif
    }
};

// A clock that only moves when told to: deterministic tests.
class VirtualClock : public Clock {
 public:
    explicit VirtualClock(int64_t start_ns = 0) : t_(start_ns) {}
    int64_t now_ns() const override { return t_.load(std::memory_order_relaxed); }
    void set(int64_t ns) { t_.store(ns, std::memory_order_relaxed); }
    void advance(int64_t ns) { t_.fetch_add(ns, std::memory_order_relaxed); }

 private:
    std::atomic<int64_t> t_;
};

// A pod-like clock derived from another: now = pod_at_origin + (base - base_at_origin) * (1 + drift_ppm * 1e-6),
// plus any step applied later. Models a clock with a known offset and frequency error.
class SkewClock : public Clock {
 public:
    SkewClock(const Clock& base, int64_t pod_at_origin_ns, double drift_ppm)
        : base_(base), origin_(base.now_ns()), pod_origin_(pod_at_origin_ns), drift_(drift_ppm * 1e-6), step_(0) {}
    int64_t now_ns() const override { return map(base_.now_ns()); }
    // The reading this clock has when the base reads base_ns.
    int64_t map(int64_t base_ns) const {
        return pod_origin_ + step_.load(std::memory_order_relaxed) +
               static_cast<int64_t>(static_cast<double>(base_ns - origin_) * (1.0 + drift_));
    }
    // Jump the clock by delta (a clock step).
    void step(int64_t delta_ns) { step_.fetch_add(delta_ns, std::memory_order_relaxed); }

 private:
    const Clock& base_;
    int64_t origin_, pod_origin_;
    double drift_;
    std::atomic<int64_t> step_;
};

// The comma link clock (design 5.1): CLOCK_MONOTONIC_RAW, the counter CLOCK_BOOTTIME is built on, without the kernel's
// NTP / adjtimex corrections. Every comma-side link stamp (t_tx, t_rx) and the estimator run on it. On the Windows
// stand-in it is QueryPerformanceCounter, the same as the reference.
class RawClock : public Clock {
 public:
    int64_t now_ns() const override {
#if defined(_WIN32)
        return detail::qpc_ns();
#elif defined(CLOCK_MONOTONIC_RAW)
        return detail::clock_ns(CLOCK_MONOTONIC_RAW);
#else
        return detail::clock_ns(CLOCK_MONOTONIC);
#endif
    }
};
using LinkClock = RawClock;

// Link clock -> CLOCK_BOOTTIME (design 5.1). Local knowledge of the comma, not an estimate. sample() reads RAW, BOOTTIME,
// RAW once per service tick (1 ms); a reading is kept when the two RAW reads are < 2 us apart (the pair is then known to
// 1 us); 4 s of readings are kept and to_boot() interpolates linearly between the two around the stamp.
//   e_map <= bracket (<= 1 us) + 1000 ppm x gap / 4 (the worst case of the rate of BOOTTIME - RAW changing from -500 to
//   +500 ppm between the two readings; 0.25 us at a 1 ms gap).
// A stamp older than the ring, or newer than the last reading by more than 2 ms, is not convertible; a jump of
// BOOTTIME - RAW above 1 ms between two readings (the comma was suspended, or the clock was stepped) empties the ring.
// A stamp slightly newer than the last reading (a message received between two ticks) is extrapolated with the last
// offset, error + 500 ppm x the distance. convert() takes a reading on demand when the newest is older than 2 ms, so
// a suspend between two ticks cannot hide behind the extrapolation. (Design assumption: the comma does not suspend
// while onroad; a suspend is detected here, not tolerated.) Not thread-safe: sample() and to_boot() / convert() belong
// to the one service thread.
class BootMap {
 public:
    static constexpr size_t kRing = 4096;                 // 4 s of 1 ms ticks, with margin
    static constexpr int64_t kKeepNs = 4000000000ll;
    static constexpr int64_t kMaxBracketNs = 2000;
    static constexpr int64_t kJumpNs = 1000000;
    static constexpr int64_t kMaxExtrapolateNs = 2000000;   // a stamp this far past the newest reading (a message between two ticks)
    static constexpr int64_t kStaleNs = 2000000;            // convert(): a newest reading older than this is refreshed first
    BootMap() : raw_(&own_raw_), boot_(&own_boot_) {}
    BootMap(const Clock& raw, const Clock& boot) : raw_(&raw), boot_(&boot) {}
    BootMap(const BootMap&) = delete;
    BootMap& operator=(const BootMap&) = delete;

    // One reading (call every service tick). Returns false if the bracket was too wide (reading dropped).
    bool sample() {
        const int64_t r0 = raw_->now_ns();
        const int64_t b = boot_->now_ns();
        const int64_t r1 = raw_->now_ns();
        if (r1 - r0 >= kMaxBracketNs || r1 < r0) { dropped_++; return false; }
        Entry e{r0 + (r1 - r0) / 2, b, (r1 - r0 + 1) / 2};
        if (n_) {
            const Entry& last = at(n_ - 1);
            const int64_t d = (e.boot - e.link) - (last.boot - last.link);
            if (d > kJumpNs || d < -kJumpNs) { n_ = 0; head_ = 0; jumps_++; }
        }
        if (n_ == kRing) { head_ = (head_ + 1) % kRing; n_--; }
        ring_[(head_ + n_) % kRing] = e;
        n_++;
        while (n_ > 2 && e.link - at(0).link > kKeepNs) { head_ = (head_ + 1) % kRing; n_--; }
        return true;
    }
    // The conversion a consumer should use: like to_boot(), but first takes a reading on demand if the newest one is
    // older than kStaleNs (so that extrapolation never spans more than that, and a suspend of the comma between two
    // service ticks is seen before a stamp is converted with the pre-suspend offset: the jump empties the ring and a
    // stamp from before the reading is then not convertible until the map has been re-read).
    bool convert(int64_t t_link, int64_t* boot_ns, int64_t* e_map_ns) {
        if (n_ == 0 || raw_->now_ns() - at(n_ - 1).link > kStaleNs) sample();
        return to_boot(t_link, boot_ns, e_map_ns);
    }
    // Convert a link-clock stamp to CLOCK_BOOTTIME; *e_map_ns = the error bound of the conversion (ns). False if the
    // stamp cannot be converted (see above). Does not read the clocks (see convert()).
    bool to_boot(int64_t t_link, int64_t* boot_ns, int64_t* e_map_ns) const {
        if (n_ == 0) return false;
        const Entry& newest = at(n_ - 1);
        if (t_link >= newest.link) {
            const int64_t dt = t_link - newest.link;
            if (dt > kMaxExtrapolateNs) return false;
            *boot_ns = t_link + (newest.boot - newest.link);   // the offset of the newest reading
            *e_map_ns = newest.err + dt / 2000 + 1;             // 500 ppm x dt
            return true;
        }
        if (t_link < at(0).link) return false;
        size_t lo = 0, hi = n_ - 1;                      // at(lo).link <= t_link < at(hi).link
        while (hi - lo > 1) { const size_t mid = (lo + hi) / 2; if (at(mid).link <= t_link) lo = mid; else hi = mid; }
        const Entry &p = at(lo), &q = at(hi);
        const int64_t gap = q.link - p.link;
        const double w = gap > 0 ? static_cast<double>(t_link - p.link) / static_cast<double>(gap) : 0.0;
        const int64_t offp = p.boot - p.link, offq = q.boot - q.link;
        *boot_ns = t_link + offp + static_cast<int64_t>(llround(w * static_cast<double>(offq - offp)));
        *e_map_ns = std::max(p.err, q.err) + gap / 4000 + 1;   // 1000 ppm x gap / 4
        return true;
    }
    size_t size() const { return n_; }
    uint32_t dropped() const { return dropped_; }
    uint32_t jumps() const { return jumps_; }

 private:
    struct Entry { int64_t link, boot, err; };
    const Entry& at(size_t i) const { return ring_[(head_ + i) % kRing]; }
    RawClock own_raw_;
    BootClock own_boot_;
    const Clock* raw_;
    const Clock* boot_;
    Entry ring_[kRing];
    size_t head_ = 0, n_ = 0;
    uint32_t dropped_ = 0, jumps_ = 0;
};

// Pod-side clock health (design 5.1, fault bit 9). The pod keeps CLOCK_MONOTONIC and must never discipline it. The
// difference MONOTONIC - MONOTONIC_RAW is NOT exactly constant even on an undisciplined kernel: the two clocks use the
// same counter with different (mult, shift) roundings, a rate difference of about 5e-10 (2 us after ~69 min). So the
// check is on the RATE: violated() is true while the divergence of the difference over the last kWindowNs (10 s) exceeds
// kTolNs (2 us = 0.2 ppm), i.e. while any reading of the last 10 s differs from the newest by more than 2 us. A 500 ppm
// slew shows at the first check (100 ms: 50 us), a 1 ppm slew (what an NTP daemon would do) after 2 s, a step at once;
// 5e-10 over 10 s is 5 ns. The history is refreshed continuously (a reading is kept every 100 ms for 10 s), there is no
// fixed base: a step is reported for 10 s, then the window has moved past it and the flag clears (the pod's fault bit
// is latched by the pod daemon / the comma holds the clock-model flag 60 s anyway). Also (Linux) adjtimex() reporting
// frequency, offset or tick different from the defaults. The pod daemon calls start() once (optional) and violated()
// every 100 ms (any rate from 1 ms to 1 s works) and sets fault bit 9 in HEALTH while it returns true. Each reading is
// bracketed (MONO, RAW, MONO) and dropped if the two MONO reads are over 2 us apart; a dropped reading is not a violation.
class ClockHealth {
 public:
    static constexpr int64_t kTolNs = 2000;
    static constexpr int64_t kWindowNs = 10000000000ll;
    static constexpr int64_t kKeepEveryNs = 100000000;
    ClockHealth() : mono_(&own_mono_), raw_(&own_raw_) {}
    // (the two-clock constructor is for tests: it does not ask the real kernel)
    ClockHealth(const Clock& mono, const Clock& raw) : mono_(&mono), raw_(&raw), use_adjtimex_(false) {}
    ClockHealth(const ClockHealth&) = delete;
    ClockHealth& operator=(const ClockHealth&) = delete;
    bool start() { n_ = 0; head_ = 0; int64_t d, r; if (!read(&d, &r)) return false; push(r, d); return true; }
    bool violated() {
        if (n_ == 0 && !start()) return disciplined_ = use_adjtimex_ && adjtimex_disciplined();
        int64_t d, r;
        bool diverged = false;
        if (read(&d, &r)) {
            for (size_t i = 0; i < n_ && !diverged; i++) {
                const Entry& e = at(i);
                if (r - e.t <= kWindowNs && (d - e.d > kTolNs || e.d - d > kTolNs)) diverged = true;
            }
            push(r, d);
        }
        return disciplined_ = diverged || (use_adjtimex_ && adjtimex_disciplined());
    }
    bool last() const { return disciplined_; }
    // Linux: adjtimex() with mode 0 (read only) reports a non-default frequency, offset or tick.
    static bool adjtimex_disciplined() {
#if defined(__linux__)
        struct timex tx;
        memset(&tx, 0, sizeof tx);
        if (adjtimex(&tx) < 0) return false;
        return tx.freq != 0 || tx.offset != 0 || tx.tick != 1000000 / sysconf(_SC_CLK_TCK);
#else
        return false;
#endif
    }

 private:
    static constexpr size_t kRing = 160;                  // 10 s at one entry per 100 ms, with margin
    struct Entry { int64_t t, d; };                       // raw time, MONO - RAW
    const Entry& at(size_t i) const { return hist_[(head_ + i) % kRing]; }
    bool read(int64_t* diff, int64_t* raw_time) const {
        const int64_t a = mono_->now_ns(), r = raw_->now_ns(), b = mono_->now_ns();
        if (b - a >= 2000 || b < a) return false;
        *diff = a + (b - a) / 2 - r;
        *raw_time = r;
        return true;
    }
    void push(int64_t t, int64_t d) {
        while (n_ > 0 && t - at(0).t > kWindowNs) { head_ = (head_ + 1) % kRing; n_--; }
        if (n_ > 0 && t - at(n_ - 1).t < kKeepEveryNs) return;
        if (n_ == kRing) { head_ = (head_ + 1) % kRing; n_--; }
        hist_[(head_ + n_) % kRing] = Entry{t, d};
        n_++;
    }
    MonoClock own_mono_;
    RawClock own_raw_;
    const Clock* mono_;
    const Clock* raw_;
    Entry hist_[kRing];
    size_t head_ = 0, n_ = 0;
    bool disciplined_ = false, use_adjtimex_ = true;
};

}  // namespace pl
#endif
