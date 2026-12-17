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
    // The reading taken at a message's arrival: kNoStamp (-1) only if the clock call itself fails (never a map refusal).
    static constexpr int64_t kNoStamp = -1;
    int64_t now_checked_ns() const {
#if defined(_WIN32)
        return detail::qpc_ns();
#else
        timespec ts;
#if defined(CLOCK_BOOTTIME)
        if (clock_gettime(CLOCK_BOOTTIME, &ts) != 0) return kNoStamp;
#else
        if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0) return kNoStamp;
#endif
        return static_cast<int64_t>(ts.tv_sec) * 1000000000LL + ts.tv_nsec;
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

// The comma's wall clock, CLOCK_REALTIME. Used only by BootMap: REALTIME - MONOTONIC jumps by the time the comma was
// asleep (and when the wall clock is set), and both are read in the vDSO, without a system call. Windows: QPC (no jump).
class RealClock : public Clock {
 public:
    int64_t now_ns() const override {
#if defined(_WIN32)
        return detail::qpc_ns();
#else
        return detail::clock_ns(CLOCK_REALTIME);
#endif
    }
};

// Link clock -> CLOCK_BOOTTIME (design 5.1). Local knowledge of the comma, not an estimate. CLOCK_BOOTTIME is
// CLOCK_MONOTONIC plus the kernel's offs_boot, a constant that changes only when the comma resumes from a suspend
// (by the time asleep). So the map has two parts:
//  1. RAW -> MONO, a ring of readings (r0 = RAW, MONO, r1 = RAW), all three in the vDSO (no system call; on the comma's
//     kernel CLOCK_BOOTTIME is a real system call), once per service tick (1 ms) and on demand; a reading is kept when
//     r1 - r0 < 2 us and spaced >= 0.5 ms from the previous one; 4 s are kept; interpolated linearly. MONO - RAW is
//     continuous across a suspend (both stop), so a suspend does not touch the ring.
//       e_ring <= half the bracket + 1000 ppm x gap / 4 (the rate of MONO - RAW changing from -500 to +500 ppm between
//       two readings; 0.25 us at a 1 ms gap); a stamp up to 2 ms past the newest reading: half its bracket + 500 ppm x dt.
//  2. offs_boot = BOOT - MONO, an interval per EPOCH (a stretch between two suspends). Each reading (MONO, BOOT, MONO)
//     says offs_boot lies in [BOOT - MONO_after - 1, BOOT - MONO_before + 1]; the epoch's interval is the intersection
//     of all its readings (4 at the start of the epoch, then one per 100 ms), so it only narrows.
//       e_off = half the width of the interval.
//       Without a suspend the truth lies in [lo, hi] (error <= e_off). With suspends too short to be seen (below), the
//       truth moves within the epoch by S <= 10 us, and every reading k held the truth T_k of its own time, so
//       lo >= min T - L and hi <= max T + L (L = the widest reading used): the midpoint is within S + L of any truth.
//  e_map = e_ring + 10 us + L (>= e_ring + e_off, which it replaces).
// A suspend (or a wall-clock step) is seen as a jump of REALTIME - MONO above 10 us, which every reading checks
// (r0, MONO, r1, REALTIME, r2; a check whose r2 - r0 is 4 us or more is dropped, so that the read noise of REALTIME - MONO
// stays under 8 us). A reading that sees no jump VERIFIES the epoch through its r1; a reading that sees one starts a new
// epoch at r2 (its offset is read again at once), and the old epoch is kept as the previous one (its stamps still
// convert with its own offset). A stamp between the old epoch's last verified time and the new epoch's start cannot be
// placed on either side of the suspend (RAW does not count the time asleep) and is NOT convertible (counted once per
// stamp in ambiguous()); never converted with a stale offset by more than the residual: a suspend (or an aborted one)
// whose time asleep is 10 us or less moves offs_boot without a jump the test can see; stamps then convert with an
// offset up to 10 us old until the next offset reading (<= 100 ms) contradicts the interval, which drops both epochs
// and starts a new one (counted in conflicts()). That residual can exist at any time, so it is ALWAYS in the bound
// (assumption: no wall-clock step under 10 us; steps come from `date -s`). A jump of MONO - RAW above 1 ms (impossible on Linux) empties the ring.
// to_boot() converts only stamps the epoch has verified (t <= the last verified time); convert(), the consumer's
// conversion, first takes a reading on demand when the stamp is newer than that (so to_boot() never extrapolates past a
// suspend check). Not thread-safe: sample() and to_boot() / convert() belong to the one service thread.
class BootMap {
 public:
    static constexpr size_t kRing = 4096;                   // 4 s of 1 ms ticks, with margin
    static constexpr int64_t kKeepNs = 4000000000ll;
    static constexpr int64_t kMaxBracketNs = 2000;          // RAW, MONO, RAW: a wider reading is dropped
    static constexpr int64_t kJumpNs = 1000000;             // MONO - RAW jump that empties the ring
    static constexpr int64_t kWallJumpNs = 10000;           // REALTIME - MONO jump: suspend (or wall-clock step) -> new epoch
    static constexpr int64_t kMaxCheckNs = 4000;            // RAW .. RAW of a whole check (r2 - r0): a wider check is dropped
    static constexpr int64_t kMaxExtrapolateNs = 2000000;   // a stamp this far past the newest ring entry, at the most
    static constexpr int64_t kMinSpacingNs = 500000;        // ring entries at least this far apart (on-demand readings verify only)
    static constexpr int64_t kOffsetEveryNs = 100000000;    // one BOOT - MONO reading (a system call) per 100 ms
    static constexpr int64_t kMaxOffBracketNs = 20000;      // MONO, BOOT, MONO: a wider reading is not used
    static constexpr int kOffReads = 4;                     // offset readings at the start of an epoch
    static constexpr int kTries = 3;
    static constexpr int64_t kArrivalMaxSpreadNs = 50000;   // convert_from_arrival(): the arrival pair (raw, boot, raw) may be this wide at the most
    static constexpr int64_t kArrivalMaxAgeNs = 1000000000; // ... and a stamp at most this far from the arrival
    BootMap() : raw_(&own_raw_), mono_(&own_mono_), real_(&own_real_), boot_(&own_boot_) {}
    BootMap(const Clock& raw, const Clock& mono, const Clock& real, const Clock& boot) : raw_(&raw), mono_(&mono), real_(&real), boot_(&boot) {}
    BootMap(const BootMap&) = delete;
    BootMap& operator=(const BootMap&) = delete;

    // One reading (call every service tick). Returns false if the bracket was too wide (reading dropped).
    bool sample() {
        Check c;
        if (!check(&c)) return false;
        if (!cur_.started) { new_epoch(c, INT64_MIN); return true; }
        if (iabs(c.wm - cur_.wm) > kWallJumpNs) { jumps_++; prev_ = cur_; new_epoch(c, c.r2 + 1); return true; }
        cur_.end = std::max(cur_.end, c.r1);
        push(c);
        if (!cur_.have_off || c.r1 - cur_.last_off >= kOffsetEveryNs) {
            cur_.last_off = c.r1;
            if (read_offset() < 0) {             // offs_boot moved without a REALTIME - MONO jump: trust neither epoch
                conflicts_++;
                prev_ = Epoch{};
                Check c2;
                cur_ = Epoch{};
                for (int i = 0; i < kTries && !cur_.started; i++) if (check(&c2)) new_epoch(c2, c2.r2 + 1);
            }
        }
        return true;
    }
    // The conversion a consumer should use: like to_boot(), but first takes a reading on demand when the stamp is newer
    // than the last verified time of the epoch (a suspend between the last reading and now is then seen first).
    //
    // `ahead_ns` (default 0): a stamp that maps LATER than the newest epoch's last verified reading by at most `ahead_ns`
    // is converted with that epoch; by more it stays refused. The caller passes the bound its converted stamp is published
    // with (it contains the direction-asymmetry allowance of the link): a stamp the pod has already taken cannot lie in the
    // comma's future, so an excess inside that bound is the error of the conversion, an excess beyond it a step or a broken
    // map. The map's own error (e_map) is what is returned; the caller's bound covers the excess. No extrapolation beyond
    // `ahead_ns` and kMaxExtrapolateNs; nothing changes for stamps at or before the last reading.
    bool convert(int64_t t_link, int64_t* boot_ns, int64_t* e_map_ns, int64_t ahead_ns = 0) {
        refresh(t_link);
        if (to_boot(t_link, boot_ns, e_map_ns)) return true;
        if (ahead_ns > 0 && cur_.started && cur_.have_off && t_link >= cur_.start && t_link > cur_.end && t_link - cur_.end <= ahead_ns &&
            to_boot_in(cur_, t_link, boot_ns, e_map_ns))
            return true;
        if (prev_.started && t_link > prev_.end && t_link < cur_.start) note_ambiguous(t_link);
        convert_refused_++;
        return false;
    }
    // The on-demand readings convert() takes when the stamp is newer than the last verified time (a few tries, no sleeping).
    void refresh(int64_t t_link) {
        for (int i = 0; i < kTries && (n_ == 0 || !cur_.have_off || t_link > cur_.end); i++) sample();
    }
    // The fallback for ONE case of refusal: the map holds no fresh reading (every on-demand reading was thrown out for timing, a long
    // window of a busy link thread) while nothing else is wrong. The message's own arrival pair (raw t0, BOOTTIME boot, raw t1; the
    // spread t1 - t0 bounds its error) gives the offset BOOTTIME - RAW at that moment; the stamp is converted with it. Used only when
    //  - the current epoch is started and has its offset, and the stamp is at or after the epoch's start (a seen jump, an ambiguous stamp
    //    and a conflict reset all leave the stamp before that start, or the epoch not started: still refused),
    //  - the stamp is newer than the epoch's last good reading (t_link > end) and not later than t1 + ahead_ns (the bound the caller publishes it with),
    //  - boot >= 0 (the clock call worked), the spread is under kArrivalMaxSpreadNs, the stamp is within kArrivalMaxAgeNs of the arrival,
    //  - the arrival offset AGREES with the epoch's own offset at its newest ring entry (within the epoch's width, the pair's spread, 10 us
    //    and 1000 ppm of the time between): a suspend inside the window that no reading could see would show here, and is refused.
    // *e_map_ns = spread / 2 + |t0 - stamp| / 2000 (500 ppm slew) + 1 us + 10 us (the residual of an unseen short suspend).
    bool convert_from_arrival(int64_t t_link, int64_t t0, int64_t boot, int64_t t1, int64_t ahead_ns, int64_t* boot_ns, int64_t* e_map_ns) {
        const int64_t spread = t1 - t0;
        if (boot < 0 || t0 < 0 || spread < 0 || spread >= kArrivalMaxSpreadNs) return false;
        if (!cur_.started || !cur_.have_off || t_link < cur_.start || n_ == 0) return false;
        if (iabs(t_link - t0) > kArrivalMaxAgeNs) return false;
        if (t_link <= cur_.end) return false;           // only a stamp NEWER than the map's last good reading: older ones the map answers or refuses by its own rules
        if (t_link > t1 + ahead_ns) return false;       // a stamp the pod took cannot lie in the comma's future beyond the bound it is published with (a clock step)
        const int64_t off_arr = boot - (t0 + spread / 2);
        const Entry& nw = at(n_ - 1);
        const int64_t off_map = (nw.mono - nw.link) + cur_.lo + (cur_.hi - cur_.lo) / 2;
        const int64_t dt = iabs(t0 - nw.link);
        if (iabs(off_arr - off_map) > spread / 2 + cur_.max_len + kWallJumpNs + nw.err + 1000 + dt / 1000) return false;
        *boot_ns = t_link + off_arr;
        *e_map_ns = spread / 2 + iabs(t0 - t_link) / 2000 + 1000 + kWallJumpNs;
        arrival_used_++;
        return true;
    }
    uint32_t arrival_used() const { return arrival_used_; }   // conversions made from an arrival pair
    // Convert a link-clock stamp to CLOCK_BOOTTIME; *e_map_ns = the error bound of the conversion (ns). False if the
    // stamp cannot be converted (see above). Does not read the clocks (see convert()).
    bool to_boot(int64_t t_link, int64_t* boot_ns, int64_t* e_map_ns) const {
        const Epoch* ep = epoch_for(t_link);
        if (!ep) return false;
        return to_boot_in(*ep, t_link, boot_ns, e_map_ns);
    }
    size_t size() const { return n_; }
    uint32_t dropped() const { return dropped_; }           // ring readings dropped (bracket too wide)
    uint32_t check_dropped() const { return check_dropped_; }   // whole checks dropped (r2 - r0 too wide)
    uint32_t jumps() const { return jumps_; }               // REALTIME - MONO jumps: new epochs after the first
    uint32_t ring_resets() const { return ring_resets_; }   // MONO - RAW jumps (ring emptied)
    uint32_t readings_dropped() const { return dropped_ + check_dropped_; }   // readings thrown out for timing, both kinds
    uint32_t convert_refused() const { return convert_refused_; }             // convert() calls that returned false
    uint32_t ambiguous() const { return ambiguous_; }       // distinct stamps convert() refused: between two epochs
    uint32_t conflicts() const { return conflicts_; }       // offset readings that contradicted the epoch
    uint32_t off_dropped() const { return off_dropped_; }   // offset readings not used (bracket too wide)
    // Half the width of the current epoch's BOOT - MONO interval (e_off), or -1 when it is not known.
    int64_t e_off() const { return cur_.have_off ? (cur_.hi - cur_.lo + 1) / 2 : -1; }

 private:
    struct Entry { int64_t link, mono, err; };
    struct Check { int64_t r0, m, r1, w, r2, wm; };
    struct Epoch {
        bool started = false, have_off = false;
        int64_t start = 0, end = INT64_MIN;   // stamps in [start, end] convert with this epoch
        int64_t wm = 0;                       // REALTIME - MONO of the epoch
        int64_t lo = 0, hi = 0;               // BOOT - MONO lies in [lo, hi]
        int64_t last_off = 0;
        int64_t max_len = 0;                  // the widest offset reading used (its hi - lo)
    };
    static int64_t iabs(int64_t x) { return x < 0 ? -x : x; }
    const Entry& at(size_t i) const { return ring_[(head_ + i) % kRing]; }
    bool check(Check* c) {
        c->r0 = raw_->now_ns(); c->m = mono_->now_ns(); c->r1 = raw_->now_ns();
        c->w = real_->now_ns(); c->r2 = raw_->now_ns();
        if (c->r1 - c->r0 >= kMaxBracketNs || c->r1 < c->r0 || c->r2 < c->r1) { dropped_++; return false; }
        if (c->r2 - c->r0 >= kMaxCheckNs) { check_dropped_++; return false; }   // REALTIME - MONO too noisy for a 10 us test
        c->wm = c->w - c->m;
        return true;
    }
    // Start an epoch at `start` from reading c: read its offset, then verify it with a second reading (another suspend
    // during the offset readings starts yet another epoch).
    void new_epoch(const Check& c0, int64_t start) {
        Check c = c0;
        for (int tries = 0; tries < kTries; tries++) {
            cur_ = Epoch{};
            cur_.started = true; cur_.start = start; cur_.wm = c.wm; cur_.end = start == INT64_MIN ? INT64_MIN : start - 1;
            push(c);
            for (int i = 0; i < kOffReads; i++) read_offset();
            cur_.last_off = c.r2;
            Check v;
            if (!check(&v)) return;                               // verified at the next reading
            if (iabs(v.wm - cur_.wm) <= kWallJumpNs) { cur_.end = v.r1; push(v); return; }
            jumps_++;                                             // suspended again while reading: this epoch never held a stamp
            c = v; start = v.r2 + 1;
        }
    }
    // One (MONO, BOOT, MONO) reading narrowed into the epoch's interval: 1 used, 0 not used (wide), -1 contradiction.
    int read_offset() {
        const int64_t m0 = mono_->now_ns(), b = boot_->now_ns(), m1 = mono_->now_ns();
        if (m1 < m0 || m1 - m0 > kMaxOffBracketNs) { off_dropped_++; return 0; }
        const int64_t lo = b - m1 - 1, hi = b - m0 + 1;
        if (!cur_.have_off) { cur_.lo = lo; cur_.hi = hi; cur_.max_len = hi - lo; cur_.have_off = true; return 1; }
        const int64_t nlo = std::max(lo, cur_.lo), nhi = std::min(hi, cur_.hi);
        if (nlo > nhi) return -1;
        cur_.lo = nlo; cur_.hi = nhi;
        cur_.max_len = std::max(cur_.max_len, hi - lo);
        return 1;
    }
    void push(const Check& c) {
        const Entry e{c.r0 + (c.r1 - c.r0) / 2, c.m, (c.r1 - c.r0 + 1) / 2};
        if (n_) {
            const Entry& last = at(n_ - 1);
            const int64_t d = (e.mono - e.link) - (last.mono - last.link);
            if (d > kJumpNs || d < -kJumpNs) { n_ = 0; head_ = 0; ring_resets_++; }
            else if (e.link - last.link < kMinSpacingNs) return;
        }
        if (n_ == kRing) { head_ = (head_ + 1) % kRing; n_--; }
        ring_[(head_ + n_) % kRing] = e;
        n_++;
        while (n_ > 2 && e.link - at(0).link > kKeepNs) { head_ = (head_ + 1) % kRing; n_--; }
    }
    bool to_boot_in(const Epoch& ep, int64_t t_link, int64_t* boot_ns, int64_t* e_map_ns) const {
        int64_t mono = 0, er = 0;
        if (!mono_of(t_link, &mono, &er)) return false;
        *boot_ns = mono + ep.lo + (ep.hi - ep.lo) / 2;
        *e_map_ns = er + kWallJumpNs + ep.max_len;   // e_off widened by the residual of an unseen short suspend (above)
        return true;
    }
    const Epoch* epoch_for(int64_t t) const {
        if (cur_.started && cur_.have_off && t >= cur_.start && t <= cur_.end) return &cur_;
        if (prev_.started && prev_.have_off && t >= prev_.start && t <= prev_.end) return &prev_;
        return nullptr;
    }
    void note_ambiguous(int64_t t) {
        for (int64_t x : amb_seen_) if (x == t) return;
        amb_seen_[amb_next_++ % 8] = t;
        ambiguous_++;
    }
    bool mono_of(int64_t t_link, int64_t* mono, int64_t* err) const {
        if (n_ == 0) return false;
        const Entry& newest = at(n_ - 1);
        if (t_link >= newest.link) {
            const int64_t dt = t_link - newest.link;
            if (dt > kMaxExtrapolateNs) return false;
            *mono = t_link + (newest.mono - newest.link);   // the offset of the newest reading
            *err = newest.err + dt / 2000 + 1;              // 500 ppm x dt
            return true;
        }
        if (t_link < at(0).link) return false;
        size_t lo = 0, hi = n_ - 1;                         // at(lo).link <= t_link < at(hi).link
        while (hi - lo > 1) { const size_t mid = (lo + hi) / 2; if (at(mid).link <= t_link) lo = mid; else hi = mid; }
        const Entry &p = at(lo), &q = at(hi);
        const int64_t gap = q.link - p.link;
        const double w = gap > 0 ? static_cast<double>(t_link - p.link) / static_cast<double>(gap) : 0.0;
        const int64_t offp = p.mono - p.link, offq = q.mono - q.link;
        *mono = t_link + offp + static_cast<int64_t>(llround(w * static_cast<double>(offq - offp)));
        *err = std::max(p.err, q.err) + gap / 4000 + 1;     // 1000 ppm x gap / 4
        return true;
    }
    RawClock own_raw_;
    MonoClock own_mono_;
    RealClock own_real_;
    BootClock own_boot_;
    const Clock* raw_;
    const Clock* mono_;
    const Clock* real_;
    const Clock* boot_;
    Entry ring_[kRing];
    size_t head_ = 0, n_ = 0;
    Epoch cur_, prev_;
    uint32_t dropped_ = 0, check_dropped_ = 0, jumps_ = 0, ring_resets_ = 0, conflicts_ = 0, off_dropped_ = 0;
    uint32_t ambiguous_ = 0, convert_refused_ = 0, arrival_used_ = 0;
    int64_t amb_seen_[8] = {};                // the last refused stamps: a stamp refused again (a consumer retrying) counts once
    unsigned amb_next_ = 0;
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
