// clock.hpp - clock abstraction: CLOCK_BOOTTIME / CLOCK_MONOTONIC on Linux, QueryPerformanceCounter on Windows,
// plus a settable virtual clock and a skewed clock (known offset and drift) for tests and the fake pod.
#ifndef PL_CLOCK_HPP
#define PL_CLOCK_HPP

#include <stdint.h>

#include <atomic>

#if defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#else
#include <time.h>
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

}  // namespace pl
#endif
