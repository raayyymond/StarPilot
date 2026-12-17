// rawboot.hpp - the fake pod's (RAW, BOOTTIME) truth pairs. A pair is one BOOTTIME read between two RAW reads (the "bracket"); the pair's time is the
// midpoint of the two RAW reads, so it is wrong by at most half the bracket width. Per pair the NARROWEST bracket of `tries` consecutive readings is
// kept and WRITTEN WITH ITS WIDTH, and the readers of the truth file add that width to the tolerance they allow. There is no fixed gate: on a clock
// source that cannot read faster than ~1 us (the comma 4: bracket never under 520 ns) a gate of 500 ns left the file without a single pair. Only a
// sanity ceiling remains: a bracket wider than kCeilingNs (a preemption in every try) is skipped and counted, and the readers refuse it.
// Header-only so that a unit test can drive the selection and the file format.
//
// Truth file format, version 2 (self-describing; a reader of the old format fails loudly on the header):
//   line 1:  "<origin_ns> <offset_ns> <drift_ppm> v2"        (the old header has 3 tokens; an old Python reader dies unpacking it)
//   pairs:   "P <raw_ns> <boot_ns> <width_ns>"                (the old pair line was "B <raw> <boot>", which a v2 file never contains)
//   steps:   "S <comma_raw_ns> <delta_ns>"                    (unchanged)
#ifndef PL_TEST_RAWBOOT_HPP
#define PL_TEST_RAWBOOT_HPP

#include <stdint.h>
#include <stdio.h>

#include <atomic>

namespace rawboot {

constexpr int kTries = 16;                    // readings per pair
constexpr int64_t kCeilingNs = 5000;          // ceiling of a bracket, 5 us (the comma 4 reads single brackets of 520 ns min, 989 ns median: the narrowest of 16 sits near 1 us).
                                              // The readers of the truth file REFUSE a pair wider than this; the writer skips and counts it.
constexpr int64_t kMinSlopeSpanNs = 200000000;  // an extrapolation uses a slope only if the two pairs that give it are at least 200 ms apart
constexpr int kFormatVersion = 2;

struct Pair { bool ok = false; int64_t raw = 0, boot = 0, width = 0; };

// Up to `tries` readings raw0 = rd_raw(), boot = rd_boot(), raw1 = rd_raw(); the one with the smallest raw1 - raw0 wins; the pair (midpoint of the two
// RAW reads, boot, width) is returned with ok = true if that width is within [0, ceiling_ns], otherwise ok = false (the caller skips and counts it).
template <class RdRaw, class RdBoot>
Pair best_pair(RdRaw rd_raw, RdBoot rd_boot, int tries = kTries, int64_t ceiling_ns = kCeilingNs) {
    Pair best;
    int64_t best_gap = INT64_MAX;
    for (int i = 0; i < tries; i++) {
        const int64_t r0 = rd_raw(), b = rd_boot(), r1 = rd_raw();
        const int64_t gap = r1 - r0;
        if (gap < best_gap) { best_gap = gap; best.raw = r0 + gap / 2; best.boot = b; best.width = gap; }
    }
    best.ok = best_gap >= 0 && best_gap <= ceiling_ns;
    return best;
}

// Written / skipped pairs of one fake pod's pair thread, and the width extremes of the written ones ("pairstats" command).
struct Counters {
    std::atomic<uint64_t> written{0}, skipped{0};
    std::atomic<int64_t> min_width{INT64_MAX}, max_width{0};
    void note(const Pair& p) {
        if (!p.ok) { skipped++; return; }
        written++;
        int64_t m = min_width.load();
        while (p.width < m && !min_width.compare_exchange_weak(m, p.width)) {}
        m = max_width.load();
        while (p.width > m && !max_width.compare_exchange_weak(m, p.width)) {}
    }
};

// Uncertainty (ns) of the truth read at one instant, from the bracket widths of the pairs the answer used. A pair's time is the midpoint of its bracket,
// so it is off by at most width / 2.
//  - between two pairs: the answer is a convex combination of the two, so it is off by at most max(w0, w1) / 2;
//  - before the first pair: its offset, off by at most w0 / 2;
//  - past the last pair (width w_last), d ns beyond it, with the slope of the pair w_j that lies D ns before it: w_last / 2 + d * (w_last + w_j) / (2 D)
//    (the slope is off by at most (w_last + w_j) / 2 / D); without a slope (D < kMinSlopeSpanNs, or no second pair) it is flat: w_last / 2.
inline double interp_tolerance(double w0, double w1) { return (w0 > w1 ? w0 : w1) / 2.0; }
inline double extrap_tolerance(double w_last, double w_j, double d, double D) {
    return D >= static_cast<double>(kMinSlopeSpanNs) ? w_last / 2.0 + d * (w_last + w_j) / (2.0 * D) : w_last / 2.0;
}

// The two kinds of truth-file line this header defines (one place, so that the writer and the unit test cannot drift apart).
inline int format_header(char* buf, size_t n, long long origin, long long offset, double drift_ppm) {
    return snprintf(buf, n, "%lld %lld %.6f v%d\n", origin, offset, drift_ppm, kFormatVersion);
}
inline int format_pair(char* buf, size_t n, const Pair& p) {
    return snprintf(buf, n, "P %lld %lld %lld\n", static_cast<long long>(p.raw), static_cast<long long>(p.boot), static_cast<long long>(p.width));
}

}  // namespace rawboot

#endif
