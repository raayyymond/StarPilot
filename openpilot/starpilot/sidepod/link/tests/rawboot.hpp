// rawboot.hpp - the fake pod's (RAW, BOOTTIME) truth pairs: a clock reading pair is trusted only if the two RAW reads around the BOOTTIME read
// are close (a preemption between them would put the midpoint off by half the gap). Header-only so that a unit test can drive the selection.
#ifndef PL_TEST_RAWBOOT_HPP
#define PL_TEST_RAWBOOT_HPP

#include <stdint.h>

namespace rawboot {

struct Pair { bool ok = false; int64_t raw = 0, boot = 0; };

// Up to `tries` readings raw0 = rd_raw(), boot = rd_boot(), raw1 = rd_raw(); the one with the smallest raw1 - raw0 wins; the pair (midpoint of
// the two RAW reads, boot) is returned only if that gap is at most max_gap_ns, otherwise ok = false (the caller skips this pair).
template <class RdRaw, class RdBoot>
Pair best_pair(RdRaw rd_raw, RdBoot rd_boot, int tries = 8, int64_t max_gap_ns = 500) {
    Pair best;
    int64_t best_gap = INT64_MAX;
    for (int i = 0; i < tries; i++) {
        const int64_t r0 = rd_raw(), b = rd_boot(), r1 = rd_raw();
        const int64_t gap = r1 - r0;
        if (gap < best_gap) { best_gap = gap; best.raw = r0 + gap / 2; best.boot = b; }
    }
    best.ok = best_gap >= 0 && best_gap <= max_gap_ns;
    return best;
}

}  // namespace rawboot

#endif
