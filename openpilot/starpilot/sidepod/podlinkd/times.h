// What one received message needs to convert its pod stamps to CLOCK_BOOTTIME (design 5.3 "Conversion"): kept out of publisher.h
// (no cereal) so tests can compile it alone.
#pragma once

#include <stdint.h>

#include <algorithm>

#include "../link/clock.hpp"
#include "../link/sync.hpp"

namespace podlinkd {

// timeFlags bits (design 5.7): one per term that is not calibrated.
enum TimeFlag : uint16_t {
    TF_ASYMMETRY_UNCAL = 1u << 0, TF_SOF_UNCAL = 1u << 1, TF_ROW_TIMING_UNCAL = 1u << 2, TF_EXPOSURE_UNCERTAIN = 1u << 3,
    TF_VIDEO_FRAME_ID_UNVERIFIED = 1u << 4, TF_IMU_INT1_UNCAL = 1u << 5, TF_IMU_GROUP_DELAY_DATASHEET = 1u << 6,
    TF_CLOCK_MODEL_UNVERIFIED = 1u << 7, TF_CLOCK_MODEL_VIOLATED = 1u << 8,
};

// Conversion context of one received message: the estimate in force when its stamps were converted, and the map from the
// link clock (CLOCK_MONOTONIC_RAW, what the estimator runs on) to CLOCK_BOOTTIME (what is published). Used by the link
// thread only (to_comma records what it converted, so the bound of the message covers exactly those stamps).
struct Times {
    pl::SyncEstimate est;
    bool ok = false;                 // pod stamps may be converted (estimate valid; a contradicted estimate is discarded at once)
    int64_t t_rx = 0;                // receive time of the message, link clock
    int64_t t_rx_end = -1;           // the link clock read right after t_rx_boot: with t_rx it brackets the BOOTTIME reading (the arrival pair); -1: none
    int64_t t_rx_boot = -1;          // the same arrival read on CLOCK_BOOTTIME back to back with t_rx (published as rxNs); -1 only if that clock call failed
    pl::BootMap* map = nullptr;      // link thread only; convert() may take a reading on demand
    int64_t stamp_bound_ns = 0;      // stampBoundNs: calibrated terms of the stamps' code points (IMU: envelope slack + tick [+ INT1 half-range])
    uint16_t flags = 0;              // timeFlags: filled by the link thread (the base bits at make_times, the message's own before publishing)
    mutable int64_t max_bound = 0;   // largest conversion bound (SyncEstimate::convert, residual included) over the stamps converted, link-clock domain
    mutable int64_t max_emap = 0;    // largest e_map over the conversions so far
    mutable bool failed = false;     // a conversion was impossible: the bound is then UINT64_MAX
    uint8_t state() const { return static_cast<uint8_t>(est.state); }   // PodSyncState: init locked holdover lost

    // Convert ALL n pod stamps of a message to CLOCK_BOOTTIME, or none (design 5.3 "Conversion"): every stamp needs a valid
    // conversion (estimate valid, a limit on both sides at its time, the fixed point converged, within 60 s) with a valid bound,
    // and the BOOTTIME map must reach it. On true boot_out[i] holds the converted stamps and bound() is the largest conversion
    // bound plus the largest e_map; on false nothing is converted: the message is published with timesConverted false and
    // syncBoundNs UINT64_MAX, never with one stamp converted by the display line.
    bool convert_all(const int64_t* pod, size_t n, int64_t* boot_out) const {
        max_bound = 0; max_emap = 0; failed = false;
        int64_t b = 0, e = 0;
        if (!ok || !map) { failed = true; return false; }
        map->refresh(t_rx);   // an on-demand reading first (does not count as a refusal)
        for (size_t i = 0; i < n; i++) {
            const pl::SyncEstimate::Conversion c = est.convert(pod[i]);
            if (!c.ok || c.bound_ns == pl::kBoundInvalid || (!map->convert(c.t_comma, &b, &e, c.bound_ns) && !map->convert_from_arrival(c.t_comma, t_rx, t_rx_boot, t_rx_end, c.bound_ns, &b, &e))) { failed = true; max_bound = 0; max_emap = 0; return false; }
            boot_out[i] = b;
            max_bound = std::max(max_bound, c.bound_ns);
            max_emap = std::max(max_emap, e);
        }
        return true;
    }
    int64_t to_link(int64_t pod_ns) const { return est.pod_to_comma(pod_ns); }
    // rxNs: the receive time as CLOCK_BOOTTIME, read directly at arrival, or UINT64_MAX (invalid, as syncBoundNs and PodLinkState.boundNs are)
    // only when that clock call failed. Not a converted stamp: it takes no part in the bound.
    uint64_t rx_boot_ns() const {
        return t_rx_boot >= 0 ? static_cast<uint64_t>(t_rx_boot) : UINT64_MAX;   // a direct reading: never a map refusal
    }
    // syncBoundNs: UINT64_MAX when the stamps were not converted (that value always comes with timesConverted false).
    uint64_t bound() const {
        if (!ok || failed) return UINT64_MAX;
        return static_cast<uint64_t>(max_bound) + static_cast<uint64_t>(max_emap);
    }
};

}  // namespace podlinkd
