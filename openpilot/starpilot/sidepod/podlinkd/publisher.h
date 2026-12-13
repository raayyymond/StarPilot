// cereal publication of the six services podlinkd owns. Messages are built in a per-thread scratch buffer
// (capnp first segment) and serialised into a per-thread output buffer, so the steady state allocates nothing; a
// message larger than the scratch falls back to the heap (still correct). msgq never blocks the sender; one mutex
// serialises the sockets between the two link threads and the writer thread.
#pragma once

#include <stdint.h>

#include <algorithm>

#include <memory>
#include <vector>

#include "cereal/messaging/messaging.h"
#include "../link/clock.hpp"
#include "../link/msg.hpp"
#include "../link/sync.hpp"
#include "../link/txq.hpp"
#include "types.h"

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
    const pl::BootMap* map = nullptr;
    int64_t stamp_bound_ns = 0;      // stampBoundNs: calibrated terms of the stamps' code points (IMU: envelope slack + tick [+ INT1 half-range])
    uint16_t flags = 0;              // timeFlags: filled by the link thread (the base bits at make_times, the message's own before publishing)
    mutable int64_t max_bound = 0;   // largest bound_at over the stamps converted so far, link-clock domain
    mutable int64_t max_emap = 0;    // largest e_map over the conversions so far
    mutable bool failed = false;     // a conversion was impossible: the bound is then UINT64_MAX
    uint8_t state() const { return static_cast<uint8_t>(est.state); }   // PodSyncState: init locked holdover lost

    // The stamps of this message (oldest `oldest_pod`, newest the receive time) can all be converted: estimate valid and the
    // BOOTTIME map reaches back to the oldest. False: publish unconverted (timesConverted false, syncBoundNs UINT64_MAX).
    bool fits(int64_t oldest_pod) const {
        if (!ok || !map) return false;
        int64_t b, e;
        if (!map->to_boot(t_rx, &b, &e)) return false;
        return map->to_boot(est.pod_to_comma(oldest_pod), &b, &e);
    }
    int64_t to_link(int64_t pod_ns) const { return est.pod_to_comma(pod_ns); }
    // A pod stamp as CLOCK_BOOTTIME on the comma. The bound of the message is the maximum of bound_at over the stamps it
    // converts (bound_at is not convex) plus the largest e_map.
    int64_t to_comma(int64_t pod_ns) const {
        const int64_t tl = est.pod_to_comma(pod_ns);
        return boot_of(tl, true);
    }
    int64_t rx_boot() const { return boot_of(t_rx, false); }
    // syncBoundNs: UINT64_MAX when the stamps were not converted (that value always comes with timesConverted false).
    uint64_t bound() const {
        if (!ok || failed) return UINT64_MAX;
        return static_cast<uint64_t>(max_bound) + static_cast<uint64_t>(max_emap);
    }

 private:
    int64_t boot_of(int64_t t_link, bool stamp) const {
        int64_t b = 0, e = 0;
        if (!map || !map->to_boot(t_link, &b, &e)) { failed = true; return 0; }
        if (e > max_emap) max_emap = e;
        if (stamp) {
            const int64_t bd = est.bound_at(t_link);
            if (bd == pl::kBoundInvalid) failed = true;
            else if (bd > max_bound) max_bound = bd;
        }
        return b;
    }
};

struct AuInfo {                      // one access unit: everything PodEncodeIdx needs, converted at reception
    uint8_t slot = 0, side = 0, cam = 0, codec = 0;
    uint16_t flags = 0, width = 0, height = 0;
    uint32_t frame_id = 0, au_seq = 0, seq = 0, len = 0;
    uint64_t sof_pod = 0, enc_pod = 0, tx_pod = 0, rx_ns = 0, sof_ns = 0, mid_ns = 0, enc_ns = 0, tx_ns = 0, bound = 0, stamp_bound = 0;
    uint16_t time_flags = 0;
    bool converted = false, mid_valid = false;
    uint8_t sync_state = 0;
    char name[4] = {};               // "lf" "lr" "rf" "rr" (side, position): the file is pod_<name>.hevc / .h264
};

class Publisher {
 public:
    struct Scratch {
        std::vector<capnp::word> words, out;
        explicit Scratch(size_t nwords = 64 * 1024) : words(nwords), out(nwords + 64) {}
    };

    Publisher();
    ~Publisher();

    // Each returns the time stamped as t_pub (the time of the msgq send).
    int64_t frame(Scratch&, int slot, uint8_t side, const pl_frame_meta&, uint32_t seq, uint64_t tx_pod, int64_t rx, const Times&,
                  int64_t mid_pod /* 0: unknown */);
    int64_t detections(Scratch&, int slot, uint8_t side, const pl::ListView&, uint32_t seq, uint64_t tx_pod, int64_t rx, const Times&,
                       int64_t mid_pod, bool mid_valid);
    int64_t lanes(Scratch&, int slot, uint8_t side, const pl::ListView&, uint32_t seq, uint64_t tx_pod, int64_t rx, const Times&,
                  int64_t mid_pod, bool mid_valid);
    int64_t imu(Scratch&, int slot, uint8_t side, const pl::ImuView&, uint32_t seq, uint64_t tx_pod, int64_t rx, const Times&,
                const int64_t* sample_pod_ns /* n entries, or nullptr when the tick clock is not valid yet */);
    int64_t encode_idx(Scratch&, const AuInfo&, bool written, int32_t segment, uint64_t offset, int64_t written_ns);
    int64_t link_state(Scratch&, const PodSnapshot* snaps, int n, int64_t adjtimex_freq);

 private:
    template <class Build, class Stamp>
    int64_t emit(Scratch&, const char* name, bool valid, Build&&, Stamp&&);
    std::unique_ptr<PubMaster> pm_;
    pl::Mutex mu_;
};

}  // namespace podlinkd
