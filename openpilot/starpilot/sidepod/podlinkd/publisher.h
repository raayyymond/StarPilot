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
#include "../link/msg.hpp"
#include "../link/sync.hpp"
#include "../link/txq.hpp"
#include "types.h"

namespace podlinkd {

// Conversion context of one received message: the estimate in force when its stamps were converted.
struct Times {
    pl::SyncEstimate est;
    bool ok = false;                 // pod stamps may be converted (estimate valid; a contradicted estimate is discarded at once)
    int64_t t_rx = 0;                // comma receive time of the message
    int64_t extra_bound_ns = 0;      // added to the sync bound (the IMU clock's own bound for IMU sample times)
    uint8_t state() const { return static_cast<uint8_t>(est.state); }   // PodSyncState: init locked holdover lost
    // syncBoundNs of a message whose oldest converted pod stamp is oldest_pod_ns: the largest bound over the span of
    // stamps (t_rx back to the oldest one; the bound is convex in time, so both ends cover everything between), plus
    // extra_bound_ns. UINT64_MAX when the stamps were not converted: that value always comes with timesConverted false.
    uint64_t bound(int64_t oldest_pod_ns) const {
        if (!ok) return UINT64_MAX;
        const int64_t b0 = est.bound_at(t_rx), b1 = est.bound_at(est.pod_to_comma(oldest_pod_ns));
        if (b0 == pl::kBoundInvalid || b1 == pl::kBoundInvalid) return UINT64_MAX;
        return static_cast<uint64_t>(std::max(b0, b1)) + static_cast<uint64_t>(std::max<int64_t>(0, extra_bound_ns));
    }
    int64_t to_comma(int64_t pod_ns) const { return est.pod_to_comma(pod_ns); }
};

struct AuInfo {                      // one access unit: everything PodEncodeIdx needs, converted at reception
    uint8_t slot = 0, side = 0, cam = 0, codec = 0;
    uint16_t flags = 0, width = 0, height = 0;
    uint32_t frame_id = 0, au_seq = 0, seq = 0, len = 0;
    uint64_t sof_pod = 0, enc_pod = 0, tx_pod = 0, rx_ns = 0, sof_ns = 0, mid_ns = 0, enc_ns = 0, tx_ns = 0, bound = 0;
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
