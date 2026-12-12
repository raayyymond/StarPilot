// cereal publication of the six services podlinkd owns. Messages are built in a per-thread scratch buffer
// (capnp first segment) and serialised into a per-thread output buffer, so the steady state allocates nothing; a
// message larger than the scratch falls back to the heap (still correct). msgq never blocks the sender; one mutex
// serialises the sockets between the two link threads and the writer thread.
#pragma once

#include <stdint.h>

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
    bool ok = false;                 // pod stamps may be converted (estimate valid and not contradicted)
    uint8_t state() const { return static_cast<uint8_t>(est.state); }   // PodSyncState: init locked holdover lost
    uint64_t bound() const { return ok && est.bound_ns > 0 ? static_cast<uint64_t>(est.bound_ns) : 0; }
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
