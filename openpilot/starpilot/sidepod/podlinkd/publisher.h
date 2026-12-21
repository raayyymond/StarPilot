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
#include "times.h"
#include "types.h"

namespace podlinkd {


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
        static constexpr size_t kMaxStamps = 2048 + 8;     // the stamps of one message: an IMU batch of up to 2048 samples + 2 header stamps
        std::vector<capnp::word> words, out;
        std::vector<int64_t> pod, boot;                     // the pod stamps of the message being built, and their conversions
        explicit Scratch(size_t nwords = 64 * 1024) : words(nwords), out(nwords + 64), pod(kMaxStamps), boot(kMaxStamps) {}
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
    // pre_start (written == false only): the camera had not started recording in this route yet; not a loss
    int64_t encode_idx(Scratch&, const AuInfo&, bool written, int32_t segment, uint64_t offset, int64_t written_ns, bool pre_start = false);
    int64_t link_state(Scratch&, const PodSnapshot* snaps, int n, int64_t adjtimex_freq);

 private:
    template <class Build, class Stamp>
    int64_t emit(Scratch&, const char* name, bool valid, Build&&, Stamp&&);
    std::unique_ptr<PubMaster> pm_;
    pl::Mutex mu_;
    // The 288-byte factory record rides in podLinkState only when it is NEW to a reader (it changed, or the pod's session changed) and then once every
    // kFactoryRepublishNs, for a consumer that started later (podcalibd after its own restart); `factoryState` and `factoryCrc` are in every message.
    struct FactorySent { bool sent = false; uint32_t crc = 0, session = 0; int64_t ns = 0; };
    std::vector<FactorySent> factory_sent_;
    bool factory_record_due(int slot, const PodSnapshot& p, int64_t now);
 public:
    static constexpr int64_t kFactoryRepublishNs = 10LL * 1000000000LL;
};

}  // namespace podlinkd
