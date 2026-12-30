// The video units of one camera that has no file yet (the recorder's pre-roll, recorder.cc): what is kept while it waits for the segment
// directory and the space grant, and what is given up. The kept list always starts with a keyframe with parameter sets, so it decodes.
// No dependencies beyond types.h, so the rule is tested on its own (tests/test_prehold.cpp). Writer thread only, no locks.
//
// Two rules, chosen by the keyframe interval the pod is configured with (keep_by_time):
//  - keyframes kKeepNs apart or more (the default quality: one a second): only the newest keyframe's group is kept. A new keyframe
//    replaces the group before it, and a group that outgrows the byte limit is given up whole.
//  - keyframes closer than that (`max`: every picture is one): everything from the oldest keyframe that is less than kKeepNs older than the
//    newest picture is kept, so the kept span is the same as at the default quality. At the byte limit the oldest group goes first.
#pragma once

#include <stddef.h>
#include <stdint.h>

#include <algorithm>
#include <deque>
#include <vector>

#include "types.h"

namespace podlinkd {

// How far back the kept video reaches, by the pod's capture time (sof_pod): 1 s less half a picture at 20 fps, so it is the 20 pictures one
// keyframe group of the default quality holds, whatever the jitter of the time stamps.
constexpr int64_t kKeepNs = 975000000;
// Byte limit per camera. Default rule: 1.25 x one group of pictures at the cap rate, 2..6 MiB. Time rule: 1.25 x kKeepNs at the cap rate,
// 2..12 MiB: `max` is 80 Mbit/s = 10 MB per camera-second, so 12 MiB, and 48 MiB for the four cameras of two pods.
constexpr uint32_t kPendMin = 2u << 20, kPendMax = 6u << 20, kPendMaxTime = 12u << 20;
constexpr size_t kPendMaxUnits = 128;   // time rule: a bound that does not depend on the sizes (about 20 units are expected)

inline bool keep_by_time(uint32_t gop, uint32_t fps) { return gop > 0 && fps > 0 && gop * 1000000000ll < kKeepNs * fps; }

inline uint32_t pre_hold_limit(uint32_t kbps, uint32_t gop, uint32_t fps) {
    const bool by_time = keep_by_time(gop, fps);
    const double span_s = by_time ? kKeepNs * 1e-9 : static_cast<double>(gop) / fps;
    const double want = 1.25 * kbps * 125.0 * span_s;
    return static_cast<uint32_t>(std::min<double>(by_time ? kPendMaxTime : kPendMax, std::max<double>(kPendMin, want)));
}

class PreHold {
 public:
    struct Unit { AuInfo info; bool key; std::vector<uint8_t> data; };

    bool empty() const { return units_.empty(); }
    size_t bytes() const { return bytes_; }
    size_t size() const { return units_.size(); }
    const Unit& front() const { return units_.front(); }
    const Unit& back() const { return units_.back(); }

    // Takes one unit (key: a keyframe with parameter sets). Every held unit that is given up for it is passed to `drop`, oldest first.
    // Returns false when the unit itself is not taken: not a keyframe and nothing held, or its group does not fit (the camera then waits
    // for the next keyframe); the caller reports it. A keyframe is always taken, even alone above the limit (one message, at most 2 MiB).
    // A unit of another codec than the held ones gives all of them up: one file holds one codec, named after its first unit. (A new picture
    // size needs no such rule: a keyframe carries its own parameter sets.)
    template <class Drop>
    bool push(const AuInfo& info, const uint8_t* data, size_t len, bool key, size_t limit, bool by_time, Drop&& drop) {
        if (!units_.empty() && info.codec != units_.back().info.codec) clear(drop);
        if (key && (!by_time || (!units_.empty() && info.sof_pod < units_.back().info.sof_pod))) clear(drop);   // (capture time went back: a new pod clock)
        if (!key && units_.empty()) return false;
        if (by_time) {
            // too old: the oldest group goes, but only when a later keyframe (held, or this unit) can start the list
            while (!units_.empty() && static_cast<int64_t>(info.sof_pod - units_.front().info.sof_pod) >= kKeepNs && (key || next_key() < units_.size()))
                drop_group(drop);
        }
        while (!units_.empty() && (bytes_ + len > limit || (by_time && units_.size() >= kPendMaxUnits))) {
            if (by_time && (key || next_key() < units_.size())) { drop_group(drop); continue; }
            clear(drop);
            return false;
        }
        units_.push_back(Unit{info, key, std::vector<uint8_t>(data, data + len)});
        units_.back().info.len = static_cast<uint32_t>(len);
        bytes_ += len;
        return true;
    }

    template <class Drop>
    void clear(Drop&& drop) {
        for (auto& u : units_) drop(u.info);
        units_.clear();
        bytes_ = 0;
    }

    // Hands the held units over (to be written); nothing is reported.
    std::deque<Unit> take() {
        std::deque<Unit> out;
        out.swap(units_);
        bytes_ = 0;
        return out;
    }

 private:
    size_t next_key() const {   // index of the second group's keyframe; size() when there is only one group
        size_t i = 1;
        while (i < units_.size() && !units_[i].key) i++;
        return i;
    }
    template <class Drop>
    void drop_group(Drop&& drop) {
        for (size_t n = std::min(next_key(), units_.size()); n > 0; n--) {
            drop(units_.front().info);
            bytes_ -= units_.front().data.size();
            units_.pop_front();
        }
    }

    std::deque<Unit> units_;
    size_t bytes_ = 0;
};

}  // namespace podlinkd
