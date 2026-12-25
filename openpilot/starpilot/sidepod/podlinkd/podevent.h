// The pod's EVENT messages on the comma: named, logged (rate limited) and counted. Nothing else depends on them.
// The codes are NOT part of podlink.h: they are copied from the pod program, `enum EventCode` of ppusb/pod/state.hpp in the pod repository.
// A code added there shows as "unknown" here (with its number) until it is copied.
#pragma once

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

#include <string>

namespace podlinkd {

constexpr int kPodEventCodes = 12;   // 1 .. 11 as below; index 0 is every code this build does not know

inline int pod_event_index(uint16_t code) { return code < kPodEventCodes ? code : 0; }

inline const char* pod_event_name(uint16_t code) {
    static const char* kName[kPodEventCodes] = {"unknown", "state", "crc_error", "host_silent", "fault", "link_up", "link_down",
                                                "config_rejected", "watchdog", "blob", "throttle", "new_session"};
    return kName[pod_event_index(code)];
}

// Worth a warning line; the rest is routine. An encoder that cannot hold its bitrate is a "fault" event with arg 0, the reason in the text.
inline bool pod_event_is_warning(uint16_t code) {
    const int i = pod_event_index(code);
    return i == 0 || i == 2 || i == 3 || i == 4 || i == 7 || i == 8;
}

// The pod's text as one short printable line.
inline std::string pod_event_text(const char* p, size_t n) {
    constexpr size_t kMax = 120;
    std::string o;
    for (size_t i = 0; i < n && o.size() < kMax && p[i]; i++) {
        const unsigned char c = static_cast<unsigned char>(p[i]);
        o += c < 0x20 || c >= 0x7f ? '?' : static_cast<char>(c);
    }
    return o;
}

// One token bucket per known code and one for all unknown ones, so a flood of one kind hides neither another kind nor anything for good.
// Counts are of every event received since podlinkd started, logged or not. Used by one link thread only.
class PodEventLog {
 public:
    static constexpr int kBurst = 5;
    static constexpr int64_t kRefillNs = 5000000000ll;   // then one line per code every 5 s

    // -> log this one; *skipped = how many of the same code were not logged since the last line of that code.
    bool take(uint16_t code, int64_t now_ns, uint64_t* skipped) {
        const int i = pod_event_index(code);
        B& b = b_[i];
        b.count++;
        if (!b.used) { b.used = true; b.tokens = kBurst; b.t = now_ns; }
        const int64_t add = now_ns > b.t ? (now_ns - b.t) / kRefillNs : 0;
        if (add > 0) {
            b.tokens = add >= kBurst - b.tokens ? kBurst : b.tokens + static_cast<int>(add);
            b.t = b.tokens == kBurst ? now_ns : b.t + add * kRefillNs;
        }
        if (b.tokens <= 0) { b.skipped++; return false; }
        if (b.tokens == kBurst) b.t = now_ns;   // a full bucket refills from its first use, not from the past
        b.tokens--;
        *skipped = b.skipped;
        b.skipped = 0;
        return true;
    }

    uint64_t count(uint16_t code) const { return b_[pod_event_index(code)].count; }

    // `,"podEv":{"fault":2,...}` for the link's periodic counters line; "" while nothing was received.
    std::string counts_json() const {
        std::string o;
        for (int i = 0; i < kPodEventCodes; i++) {
            if (!b_[i].count) continue;
            char item[48];
            snprintf(item, sizeof item, "%s\"%s\":%llu", o.empty() ? "" : ",", pod_event_name(static_cast<uint16_t>(i)),
                     static_cast<unsigned long long>(b_[i].count));
            o += item;
        }
        return o.empty() ? o : ",\"podEv\":{" + o + "}";
    }

 private:
    struct B { bool used = false; int tokens = 0; int64_t t = 0; uint64_t count = 0, skipped = 0; };
    B b_[kPodEventCodes];
};

}  // namespace podlinkd
