// ImuHold: the IMU messages of the first seconds of a pod session, held until the comma-side IMU clock (pl::ImuClock) can convert them.
//
// Why: the IMU clock needs two 1 s bins of sensor time before it has a fit, so the first batches of a session used to go out with
// timesConverted = false although the link clock was already locked. They carry everything a conversion needs (ticks, the receive
// stamps), so they wait here and are published converted, in order, each with its own receive stamps, as soon as the clock is valid.
//
// Nothing is ever dropped and nothing is reordered: when the oldest held batch is kMaxAgeNs old (checked on every batch and by the service
// timer), or anything else prevents holding (no clock estimate, a clock violation, the session ends, the link goes down), the held messages go
// out at once UNCONVERTED, ahead of the message that caused it, so the existing "times not converted" finding reports a real fault.
//
// Header only and free of podlinkd's other types so that it can be tested alone (tests/test_podlinkd_imuhold.py).
#pragma once
#include <stddef.h>
#include <stdint.h>

#include <deque>
#include <vector>

#include "../link/transport.hpp"

namespace podlinkd {

class ImuHold {
 public:
    // The oldest held batch may be this old: below BootMap::kKeepNs (4 s), so a converted flush never asks the map for a stamp it no longer holds.
    static constexpr int64_t kMaxAgeNs = 3000000000ll;
    static constexpr size_t kMaxCount = 1024;   // memory guard only (a pod sending thousands of batches per second)

    struct Held { pl::RxMsg m; std::vector<uint8_t> payload; uint32_t lost = 0; };
    // What one flush did: n messages went out, `converted` of them converted, the oldest had been held held_ns.
    struct Flush { size_t n = 0, converted = 0; int64_t held_ns = 0; bool convert = false; const char* why = ""; };

    // publish(const pl::RxMsg&, uint32_t lost, bool convert, bool held) -> bool publishes one batch. convert = false forces it out
    // unconverted; true converts when the clock estimate still allows it; held: it waited here (its latency is not a link latency).
    // Returns whether it went out converted.
    //
    // One received batch. valid: the IMU clock is valid after this batch was observed. can_hold: the batch may wait (estimate
    // fine, clock period known, batch fits the conversion buffer). now: the link clock. Returns the flush this call made.
    template <class Pub>
    Flush on_batch(const pl::RxMsg& m, uint32_t lost, bool valid, bool can_hold, int64_t now, Pub&& publish) {
        Flush f;
        if (valid) {
            if (!q_.empty()) f = flush(true, "valid", now, publish);
            publish(m, lost, true, false);
            latched_ = false;
            return f;
        }
        if (can_hold && !latched_) {
            q_.emplace_back();
            Held& h = q_.back();
            h.m = m;
            h.payload.assign(m.payload, m.payload + m.h.payload_len);
            h.m.payload = h.payload.data();
            h.lost = lost;
            if (now - q_.front().m.t_rx_ns >= kMaxAgeNs) f = flush(false, "age", now, publish, true);
            else if (q_.size() >= kMaxCount) f = flush(false, "count", now, publish, true);
            return f;
        }
        if (!q_.empty()) f = flush(false, "no_estimate", now, publish);
        publish(m, lost, false, false);
        return f;
    }

    // The service timer: the oldest held batch is too old (the stream stopped, or the IMU clock never gets its fit).
    template <class Pub>
    Flush flush_if_old(int64_t now, Pub&& publish) {
        if (q_.empty() || now - q_.front().m.t_rx_ns < kMaxAgeNs) return Flush();
        return flush(false, "age", now, publish, true);
    }

    // A new session or a clock violation starts the warm-up again.
    void reset_policy() { latched_ = false; }

    // Everything held goes out now, in order. convert = false for a fault (session end, link down, clock violation).
    template <class Pub>
    Flush flush(bool convert, const char* why, int64_t now, Pub&& publish, bool latch = false) {
        Flush f;
        // latch: the clock did not get its fit in time (age / count). No more holding until it is valid, or a new session / clock violation starts the
        // warm-up again: otherwise every batch would wait kMaxAgeNs and go out unconverted, in a cycle.
        if (latch) latched_ = true;
        f.convert = convert;
        f.why = why;
        if (q_.empty()) return f;
        f.n = q_.size();
        f.held_ns = now - q_.front().m.t_rx_ns;
        while (!q_.empty()) {
            const Held& h = q_.front();
            if (publish(h.m, h.lost, convert, true)) f.converted++;
            q_.pop_front();
        }
        return f;
    }

    size_t size() const { return q_.size(); }
    // Receive time (link clock) of the oldest held batch; INT64_MAX when none.
    int64_t oldest_rx_ns() const { return q_.empty() ? INT64_MAX : q_.front().m.t_rx_ns; }

 private:
    std::deque<Held> q_;
    bool latched_ = false;   // an age / count flush was made: no holding until the clock is valid
};

}  // namespace podlinkd
