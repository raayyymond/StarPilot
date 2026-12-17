// transport.hpp - the four logical endpoints of section 2.1 behind one small message-level interface.
//   RtIn / RtOut   : message-preserving (one whole message = one USB transfer), interrupt (or bulk) endpoints.
//   BulkIn/BulkOut : byte streams (a message may span several transfers); the transport reassembles frames.
// A transport has ONE receiving side: a host-side transport receives RtIn + BulkIn and sends RtOut + BulkOut; a
// pod-side one (UnixTransport::listen) is the mirror image.
//
// Receive model (sections 2.3, 5.2): a producer thread (the libusb event thread, or a socket reader) takes the
// reference clock as the FIRST statement after a transfer / read completes, checks the frames (header + payload
// CRC, resync on garbage) and hands every complete frame with that t_rx to a bounded queue (RxHub). One consumer
// thread calls Transport::recv(). Send: the transport stamps t_tx and seals the header CRC immediately before
// the write is submitted.
//
// Implementations: libusb (transport_usb.hpp, define PL_WITH_LIBUSB), Unix-domain sockets (transport_unix.hpp,
// Linux only, with fault injection).
#ifndef PL_TRANSPORT_HPP
#define PL_TRANSPORT_HPP

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include <atomic>
#include <memory>

#include "clock.hpp"
#include "frame.hpp"
#include "podlink.h"
#include "txq.hpp"

namespace pl {

enum class Ep : uint8_t { RtIn = 0, RtOut = 1, BulkIn = 2, BulkOut = 3 };
constexpr int kNumEp = 4;

// Return codes of recv / send (recv: 1 = a message; send: >= 0 is the byte count).
enum : int64_t { TR_TIMEOUT = 0, TR_DISCONNECTED = -1, TR_ERROR = -2, TR_OVERFLOW = -3 };

// Largest whole message the endpoint carries (section 2.1).
inline size_t ep_max_message(Ep e) {
    switch (e) {
        case Ep::RtOut: return PL_MAX_MSG_RT_OUT;
        case Ep::RtIn: return PL_MAX_MSG_RT_IN;
        case Ep::BulkIn: return PL_MAX_MSG_BULK_IN;
        default: return PL_MAX_MSG_BULK_OUT;
    }
}
inline bool ep_is_rt(Ep e) { return e == Ep::RtIn || e == Ep::RtOut; }
inline bool ep_is_in(Ep e) { return e == Ep::RtIn || e == Ep::BulkIn; }

// One received frame. payload points into the caller's buffer given to recv().
struct RxMsg {
    Ep ep = Ep::RtIn;
    int64_t t_rx_ns = 0;          // reference clock, first statement after the completing transfer / read
    int64_t t_rx_boot_ns = -1;    // CLOCK_BOOTTIME read back to back with t_rx_ns; -1 only if the clock call failed
    int64_t t_rx_end_ns = -1;     // the link clock read once more right after the BOOTTIME reading: (t_rx_ns, boot, t_rx_end_ns) is the arrival pair; -1: none
    FrameHdr h;                   // decoded header (msg_type, seq, payload_len, t_tx_ns, ...)
    const uint8_t* payload = nullptr;
    size_t wire_len = 0;          // header + payload + pad, as on the wire
};

// Per-endpoint counters (monotonic since open).
struct EpStats {
    uint64_t msgs = 0, bytes = 0;      // valid frames handed to the queue, and their wire bytes
    uint64_t bad_frames = 0;           // header or payload CRC failures / malformed (RT: whole message lost)
    uint64_t skipped_bytes = 0;        // bulk: bytes discarded while resynchronising
    uint64_t dropped = 0;              // frames dropped because the receive queue was full
    uint64_t errors = 0;               // transfer errors (USB status != completed, socket errors)
};

// Bounded receive queue + frame checking, shared by all transports. Producers: one thread per receiving endpoint
// (calls are serialised per endpoint, may run concurrently across endpoints). Consumer: ONE thread (pop).
// Memory is preallocated; nothing allocates after construction.
class RxHub {
 public:
    // queue_bytes: data ring; rt_reserve: bytes only RT frames may use (bulk is dropped first when the queue fills).
    explicit RxHub(size_t queue_bytes = 8u << 20, size_t rt_reserve = 1u << 20)
        : cap_((queue_bytes + 7) & ~size_t(7)), reserve_(rt_reserve), ring_(new uint8_t[cap_]), slots_(new Slot[kSlots]),
          parser_in_(new FrameParser(PL_MAX_MSG_BULK_IN)), parser_out_(new FrameParser(PL_MAX_MSG_BULK_OUT)) {}

    // ---- producer side ----
    // One whole RT message (data, n bytes). Counted as bad and dropped if it is not exactly one valid frame.
    void on_message(Ep ep, const uint8_t* data, size_t n, int64_t t_rx, int64_t t_rx_boot = -1, int64_t t_rx_end = -1) {
        Frame f;
        if (frame_parse(data, n, &f, ep_max_message(ep)) != Parse::Ok || f.wire_len != n) { bump(st_[idx(ep)].bad, 1); return; }
        push(ep, data, n, t_rx, t_rx_boot, t_rx_end);
    }
    // Bytes of a bulk stream; every frame completed by these bytes is delivered with t_rx.
    void on_stream(Ep ep, const uint8_t* data, size_t n, int64_t t_rx, int64_t t_rx_boot = -1, int64_t t_rx_end = -1) {
        FrameParser& p = ep == Ep::BulkIn ? *parser_in_ : *parser_out_;
        p.feed(data, n, [&](const Frame& f) { push(ep, f.payload - PL_HDR_SIZE, f.wire_len, t_rx, t_rx_boot, t_rx_end); });
        const ParserStats& s = p.stats();
        st_[idx(ep)].bad.store(s.hdr_crc_errors + s.payload_crc_errors, std::memory_order_relaxed);
        st_[idx(ep)].skipped.store(s.skipped_bytes, std::memory_order_relaxed);
    }
    void add_error(Ep ep) { bump(st_[idx(ep)].err, 1); }
    // The link is gone: queued frames can still be read, then pop reports TR_DISCONNECTED.
    void set_disconnected() { MutexLock lk(mu_); gone_ = true; cv_.notify_all(); }
    // Back to a clean, connected state (after a re-open): drops queued frames and parser state.
    void reset_connection() {
        MutexLock lk(mu_);
        gone_ = false; count_ = 0; head_ = 0; w_ = r_ = 0; used_ = 0;
        parser_in_->reset(); parser_out_->reset();
    }
    bool disconnected() const { MutexLock lk(mu_); return gone_; }

    // ---- consumer side ----
    // Wait up to timeout_ms for the oldest frame and copy its wire bytes into buf (cap bytes). Returns 1 with *m
    // filled (m->payload points into buf), 0 on timeout, TR_DISCONNECTED once gone and drained, TR_OVERFLOW if the
    // frame is larger than cap (the frame is discarded).
    int pop(RxMsg* m, uint8_t* buf, size_t cap, int timeout_ms) {
        Slot s;
        {
            MutexLock lk(mu_);
            if (count_ == 0 && !gone_ && timeout_ms > 0) cv_.wait_for(mu_, timeout_ms);
            if (count_ == 0) return gone_ ? static_cast<int>(TR_DISCONNECTED) : 0;
            s = slots_[head_];
        }
        int rc = 1;
        if (s.len > cap) rc = static_cast<int>(TR_OVERFLOW);
        else memcpy(buf, ring_.get() + s.off, s.len);  // outside the lock: the region stays reserved until released
        {
            MutexLock lk(mu_);
            release_head();
        }
        if (rc != 1) return rc;
        m->ep = static_cast<Ep>(s.ep);
        m->t_rx_ns = s.t_rx;
        m->t_rx_boot_ns = s.t_rx_boot;
        m->t_rx_end_ns = s.t_rx_end;
        m->h = hdr_decode(buf);
        m->payload = buf + PL_HDR_SIZE;
        m->wire_len = s.len;
        return 1;
    }

    EpStats stats(Ep ep) const {
        const Counters& c = st_[idx(ep)];
        EpStats s;
        s.msgs = c.msgs.load(); s.bytes = c.bytes.load(); s.bad_frames = c.bad.load(); s.skipped_bytes = c.skipped.load();
        s.dropped = c.dropped.load(); s.errors = c.err.load();
        return s;
    }

 private:
    static constexpr size_t kSlots = 4096;
    struct Slot { uint8_t ep = 0; int64_t t_rx = 0, t_rx_boot = -1, t_rx_end = -1; size_t off = 0, len = 0, need = 0; };
    struct Counters { std::atomic<uint64_t> msgs{0}, bytes{0}, bad{0}, skipped{0}, dropped{0}, err{0}; };
    static size_t idx(Ep e) { return static_cast<size_t>(e); }
    static void bump(std::atomic<uint64_t>& a, uint64_t v) { a.fetch_add(v, std::memory_order_relaxed); }

    void push(Ep ep, const uint8_t* wire, size_t n, int64_t t_rx, int64_t t_rx_boot, int64_t t_rx_end) {
        const size_t need = (n + 7) & ~size_t(7);
        MutexLock lk(mu_);
        const size_t limit = ep_is_rt(ep) ? cap_ : (cap_ > reserve_ ? cap_ - reserve_ : 0);
        size_t off = 0;
        if (count_ == kSlots || used_ + need > limit || !alloc(need, &off)) { bump(st_[idx(ep)].dropped, 1); return; }
        memcpy(ring_.get() + off, wire, n);
        Slot& s = slots_[(head_ + count_) % kSlots];
        s.ep = static_cast<uint8_t>(ep); s.t_rx = t_rx; s.t_rx_boot = t_rx_boot; s.t_rx_end = t_rx_end; s.off = off; s.len = n; s.need = need;
        count_++;
        used_ += need;
        bump(st_[idx(ep)].msgs, 1);
        bump(st_[idx(ep)].bytes, n);
        cv_.notify_all();
    }
    // FIFO byte ring: data lives in [r_, w_) (wrapping; w_ == r_ with count_ > 0 means full).
    bool alloc(size_t n, size_t* off) {
        if (count_ == 0) {
            w_ = r_ = 0;
            if (cap_ < n) return false;
            *off = 0; w_ = n;
            return true;
        }
        if (w_ > r_) {
            if (cap_ - w_ >= n) { *off = w_; w_ += n; return true; }
            if (r_ >= n) { *off = 0; w_ = n; return true; }
            return false;
        }
        if (r_ - w_ >= n) { *off = w_; w_ += n; return true; }
        return false;
    }
    void release_head() {
        used_ -= slots_[head_].need;
        head_ = (head_ + 1) % kSlots;
        count_--;
        if (count_ == 0) { w_ = r_ = 0; used_ = 0; }
        else r_ = slots_[head_].off;
    }

    size_t cap_, reserve_;
    std::unique_ptr<uint8_t[]> ring_;
    std::unique_ptr<Slot[]> slots_;
    std::unique_ptr<FrameParser> parser_in_, parser_out_;
    mutable Mutex mu_;
    CondVar cv_;
    size_t head_ = 0, count_ = 0, w_ = 0, r_ = 0, used_ = 0;
    bool gone_ = false;
    Counters st_[kNumEp];
};

class Transport {
 public:
    virtual ~Transport() = default;
    // Next received frame (any receiving endpoint, arrival order): see RxHub::pop. Single consumer thread.
    virtual int recv(RxMsg* m, uint8_t* buf, size_t cap, int timeout_ms) = 0;
    // Send one complete frame (header + payload + pad) on RtOut / BulkOut (host) or RtIn / BulkIn (pod). The
    // transport stamps t_tx and re-seals the header CRC on its own copy immediately before submitting it (the
    // caller's buffer is not modified); *t_tx_ns, if given, receives the stamp. Waits up to timeout_ms for a free
    // transfer slot. Returns len, or TR_TIMEOUT / TR_DISCONNECTED / TR_ERROR / TR_OVERFLOW.
    virtual int64_t send(Ep ep, const uint8_t* frame, size_t len, int timeout_ms, int64_t* t_tx_ns = nullptr) = 0;
    // True until the peer went away or close() was called.
    virtual bool connected() const = 0;
    // Break the connection; pending and later calls return TR_DISCONNECTED.
    virtual void close() = 0;
    // Per-endpoint counters.
    virtual EpStats stats(Ep ep) const = 0;
};

}  // namespace pl
#endif
