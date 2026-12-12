// frame.hpp - frame encode / parse (section 3.1): header, CRCs, pad rule, streaming parser with resync,
// and the memcpy field accessors every other file uses. No dynamic allocation after FrameParser construction.
#ifndef PL_FRAME_HPP
#define PL_FRAME_HPP

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include <memory>

#include "crc32.hpp"
#include "podlink.h"

namespace pl {

// ---- unaligned little-endian field accessors (host is little-endian, asserted by podlink.h) ----------------
inline uint16_t rd16(const void* p) { uint16_t v; memcpy(&v, p, 2); return v; }
inline uint32_t rd32(const void* p) { uint32_t v; memcpy(&v, p, 4); return v; }
inline uint64_t rd64(const void* p) { uint64_t v; memcpy(&v, p, 8); return v; }
inline float rdf32(const void* p) { float v; memcpy(&v, p, 4); return v; }
inline void wr16(void* p, uint16_t v) { memcpy(p, &v, 2); }
inline void wr32(void* p, uint32_t v) { memcpy(p, &v, 4); }
inline void wr64(void* p, uint64_t v) { memcpy(p, &v, 8); }
inline void wrf32(void* p, float v) { memcpy(p, &v, 4); }

// Copy a packed wire struct out of a byte buffer (needs sizeof(T) bytes).
template <class T> inline T rd_struct(const void* p) { T t; memcpy(&t, p, sizeof t); return t; }
// Copy a packed wire struct into a byte buffer.
template <class T> inline void wr_struct(void* p, const T& t) { memcpy(p, &t, sizeof t); }

// ---- sizes and the pad rule ---------------------------------------------------------------------------------
// 1 when 32 + payload_len is a multiple of 64 (one zero byte follows, PAD1 set), else 0. Guarantees a short
// packet on 64-, 512- and 1024-byte endpoints.
inline size_t pad_bytes(size_t payload_len) { return ((PL_HDR_SIZE + payload_len) % PL_PAD_BASE) == 0 ? 1 : 0; }
// Bytes on the wire for a payload of payload_len bytes (header + payload + pad).
inline size_t wire_size(size_t payload_len) { return PL_HDR_SIZE + payload_len + pad_bytes(payload_len); }

// Decoded header in host form.
struct FrameHdr {
    uint8_t version = 0, flags = 0;
    uint16_t msg_type = 0;
    uint32_t seq = 0, payload_len = 0;
    uint64_t t_tx_ns = 0;
    uint32_t payload_crc = 0, hdr_crc = 0;
};

// A parsed frame; payload points into the caller's (or parser's) buffer and is valid only during the callback.
struct Frame {
    FrameHdr h;
    const uint8_t* payload = nullptr;
    size_t wire_len = 0;  // bytes consumed from the stream (header + payload + pad)
};

// ---- encode -------------------------------------------------------------------------------------------------
// Write the header of a frame at out (t_tx 0, CRCs not yet valid). The caller fills out[32 .. 32+payload_len),
// then calls frame_seal. Returns the wire size. out must hold wire_size(payload_len) bytes.
inline size_t frame_init(uint8_t* out, uint16_t msg_type, uint32_t seq, size_t payload_len) {
    const size_t pad = pad_bytes(payload_len);
    wr32(out + 0, PL_MAGIC);
    out[4] = PL_PROTO_VERSION;
    out[5] = static_cast<uint8_t>(static_cast<unsigned>(PL_FLAG_CRC) | (pad ? static_cast<unsigned>(PL_FLAG_PAD1) : 0u));
    wr16(out + 6, msg_type);
    wr32(out + 8, seq);
    wr32(out + 12, static_cast<uint32_t>(payload_len));
    wr64(out + 16, 0);
    wr32(out + 24, 0);
    wr32(out + 28, 0);
    return PL_HDR_SIZE + payload_len + pad;
}

// Recompute the header CRC (bytes 0..27) in place.
inline void frame_fix_hdr_crc(uint8_t* frame) { wr32(frame + 28, crc32(frame, 28)); }

// Finish a frame: payload CRC, pad byte, header CRC (t_tx is still 0 until frame_stamp).
inline void frame_seal(uint8_t* frame) {
    const size_t len = rd32(frame + 12);
    wr32(frame + 24, crc32(frame + PL_HDR_SIZE, len));
    if (frame[5] & PL_FLAG_PAD1) frame[PL_HDR_SIZE + len] = 0;
    frame_fix_hdr_crc(frame);
}

// Stamp t_tx immediately before submitting the transfer; recomputes the header CRC. Cost: one 28-byte CRC.
inline void frame_stamp(uint8_t* frame, uint64_t t_tx_ns) {
    wr64(frame + 16, t_tx_ns);
    frame_fix_hdr_crc(frame);
}

// Encode a complete frame (copying payload). Returns the wire size, or 0 if cap is too small or the payload is
// larger than PL_MAX_PAYLOAD.
inline size_t frame_encode(uint8_t* out, size_t cap, uint16_t msg_type, uint32_t seq, const void* payload,
                           size_t payload_len) {
    if (payload_len > PL_MAX_PAYLOAD || cap < wire_size(payload_len)) return 0;
    const size_t n = frame_init(out, msg_type, seq, payload_len);
    if (payload_len) memcpy(out + PL_HDR_SIZE, payload, payload_len);
    frame_seal(out);
    return n;
}

// ---- parse --------------------------------------------------------------------------------------------------
enum class Parse { Ok, NeedMore, BadHeader, BadPayload, OverBudget };

// Decode the 32-byte header at p (no validation).
inline FrameHdr hdr_decode(const uint8_t* p) {
    FrameHdr h;
    h.version = p[4];
    h.flags = p[5];
    h.msg_type = rd16(p + 6);
    h.seq = rd32(p + 8);
    h.payload_len = rd32(p + 12);
    h.t_tx_ns = rd64(p + 16);
    h.payload_crc = rd32(p + 24);
    h.hdr_crc = rd32(p + 28);
    return h;
}

// Parse exactly one frame at the start of buf (no resynchronisation). BadHeader: magic, header CRC, payload_len
// bound or the v2 CRC flag failed (the caller may skip a byte and rescan); NeedMore: header fine but frame
// incomplete; BadPayload: payload CRC failed; OverBudget: the header is valid and the frame complete but the CRC
// work budget (below) does not cover its payload, so it was not checked. On Ok, *f is filled and f->wire_len is the
// consumed size.
// budget (optional): CRC-work credit in bytes. A payload CRC is only run if payload_len <= *budget, and is then
// charged to it. A forged header costs the sender nothing (its CRC is public), so without a budget a stream of
// forged headers with a large payload_len makes the receiver run a CRC over up to max_payload bytes per header.
inline Parse frame_parse(const uint8_t* buf, size_t len, Frame* f, size_t max_payload = PL_MAX_PAYLOAD, uint64_t* budget = nullptr) {
    if (len < PL_HDR_SIZE) return Parse::NeedMore;
    if (rd32(buf) != PL_MAGIC || rd32(buf + 28) != crc32(buf, 28)) return Parse::BadHeader;
    const FrameHdr h = hdr_decode(buf);
    if (h.payload_len > max_payload) return Parse::BadHeader;
    if (h.version == PL_PROTO_VERSION && !(h.flags & PL_FLAG_CRC)) return Parse::BadHeader;
    const size_t total = PL_HDR_SIZE + h.payload_len + ((h.flags & PL_FLAG_PAD1) ? 1 : 0);
    if (len < total) return Parse::NeedMore;
    f->h = h;   // also on BadPayload / OverBudget, for the caller's accounting
    if (h.flags & PL_FLAG_CRC) {
        if (budget) {
            if (h.payload_len > *budget) return Parse::OverBudget;
            *budget -= h.payload_len;
        }
        if (crc32(buf + PL_HDR_SIZE, h.payload_len) != h.payload_crc) return Parse::BadPayload;
    }
    f->payload = buf + PL_HDR_SIZE;
    f->wire_len = total;
    return Parse::Ok;
}

// Counters of a FrameParser.
struct ParserStats {
    uint64_t frames = 0;              // valid frames delivered
    uint64_t bytes_in = 0;            // bytes fed
    uint64_t hdr_crc_errors = 0;      // magic found but header CRC / bounds failed
    uint64_t payload_crc_errors = 0;  // header valid, payload CRC failed
    uint64_t skipped_bytes = 0;       // bytes discarded while hunting for a header
    uint64_t crc_bytes = 0;           // bytes run through a CRC (headers and payloads): the work done
    uint64_t budget_skips = 0;        // complete frames with a valid header whose payload CRC was not run (budget)
};

// Streaming parser: feed arbitrary chunks of a byte stream; every valid frame is passed to the sink. After any
// corruption it resynchronises on magic + header CRC (+ payload CRC), never trusting a length it could not verify.
//
// Worst-case work per fed byte (hostile input included): the magic hunt is O(1); a header CRC covers 28 bytes and is
// only run where the 4 magic bytes match (once per 4 bytes scanned, plus once per feed call for a frame that is still
// incomplete); payload CRCs are paid from a credit of kCrcCreditPerByte bytes per fed byte (capped), so the payload
// CRC work over the life of the parser is <= kCrcCreditPerByte x bytes_in + the initial credit. A forged header that
// claims a large payload can still make the parser wait for that many bytes before it gives up on the frame (it then
// resynchronises byte by byte inside what it has buffered, which is cheap: see the credit).
class FrameParser {
 public:
    // max_payload bounds the accepted payload_len (and sizes the one buffer allocated here).
    explicit FrameParser(size_t max_payload = 1u << 20)
        : max_payload_(max_payload), cap_(PL_HDR_SIZE + max_payload + 1 + 4096), credit_cap_(2 * static_cast<uint64_t>(max_payload) + 65536),
          credit_(credit_cap_), buf_(new uint8_t[cap_]) {}

    // Consume n bytes; calls sink(const Frame&) per valid frame, in order. Payload pointers are valid in the call.
    template <class Sink> void feed(const uint8_t* data, size_t n, Sink&& sink) {
        st_.bytes_in += n;
        while (n) {
            const size_t room = cap_ - len_;
            const size_t k = n < room ? n : room;
            credit_ += static_cast<uint64_t>(k) * kCrcCreditPerByte;   // earned by these bytes, spendable on them at once
            memcpy(buf_.get() + len_, data, k);
            len_ += k;
            data += k;
            n -= k;
            process(sink);
            if (credit_ > credit_cap_) credit_ = credit_cap_;   // what is not spent does not pile up
        }
    }
    // Drop buffered partial data (after a reconnect or ENABLE).
    void reset() { len_ = 0; credit_ = credit_cap_; }
    static constexpr uint64_t kCrcCreditPerByte = 4;
    const ParserStats& stats() const { return st_; }
    size_t buffered() const { return len_; }

 private:
    template <class Sink> void process(Sink& sink) {
        uint8_t* b = buf_.get();
        size_t pos = 0;
        for (;;) {
            // hunt for the magic's first byte ('P')
            while (pos + 4 <= len_ && rd32(b + pos) != PL_MAGIC) { pos++; st_.skipped_bytes++; }
            if (len_ - pos < PL_HDR_SIZE) {
                // fewer than 4 bytes left may be a partial magic: keep them, they are not counted as skipped
                break;
            }
            Frame f;
            const Parse r = frame_parse(b + pos, len_ - pos, &f, max_payload_, &credit_);
            st_.crc_bytes += PL_HDR_SIZE - 4;   // the header CRC (magic matched)
            if (r == Parse::Ok || r == Parse::BadPayload) st_.crc_bytes += f.h.payload_len;
            if (r == Parse::Ok) {
                st_.frames++;
                sink(static_cast<const Frame&>(f));
                pos += f.wire_len;
            } else if (r == Parse::NeedMore) {
                break;
            } else {
                if (r == Parse::BadHeader) st_.hdr_crc_errors++;
                else if (r == Parse::OverBudget) st_.budget_skips++;
                else st_.payload_crc_errors++;
                pos++;
                st_.skipped_bytes++;
            }
        }
        if (pos) {
            len_ -= pos;
            if (len_) memmove(b, b + pos, len_);
        }
    }

    size_t max_payload_, cap_;
    uint64_t credit_cap_ = 0, credit_ = 0;   // payload-CRC work credit (bytes)
    std::unique_ptr<uint8_t[]> buf_;
    size_t len_ = 0;
    ParserStats st_;
};

// Per-endpoint, per-direction transmit sequence: starts at 0 after each ENABLE.
struct TxSeq {
    uint32_t next = 0;
    uint32_t take() { return next++; }
    void reset() { next = 0; }
};

}  // namespace pl
#endif
