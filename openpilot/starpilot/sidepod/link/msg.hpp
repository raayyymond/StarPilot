// msg.hpp - builders and parsers for every payload of section 3.4, TLVs, and configuration validation (4.2).
// All builders write a payload into a caller buffer and return its size (0 when the buffer is too small);
// all parsers take (pointer, length), never read past length, and return false for a payload that is too short or
// inconsistent. Longer payloads and list records are accepted and the unknown tail ignored (3.2). No allocation,
// no exceptions.
#ifndef PL_MSG_HPP
#define PL_MSG_HPP

#include <math.h>
#include <string.h>

#include "frame.hpp"
#include "podlink.h"

namespace pl {

// ---- helpers ------------------------------------------------------------------------------------------------
// Bounds-checked sequential writer over a caller buffer.
class Writer {
 public:
    Writer(uint8_t* p, size_t cap) : p_(p), cap_(cap) {}
    bool ok() const { return ok_; }
    size_t size() const { return n_; }
    // Reserve n bytes and return a pointer to them (nullptr, and the writer fails, if they do not fit).
    uint8_t* take(size_t n) {
        if (!ok_ || n > cap_ - n_) { ok_ = false; return nullptr; }
        uint8_t* r = p_ + n_;
        n_ += n;
        return r;
    }
    void put(const void* d, size_t n) { if (uint8_t* r = take(n)) { if (n) memcpy(r, d, n); } }
    template <class T> void put_struct(const T& t) { put(&t, sizeof t); }
    void put_zero(size_t n) { if (uint8_t* r = take(n)) memset(r, 0, n); }
    uint8_t* base() const { return p_; }

 private:
    uint8_t* p_;
    size_t cap_, n_ = 0;
    bool ok_ = true;
};

// Copy a fixed-size struct payload (at least sizeof(T) bytes) out of p.
template <class T> inline bool parse_fixed(const uint8_t* p, size_t n, T* out) {
    if (n < sizeof(T)) return false;
    memcpy(out, p, sizeof(T));
    return true;
}
template <class T> inline size_t build_fixed(uint8_t* out, size_t cap, const T& t) {
    if (cap < sizeof t) return 0;
    memcpy(out, &t, sizeof t);
    return sizeof t;
}

// Human-readable message name for tools and logs ("?" if unknown).
inline const char* msg_name(uint16_t t) {
    switch (t) {
        case PL_MSG_HELLO: return "HELLO"; case PL_MSG_ACK: return "ACK"; case PL_MSG_LOG: return "LOG";
        case PL_MSG_SYNC_REQ: return "SYNC_REQ"; case PL_MSG_SYNC_RSP: return "SYNC_RSP";
        case PL_MSG_LOOPBACK_REQ: return "LOOPBACK_REQ"; case PL_MSG_LOOPBACK_RSP: return "LOOPBACK_RSP";
        case PL_MSG_BW_START: return "BW_START"; case PL_MSG_BW_DATA: return "BW_DATA";
        case PL_MSG_BW_REPORT: return "BW_REPORT"; case PL_MSG_EGO_STATE: return "EGO_STATE";
        case PL_MSG_BLOB_BEGIN: return "BLOB_BEGIN"; case PL_MSG_BLOB_CHUNK: return "BLOB_CHUNK";
        case PL_MSG_BLOB_END: return "BLOB_END"; case PL_MSG_BLOB_STATUS: return "BLOB_STATUS";
        case PL_MSG_CONFIG_SET: return "CONFIG_SET"; case PL_MSG_CONFIG_STATE: return "CONFIG_STATE";
        case PL_MSG_COMMAND: return "COMMAND"; case PL_MSG_FRAME_META: return "FRAME_META";
        case PL_MSG_DET: return "DET"; case PL_MSG_LANE: return "LANE"; case PL_MSG_TRACKS: return "TRACKS";
        case PL_MSG_IMU: return "IMU"; case PL_MSG_HEALTH: return "HEALTH"; case PL_MSG_EVENT: return "EVENT";
        case PL_MSG_VIDEO_AU: return "VIDEO_AU"; case PL_MSG_KEYFRAME_REQ: return "KEYFRAME_REQ";
        case PL_MSG_GREY_REQ: return "GREY_REQ"; case PL_MSG_GREY_PIC: return "GREY_PIC";
        case PL_MSG_OUTLINE_CONTEXT: return "OUTLINE_CONTEXT"; case PL_MSG_OUTLINE_STATUS: return "OUTLINE_STATUS";
        case PL_MSG_OUTLINE: return "OUTLINE";
        default: return "?";
    }
}

// ---- TLV ----------------------------------------------------------------------------------------------------
// Iterates {u16 tag; u16 len; value} items of a buffer. bad() is true when an item overruns the buffer.
class TlvIter {
 public:
    TlvIter(const uint8_t* p, size_t n) : p_(p), n_(n) {}
    bool next(uint16_t* tag, const uint8_t** val, uint16_t* len) {
        if (n_ - pos_ == 0) return false;
        if (n_ - pos_ < 4) { bad_ = true; return false; }
        const uint16_t l = rd16(p_ + pos_ + 2);
        if (n_ - pos_ - 4 < l) { bad_ = true; return false; }
        *tag = rd16(p_ + pos_);
        *val = p_ + pos_ + 4;
        *len = l;
        pos_ += 4u + l;
        return true;
    }
    bool bad() const { return bad_; }

 private:
    const uint8_t* p_;
    size_t n_, pos_ = 0;
    bool bad_ = false;
};

inline void tlv_put(Writer& w, uint16_t tag, const void* v, size_t len) {
    if (len > 0xFFFF) { w.take(SIZE_MAX); return; }
    uint8_t* h = w.take(4);
    if (h) { wr16(h, tag); wr16(h + 2, static_cast<uint16_t>(len)); }
    w.put(v, len);
}

// ---- HELLO --------------------------------------------------------------------------------------------------
constexpr size_t kHelloMaxSensors = 4, kHelloMaxModels = 4, kHelloStr = 48;

// HELLO contents. A has_* flag / non-empty string / non-zero count decides whether the TLV is built; the parser
// sets them for TLVs present. Strings are NUL-terminated copies, truncated to fit.
struct HelloInfo {
    uint8_t role = 0, proto_version = PL_PROTO_VERSION;
    uint32_t session_id = 0;
    char name[kHelloStr] = {}, sw[kHelloStr] = {}, serial[kHelloStr] = {};
    bool has_features = false, has_max = false, has_speed = false, has_minor = false, has_hw = false;
    uint32_t features = 0;
    pl_tlv_max_payload max = {};
    uint8_t usb_speed = 0, proto_minor = 0;
    pl_tlv_hw hw = {};
    unsigned n_sensors = 0, n_models = 0;
    pl_tlv_sensor sensors[kHelloMaxSensors] = {};
    pl_tlv_model models[kHelloMaxModels] = {};
    unsigned unknown_tlvs = 0;  // TLVs with an unknown tag, ignored
    // Factory record (POD_FACTORY_CAL.md 3.1): both are absent on a pod that does not know the factory store.
    bool has_factory_state = false;
    pl_tlv_factory_state factory_state = {};
    bool has_factory = false;       // PL_TLV_FACTORY present (built when set; the first 288 bytes of `factory` go out)
    uint16_t factory_len = 0;       // parsed: length of the TLV value (a record is 288), `factory` holds min(len, 288) bytes
    uint8_t factory[PL_FACTORY_RECORD_SIZE] = {};
};

// ---- factory record check (the one implementation: the pod checks what it reads, the comma what it received) -------
// Layout (POD_FACTORY_CAL.md 5): "PFCR", u16 version, u16 size, char serial[24] (NUL padded), ..., u32 crc32 of bytes 0..283 at 284.
enum class FactoryCheck : uint8_t { Ok = 0, Size, Magic, Version, Crc, Serial };
constexpr size_t kFactorySerialOff = 8, kFactorySerialLen = 24, kFactoryCrcOff = 284;
inline const char* factory_check_name(FactoryCheck c) {
    switch (c) {
        case FactoryCheck::Ok: return "ok"; case FactoryCheck::Size: return "size"; case FactoryCheck::Magic: return "magic";
        case FactoryCheck::Version: return "version"; case FactoryCheck::Crc: return "crc"; case FactoryCheck::Serial: return "serial";
    }
    return "?";
}
// n = bytes available (at least 288 for a record); serial = the unit's own serial (NUL terminated): the record is bound to it.
inline FactoryCheck factory_record_check(const uint8_t* p, size_t n, const char* serial) {
    if (!p || n < PL_FACTORY_RECORD_SIZE) return FactoryCheck::Size;
    if (memcmp(p, "PFCR", 4) != 0) return FactoryCheck::Magic;
    uint16_t ver, size;
    memcpy(&ver, p + 4, 2); memcpy(&size, p + 6, 2);
    if (ver != PL_FACTORY_RECORD_VERSION || size != PL_FACTORY_RECORD_SIZE) return FactoryCheck::Version;
    uint32_t crc;
    memcpy(&crc, p + kFactoryCrcOff, 4);
    if (crc != crc32(p, kFactoryCrcOff)) return FactoryCheck::Crc;
    const size_t sl = serial ? strnlen(serial, kFactorySerialLen + 1) : 0;
    if (sl == 0 || sl > kFactorySerialLen) return FactoryCheck::Serial;
    if (memcmp(p + kFactorySerialOff, serial, sl) != 0) return FactoryCheck::Serial;
    for (size_t i = sl; i < kFactorySerialLen; i++)
        if (p[kFactorySerialOff + i] != 0) return FactoryCheck::Serial;
    return FactoryCheck::Ok;
}

// Build a HELLO payload (8-byte header + TLVs in tag order).
inline size_t build_hello(uint8_t* out, size_t cap, const HelloInfo& h) {
    Writer w(out, cap);
    pl_hello hd = {};
    hd.struct_version = 1;
    hd.role = h.role;
    hd.proto_version = h.proto_version;
    hd.session_id = h.session_id;
    w.put_struct(hd);
    if (h.name[0]) tlv_put(w, PL_TLV_NAME, h.name, strnlen(h.name, kHelloStr));
    if (h.sw[0]) tlv_put(w, PL_TLV_SW_VERSION, h.sw, strnlen(h.sw, kHelloStr));
    if (h.has_features) tlv_put(w, PL_TLV_FEATURES, &h.features, 4);
    if (h.has_max) tlv_put(w, PL_TLV_MAX_PAYLOAD, &h.max, sizeof h.max);
    if (h.has_speed) tlv_put(w, PL_TLV_USB_SPEED, &h.usb_speed, 1);
    if (h.has_minor) tlv_put(w, PL_TLV_PROTO_MINOR, &h.proto_minor, 1);
    if (h.serial[0]) tlv_put(w, PL_TLV_SERIAL, h.serial, strnlen(h.serial, kHelloStr));
    if (h.has_hw) tlv_put(w, PL_TLV_HW, &h.hw, sizeof h.hw);
    for (unsigned i = 0; i < h.n_sensors && i < kHelloMaxSensors; i++) tlv_put(w, PL_TLV_SENSOR, &h.sensors[i], sizeof h.sensors[i]);
    for (unsigned i = 0; i < h.n_models && i < kHelloMaxModels; i++) tlv_put(w, PL_TLV_MODEL, &h.models[i], sizeof h.models[i]);
    if (h.has_factory) tlv_put(w, PL_TLV_FACTORY, h.factory, PL_FACTORY_RECORD_SIZE);
    if (h.has_factory_state) tlv_put(w, PL_TLV_FACTORY_STATE, &h.factory_state, sizeof h.factory_state);
    return w.ok() ? w.size() : 0;
}

inline void copy_str(char* dst, size_t cap, const uint8_t* v, size_t n) {
    if (n >= cap) n = cap - 1;
    memcpy(dst, v, n);
    dst[n] = 0;
}

// Parse a HELLO payload. Returns false if the 8-byte header is missing or a TLV overruns.
inline bool parse_hello(const uint8_t* p, size_t n, HelloInfo* h) {
    pl_hello hd;
    if (!parse_fixed(p, n, &hd)) return false;
    *h = HelloInfo();
    h->role = hd.role;
    h->proto_version = hd.proto_version;
    h->session_id = hd.session_id;
    TlvIter it(p + sizeof hd, n - sizeof hd);
    uint16_t tag, len;
    const uint8_t* v;
    while (it.next(&tag, &v, &len)) {
        switch (tag) {
            case PL_TLV_NAME: copy_str(h->name, sizeof h->name, v, len); break;
            case PL_TLV_SW_VERSION: copy_str(h->sw, sizeof h->sw, v, len); break;
            case PL_TLV_SERIAL: copy_str(h->serial, sizeof h->serial, v, len); break;
            case PL_TLV_FEATURES: if (len >= 4) { h->features = rd32(v); h->has_features = true; } break;
            case PL_TLV_MAX_PAYLOAD: if (len >= 8) { h->max = rd_struct<pl_tlv_max_payload>(v); h->has_max = true; } break;
            case PL_TLV_USB_SPEED: if (len >= 1) { h->usb_speed = v[0]; h->has_speed = true; } break;
            case PL_TLV_PROTO_MINOR: if (len >= 1) { h->proto_minor = v[0]; h->has_minor = true; } break;
            case PL_TLV_HW: if (len >= sizeof(pl_tlv_hw)) { h->hw = rd_struct<pl_tlv_hw>(v); h->has_hw = true; } break;
            case PL_TLV_SENSOR:
                if (len >= sizeof(pl_tlv_sensor) && h->n_sensors < kHelloMaxSensors) h->sensors[h->n_sensors++] = rd_struct<pl_tlv_sensor>(v);
                break;
            case PL_TLV_MODEL:
                if (len >= sizeof(pl_tlv_model) && h->n_models < kHelloMaxModels) h->models[h->n_models++] = rd_struct<pl_tlv_model>(v);
                break;
            case PL_TLV_FACTORY:
                h->has_factory = true;
                h->factory_len = static_cast<uint16_t>(len);
                memcpy(h->factory, v, len < PL_FACTORY_RECORD_SIZE ? len : PL_FACTORY_RECORD_SIZE);
                break;
            case PL_TLV_FACTORY_STATE:
                if (len >= sizeof(pl_tlv_factory_state)) { h->factory_state = rd_struct<pl_tlv_factory_state>(v); h->has_factory_state = true; }
                break;
            default: h->unknown_tlvs++; break;
        }
    }
    return !it.bad();
}

// ---- SYNC, ACK, COMMAND, KEYFRAME_REQ -----------------------------------------------------------------------
inline size_t build_sync_req(uint8_t* out, size_t cap, uint32_t token, uint64_t t1_ns) {
    pl_sync_req r = {}; r.token = token; r.t1_ns = t1_ns; return build_fixed(out, cap, r);
}
inline bool parse_sync_req(const uint8_t* p, size_t n, pl_sync_req* r) { return parse_fixed(p, n, r); }
// Answer a request: echo token and t1, add the pod's receive stamp t2.
inline size_t build_sync_rsp(uint8_t* out, size_t cap, const pl_sync_req& rq, uint64_t t2_ns) {
    pl_sync_rsp r = {}; r.token = rq.token; r.t1_ns = rq.t1_ns; r.t2_ns = t2_ns; return build_fixed(out, cap, r);
}
inline bool parse_sync_rsp(const uint8_t* p, size_t n, pl_sync_rsp* r) { return parse_fixed(p, n, r); }

inline size_t build_ack(uint8_t* out, size_t cap, uint16_t acked_type, uint32_t acked_seq, uint16_t status) {
    pl_ack a = {}; a.struct_version = 1; a.acked_type = acked_type; a.acked_seq = acked_seq; a.status = status;
    return build_fixed(out, cap, a);
}
inline bool parse_ack(const uint8_t* p, size_t n, pl_ack* a) { return parse_fixed(p, n, a) && a->struct_version >= 1; }

inline size_t build_command(uint8_t* out, size_t cap, uint8_t cmd, uint32_t arg) {
    pl_command c = {}; c.struct_version = 1; c.cmd = cmd; c.arg = arg; return build_fixed(out, cap, c);
}
inline bool parse_command(const uint8_t* p, size_t n, pl_command* c) { return parse_fixed(p, n, c) && c->struct_version >= 1; }

inline size_t build_keyframe_req(uint8_t* out, size_t cap, uint8_t cam_mask) {
    pl_keyframe_req k = {}; k.cam_mask = cam_mask; return build_fixed(out, cap, k);
}
inline bool parse_keyframe_req(const uint8_t* p, size_t n, pl_keyframe_req* k) { return parse_fixed(p, n, k); }

// ---- FRAME_META, HEALTH -------------------------------------------------------------------------------------
inline size_t build_frame_meta(uint8_t* out, size_t cap, const pl_frame_meta& m) { return build_fixed(out, cap, m); }
inline bool parse_frame_meta(const uint8_t* p, size_t n, pl_frame_meta* m) { return parse_fixed(p, n, m) && m->struct_version >= 1; }
inline size_t build_health(uint8_t* out, size_t cap, const pl_health& h) { return build_fixed(out, cap, h); }
inline bool parse_health(const uint8_t* p, size_t n, pl_health* h) { return parse_fixed(p, n, h) && h->struct_version >= 1; }

// ---- DET ----------------------------------------------------------------------------------------------------
// Builds a DET payload: 32-byte header then records. The header is finalised by finish().
class DetBuilder {
 public:
    DetBuilder(uint8_t* out, size_t cap, uint8_t cam, uint32_t frame_id, uint32_t model_id, uint64_t t_sof, uint64_t t_done,
               uint16_t flags = 0)
        : w_(out, cap) {
        h_.struct_version = 1; h_.cam = cam; h_.record_size = sizeof(pl_det); h_.flags = flags;
        h_.frame_id = frame_id; h_.model_id = model_id; h_.t_sof_ns = t_sof; h_.t_done_ns = t_done;
        w_.put_struct(h_);
    }
    // Append a record; false if the buffer is full or 65535 records were added.
    bool add(const pl_det& d) {
        if (h_.count == 0xFFFF) return false;
        w_.put_struct(d);
        if (!w_.ok()) return false;
        h_.count++;
        return true;
    }
    void set_flags(uint16_t f) { h_.flags = f; }
    // Write the final header; returns the payload size (0 on failure).
    size_t finish() { if (!w_.ok()) return 0; memcpy(w_.base(), &h_, sizeof h_); return w_.size(); }

 private:
    Writer w_;
    pl_list_hdr h_ = {};
};

// Read view of a DET or LANE list payload.
struct ListView {
    pl_list_hdr h = {};
    const uint8_t* body = nullptr;  // after the header
    size_t body_len = 0;
};
inline bool parse_list_hdr(const uint8_t* p, size_t n, ListView* v) {
    if (!parse_fixed(p, n, &v->h) || v->h.struct_version < 1) return false;
    v->body = p + sizeof(pl_list_hdr);
    v->body_len = n - sizeof(pl_list_hdr);
    return true;
}
// DET: records strided by h.record_size; a record shorter than pl_det is zero-extended, a longer one truncated.
inline bool parse_det(const uint8_t* p, size_t n, ListView* v) {
    if (!parse_list_hdr(p, n, v) || v->h.record_size == 0) return false;
    return static_cast<size_t>(v->h.count) * v->h.record_size <= v->body_len;
}
// Copy record i (i < h.count) out of a validated DET view.
inline pl_det det_at(const ListView& v, unsigned i) {
    pl_det d;
    memset(&d, 0, sizeof d);
    const size_t k = v.h.record_size < sizeof d ? v.h.record_size : sizeof d;
    memcpy(&d, v.body + static_cast<size_t>(i) * v.h.record_size, k);
    return d;
}

// ---- LANE ---------------------------------------------------------------------------------------------------
class LaneBuilder {
 public:
    LaneBuilder(uint8_t* out, size_t cap, uint8_t cam, uint32_t frame_id, uint32_t model_id, uint64_t t_sof, uint64_t t_done,
                uint16_t flags = 0)
        : w_(out, cap) {
        h_.struct_version = 1; h_.cam = cam; h_.record_size = sizeof(pl_lane_line); h_.flags = flags;
        h_.frame_id = frame_id; h_.model_id = model_id; h_.t_sof_ns = t_sof; h_.t_done_ns = t_done;
        w_.put_struct(h_);
    }
    // Append one line with n points; false if it does not fit (the builder is then failed).
    bool add_line(uint8_t kind, uint8_t flags, float score, const pl_lane_pt* pts, unsigned n) {
        if (n > 0xFFFF || h_.count == 0xFFFF) return false;
        pl_lane_line l = {};
        l.kind = kind; l.flags = flags; l.n_pts = static_cast<uint16_t>(n); l.score = score;
        w_.put_struct(l);
        w_.put(pts, static_cast<size_t>(n) * sizeof(pl_lane_pt));
        if (!w_.ok()) return false;
        h_.count++;
        return true;
    }
    void set_flags(uint16_t f) { h_.flags = f; }
    size_t finish() { if (!w_.ok()) return 0; memcpy(w_.base(), &h_, sizeof h_); return w_.size(); }

 private:
    Writer w_;
    pl_list_hdr h_ = {};
};

// Iterates the lines of a LANE payload (after parse_list_hdr). Each line header is copied out; points are read
// with lane_pt().
class LaneIter {
 public:
    explicit LaneIter(const ListView& v) : v_(v) {}
    // Next line; false at the end or on a malformed line (bad() tells which).
    bool next(pl_lane_line* l, const uint8_t** pts) {
        if (idx_ >= v_.h.count) return false;
        const size_t hs = v_.h.record_size;  // line_hdr_size
        if (hs < sizeof(pl_lane_line) || v_.body_len - pos_ < hs) { bad_ = true; return false; }
        *l = rd_struct<pl_lane_line>(v_.body + pos_);
        const size_t need = hs + static_cast<size_t>(l->n_pts) * sizeof(pl_lane_pt);
        if (v_.body_len - pos_ < need) { bad_ = true; return false; }
        *pts = v_.body + pos_ + hs;
        pos_ += need;
        idx_++;
        return true;
    }
    bool bad() const { return bad_; }

 private:
    const ListView& v_;
    size_t pos_ = 0;
    unsigned idx_ = 0;
    bool bad_ = false;
};
inline pl_lane_pt lane_pt(const uint8_t* pts, unsigned i) { return rd_struct<pl_lane_pt>(pts + static_cast<size_t>(i) * sizeof(pl_lane_pt)); }

// ---- IMU ----------------------------------------------------------------------------------------------------
class ImuBuilder {
 public:
    ImuBuilder(uint8_t* out, size_t cap, const pl_imu_hdr& base) : w_(out, cap), h_(base) {
        h_.struct_version = 1; h_.record_size = sizeof(pl_imu_rec); h_.count = 0;
        w_.put_struct(h_);
    }
    bool add(const pl_imu_rec& r) {
        if (h_.count == 0xFFFF) return false;
        w_.put_struct(r);
        if (!w_.ok()) return false;
        h_.count++;
        return true;
    }
    size_t finish() { if (!w_.ok()) return 0; memcpy(w_.base(), &h_, sizeof h_); return w_.size(); }

 private:
    Writer w_;
    pl_imu_hdr h_;
};
struct ImuView {
    pl_imu_hdr h = {};
    const uint8_t* rec = nullptr;
};
inline bool parse_imu(const uint8_t* p, size_t n, ImuView* v) {
    if (!parse_fixed(p, n, &v->h) || v->h.struct_version < 1 || v->h.record_size == 0) return false;
    if (static_cast<size_t>(v->h.count) * v->h.record_size > n - sizeof(pl_imu_hdr)) return false;
    v->rec = p + sizeof(pl_imu_hdr);
    return true;
}
inline pl_imu_rec imu_at(const ImuView& v, unsigned i) {
    pl_imu_rec r;
    memset(&r, 0, sizeof r);
    memcpy(&r, v.rec + static_cast<size_t>(i) * v.h.record_size, v.h.record_size < sizeof r ? v.h.record_size : sizeof r);
    return r;
}

// ---- VIDEO_AU -----------------------------------------------------------------------------------------------
// Build the payload header followed by data (one Annex-B access unit). 0 if cap is too small.
inline size_t build_video_au(uint8_t* out, size_t cap, const pl_video_au& h, const void* data, size_t len) {
    if (cap < sizeof h || cap - sizeof h < len) return 0;
    pl_video_au hh = h;
    hh.struct_version = 1;
    memcpy(out, &hh, sizeof hh);
    if (len) memcpy(out + sizeof hh, data, len);
    return sizeof hh + len;
}
struct AuView {
    pl_video_au h = {};
    const uint8_t* data = nullptr;
    size_t len = 0;
};
inline bool parse_video_au(const uint8_t* p, size_t n, AuView* v) {
    if (!parse_fixed(p, n, &v->h) || v->h.struct_version < 1) return false;
    v->data = p + sizeof(pl_video_au);
    v->len = n - sizeof(pl_video_au);
    return true;
}

// ---- the outline learner: EGO_STATE, OUTLINE_CONTEXT, OUTLINE_STATUS, OUTLINE -------------------------------
// Unlike the messages above, these are refused whole unless the length is exact and every check holds (3.2's "ignore
// the tail" does not apply): nothing here is ever partly read. A builder returns 0 for what its parser would refuse.
inline bool pod_offers_outline(const HelloInfo& h) { return h.has_features && (h.features & PL_FEAT_OUTLINE) != 0; }

// n floats from wire bytes (any alignment), all finite
inline bool wire_floats_finite(const void* p, size_t n) {
    for (size_t i = 0; i < n; i++)
        if (!isfinite(rdf32(static_cast<const uint8_t*>(p) + 4 * i))) return false;
    return true;
}
inline bool wire_floats_within(const void* p, size_t n, double lo, double hi) {   // finite too: NaN fails both comparisons
    for (size_t i = 0; i < n; i++) {
        const double v = static_cast<double>(rdf32(static_cast<const uint8_t*>(p) + 4 * i));
        if (!(v >= lo && v <= hi)) return false;
    }
    return true;
}
inline bool outline_size_ok(unsigned v, unsigned max) { return v >= PL_OUTLINE_SIZE_MIN && v <= max && v % PL_OUTLINE_SIZE_STEP == 0; }
inline bool all_zero(const void* p, size_t n) {
    for (size_t i = 0; i < n; i++)
        if (static_cast<const uint8_t*>(p)[i]) return false;
    return true;
}
template <class T> inline bool parse_exact(const uint8_t* p, size_t n, T* out) { return n == sizeof(T) && parse_fixed(p, n, out); }

inline bool ego_state_ok(const pl_ego_state& s) {
    return s.struct_version == PL_OUTLINE_VERSION && !(s.flags & ~PL_EGO_FORWARD) && s.speed_mm_s <= PL_EGO_SPEED_MAX && s.reserved == 0;
}
inline bool parse_ego_state(const uint8_t* p, size_t n, pl_ego_state* s) { return parse_exact(p, n, s) && ego_state_ok(*s); }
inline size_t build_ego_state(uint8_t* out, size_t cap, const pl_ego_state& s) {
    pl_ego_state c = s;
    c.struct_version = PL_OUTLINE_VERSION;
    return ego_state_ok(c) ? build_fixed(out, cap, c) : 0;
}

// cameras is a bit mask, never 0; block i is wire camera i and all zero when its bit is not set
template <class T> inline bool outline_blocks_ok(uint8_t cameras, const T (&cam)[2]) {
    if (cameras == 0 || (cameras & ~PL_OUTLINE_CAM_MASK)) return false;
    for (unsigned i = 0; i < 2; i++)
        if (!(cameras & (1u << i)) && !all_zero(&cam[i], sizeof(T))) return false;
    return true;
}
// the reason that goes with a verdict: none (not judged, accepted), a passing one, or one about the line itself
inline bool outline_why_fits(uint8_t verdict, uint8_t why) {
    if (verdict == PL_VERDICT_REFUSED_NOW) return (why != PL_WHY_NONE && why <= PL_WHY_PASSING_LAST) || why == PL_WHY_OTHER;
    if (verdict == PL_VERDICT_REFUSED) return why >= PL_WHY_LINE_FIRST && why <= PL_WHY_LINE_LAST;
    return why == PL_WHY_NONE;
}
inline bool outline_context_ok(const pl_outline_context& c) {
    if (c.struct_version != PL_OUTLINE_VERSION || (c.flags & ~PL_CONTEXT_LEARN) || c.pad != 0 || c.reserved != 0) return false;
    if (c.side < 1 || c.side > 2) return false;
    if (((c.flags & PL_CONTEXT_LEARN) != 0) != (c.reason == PL_WHY_NONE)) return false;
    if ((c.flags & PL_CONTEXT_LEARN) && c.seat == 0) return false;   // 0 means no seat: nothing to learn under
    pl_outline_context_cam blocks[2];
    memcpy(blocks, c.cam, sizeof blocks);
    if (!outline_blocks_ok(c.cameras, blocks)) return false;
    for (unsigned i = 0; i < 2; i++) {
        if (!(c.cameras & (1u << i))) continue;
        const uint8_t* b = reinterpret_cast<const uint8_t*>(&c.cam[i]);
        static_assert(offsetof(pl_outline_context_cam, width) == 4 * (9 + 3 + 3 + 8), "the floats of a camera come first");
        if (!wire_floats_finite(b, 9 + 3 + 3 + 8)) return false;
        const pl_outline_context_cam& k = c.cam[i];
        if (!outline_size_ok(k.width, PL_OUTLINE_WIDTH_MAX) || !outline_size_ok(k.height, PL_OUTLINE_HEIGHT_MAX)) return false;
        if (k.role > 1 || k.verdict > PL_VERDICT_REFUSED) return false;
        if (!wire_floats_within(b + offsetof(pl_outline_context_cam, rotation), 9, -PL_OUTLINE_ROTATION_MAX, PL_OUTLINE_ROTATION_MAX)) return false;
        if (!wire_floats_within(b + offsetof(pl_outline_context_cam, error_deg), 3, 0.0, 3.5e38)) return false;
        if (k.mount_band > PL_OUTLINE_MOUNT_BAND_MAX) return false;
        const uint8_t* fx_fy = b + offsetof(pl_outline_context_cam, lens);
        if (!(rdf32(fx_fy) > 0.0f) || !(rdf32(fx_fy + 4) > 0.0f)) return false;
        if ((k.verdict == PL_VERDICT_NONE) != (k.line_checksum == 0)) return false;
        if (!outline_why_fits(k.verdict, k.verdict_reason)) return false;
    }
    return true;
}
inline bool parse_outline_context(const uint8_t* p, size_t n, pl_outline_context* c) { return parse_exact(p, n, c) && outline_context_ok(*c); }
inline size_t build_outline_context(uint8_t* out, size_t cap, const pl_outline_context& c) {
    pl_outline_context v = c;
    v.struct_version = PL_OUTLINE_VERSION;
    return outline_context_ok(v) ? build_fixed(out, cap, v) : 0;
}

inline bool outline_status_ok(const pl_outline_status& s) {
    pl_outline_status_cam blocks[2];
    memcpy(blocks, s.cam, sizeof blocks);
    for (const pl_outline_status_cam& k : blocks)
    {
        if (k.state > PL_OUTLINE_STATE_MAX || k.progress > PL_OUTLINE_PROGRESS_MAX) return false;
        const bool learned = k.state == PL_OUTLINE_STATE_LEARNED;
        if (learned != (k.progress == PL_OUTLINE_PROGRESS_MAX) || learned != (k.line_checksum != 0)) return false;
    }
    return s.struct_version == PL_OUTLINE_VERSION && outline_blocks_ok(s.cameras, blocks) && s.storage <= PL_STORE_ERROR &&
           s.session != 0 && s.run != 0;
}
inline bool parse_outline_status(const uint8_t* p, size_t n, pl_outline_status* s) { return parse_exact(p, n, s) && outline_status_ok(*s); }
inline size_t build_outline_status(uint8_t* out, size_t cap, const pl_outline_status& s) {
    pl_outline_status v = s;
    v.struct_version = PL_OUTLINE_VERSION;
    return outline_status_ok(v) ? build_fixed(out, cap, v) : 0;
}

struct OutlineView {
    pl_outline h = {};
    const uint8_t* cols = nullptr;  // h.count x u16
};
inline uint16_t outline_column(const OutlineView& v, unsigned i) { return rd16(v.cols + 2 * static_cast<size_t>(i)); }
// Length exactly header + 2 * count, count = height / 4, every column inside the picture (width / 4), the checksum right.
inline bool parse_outline(const uint8_t* p, size_t n, OutlineView* v) {
    if (!parse_fixed(p, n, &v->h)) return false;
    const pl_outline& h = v->h;
    if (h.struct_version != PL_OUTLINE_VERSION || h.camera > 1 || h.run == 0 || h.pad != 0 || h.pad2 != 0 || h.role > 1 || h.side < 1 || h.side > 2)
        return false;
    if (!outline_size_ok(h.width, PL_OUTLINE_WIDTH_MAX) || !outline_size_ok(h.height, PL_OUTLINE_HEIGHT_MAX) || h.method_version == 0) return false;
    if (h.count != h.height / 4 || n != sizeof(pl_outline) + 2 * static_cast<size_t>(h.count)) return false;
    if (h.seat == 0 || h.checksum == 0) return false;
    if (h.checksum != crc32(p + PL_OUTLINE_CHECKED_FROM, n - PL_OUTLINE_CHECKED_FROM)) return false;
    static_assert(offsetof(pl_outline, half_max) == offsetof(pl_outline, half90) + 4 && offsetof(pl_outline, support) == offsetof(pl_outline, half90) + 8 &&
                  offsetof(pl_outline, share) == offsetof(pl_outline, half90) + 12, "evidence layout");
    if (h.pictures > PL_OUTLINE_EVIDENCE_COUNT_MAX || h.stretches > PL_OUTLINE_EVIDENCE_COUNT_MAX) return false;
    const double value_max = static_cast<double>(PL_OUTLINE_EVIDENCE_VALUE_MAX);
    if (!wire_floats_within(p + offsetof(pl_outline, rotation), 9, -PL_OUTLINE_ROTATION_MAX, PL_OUTLINE_ROTATION_MAX) ||
        !wire_floats_within(p + offsetof(pl_outline, metres), 1, 0.0, value_max) ||
        !wire_floats_within(p + offsetof(pl_outline, half90), 2, 0.0, value_max) ||          // half90, half_max
        !wire_floats_within(p + offsetof(pl_outline, support), 2, 0.0, 1.0))                 // support, share
        return false;
    v->cols = p + sizeof(pl_outline);
    for (unsigned i = 0; i < h.count; i++)
        if (outline_column(*v, i) >= h.width / 4) return false;
    return true;
}
// struct_version, count (= height / 4) and checksum are set here; `columns` holds that many values.
inline size_t build_outline(uint8_t* out, size_t cap, const pl_outline& h, const uint16_t* columns) {
    pl_outline v = h;
    v.struct_version = PL_OUTLINE_VERSION;
    v.count = static_cast<uint16_t>(v.height / 4);
    if (v.height > PL_OUTLINE_HEIGHT_MAX) return 0;
    const size_t n = sizeof v + 2 * static_cast<size_t>(v.count);
    if (cap < n) return 0;
    memcpy(out, &v, sizeof v);
    for (unsigned i = 0; i < v.count; i++) wr16(out + sizeof v + 2 * static_cast<size_t>(i), columns[i]);
    wr32(out + offsetof(pl_outline, checksum), crc32(out + PL_OUTLINE_CHECKED_FROM, n - PL_OUTLINE_CHECKED_FROM));
    OutlineView check;
    return parse_outline(out, n, &check) ? n : 0;
}

// ---- GREY_REQ, GREY_PIC -------------------------------------------------------------------------------------
// The comma asks only a pod that advertises the feature; the pod answers only what it was asked.
inline bool pod_offers_grey(const HelloInfo& h) { return h.has_features && (h.features & PL_FEAT_GREY) != 0; }

inline size_t build_grey_req(uint8_t* out, size_t cap, uint8_t cam, uint32_t request, uint16_t valid_ms) {
    pl_grey_req r = {}; r.struct_version = 1; r.cam = cam; r.request = request; r.valid_ms = valid_ms;
    return build_fixed(out, cap, r);
}
// A longer payload is accepted (tail ignored), like every fixed layout. False for a camera or a validity outside the range.
inline bool parse_grey_req(const uint8_t* p, size_t n, pl_grey_req* r) {
    return parse_fixed(p, n, r) && r->struct_version >= 1 && r->cam < 2 && r->valid_ms >= PL_GREY_VALID_MS_MIN &&
           r->valid_ms <= PL_GREY_VALID_MS_MAX;
}

// The layout rule of GREY_PIC: a picture has exactly width x height (> 0, at most PL_GREY_MAX_PIXEL_BYTES) pixel bytes, any other
// status has no size and no bytes.
inline bool grey_size_ok(const pl_grey_pic& h, size_t len) {
    const uint64_t px = static_cast<uint64_t>(h.width) * h.height;
    if (h.status != PL_GREY_PICTURE) return h.width == 0 && h.height == 0 && len == 0;
    return px > 0 && px <= PL_GREY_MAX_PIXEL_BYTES && len == px;
}
// Header (struct_version and header_bytes set here) followed by the pixels. 0 if the sizes do not agree or cap is too small.
inline size_t build_grey_pic(uint8_t* out, size_t cap, const pl_grey_pic& h, const void* pixels, size_t len) {
    if (!grey_size_ok(h, len) || cap < sizeof h || cap - sizeof h < len) return 0;
    pl_grey_pic hh = h;
    hh.struct_version = 1;
    hh.header_bytes = static_cast<uint16_t>(sizeof hh);
    memcpy(out, &hh, sizeof hh);
    if (len) memcpy(out + sizeof hh, pixels, len);
    return sizeof hh + len;
}
struct GreyView {
    pl_grey_pic h = {};
    const uint8_t* data = nullptr;
    size_t len = 0;
};
// Strict: the header is 48 bytes and the length is exact. What needs the receiver's state (camera, shrink, request, sensor size)
// is the receiver's to check.
inline bool parse_grey_pic(const uint8_t* p, size_t n, GreyView* v) {
    if (!parse_fixed(p, n, &v->h) || v->h.struct_version < 1 || v->h.header_bytes != sizeof(pl_grey_pic)) return false;
    v->data = p + sizeof(pl_grey_pic);
    v->len = n - sizeof(pl_grey_pic);
    return grey_size_ok(v->h, v->len);
}

// ---- EVENT, LOG ---------------------------------------------------------------------------------------------
inline size_t build_event(uint8_t* out, size_t cap, uint16_t code, uint32_t arg, uint64_t t_ns, const char* text) {
    const size_t tl = text ? strlen(text) : 0;
    if (cap < sizeof(pl_event) || cap - sizeof(pl_event) < tl) return 0;
    pl_event e = {}; e.struct_version = 1; e.code = code; e.arg = arg; e.t_ns = t_ns;
    memcpy(out, &e, sizeof e);
    if (tl) memcpy(out + sizeof e, text, tl);
    return sizeof e + tl;
}
struct EventView { pl_event e = {}; const char* text = nullptr; size_t text_len = 0; };
inline bool parse_event(const uint8_t* p, size_t n, EventView* v) {
    if (!parse_fixed(p, n, &v->e) || v->e.struct_version < 1) return false;
    v->text = reinterpret_cast<const char*>(p) + sizeof(pl_event);
    v->text_len = n - sizeof(pl_event);
    return true;
}
inline size_t build_log(uint8_t* out, size_t cap, uint8_t level, const char* text) {
    const size_t tl = text ? strlen(text) : 0;
    if (cap < sizeof(pl_log) || cap - sizeof(pl_log) < tl) return 0;
    pl_log l = {}; l.struct_version = 1; l.level = level;
    memcpy(out, &l, sizeof l);
    if (tl) memcpy(out + sizeof l, text, tl);
    return sizeof l + tl;
}
struct LogView { pl_log l = {}; const char* text = nullptr; size_t text_len = 0; };
inline bool parse_log(const uint8_t* p, size_t n, LogView* v) {
    if (!parse_fixed(p, n, &v->l) || v->l.struct_version < 1) return false;
    v->text = reinterpret_cast<const char*>(p) + sizeof(pl_log);
    v->text_len = n - sizeof(pl_log);
    return true;
}

// ---- tests: BW pattern --------------------------------------------------------------------------------------
// Fill n bytes of the bandwidth-test pattern (v1 definitions: COUNTER byte i = i + seed, LCG x = x*1664525 +
// 1013904223 seeded by the chunk index).
inline void bw_fill(uint8_t pattern, uint32_t seed, uint8_t* dst, size_t n) {
    if (pattern == PL_PAT_ZERO) { memset(dst, 0, n); return; }
    if (pattern == PL_PAT_COUNTER) { for (size_t i = 0; i < n; i++) dst[i] = static_cast<uint8_t>(i + seed); return; }
    uint32_t x = seed;
    for (size_t i = 0; i < n; i++) { x = x * 1664525u + 1013904223u; dst[i] = static_cast<uint8_t>(x); }
}
// True if src holds exactly the pattern.
inline bool bw_check(uint8_t pattern, uint32_t seed, const uint8_t* src, size_t n) {
    if (pattern == PL_PAT_ZERO) { for (size_t i = 0; i < n; i++) if (src[i]) return false; return true; }
    if (pattern == PL_PAT_COUNTER) { for (size_t i = 0; i < n; i++) if (src[i] != static_cast<uint8_t>(i + seed)) return false; return true; }
    uint32_t x = seed;
    for (size_t i = 0; i < n; i++) { x = x * 1664525u + 1013904223u; if (src[i] != static_cast<uint8_t>(x)) return false; }
    return true;
}

// ---- CONFIG: defaults, validation (4.2) ---------------------------------------------------------------------
// Capabilities the pod advertised (HELLO FEATURES + number of SENSOR TLVs); the comma never sends beyond them.
struct Caps {
    uint32_t features = PL_FEAT_DET | PL_FEAT_LANE | PL_FEAT_H264 | PL_FEAT_H265 | PL_FEAT_IMU | PL_FEAT_STANDBY;
    uint8_t num_cams = 2;
};

// The table defaults of section 3.4 (mode STANDBY, no streams, side 0).
inline pl_config config_default() {
    pl_config c;
    memset(&c, 0, sizeof c);
    c.struct_version = 1; c.size = sizeof c; c.mode = PL_MODE_STANDBY; c.streams = 0; c.ml_cam_mask = 3;
    c.ml_every = 1; c.cam_fps = 20; c.video_codec = PL_CODEC_H265; c.video_rc = 1; c.det_dedup = 1;
    c.video_kbps[0] = c.video_kbps[1] = 4000; c.video_gop = 20; c.lane_max_pts = 1024; c.det_conf = 0.10f;
    c.det_max = 64; c.imu_gyro_fs = 2; c.imu_accel_fs = 2; c.flicker = 0; c.imu_odr_hz = 240; c.imu_batch_ms = 20;
    c.exposure_max_us = 0; c.host_timeout_ms = 2000; c.side = 0;
    return c;
}

// Result of validating a CONFIG_SET: status (PL_ST_OK, PL_ST_BAD_ARG or PL_ST_UNSUPPORTED) and, if not OK, the
// offset of the first rejected field. The whole message is rejected; nothing is clamped.
struct CfgCheck {
    uint16_t status = PL_ST_OK;
    uint16_t bad_offset = 0;
    bool ok() const { return status == PL_ST_OK; }
};

// Validate c against every range of section 3.4 and the capabilities. Fields are checked in offset order and the
// first failure is reported. config_seq must be strictly greater than last_seq when have_last. LANE needs side != 0.
inline CfgCheck config_validate(const pl_config& c, const Caps& caps, uint32_t last_seq, bool have_last) {
    auto bad = [](unsigned off) { CfgCheck r; r.status = PL_ST_BAD_ARG; r.bad_offset = static_cast<uint16_t>(off); return r; };
    auto unsup = [](unsigned off) { CfgCheck r; r.status = PL_ST_UNSUPPORTED; r.bad_offset = static_cast<uint16_t>(off); return r; };
    const unsigned ncam = caps.num_cams > 8 ? 8 : caps.num_cams;
    if (c.struct_version != 1) return bad(0);
    if (c.size != sizeof(pl_config)) return bad(2);
    if (have_last && static_cast<int32_t>(c.config_seq - last_seq) <= 0) return bad(4);
    if (c.mode > PL_MODE_ACTIVE) return bad(8);
    {   // streams: bits 0-4 and 6 exist; 5 and 7 are reserved
        const unsigned s = c.streams;
        if (s & 0xA0u) return bad(9);
        if (s & PL_STREAM_TRACKS) return unsup(9);
        if (((s & PL_STREAM_VIDEO0) && ncam < 1) || ((s & PL_STREAM_VIDEO1) && ncam < 2)) return unsup(9);
        if ((s & PL_STREAM_DET) && !(caps.features & PL_FEAT_DET)) return unsup(9);
        if ((s & PL_STREAM_LANE) && !(caps.features & PL_FEAT_LANE)) return unsup(9);
        if ((s & PL_STREAM_IMU) && !(caps.features & PL_FEAT_IMU)) return unsup(9);
    }
    if (c.ml_cam_mask & ~((1u << ncam) - 1u)) return bad(10);
    if (c.ml_every < PL_CFG_ML_EVERY_MIN || c.ml_every > PL_CFG_ML_EVERY_MAX) return bad(11);
    if (c.cam_fps < PL_CFG_FPS_MIN || c.cam_fps > PL_CFG_FPS_MAX) return bad(12);
    if (c.video_codec != PL_CODEC_H264 && c.video_codec != PL_CODEC_H265) return bad(13);
    if (c.video_codec == PL_CODEC_H264 && !(caps.features & PL_FEAT_H264)) return unsup(13);
    if (c.video_codec == PL_CODEC_H265 && !(caps.features & PL_FEAT_H265)) return unsup(13);
    if (c.video_rc > 1) return bad(14);
    if (c.det_dedup > 1) return bad(15);
    for (unsigned i = 0; i < 2; i++) {
        const uint32_t k = c.video_kbps[i];
        if (k < PL_CFG_KBPS_MIN || k > PL_CFG_KBPS_MAX) return bad(16 + 4 * i);
    }
    if (c.video_gop < PL_CFG_GOP_MIN || c.video_gop > PL_CFG_GOP_MAX) return bad(24);
    if (c.lane_max_pts < PL_CFG_LANE_PTS_MIN || c.lane_max_pts > PL_CFG_LANE_PTS_MAX) return bad(26);
    if (!(c.det_conf >= PL_CFG_DET_CONF_MIN && c.det_conf <= PL_CFG_DET_CONF_MAX)) return bad(28);  // also rejects NaN
    if (c.det_max < PL_CFG_DET_MAX_MIN || c.det_max > PL_CFG_DET_MAX_MAX) return bad(32);
    if (c.imu_gyro_fs > PL_CFG_GYRO_FS_MAX) return bad(33);
    if (c.imu_accel_fs > PL_CFG_ACCEL_FS_MAX) return bad(34);
    if (c.flicker > PL_CFG_FLICKER_MAX) return bad(35);
    {
        static const uint16_t odr[] = {15, 30, 60, 120, 240, 480, 960};
        bool found = false;
        for (uint16_t o : odr) found = found || (o == c.imu_odr_hz);
        if (!found) return bad(36);
    }
    if (c.imu_batch_ms < PL_CFG_IMU_BATCH_MIN || c.imu_batch_ms > PL_CFG_IMU_BATCH_MAX) return bad(38);
    if (c.exposure_max_us != 0 && (c.exposure_max_us < PL_CFG_EXPOSURE_MIN || c.exposure_max_us > PL_CFG_EXPOSURE_MAX)) return bad(40);
    if (c.host_timeout_ms < PL_CFG_HOST_TIMEOUT_MIN || c.host_timeout_ms > PL_CFG_HOST_TIMEOUT_MAX) return bad(42);
    if (c.side > PL_CFG_SIDE_MAX) return bad(44);
    if ((c.streams & PL_STREAM_LANE) && c.side == 0) return bad(44);  // LANE with side 0 is rejected
    for (unsigned i = 0; i < sizeof c.reserved; i++)
        if (c.reserved[i]) return bad(static_cast<unsigned>(offsetof(pl_config, reserved)) + i);
    return CfgCheck();
}

// Validate a received CONFIG_SET payload: too short -> BAD_ARG at offset 0, otherwise config_validate on the first
// 64 bytes (a longer payload's tail is ignored). *out receives the decoded config when the payload is long enough.
inline CfgCheck config_check_payload(const uint8_t* p, size_t n, const Caps& caps, uint32_t last_seq, bool have_last,
                                     pl_config* out) {
    if (n < sizeof(pl_config)) { CfgCheck r; r.status = PL_ST_BAD_ARG; r.bad_offset = 0; return r; }
    memcpy(out, p, sizeof(pl_config));
    return config_validate(*out, caps, last_seq, have_last);
}

// Build a CONFIG_SET payload (the 64-byte config; struct_version and size are forced).
inline size_t build_config_set(uint8_t* out, size_t cap, const pl_config& c) {
    pl_config cc = c;
    cc.struct_version = 1;
    cc.size = sizeof cc;
    return build_fixed(out, cap, cc);
}
// Build CONFIG_STATE: status + bad_offset of the last request, state, applied_seq, fault bits, effective config.
inline size_t build_config_state(uint8_t* out, size_t cap, uint16_t status, uint16_t bad_offset, uint8_t state,
                                 uint32_t applied_seq, uint32_t fault_bits, const pl_config& effective) {
    pl_config_state s;
    memset(&s, 0, sizeof s);
    s.struct_version = 1; s.status = status; s.bad_offset = bad_offset; s.state = state; s.applied_seq = applied_seq;
    s.fault_bits = fault_bits; s.effective = effective;
    return build_fixed(out, cap, s);
}
inline bool parse_config_state(const uint8_t* p, size_t n, pl_config_state* s) { return parse_fixed(p, n, s) && s->struct_version >= 1; }

// The cameras that run: union of the video bits and, when DET or LANE is on, ml_cam_mask (section 3.4).
inline uint8_t cameras_running(const pl_config& c) {
    unsigned m = c.streams & 3u;
    if (c.streams & (PL_STREAM_DET | PL_STREAM_LANE)) m |= c.ml_cam_mask;
    return static_cast<uint8_t>(m);
}
// Effective host-silence timeout: never less than 3 x the SYNC period in force (section 4.3).
inline unsigned effective_host_timeout_ms(const pl_config& c, unsigned sync_period_ms) {
    const unsigned floor3 = 3 * sync_period_ms;
    return c.host_timeout_ms > floor3 ? c.host_timeout_ms : floor3;
}

}  // namespace pl
#endif
