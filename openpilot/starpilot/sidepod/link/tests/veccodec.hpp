// veccodec.hpp - JSON <-> wire frame codec for the golden vectors, driven by field tables over the structs of
// podlink.h (offsets come from offsetof, so a layout change breaks the vectors). Test code only.
//
// A vector's JSON: {"msg": "DET", "seq": 5, "t_tx_ns": 123, "payload": { ...fields... }}. The encoder fills
// missing numeric fields with zero; the decoder (canonical form) emits every field plus the derived "msg_type",
// "pad" and, for lists, "count" / "record_size" / "line_hdr_size".
#ifndef PL_VECCODEC_HPP
#define PL_VECCODEC_HPP

#include <stddef.h>

#include <string>
#include <type_traits>
#include <vector>

#include "../frame.hpp"
#include "../msg.hpp"
#include "json.hpp"

namespace plvec {

using pljson::Value;

struct Layout;
struct Fd {
    const char* name;
    uint16_t off;
    char type;  // B u8, H u16, I u32, Q u64, h i16, i i32, f f32, S char[n], X bytes[n] (hex), N nested layout
    uint16_t n;  // element count (arrays) or byte count (S, X)
    const Layout* sub;
};
struct Layout {
    const Fd* f;
    size_t nf;
    size_t size;
};

#define FD(st, fld, t, n) {#fld, static_cast<uint16_t>(offsetof(st, fld)), t, n, nullptr}
#define LAYOUT(name, st, ...)                          \
    static const Fd name##_f[] = {__VA_ARGS__};        \
    static const Layout name = {name##_f, sizeof(name##_f) / sizeof(Fd), sizeof(st)}

LAYOUT(L_hello, pl_hello, FD(pl_hello, struct_version, 'H', 1), FD(pl_hello, role, 'B', 1), FD(pl_hello, proto_version, 'B', 1),
       FD(pl_hello, session_id, 'I', 1));
LAYOUT(L_sync_req, pl_sync_req, FD(pl_sync_req, token, 'I', 1), FD(pl_sync_req, reserved, 'I', 1), FD(pl_sync_req, t1_ns, 'Q', 1));
LAYOUT(L_sync_rsp, pl_sync_rsp, FD(pl_sync_rsp, token, 'I', 1), FD(pl_sync_rsp, reserved, 'I', 1), FD(pl_sync_rsp, t1_ns, 'Q', 1),
       FD(pl_sync_rsp, t2_ns, 'Q', 1));
LAYOUT(L_config, pl_config, FD(pl_config, struct_version, 'H', 1), FD(pl_config, size, 'H', 1), FD(pl_config, config_seq, 'I', 1),
       FD(pl_config, mode, 'B', 1), FD(pl_config, streams, 'B', 1), FD(pl_config, ml_cam_mask, 'B', 1), FD(pl_config, ml_every, 'B', 1),
       FD(pl_config, cam_fps, 'B', 1), FD(pl_config, video_codec, 'B', 1), FD(pl_config, video_rc, 'B', 1), FD(pl_config, det_dedup, 'B', 1),
       FD(pl_config, video_kbps, 'I', 2), FD(pl_config, video_gop, 'H', 1), FD(pl_config, lane_max_pts, 'H', 1),
       FD(pl_config, det_conf, 'f', 1), FD(pl_config, det_max, 'B', 1), FD(pl_config, imu_gyro_fs, 'B', 1), FD(pl_config, imu_accel_fs, 'B', 1),
       FD(pl_config, flicker, 'B', 1), FD(pl_config, imu_odr_hz, 'H', 1), FD(pl_config, imu_batch_ms, 'H', 1),
       FD(pl_config, exposure_max_us, 'H', 1), FD(pl_config, host_timeout_ms, 'H', 1), FD(pl_config, side, 'B', 1),
       FD(pl_config, reserved, 'X', 19));
static const Fd L_config_state_f[] = {
    FD(pl_config_state, struct_version, 'H', 1), FD(pl_config_state, status, 'H', 1), FD(pl_config_state, bad_offset, 'H', 1),
    FD(pl_config_state, state, 'B', 1), FD(pl_config_state, reserved, 'B', 1), FD(pl_config_state, applied_seq, 'I', 1),
    FD(pl_config_state, fault_bits, 'I', 1), {"effective", offsetof(pl_config_state, effective), 'N', 1, &L_config}};
static const Layout L_config_state = {L_config_state_f, sizeof(L_config_state_f) / sizeof(Fd), sizeof(pl_config_state)};
LAYOUT(L_command, pl_command, FD(pl_command, struct_version, 'H', 1), FD(pl_command, cmd, 'B', 1), FD(pl_command, reserved, 'B', 1),
       FD(pl_command, arg, 'I', 1));
LAYOUT(L_ack, pl_ack, FD(pl_ack, struct_version, 'H', 1), FD(pl_ack, acked_type, 'H', 1), FD(pl_ack, acked_seq, 'I', 1),
       FD(pl_ack, status, 'H', 1), FD(pl_ack, reserved, 'H', 1));
LAYOUT(L_keyframe_req, pl_keyframe_req, FD(pl_keyframe_req, cam_mask, 'B', 1), FD(pl_keyframe_req, reserved, 'X', 3));
LAYOUT(L_frame_meta, pl_frame_meta, FD(pl_frame_meta, struct_version, 'H', 1), FD(pl_frame_meta, cam, 'B', 1), FD(pl_frame_meta, flags, 'B', 1),
       FD(pl_frame_meta, frame_id, 'I', 1), FD(pl_frame_meta, t_sof_ns, 'Q', 1), FD(pl_frame_meta, t_isp_ns, 'Q', 1),
       FD(pl_frame_meta, exposure_us, 'I', 1), FD(pl_frame_meta, gain_q8, 'H', 1), FD(pl_frame_meta, reserved0, 'H', 1),
       FD(pl_frame_meta, width, 'H', 1), FD(pl_frame_meta, height, 'H', 1), FD(pl_frame_meta, reserved1, 'I', 1));
LAYOUT(L_list_hdr, pl_list_hdr, FD(pl_list_hdr, struct_version, 'H', 1), FD(pl_list_hdr, cam, 'B', 1), FD(pl_list_hdr, record_size, 'B', 1),
       FD(pl_list_hdr, count, 'H', 1), FD(pl_list_hdr, flags, 'H', 1), FD(pl_list_hdr, frame_id, 'I', 1), FD(pl_list_hdr, model_id, 'I', 1),
       FD(pl_list_hdr, t_sof_ns, 'Q', 1), FD(pl_list_hdr, t_done_ns, 'Q', 1));
LAYOUT(L_det, pl_det, FD(pl_det, score, 'f', 1), FD(pl_det, cls, 'B', 1), FD(pl_det, flags, 'B', 1), FD(pl_det, anchor, 'H', 1),
       FD(pl_det, kp, 'f', 15));
LAYOUT(L_lane_line, pl_lane_line, FD(pl_lane_line, kind, 'B', 1), FD(pl_lane_line, flags, 'B', 1), FD(pl_lane_line, n_pts, 'H', 1),
       FD(pl_lane_line, score, 'f', 1));
LAYOUT(L_imu_hdr, pl_imu_hdr, FD(pl_imu_hdr, struct_version, 'H', 1), FD(pl_imu_hdr, sensor, 'B', 1), FD(pl_imu_hdr, record_size, 'B', 1),
       FD(pl_imu_hdr, count, 'H', 1), FD(pl_imu_hdr, gyro_fs, 'B', 1), FD(pl_imu_hdr, accel_fs, 'B', 1), FD(pl_imu_hdr, batch_seq, 'I', 1),
       FD(pl_imu_hdr, tick_int, 'I', 1), FD(pl_imu_hdr, t_int_ns, 'Q', 1), FD(pl_imu_hdr, tick_period_ps, 'I', 1),
       FD(pl_imu_hdr, fifo_overruns, 'H', 1), FD(pl_imu_hdr, group_delay_us, 'H', 1));
LAYOUT(L_imu_rec, pl_imu_rec, FD(pl_imu_rec, tick, 'I', 1), FD(pl_imu_rec, gyro, 'h', 3), FD(pl_imu_rec, accel, 'h', 3));
LAYOUT(L_video_au, pl_video_au, FD(pl_video_au, struct_version, 'H', 1), FD(pl_video_au, cam, 'B', 1), FD(pl_video_au, codec, 'B', 1),
       FD(pl_video_au, flags, 'H', 1), FD(pl_video_au, reserved0, 'H', 1), FD(pl_video_au, frame_id, 'I', 1), FD(pl_video_au, au_seq, 'I', 1),
       FD(pl_video_au, t_sof_ns, 'Q', 1), FD(pl_video_au, t_enc_ns, 'Q', 1), FD(pl_video_au, width, 'H', 1), FD(pl_video_au, height, 'H', 1),
       FD(pl_video_au, reserved1, 'I', 1));
LAYOUT(L_grey_req, pl_grey_req, FD(pl_grey_req, struct_version, 'H', 1), FD(pl_grey_req, cam, 'B', 1), FD(pl_grey_req, reserved0, 'B', 1),
       FD(pl_grey_req, request, 'I', 1), FD(pl_grey_req, valid_ms, 'H', 1), FD(pl_grey_req, reserved1, 'X', 6));
LAYOUT(L_grey_pic, pl_grey_pic, FD(pl_grey_pic, struct_version, 'H', 1), FD(pl_grey_pic, cam, 'B', 1), FD(pl_grey_pic, status, 'B', 1),
       FD(pl_grey_pic, range, 'B', 1), FD(pl_grey_pic, shrink, 'B', 1), FD(pl_grey_pic, header_bytes, 'H', 1), FD(pl_grey_pic, frame_id, 'I', 1),
       FD(pl_grey_pic, request, 'I', 1), FD(pl_grey_pic, t_sof_ns, 'Q', 1), FD(pl_grey_pic, width, 'H', 1), FD(pl_grey_pic, height, 'H', 1),
       FD(pl_grey_pic, sent, 'I', 1), FD(pl_grey_pic, given_up, 'I', 1), FD(pl_grey_pic, failures, 'I', 1), FD(pl_grey_pic, job_us, 'I', 1),
       FD(pl_grey_pic, reserved0, 'I', 1));
LAYOUT(L_health, pl_health, FD(pl_health, struct_version, 'H', 1), FD(pl_health, state, 'B', 1), FD(pl_health, usb_speed, 'B', 1),
       FD(pl_health, uptime_s, 'I', 1), FD(pl_health, fault_bits, 'I', 1), FD(pl_health, cpu_temp_c10, 'h', 1),
       FD(pl_health, cpu_load_pct, 'B', 1), FD(pl_health, npu_load_pct, 'B', 1), FD(pl_health, mem_available_kb, 'I', 1),
       FD(pl_health, cma_free_kb, 'I', 1), FD(pl_health, cam_fps_c10, 'H', 2), FD(pl_health, isp_gaps, 'I', 2),
       FD(pl_health, ml_replaced, 'I', 4), FD(pl_health, video_kbps_now, 'I', 2), FD(pl_health, video_dropped, 'I', 2),
       FD(pl_health, rt_dropped, 'I', 5), FD(pl_health, rt_queue_peak, 'I', 1), FD(pl_health, video_queue_peak, 'I', 1),
       FD(pl_health, imu_overruns, 'I', 1), FD(pl_health, crc_errors, 'I', 1), FD(pl_health, adjtimex_freq, 'i', 1),
       FD(pl_health, throttle_level, 'B', 1), FD(pl_health, reserved, 'X', 3));
LAYOUT(L_event, pl_event, FD(pl_event, struct_version, 'H', 1), FD(pl_event, code, 'H', 1), FD(pl_event, arg, 'I', 1), FD(pl_event, t_ns, 'Q', 1));
LAYOUT(L_log, pl_log, FD(pl_log, struct_version, 'H', 1), FD(pl_log, level, 'B', 1), FD(pl_log, reserved, 'B', 1));
LAYOUT(L_bw_start, pl_bw_start, FD(pl_bw_start, struct_version, 'H', 1), FD(pl_bw_start, direction, 'B', 1), FD(pl_bw_start, pattern, 'B', 1),
       FD(pl_bw_start, chunk_bytes, 'I', 1), FD(pl_bw_start, chunk_count, 'I', 1), FD(pl_bw_start, flags, 'I', 1));
LAYOUT(L_bw_data, pl_bw_data, FD(pl_bw_data, struct_version, 'H', 1), FD(pl_bw_data, reserved, 'H', 1), FD(pl_bw_data, chunk_index, 'I', 1));
LAYOUT(L_bw_report, pl_bw_report, FD(pl_bw_report, struct_version, 'H', 1), FD(pl_bw_report, direction, 'B', 1), FD(pl_bw_report, reserved, 'B', 1),
       FD(pl_bw_report, chunks_ok, 'I', 1), FD(pl_bw_report, chunks_bad, 'I', 1), FD(pl_bw_report, chunks_missing, 'I', 1),
       FD(pl_bw_report, bytes, 'Q', 1), FD(pl_bw_report, elapsed_ns, 'Q', 1));
LAYOUT(L_blob_begin, pl_blob_begin, FD(pl_blob_begin, struct_version, 'H', 1), FD(pl_blob_begin, flags, 'H', 1),
       FD(pl_blob_begin, total_bytes, 'I', 1), FD(pl_blob_begin, chunk_bytes, 'I', 1), FD(pl_blob_begin, version, 'I', 1),
       FD(pl_blob_begin, sha256, 'X', 32), FD(pl_blob_begin, name, 'S', PL_BLOB_NAME_MAX));
LAYOUT(L_blob_chunk, pl_blob_chunk, FD(pl_blob_chunk, struct_version, 'H', 1), FD(pl_blob_chunk, reserved, 'H', 1), FD(pl_blob_chunk, offset, 'I', 1));
LAYOUT(L_blob_end, pl_blob_end, FD(pl_blob_end, struct_version, 'H', 1), FD(pl_blob_end, reserved, 'H', 1), FD(pl_blob_end, total_bytes, 'I', 1));
LAYOUT(L_blob_status, pl_blob_status, FD(pl_blob_status, struct_version, 'H', 1), FD(pl_blob_status, state, 'B', 1), FD(pl_blob_status, status, 'B', 1),
       FD(pl_blob_status, bytes_received, 'I', 1), FD(pl_blob_status, total_bytes, 'I', 1));
// the outline messages: the tables are made from the field lists of podlink.h
template <class T> constexpr char wire_code() {
    return std::is_same<T, float>::value ? 'f' : sizeof(T) == 1 ? 'B' : sizeof(T) == 2 ? 'H' : sizeof(T) == 4 ? 'I' : 'Q';
}
#define VC_F(t, n) {#n, static_cast<uint16_t>(offsetof(S, n)), wire_code<t>(), 1, nullptr},
#define VC_A(t, n, c) {#n, static_cast<uint16_t>(offsetof(S, n)), wire_code<t>(), c, nullptr},
#define VC_LAYOUT(name, st, list)                                                           \
    namespace name##_ns { using S = st; static const Fd f[] = {list(VC_F, VC_A)}; }         \
    static const Layout name = {name##_ns::f, sizeof(name##_ns::f) / sizeof(Fd), sizeof(st)}
// the same with the two per-camera blocks behind the head
#define VC_LAYOUT_CAMS(name, st, list, sub)                                                 \
    namespace name##_ns { using S = st; static const Fd f[] = {list(VC_F, VC_A){"cam", offsetof(S, cam), 'N', 2, &sub}}; } \
    static const Layout name = {name##_ns::f, sizeof(name##_ns::f) / sizeof(Fd), sizeof(st)}
VC_LAYOUT(L_ego_state, pl_ego_state, PL_EGO_STATE_FIELDS);
VC_LAYOUT(L_context_cam, pl_outline_context_cam, PL_OUTLINE_CONTEXT_CAM_FIELDS);
VC_LAYOUT_CAMS(L_context, pl_outline_context, PL_OUTLINE_CONTEXT_FIELDS, L_context_cam);
VC_LAYOUT(L_status_cam, pl_outline_status_cam, PL_OUTLINE_STATUS_CAM_FIELDS);
VC_LAYOUT_CAMS(L_status, pl_outline_status, PL_OUTLINE_STATUS_FIELDS, L_status_cam);
VC_LAYOUT(L_outline, pl_outline, PL_OUTLINE_FIELDS);

// HELLO TLV values
LAYOUT(L_tlv_features, uint32_t, {"features", 0, 'I', 1, nullptr});
LAYOUT(L_tlv_max, pl_tlv_max_payload, FD(pl_tlv_max_payload, rt, 'I', 1), FD(pl_tlv_max_payload, bulk, 'I', 1));
LAYOUT(L_tlv_speed, uint8_t, {"usb_speed", 0, 'B', 1, nullptr});
LAYOUT(L_tlv_minor, uint8_t, {"proto_minor", 0, 'B', 1, nullptr});
LAYOUT(L_tlv_hw, pl_tlv_hw, FD(pl_tlv_hw, hw_rev, 'B', 1), FD(pl_tlv_hw, reserved, 'X', 3), FD(pl_tlv_hw, boot_count, 'I', 1),
       FD(pl_tlv_hw, app_sha256_head, 'X', 8));
LAYOUT(L_tlv_sensor, pl_tlv_sensor, FD(pl_tlv_sensor, cam, 'B', 1), FD(pl_tlv_sensor, position, 'B', 1), FD(pl_tlv_sensor, width, 'H', 1),
       FD(pl_tlv_sensor, height, 'H', 1), FD(pl_tlv_sensor, fps, 'H', 1), FD(pl_tlv_sensor, line_time_ns, 'I', 1),
       FD(pl_tlv_sensor, sof_to_row0_ns, 'I', 1), FD(pl_tlv_sensor, rows_per_output_row_q8, 'H', 1), FD(pl_tlv_sensor, reserved, 'H', 1),
       FD(pl_tlv_sensor, name, 'S', 16));
LAYOUT(L_tlv_model, pl_tlv_model, FD(pl_tlv_model, kind, 'B', 1), FD(pl_tlv_model, reserved, 'B', 1), FD(pl_tlv_model, in_w, 'H', 1),
       FD(pl_tlv_model, in_h, 'H', 1), FD(pl_tlv_model, sha256_head, 'X', 8), FD(pl_tlv_model, name, 'S', 32));

enum Tail { T_NONE, T_HEX, T_TEXT, T_TLV, T_REC, T_LANE };
struct Desc {
    uint16_t type;
    const char* name;
    const Layout* head;  // nullptr: no fixed head
    Tail tail;
    const Layout* rec;   // records of T_REC
    unsigned cnt_off, rs_off;  // offsets of count (u16) and record_size (u8) in the head, for T_REC / T_LANE
};
static const Desc kDescs[] = {
    {PL_MSG_HELLO, "HELLO", &L_hello, T_TLV, nullptr, 0, 0},
    {PL_MSG_ACK, "ACK", &L_ack, T_NONE, nullptr, 0, 0},
    {PL_MSG_LOG, "LOG", &L_log, T_TEXT, nullptr, 0, 0},
    {PL_MSG_SYNC_REQ, "SYNC_REQ", &L_sync_req, T_NONE, nullptr, 0, 0},
    {PL_MSG_SYNC_RSP, "SYNC_RSP", &L_sync_rsp, T_NONE, nullptr, 0, 0},
    {PL_MSG_LOOPBACK_REQ, "LOOPBACK_REQ", nullptr, T_HEX, nullptr, 0, 0},
    {PL_MSG_LOOPBACK_RSP, "LOOPBACK_RSP", nullptr, T_HEX, nullptr, 0, 0},
    {PL_MSG_BW_START, "BW_START", &L_bw_start, T_NONE, nullptr, 0, 0},
    {PL_MSG_BW_DATA, "BW_DATA", &L_bw_data, T_HEX, nullptr, 0, 0},
    {PL_MSG_BW_REPORT, "BW_REPORT", &L_bw_report, T_NONE, nullptr, 0, 0},
    {PL_MSG_BLOB_BEGIN, "BLOB_BEGIN", &L_blob_begin, T_NONE, nullptr, 0, 0},
    {PL_MSG_BLOB_CHUNK, "BLOB_CHUNK", &L_blob_chunk, T_HEX, nullptr, 0, 0},
    {PL_MSG_BLOB_END, "BLOB_END", &L_blob_end, T_NONE, nullptr, 0, 0},
    {PL_MSG_BLOB_STATUS, "BLOB_STATUS", &L_blob_status, T_TEXT, nullptr, 0, 0},
    {PL_MSG_CONFIG_SET, "CONFIG_SET", &L_config, T_NONE, nullptr, 0, 0},
    {PL_MSG_CONFIG_STATE, "CONFIG_STATE", &L_config_state, T_NONE, nullptr, 0, 0},
    {PL_MSG_COMMAND, "COMMAND", &L_command, T_NONE, nullptr, 0, 0},
    {PL_MSG_FRAME_META, "FRAME_META", &L_frame_meta, T_NONE, nullptr, 0, 0},
    {PL_MSG_DET, "DET", &L_list_hdr, T_REC, &L_det, 4, 3},
    {PL_MSG_LANE, "LANE", &L_list_hdr, T_LANE, nullptr, 4, 3},
    {PL_MSG_IMU, "IMU", &L_imu_hdr, T_REC, &L_imu_rec, 4, 3},
    {PL_MSG_HEALTH, "HEALTH", &L_health, T_NONE, nullptr, 0, 0},
    {PL_MSG_EVENT, "EVENT", &L_event, T_TEXT, nullptr, 0, 0},
    {PL_MSG_VIDEO_AU, "VIDEO_AU", &L_video_au, T_HEX, nullptr, 0, 0},
    {PL_MSG_KEYFRAME_REQ, "KEYFRAME_REQ", &L_keyframe_req, T_NONE, nullptr, 0, 0},
    {PL_MSG_GREY_REQ, "GREY_REQ", &L_grey_req, T_NONE, nullptr, 0, 0},
    {PL_MSG_GREY_PIC, "GREY_PIC", &L_grey_pic, T_HEX, nullptr, 0, 0},
    {PL_MSG_EGO_STATE, "EGO_STATE", &L_ego_state, T_NONE, nullptr, 0, 0},
    {PL_MSG_OUTLINE_CONTEXT, "OUTLINE_CONTEXT", &L_context, T_NONE, nullptr, 0, 0},
    {PL_MSG_OUTLINE_STATUS, "OUTLINE_STATUS", &L_status, T_NONE, nullptr, 0, 0},
    {PL_MSG_OUTLINE, "OUTLINE", &L_outline, T_HEX, nullptr, 0, 0},
};
constexpr size_t kNumDescs = sizeof(kDescs) / sizeof(kDescs[0]);

inline const Desc* desc_by_name(const std::string& n) { for (const auto& d : kDescs) if (n == d.name) return &d; return nullptr; }
inline const Desc* desc_by_type(uint16_t t) { for (const auto& d : kDescs) if (d.type == t) return &d; return nullptr; }

// ---- fields -------------------------------------------------------------------------------------------------
inline size_t elem_size(char t) {
    switch (t) { case 'B': return 1; case 'H': case 'h': return 2; case 'I': case 'i': case 'f': return 4; case 'Q': return 8; default: return 1; }
}

inline std::string to_hex(const uint8_t* p, size_t n) {
    static const char* d = "0123456789abcdef";
    std::string s;
    for (size_t i = 0; i < n; i++) { s.push_back(d[p[i] >> 4]); s.push_back(d[p[i] & 15]); }
    return s;
}
inline bool from_hex(const std::string& s, std::vector<uint8_t>* out) {
    if (s.size() % 2) return false;
    out->clear();
    for (size_t i = 0; i < s.size(); i += 2) {
        auto nib = [](char c) -> int { return c >= '0' && c <= '9' ? c - '0' : c >= 'a' && c <= 'f' ? c - 'a' + 10 : c >= 'A' && c <= 'F' ? c - 'A' + 10 : -1; };
        const int a = nib(s[i]), b = nib(s[i + 1]);
        if (a < 0 || b < 0) return false;
        out->push_back(static_cast<uint8_t>(a * 16 + b));
    }
    return true;
}

// Encode the fields of `obj` into base[0 .. L.size) (which the caller zeroed).
inline bool put_fields(const Layout& L, const Value& obj, uint8_t* base, std::string* err) {
    for (size_t k = 0; k < L.nf; k++) {
        const Fd& f = L.f[k];
        const Value* v = obj.get(f.name);
        if (!v) continue;
        uint8_t* p = base + f.off;
        if (f.type == 'N') {
            if (f.n > 1) {   // an array of structs
                if (v->type != Value::Arr || v->a.size() != f.n) { *err = std::string("bad array ") + f.name; return false; }
                for (unsigned i = 0; i < f.n; i++)
                    if (!put_fields(*f.sub, v->a[i], p + i * f.sub->size, err)) return false;
            } else if (!put_fields(*f.sub, *v, p, err)) {
                return false;
            }
        } else if (f.type == 'S') {
            if (v->type != Value::Str || v->s.size() > f.n) { *err = std::string("bad string ") + f.name; return false; }
            memcpy(p, v->s.data(), v->s.size());
        } else if (f.type == 'X') {
            std::vector<uint8_t> b;
            if (v->type != Value::Str || !from_hex(v->s, &b) || b.size() != f.n) { *err = std::string("bad hex ") + f.name; return false; }
            memcpy(p, b.data(), b.size());
        } else {
            const size_t es = elem_size(f.type);
            for (unsigned i = 0; i < f.n; i++) {
                const Value* e = v;
                if (f.n > 1) {
                    if (v->type != Value::Arr || v->a.size() != f.n) { *err = std::string("bad array ") + f.name; return false; }
                    e = &v->a[i];
                }
                if (e->type != Value::Num) { *err = std::string("number expected ") + f.name; return false; }
                if (f.type == 'f') { const float x = static_cast<float>(e->as_double()); memcpy(p + i * es, &x, 4); }
                else { const uint64_t x = e->as_u64(); memcpy(p + i * es, &x, es); }  // little-endian: low bytes first
            }
        }
    }
    return true;
}

inline Value get_fields(const Layout& L, const uint8_t* base) {
    Value o = Value::object();
    for (size_t k = 0; k < L.nf; k++) {
        const Fd& f = L.f[k];
        const uint8_t* p = base + f.off;
        if (f.type == 'N') {
            if (f.n == 1) { o.set(f.name, get_fields(*f.sub, p)); continue; }
            Value arr = Value::array();
            for (unsigned i = 0; i < f.n; i++) arr.a.push_back(get_fields(*f.sub, p + i * f.sub->size));
            o.set(f.name, arr);
            continue;
        }
        if (f.type == 'S') { o.set(f.name, Value::string(std::string(reinterpret_cast<const char*>(p), strnlen(reinterpret_cast<const char*>(p), f.n)))); continue; }
        if (f.type == 'X') { o.set(f.name, Value::string(to_hex(p, f.n))); continue; }
        const size_t es = elem_size(f.type);
        Value arr = Value::array();
        for (unsigned i = 0; i < f.n; i++) {
            const uint8_t* q = p + i * es;
            Value e;
            switch (f.type) {
                case 'B': e = Value::uinteger(q[0]); break;
                case 'H': e = Value::uinteger(pl::rd16(q)); break;
                case 'I': e = Value::uinteger(pl::rd32(q)); break;
                case 'Q': e = Value::uinteger(pl::rd64(q)); break;
                case 'h': { int16_t x; memcpy(&x, q, 2); e = Value::integer(x); break; }
                case 'i': { int32_t x; memcpy(&x, q, 4); e = Value::integer(x); break; }
                default: e = Value::number(static_cast<double>(pl::rdf32(q))); break;
            }
            arr.a.push_back(e);
        }
        if (f.n == 1) o.set(f.name, arr.a[0]); else o.set(f.name, arr);
    }
    return o;
}

// ---- HELLO TLVs ---------------------------------------------------------------------------------------------
struct TlvKind { uint16_t tag; const char* name; const Layout* val; bool text; };
static const TlvKind kTlvs[] = {
    {PL_TLV_NAME, "NAME", nullptr, true}, {PL_TLV_SW_VERSION, "SW_VERSION", nullptr, true},
    {PL_TLV_FEATURES, "FEATURES", &L_tlv_features, false}, {PL_TLV_MAX_PAYLOAD, "MAX_PAYLOAD", &L_tlv_max, false},
    {PL_TLV_USB_SPEED, "USB_SPEED", &L_tlv_speed, false}, {PL_TLV_PROTO_MINOR, "PROTO_MINOR", &L_tlv_minor, false},
    {PL_TLV_SERIAL, "SERIAL", nullptr, true}, {PL_TLV_HW, "HW", &L_tlv_hw, false}, {PL_TLV_SENSOR, "SENSOR", &L_tlv_sensor, false},
    {PL_TLV_MODEL, "MODEL", &L_tlv_model, false},
};
inline const TlvKind* tlv_kind(uint16_t tag) { for (const auto& k : kTlvs) if (k.tag == tag) return &k; return nullptr; }

// ---- payload encode / decode --------------------------------------------------------------------------------
inline bool encode_payload(const Desc& d, const Value& pl, std::vector<uint8_t>* out, std::string* err) {
    out->assign(d.head ? d.head->size : 0, 0);
    if (d.head && !put_fields(*d.head, pl, out->data(), err)) return false;
    auto append = [&](const void* p, size_t n) { const uint8_t* b = static_cast<const uint8_t*>(p); out->insert(out->end(), b, b + n); };
    switch (d.tail) {
        case T_NONE: break;
        case T_HEX: {
            const Value* v = pl.get("data_hex");
            std::vector<uint8_t> b;
            if (v && (v->type != Value::Str || !from_hex(v->s, &b))) { *err = "bad data_hex"; return false; }
            append(b.data(), b.size());
            break;
        }
        case T_TEXT: { const Value* v = pl.get("text"); if (v) append(v->s.data(), v->s.size()); break; }
        case T_TLV: {
            const Value* v = pl.get("tlvs");
            if (!v) break;
            for (const Value& it : v->a) {
                const Value* tg = it.get("tag");
                if (!tg) { *err = "tlv without tag"; return false; }
                const uint16_t tag = static_cast<uint16_t>(tg->as_u64());
                std::vector<uint8_t> val;
                if (const Value* t = it.get("text")) val.assign(t->s.begin(), t->s.end());
                else if (const Value* h = it.get("hex")) { if (!from_hex(h->s, &val)) { *err = "bad tlv hex"; return false; } }
                else if (const Value* x = it.get("value")) {
                    const TlvKind* k = tlv_kind(tag);
                    if (!k || !k->val) { *err = "tlv value for unknown tag"; return false; }
                    val.assign(k->val->size, 0);
                    if (!put_fields(*k->val, *x, val.data(), err)) return false;
                }
                uint8_t h[4];
                pl::wr16(h, tag);
                pl::wr16(h + 2, static_cast<uint16_t>(val.size()));
                append(h, 4);
                append(val.data(), val.size());
            }
            break;
        }
        case T_REC: {
            const Value* v = pl.get("records");
            const size_t n = v ? v->a.size() : 0;
            if (v) for (const Value& r : v->a) {
                std::vector<uint8_t> rec(d.rec->size, 0);
                if (!put_fields(*d.rec, r, rec.data(), err)) return false;
                append(rec.data(), rec.size());
            }
            pl::wr16(out->data() + d.cnt_off, static_cast<uint16_t>(n));
            (*out)[d.rs_off] = static_cast<uint8_t>(d.rec->size);
            break;
        }
        case T_LANE: {
            const Value* v = pl.get("lines");
            const size_t n = v ? v->a.size() : 0;
            if (v) for (const Value& ln : v->a) {
                const Value* pts = ln.get("points");
                const size_t np = pts ? pts->a.size() / 2 : 0;
                std::vector<uint8_t> hd(L_lane_line.size, 0);
                if (!put_fields(L_lane_line, ln, hd.data(), err)) return false;
                pl::wr16(hd.data() + 2, static_cast<uint16_t>(np));
                append(hd.data(), hd.size());
                for (size_t i = 0; i < np * 2; i++) { uint8_t b[4]; pl::wrf32(b, static_cast<float>(pts->a[i].as_double())); append(b, 4); }
            }
            pl::wr16(out->data() + d.cnt_off, static_cast<uint16_t>(n));
            (*out)[d.rs_off] = static_cast<uint8_t>(L_lane_line.size);
            break;
        }
    }
    return true;
}

inline bool decode_payload(const Desc& d, const uint8_t* p, size_t n, Value* out, std::string* err) {
    *out = Value::object();
    const size_t hs = d.head ? d.head->size : 0;
    if (n < hs) { *err = "payload shorter than head"; return false; }
    if (d.head) *out = get_fields(*d.head, p);
    const uint8_t* t = p + hs;
    const size_t tn = n - hs;
    switch (d.tail) {
        case T_NONE: if (tn) { *err = "unexpected tail"; return false; } break;
        case T_HEX: out->set("data_hex", Value::string(to_hex(t, tn))); break;
        case T_TEXT: out->set("text", Value::string(std::string(reinterpret_cast<const char*>(t), tn))); break;
        case T_TLV: {
            Value arr = Value::array();
            pl::TlvIter it(t, tn);
            uint16_t tag, len;
            const uint8_t* v;
            while (it.next(&tag, &v, &len)) {
                Value o = Value::object();
                o.set("tag", Value::uinteger(tag));
                const TlvKind* k = tlv_kind(tag);
                if (k) o.set("name", Value::string(k->name));
                if (k && k->text) o.set("text", Value::string(std::string(reinterpret_cast<const char*>(v), len)));
                else if (k && k->val && len == k->val->size) o.set("value", get_fields(*k->val, v));
                else o.set("hex", Value::string(to_hex(v, len)));
                arr.a.push_back(o);
            }
            if (it.bad()) { *err = "bad tlv"; return false; }
            out->set("tlvs", arr);
            break;
        }
        case T_REC: {
            const size_t cnt = pl::rd16(p + d.cnt_off), rs = p[d.rs_off];
            if (rs != d.rec->size || tn != cnt * rs) { *err = "record size / count mismatch"; return false; }
            Value arr = Value::array();
            for (size_t i = 0; i < cnt; i++) arr.a.push_back(get_fields(*d.rec, t + i * rs));
            out->set("records", arr);
            break;
        }
        case T_LANE: {
            const size_t cnt = pl::rd16(p + d.cnt_off);
            if (p[d.rs_off] != L_lane_line.size) { *err = "line header size"; return false; }
            Value arr = Value::array();
            size_t pos = 0;
            for (size_t i = 0; i < cnt; i++) {
                if (tn - pos < L_lane_line.size) { *err = "short line"; return false; }
                Value ln = get_fields(L_lane_line, t + pos);
                const size_t np = pl::rd16(t + pos + 2);
                pos += L_lane_line.size;
                if (tn - pos < np * 8) { *err = "short points"; return false; }
                Value pts = Value::array();
                for (size_t k = 0; k < np * 2; k++) pts.a.push_back(Value::number(static_cast<double>(pl::rdf32(t + pos + k * 4))));
                pos += np * 8;
                ln.set("points", pts);
                arr.a.push_back(ln);
            }
            if (pos != tn) { *err = "trailing bytes"; return false; }
            out->set("lines", arr);
            break;
        }
    }
    return true;
}

// ---- whole frame --------------------------------------------------------------------------------------------
// spec -> wire bytes
inline bool encode_frame(const Value& spec, std::vector<uint8_t>* wire, std::string* err) {
    const Value* m = spec.get("msg");
    const Desc* d = m && m->type == Value::Str ? desc_by_name(m->s) : nullptr;
    if (!d) { *err = "unknown msg"; return false; }
    const Value* pl_v = spec.get("payload");
    const Value empty = Value::object();
    std::vector<uint8_t> payload;
    if (!encode_payload(*d, pl_v ? *pl_v : empty, &payload, err)) return false;
    const Value* sq = spec.get("seq");
    const Value* tt = spec.get("t_tx_ns");
    wire->assign(pl::wire_size(payload.size()), 0);
    pl::frame_init(wire->data(), d->type, sq ? static_cast<uint32_t>(sq->as_u64()) : 0, payload.size());
    if (!payload.empty()) memcpy(wire->data() + PL_HDR_SIZE, payload.data(), payload.size());
    pl::frame_seal(wire->data());
    pl::frame_stamp(wire->data(), tt ? tt->as_u64() : 0);
    return true;
}

// wire bytes -> canonical spec
inline bool decode_frame(const uint8_t* p, size_t n, Value* spec, std::string* err) {
    pl::Frame f;
    if (pl::frame_parse(p, n, &f) != pl::Parse::Ok || f.wire_len != n) { *err = "frame does not parse"; return false; }
    const Desc* d = desc_by_type(f.h.msg_type);
    if (!d) { *err = "unknown msg_type"; return false; }
    *spec = Value::object();
    spec->set("msg", Value::string(d->name));
    spec->set("msg_type", Value::uinteger(f.h.msg_type));
    spec->set("seq", Value::uinteger(f.h.seq));
    spec->set("t_tx_ns", Value::uinteger(f.h.t_tx_ns));
    spec->set("pad", Value::uinteger((f.h.flags & PL_FLAG_PAD1) ? 1 : 0));
    Value pl_v;
    if (!decode_payload(*d, f.payload, f.h.payload_len, &pl_v, err)) return false;
    spec->set("payload", pl_v);
    return true;
}

}  // namespace plvec
#endif
