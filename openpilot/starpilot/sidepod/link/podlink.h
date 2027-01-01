/*
 * podlink.h - the pod <-> comma wire protocol, version 2 (docs/POD_LINK_DESIGN.md section 3).
 *
 * The single definition of the protocol: constants, message ids and packed wire structs, usable from C and C++.
 * Little-endian only. Messages sit at arbitrary offsets of a byte stream: read and write fields with memcpy
 * accessors (frame.hpp), never through a cast struct pointer. Every size and field offset is asserted below.
 */
#ifndef PODLINK_H
#define PODLINK_H

#include <stddef.h>
#include <stdint.h>

#if defined(__BYTE_ORDER__) && (__BYTE_ORDER__ != __ORDER_LITTLE_ENDIAN__)
#error "podlink is little-endian only"
#endif

#ifdef __cplusplus
#define PL_STATIC_ASSERT(c, m) static_assert(c, m)
extern "C" {
#else
#define PL_STATIC_ASSERT(c, m) _Static_assert(c, m)
#endif

#define PL_PACKED __attribute__((packed))

/* ---- frame ---------------------------------------------------------------------------------------------- */

#define PL_MAGIC 0x42535550u /* "PUSB" as bytes on the wire */
#define PL_PROTO_VERSION 2
#define PL_PROTO_MINOR 1 /* 1: video_kbps up to 80000, video_gop from 1, BULK_IN messages up to 2 MiB; an older pod takes 40000 / 5 */
#define PL_HDR_SIZE 32
#define PL_PAD_BASE 64 /* pad rule: 32 + payload_len multiple of 64 -> one zero byte, PAD1 set */
#define PL_MAX_PAYLOAD (16u * 1024u * 1024u) /* sanity bound for resynchronisation */

#define PL_USB_VID 0x2207
#define PL_USB_PID 0x0020
#define PL_USB_IFACE_NAME "pppilot side pod"

/* Largest whole message (header + payload + pad) per logical endpoint (section 2.1). */
#define PL_MAX_MSG_RT_OUT 1024u
#define PL_MAX_MSG_RT_IN 16384u
#define PL_MAX_MSG_BULK_IN (2048u * 1024u)
#define PL_MAX_MSG_BULK_OUT (128u * 1024u)
#define PL_RT_PACKET_MAX 1024u /* one packet on RT_IN; up samples for the sync estimator need wire length <= this */

enum pl_frame_flags {
    PL_FLAG_CRC = 1u << 0,  /* payload_crc32 valid (always set in v2) */
    PL_FLAG_PAD1 = 1u << 1, /* one zero pad byte follows the payload */
};

struct pl_hdr {
    uint32_t magic;
    uint8_t version;
    uint8_t flags;
    uint16_t msg_type;
    uint32_t seq;           /* per endpoint and direction, +1 per message, 0 after each ENABLE */
    uint32_t payload_len;   /* bytes after the header, pad excluded */
    uint64_t t_tx_ns;       /* sender clock, stamped immediately before the request is submitted */
    uint32_t payload_crc32; /* CRC-32 (zlib polynomial) of the payload */
    uint32_t hdr_crc32;     /* CRC-32 of bytes 0..27, computed after t_tx_ns is stamped */
} PL_PACKED;
PL_STATIC_ASSERT(sizeof(struct pl_hdr) == 32, "pl_hdr size");
PL_STATIC_ASSERT(offsetof(struct pl_hdr, version) == 4 && offsetof(struct pl_hdr, flags) == 5 &&
                     offsetof(struct pl_hdr, msg_type) == 6 && offsetof(struct pl_hdr, seq) == 8 &&
                     offsetof(struct pl_hdr, payload_len) == 12 && offsetof(struct pl_hdr, t_tx_ns) == 16 &&
                     offsetof(struct pl_hdr, payload_crc32) == 24 && offsetof(struct pl_hdr, hdr_crc32) == 28,
                 "pl_hdr offsets");

/* ---- message ids (table 3.3) ---------------------------------------------------------------------------- */

enum pl_msg {
    PL_MSG_HELLO = 0x0001,
    PL_MSG_ACK = 0x0004,
    PL_MSG_LOG = 0x0005,
    PL_MSG_SYNC_REQ = 0x0008,
    PL_MSG_SYNC_RSP = 0x0009,
    PL_MSG_LOOPBACK_REQ = 0x0010,
    PL_MSG_LOOPBACK_RSP = 0x0011,
    PL_MSG_BW_START = 0x0012,
    PL_MSG_BW_DATA = 0x0013,
    PL_MSG_BW_REPORT = 0x0014,
    PL_MSG_EGO_STATE = 0x0020, /* comma -> pod: speed and road driven (PL_FEAT_OUTLINE) */
    PL_MSG_BLOB_BEGIN = 0x0030,
    PL_MSG_BLOB_CHUNK = 0x0031,
    PL_MSG_BLOB_END = 0x0032,
    PL_MSG_BLOB_STATUS = 0x0033,
    PL_MSG_CONFIG_SET = 0x0100,
    PL_MSG_CONFIG_STATE = 0x0101,
    PL_MSG_COMMAND = 0x0120,
    PL_MSG_OUTLINE_CONTEXT = 0x0121, /* comma -> pod: what the outline learner works under (PL_FEAT_OUTLINE) */
    PL_MSG_FRAME_META = 0x0200,
    PL_MSG_DET = 0x0210,
    PL_MSG_LANE = 0x0211,
    PL_MSG_TRACKS = 0x0212, /* RESERVED, not implemented */
    PL_MSG_OUTLINE_STATUS = 0x0215, /* pod -> comma: the outline learner's state (PL_FEAT_OUTLINE) */
    PL_MSG_OUTLINE = 0x0216,        /* pod -> comma: one camera's learned line (PL_FEAT_OUTLINE) */
    PL_MSG_IMU = 0x0220,
    PL_MSG_HEALTH = 0x0230,
    PL_MSG_EVENT = 0x0231,
    PL_MSG_VIDEO_AU = 0x0300,
    PL_MSG_KEYFRAME_REQ = 0x0301,
    PL_MSG_GREY_REQ = 0x0302, /* comma -> pod, RT_OUT: one small grey picture, please (PL_FEAT_GREY) */
    PL_MSG_GREY_PIC = 0x0303, /* pod -> comma, BULK_IN: the answer; never sent unasked */
    PL_MSG_EXPERIMENTAL_FIRST = 0x7000, /* never in product builds */
    PL_MSG_EXPERIMENTAL_LAST = 0x7FFF,
};

/* ---- status codes (ACK, CONFIG_STATE; v1 values) -------------------------------------------------------- */

enum pl_status {
    PL_ST_OK = 0,
    PL_ST_BAD_CRC = 1,
    PL_ST_BAD_ARG = 2,
    PL_ST_UNSUPPORTED = 3,
    PL_ST_BUSY = 4,
    PL_ST_IO_ERROR = 5,
    PL_ST_VERIFY_FAILED = 6,
    PL_ST_INTERNAL = 7,
};

/* ---- HELLO (frozen) ------------------------------------------------------------------------------------- */

enum pl_role { PL_ROLE_POD = 1, PL_ROLE_COMMA = 2 };

struct pl_hello {
    uint16_t struct_version; /* 1 */
    uint8_t role;
    uint8_t proto_version; /* PL_PROTO_VERSION */
    uint32_t session_id;   /* new only on process start */
    /* followed by TLVs */
} PL_PACKED;
PL_STATIC_ASSERT(sizeof(struct pl_hello) == 8, "pl_hello size");

struct pl_tlv {
    uint16_t tag;
    uint16_t len; /* value bytes following */
} PL_PACKED;
PL_STATIC_ASSERT(sizeof(struct pl_tlv) == 4, "pl_tlv size");

enum pl_tlv_tag {
    PL_TLV_NAME = 0x0001,
    PL_TLV_SW_VERSION = 0x0002,
    PL_TLV_FEATURES = 0x0003, /* u32 */
    PL_TLV_MAX_PAYLOAD = 0x0004, /* u32 rt, u32 bulk */
    PL_TLV_USB_SPEED = 0x0005, /* u8, 3 = high */
    PL_TLV_PROTO_MINOR = 0x0008, /* u8 */
    PL_TLV_SERIAL = 0x0009, /* utf-8 SoC serial */
    PL_TLV_HW = 0x000A,
    PL_TLV_SENSOR = 0x000B, /* one per camera */
    PL_TLV_MODEL = 0x000C,  /* one per model */
    PL_TLV_FACTORY = 0x000D,       /* the 288-byte factory record, verbatim; only when the pod holds a valid copy (POD_FACTORY_CAL.md 3.1) */
    PL_TLV_FACTORY_STATE = 0x000E, /* struct pl_tlv_factory_state; present on every pod that knows the factory store */
};

enum pl_feature {
    PL_FEAT_LOOPBACK = 1u << 0,
    PL_FEAT_BW_TEST = 1u << 1,
    PL_FEAT_BLOB = 1u << 2,
    PL_FEAT_DET = 1u << 3,
    PL_FEAT_LANE = 1u << 4,
    PL_FEAT_H264 = 1u << 5,
    PL_FEAT_H265 = 1u << 6,
    PL_FEAT_IMU = 1u << 9,
    PL_FEAT_INTR_RT = 1u << 10,
    PL_FEAT_STANDBY = 1u << 11,
    PL_FEAT_GREY = 1u << 12, /* answers GREY_REQ; bits 7 and 8 stay unused */
    PL_FEAT_OUTLINE = 1u << 15, /* understands EGO_STATE, OUTLINE_CONTEXT, OUTLINE_STATUS, OUTLINE; bits 13, 14: view monitor */
};

struct pl_tlv_max_payload {
    uint32_t rt;
    uint32_t bulk;
} PL_PACKED;
PL_STATIC_ASSERT(sizeof(struct pl_tlv_max_payload) == 8, "pl_tlv_max_payload size");

struct pl_tlv_hw {
    uint8_t hw_rev;
    uint8_t reserved[3];
    uint32_t boot_count;
    uint8_t app_sha256_head[8];
} PL_PACKED;
PL_STATIC_ASSERT(sizeof(struct pl_tlv_hw) == 16, "pl_tlv_hw size");

struct pl_tlv_sensor {
    uint8_t cam;
    uint8_t position; /* 0 forward, 1 rear */
    uint16_t width;
    uint16_t height;
    uint16_t fps;
    uint32_t line_time_ns;
    uint32_t sof_to_row0_ns;
    uint16_t rows_per_output_row_q8;
    uint16_t reserved;
    char name[16];
} PL_PACKED;
PL_STATIC_ASSERT(sizeof(struct pl_tlv_sensor) == 36, "pl_tlv_sensor size");
PL_STATIC_ASSERT(offsetof(struct pl_tlv_sensor, line_time_ns) == 8 && offsetof(struct pl_tlv_sensor, name) == 20,
                 "pl_tlv_sensor offsets");

struct pl_tlv_model {
    uint8_t kind; /* 0 det, 1 lane */
    uint8_t reserved;
    uint16_t in_w;
    uint16_t in_h;
    uint8_t sha256_head[8];
    char name[32];
} PL_PACKED;
PL_STATIC_ASSERT(sizeof(struct pl_tlv_model) == 46, "pl_tlv_model size");

/* ---- factory record, read side (POD_FACTORY_CAL.md sections 3.1, 5) ------------------------------------- */

#define PL_FACTORY_RECORD_SIZE 288u
#define PL_FACTORY_RECORD_VERSION 1u

enum pl_factory_state { /* pl_tlv_factory_state.state */
    PL_FACTORY_NONE = 0,    /* no record, store empty */
    PL_FACTORY_OPEN = 1,    /* valid record, not sealed */
    PL_FACTORY_SEALED = 2,  /* valid record, sealed (the factory-station package reports it; podd does not yet) */
    PL_FACTORY_CORRUPT = 3, /* store not empty, no valid copy */
};

struct pl_tlv_factory_state {
    uint8_t state;                 /* enum pl_factory_state */
    uint8_t copies;                /* bit0 / bit1 record copy A / B valid, bit2 / bit3 seal copy A / B valid */
    uint16_t record_version;       /* of the record served (0 when none) */
    uint32_t record_crc;           /* the record's own crc32 (0 when none) */
    uint8_t record_sha256_head[8]; /* first 8 bytes of sha256 of the 288 record bytes (zero when none) */
} PL_PACKED;
PL_STATIC_ASSERT(sizeof(struct pl_tlv_factory_state) == 16, "pl_tlv_factory_state size");

/* ---- SYNC ----------------------------------------------------------------------------------------------- */

struct pl_sync_req {
    uint32_t token;
    uint32_t reserved;
    uint64_t t1_ns; /* comma clock = the header's t_tx_ns */
} PL_PACKED;
PL_STATIC_ASSERT(sizeof(struct pl_sync_req) == 16, "pl_sync_req size");

struct pl_sync_rsp {
    uint32_t token;
    uint32_t reserved;
    uint64_t t1_ns; /* echo */
    uint64_t t2_ns; /* pod clock when rt_rx got the request */
} PL_PACKED;
PL_STATIC_ASSERT(sizeof(struct pl_sync_rsp) == 24, "pl_sync_rsp size");
PL_STATIC_ASSERT(offsetof(struct pl_sync_rsp, t2_ns) == 16, "pl_sync_rsp offsets");

/* ---- CONFIG --------------------------------------------------------------------------------------------- */

enum pl_stream_bits {
    PL_STREAM_VIDEO0 = 1u << 0,
    PL_STREAM_VIDEO1 = 1u << 1,
    PL_STREAM_DET = 1u << 2,
    PL_STREAM_LANE = 1u << 3,
    PL_STREAM_IMU = 1u << 4,
    PL_STREAM_TRACKS = 1u << 6, /* reserved, not implemented */
};

enum pl_mode { PL_MODE_STANDBY = 0, PL_MODE_ACTIVE = 1 };
enum pl_codec { PL_CODEC_H264 = 1, PL_CODEC_H265 = 2 };

struct pl_config {
    uint16_t struct_version; /* 1 */
    uint16_t size;           /* 64 */
    uint32_t config_seq;
    uint8_t mode;
    uint8_t streams;
    uint8_t ml_cam_mask;
    uint8_t ml_every;
    uint8_t cam_fps;
    uint8_t video_codec;
    uint8_t video_rc; /* 0 CBR, 1 VBR (cap = video_kbps) */
    uint8_t det_dedup;
    uint32_t video_kbps[2];
    uint16_t video_gop;
    uint16_t lane_max_pts;
    float det_conf;
    uint8_t det_max;
    uint8_t imu_gyro_fs;
    uint8_t imu_accel_fs;
    uint8_t flicker;
    uint16_t imu_odr_hz;
    uint16_t imu_batch_ms;
    uint16_t exposure_max_us;
    uint16_t host_timeout_ms;
    uint8_t side; /* 1 left, 2 right */
    uint8_t reserved[19];
} PL_PACKED;
PL_STATIC_ASSERT(sizeof(struct pl_config) == 64, "pl_config size");
PL_STATIC_ASSERT(offsetof(struct pl_config, config_seq) == 4 && offsetof(struct pl_config, mode) == 8 &&
                     offsetof(struct pl_config, video_kbps) == 16 && offsetof(struct pl_config, video_gop) == 24 &&
                     offsetof(struct pl_config, lane_max_pts) == 26 && offsetof(struct pl_config, det_conf) == 28 &&
                     offsetof(struct pl_config, det_max) == 32 && offsetof(struct pl_config, imu_gyro_fs) == 33 &&
                     offsetof(struct pl_config, flicker) == 35 && offsetof(struct pl_config, imu_odr_hz) == 36 &&
                     offsetof(struct pl_config, imu_batch_ms) == 38 && offsetof(struct pl_config, exposure_max_us) == 40 &&
                     offsetof(struct pl_config, host_timeout_ms) == 42 && offsetof(struct pl_config, side) == 44 &&
                     offsetof(struct pl_config, reserved) == 45,
                 "pl_config offsets");

enum pl_state { PL_STATE_BOOT = 0, PL_STATE_STANDBY, PL_STATE_STARTING, PL_STATE_ACTIVE, PL_STATE_STOPPING,
                PL_STATE_FAULT, PL_STATE_UPDATE };

struct pl_config_state {
    uint16_t struct_version; /* 1 */
    uint16_t status;         /* enum pl_status */
    uint16_t bad_offset;     /* offset of the first rejected field */
    uint8_t state;           /* enum pl_state */
    uint8_t reserved;
    uint32_t applied_seq;
    uint32_t fault_bits;
    struct pl_config effective;
} PL_PACKED;
PL_STATIC_ASSERT(sizeof(struct pl_config_state) == 80, "pl_config_state size");
PL_STATIC_ASSERT(offsetof(struct pl_config_state, applied_seq) == 8 && offsetof(struct pl_config_state, fault_bits) == 12 &&
                     offsetof(struct pl_config_state, effective) == 16,
                 "pl_config_state offsets");

/* config field ranges (section 3.4 / 4.2) */
#define PL_CFG_ML_EVERY_MIN 1
#define PL_CFG_ML_EVERY_MAX 4
#define PL_CFG_FPS_MIN 10
#define PL_CFG_FPS_MAX 30
#define PL_CFG_KBPS_MIN 250u
#define PL_CFG_KBPS_MAX 80000u /* stays below 97000: above that the RV1126B driver silently encodes at about 8 Mbit/s */
#define PL_CFG_GOP_MIN 1 /* 1 = every picture a keyframe */
#define PL_CFG_GOP_MAX 300
#define PL_CFG_LANE_PTS_MIN 64
#define PL_CFG_LANE_PTS_MAX 1024
#define PL_CFG_DET_CONF_MIN 0.05f
#define PL_CFG_DET_CONF_MAX 0.90f
#define PL_CFG_DET_MAX_MIN 1
#define PL_CFG_DET_MAX_MAX 64
#define PL_CFG_GYRO_FS_MAX 4
#define PL_CFG_ACCEL_FS_MAX 3
#define PL_CFG_FLICKER_MAX 2
#define PL_CFG_IMU_BATCH_MIN 5
#define PL_CFG_IMU_BATCH_MAX 100
#define PL_CFG_EXPOSURE_MIN 100
#define PL_CFG_EXPOSURE_MAX 33000
#define PL_CFG_HOST_TIMEOUT_MIN 500
#define PL_CFG_HOST_TIMEOUT_MAX 10000
#define PL_CFG_SIDE_MAX 2

/* ---- COMMAND, ACK, KEYFRAME_REQ ------------------------------------------------------------------------ */

enum pl_cmd { PL_CMD_RESTART_PODD = 1, PL_CMD_REBOOT = 2, PL_CMD_REBOOT_LOADER = 3, PL_CMD_CLEAR_FAULTS = 4 };

struct pl_command {
    uint16_t struct_version; /* 1 */
    uint8_t cmd;
    uint8_t reserved;
    uint32_t arg;
} PL_PACKED;
PL_STATIC_ASSERT(sizeof(struct pl_command) == 8, "pl_command size");

struct pl_ack {
    uint16_t struct_version; /* 1 */
    uint16_t acked_type;
    uint32_t acked_seq;
    uint16_t status;
    uint16_t reserved;
} PL_PACKED;
PL_STATIC_ASSERT(sizeof(struct pl_ack) == 12, "pl_ack size");

struct pl_keyframe_req {
    uint8_t cam_mask;
    uint8_t reserved[3];
} PL_PACKED;
PL_STATIC_ASSERT(sizeof(struct pl_keyframe_req) == 4, "pl_keyframe_req size");

/* ---- FRAME_META ----------------------------------------------------------------------------------------- */

enum pl_meta_flags {
    PL_META_FRAMES_MISSING = 1u << 0,
    PL_META_AE_CONVERGED = 1u << 1,
    PL_META_SOF_ESTIMATED = 1u << 2,
    PL_META_EXPOSURE_ACCURATE = 1u << 3,
};

struct pl_frame_meta {
    uint16_t struct_version; /* 1 */
    uint8_t cam;
    uint8_t flags;
    uint32_t frame_id;
    uint64_t t_sof_ns;
    uint64_t t_isp_ns;
    uint32_t exposure_us;
    uint16_t gain_q8;
    uint16_t reserved0;
    uint16_t width;
    uint16_t height;
    uint32_t reserved1;
} PL_PACKED;
PL_STATIC_ASSERT(sizeof(struct pl_frame_meta) == 40, "pl_frame_meta size");
PL_STATIC_ASSERT(offsetof(struct pl_frame_meta, frame_id) == 4 && offsetof(struct pl_frame_meta, t_sof_ns) == 8 &&
                     offsetof(struct pl_frame_meta, t_isp_ns) == 16 && offsetof(struct pl_frame_meta, exposure_us) == 24 &&
                     offsetof(struct pl_frame_meta, gain_q8) == 28 && offsetof(struct pl_frame_meta, width) == 32,
                 "pl_frame_meta offsets");

/* ---- DET and LANE (list header shared) ------------------------------------------------------------------ */

enum pl_det_flags { PL_DET_TRUNCATED = 1u << 0, PL_DET_DEDUP = 1u << 1 };
enum pl_det_cls { PL_CLS_CAR = 0, PL_CLS_LARGE = 1, PL_CLS_RIDER = 2, PL_CLS_PED = 3, PL_CLS_PARKED_2W = 4 };

/* header of DET and LANE; byte 3 = record_size (DET: 68) or line_hdr_size (LANE: 8) */
struct pl_list_hdr {
    uint16_t struct_version; /* 1 */
    uint8_t cam;
    uint8_t record_size;
    uint16_t count;
    uint16_t flags;
    uint32_t frame_id;
    uint32_t model_id; /* first 4 bytes of the model file's sha256 */
    uint64_t t_sof_ns;
    uint64_t t_done_ns;
} PL_PACKED;
PL_STATIC_ASSERT(sizeof(struct pl_list_hdr) == 32, "pl_list_hdr size");
PL_STATIC_ASSERT(offsetof(struct pl_list_hdr, count) == 4 && offsetof(struct pl_list_hdr, flags) == 6 &&
                     offsetof(struct pl_list_hdr, frame_id) == 8 && offsetof(struct pl_list_hdr, model_id) == 12 &&
                     offsetof(struct pl_list_hdr, t_sof_ns) == 16 && offsetof(struct pl_list_hdr, t_done_ns) == 24,
                 "pl_list_hdr offsets");

struct pl_det {
    float score;
    uint8_t cls;
    uint8_t flags;
    uint16_t anchor;
    float kp[5][3]; /* x, y (sensor pixels), visibility 0-1; 4 footprint corners + centre */
} PL_PACKED;
PL_STATIC_ASSERT(sizeof(struct pl_det) == 68, "pl_det size");
PL_STATIC_ASSERT(offsetof(struct pl_det, kp) == 8, "pl_det offsets");

enum pl_lane_kind { PL_LANE_LANE = 0, PL_LANE_ROAD_EDGE = 1 };

struct pl_lane_line {
    uint8_t kind;
    uint8_t flags;
    uint16_t n_pts;
    float score;
    /* followed by n_pts x pl_lane_pt */
} PL_PACKED;
PL_STATIC_ASSERT(sizeof(struct pl_lane_line) == 8, "pl_lane_line size");

struct pl_lane_pt {
    float x;
    float y;
} PL_PACKED;
PL_STATIC_ASSERT(sizeof(struct pl_lane_pt) == 8, "pl_lane_pt size");

/* ---- IMU ------------------------------------------------------------------------------------------------ */

struct pl_imu_hdr {
    uint16_t struct_version; /* 1 */
    uint8_t sensor;
    uint8_t record_size; /* 16 */
    uint16_t count;
    uint8_t gyro_fs;
    uint8_t accel_fs;
    uint32_t batch_seq;
    uint32_t tick_int;
    uint64_t t_int_ns;
    uint32_t tick_period_ps;
    uint16_t fifo_overruns;
    uint16_t group_delay_us;
} PL_PACKED;
PL_STATIC_ASSERT(sizeof(struct pl_imu_hdr) == 32, "pl_imu_hdr size");
PL_STATIC_ASSERT(offsetof(struct pl_imu_hdr, batch_seq) == 8 && offsetof(struct pl_imu_hdr, tick_int) == 12 &&
                     offsetof(struct pl_imu_hdr, t_int_ns) == 16 && offsetof(struct pl_imu_hdr, tick_period_ps) == 24 &&
                     offsetof(struct pl_imu_hdr, fifo_overruns) == 28 && offsetof(struct pl_imu_hdr, group_delay_us) == 30,
                 "pl_imu_hdr offsets");

struct pl_imu_rec {
    uint32_t tick;
    int16_t gyro[3];
    int16_t accel[3];
} PL_PACKED;
PL_STATIC_ASSERT(sizeof(struct pl_imu_rec) == 16, "pl_imu_rec size");

/* ---- VIDEO_AU ------------------------------------------------------------------------------------------- */

enum pl_au_flags { PL_AU_KEY = 1u << 0, PL_AU_PARAMS = 1u << 1, PL_AU_DROPPED_BEFORE = 1u << 2 };

struct pl_video_au {
    uint16_t struct_version; /* 1 */
    uint8_t cam;
    uint8_t codec;
    uint16_t flags;
    uint16_t reserved0;
    uint32_t frame_id;
    uint32_t au_seq;
    uint64_t t_sof_ns;
    uint64_t t_enc_ns;
    uint16_t width;
    uint16_t height;
    uint32_t reserved1;
    /* followed by one Annex-B access unit */
} PL_PACKED;
PL_STATIC_ASSERT(sizeof(struct pl_video_au) == 40, "pl_video_au size");
PL_STATIC_ASSERT(offsetof(struct pl_video_au, flags) == 4 && offsetof(struct pl_video_au, frame_id) == 8 &&
                     offsetof(struct pl_video_au, au_seq) == 12 && offsetof(struct pl_video_au, t_sof_ns) == 16 &&
                     offsetof(struct pl_video_au, t_enc_ns) == 24 && offsetof(struct pl_video_au, width) == 32,
                 "pl_video_au offsets");

/* ---- HEALTH, EVENT, LOG --------------------------------------------------------------------------------- */

/* ---- GREY_REQ / GREY_PIC (PL_FEAT_GREY) ------------------------------------------------------------------ */

#define PL_GREY_SHRINK 4u                 /* each axis of the sensor picture */
#define PL_GREY_MAX_PIXEL_BYTES 153600u   /* width x height */
#define PL_GREY_VALID_MS_MIN 100u
#define PL_GREY_VALID_MS_MAX 2000u

enum pl_grey_status {
    PL_GREY_PICTURE = 0,      /* width x height bytes follow the header */
    PL_GREY_GIVEN_UP = 1,     /* no suitable moment within valid_ms */
    PL_GREY_NOT_RUNNING = 2,  /* standby, camera or models off, too warm */
    PL_GREY_SWITCHED_OFF = 3, /* after failures, until the pod program restarts */
    PL_GREY_UNSUPPORTED = 4,  /* picture size not supported */
};

/* HEALTH reserved[0] of a pod that knows PL_FEAT_GREY; 0 = not stated (every older pod). The size of pl_health does not change. */
enum pl_grey_health { PL_GREY_HEALTH_NOT_STATED = 0, PL_GREY_HEALTH_READY = 1, PL_GREY_HEALTH_OFF = 2 };

struct pl_grey_req {
    uint16_t struct_version; /* 1 */
    uint8_t cam;
    uint8_t reserved0;
    uint32_t request;        /* the sender's own count, echoed by the answer */
    uint16_t valid_ms;       /* PL_GREY_VALID_MS_MIN..MAX */
    uint8_t reserved1[6];
} PL_PACKED;
PL_STATIC_ASSERT(sizeof(struct pl_grey_req) == 16, "pl_grey_req size");
PL_STATIC_ASSERT(offsetof(struct pl_grey_req, cam) == 2 && offsetof(struct pl_grey_req, request) == 4 &&
                     offsetof(struct pl_grey_req, valid_ms) == 8,
                 "pl_grey_req offsets");

struct pl_grey_pic {
    uint16_t struct_version; /* 1 */
    uint8_t cam;
    uint8_t status;          /* pl_grey_status; only PL_GREY_PICTURE carries pixels, else width = height = 0 */
    uint8_t range;           /* 0 the camera's limited range 16..235, 1 full range */
    uint8_t shrink;          /* PL_GREY_SHRINK */
    uint16_t header_bytes;   /* 48 */
    uint32_t frame_id;
    uint32_t request;        /* the request answered */
    uint64_t t_sof_ns;       /* pod clock, the value of this frame's FRAME_META */
    uint16_t width;
    uint16_t height;
    uint32_t sent;           /* pictures sent since start, this camera */
    uint32_t given_up;       /* requests given up since start, this camera */
    uint32_t failures;       /* scaler failures since start, both cameras */
    uint32_t job_us;         /* job time of this picture */
    uint32_t reserved0;
    /* followed by width x height bytes, no padding between rows */
} PL_PACKED;
PL_STATIC_ASSERT(sizeof(struct pl_grey_pic) == 48, "pl_grey_pic size");
PL_STATIC_ASSERT(offsetof(struct pl_grey_pic, status) == 3 && offsetof(struct pl_grey_pic, header_bytes) == 6 &&
                     offsetof(struct pl_grey_pic, frame_id) == 8 && offsetof(struct pl_grey_pic, t_sof_ns) == 16 &&
                     offsetof(struct pl_grey_pic, width) == 24 && offsetof(struct pl_grey_pic, sent) == 28 &&
                     offsetof(struct pl_grey_pic, job_us) == 40,
                 "pl_grey_pic offsets");

/* ---- the outline learner on the pod (PL_FEAT_OUTLINE) ---------------------------------------------------- */

/* The field layout of the four messages is the lists below and nowhere else: the structs here and the test vector codec
 * are made from them. F(type, name) is a field, A(type, name, count) an array. A changed layout gets a new
 * PL_OUTLINE_VERSION, never a longer message: these payloads are refused unless their length is exact.
 *
 * Meanings:
 *   cameras          BIT MASK of wire cameras (bit 0 = camera 0, bit 1 = camera 1), never 0. cam[i] is ALWAYS wire camera i; a block
 *                    whose bit is not set is all zero (refused otherwise). pl_outline.camera is the same wire number; role is separate.
 *   session, run     never 0 (refused): podd's session number, the learner's run number.
 *   last_pic_age_s   65535 = never (a real age stops at 65535); wanted_unserved_s stops at 65535.
 *   judgement_age_s  0xFFFFFFFF = never.
 *   EGO_STATE        4 per second while the car is started; sent while standing too, with speed 0 and PL_EGO_FORWARD clear (the
 *                    learner counts stops). A value the comma does not hold valid is not sent at all.
 *
 * Fields that must agree (the message is refused otherwise):
 *   STATUS, per camera    state learned, progress 100 and line_checksum not 0 come only together.
 *   CONTEXT, per camera   verdict 0 and line_checksum 0 come only together (every other verdict names a line). verdict_reason is 0 for
 *                         verdict 0 and 1, 1..31 or 255 for verdict 2, 32..63 for verdict 3.
 *   CONTEXT               PL_CONTEXT_LEARN is set exactly when reason is 0. It is for the whole pod: a reason of one camera does not
 *                         clear it while the other camera is fine. A camera without calibration or lens: its bit is not set; with no
 *                         camera left no context is sent (a mask of 0 is refused).
 *   OUTLINE               seat and checksum are not 0 (a learner whose CRC comes out 0 raises pictures by one).
 */
#define PL_OUTLINE_VERSION 1u

#define PL_EGO_STATE_FIELDS(F, A)                                                                                    \
    F(uint16_t, struct_version) F(uint16_t, flags) F(uint32_t, speed_mm_s) F(uint64_t, t_ns) F(uint64_t, road_mm)    \
    F(uint32_t, zero_count) F(uint32_t, reserved)

#define PL_OUTLINE_CONTEXT_FIELDS(F, A) /* followed by cam[2] of PL_OUTLINE_CONTEXT_CAM_FIELDS */                     \
    F(uint16_t, struct_version) F(uint16_t, flags) F(uint8_t, reason) F(uint8_t, side) F(uint8_t, cameras)           \
    F(uint8_t, pad) F(uint64_t, t_ns) F(uint32_t, seat) F(uint32_t, car_checksum) F(uint32_t, redo)                  \
    F(uint32_t, disturbance_count) F(uint32_t, mount_event_count) F(uint32_t, factory_checksum) F(uint32_t, basis)   \
    F(uint32_t, reserved)

#define PL_OUTLINE_CONTEXT_CAM_FIELDS(F, A)                                                                          \
    A(float, rotation, 9) A(float, position_m, 3) A(float, error_deg, 3) A(float, lens, 8) /* fx fy cx cy k1-k4 */   \
    F(uint16_t, width) F(uint16_t, height) F(uint8_t, role) F(uint8_t, mount_band) F(uint8_t, verdict)               \
    F(uint8_t, verdict_reason) F(uint32_t, line_checksum)

#define PL_OUTLINE_STATUS_FIELDS(F, A) /* followed by cam[2] of PL_OUTLINE_STATUS_CAM_FIELDS */                       \
    F(uint16_t, struct_version) F(uint8_t, cameras) F(uint8_t, storage) F(uint32_t, session) F(uint32_t, run)        \
    F(uint32_t, seat) F(uint64_t, t_alive_ns)

#define PL_OUTLINE_STATUS_CAM_FIELDS(F, A)                                                                           \
    F(uint8_t, state) F(uint8_t, progress) F(uint8_t, note) F(uint8_t, attempts) F(uint32_t, pictures)               \
    F(uint16_t, wanted_unserved_s) F(uint16_t, last_pic_age_s) F(uint32_t, judgement_age_s) F(uint32_t, line_checksum)

#define PL_OUTLINE_FIELDS(F, A) /* followed by count x u16 columns */                                                \
    F(uint16_t, struct_version) F(uint8_t, camera) F(uint8_t, pad) F(uint32_t, run) F(uint32_t, checksum)            \
    F(uint8_t, role) F(uint8_t, side) F(uint16_t, method_version) F(uint32_t, seat) F(uint32_t, car_checksum)        \
    F(uint32_t, redo) F(uint32_t, factory_checksum) F(uint32_t, basis) F(uint16_t, width) F(uint16_t, height)        \
    A(float, rotation, 9) F(uint32_t, pictures) F(float, metres) F(uint32_t, stretches) F(float, half90)             \
    F(float, half_max) F(float, support) F(float, share) F(uint16_t, count) F(uint16_t, pad2)

#define PL_WIRE_F(t, n) t n;
#define PL_WIRE_A(t, n, c) t n[c];

enum pl_ego_flags { PL_EGO_FORWARD = 1u << 0 /* gear forward and driving forward; every other bit is 0 */ };
enum pl_context_flags { PL_CONTEXT_LEARN = 1u << 0 /* 0 = pause; every other bit is 0 */ };
/* verdict: 2 = a passing reason (not calibrated, disturbed, stated error, still checking); 3 = geometry, evidence, turned */
enum pl_outline_verdict { PL_VERDICT_NONE = 0, PL_VERDICT_ACCEPTED = 1, PL_VERDICT_REFUSED_NOW = 2, PL_VERDICT_REFUSED = 3 };
enum pl_outline_storage { PL_STORE_OK = 0, PL_STORE_ABSENT = 1, PL_STORE_WRITE_LIMIT = 2, PL_STORE_ERROR = 3 };

#define PL_EGO_SPEED_MAX 100000u  /* mm/s */
#define PL_OUTLINE_CAM_MASK 3u
#define PL_OUTLINE_PIC_NEVER 0xFFFFu
#define PL_OUTLINE_JUDGEMENT_NEVER 0xFFFFFFFFu
#define PL_OUTLINE_WIDTH_MAX 1920u
#define PL_OUTLINE_HEIGHT_MAX 1280u
#define PL_OUTLINE_COLS_MAX (PL_OUTLINE_HEIGHT_MAX / 4u)
/* Limits that stop nonsense at the door; podcalibd stays the judge of meaning (it refuses its whole record file, all pods, for one
 * number out of range, so one bad pod must not get that far). A rotation's being a true rotation is podcalibd's check, per pod. */
#define PL_OUTLINE_SIZE_MIN 64u             /* picture width and height: at least this, and a multiple of PL_OUTLINE_SIZE_STEP */
#define PL_OUTLINE_SIZE_STEP 4u
#define PL_OUTLINE_ROTATION_MAX 1.0001      /* each of the nine numbers within +- this (compared as double, as podcalibd does) */
#define PL_OUTLINE_EVIDENCE_COUNT_MAX 1000000u /* pictures, stretches */
#define PL_OUTLINE_EVIDENCE_VALUE_MAX 1e9f  /* metres, half90, half_max: 0 to this; 1e9 = no value. support, share: 0 to 1 */
#define PL_OUTLINE_STATE_MAX 4u             /* STATUS state: off, learning, learned, rejected, gaveUp (custom.capnp OutlineState) */
#define PL_OUTLINE_PROGRESS_MAX 100u
#define PL_OUTLINE_MOUNT_BAND_MAX 2u        /* full, reduced, invalid */

/* The numbers of STATUS note, and the one list of CONTEXT reason (why the pod pauses) and verdict_reason. The link sets NO limit on
 * them: a reader shows a number it does not know as "other", never as good. */
enum pl_outline_note { /* STATUS note: the first that applies in this order */
    PL_NOTE_NONE = 0, PL_NOTE_SOURCE_SILENT = 1, PL_NOTE_UNCONFIRMED = 2, PL_NOTE_FRONT_FIT = 3, PL_NOTE_HORIZON = 4, PL_NOTE_BAD_GEOMETRY = 5,
    PL_NOTE_REFUSED_GIVEN_UP = 6, PL_NOTE_RELEARNING = 7, PL_NOTE_EVIDENCE_LOCKED = 8, PL_NOTE_NO_SPEED = 9, PL_NOTE_PAUSED = 10,
    PL_NOTE_LOAD_PAUSE = 11
};
enum pl_outline_why {
    PL_WHY_NONE = 0,
    /* a passing reason (verdict 2; 1..31) */
    PL_WHY_NOT_CALIBRATED = 1, PL_WHY_SIDE_NOT_CONFIRMED = 2, PL_WHY_MOUNT_INVALID = 3, PL_WHY_SOURCES_DISAGREE = 4, PL_WHY_HEIGHT_SUSPECT = 5,
    PL_WHY_ANGLE_ERROR = 6, PL_WHY_SEAT_UNREADABLE = 7, PL_WHY_NO_SEAT = 8, PL_WHY_REDO = 9, PL_WHY_DISTURBED = 10, PL_WHY_CHECKING = 11,
    PL_WHY_CHECK_ERROR = 12, PL_WHY_UNSETTLED = 13, PL_WHY_NO_LENS = 14, PL_WHY_NO_CAR = 15, PL_WHY_KEY_MISMATCH = 16,
    PL_WHY_METHOD_VERSION = 17, PL_WHY_BAD_RECORD = 18,
    /* the line itself (verdict 3; 32..63) */
    PL_WHY_SHARE = 32, PL_WHY_BUMP = 33, PL_WHY_OUTSIDE = 34, PL_WHY_HORIZON = 35, PL_WHY_EVIDENCE = 36, PL_WHY_TURNED = 37,
    PL_WHY_OTHER = 255 /* goes with verdict 2 */
};
#define PL_WHY_PASSING_LAST 31u
#define PL_WHY_LINE_FIRST 32u
#define PL_WHY_LINE_LAST 63u
#define PL_OUTLINE_STATE_LEARNED 2u /* "I hold a line": only together with progress 100 and a line checksum that is not 0 */
#define PL_OUTLINE_CHECKED_FROM 12u /* checksum = CRC-32 of the payload from this byte to its end */

struct pl_ego_state { PL_EGO_STATE_FIELDS(PL_WIRE_F, PL_WIRE_A) } PL_PACKED;
PL_STATIC_ASSERT(sizeof(struct pl_ego_state) == 32, "pl_ego_state size");

struct pl_outline_context_cam { PL_OUTLINE_CONTEXT_CAM_FIELDS(PL_WIRE_F, PL_WIRE_A) } PL_PACKED;
struct pl_outline_context { PL_OUTLINE_CONTEXT_FIELDS(PL_WIRE_F, PL_WIRE_A) struct pl_outline_context_cam cam[2]; } PL_PACKED;
PL_STATIC_ASSERT(sizeof(struct pl_outline_context_cam) == 104 && sizeof(struct pl_outline_context) == 256 &&
                     offsetof(struct pl_outline_context, cam) == 48,
                 "pl_outline_context size");

struct pl_outline_status_cam { PL_OUTLINE_STATUS_CAM_FIELDS(PL_WIRE_F, PL_WIRE_A) } PL_PACKED;
struct pl_outline_status { PL_OUTLINE_STATUS_FIELDS(PL_WIRE_F, PL_WIRE_A) struct pl_outline_status_cam cam[2]; } PL_PACKED;
PL_STATIC_ASSERT(sizeof(struct pl_outline_status_cam) == 20 && sizeof(struct pl_outline_status) == 64 &&
                     offsetof(struct pl_outline_status, cam) == 24,
                 "pl_outline_status size");

struct pl_outline { PL_OUTLINE_FIELDS(PL_WIRE_F, PL_WIRE_A) } PL_PACKED;
PL_STATIC_ASSERT(sizeof(struct pl_outline) == 108 && offsetof(struct pl_outline, role) == PL_OUTLINE_CHECKED_FROM &&
                     sizeof(struct pl_outline) + 2u * PL_OUTLINE_COLS_MAX == 748,
                 "pl_outline size");

struct pl_health {
    uint16_t struct_version; /* 1 */
    uint8_t state;
    uint8_t usb_speed;
    uint32_t uptime_s;
    uint32_t fault_bits;
    int16_t cpu_temp_c10;
    uint8_t cpu_load_pct;
    uint8_t npu_load_pct;
    uint32_t mem_available_kb;
    uint32_t cma_free_kb;
    uint16_t cam_fps_c10[2];
    uint32_t isp_gaps[2];
    uint32_t ml_replaced[4];
    uint32_t video_kbps_now[2];
    uint32_t video_dropped[2];
    uint32_t rt_dropped[5];
    uint32_t rt_queue_peak;
    uint32_t video_queue_peak;
    uint32_t imu_overruns;
    uint32_t crc_errors;
    int32_t adjtimex_freq;
    uint8_t throttle_level;
    uint8_t reserved[3];
} PL_PACKED;
PL_STATIC_ASSERT(sizeof(struct pl_health) == 112, "pl_health size");
PL_STATIC_ASSERT(offsetof(struct pl_health, cpu_temp_c10) == 12 && offsetof(struct pl_health, mem_available_kb) == 16 &&
                     offsetof(struct pl_health, cam_fps_c10) == 24 && offsetof(struct pl_health, isp_gaps) == 28 &&
                     offsetof(struct pl_health, ml_replaced) == 36 && offsetof(struct pl_health, video_kbps_now) == 52 &&
                     offsetof(struct pl_health, video_dropped) == 60 && offsetof(struct pl_health, rt_dropped) == 68 &&
                     offsetof(struct pl_health, rt_queue_peak) == 88 && offsetof(struct pl_health, imu_overruns) == 96 &&
                     offsetof(struct pl_health, adjtimex_freq) == 104 && offsetof(struct pl_health, throttle_level) == 108,
                 "pl_health offsets");

enum pl_fault_bits {
    PL_FAULT_CAM0 = 1u << 0, PL_FAULT_CAM1 = 1u << 1, PL_FAULT_ISP = 1u << 2, PL_FAULT_ENCODER = 1u << 3,
    PL_FAULT_NPU = 1u << 4, PL_FAULT_IMU = 1u << 5, PL_FAULT_OVERTEMP = 1u << 6, PL_FAULT_MEM_LOW = 1u << 7,
    PL_FAULT_WATCHDOG = 1u << 8, PL_FAULT_CLOCK_ADJ = 1u << 9,
};

struct pl_event {
    uint16_t struct_version; /* 1 */
    uint16_t code;
    uint32_t arg;
    uint64_t t_ns;
    /* utf-8 text */
} PL_PACKED;
PL_STATIC_ASSERT(sizeof(struct pl_event) == 16, "pl_event size");

enum pl_log_level { PL_LOG_ERR = 0, PL_LOG_WARN = 1, PL_LOG_INFO = 2, PL_LOG_DBG = 3 };

struct pl_log {
    uint16_t struct_version; /* 1 */
    uint8_t level;
    uint8_t reserved;
    /* utf-8 text */
} PL_PACKED;
PL_STATIC_ASSERT(sizeof(struct pl_log) == 4, "pl_log size");

/* ---- tests: LOOPBACK (raw bytes), BW (v1 layouts) ------------------------------------------------------- */

enum pl_bw_dir { PL_BW_DEV_TO_HOST = 1, PL_BW_HOST_TO_DEV = 2 };
enum pl_bw_pattern { PL_PAT_ZERO = 0, PL_PAT_COUNTER = 1, PL_PAT_LCG = 2 };
enum pl_bw_flags { PL_BW_F_CRC = 1u << 0 /* BW_DATA carries payload CRC (always, v2) */, PL_BW_F_VERIFY = 1u << 1 };

struct pl_bw_start {
    uint16_t struct_version; /* 1 */
    uint8_t direction;
    uint8_t pattern;
    uint32_t chunk_bytes; /* payload bytes per BW_DATA frame, including its 8-byte header */
    uint32_t chunk_count;
    uint32_t flags;
} PL_PACKED;
PL_STATIC_ASSERT(sizeof(struct pl_bw_start) == 16, "pl_bw_start size");

struct pl_bw_data {
    uint16_t struct_version; /* 1 */
    uint16_t reserved;
    uint32_t chunk_index; /* also the pattern seed; followed by chunk_bytes - 8 pattern bytes */
} PL_PACKED;
PL_STATIC_ASSERT(sizeof(struct pl_bw_data) == 8, "pl_bw_data size");

struct pl_bw_report {
    uint16_t struct_version; /* 1 */
    uint8_t direction;
    uint8_t reserved;
    uint32_t chunks_ok;
    uint32_t chunks_bad;
    uint32_t chunks_missing;
    uint64_t bytes;
    uint64_t elapsed_ns;
} PL_PACKED;
PL_STATIC_ASSERT(sizeof(struct pl_bw_report) == 32, "pl_bw_report size");

/* ---- BLOB (v1 FW_* layouts) ----------------------------------------------------------------------------- */

#define PL_BLOB_NAME_MAX 64
#define PL_BLOB_CHUNK_MAX (64u * 1024u)
enum pl_blob_kind { PL_BLOB_APP = 0, PL_BLOB_DET_MODEL = 1, PL_BLOB_LANE_MODEL = 2, PL_BLOB_IQ = 4 };
#define PL_BLOB_FLAG_INSTALL 1u /* bit0 of flags: install after verify */
#define PL_BLOB_KIND_SHIFT 8    /* bits 8-15 of flags = kind */

struct pl_blob_begin {
    uint16_t struct_version; /* 1 */
    uint16_t flags;
    uint32_t total_bytes;
    uint32_t chunk_bytes;
    uint32_t version;
    uint8_t sha256[32];
    char name[PL_BLOB_NAME_MAX];
} PL_PACKED;
PL_STATIC_ASSERT(sizeof(struct pl_blob_begin) == 112, "pl_blob_begin size");

struct pl_blob_chunk {
    uint16_t struct_version; /* 1 */
    uint16_t reserved;
    uint32_t offset; /* followed by data */
} PL_PACKED;
PL_STATIC_ASSERT(sizeof(struct pl_blob_chunk) == 8, "pl_blob_chunk size");

struct pl_blob_end {
    uint16_t struct_version; /* 1 */
    uint16_t reserved;
    uint32_t total_bytes;
} PL_PACKED;
PL_STATIC_ASSERT(sizeof(struct pl_blob_end) == 8, "pl_blob_end size");

enum pl_blob_state { PL_BLOB_IDLE = 0, PL_BLOB_RECEIVING, PL_BLOB_VERIFYING, PL_BLOB_INSTALLING, PL_BLOB_DONE,
                     PL_BLOB_FAILED };

struct pl_blob_status {
    uint16_t struct_version; /* 1 */
    uint8_t state;
    uint8_t status;
    uint32_t bytes_received;
    uint32_t total_bytes; /* followed by optional utf-8 message */
} PL_PACKED;
PL_STATIC_ASSERT(sizeof(struct pl_blob_status) == 12, "pl_blob_status size");

#ifdef __cplusplus
} /* extern "C" */
#endif
#endif /* PODLINK_H */
