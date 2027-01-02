// Unit tests: message builders / parsers and configuration validation (every field's limits).
#include <math.h>

#include <functional>
#include <vector>

#include "../msg.hpp"
#include "factory_golden.hpp"
#include "test.hpp"

using namespace pl;

TEST(sync_exact_bytes) {
    uint8_t b[64];
    CHECK_EQ(build_sync_req(b, sizeof b, 0x01020304u, 0x1112131415161718ull), 16u);
    const uint8_t want[16] = {4, 3, 2, 1, 0, 0, 0, 0, 0x18, 0x17, 0x16, 0x15, 0x14, 0x13, 0x12, 0x11};
    CHECK(memcmp(b, want, 16) == 0);
    pl_sync_req rq;
    CHECK(parse_sync_req(b, 16, &rq));
    uint8_t r[64];
    CHECK_EQ(build_sync_rsp(r, sizeof r, rq, 0x2122232425262728ull), 24u);
    pl_sync_rsp rs;
    CHECK(parse_sync_rsp(r, 24, &rs));
    CHECK_EQ(rs.token, 0x01020304u);
    CHECK_EQ(rs.t1_ns, 0x1112131415161718ull);
    CHECK_EQ(rs.t2_ns, 0x2122232425262728ull);
    CHECK(!parse_sync_rsp(r, 23, &rs));
    CHECK_EQ(build_sync_req(b, 15, 1, 2), 0u);
}

TEST(hello_roundtrip_tlvs) {
    HelloInfo h;
    h.role = PL_ROLE_POD; h.session_id = 0xCAFEF00D;
    strcpy(h.name, "pppilot side pod"); strcpy(h.sw, "podd 0.1"); strcpy(h.serial, "0123456789abcdef");
    h.has_features = true; h.features = PL_FEAT_DET | PL_FEAT_LANE | PL_FEAT_H265 | PL_FEAT_IMU | PL_FEAT_INTR_RT;
    h.has_max = true; h.max.rt = 16384; h.max.bulk = 1 << 20;
    h.has_speed = true; h.usb_speed = 3; h.has_minor = true; h.proto_minor = 1;
    h.has_hw = true; h.hw.hw_rev = 2; h.hw.boot_count = 17; memcpy(h.hw.app_sha256_head, "\x01\x02\x03\x04\x05\x06\x07\x08", 8);
    h.n_sensors = 2;
    for (unsigned i = 0; i < 2; i++) {
        h.sensors[i].cam = static_cast<uint8_t>(i); h.sensors[i].position = static_cast<uint8_t>(i);
        h.sensors[i].width = 1920; h.sensors[i].height = 1080; h.sensors[i].fps = 20;
        h.sensors[i].line_time_ns = 14800; strcpy(h.sensors[i].name, "imx415");
    }
    h.n_models = 1; h.models[0].kind = 1; h.models[0].in_w = 512; h.models[0].in_h = 320; strcpy(h.models[0].name, "lane.rknn");
    uint8_t buf[1024];
    const size_t n = build_hello(buf, sizeof buf, h);
    CHECK(n > 8);
    HelloInfo g;
    CHECK(parse_hello(buf, n, &g));
    CHECK_EQ(g.role, PL_ROLE_POD);
    CHECK_EQ(g.proto_version, 2);
    CHECK_EQ(g.session_id, 0xCAFEF00Du);
    CHECK(strcmp(g.name, h.name) == 0 && strcmp(g.sw, h.sw) == 0 && strcmp(g.serial, h.serial) == 0);
    CHECK(g.has_features && g.features == h.features);
    CHECK(g.has_max && g.max.rt == 16384 && g.max.bulk == (1u << 20));
    CHECK(g.has_speed && g.usb_speed == 3 && g.has_minor && g.proto_minor == 1);
    CHECK(g.has_hw && g.hw.boot_count == 17 && g.hw.app_sha256_head[7] == 8);
    CHECK_EQ(g.n_sensors, 2);
    CHECK_EQ(g.sensors[1].cam, 1);
    CHECK(strcmp(g.sensors[0].name, "imx415") == 0);
    CHECK_EQ(g.n_models, 1);
    CHECK_EQ(g.models[0].in_w, 512);
    // unknown TLVs are ignored and counted; a TLV running past the end is an error
    std::vector<uint8_t> x(buf, buf + n);
    const uint8_t unk[] = {0xFE, 0x7F, 3, 0, 9, 9, 9};
    x.insert(x.end(), unk, unk + sizeof unk);
    CHECK(parse_hello(x.data(), x.size(), &g));
    CHECK_EQ(g.unknown_tlvs, 1);
    x.push_back(1);  // dangling byte
    CHECK(!parse_hello(x.data(), x.size(), &g));
    CHECK(!parse_hello(buf, 7, &g));
    CHECK_EQ(build_hello(buf, 30, h), 0u);  // too small
}

TEST(hello_factory_tlvs_roundtrip_and_legacy_parse) {
    const std::vector<uint8_t> rec = pl_test::golden_record();
    CHECK_EQ(rec.size(), PL_FACTORY_RECORD_SIZE);
    HelloInfo h;
    h.role = PL_ROLE_POD; h.session_id = 7;
    strcpy(h.serial, pl_test::golden_serial());
    h.has_factory = true;
    memcpy(h.factory, rec.data(), rec.size());
    h.has_factory_state = true;
    h.factory_state.state = PL_FACTORY_OPEN; h.factory_state.copies = 3; h.factory_state.record_version = 1;
    uint8_t buf[2048];
    const size_t n = build_hello(buf, sizeof buf, h);
    CHECK(n > 8 + 4 + 288 + 4 + 16);
    CHECK(n < 1024);   // the HELLO with a record still fits one RT packet group with room to spare
    HelloInfo g;
    CHECK(parse_hello(buf, n, &g));
    CHECK(g.has_factory && g.factory_len == 288 && memcmp(g.factory, rec.data(), 288) == 0);
    CHECK(g.has_factory_state && g.factory_state.state == PL_FACTORY_OPEN && g.factory_state.copies == 3);
    CHECK_EQ(g.unknown_tlvs, 0u);
    // a HELLO without the TLVs (an old pod) parses with both flags false
    HelloInfo old;
    old.role = PL_ROLE_POD; strcpy(old.serial, "X");
    const size_t m = build_hello(buf, sizeof buf, old);
    CHECK(parse_hello(buf, m, &g));
    CHECK(!g.has_factory && !g.has_factory_state);
    // a short record TLV is kept as it is (len 100) and fails the check by size; a longer one is cut to 288 and still checks
    std::vector<uint8_t> x(buf, buf + m);
    const uint8_t shortrec[] = {0x0D, 0x00, 100, 0};
    x.insert(x.end(), shortrec, shortrec + 4);
    x.insert(x.end(), 100, 0xAA);
    CHECK(parse_hello(x.data(), x.size(), &g));
    CHECK(g.has_factory && g.factory_len == 100);
    CHECK(factory_record_check(g.factory, g.factory_len, "X") == FactoryCheck::Size);
}

TEST(factory_record_check_every_refusal) {
    using pl_test::golden_record;
    const char* sn = pl_test::golden_serial();
    std::vector<uint8_t> r = golden_record();
    CHECK(factory_record_check(r.data(), r.size(), sn) == FactoryCheck::Ok);
    CHECK(factory_record_check(r.data(), 287, sn) == FactoryCheck::Size);
    CHECK(factory_record_check(nullptr, 288, sn) == FactoryCheck::Size);
    auto mut = [&](size_t off, uint8_t v, bool fix_crc) { std::vector<uint8_t> x = r; x[off] ^= v; if (fix_crc) pl_test::refresh_crc(&x); return x; };
    std::vector<uint8_t> x = mut(0, 1, true);
    CHECK(factory_record_check(x.data(), x.size(), sn) == FactoryCheck::Magic);
    x = mut(4, 1, true);   // version 0
    CHECK(factory_record_check(x.data(), x.size(), sn) == FactoryCheck::Version);
    x = mut(6, 1, true);   // size 289
    CHECK(factory_record_check(x.data(), x.size(), sn) == FactoryCheck::Version);
    x = mut(100, 0x10, false);   // a flipped bit in a lens number: only the crc catches it
    CHECK(factory_record_check(x.data(), x.size(), sn) == FactoryCheck::Crc);
    x = mut(284, 1, false);
    CHECK(factory_record_check(x.data(), x.size(), sn) == FactoryCheck::Crc);
    // another unit's serial: valid crc, wrong owner
    x = pl_test::record_for("OTHERUNIT");
    CHECK(factory_record_check(x.data(), x.size(), "OTHERUNIT") == FactoryCheck::Ok);
    CHECK(factory_record_check(x.data(), x.size(), sn) == FactoryCheck::Serial);
    CHECK(factory_record_check(r.data(), r.size(), "0123456789ABCDE") == FactoryCheck::Serial);    // prefix of the real serial
    CHECK(factory_record_check(r.data(), r.size(), "0123456789ABCDEFG") == FactoryCheck::Serial);  // longer than the record's
    CHECK(factory_record_check(r.data(), r.size(), "") == FactoryCheck::Serial);
    CHECK(factory_record_check(r.data(), r.size(), nullptr) == FactoryCheck::Serial);
    // a 24-character serial fills the field with no NUL
    x = pl_test::record_for("ABCDEFGHIJKLMNOPQRSTUVWX");
    CHECK(factory_record_check(x.data(), x.size(), "ABCDEFGHIJKLMNOPQRSTUVWX") == FactoryCheck::Ok);
    CHECK(factory_record_check(x.data(), x.size(), "ABCDEFGHIJKLMNOPQRSTUVWXY") == FactoryCheck::Serial);
}

TEST(det_build_parse_and_record_stride) {
    uint8_t buf[2000];
    DetBuilder b(buf, sizeof buf, 1, 4242, 0xAABBCCDD, 1000, 2000);
    for (int i = 0; i < 3; i++) {
        pl_det d = {};
        d.score = 0.9f - 0.1f * static_cast<float>(i); d.cls = static_cast<uint8_t>(i); d.anchor = static_cast<uint16_t>(100 + i);
        for (int k = 0; k < 5; k++) { d.kp[k][0] = static_cast<float>(k); d.kp[k][1] = static_cast<float>(10 * k); d.kp[k][2] = 1.0f; }
        CHECK(b.add(d));
    }
    const size_t n = b.finish();
    CHECK_EQ(n, 32u + 3 * 68);
    ListView v;
    CHECK(parse_det(buf, n, &v));
    CHECK_EQ(v.h.count, 3);
    CHECK_EQ(v.h.record_size, 68);
    CHECK_EQ(v.h.frame_id, 4242u);
    CHECK_EQ(v.h.model_id, 0xAABBCCDDu);
    CHECK_EQ(v.h.t_done_ns, 2000);
    const pl_det d2 = det_at(v, 2);
    CHECK_EQ(d2.cls, 2);
    CHECK_EQ(d2.anchor, 102);
    CHECK_EQ(d2.kp[4][1], 40.0f);
    // a newer sender with 80-byte records: stride by record_size, ignore the tail
    std::vector<uint8_t> big(32 + 2 * 80, 0);
    pl_list_hdr h = {};
    h.struct_version = 1; h.record_size = 80; h.count = 2;
    memcpy(big.data(), &h, 32);
    pl_det a = {}; a.score = 0.5f; a.cls = 3;
    memcpy(big.data() + 32, &a, 68);
    memset(big.data() + 32 + 68, 0xEE, 12);
    a.score = 0.25f; a.cls = 4;
    memcpy(big.data() + 32 + 80, &a, 68);
    CHECK(parse_det(big.data(), big.size(), &v));
    CHECK_EQ(det_at(v, 1).cls, 4);
    CHECK_EQ(det_at(v, 1).score, 0.25f);
    // an older sender with 60-byte records: zero-extended
    big.assign(32 + 60, 0x11);
    h.record_size = 60; h.count = 1;
    memcpy(big.data(), &h, 32);
    CHECK(parse_det(big.data(), big.size(), &v));
    CHECK_EQ(det_at(v, 0).kp[4][1], 0.0f);
    // count larger than the data is rejected
    h.count = 5;
    memcpy(big.data(), &h, 32);
    CHECK(!parse_det(big.data(), big.size(), &v));
    // buffer too small for a record
    uint8_t tiny[100];
    DetBuilder t(tiny, 90, 0, 1, 2, 3, 4);
    pl_det d = {};
    CHECK(t.add(d) == false);
    CHECK_EQ(t.finish(), 0u);
}

TEST(lane_build_iterate) {
    uint8_t buf[4000];
    LaneBuilder b(buf, sizeof buf, 0, 9, 7, 100, 200, 1);
    pl_lane_pt p1[3] = {{1, 2}, {3, 4}, {5, 6}}, p2[1] = {{7, 8}};
    CHECK(b.add_line(PL_LANE_LANE, 0, 0.5f, p1, 3));
    CHECK(b.add_line(PL_LANE_ROAD_EDGE, 2, 0.25f, p2, 1));
    CHECK(b.add_line(PL_LANE_LANE, 0, 0.75f, nullptr, 0));
    const size_t n = b.finish();
    CHECK_EQ(n, 32u + 8 + 24 + 8 + 8 + 8);
    ListView v;
    CHECK(parse_list_hdr(buf, n, &v));
    CHECK_EQ(v.h.record_size, 8);  // line_hdr_size
    CHECK_EQ(v.h.count, 3);
    CHECK_EQ(v.h.flags, 1);
    LaneIter it(v);
    pl_lane_line l;
    const uint8_t* pts;
    CHECK(it.next(&l, &pts));
    CHECK_EQ(l.n_pts, 3);
    CHECK_EQ(lane_pt(pts, 2).y, 6.0f);
    CHECK(it.next(&l, &pts));
    CHECK_EQ(l.kind, PL_LANE_ROAD_EDGE);
    CHECK_EQ(lane_pt(pts, 0).x, 7.0f);
    CHECK(it.next(&l, &pts));
    CHECK_EQ(l.n_pts, 0);
    CHECK(!it.next(&l, &pts));
    CHECK(!it.bad());
    // truncated payload: iterator reports bad
    CHECK(parse_list_hdr(buf, n - 10, &v));
    LaneIter it2(v);
    int k = 0;
    while (it2.next(&l, &pts)) k++;
    CHECK(it2.bad());
    CHECK(k < 3);
}

TEST(imu_video_event_log_roundtrip) {
    uint8_t buf[600];
    pl_imu_hdr base = {};
    base.sensor = 0; base.gyro_fs = 2; base.accel_fs = 2; base.batch_seq = 8; base.tick_int = 123456; base.t_int_ns = 777;
    base.tick_period_ps = 21180000; base.group_delay_us = 800;
    ImuBuilder ib(buf, sizeof buf, base);
    for (uint32_t i = 0; i < 5; i++) { pl_imu_rec r = {}; r.tick = 1000 + 197 * i; r.gyro[0] = static_cast<int16_t>(-i); r.accel[2] = 4096; CHECK(ib.add(r)); }
    const size_t n = ib.finish();
    CHECK_EQ(n, 32u + 80);
    ImuView iv;
    CHECK(parse_imu(buf, n, &iv));
    CHECK_EQ(iv.h.count, 5);
    CHECK_EQ(imu_at(iv, 3).tick, 1000u + 591);
    CHECK_EQ(imu_at(iv, 4).gyro[0], -4);
    CHECK(!parse_imu(buf, n - 1, &iv));

    pl_video_au h = {};
    h.cam = 1; h.codec = 2; h.flags = PL_AU_KEY | PL_AU_PARAMS; h.frame_id = 5; h.au_seq = 6; h.width = 1920; h.height = 1080;
    const uint8_t au[] = {0, 0, 0, 1, 0x40, 1, 2, 3};
    const size_t m = build_video_au(buf, sizeof buf, h, au, sizeof au);
    CHECK_EQ(m, 40u + 8);
    AuView av;
    CHECK(parse_video_au(buf, m, &av));
    CHECK_EQ(av.h.au_seq, 6u);
    CHECK_EQ(av.len, 8u);
    CHECK(memcmp(av.data, au, 8) == 0);
    CHECK_EQ(build_video_au(buf, 44, h, au, sizeof au), 0u);

    const size_t e = build_event(buf, sizeof buf, 3, 4, 5, "crc error");
    EventView ev;
    CHECK(parse_event(buf, e, &ev));
    CHECK(ev.e.code == 3 && ev.e.arg == 4 && ev.e.t_ns == 5 && ev.text_len == 9 && memcmp(ev.text, "crc error", 9) == 0);
    const size_t lg = build_log(buf, sizeof buf, PL_LOG_WARN, "hi");
    LogView lv;
    CHECK(parse_log(buf, lg, &lv));
    CHECK(lv.l.level == PL_LOG_WARN && lv.text_len == 2);
}

TEST(small_messages_roundtrip) {
    uint8_t b[256];
    pl_ack a;
    CHECK(parse_ack(b, build_ack(b, sizeof b, PL_MSG_COMMAND, 12, PL_ST_BUSY), &a));
    CHECK(a.acked_type == PL_MSG_COMMAND && a.acked_seq == 12 && a.status == PL_ST_BUSY);
    pl_command c;
    CHECK(parse_command(b, build_command(b, sizeof b, PL_CMD_CLEAR_FAULTS, 99), &c));
    CHECK(c.cmd == 4 && c.arg == 99);
    pl_keyframe_req k;
    CHECK(parse_keyframe_req(b, build_keyframe_req(b, sizeof b, 3), &k));
    CHECK_EQ(k.cam_mask, 3);
    pl_frame_meta m = {};
    m.struct_version = 1; m.cam = 1; m.frame_id = 1234; m.t_sof_ns = 5; m.exposure_us = 8000; m.width = 1920;
    pl_frame_meta m2;
    CHECK(parse_frame_meta(b, build_frame_meta(b, sizeof b, m), &m2));
    CHECK(m2.frame_id == 1234 && m2.exposure_us == 8000);
    pl_health h = {};
    h.struct_version = 1; h.state = PL_STATE_ACTIVE; h.rt_dropped[4] = 7; h.adjtimex_freq = -3;
    pl_health h2;
    uint8_t hb[200];
    CHECK(parse_health(hb, build_health(hb, sizeof hb, h), &h2));
    CHECK(h2.rt_dropped[4] == 7 && h2.adjtimex_freq == -3);
    CHECK(!parse_health(hb, 111, &h2));
}

TEST(bw_pattern_fill_check) {
    for (uint8_t pat : {PL_PAT_ZERO, PL_PAT_COUNTER, PL_PAT_LCG}) {
        uint8_t buf[300];
        bw_fill(pat, 17, buf, sizeof buf);
        CHECK(bw_check(pat, 17, buf, sizeof buf));
        if (pat != PL_PAT_ZERO) CHECK(!bw_check(pat, 18, buf, sizeof buf));
        buf[150] ^= 1;
        CHECK(!bw_check(pat, 17, buf, sizeof buf));
    }
}

// ---- configuration validation ----------------------------------------------------------------------------------

namespace {
struct Field {
    const char* name;
    unsigned off;
    double lo, hi;
    std::function<void(pl_config&, double)> set;
};
pl_config good() {
    pl_config c = config_default();
    c.config_seq = 10;
    c.side = 1;
    return c;
}
}  // namespace

TEST(config_defaults_are_valid_and_match_table) {
    const pl_config c = config_default();
    CHECK(config_validate(c, Caps(), 0, false).ok());
    CHECK_EQ(c.mode, 0); CHECK_EQ(c.streams, 0); CHECK_EQ(c.ml_cam_mask, 3); CHECK_EQ(c.ml_every, 1); CHECK_EQ(c.cam_fps, 20);
    CHECK_EQ(c.video_codec, 2); CHECK_EQ(c.video_rc, 1); CHECK_EQ(c.det_dedup, 1); CHECK_EQ(c.video_kbps[0], 4000);
    CHECK_EQ(c.video_kbps[1], 4000); CHECK_EQ(c.video_gop, 20); CHECK_EQ(c.lane_max_pts, 1024); CHECK_EQ(c.det_conf, 0.10f);
    CHECK_EQ(c.det_max, 64); CHECK_EQ(c.imu_gyro_fs, 2); CHECK_EQ(c.imu_accel_fs, 2); CHECK_EQ(c.flicker, 0);
    CHECK_EQ(c.imu_odr_hz, 240); CHECK_EQ(c.imu_batch_ms, 20); CHECK_EQ(c.exposure_max_us, 0); CHECK_EQ(c.host_timeout_ms, 2000);
    CHECK_EQ(c.side, 0);
}

TEST(config_every_field_limits) {
    const Caps caps;
    const std::vector<Field> fields = {
        {"mode", 8, 0, 1, [](pl_config& c, double v) { c.mode = static_cast<uint8_t>(v); }},
        {"ml_cam_mask", 10, 0, 3, [](pl_config& c, double v) { c.ml_cam_mask = static_cast<uint8_t>(v); }},
        {"ml_every", 11, 1, 4, [](pl_config& c, double v) { c.ml_every = static_cast<uint8_t>(v); }},
        {"cam_fps", 12, 10, 30, [](pl_config& c, double v) { c.cam_fps = static_cast<uint8_t>(v); }},
        {"video_rc", 14, 0, 1, [](pl_config& c, double v) { c.video_rc = static_cast<uint8_t>(v); }},
        {"det_dedup", 15, 0, 1, [](pl_config& c, double v) { c.det_dedup = static_cast<uint8_t>(v); }},
        {"video_kbps0", 16, 250, 80000, [](pl_config& c, double v) { c.video_kbps[0] = static_cast<uint32_t>(v); }},
        {"video_kbps1", 20, 250, 80000, [](pl_config& c, double v) { c.video_kbps[1] = static_cast<uint32_t>(v); }},
        {"video_gop", 24, 1, 300, [](pl_config& c, double v) { c.video_gop = static_cast<uint16_t>(v); }},
        {"lane_max_pts", 26, 64, 1024, [](pl_config& c, double v) { c.lane_max_pts = static_cast<uint16_t>(v); }},
        {"det_max", 32, 1, 64, [](pl_config& c, double v) { c.det_max = static_cast<uint8_t>(v); }},
        {"imu_gyro_fs", 33, 0, 4, [](pl_config& c, double v) { c.imu_gyro_fs = static_cast<uint8_t>(v); }},
        {"imu_accel_fs", 34, 0, 3, [](pl_config& c, double v) { c.imu_accel_fs = static_cast<uint8_t>(v); }},
        {"flicker", 35, 0, 2, [](pl_config& c, double v) { c.flicker = static_cast<uint8_t>(v); }},
        {"imu_batch_ms", 38, 5, 100, [](pl_config& c, double v) { c.imu_batch_ms = static_cast<uint16_t>(v); }},
        {"host_timeout_ms", 42, 500, 10000, [](pl_config& c, double v) { c.host_timeout_ms = static_cast<uint16_t>(v); }},
        {"side", 44, 0, 2, [](pl_config& c, double v) { c.side = static_cast<uint8_t>(v); }},
    };
    for (const auto& f : fields) {
        pl_config c = good();
        f.set(c, f.lo);
        CHECK(config_validate(c, caps, 0, false).ok());
        f.set(c, f.hi);
        CHECK(config_validate(c, caps, 0, false).ok());
        for (double bad : {f.lo - 1, f.hi + 1}) {
            if (bad < 0) continue;  // unsigned field cannot hold it
            pl_config d = good();
            f.set(d, bad);
            const CfgCheck r = config_validate(d, caps, 0, false);
            if (r.ok() || r.status != PL_ST_BAD_ARG || r.bad_offset != f.off) {
                printf("  field %s value %g: status %u offset %u (want BAD_ARG at %u)\n", f.name, bad, r.status, r.bad_offset, f.off);
                CHECK(false);
            } else {
                CHECK(true);
            }
        }
    }
    // 8-bit / 16-bit wrap-around cannot hide an out-of-range value: spot checks at the type limits
    pl_config c = good();
    c.ml_every = 255; CHECK_EQ(config_validate(c, caps, 0, false).bad_offset, 11);
    c = good(); c.video_kbps[0] = 0xFFFFFFFFu; CHECK_EQ(config_validate(c, caps, 0, false).bad_offset, 16);
    c = good(); c.video_gop = 0; CHECK_EQ(config_validate(c, caps, 0, false).bad_offset, 24);
}

TEST(config_special_fields) {
    const Caps caps;
    pl_config c = good();
    // det_conf: floats, boundaries, NaN
    c.det_conf = PL_CFG_DET_CONF_MIN; CHECK(config_validate(c, caps, 0, false).ok());
    c.det_conf = PL_CFG_DET_CONF_MAX; CHECK(config_validate(c, caps, 0, false).ok());
    for (float v : {0.049f, 0.901f, 0.0f, 1.0f, -0.1f, NAN, INFINITY}) {
        c.det_conf = v;
        const CfgCheck r = config_validate(c, caps, 0, false);
        CHECK(!r.ok());
        CHECK_EQ(r.bad_offset, 28);
    }
    // video_codec: 1 and 2 only
    c = good();
    for (unsigned v : {1u, 2u}) { c.video_codec = static_cast<uint8_t>(v); CHECK(config_validate(c, caps, 0, false).ok()); }
    for (unsigned v : {0u, 3u, 255u}) { c.video_codec = static_cast<uint8_t>(v); CHECK_EQ(config_validate(c, caps, 0, false).bad_offset, 13); }
    // imu_odr: the listed rates only
    c = good();
    for (unsigned v : {15u, 30u, 60u, 120u, 240u, 480u, 960u}) { c.imu_odr_hz = static_cast<uint16_t>(v); CHECK(config_validate(c, caps, 0, false).ok()); }
    for (unsigned v : {0u, 14u, 16u, 100u, 241u, 1000u, 65535u}) { c.imu_odr_hz = static_cast<uint16_t>(v); CHECK_EQ(config_validate(c, caps, 0, false).bad_offset, 36); }
    // exposure: 0 or 100-33000
    c = good();
    for (unsigned v : {0u, 100u, 33000u}) { c.exposure_max_us = static_cast<uint16_t>(v); CHECK(config_validate(c, caps, 0, false).ok()); }
    for (unsigned v : {1u, 99u, 33001u, 65535u}) { c.exposure_max_us = static_cast<uint16_t>(v); CHECK_EQ(config_validate(c, caps, 0, false).bad_offset, 40); }
    // streams: reserved bits 5 and 7 -> BAD_ARG at 9; TRACKS (bit 6) -> UNSUPPORTED at 9
    c = good();
    for (unsigned v : {0x00u, 0x03u, 0x0Cu, 0x0Fu, 0x1Fu}) { c.streams = static_cast<uint8_t>(v); CHECK(config_validate(c, caps, 0, false).ok()); }
    for (unsigned v : {0x20u, 0x80u, 0xA0u}) { c.streams = static_cast<uint8_t>(v); const CfgCheck r = config_validate(c, caps, 0, false); CHECK(r.status == PL_ST_BAD_ARG && r.bad_offset == 9); }
    c.streams = PL_STREAM_TRACKS; { const CfgCheck r = config_validate(c, caps, 0, false); CHECK(r.status == PL_ST_UNSUPPORTED && r.bad_offset == 9); }
    // LANE needs a side
    c = good(); c.streams = PL_STREAM_LANE; c.side = 0;
    { const CfgCheck r = config_validate(c, caps, 0, false); CHECK(r.status == PL_ST_BAD_ARG && r.bad_offset == 44); }
    c.side = 2; CHECK(config_validate(c, caps, 0, false).ok());
    c.streams = PL_STREAM_DET; c.side = 0; CHECK(config_validate(c, caps, 0, false).ok());
    // reserved bytes must be zero, error points at the first non-zero one
    c = good(); c.reserved[5] = 1; CHECK_EQ(config_validate(c, caps, 0, false).bad_offset, 50);
    c = good(); c.reserved[18] = 1; CHECK_EQ(config_validate(c, caps, 0, false).bad_offset, 63);
    // struct_version / size
    c = good(); c.struct_version = 2; CHECK_EQ(config_validate(c, caps, 0, false).bad_offset, 0);
    c = good(); c.size = 65; CHECK_EQ(config_validate(c, caps, 0, false).bad_offset, 2);
    // strictly increasing config_seq
    c = good(); c.config_seq = 5;
    CHECK(config_validate(c, caps, 4, true).ok());
    CHECK_EQ(config_validate(c, caps, 5, true).bad_offset, 4);
    CHECK_EQ(config_validate(c, caps, 6, true).bad_offset, 4);
    CHECK(config_validate(c, caps, 99, false).ok());
    c.config_seq = 0; CHECK(config_validate(c, caps, 0xFFFFFFFFu, true).ok());  // wrap-around
    // first failing field in offset order wins
    c = good(); c.cam_fps = 99; c.det_max = 0;
    CHECK_EQ(config_validate(c, caps, 0, false).bad_offset, 12);
}

TEST(config_capabilities_unsupported) {
    Caps caps;
    pl_config c = good();
    caps.features = PL_FEAT_DET | PL_FEAT_H265;
    c.streams = PL_STREAM_LANE; { const CfgCheck r = config_validate(c, caps, 0, false); CHECK(r.status == PL_ST_UNSUPPORTED && r.bad_offset == 9); }
    c.streams = PL_STREAM_IMU; { const CfgCheck r = config_validate(c, caps, 0, false); CHECK(r.status == PL_ST_UNSUPPORTED && r.bad_offset == 9); }
    c.streams = PL_STREAM_DET; CHECK(config_validate(c, caps, 0, false).ok());
    c = good(); c.video_codec = PL_CODEC_H264; { const CfgCheck r = config_validate(c, caps, 0, false); CHECK(r.status == PL_ST_UNSUPPORTED && r.bad_offset == 13); }
    caps.num_cams = 1;
    c = good(); c.streams = PL_STREAM_VIDEO1; { const CfgCheck r = config_validate(c, caps, 0, false); CHECK(r.status == PL_ST_UNSUPPORTED && r.bad_offset == 9); }
    c = good(); c.ml_cam_mask = 2; CHECK_EQ(config_validate(c, caps, 0, false).bad_offset, 10);
}

TEST(grey_request_lengths_and_values) {
    uint8_t b[64] = {};
    CHECK_EQ(build_grey_req(b, sizeof b, 1, 77, 1000), 16u);
    CHECK_EQ(build_grey_req(b, 15, 1, 77, 1000), 0u);
    pl_grey_req r;
    CHECK(parse_grey_req(b, 16, &r));
    CHECK(r.cam == 1 && r.request == 77 && r.valid_ms == 1000);
    CHECK(!parse_grey_req(b, 15, &r));   // short
    CHECK(!parse_grey_req(b, 0, &r));
    CHECK(parse_grey_req(b, 24, &r));    // long: the tail is ignored (3.2)
    const uint16_t ms[] = {0, 99, 100, 2000, 2001};
    const bool ok[] = {false, false, true, true, false};
    for (int i = 0; i < 5; i++) {
        build_grey_req(b, sizeof b, 0, 1, ms[i]);
        CHECK_EQ(parse_grey_req(b, 16, &r), ok[i]);
    }
    build_grey_req(b, sizeof b, 2, 1, 1000);
    CHECK(!parse_grey_req(b, 16, &r));   // no such camera
    build_grey_req(b, sizeof b, 0, 1, 1000);
    b[0] = 0;
    CHECK(!parse_grey_req(b, 16, &r));   // struct_version 0
}

// Plain numbers: the two repositories ship separately, a renumbered enum must not pass.
TEST(grey_status_and_health_numbers) {
    CHECK_EQ(static_cast<int>(PL_GREY_PICTURE), 0);
    CHECK_EQ(static_cast<int>(PL_GREY_GIVEN_UP), 1);
    CHECK_EQ(static_cast<int>(PL_GREY_NOT_RUNNING), 2);
    CHECK_EQ(static_cast<int>(PL_GREY_SWITCHED_OFF), 3);
    CHECK_EQ(static_cast<int>(PL_GREY_UNSUPPORTED), 4);
    CHECK_EQ(static_cast<int>(PL_GREY_HEALTH_NOT_STATED), 0);
    CHECK_EQ(static_cast<int>(PL_GREY_HEALTH_READY), 1);
    CHECK_EQ(static_cast<int>(PL_GREY_HEALTH_OFF), 2);
}

TEST(grey_picture_of_struct_version_0_is_refused) {
    uint8_t b[256], px[64] = {};
    pl_grey_pic h = {};
    h.shrink = PL_GREY_SHRINK; h.width = 16; h.height = 4;
    CHECK_EQ(build_grey_pic(b, sizeof b, h, px, 64), 112u);
    GreyView v;
    CHECK(parse_grey_pic(b, 112, &v));
    b[0] = b[1] = 0;
    CHECK(!parse_grey_pic(b, 112, &v));
}

TEST(grey_picture_lengths) {
    uint8_t px[64], b[256] = {};
    for (size_t i = 0; i < sizeof px; i++) px[i] = static_cast<uint8_t>(i + 16);
    pl_grey_pic h = {};
    h.cam = 1; h.shrink = PL_GREY_SHRINK; h.width = 16; h.height = 4; h.request = 5; h.t_sof_ns = 123;
    CHECK_EQ(build_grey_pic(b, sizeof b, h, px, 64), 112u);
    CHECK_EQ(build_grey_pic(b, sizeof b, h, px, 63), 0u);
    CHECK_EQ(build_grey_pic(b, 111, h, px, 64), 0u);
    GreyView v;
    CHECK(parse_grey_pic(b, 112, &v));
    CHECK(v.len == 64 && memcmp(v.data, px, 64) == 0 && v.h.header_bytes == 48 && v.h.request == 5);
    CHECK(!parse_grey_pic(b, 111, &v));   // short
    CHECK(!parse_grey_pic(b, 113, &v));   // long
    CHECK(!parse_grey_pic(b, 47, &v));
    b[6] = 52;
    CHECK(!parse_grey_pic(b, 112, &v));   // another header size
    b[6] = 48; b[3] = PL_GREY_GIVEN_UP;
    CHECK(!parse_grey_pic(b, 112, &v));   // a refusal carries no picture
    // every refusal: header only, no size
    pl_grey_pic e = {};
    e.status = PL_GREY_NOT_RUNNING;
    CHECK_EQ(build_grey_pic(b, sizeof b, e, nullptr, 0), 48u);
    CHECK(parse_grey_pic(b, 48, &v) && v.len == 0);
    CHECK(!parse_grey_pic(b, 49, &v));
    e.width = 16;
    CHECK_EQ(build_grey_pic(b, sizeof b, e, nullptr, 0), 0u);
    // a picture without a size, or over the limit
    pl_grey_pic z = {};
    CHECK_EQ(build_grey_pic(b, sizeof b, z, nullptr, 0), 0u);
    z.width = 640; z.height = 241;   // 154240 > 153600
    std::vector<uint8_t> big(48 + 640 * 241);
    CHECK_EQ(build_grey_pic(big.data(), big.size(), z, big.data(), 640 * 241), 0u);
    z.height = 240;
    CHECK_EQ(build_grey_pic(big.data(), big.size(), z, big.data() + 48, 640 * 240), 48u + 153600u);
}

TEST(grey_old_pod_is_not_asked_and_keeps_its_health) {
    CHECK_EQ(static_cast<uint32_t>(PL_FEAT_GREY), 0x1000u);
    HelloInfo h;
    CHECK(!pod_offers_grey(h));
    h.has_features = true; h.features = 0xFFFFFFFFu & ~static_cast<uint32_t>(PL_FEAT_GREY);
    CHECK(!pod_offers_grey(h));
    h.features = PL_FEAT_GREY;
    CHECK(pod_offers_grey(h));
    // HEALTH keeps its 112 bytes: an old pod's message parses and states nothing about grey pictures
    uint8_t b[112] = {};
    b[0] = 1;
    pl_health hl;
    CHECK(parse_health(b, sizeof b, &hl));
    CHECK_EQ(hl.reserved[0], PL_GREY_HEALTH_NOT_STATED);
    CHECK_EQ(sizeof hl, 112u);
}

TEST(config_payload_checks_and_helpers) {
    const Caps caps;
    uint8_t b[128];
    pl_config c = good();
    c.streams = 0x0F;
    CHECK_EQ(build_config_set(b, sizeof b, c), 64u);
    pl_config out;
    CHECK(config_check_payload(b, 64, caps, 0, false, &out).ok());
    CHECK_EQ(out.streams, 0x0F);
    CHECK_EQ(config_check_payload(b, 63, caps, 0, false, &out).bad_offset, 0);  // short payload rejected whole
    memset(b + 64, 0xAA, 16);
    CHECK(config_check_payload(b, 80, caps, 0, false, &out).ok());  // longer payload: tail ignored
    // CONFIG_STATE carries status, offset and the effective configuration
    uint8_t s[100];
    CHECK_EQ(build_config_state(s, sizeof s, PL_ST_BAD_ARG, 28, PL_STATE_STANDBY, 7, PL_FAULT_IMU, c), 80u);
    pl_config_state st;
    CHECK(parse_config_state(s, 80, &st));
    CHECK(st.status == PL_ST_BAD_ARG && st.bad_offset == 28 && st.applied_seq == 7 && st.fault_bits == PL_FAULT_IMU);
    CHECK_EQ(st.effective.streams, 0x0F);
    // cameras that run
    c.streams = PL_STREAM_VIDEO0; c.ml_cam_mask = 2; CHECK_EQ(cameras_running(c), 1);
    c.streams = PL_STREAM_VIDEO0 | PL_STREAM_DET; CHECK_EQ(cameras_running(c), 3);
    c.streams = PL_STREAM_IMU; CHECK_EQ(cameras_running(c), 0);
    c.host_timeout_ms = 500;
    CHECK_EQ(effective_host_timeout_ms(c, 60), 500u);
    CHECK_EQ(effective_host_timeout_ms(c, 1100), 3300u);
}

// ---- the outline messages (PL_FEAT_OUTLINE): made-up values only --------------------------------------------
namespace {
pl_ego_state good_ego() {
    pl_ego_state s = {};
    s.struct_version = 1; s.flags = PL_EGO_FORWARD; s.speed_mm_s = 20000; s.t_ns = 1; s.road_mm = 2; s.zero_count = 3;
    return s;
}
pl_outline_context good_context(uint8_t cameras = 3) {
    pl_outline_context c = {};
    c.struct_version = 1; c.flags = PL_CONTEXT_LEARN; c.side = 2; c.cameras = cameras; c.seat = 7;
    for (unsigned i = 0; i < 2; i++)
        if (cameras & (1u << i)) {
            c.cam[i].width = 1920; c.cam[i].height = 1080; c.cam[i].role = static_cast<uint8_t>(i);
            c.cam[i].lens[0] = c.cam[i].lens[1] = 500.0f;
        }
    return c;
}
pl_outline_status good_status(uint8_t cameras = 3) {
    pl_outline_status s = {};
    s.struct_version = 1; s.cameras = cameras; s.session = 5; s.run = 6;
    for (unsigned i = 0; i < 2; i++)
        if (cameras & (1u << i)) s.cam[i].state = 1;
    return s;
}
struct Line { pl_outline h = {}; uint16_t cols[PL_OUTLINE_COLS_MAX] = {}; };
Line good_line(uint16_t width = 1920, uint16_t height = 1280) {
    Line l;
    l.h.method_version = 1; l.h.side = 1; l.h.run = 6; l.h.width = width; l.h.height = height; l.h.seat = 7; l.h.metres = 100.0f;
    for (unsigned i = 0; i < PL_OUTLINE_COLS_MAX; i++) l.cols[i] = static_cast<uint16_t>(i % 10);
    return l;
}
// the checksum made right again, so that only the named check can refuse
void reseal(uint8_t* b, size_t n) { wr32(b + 8, crc32(b + PL_OUTLINE_CHECKED_FROM, n - PL_OUTLINE_CHECKED_FROM)); }
template <class T, class P> void exact_length_only(const T& good, size_t size, P parse) {
    uint8_t b[300] = {};
    memcpy(b, &good, size);
    for (size_t n = 0; n <= size + 1; n++) { T out; CHECK_EQ(parse(b, n, &out), n == size); }
    for (int v : {0, 2, 256}) { wr16(b, static_cast<uint16_t>(v)); T out; CHECK(!parse(b, size, &out)); }   // another version
}
}  // namespace

TEST(outline_messages_round_trip) {
    uint8_t b[1024];
    const pl_ego_state e = good_ego();
    CHECK_EQ(build_ego_state(b, sizeof b, e), 32u);
    pl_ego_state e2;
    CHECK(parse_ego_state(b, 32, &e2));
    CHECK(memcmp(&e, &e2, sizeof e) == 0);
    const pl_outline_context c = good_context();
    CHECK_EQ(build_outline_context(b, sizeof b, c), 256u);
    pl_outline_context c2;
    CHECK(parse_outline_context(b, 256, &c2));
    CHECK(memcmp(&c, &c2, sizeof c) == 0);
    const pl_outline_status s = good_status();
    CHECK_EQ(build_outline_status(b, sizeof b, s), 64u);
    pl_outline_status s2;
    CHECK(parse_outline_status(b, 64, &s2));
    CHECK(memcmp(&s, &s2, sizeof s) == 0);
    const Line l = good_line();
    CHECK_EQ(build_outline(b, sizeof b, l.h, l.cols), 748u);
    OutlineView v;
    CHECK(parse_outline(b, 748, &v));
    CHECK_EQ(static_cast<unsigned>(v.h.count), 320u);
    CHECK_EQ(outline_column(v, 319), 319 % 10);
    CHECK(wire_size(748) <= PL_RT_PACKET_MAX);
    CHECK(wire_size(256) <= PL_MAX_MSG_RT_OUT);
    // a builder does not write what its parser refuses, nor past its buffer
    CHECK_EQ(build_ego_state(b, 31, e), 0u);
    CHECK_EQ(build_outline_context(b, 255, c), 0u);
    CHECK_EQ(build_outline_status(b, 63, s), 0u);
    CHECK_EQ(build_outline(b, 747, l.h, l.cols), 0u);
    pl_ego_state bad = e;
    bad.speed_mm_s = PL_EGO_SPEED_MAX + 1;
    CHECK_EQ(build_ego_state(b, sizeof b, bad), 0u);
    CHECK_EQ(build_outline_context(b, sizeof b, good_context(4)), 0u);
    CHECK_EQ(build_outline_status(b, sizeof b, good_status(0)), 0u);
}

TEST(outline_messages_take_the_exact_length_and_version_1_only) {
    exact_length_only(good_ego(), 32, parse_ego_state);
    exact_length_only(good_context(), 256, parse_outline_context);
    exact_length_only(good_status(), 64, parse_outline_status);
    uint8_t b[800] = {};
    const Line l = good_line(64, 64);
    const size_t n = build_outline(b, sizeof b, l.h, l.cols);
    CHECK_EQ(n, 140u);
    OutlineView v;
    for (size_t k = 0; k <= n + 2; k++) {          // the checksum made right for each length: the length check alone refuses
        uint8_t t[800];
        memcpy(t, b, sizeof t);
        if (k >= PL_OUTLINE_CHECKED_FROM) reseal(t, k);
        CHECK_EQ(parse_outline(t, k, &v), k == n);
    }
    for (int ver : {0, 2}) { wr16(b, static_cast<uint16_t>(ver)); CHECK(!parse_outline(b, n, &v)); }
}

TEST(ego_state_ranges) {
    uint8_t b[32];
    pl_ego_state out;
    auto ok = [&](const pl_ego_state& s) { memcpy(b, &s, 32); return parse_ego_state(b, 32, &out); };
    pl_ego_state s = good_ego();
    s.speed_mm_s = PL_EGO_SPEED_MAX; CHECK(ok(s));
    s.speed_mm_s = PL_EGO_SPEED_MAX + 1; CHECK(!ok(s));
    s = good_ego(); s.speed_mm_s = 0; s.flags = 0; CHECK(ok(s));   // standing: sent too
    s.flags = 2; CHECK(!ok(s));
    s.flags = 0x8001; CHECK(!ok(s));
    s = good_ego(); s.reserved = 1; CHECK(!ok(s));
}

TEST(outline_context_ranges) {
    uint8_t b[256];
    pl_outline_context out;
    auto ok = [&](const pl_outline_context& c) { memcpy(b, &c, 256); return parse_outline_context(b, 256, &out); };
    pl_outline_context c;
    c = good_context(); c.flags = 0; c.reason = PL_WHY_REDO; CHECK(ok(c));
    c = good_context(); c.flags = 2; CHECK(!ok(c));
    c = good_context(); c.flags = PL_CONTEXT_LEARN | 2; CHECK(!ok(c));   // nothing beside the learn bit
    c = good_context(); c.side = 1; CHECK(ok(c));
    c.side = 0; CHECK(!ok(c));
    c.side = 3; CHECK(!ok(c));
    c = good_context(); c.cameras = 0; CHECK(!ok(c));
    c.cameras = 4; CHECK(!ok(c));
    c.cameras = 0x81; CHECK(!ok(c));
    c = good_context(); c.pad = 1; CHECK(!ok(c));
    c = good_context(); c.reserved = 1; CHECK(!ok(c));
}

TEST(outline_context_camera_blocks_follow_the_mask) {
    uint8_t b[256];
    pl_outline_context out;
    auto ok = [&](const pl_outline_context& c) { memcpy(b, &c, 256); return parse_outline_context(b, 256, &out); };
    CHECK(ok(good_context(1)));                         // camera 0 alone
    CHECK(ok(good_context(2)));                         // camera 1 alone: its block is block 1
    pl_outline_context c = good_context(1);
    for (unsigned cameras : {1u, 2u})                    // a block whose bit is not set is all zero: every byte of it
        for (size_t at = 0; at < sizeof(pl_outline_context_cam); at++) {
            c = good_context(static_cast<uint8_t>(cameras));
            reinterpret_cast<uint8_t*>(&c)[offsetof(pl_outline_context, cam) + (2 - cameras) * sizeof(pl_outline_context_cam) + at] = 1;
            CHECK(!ok(c));
        }
    c = good_context(3); c.cameras = 1; CHECK(!ok(c));  // a filled block whose bit was cleared
    c = good_context(3); c.cameras = 2; CHECK(!ok(c));
    c = good_context(1); c.cameras = 2; CHECK(!ok(c));  // the block in the wrong place
}

TEST(outline_context_camera_ranges) {
    uint8_t b[256];
    pl_outline_context c, out;
    auto ok = [&](const pl_outline_context& x) { memcpy(b, &x, 256); return parse_outline_context(b, 256, &out); };
    for (unsigned i = 0; i < 2; i++) {
        auto set = [&](uint16_t w, uint16_t h, uint8_t role, uint8_t verdict) {
            c = good_context();
            c.cam[i].width = w; c.cam[i].height = h; c.cam[i].role = role; c.cam[i].verdict = verdict;
            c.cam[i].line_checksum = verdict ? 9 : 0;
            c.cam[i].verdict_reason = verdict == PL_VERDICT_REFUSED_NOW ? PL_WHY_CHECKING : verdict == PL_VERDICT_REFUSED ? PL_WHY_TURNED : 0;
            return ok(c);
        };
        CHECK(set(PL_OUTLINE_WIDTH_MAX, PL_OUTLINE_HEIGHT_MAX, 1, PL_VERDICT_REFUSED));
        CHECK(set(PL_OUTLINE_SIZE_MIN, PL_OUTLINE_SIZE_MIN, 0, 0));
        CHECK(!set(PL_OUTLINE_SIZE_MIN - 4, 1080, 0, 0));
        CHECK(!set(1920, PL_OUTLINE_SIZE_MIN - 4, 0, 0));
        CHECK(!set(66, 1080, 0, 0));
        CHECK(!set(1920, 66, 0, 0));
        CHECK(!set(0, 1080, 0, 0));
        CHECK(!set(PL_OUTLINE_WIDTH_MAX + 1, 1080, 0, 0));
        CHECK(!set(1920, 0, 0, 0));
        CHECK(!set(1920, PL_OUTLINE_HEIGHT_MAX + 1, 0, 0));
        CHECK(!set(1920, 1080, 2, 0));
        CHECK(!set(1920, 1080, 0, PL_VERDICT_REFUSED + 1));
        for (unsigned f = 0; f < 9 + 3 + 3 + 8; f++)        // every float of a camera
            for (float bad : {NAN, INFINITY, -INFINITY}) {
                c = good_context();
                wrf32(reinterpret_cast<uint8_t*>(&c) + offsetof(pl_outline_context, cam) + i * sizeof(pl_outline_context_cam) + 4 * f, bad);
                CHECK(!ok(c));
            }
    }
}

TEST(outline_status_ranges) {
    uint8_t b[64];
    pl_outline_status out;
    auto ok = [&](const pl_outline_status& s) { memcpy(b, &s, 64); return parse_outline_status(b, 64, &out); };
    pl_outline_status s = good_status();
    s.storage = PL_STORE_ERROR; CHECK(ok(s));
    s.storage = PL_STORE_ERROR + 1; CHECK(!ok(s));
    CHECK(!ok(good_status(0)));
    s = good_status(); s.cameras = 4; CHECK(!ok(s));
    CHECK(ok(good_status(1)));
    CHECK(ok(good_status(2)));
    for (unsigned cameras : {1u, 2u})                     // every byte of the unset block
        for (size_t at = 0; at < sizeof(pl_outline_status_cam); at++) {
            s = good_status(static_cast<uint8_t>(cameras));
            reinterpret_cast<uint8_t*>(&s)[offsetof(pl_outline_status, cam) + (2 - cameras) * sizeof(pl_outline_status_cam) + at] = 1;
            CHECK(!ok(s));
        }
    s = good_status(); s.cameras = 2; CHECK(!ok(s));
    s = good_status(); s.session = 0; CHECK(!ok(s));      // session and run are never 0
    s = good_status(); s.run = 0; CHECK(!ok(s));
    s = good_status(); s.cam[0].last_pic_age_s = PL_OUTLINE_PIC_NEVER; s.cam[0].judgement_age_s = PL_OUTLINE_JUDGEMENT_NEVER; CHECK(ok(s));
}

TEST(outline_line_ranges_and_checksum) {
    uint8_t b[800], t[800];
    OutlineView v;
    auto built = [&](const Line& l) { return build_outline(b, sizeof b, l.h, l.cols); };
    Line l = good_line(PL_OUTLINE_WIDTH_MAX, PL_OUTLINE_HEIGHT_MAX);
    CHECK_EQ(built(l), 748u);
    l = good_line(PL_OUTLINE_WIDTH_MAX + 1, 1280); CHECK_EQ(built(l), 0u);
    l = good_line(1920, PL_OUTLINE_HEIGHT_MAX + 4); CHECK_EQ(built(l), 0u);
    l = good_line(1920, 0); CHECK_EQ(built(l), 0u);
    l = good_line(64, 64); l.cols[3] = 15; CHECK_EQ(built(l), 140u);
    l.cols[3] = 16; CHECK_EQ(built(l), 0u);                                  // columns are below width / 4
    l = good_line(64, 64); l.h.camera = 1; CHECK(built(l) != 0);
    l.h.camera = 2; CHECK_EQ(built(l), 0u);
    l = good_line(64, 64); l.h.run = 0; CHECK_EQ(built(l), 0u);
    l = good_line(64, 64); l.h.role = 2; CHECK_EQ(built(l), 0u);
    l = good_line(64, 64); l.h.side = 0; CHECK_EQ(built(l), 0u);
    l.h.side = 3; CHECK_EQ(built(l), 0u);
    l = good_line(64, 64); l.h.pad = 1; CHECK_EQ(built(l), 0u);
    l = good_line(64, 64); l.h.pad2 = 1; CHECK_EQ(built(l), 0u);
    l = good_line(64, 64);
    const size_t n = built(l);
    CHECK_EQ(n, 140u);
    for (size_t at : {offsetof(pl_outline, rotation), offsetof(pl_outline, rotation) + 32, offsetof(pl_outline, metres),
                      offsetof(pl_outline, half90), offsetof(pl_outline, half_max), offsetof(pl_outline, support), offsetof(pl_outline, share)})
        for (float bad : {NAN, INFINITY}) {
            memcpy(t, b, n);
            wrf32(t + at, bad);
            reseal(t, n);
            CHECK(!parse_outline(t, n, &v));
        }
    memcpy(t, b, n);                                                         // the count says another length than the height
    wr16(t + offsetof(pl_outline, count), 15);
    reseal(t, n - 2);
    CHECK(!parse_outline(t, n - 2, &v));
    for (size_t at = PL_OUTLINE_CHECKED_FROM; at < n; at += 13) {            // one bit anywhere after the checksum
        memcpy(t, b, n);
        t[at] ^= 1;
        CHECK(!parse_outline(t, n, &v));
    }
    memcpy(t, b, n);                                                         // a column changed inside its range
    wr16(t + sizeof(pl_outline), 1);
    CHECK(!parse_outline(t, n, &v));
    memcpy(t, b, n);
    t[8] ^= 1;
    CHECK(!parse_outline(t, n, &v));
    memcpy(t, b, n);                                                         // the run number is outside the checksum
    wr32(t + offsetof(pl_outline, run), 99);
    CHECK(parse_outline(t, n, &v));
}

// The limits of review finding 2: each bound taken at its last good value and one step past it.
TEST(outline_line_evidence_and_rotation_bounds) {
    uint8_t b[800], t[800];
    OutlineView v;
    const Line base = good_line(64, 64);
    const size_t n = build_outline(b, sizeof b, base.h, base.cols);
    CHECK_EQ(n, 140u);
    auto with_float = [&](size_t at, float x) { memcpy(t, b, n); wrf32(t + at, x); reseal(t, n); return parse_outline(t, n, &v); };
    auto with_u32 = [&](size_t at, uint32_t x) { memcpy(t, b, n); wr32(t + at, x); reseal(t, n); return parse_outline(t, n, &v); };
    for (size_t at : {offsetof(pl_outline, pictures), offsetof(pl_outline, stretches)}) {
        CHECK(with_u32(at, PL_OUTLINE_EVIDENCE_COUNT_MAX));
        CHECK(!with_u32(at, PL_OUTLINE_EVIDENCE_COUNT_MAX + 1));
    }
    for (size_t at : {offsetof(pl_outline, metres), offsetof(pl_outline, half90), offsetof(pl_outline, half_max)}) {
        CHECK(with_float(at, 0.0f));
        CHECK(with_float(at, 1e9f));
        CHECK(!with_float(at, nextafterf(1e9f, INFINITY)));
        CHECK(!with_float(at, -0.001f));
    }
    for (size_t at : {offsetof(pl_outline, support), offsetof(pl_outline, share)}) {
        CHECK(with_float(at, 0.0f));
        CHECK(with_float(at, 1.0f));
        CHECK(!with_float(at, nextafterf(1.0f, 2.0f)));
        CHECK(!with_float(at, -0.001f));
    }
    for (unsigned i = 0; i < 9; i++) {
        const size_t at = offsetof(pl_outline, rotation) + 4 * i;
        CHECK(with_float(at, 1.00009f));
        CHECK(with_float(at, -1.00009f));
        CHECK(!with_float(at, 1.0001f));        // the float nearest 1.0001 is above it: podcalibd would refuse the file
        CHECK(!with_float(at, -1.0001f));
        CHECK(!with_float(at, 2.0f));
    }
    Line l = good_line(PL_OUTLINE_SIZE_MIN, PL_OUTLINE_SIZE_MIN);
    for (unsigned i = 0; i < PL_OUTLINE_COLS_MAX; i++) l.cols[i] = 0;
    CHECK(build_outline(b, sizeof b, l.h, l.cols) != 0);
    for (unsigned bad : {PL_OUTLINE_SIZE_MIN - 4, 66u}) {
        l.h.width = static_cast<uint16_t>(bad); l.h.height = 64; CHECK_EQ(build_outline(b, sizeof b, l.h, l.cols), 0u);
        l.h.width = 64; l.h.height = static_cast<uint16_t>(bad); CHECK_EQ(build_outline(b, sizeof b, l.h, l.cols), 0u);
    }
    l.h.width = 64; l.h.height = 64; l.h.method_version = 0; CHECK_EQ(build_outline(b, sizeof b, l.h, l.cols), 0u);
}

TEST(outline_context_and_status_bounds) {
    uint8_t b[256];
    pl_outline_context c, co;
    auto ok = [&](const pl_outline_context& x) { memcpy(b, &x, 256); return parse_outline_context(b, 256, &co); };
    for (unsigned i = 0; i < 2; i++) {
        const size_t cam = offsetof(pl_outline_context, cam) + i * sizeof(pl_outline_context_cam);
        auto with = [&](size_t at, float x) { c = good_context(); wrf32(reinterpret_cast<uint8_t*>(&c) + cam + at, x); return ok(c); };
        for (unsigned k = 0; k < 9; k++) {
            const size_t at = offsetof(pl_outline_context_cam, rotation) + 4 * k;
            CHECK(with(at, 1.00009f));
            CHECK(with(at, -1.00009f));
            CHECK(!with(at, 1.0001f));
            CHECK(!with(at, -1.0001f));
        }
        for (unsigned k = 0; k < 3; k++) {
            const size_t at = offsetof(pl_outline_context_cam, error_deg) + 4 * k;
            CHECK(with(at, 0.0f));
            CHECK(with(at, 180.0f));
            CHECK(!with(at, -0.001f));
        }
        c = good_context(); c.cam[i].mount_band = PL_OUTLINE_MOUNT_BAND_MAX; CHECK(ok(c));
        c.cam[i].mount_band = PL_OUTLINE_MOUNT_BAND_MAX + 1; CHECK(!ok(c));
    }
    c = good_context(); c.seat = 0; CHECK(!ok(c));       // learning needs a seat
    c.flags = 0; c.reason = PL_WHY_NO_SEAT; CHECK(ok(c));   // paused: no seat is a fact it may state

    pl_outline_status s, so;
    auto st = [&](const pl_outline_status& x) { memcpy(b, &x, 64); return parse_outline_status(b, 64, &so); };
    for (unsigned i = 0; i < 2; i++) {
        s = good_status(); s.cam[i].state = PL_OUTLINE_STATE_MAX; CHECK(st(s));
        s.cam[i].state = PL_OUTLINE_STATE_MAX + 1; CHECK(!st(s));
        s = good_status(); s.cam[i].progress = PL_OUTLINE_PROGRESS_MAX - 1; CHECK(st(s));
        s.cam[i].progress = PL_OUTLINE_PROGRESS_MAX + 1; CHECK(!st(s));
        for (unsigned note = 0; note < 256; note++) { s = good_status(); s.cam[i].note = static_cast<uint8_t>(note); s.cam[i].attempts = 255; CHECK(st(s)); }   // no limit
    }
}

// The agreement rules (models session, design revision 5, sections 5.1 and 5.2).
TEST(outline_status_learned_progress_and_checksum_agree) {
    uint8_t b[64];
    pl_outline_status s, out;
    auto st = [&](const pl_outline_status& x) { memcpy(b, &x, 64); return parse_outline_status(b, 64, &out); };
    for (unsigned i = 0; i < 2; i++)
        for (unsigned state = 0; state <= PL_OUTLINE_STATE_MAX; state++)
            for (unsigned progress : {0u, 99u, 100u})
                for (uint32_t checksum : {0u, 1u, 0xFFFFFFFFu}) {
                    s = good_status();
                    s.cam[i].state = static_cast<uint8_t>(state); s.cam[i].progress = static_cast<uint8_t>(progress); s.cam[i].line_checksum = checksum;
                    const bool learned = state == PL_OUTLINE_STATE_LEARNED;
                    CHECK_EQ(st(s), learned == (progress == 100) && learned == (checksum != 0));
                }
}

TEST(outline_context_verdict_line_and_reason_agree) {
    uint8_t b[256];
    pl_outline_context c, out;
    auto ok = [&](const pl_outline_context& x) { memcpy(b, &x, 256); return parse_outline_context(b, 256, &out); };
    for (unsigned i = 0; i < 2; i++)
        for (unsigned verdict = 0; verdict <= PL_VERDICT_REFUSED; verdict++)
            for (uint32_t checksum : {0u, 7u})
                for (unsigned why = 0; why < 256; why++) {
                    c = good_context();
                    c.cam[i].verdict = static_cast<uint8_t>(verdict); c.cam[i].line_checksum = checksum; c.cam[i].verdict_reason = static_cast<uint8_t>(why);
                    bool fits = why == 0;                                          // not judged, accepted
                    if (verdict == 2) fits = (why >= 1 && why <= 31) || why == 255;
                    if (verdict == 3) fits = why >= 32 && why <= 63;
                    CHECK_EQ(ok(c), fits && (verdict == 0) == (checksum == 0));
                }
}

TEST(outline_context_learns_exactly_without_a_reason_and_needs_a_lens) {
    uint8_t b[256];
    pl_outline_context c, out;
    auto ok = [&](const pl_outline_context& x) { memcpy(b, &x, 256); return parse_outline_context(b, 256, &out); };
    for (unsigned why = 0; why < 256; why++) {          // no limit on the number itself
        c = good_context(); c.reason = static_cast<uint8_t>(why); CHECK_EQ(ok(c), why == 0);
        c.flags = 0; CHECK_EQ(ok(c), why != 0);
    }
    for (unsigned i = 0; i < 2; i++)
        for (unsigned k = 0; k < 2; k++) {              // fx, fy
            const size_t at = offsetof(pl_outline_context, cam) + i * sizeof(pl_outline_context_cam) + offsetof(pl_outline_context_cam, lens) + 4 * k;
            for (float bad : {0.0f, -0.0f, -500.0f}) { c = good_context(); wrf32(reinterpret_cast<uint8_t*>(&c) + at, bad); CHECK(!ok(c)); }
            c = good_context(); wrf32(reinterpret_cast<uint8_t*>(&c) + at, 1e-3f); CHECK(ok(c));
        }
}

// A payload whose CRC-32 really is 0, made by solving the four bytes of car_checksum: only the "not 0" rule can refuse it.
TEST(outline_line_needs_a_seat_and_a_checksum_that_is_not_0) {
    uint8_t b[800];
    OutlineView v;
    Line l = good_line(64, 64);
    for (unsigned i = 0; i < PL_OUTLINE_COLS_MAX; i++) l.cols[i] = 1;
    const size_t n = build_outline(b, sizeof b, l.h, l.cols);
    CHECK_EQ(n, 140u);
    l.h.seat = 0; uint8_t t[800]; CHECK_EQ(build_outline(t, sizeof t, l.h, l.cols), 0u);
    memcpy(t, b, n); wr32(t + offsetof(pl_outline, seat), 0); reseal(t, n); CHECK(!parse_outline(t, n, &v));
    const size_t at = offsetof(pl_outline, car_checksum);
    auto crc_with = [&](uint32_t x) { wr32(b + at, x); return crc32(b + PL_OUTLINE_CHECKED_FROM, n - PL_OUTLINE_CHECKED_FROM); };
    const uint32_t c0 = crc_with(0);
    uint32_t col[32], pick[32];                          // Gaussian elimination over the 32 bits of the field
    for (int i = 0; i < 32; i++) { col[i] = crc_with(1u << i) ^ c0; pick[i] = 1u << i; }
    uint32_t want = c0, x = 0;
    for (int bit = 31, row = 0; bit >= 0; bit--) {
        int p = row;
        while (p < 32 && !(col[p] >> bit & 1)) p++;
        if (p == 32) continue;
        const uint32_t cp = col[p], pp = pick[p];
        col[p] = col[row]; pick[p] = pick[row]; col[row] = cp; pick[row] = pp;
        for (int r = row + 1; r < 32; r++)
            if (col[r] >> bit & 1) { col[r] ^= cp; pick[r] ^= pp; }
        if (want >> bit & 1) { want ^= cp; x ^= pp; }
        row++;
    }
    CHECK_EQ(crc_with(x), 0u);
    reseal(b, n);
    CHECK_EQ(rd32(b + offsetof(pl_outline, checksum)), 0u);
    CHECK(!parse_outline(b, n, &v));
    wr32(b + at, x + 1); reseal(b, n);
    CHECK(parse_outline(b, n, &v));
}

// Every limit and every named number as PLAIN numbers, from the design (learner-on-pod DESIGN revision 5, 5.1 / 5.2, and the
// plan's wire section). The other tests take the constants of podlink.h, so a changed constant passes them; it does not pass here.
TEST(outline_limits_and_numbers_are_the_designs) {
#define NUM(name, value) CHECK_EQ(static_cast<long long>(name), static_cast<long long>(value))
    NUM(PL_MSG_EGO_STATE, 0x0020); NUM(PL_MSG_OUTLINE_CONTEXT, 0x0121); NUM(PL_MSG_OUTLINE_STATUS, 0x0215); NUM(PL_MSG_OUTLINE, 0x0216);
    NUM(PL_FEAT_OUTLINE, 0x8000); NUM(PL_OUTLINE_VERSION, 1);
    NUM(sizeof(pl_ego_state), 32); NUM(sizeof(pl_outline_context), 256); NUM(sizeof(pl_outline_status), 64); NUM(sizeof(pl_outline), 108);
    NUM(sizeof(pl_outline) + 2 * PL_OUTLINE_COLS_MAX, 748);
    NUM(PL_EGO_SPEED_MAX, 100000); NUM(PL_EGO_FORWARD, 1); NUM(PL_CONTEXT_LEARN, 1); NUM(PL_OUTLINE_CAM_MASK, 3);
    NUM(PL_OUTLINE_SIZE_MIN, 64); NUM(PL_OUTLINE_SIZE_STEP, 4); NUM(PL_OUTLINE_WIDTH_MAX, 1920); NUM(PL_OUTLINE_HEIGHT_MAX, 1280);
    NUM(PL_OUTLINE_COLS_MAX, 320);
    CHECK(PL_OUTLINE_ROTATION_MAX == 1.0001);
    NUM(PL_OUTLINE_EVIDENCE_COUNT_MAX, 1000000); CHECK(PL_OUTLINE_EVIDENCE_VALUE_MAX == 1000000000.0f);
    NUM(PL_OUTLINE_PROGRESS_MAX, 100); NUM(PL_OUTLINE_STATE_MAX, 4); NUM(PL_OUTLINE_STATE_LEARNED, 2); NUM(PL_OUTLINE_MOUNT_BAND_MAX, 2);
    NUM(PL_OUTLINE_PIC_NEVER, 65535); NUM(PL_OUTLINE_JUDGEMENT_NEVER, 4294967295LL);
    NUM(PL_VERDICT_NONE, 0); NUM(PL_VERDICT_ACCEPTED, 1); NUM(PL_VERDICT_REFUSED_NOW, 2); NUM(PL_VERDICT_REFUSED, 3);
    NUM(PL_STORE_OK, 0); NUM(PL_STORE_ABSENT, 1); NUM(PL_STORE_WRITE_LIMIT, 2); NUM(PL_STORE_ERROR, 3);
    NUM(PL_NOTE_NONE, 0); NUM(PL_NOTE_SOURCE_SILENT, 1); NUM(PL_NOTE_UNCONFIRMED, 2); NUM(PL_NOTE_FRONT_FIT, 3); NUM(PL_NOTE_HORIZON, 4);
    NUM(PL_NOTE_BAD_GEOMETRY, 5); NUM(PL_NOTE_REFUSED_GIVEN_UP, 6); NUM(PL_NOTE_RELEARNING, 7); NUM(PL_NOTE_EVIDENCE_LOCKED, 8);
    NUM(PL_NOTE_NO_SPEED, 9); NUM(PL_NOTE_PAUSED, 10); NUM(PL_NOTE_LOAD_PAUSE, 11);
    NUM(PL_WHY_NONE, 0); NUM(PL_WHY_NOT_CALIBRATED, 1); NUM(PL_WHY_SIDE_NOT_CONFIRMED, 2); NUM(PL_WHY_MOUNT_INVALID, 3);
    NUM(PL_WHY_SOURCES_DISAGREE, 4); NUM(PL_WHY_HEIGHT_SUSPECT, 5); NUM(PL_WHY_ANGLE_ERROR, 6); NUM(PL_WHY_SEAT_UNREADABLE, 7);
    NUM(PL_WHY_NO_SEAT, 8); NUM(PL_WHY_REDO, 9); NUM(PL_WHY_DISTURBED, 10); NUM(PL_WHY_CHECKING, 11); NUM(PL_WHY_CHECK_ERROR, 12);
    NUM(PL_WHY_UNSETTLED, 13); NUM(PL_WHY_NO_LENS, 14); NUM(PL_WHY_NO_CAR, 15); NUM(PL_WHY_KEY_MISMATCH, 16);
    NUM(PL_WHY_METHOD_VERSION, 17); NUM(PL_WHY_BAD_RECORD, 18);
    NUM(PL_WHY_SHARE, 32); NUM(PL_WHY_BUMP, 33); NUM(PL_WHY_OUTSIDE, 34); NUM(PL_WHY_HORIZON, 35); NUM(PL_WHY_EVIDENCE, 36);
    NUM(PL_WHY_TURNED, 37); NUM(PL_WHY_OTHER, 255);
    NUM(PL_WHY_PASSING_LAST, 31); NUM(PL_WHY_LINE_FIRST, 32); NUM(PL_WHY_LINE_LAST, 63);
#undef NUM
}

TEST(outline_messages_have_names) {
    CHECK(strcmp(msg_name(PL_MSG_EGO_STATE), "EGO_STATE") == 0);
    CHECK(strcmp(msg_name(PL_MSG_OUTLINE_CONTEXT), "OUTLINE_CONTEXT") == 0);
    CHECK(strcmp(msg_name(PL_MSG_OUTLINE_STATUS), "OUTLINE_STATUS") == 0);
    CHECK(strcmp(msg_name(PL_MSG_OUTLINE), "OUTLINE") == 0);
}

TEST(outline_capability_is_bit_15_of_hello) {
    CHECK_EQ(static_cast<uint32_t>(PL_FEAT_OUTLINE), 0x8000u);
    CHECK_EQ(static_cast<int>(PL_MSG_EGO_STATE), 0x0020);
    CHECK_EQ(static_cast<int>(PL_MSG_OUTLINE_CONTEXT), 0x0121);
    CHECK_EQ(static_cast<int>(PL_MSG_OUTLINE_STATUS), 0x0215);
    CHECK_EQ(static_cast<int>(PL_MSG_OUTLINE), 0x0216);
    HelloInfo h;
    CHECK(!pod_offers_outline(h));                      // a HELLO without features
    h.has_features = true;
    h.features = 0xFFFFFFFFu & ~static_cast<uint32_t>(PL_FEAT_OUTLINE);
    CHECK(!pod_offers_outline(h));
    h.features = PL_FEAT_OUTLINE;
    CHECK(pod_offers_outline(h));
    uint8_t b[512];
    const size_t n = build_hello(b, sizeof b, h);
    HelloInfo back;
    CHECK(parse_hello(b, n, &back));
    CHECK(pod_offers_outline(back));
}
