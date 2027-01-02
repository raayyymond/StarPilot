// Conformance: golden vectors both ways. For every vector: encode(JSON) must equal the .bin, and decode(.bin) must
// equal the JSON. Run from ppusb/link (vectors/ relative) or with PL_VECTORS=<dir>.
#include <stdio.h>
#include <stdlib.h>

#include <set>
#include <string>
#include <vector>

#include "test.hpp"
#include "veccodec.hpp"

namespace {
bool read_file(const std::string& path, std::string* out) {
    FILE* f = fopen(path.c_str(), "rb");
    if (!f) return false;
    out->clear();
    char buf[4096];
    size_t n;
    while ((n = fread(buf, 1, sizeof buf, f)) > 0) out->append(buf, n);
    fclose(f);
    return true;
}
std::string vector_dir() { const char* e = getenv("PL_VECTORS"); return e && *e ? e : "vectors"; }
}  // namespace

TEST(conformance_vectors_both_ways) {
    const std::string dir = vector_dir();
    std::string index;
    CHECK(read_file(dir + "/index.txt", &index));
    std::set<uint16_t> types_seen;
    int count = 0;
    size_t pos = 0;
    while (pos < index.size()) {
        const size_t nl = index.find('\n', pos);
        const std::string base = index.substr(pos, nl - pos);
        pos = nl + 1;
        std::string bin, text, err;
        CHECK(read_file(dir + "/" + base + ".bin", &bin));
        CHECK(read_file(dir + "/" + base + ".json", &text));
        pljson::Value spec;
        if (!pljson::parse(text, &spec, &err)) { printf("  %s: JSON error %s\n", base.c_str(), err.c_str()); CHECK(false); continue; }
        // JSON -> bytes must reproduce the binary
        std::vector<uint8_t> wire;
        if (!plvec::encode_frame(spec, &wire, &err)) { printf("  %s: encode error %s\n", base.c_str(), err.c_str()); CHECK(false); continue; }
        const bool same = wire.size() == bin.size() && memcmp(wire.data(), bin.data(), bin.size()) == 0;
        if (!same) printf("  %s: encoded %zu bytes != golden %zu bytes\n", base.c_str(), wire.size(), bin.size());
        CHECK(same);
        // bytes -> JSON must reproduce the description
        pljson::Value back;
        if (!plvec::decode_frame(reinterpret_cast<const uint8_t*>(bin.data()), bin.size(), &back, &err)) {
            printf("  %s: decode error %s\n", base.c_str(), err.c_str());
            CHECK(false);
            continue;
        }
        const bool eq = pljson::equal(spec, back);
        if (!eq) printf("  %s: decoded description differs from the JSON\n%s\n", base.c_str(), pljson::to_string(back).c_str());
        CHECK(eq);
        types_seen.insert(static_cast<uint16_t>(spec.get("msg_type")->as_u64()));
        // the outline vectors are messages the parsers accept, not only layouts
        pl::Frame fr;
        CHECK(pl::frame_parse(reinterpret_cast<const uint8_t*>(bin.data()), bin.size(), &fr) == pl::Parse::Ok);
        const uint8_t* pp = fr.payload;
        const size_t pn = fr.h.payload_len;
        if (fr.h.msg_type == PL_MSG_EGO_STATE) { pl_ego_state m; CHECK(pl::parse_ego_state(pp, pn, &m)); }
        if (fr.h.msg_type == PL_MSG_OUTLINE_CONTEXT) { pl_outline_context m; CHECK(pl::parse_outline_context(pp, pn, &m)); }
        if (fr.h.msg_type == PL_MSG_OUTLINE_STATUS) { pl_outline_status m; CHECK(pl::parse_outline_status(pp, pn, &m)); }
        if (fr.h.msg_type == PL_MSG_OUTLINE) { pl::OutlineView m; CHECK(pl::parse_outline(pp, pn, &m)); }
        count++;
    }
    CHECK_EQ(count, static_cast<int>(plvec::kNumDescs));
    CHECK_EQ(types_seen.size(), plvec::kNumDescs);  // one vector per message type of the table
    // every message type of section 3.3 that is implemented has a descriptor
    for (uint16_t t : {PL_MSG_HELLO, PL_MSG_ACK, PL_MSG_LOG, PL_MSG_SYNC_REQ, PL_MSG_SYNC_RSP, PL_MSG_LOOPBACK_REQ, PL_MSG_LOOPBACK_RSP,
                       PL_MSG_BW_START, PL_MSG_BW_DATA, PL_MSG_BW_REPORT, PL_MSG_BLOB_BEGIN, PL_MSG_BLOB_CHUNK, PL_MSG_BLOB_END,
                       PL_MSG_BLOB_STATUS, PL_MSG_CONFIG_SET, PL_MSG_CONFIG_STATE, PL_MSG_COMMAND, PL_MSG_FRAME_META, PL_MSG_DET,
                       PL_MSG_LANE, PL_MSG_IMU, PL_MSG_HEALTH, PL_MSG_EVENT, PL_MSG_VIDEO_AU, PL_MSG_KEYFRAME_REQ, PL_MSG_GREY_REQ, PL_MSG_GREY_PIC,
                       PL_MSG_EGO_STATE, PL_MSG_OUTLINE_CONTEXT, PL_MSG_OUTLINE_STATUS, PL_MSG_OUTLINE})
        CHECK(types_seen.count(t) == 1);
}

TEST(conformance_vectors_match_the_message_api) {
    // the vectors also decode through the production parsers, not only the test codec
    const std::string dir = vector_dir();
    std::string bin;
    CHECK(read_file(dir + "/01_hello.bin", &bin));
    pl::Frame f;
    CHECK(pl::frame_parse(reinterpret_cast<const uint8_t*>(bin.data()), bin.size(), &f) == pl::Parse::Ok);
    pl::HelloInfo h;
    CHECK(pl::parse_hello(f.payload, f.h.payload_len, &h));
    CHECK_EQ(h.role, PL_ROLE_POD);
    CHECK_EQ(h.session_id, 3405691582u);
    CHECK_EQ(h.features, 3711u);
    CHECK_EQ(h.n_sensors, 2);
    CHECK_EQ(h.n_models, 2);
    CHECK(strcmp(h.serial, "0123456789abcdef") == 0);
    CHECK_EQ(h.unknown_tlvs, 1);

    CHECK(read_file(dir + "/15_config_set.bin", &bin));
    CHECK(pl::frame_parse(reinterpret_cast<const uint8_t*>(bin.data()), bin.size(), &f) == pl::Parse::Ok);
    pl_config c;
    const pl::CfgCheck r = pl::config_check_payload(f.payload, f.h.payload_len, pl::Caps(), 0, false, &c);
    CHECK(r.ok());
    CHECK_EQ(c.streams, 31);
    CHECK_EQ(c.video_kbps[1], 12000);
    CHECK_EQ(c.det_conf, 0.125f);
    // building the same config with the production builder gives the golden payload
    uint8_t buf[64];
    CHECK_EQ(pl::build_config_set(buf, sizeof buf, c), 64u);
    CHECK(memcmp(buf, f.payload, 64) == 0);

    CHECK(read_file(dir + "/19_det.bin", &bin));
    CHECK(pl::frame_parse(reinterpret_cast<const uint8_t*>(bin.data()), bin.size(), &f) == pl::Parse::Ok);
    pl::ListView v;
    CHECK(pl::parse_det(f.payload, f.h.payload_len, &v));
    CHECK_EQ(v.h.count, 2);
    CHECK_EQ(pl::det_at(v, 0).score, 0.875f);
    CHECK_EQ(pl::det_at(v, 1).kp[2][1], 22.0f);

    CHECK(read_file(dir + "/20_lane.bin", &bin));
    CHECK(pl::frame_parse(reinterpret_cast<const uint8_t*>(bin.data()), bin.size(), &f) == pl::Parse::Ok);
    CHECK(pl::parse_list_hdr(f.payload, f.h.payload_len, &v));
    pl::LaneIter it(v);
    pl_lane_line l;
    const uint8_t* pts;
    int lines = 0;
    while (it.next(&l, &pts)) lines++;
    CHECK(!it.bad());
    CHECK_EQ(lines, 3);

    // the 32-byte LOOPBACK payload makes a 64-byte frame: padded to 65 bytes
    CHECK(read_file(dir + "/06_loopback_req.bin", &bin));
    CHECK_EQ(bin.size(), 65u);
    CHECK(static_cast<uint8_t>(bin[5]) & PL_FLAG_PAD1);
}
