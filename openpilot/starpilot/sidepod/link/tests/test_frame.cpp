// Unit tests: CRC, frame encode / parse, pad rule, resync.
#include <vector>

#include "../crc32.hpp"
#include "../frame.hpp"
#include "test.hpp"

using namespace pl;

namespace {
struct Rng {
    uint64_t s;
    explicit Rng(uint64_t seed) : s(seed) {}
    uint32_t next() { s ^= s << 13; s ^= s >> 7; s ^= s << 17; return static_cast<uint32_t>(s >> 11); }
    uint32_t below(uint32_t n) { return next() % n; }
};
std::vector<uint8_t> make_frame(uint16_t type, uint32_t seq, size_t len, Rng& r, uint64_t t_tx = 0) {
    std::vector<uint8_t> payload(len);
    for (auto& b : payload) b = static_cast<uint8_t>(r.next());
    std::vector<uint8_t> out(wire_size(len));
    const size_t n = frame_encode(out.data(), out.size(), type, seq, payload.data(), len);
    CHECK_EQ(n, out.size());
    if (t_tx) frame_stamp(out.data(), t_tx);
    return out;
}
}  // namespace

TEST(crc_known_values) {
    CHECK_EQ(crc32("123456789", 9), 0xCBF43926u);  // the standard check value
    CHECK_EQ(crc32("", 0), 0u);
    const char* s = "The quick brown fox jumps over the lazy dog";
    CHECK_EQ(crc32(s, strlen(s)), 0x414FA339u);
    // incremental == whole
    CHECK_EQ(crc32_update(crc32("12345", 5), "6789", 4), 0xCBF43926u);
}

TEST(crc_hw_equals_table) {
    Rng r(7);
    std::vector<uint8_t> buf(5000);
    for (auto& b : buf) b = static_cast<uint8_t>(r.next());
    for (size_t len : {size_t(0), size_t(1), size_t(7), size_t(8), size_t(9), size_t(63), size_t(64), size_t(1000), size_t(5000)})
        for (size_t off = 0; off < 3; off++)  // unaligned starts
            if (len + off <= buf.size()) CHECK_EQ(crc32(buf.data() + off, len), crc32_table(0, buf.data() + off, len));
}

TEST(frame_roundtrip_and_header_fields) {
    Rng r(1);
    auto f = make_frame(PL_MSG_DET, 77, 100, r, 123456789012ull);
    CHECK_EQ(f.size(), 132u);
    CHECK_EQ(rd32(f.data()), PL_MAGIC);
    CHECK_EQ(f[4], 2);
    CHECK_EQ(f[5], PL_FLAG_CRC);
    Frame fr;
    CHECK(frame_parse(f.data(), f.size(), &fr) == Parse::Ok);
    CHECK_EQ(fr.h.msg_type, PL_MSG_DET);
    CHECK_EQ(fr.h.seq, 77);
    CHECK_EQ(fr.h.payload_len, 100);
    CHECK_EQ(fr.h.t_tx_ns, 123456789012ull);
    CHECK_EQ(fr.wire_len, 132u);
    // t_tx is stamped after encode and the header CRC covers it: changing it without re-CRC must fail
    f[16] ^= 1;
    CHECK(frame_parse(f.data(), f.size(), &fr) == Parse::BadHeader);
}

TEST(frame_stamp_recomputes_header_crc_only) {
    Rng r(2);
    auto f = make_frame(PL_MSG_IMU, 5, 50, r);
    Frame a, b;
    CHECK(frame_parse(f.data(), f.size(), &a) == Parse::Ok);
    frame_stamp(f.data(), 999);
    CHECK(frame_parse(f.data(), f.size(), &b) == Parse::Ok);
    CHECK_EQ(b.h.t_tx_ns, 999);
    CHECK_EQ(a.h.payload_crc, b.h.payload_crc);
    CHECK(a.h.hdr_crc != b.h.hdr_crc);
}

TEST(pad_rule_at_64_512_1024_boundaries) {
    Rng r(3);
    // payload lengths where 32 + len is a multiple of 64 get one pad byte and PAD1
    for (size_t total : {size_t(64), size_t(128), size_t(512), size_t(1024), size_t(2048), size_t(4096)}) {
        const size_t len = total - 32;
        CHECK_EQ(pad_bytes(len), 1);
        auto f = make_frame(PL_MSG_LOG, 0, len, r);
        CHECK_EQ(f.size(), total + 1);
        CHECK(f[5] & PL_FLAG_PAD1);
        CHECK_EQ(f.back(), 0);
        // never a multiple of 64 (hence of 512 or 1024) on the wire
        CHECK(f.size() % 64 != 0);
        Frame fr;
        CHECK(frame_parse(f.data(), f.size(), &fr) == Parse::Ok);
        CHECK_EQ(fr.wire_len, f.size());
        CHECK_EQ(fr.h.payload_len, len);
    }
    // neighbours do not pad
    for (size_t total : {size_t(63), size_t(65), size_t(511), size_t(513), size_t(1023), size_t(1025), size_t(32)}) {
        auto f = make_frame(PL_MSG_LOG, 0, total - 32, r);
        CHECK_EQ(f.size(), total);
        CHECK(!(f[5] & PL_FLAG_PAD1));
    }
    // every payload length 0..3000: wire size is never a multiple of 64
    for (size_t len = 0; len < 3000; len++) CHECK(wire_size(len) % 64 != 0);
    // SYNC_REQ is 48 bytes on the wire: one packet
    CHECK_EQ(wire_size(sizeof(pl_sync_req)), 48u);
}

TEST(frame_rejects_bad_input) {
    Rng r(4);
    auto f = make_frame(PL_MSG_ACK, 1, 12, r);
    Frame fr;
    CHECK(frame_parse(f.data(), 31, &fr) == Parse::NeedMore);
    CHECK(frame_parse(f.data(), f.size() - 1, &fr) == Parse::NeedMore);
    auto g = f;
    g[40] ^= 0x10;  // payload byte
    CHECK(frame_parse(g.data(), g.size(), &fr) == Parse::BadPayload);
    g = f;
    g[0] ^= 1;  // magic
    CHECK(frame_parse(g.data(), g.size(), &fr) == Parse::BadHeader);
    g = f;
    g[12] ^= 0x40;  // payload_len: header CRC catches it
    CHECK(frame_parse(g.data(), g.size(), &fr) == Parse::BadHeader);
    // payload_len above the bound
    std::vector<uint8_t> big(wire_size(5000)), src(5000, 7);
    CHECK(frame_encode(big.data(), big.size(), 1, 0, src.data(), 5000) > 0);
    CHECK(frame_parse(big.data(), big.size(), &fr, 4096) == Parse::BadHeader);
    // encode into a buffer that is too small
    uint8_t small[40];
    CHECK_EQ(frame_encode(small, sizeof small, 1, 0, src.data(), 100), 0);
}

TEST(parser_streams_arbitrary_chunks_and_unaligned) {
    Rng r(5);
    std::vector<uint8_t> stream;
    std::vector<uint32_t> seqs;
    for (uint32_t i = 0; i < 200; i++) {
        const size_t len = r.below(3) == 0 ? 64 * (1 + r.below(20)) - 32 : r.below(1500);  // include pad lengths
        auto f = make_frame(static_cast<uint16_t>(0x100 + i % 7), i, len, r, 1000 + i);
        stream.insert(stream.end(), f.begin(), f.end());
        seqs.push_back(i);
    }
    for (size_t chunk : {size_t(1), size_t(3), size_t(64), size_t(500), size_t(512), size_t(100000)}) {
        FrameParser p(4096);
        std::vector<uint32_t> got;
        auto sink = [&](const Frame& f) { got.push_back(f.h.seq); CHECK_EQ(f.h.t_tx_ns, 1000 + f.h.seq); };
        for (size_t off = 0; off < stream.size(); off += chunk) p.feed(stream.data() + off, std::min(chunk, stream.size() - off), sink);
        CHECK(got == seqs);
        CHECK_EQ(p.stats().frames, 200);
        CHECK_EQ(p.stats().hdr_crc_errors + p.stats().payload_crc_errors, 0);
        CHECK_EQ(p.buffered(), 0u);
    }
}

TEST(parser_resyncs_after_corruption) {
    Rng r(6);
    const int N = 300;
    std::vector<std::vector<uint8_t>> frames;
    for (int i = 0; i < N; i++) frames.push_back(make_frame(PL_MSG_DET, static_cast<uint32_t>(i), 20 + r.below(600), r, 5));
    // damage a subset: flip a byte (in header or payload), and insert garbage (with a fake magic) between frames
    std::vector<uint8_t> stream;
    std::vector<bool> intact(N, true);
    for (int i = 0; i < N; i++) {
        auto f = frames[static_cast<size_t>(i)];
        if (i % 10 == 3) { f[r.below(static_cast<uint32_t>(f.size() - 1))] ^= static_cast<uint8_t>(1u << r.below(8)); intact[static_cast<size_t>(i)] = false; }
        if (i % 17 == 5) {  // truncated frame: lost bytes in the middle
            f.erase(f.begin() + 40, f.begin() + 46);
            intact[static_cast<size_t>(i)] = false;
        }
        if (i % 13 == 7) {  // garbage including a magic and a bogus header
            const uint8_t junk[] = {0x55, 0x50, 0x55, 0x53, 0x42, 0x50, 0x55, 0x53, 0x42, 1, 2, 3, 4, 5};
            stream.insert(stream.end(), junk, junk + sizeof junk);
        }
        stream.insert(stream.end(), f.begin(), f.end());
    }
    FrameParser p(4096);
    std::vector<uint32_t> got;
    auto sink = [&](const Frame& f) { got.push_back(f.h.seq); };
    for (size_t off = 0; off < stream.size(); off += 97) p.feed(stream.data() + off, std::min<size_t>(97, stream.size() - off), sink);
    // every intact frame must come out, in order, exactly once; no corrupt frame may come out
    size_t k = 0;
    for (int i = 0; i < N; i++) {
        if (!intact[static_cast<size_t>(i)]) continue;
        while (k < got.size() && got[k] != static_cast<uint32_t>(i)) k++;
        CHECK(k < got.size());
        k++;
    }
    for (uint32_t s : got) CHECK(intact[s]);
    CHECK(p.stats().hdr_crc_errors + p.stats().payload_crc_errors > 0);
    CHECK(p.stats().skipped_bytes > 0);
}

TEST(parser_truncated_header_waits_then_completes) {
    Rng r(8);
    auto f = make_frame(PL_MSG_HEALTH, 9, 112, r);
    FrameParser p(4096);
    int n = 0;
    auto sink = [&](const Frame&) { n++; };
    p.feed(f.data(), 20, sink);
    CHECK_EQ(n, 0);
    CHECK_EQ(p.buffered(), 20u);
    p.feed(f.data() + 20, f.size() - 20, sink);
    CHECK_EQ(n, 1);
}

// ---- hostile input: bounded work per fed byte (port of the reviewer's parse_dos.cpp) -------------------------------
// A header costs its sender nothing: magic + fields + the public header CRC. With a payload_len near the maximum every
// such header used to cost a CRC over ~1 MiB (2 MiB of forged headers = 63.6 s CPU). The parser now pays payload CRCs
// from a credit of 4 bytes per fed byte (capped): the total work is linear in the input.
#include <chrono>

namespace {
void forged_header(uint8_t* h, uint32_t payload_len, uint32_t seq) {
    wr32(h + 0, PL_MAGIC);
    h[4] = PL_PROTO_VERSION;
    h[5] = static_cast<uint8_t>(PL_FLAG_CRC);
    wr16(h + 6, PL_MSG_DET);
    wr32(h + 8, seq);
    wr32(h + 12, payload_len);
    wr64(h + 16, 0);
    wr32(h + 24, 0x12345678u);   // payload CRC that no payload matches
    frame_fix_hdr_crc(h);
}
double seconds_since(std::chrono::steady_clock::time_point t0) {
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
}
}  // namespace

TEST(parser_forged_large_headers_cost_linear_work) {
    const uint32_t kMax = 1u << 20;
    const size_t total = 2u << 20;   // 2 MiB of back-to-back forged headers, each claiming kMax payload bytes
    std::vector<uint8_t> flood(total);
    for (size_t o = 0; o + PL_HDR_SIZE <= total; o += PL_HDR_SIZE) forged_header(flood.data() + o, kMax, static_cast<uint32_t>(o / PL_HDR_SIZE));
    FrameParser p(kMax);
    uint64_t frames = 0;
    auto sink = [&](const Frame&) { frames++; };
    const auto t0 = std::chrono::steady_clock::now();
    for (size_t off = 0; off < total; off += 4096) p.feed(flood.data() + off, std::min<size_t>(4096, total - off), sink);
    const double dt = seconds_since(t0);
    CHECK_EQ(frames, 0);
    const uint64_t cap = 2 * static_cast<uint64_t>(kMax) + 65536;
    const uint64_t n_calls = total / 4096;
    // work: payload CRCs <= 4 x fed + the initial credit; header CRCs 28 bytes per magic match (<= 1 per 4 fed bytes, +1 per call)
    const uint64_t bound = 4 * static_cast<uint64_t>(total) + cap + 28 * (total / 4 + n_calls);
    printf("    forged flood: %.3f s, %llu crc bytes for %zu fed (bound %llu), %llu budget skips\n", dt,
           static_cast<unsigned long long>(p.stats().crc_bytes), total, static_cast<unsigned long long>(bound),
           static_cast<unsigned long long>(p.stats().budget_skips));
    CHECK(p.stats().crc_bytes <= bound);
    CHECK(dt < 5.0);   // the unfixed parser needed 63.6 s for the same input
    // the stream resynchronises once the flood ends: valid frames behind it come out
    Rng r(9);
    std::vector<uint8_t> tail;
    std::vector<uint32_t> seqs;
    for (uint32_t i = 0; i < 1600; i++) {   // 3.2 MB: the last forged claim may park up to 1 MiB of it
        auto f = make_frame(PL_MSG_DET, i, 2000, r, 5);
        tail.insert(tail.end(), f.begin(), f.end());
        seqs.push_back(i);
    }
    std::vector<uint32_t> got;
    auto sink2 = [&](const Frame& f) { got.push_back(f.h.seq); };
    for (size_t off = 0; off < tail.size(); off += 4096) p.feed(tail.data() + off, std::min<size_t>(4096, tail.size() - off), sink2);
    CHECK(got.size() >= 1000);                   // all but what the last forged claim swallowed while it waited for its 1 MiB
    CHECK(!got.empty() && got.back() == 1599);   // and the newest frame is there
}

TEST(parser_byte_at_a_time_hostile_stream_is_bounded) {
    const uint32_t kMax = 1u << 20;
    std::vector<uint8_t> s;
    for (int i = 0; i < 64; i++) { uint8_t h[PL_HDR_SIZE]; forged_header(h, kMax - 1 - static_cast<uint32_t>(i), static_cast<uint32_t>(i)); s.insert(s.end(), h, h + PL_HDR_SIZE); }
    Rng r(3);
    for (size_t i = 0; i < 300000; i++) s.push_back(static_cast<uint8_t>(r.next()));
    FrameParser p(kMax);
    auto sink = [&](const Frame&) {};
    const auto t0 = std::chrono::steady_clock::now();
    for (uint8_t b : s) p.feed(&b, 1, sink);
    const double dt = seconds_since(t0);
    // worst case 4 payload-CRC bytes + one 28-byte header CRC per fed byte, plus the initial credit
    CHECK(p.stats().crc_bytes <= 33 * s.size() + 2 * static_cast<uint64_t>(kMax) + 65536);
    CHECK(dt < 5.0);
}

TEST(parser_payload_corruption_inside_a_frame_still_costs_one_crc) {
    Rng r(11);
    auto f = make_frame(PL_MSG_DET, 1, 800, r, 5);
    f[100] ^= 0x40;
    auto g = make_frame(PL_MSG_DET, 2, 800, r, 5);
    FrameParser p(4096);
    std::vector<uint32_t> got;
    auto sink = [&](const Frame& fr) { got.push_back(fr.h.seq); };
    p.feed(f.data(), f.size(), sink);
    p.feed(g.data(), g.size(), sink);
    CHECK(got == std::vector<uint32_t>{2});
    CHECK_EQ(p.stats().payload_crc_errors, 1);
}
