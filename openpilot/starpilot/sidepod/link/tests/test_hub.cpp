// Unit tests: RxHub, the bounded receive queue shared by all transports (portable).
#include <vector>

#include "../transport.hpp"
#include "test.hpp"

using namespace pl;

namespace {
std::vector<uint8_t> make_frame(uint16_t type, uint32_t seq, size_t payload_len, uint8_t fill) {
    std::vector<uint8_t> p(payload_len, fill), w(wire_size(payload_len));
    frame_encode(w.data(), w.size(), type, seq, p.data(), p.size());
    return w;
}
}  // namespace

TEST(hub_rt_messages_keep_order_and_t_rx) {
    RxHub h(1 << 16, 0);
    for (uint32_t i = 0; i < 20; i++) {
        const auto w = make_frame(PL_MSG_DET, i, 10 + i, static_cast<uint8_t>(i));
        h.on_message(Ep::RtIn, w.data(), w.size(), 1000 + i);
    }
    uint8_t buf[256];
    for (uint32_t i = 0; i < 20; i++) {
        RxMsg m;
        CHECK_EQ(h.pop(&m, buf, sizeof buf, 0), 1);
        CHECK_EQ(m.h.seq, i);
        CHECK_EQ(m.t_rx_ns, 1000 + static_cast<int64_t>(i));
        CHECK_EQ(m.h.payload_len, 10 + i);
        CHECK_EQ(m.payload[0], static_cast<uint8_t>(i));
        CHECK_EQ(m.ep == Ep::RtIn, true);
    }
    RxMsg m;
    CHECK_EQ(h.pop(&m, buf, sizeof buf, 0), 0);
    CHECK_EQ(h.stats(Ep::RtIn).msgs, 20u);
}

TEST(hub_rejects_bad_rt_messages_and_counts) {
    RxHub h(1 << 16, 0);
    auto w = make_frame(PL_MSG_DET, 1, 100, 7);
    w[40] ^= 1;  // payload bit
    h.on_message(Ep::RtIn, w.data(), w.size(), 1);
    auto w2 = make_frame(PL_MSG_DET, 2, 100, 7);
    w2.push_back(0);  // trailing byte: not exactly one frame
    h.on_message(Ep::RtIn, w2.data(), w2.size(), 2);
    uint8_t buf[256];
    RxMsg m;
    CHECK_EQ(h.pop(&m, buf, sizeof buf, 0), 0);
    CHECK_EQ(h.stats(Ep::RtIn).bad_frames, 2u);
}

TEST(hub_stream_reassembly_and_resync) {
    RxHub h(1 << 20, 0);
    std::vector<uint8_t> stream;
    for (uint32_t i = 0; i < 10; i++) {
        auto w = make_frame(PL_MSG_VIDEO_AU, i, 3000 + 7 * i, static_cast<uint8_t>(i));
        if (i == 4) w[100] ^= 0x10;  // corrupt one frame
        stream.insert(stream.end(), w.begin(), w.end());
    }
    for (size_t off = 0; off < stream.size(); off += 777) h.on_stream(Ep::BulkIn, stream.data() + off, std::min<size_t>(777, stream.size() - off), static_cast<int64_t>(off));
    std::vector<uint8_t> buf(8192);
    int got = 0;
    RxMsg m;
    uint32_t last = 0;
    while (h.pop(&m, buf.data(), buf.size(), 0) == 1) { got++; last = m.h.seq; }
    CHECK_EQ(got, 9);
    CHECK_EQ(last, 9u);
    CHECK(h.stats(Ep::BulkIn).bad_frames >= 1);
}

TEST(hub_wraps_and_drops_bulk_before_rt) {
    RxHub h(4096, 1024);
    const auto big = make_frame(PL_MSG_VIDEO_AU, 0, 900, 1);
    int accepted = 0;
    for (int i = 0; i < 10; i++) h.on_message(Ep::BulkIn, big.data(), big.size(), i);  // bulk limit = 3072 bytes
    uint8_t buf[2048];
    RxMsg m;
    while (h.pop(&m, buf, sizeof buf, 0) == 1) accepted++;
    CHECK_EQ(accepted, 3);
    CHECK_EQ(h.stats(Ep::BulkIn).dropped, 7u);
    // RT may use the reserve
    for (int i = 0; i < 4; i++) h.on_message(Ep::BulkIn, big.data(), big.size(), i);
    const auto small = make_frame(PL_MSG_ACK, 0, 40, 2);
    int rt_ok = 0;
    for (int i = 0; i < 12; i++) h.on_message(Ep::RtIn, small.data(), small.size(), i);
    while (h.pop(&m, buf, sizeof buf, 0) == 1) rt_ok += m.ep == Ep::RtIn;
    CHECK(rt_ok >= 10);
    // ring wrap: many alternating push / pop cycles with a backlog
    uint32_t next_in = 0, next_out = 0;
    for (int round = 0; round < 500; round++) {
        for (int k = 0; k < 3; k++) { const auto w = make_frame(PL_MSG_DET, next_in, 100 + (next_in % 37) * 13, 3); h.on_message(Ep::RtIn, w.data(), w.size(), 0); next_in++; }
        for (int k = 0; k < 3; k++) { CHECK_EQ(h.pop(&m, buf, sizeof buf, 0), 1); CHECK_EQ(m.h.seq, next_out); next_out++; }
    }
}

TEST(hub_disconnect_drains_then_reports) {
    RxHub h;
    const auto w = make_frame(PL_MSG_ACK, 5, 12, 0);
    h.on_message(Ep::RtIn, w.data(), w.size(), 1);
    h.set_disconnected();
    uint8_t buf[128];
    RxMsg m;
    CHECK_EQ(h.pop(&m, buf, sizeof buf, 10), 1);
    CHECK_EQ(h.pop(&m, buf, sizeof buf, 10), static_cast<int>(TR_DISCONNECTED));
    h.reset_connection();
    CHECK_EQ(h.pop(&m, buf, sizeof buf, 0), 0);
}

TEST(hub_oversize_for_caller_buffer_is_discarded) {
    RxHub h;
    const auto w = make_frame(PL_MSG_DET, 1, 500, 0);
    h.on_message(Ep::RtIn, w.data(), w.size(), 1);
    uint8_t small[64];
    RxMsg m;
    CHECK_EQ(h.pop(&m, small, sizeof small, 0), static_cast<int>(TR_OVERFLOW));
    CHECK_EQ(h.pop(&m, small, sizeof small, 0), 0);
}
