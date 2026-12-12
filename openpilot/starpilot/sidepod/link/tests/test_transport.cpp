// Unit tests: Unix-socket transport (message-level interface) and its fault injection (Linux only).
#include <unistd.h>

#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "../transport_unix.hpp"
#include "test.hpp"

using namespace pl;

namespace {
struct Pair {
    BootClock clk;
    std::unique_ptr<UnixTransport> pod, host;
    bool ok = false;
};
void make_pair(Pair* p, const char* tag) {
    const std::string prefix = "/tmp/pltest_" + std::to_string(getpid()) + "_" + tag;
    std::string err;
    p->pod = UnixTransport::listen(prefix, p->clk, &err);
    CHECK(p->pod != nullptr);
    if (!p->pod) return;
    std::thread th([&] { p->host = UnixTransport::connect(prefix, p->clk, 2000, &err); });
    CHECK(p->pod->accept(2000));
    th.join();
    CHECK(p->host != nullptr);
    p->ok = p->pod && p->host;
}
int64_t ms_since(std::chrono::steady_clock::time_point t) {
    return std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t).count();
}
std::vector<uint8_t> frame(uint16_t type, uint32_t seq, size_t n, uint8_t fill) {
    std::vector<uint8_t> p(n, fill), w(wire_size(n));
    frame_encode(w.data(), w.size(), type, seq, p.data(), p.size());
    return w;
}
}  // namespace

TEST(transport_frames_arrive_whole_with_stamps_and_seq) {
    Pair p;
    make_pair(&p, "a");
    if (!p.ok) return;
    std::vector<uint8_t> buf(PL_MAX_MSG_BULK_IN + 64);
    const size_t sizes[] = {16, 480, 1000, 5000};
    for (size_t k = 0; k < 4; k++) {
        const auto w = frame(PL_MSG_DET, static_cast<uint32_t>(k), sizes[k], static_cast<uint8_t>(k + 1));
        int64_t t_tx = 0;
        CHECK_EQ(p.pod->send(Ep::RtIn, w.data(), w.size(), 1000, &t_tx), static_cast<int64_t>(w.size()));
        RxMsg m;
        CHECK_EQ(p.host->recv(&m, buf.data(), buf.size(), 1000), 1);
        CHECK(m.ep == Ep::RtIn);
        CHECK_EQ(m.h.seq, static_cast<uint32_t>(k));
        CHECK_EQ(m.h.payload_len, sizes[k]);
        CHECK_EQ(m.payload[sizes[k] - 1], static_cast<uint8_t>(k + 1));
        CHECK_EQ(static_cast<int64_t>(m.h.t_tx_ns), t_tx);  // the stamp is in the frame, sealed
        CHECK(m.t_rx_ns >= t_tx);
    }
    // host -> pod on both out endpoints arrive on the pod as RtOut / BulkOut
    const auto a = frame(PL_MSG_SYNC_REQ, 0, 16, 9);
    CHECK_EQ(p.host->send(Ep::RtOut, a.data(), a.size(), 1000), static_cast<int64_t>(a.size()));
    RxMsg m;
    CHECK_EQ(p.pod->recv(&m, buf.data(), buf.size(), 1000), 1);
    CHECK(m.ep == Ep::RtOut);
    // oversize / wrong direction
    const auto big = frame(PL_MSG_LOOPBACK_REQ, 0, PL_MAX_MSG_RT_OUT, 0);
    CHECK_EQ(p.host->send(Ep::RtOut, big.data(), big.size(), 1000), TR_OVERFLOW);
    CHECK_EQ(p.host->send(Ep::RtIn, a.data(), a.size(), 1000), TR_OVERFLOW);
    // bulk: a 300 KB frame is a byte stream on the socket and arrives as one frame
    const auto blk = frame(PL_MSG_VIDEO_AU, 7, 300000, 0x5A);
    std::thread w([&] { CHECK_EQ(p.pod->send(Ep::BulkIn, blk.data(), blk.size(), 5000), static_cast<int64_t>(blk.size())); });
    CHECK_EQ(p.host->recv(&m, buf.data(), buf.size(), 3000), 1);
    w.join();
    CHECK(m.ep == Ep::BulkIn);
    CHECK_EQ(m.h.payload_len, 300000u);
    CHECK_EQ(m.wire_len, blk.size());
    CHECK_EQ(p.host->recv(&m, buf.data(), buf.size(), 20), 0);  // timeout
    CHECK_EQ(p.host->stats(Ep::RtIn).msgs, 4u);
    CHECK_EQ(p.host->stats(Ep::BulkIn).msgs, 1u);
}

TEST(transport_delay_jitter_stall) {
    Pair p;
    make_pair(&p, "b");
    if (!p.ok) return;
    const auto w = frame(PL_MSG_ACK, 0, 12, 0);
    uint8_t buf[256];
    RxMsg m;
    p.pod->faults().delay_ns = 20000000;  // 20 ms
    CHECK_EQ(p.pod->send(Ep::RtIn, w.data(), w.size(), 1000), static_cast<int64_t>(w.size()));
    CHECK_EQ(p.host->recv(&m, buf, sizeof buf, 1000), 1);
    CHECK(m.t_rx_ns - static_cast<int64_t>(m.h.t_tx_ns) >= 19000000);  // t_tx was stamped before the delay
    p.pod->faults().delay_ns = 0;
    p.pod->faults().jitter_ns = 30000000;
    int64_t mx = 0;
    for (int i = 0; i < 8; i++) {
        p.pod->send(Ep::RtIn, w.data(), w.size(), 1000);
        p.host->recv(&m, buf, sizeof buf, 1000);
        mx = std::max<int64_t>(mx, m.t_rx_ns - static_cast<int64_t>(m.h.t_tx_ns));
    }
    CHECK(mx >= 5000000 && mx < 200000000);
    p.pod->faults().jitter_ns = 0;
    p.pod->stall_ms(80);
    const auto t0 = std::chrono::steady_clock::now();
    CHECK_EQ(p.pod->send(Ep::RtIn, w.data(), w.size(), 1000), static_cast<int64_t>(w.size()));
    CHECK(ms_since(t0) >= 75);
    CHECK_EQ(p.host->recv(&m, buf, sizeof buf, 1000), 1);
}

TEST(transport_corruption_is_caught_and_counted) {
    Pair p;
    make_pair(&p, "c");
    if (!p.ok) return;
    const auto w = frame(PL_MSG_DET, 1, 200, 0x5A);
    p.pod->faults().corrupt_ppm = 1000000;  // every send
    uint8_t buf[512];
    RxMsg m;
    for (int i = 0; i < 50; i++) p.pod->send(Ep::RtIn, w.data(), w.size(), 1000);
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    CHECK_EQ(p.host->recv(&m, buf, sizeof buf, 10), 0);  // nothing valid got through
    CHECK_EQ(p.host->stats(Ep::RtIn).bad_frames, 50u);
    p.pod->faults().corrupt_ppm = 0;
    p.pod->send(Ep::RtIn, w.data(), w.size(), 1000);
    CHECK_EQ(p.host->recv(&m, buf, sizeof buf, 1000), 1);
    // bulk: corrupted frames cost bytes but the stream resynchronises
    p.pod->faults().corrupt_ppm = 300000;
    std::vector<uint8_t> big(PL_MAX_MSG_BULK_IN);
    int got = 0;
    for (int i = 0; i < 100; i++) {
        const auto b = frame(PL_MSG_VIDEO_AU, static_cast<uint32_t>(i), 1500, 1);
        p.pod->send(Ep::BulkIn, b.data(), b.size(), 1000);
    }
    p.pod->faults().corrupt_ppm = 0;
    const auto last = frame(PL_MSG_VIDEO_AU, 1000, 1500, 1);
    p.pod->send(Ep::BulkIn, last.data(), last.size(), 1000);
    uint32_t last_seq = 0;
    while (p.host->recv(&m, big.data(), big.size(), 300) == 1) { got++; last_seq = m.h.seq; }
    CHECK_EQ(last_seq, 1000u);
    CHECK(got > 40 && got < 101);
    CHECK(p.host->stats(Ep::BulkIn).bad_frames > 0);
}

TEST(transport_disconnect) {
    Pair p;
    make_pair(&p, "d");
    if (!p.ok) return;
    const auto w = frame(PL_MSG_ACK, 0, 12, 0);
    uint8_t buf[128];
    RxMsg m;
    CHECK(p.host->connected());
    std::thread killer([&] { std::this_thread::sleep_for(std::chrono::milliseconds(30)); p.pod->disconnect(); });
    const auto t0 = std::chrono::steady_clock::now();
    const int r = p.host->recv(&m, buf, sizeof buf, 5000);  // blocked consumer wakes up
    killer.join();
    CHECK_EQ(r, static_cast<int>(TR_DISCONNECTED));
    CHECK(ms_since(t0) < 2000);
    CHECK(!p.host->connected());
    CHECK_EQ(p.host->send(Ep::RtOut, w.data(), w.size(), 100), TR_DISCONNECTED);
    CHECK_EQ(p.pod->send(Ep::RtIn, w.data(), w.size(), 100), TR_DISCONNECTED);
    CHECK_EQ(p.pod->recv(&m, buf, sizeof buf, 100), static_cast<int>(TR_DISCONNECTED));
}
