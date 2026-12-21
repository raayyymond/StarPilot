// Comma-only tests of podlinkd/imuhold.h (IMU batches held while the IMU clock warms up), driven the way PodLink::on_imu drives it, with the
// real pl::ImuClock. Built and run by tests/test_podlinkd_imuhold.py together with link/tests/main.cpp.
#include "../imuhold.h"
#include "../../link/sync.hpp"
#include "../../link/tests/test.hpp"

#include <vector>

using namespace pl;
using podlinkd::ImuHold;

namespace {

constexpr int64_t kMs = 1000000, kUs = 1000, kSec = 1000000000;
constexpr double kPeriodPs = 21180000.0;
constexpr uint32_t kTicksPerBatch = 944;   // about 20 ms

struct Out { uint32_t seq; int64_t t_rx; bool convert_req; bool converted; uint8_t first_byte; int64_t pod_time; };

// One simulated session: batches arrive every 20 ms; step() does what on_imu does.
struct Rig {
    ImuClock clk;
    ImuHold hold;
    std::vector<Out> out;
    std::vector<ImuHold::Flush> flushes;
    std::vector<uint8_t> buf = std::vector<uint8_t>(16);
    uint32_t seq = 0;
    int64_t t = 1000 * kSec;
    bool can_hold = true;
    bool clock_reset_each = false;

    auto publisher() {
        return [this](const RxMsg& m, uint32_t lost, bool convert) {
            (void)lost;
            // what publish_imu does: converted = requested and the clock has a fit
            const bool conv = convert && clk.valid();
            out.push_back({static_cast<uint32_t>(m.h.seq), m.t_rx_ns, convert, conv, m.payload[0], conv ? clk.sample_pod_time(kTicksPerBatch * m.h.seq, 0) : 0});
            return conv;
        };
    }
    void step() {
        const int64_t n = static_cast<int64_t>(seq) * kTicksPerBatch;
        const int64_t t_int = 7000 * kSec + static_cast<int64_t>(static_cast<double>(n) * kPeriodPs / 1000.0) + 30 * kUs;
        clk.observe_batch(static_cast<uint32_t>(n), t_int, static_cast<uint32_t>(kPeriodPs));
        RxMsg m;
        m.h.seq = seq;
        m.t_rx_ns = t;
        buf[0] = static_cast<uint8_t>(seq);   // the arrival buffer is reused by the transport: the hold must have copied it
        m.payload = buf.data();
        m.h.payload_len = static_cast<uint32_t>(buf.size());
        const ImuHold::Flush f = hold.on_batch(m, 0, clk.valid(), can_hold, t, publisher());
        if (f.n) flushes.push_back(f);
        buf[0] = 0xEE;
        seq++;
        t += 20 * kMs;
    }
    void check_in_order(size_t from, size_t n_expect) {
        CHECK_EQ(out.size() - from, n_expect);
        for (size_t i = from + 1; i < out.size(); i++) CHECK(out[i].seq == out[i - 1].seq + 1 && out[i].t_rx > out[i - 1].t_rx);
    }
};

}  // namespace

TEST(imuhold_warm_up_holds_then_publishes_all_converted_in_order_with_their_own_stamps) {
    Rig r;
    for (int i = 0; i < 51; i++) { r.step(); CHECK_EQ(r.out.size(), 0u); }   // the fit needs the second 1 s bin: batch 51
    CHECK_EQ(r.hold.size(), 51u);
    r.step();
    CHECK_EQ(r.hold.size(), 0u);
    r.check_in_order(0, 52);
    for (size_t i = 0; i < r.out.size(); i++) {
        CHECK(r.out[i].converted && r.out[i].convert_req);
        CHECK_EQ(r.out[i].seq, static_cast<uint32_t>(i));
        CHECK_EQ(r.out[i].t_rx, 1000 * kSec + static_cast<int64_t>(i) * 20 * kMs);   // its own receive stamp
        CHECK_EQ(r.out[i].first_byte, static_cast<uint8_t>(i));                       // its own payload
    }
    CHECK_EQ(r.flushes.size(), 1u);
    CHECK_EQ(r.flushes[0].n, 51u);
    CHECK_EQ(r.flushes[0].converted, 51u);
    CHECK_EQ(r.flushes[0].held_ns, 51 * 20 * kMs);   // the oldest was held from its arrival to the arrival of batch 51
    // pod times are per message: each batch maps its own ticks, strictly increasing
    for (size_t i = 1; i < r.out.size(); i++) CHECK(r.out[i].pod_time > r.out[i - 1].pod_time);
    // afterwards batches go straight through
    r.step();
    CHECK_EQ(r.out.size(), 53u);
    CHECK_EQ(r.flushes.size(), 1u);
}

TEST(imuhold_cap_overflow_publishes_everything_unconverted_in_order_and_stops_holding) {
    Rig r;
    // an IMU clock that never becomes valid: the batches carry the same tick, so the envelope never gets a second bin
    for (uint32_t i = 0; i < ImuHold::kCap - 1; i++) {
        RxMsg m; m.h.seq = i; m.t_rx_ns = r.t; r.buf[0] = static_cast<uint8_t>(i); m.payload = r.buf.data(); m.h.payload_len = 16;
        auto f = r.hold.on_batch(m, 0, false, true, r.t, r.publisher());
        CHECK_EQ(f.n, 0u);
        r.t += 20 * kMs;
    }
    CHECK_EQ(r.out.size(), 0u);
    CHECK_EQ(r.hold.size(), ImuHold::kCap - 1);
    RxMsg m; m.h.seq = static_cast<uint32_t>(ImuHold::kCap - 1); m.t_rx_ns = r.t; m.payload = r.buf.data(); m.h.payload_len = 16;
    const ImuHold::Flush f = r.hold.on_batch(m, 0, false, true, r.t, r.publisher());
    CHECK_EQ(f.n, ImuHold::kCap);
    CHECK_EQ(f.converted, 0u);
    CHECK(!f.convert);
    CHECK_EQ(r.out.size(), ImuHold::kCap);
    r.check_in_order(0, ImuHold::kCap);
    for (const auto& o : r.out) CHECK(!o.convert_req && !o.converted);
    // not holding any more: the next batch goes out at once (unconverted), still in order
    m.h.seq++; m.t_rx_ns += 20 * kMs;
    const ImuHold::Flush g = r.hold.on_batch(m, 0, false, true, m.t_rx_ns, r.publisher());
    CHECK_EQ(g.n, 0u);
    CHECK_EQ(r.out.size(), ImuHold::kCap + 1);
    CHECK_EQ(r.out.back().seq, ImuHold::kCap);
    CHECK_EQ(r.hold.size(), 0u);
    // once the clock is valid, normal service resumes (and holding is possible again in the next warm-up)
    m.h.seq++; m.t_rx_ns += 20 * kMs;
    r.hold.on_batch(m, 0, true, true, m.t_rx_ns, r.publisher());
    CHECK(r.out.back().convert_req);
    r.hold.reset_policy();
    m.h.seq++;
    r.hold.on_batch(m, 0, false, true, m.t_rx_ns, r.publisher());
    CHECK_EQ(r.hold.size(), 1u);
}

TEST(imuhold_session_end_link_down_or_clock_violation_flushes_unconverted_in_order) {
    // all three are flush(false, ...): the same call PodLink makes in flush_pending_at_end (session end, link down) and clock_violation
    for (const char* why : {"session_end", "clock_violation"}) {
        Rig r;
        for (int i = 0; i < 30; i++) r.step();
        CHECK_EQ(r.hold.size(), 30u);
        const ImuHold::Flush f = r.hold.flush(false, why, r.t, r.publisher());
        CHECK_EQ(f.n, 30u);
        CHECK_EQ(f.converted, 0u);
        CHECK_EQ(f.held_ns, r.t - 1000 * kSec);
        r.check_in_order(0, 30);
        for (const auto& o : r.out) CHECK(!o.convert_req && !o.converted);
        CHECK_EQ(r.hold.size(), 0u);
        CHECK(r.hold.flush(false, why, r.t, r.publisher()).n == 0);   // nothing held: no event
    }
}

TEST(imuhold_a_batch_without_a_link_estimate_flushes_the_older_ones_first) {
    Rig r;
    for (int i = 0; i < 10; i++) r.step();
    r.can_hold = false;   // the link estimate is gone
    r.step();
    r.check_in_order(0, 11);
    for (const auto& o : r.out) CHECK(!o.converted);
    CHECK_EQ(r.flushes.size(), 1u);
    CHECK_EQ(r.flushes[0].n, 10u);
    CHECK_EQ(r.hold.size(), 0u);
}

TEST(imuhold_second_session_after_the_first_warms_up_the_same_way) {
    Rig r;
    for (int i = 0; i < 70; i++) r.step();
    CHECK_EQ(r.out.size(), 70u);
    // a new session: the clock and the policy are reset, batch numbering and ticks start again
    r.clk.reset();
    r.hold.reset_policy();
    r.out.clear();
    r.flushes.clear();
    r.seq = 0;
    r.t += 3 * kSec;
    const int64_t t0 = r.t;
    for (int i = 0; i < 51; i++) { r.step(); CHECK_EQ(r.out.size(), 0u); }
    r.step();
    r.check_in_order(0, 52);
    for (size_t i = 0; i < r.out.size(); i++) {
        CHECK(r.out[i].converted);
        CHECK_EQ(r.out[i].t_rx, t0 + static_cast<int64_t>(i) * 20 * kMs);
    }
    CHECK_EQ(r.flushes.size(), 1u);
    CHECK_EQ(r.flushes[0].n, 51u);
}

TEST(imuhold_oldest_receive_time_is_reported_for_the_service_timeout) {
    Rig r;
    CHECK_EQ(r.hold.oldest_rx_ns(), INT64_MAX);
    r.step(); r.step();
    CHECK_EQ(r.hold.oldest_rx_ns(), 1000 * kSec);
    r.hold.flush(false, "timeout", r.t, r.publisher());
    CHECK_EQ(r.hold.oldest_rx_ns(), INT64_MAX);
}
