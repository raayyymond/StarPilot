// Comma-only tests of podlinkd/imuhold.h (IMU batches held while the IMU clock warms up), driven the way PodLink::on_imu drives it, with the
// real pl::ImuClock. Built and run by tests/test_podlinkd_imuhold.py together with link/tests/main.cpp.
#include "../imuhold.h"
#include "../../link/sync.hpp"
#include "../../link/tests/test.hpp"

#include <string>
#include <vector>

using namespace pl;
using podlinkd::ImuHold;

namespace {

constexpr int64_t kMs = 1000000, kUs = 1000, kSec = 1000000000;
constexpr double kPeriodPs = 21180000.0;
constexpr uint32_t kTicksPerBatch = 944;   // about 20 ms

struct Out { uint32_t seq; int64_t t_rx; bool convert_req; bool converted; uint8_t first_byte; int64_t pod_time; bool held; };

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
        return [this](const RxMsg& m, uint32_t lost, bool convert, bool held) {
            (void)lost;
            // what publish_imu does: converted = requested and the clock has a fit
            const bool conv = convert && clk.valid();
            out.push_back({static_cast<uint32_t>(m.h.seq), m.t_rx_ns, convert, conv, m.payload[0], conv ? clk.sample_pod_time(kTicksPerBatch * m.h.seq, 0) : 0, held});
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
    for (int i = 0; i < 70; i++) { r.step(); CHECK_EQ(r.out.size(), 0u); }   // the first fit: 1 s of data and 20 batches in the newest bin: batch 70
    CHECK_EQ(r.hold.size(), 70u);
    r.step();
    CHECK_EQ(r.hold.size(), 0u);
    r.check_in_order(0, 71);
    for (size_t i = 0; i < r.out.size(); i++) {
        CHECK(r.out[i].converted && r.out[i].convert_req);
        CHECK_EQ(r.out[i].seq, static_cast<uint32_t>(i));
        CHECK_EQ(r.out[i].t_rx, 1000 * kSec + static_cast<int64_t>(i) * 20 * kMs);   // its own receive stamp
        CHECK_EQ(r.out[i].first_byte, static_cast<uint8_t>(i));                       // its own payload
    }
    CHECK_EQ(r.flushes.size(), 1u);
    CHECK_EQ(r.flushes[0].n, 70u);
    CHECK_EQ(r.flushes[0].converted, 70u);
    CHECK_EQ(r.flushes[0].held_ns, 70 * 20 * kMs);
    for (size_t i = 0; i < 70; i++) CHECK(r.out[i].held);
    CHECK(!r.out[70].held);   // the current batch did not wait   // the oldest was held from its arrival to the arrival of batch 51
    // pod times are per message: each batch maps its own ticks, strictly increasing
    for (size_t i = 1; i < r.out.size(); i++) CHECK(r.out[i].pod_time > r.out[i - 1].pod_time);
    // afterwards batches go straight through
    r.step();
    CHECK_EQ(r.out.size(), 72u);
    CHECK_EQ(r.flushes.size(), 1u);
}

TEST(imuhold_age_limit_publishes_everything_unconverted_in_order_and_holding_goes_on) {
    Rig r;
    // an IMU clock that never becomes valid (valid = false is passed): the oldest batch reaches 3 s
    uint32_t i = 0;
    size_t first_flush_at = 0;
    for (; i < 400 && !first_flush_at; i++) {
        RxMsg m; m.h.seq = i; m.t_rx_ns = r.t; r.buf[0] = static_cast<uint8_t>(i); m.payload = r.buf.data(); m.h.payload_len = 16;
        const auto f = r.hold.on_batch(m, 0, false, true, r.t, r.publisher());
        if (f.n) {
            first_flush_at = i + 1;
            CHECK(!f.convert && f.converted == 0 && std::string(f.why) == "age");
            CHECK(f.held_ns >= ImuHold::kMaxAgeNs && f.held_ns < ImuHold::kMaxAgeNs + 40 * kMs);
        }
        r.t += 20 * kMs;
    }
    CHECK_EQ(first_flush_at, 151u);   // 3 s at 20 ms: the 151st batch finds the first one 3.0 s old
    CHECK_EQ(r.out.size(), first_flush_at);   // the current batch went out with the held ones
    r.check_in_order(0, first_flush_at);
    for (const auto& o : r.out) CHECK(!o.convert_req && !o.converted);
    CHECK_EQ(r.hold.size(), 0u);
    // latched: the clock never fits, so no more holding: batches go out at once, unconverted, in order, with no further flush
    const size_t before = r.out.size();
    for (uint32_t k = 0; k < 300; k++) {
        RxMsg m; m.h.seq = 200 + k; m.t_rx_ns = r.t; m.payload = r.buf.data(); m.h.payload_len = 16;
        const auto g = r.hold.on_batch(m, 0, false, true, r.t, r.publisher());
        CHECK_EQ(g.n, 0u);
        CHECK_EQ(r.hold.size(), 0u);
        CHECK_EQ(r.out.size(), before + k + 1);
        CHECK(!r.out.back().held && !r.out.back().convert_req);
        r.t += 20 * kMs;
    }
    CHECK_EQ(r.flushes.size(), 0u);   // (the loop above did not use the rig's flush list: the single age flush is the only one that ever happened)
    // the clock becomes valid: normal service, and the latch is cleared (a new warm-up holds again)
    RxMsg v; v.h.seq = 600; v.t_rx_ns = r.t; v.payload = r.buf.data(); v.h.payload_len = 16;
    r.hold.on_batch(v, 0, true, true, r.t, r.publisher());
    CHECK(r.out.back().convert_req);
    v.h.seq++;
    r.hold.on_batch(v, 0, false, true, r.t, r.publisher());
    CHECK_EQ(r.hold.size(), 1u);
    // a new session / clock violation also clears the latch
    r.hold.flush(false, "session_end", r.t, r.publisher());
    r.hold.on_batch(v, 0, false, true, r.t + 4 * kSec, r.publisher());   // 3 s later it is flushed with "age": latched
    r.hold.on_batch(v, 0, false, true, r.t + 4 * kSec + 3 * kSec, r.publisher());
    r.hold.on_batch(v, 0, false, true, r.t + 4 * kSec + 3 * kSec, r.publisher());
    CHECK_EQ(r.hold.size(), 0u);
    r.hold.reset_policy();
    v.t_rx_ns = r.t + 20 * kSec;
    r.hold.on_batch(v, 0, false, true, r.t + 20 * kSec, r.publisher());
    CHECK_EQ(r.hold.size(), 1u);
}

TEST(imuhold_service_timer_flushes_a_stream_that_stopped_mid_warm_up) {
    Rig r;
    for (int i = 0; i < 10; i++) r.step();
    CHECK_EQ(r.hold.size(), 10u);
    CHECK_EQ(r.hold.flush_if_old(r.t + 2 * kSec, r.publisher()).n, 0u);          // not old enough
    const auto f = r.hold.flush_if_old(r.t + 3 * kSec, r.publisher());          // 3 s after the first one: flushed unconverted
    CHECK_EQ(f.n, 10u);
    CHECK_EQ(f.converted, 0u);
    r.check_in_order(0, 10);
    CHECK_EQ(r.hold.flush_if_old(r.t + 9 * kSec, r.publisher()).n, 0u);          // nothing held: nothing to do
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
    for (int i = 0; i < 100; i++) r.step();
    CHECK_EQ(r.out.size(), 100u);
    // a new session: the clock and the policy are reset, batch numbering and ticks start again
    r.clk.reset();
    r.out.clear();
    r.flushes.clear();
    r.seq = 0;
    r.t += 3 * kSec;
    const int64_t t0 = r.t;
    for (int i = 0; i < 70; i++) { r.step(); CHECK_EQ(r.out.size(), 0u); }
    r.step();
    r.check_in_order(0, 71);
    for (size_t i = 0; i < r.out.size(); i++) {
        CHECK(r.out[i].converted);
        CHECK_EQ(r.out[i].t_rx, t0 + static_cast<int64_t>(i) * 20 * kMs);
    }
    CHECK_EQ(r.flushes.size(), 1u);
    CHECK_EQ(r.flushes[0].n, 70u);
}

TEST(imuhold_oldest_receive_time_is_reported_for_the_service_timeout) {
    Rig r;
    CHECK_EQ(r.hold.oldest_rx_ns(), INT64_MAX);
    r.step(); r.step();
    CHECK_EQ(r.hold.oldest_rx_ns(), 1000 * kSec);
    r.hold.flush(false, "timeout", r.t, r.publisher());
    CHECK_EQ(r.hold.oldest_rx_ns(), INT64_MAX);
}
