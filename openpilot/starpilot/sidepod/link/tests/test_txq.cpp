// Unit tests: RT priority queue and video queue drop policy.
#include <atomic>
#include <thread>
#include <vector>

#include "../msg.hpp"
#include "../txq.hpp"
#include "test.hpp"

using namespace pl;

namespace {
uint16_t pop_type(RtQueue& q, uint32_t* seq = nullptr, size_t* plen = nullptr) {
    uint8_t buf[PL_MAX_MSG_RT_IN];
    uint16_t t = 0;
    const size_t n = q.pop_frame(buf, sizeof buf, 0, &t);
    if (!n) return 0xFFFF;
    Frame f;
    CHECK(frame_parse(buf, n, &f) == Parse::Ok);
    CHECK_EQ(f.h.msg_type, t);
    if (seq) *seq = f.h.seq;
    if (plen) *plen = f.h.payload_len;
    return t;
}
std::vector<uint8_t> au(uint8_t cam, bool key, uint32_t au_seq, size_t data_len) {
    pl_video_au h = {};
    h.struct_version = 1; h.cam = cam; h.codec = 2; h.flags = key ? PL_AU_KEY : 0; h.au_seq = au_seq;
    std::vector<uint8_t> p(sizeof h + data_len, 0xA5);
    memcpy(p.data(), &h, sizeof h);
    return p;
}
struct Popped { uint8_t cam; uint32_t au_seq; uint16_t flags; uint32_t seq; };
bool vpop(VideoQueue& q, Popped* o) {
    static std::vector<uint8_t> buf(2u << 20);
    uint8_t cam = 0;
    const size_t n = q.pop_frame(buf.data(), buf.size(), 0, &cam);
    if (!n) return false;
    Frame f;
    CHECK(frame_parse(buf.data(), n, &f) == Parse::Ok);
    CHECK_EQ(f.h.msg_type, PL_MSG_VIDEO_AU);
    AuView v;
    CHECK(parse_video_au(f.payload, f.h.payload_len, &v));
    *o = {cam, v.h.au_seq, v.h.flags, f.h.seq};
    return true;
}
}  // namespace

TEST(rtq_classes) {
    CHECK_EQ(rt_class_of(PL_MSG_SYNC_RSP), 0);
    CHECK_EQ(rt_class_of(PL_MSG_CONFIG_STATE), 1);
    CHECK_EQ(rt_class_of(PL_MSG_ACK), 1);
    CHECK_EQ(rt_class_of(PL_MSG_EVENT), 1);
    CHECK_EQ(rt_class_of(PL_MSG_FRAME_META), 2);
    CHECK_EQ(rt_class_of(PL_MSG_DET), 2);
    CHECK_EQ(rt_class_of(PL_MSG_LANE), 2);
    CHECK_EQ(rt_class_of(PL_MSG_IMU), 3);
    CHECK_EQ(rt_class_of(PL_MSG_HEALTH), 4);
    CHECK_EQ(rt_class_of(PL_MSG_OUTLINE_STATUS), 5);
    CHECK_EQ(rt_class_of(PL_MSG_OUTLINE), 5);
    CHECK_EQ(static_cast<int>(kNumRtClasses), 6);
}

TEST(rtq_priority_order_and_fifo_within_class) {
    RtQueue q;
    const uint8_t p[20] = {};
    q.push(PL_MSG_HEALTH, p, 10, 0);
    q.push(PL_MSG_IMU, p, 10, 0);
    q.push(PL_MSG_DET, p, 10, 0);
    q.push(PL_MSG_LANE, p, 10, 0);
    q.push(PL_MSG_FRAME_META, p, 10, 0);
    q.push(PL_MSG_ACK, p, 10, 0);
    q.push(PL_MSG_SYNC_RSP, p, 10, 0);
    q.push(PL_MSG_IMU, p, 20, 0);
    const uint16_t want[] = {PL_MSG_SYNC_RSP, PL_MSG_ACK, PL_MSG_DET, PL_MSG_LANE, PL_MSG_FRAME_META, PL_MSG_IMU, PL_MSG_IMU, PL_MSG_HEALTH};
    uint32_t seq = 0, last = 0;
    size_t plen = 0;
    for (size_t i = 0; i < 8; i++) {
        CHECK_EQ(pop_type(q, &seq, &plen), want[i]);
        if (i) CHECK_EQ(seq, last + 1);  // consecutive: nothing dropped
        last = seq;
        if (i == 6) CHECK_EQ(plen, 20u);  // the second IMU message is the 20-byte one: FIFO inside the class
    }
    CHECK_EQ(pop_type(q), 0xFFFF);
    CHECK_EQ(q.size(), 0u);
    CHECK_EQ(q.bytes(), 0u);
}

TEST(rtq_full_drops_the_outline_first_and_never_health_for_it) {
    RtQueue q;
    uint8_t p[8] = {};
    for (int i = 0; i < 64; i++) CHECK(q.push(i < 2 ? PL_MSG_OUTLINE : PL_MSG_HEALTH, p, 8, 0));
    CHECK(q.push(PL_MSG_HEALTH, p, 8, 0));             // HEALTH displaces a queued outline, not a HEALTH
    CHECK(q.push(PL_MSG_SYNC_RSP, p, 8, 0));
    CHECK_EQ(q.stats().dropped[kClsOutline], 2u);
    CHECK_EQ(q.stats().dropped[kClsHealth], 0u);
    CHECK(!q.push(PL_MSG_OUTLINE_STATUS, p, 8, 0));    // nothing lower queued: the new outline message is the one dropped
    CHECK_EQ(q.stats().dropped[kClsOutline], 3u);
    CHECK_EQ(q.stats().dropped[kClsHealth], 0u);
}

TEST(rtq_full_drops_oldest_of_lowest_class_and_seq_gap_marks_it) {
    RtQueue q;
    uint8_t p[8] = {};
    for (int i = 0; i < 64; i++) { p[0] = static_cast<uint8_t>(i); CHECK(q.push(i < 4 ? PL_MSG_HEALTH : PL_MSG_IMU, p, 8, 0)); }
    // full (64): a SYNC_RSP displaces the oldest HEALTH (lowest class present), not an IMU
    CHECK(q.push(PL_MSG_SYNC_RSP, p, 8, 0));
    CHECK_EQ(q.stats().dropped[kClsHealth], 1u);
    CHECK_EQ(q.size(), 64u);
    // drop the remaining HEALTHs, then IMUs (oldest first)
    for (int i = 0; i < 3; i++) CHECK(q.push(PL_MSG_SYNC_RSP, p, 8, 0));
    CHECK_EQ(q.stats().dropped[kClsHealth], 4u);
    CHECK(q.push(PL_MSG_ACK, p, 8, 0));
    CHECK_EQ(q.stats().dropped[kClsImu], 1u);
    // a new message of the lowest class when everything queued is higher: the new one is dropped
    RtQueue q2;
    for (int i = 0; i < 64; i++) q2.push(PL_MSG_SYNC_RSP, p, 8, 0);
    CHECK(!q2.push(PL_MSG_HEALTH, p, 8, 0));
    CHECK(!q2.push(PL_MSG_IMU, p, 8, 0));
    CHECK_EQ(q2.stats().dropped[kClsHealth], 1u);
    CHECK_EQ(q2.stats().dropped[kClsImu], 1u);
    // same class as everything queued: the oldest of that class goes
    CHECK(q2.push(PL_MSG_SYNC_RSP, p, 8, 0));
    CHECK_EQ(q2.stats().dropped[kClsSync], 1u);
    // seq: 3 messages were dropped before the first pop, so the first message goes out as seq 3, the next as 4
    uint32_t s0 = 0, s1 = 0;
    pop_type(q2, &s0);
    pop_type(q2, &s1);
    CHECK_EQ(s0, 3u);
    CHECK_EQ(s1, 4u);
    // drops between two pops show up as a jump in the next seq
    RtQueue q3;
    q3.push(PL_MSG_HEALTH, p, 8, 0);
    uint32_t a = 0, b = 0;
    pop_type(q3, &a);
    for (int i = 0; i < 64; i++) q3.push(PL_MSG_IMU, p, 8, 0);
    for (int i = 0; i < 5; i++) q3.push(PL_MSG_SYNC_RSP, p, 8, 0);  // displaces 5 IMUs
    pop_type(q3, &b);
    CHECK_EQ(b, a + 1 + 5);
}

TEST(rtq_byte_bound) {
    RtQueue q;
    std::vector<uint8_t> big(8000, 1);
    int accepted = 0;
    for (int i = 0; i < 100; i++) accepted += q.push(PL_MSG_LANE, big.data(), big.size(), 0) ? 1 : 0;
    CHECK(q.bytes() <= 256u * 1024u);
    CHECK_EQ(q.size(), 256u * 1024u / wire_size(8000));
    CHECK(q.stats().dropped[kClsMl] > 0);
    (void)accepted;
    // an oversize message never fits
    std::vector<uint8_t> huge(PL_MAX_MSG_RT_IN, 1);
    CHECK(!q.push(PL_MSG_HEALTH, huge.data(), huge.size(), 0));
}

TEST(rtq_old_ml_dropped_first) {
    RtQueue q;
    const uint8_t p[8] = {};
    for (int i = 0; i < 60; i++) q.push(PL_MSG_DET, p, 8, 0);          // old ML (t = 0)
    for (int i = 0; i < 4; i++) q.push(PL_MSG_IMU, p, 8, 90000000);    // IMU, 90 ms
    CHECK(q.push(PL_MSG_FRAME_META, p, 8, 150000000));                  // now 150 ms: the DETs are 150 ms old
    const RtQueueStats s = q.stats();
    CHECK_EQ(s.dropped_age, 60u);
    CHECK_EQ(s.dropped[kClsImu], 0u);  // the lower class was spared
    CHECK_EQ(q.size(), 5u);
    // FRAME_META is not an ML message for the age rule: it is never age-dropped
    RtQueue q2;
    for (int i = 0; i < 64; i++) q2.push(PL_MSG_FRAME_META, p, 8, 0);
    CHECK(q2.push(PL_MSG_FRAME_META, p, 8, 1000000000));
    CHECK_EQ(q2.stats().dropped_age, 0u);
    CHECK_EQ(q2.stats().dropped[kClsMl], 1u);
}

TEST(rtq_blocking_pop_and_close) {
    RtQueue q;
    uint8_t buf[512];
    const auto t0 = std::chrono::steady_clock::now();
    CHECK_EQ(q.pop_frame(buf, sizeof buf, 30), 0u);  // timeout
    CHECK(std::chrono::steady_clock::now() - t0 >= std::chrono::milliseconds(25));
    std::thread th([&] { std::this_thread::sleep_for(std::chrono::milliseconds(20)); const uint8_t p[4] = {}; q.push(PL_MSG_ACK, p, 4, 0); });
    CHECK(q.pop_frame(buf, sizeof buf, 2000) > 0);  // woken by the push
    th.join();
    std::thread th2([&] { std::this_thread::sleep_for(std::chrono::milliseconds(20)); q.close(); });
    CHECK_EQ(q.pop_frame(buf, sizeof buf, 5000), 0u);  // woken by close
    th2.join();
    q.reset();
    uint32_t s = 99;
    const uint8_t p[4] = {};
    q.push(PL_MSG_ACK, p, 4, 0);
    pop_type(q, &s);
    CHECK_EQ(s, 0u);  // reset restarts seq
}

TEST(rtq_concurrent_producers_account_for_every_message) {
    RtQueue q;
    std::atomic<bool> stop{false};
    std::atomic<uint64_t> accepted{0}, popped{0};
    std::vector<std::thread> prod;
    for (int t = 0; t < 4; t++)
        prod.emplace_back([&, t] {
            uint8_t p[300] = {};
            for (int i = 0; i < 20000; i++) {
                const uint16_t types[] = {PL_MSG_DET, PL_MSG_IMU, PL_MSG_HEALTH, PL_MSG_SYNC_RSP};
                if (q.push(types[(i + t) % 4], p, static_cast<size_t>(8 + (i % 280)), i * 1000ll)) accepted++;
            }
        });
    std::thread cons([&] {
        uint8_t buf[1024];
        uint32_t last_seq = 0;
        bool first = true;
        while (!stop || q.size()) {
            const size_t n = q.pop_frame(buf, sizeof buf, 5);
            if (!n) continue;
            Frame f;
            if (frame_parse(buf, n, &f) != Parse::Ok) { CHECK(false); break; }
            if (!first && static_cast<int32_t>(f.h.seq - last_seq) <= 0) CHECK(false);  // seq strictly increasing
            first = false;
            last_seq = f.h.seq;
            popped++;
        }
    });
    for (auto& t : prod) t.join();
    stop = true;
    cons.join();
    uint64_t dropped = 0;
    for (int c = 0; c < kNumRtClasses; c++) dropped += q.stats().dropped[c];
    CHECK_EQ(popped.load() + dropped, 80000u);  // every message either went out or was counted as dropped
}

TEST(arena_alloc_free_coalesce) {
    ByteArena a(1024);
    size_t o1 = a.alloc(100), o2 = a.alloc(200), o3 = a.alloc(300), o4 = a.alloc(416);
    CHECK(o1 != SIZE_MAX && o2 != SIZE_MAX && o3 != SIZE_MAX && o4 != SIZE_MAX);
    CHECK(a.alloc(8) == SIZE_MAX);  // full
    a.release(o2);
    CHECK(a.alloc(250) == SIZE_MAX);  // hole is only 200
    a.release(o1);
    a.release(o3);
    a.release(o4);
    CHECK(a.alloc(1024) == 0u);  // fully coalesced
}

// ---- video queue ------------------------------------------------------------------------------------------------

TEST(videoq_fifo_and_seq) {
    VideoQueue q;
    for (uint32_t i = 0; i < 5; i++) CHECK(q.push(au(static_cast<uint8_t>(i % 2), i == 0, i, 1000).data(), sizeof(pl_video_au) + 1000));
    Popped p;
    for (uint32_t i = 0; i < 5; i++) {
        CHECK(vpop(q, &p));
        CHECK_EQ(p.au_seq, i);
        CHECK_EQ(p.seq, i);
        CHECK(!(p.flags & PL_AU_DROPPED_BEFORE));
    }
    CHECK(!vpop(q, &p));
}

TEST(videoq_overflow_drops_to_next_keyframe_and_flags) {
    VideoQueue q(1u << 20);
    q.set_limit(110000);
    Popped p;
    const size_t D = 20000, L = sizeof(pl_video_au) + D;
    // cam 0: P1 P2 K3 P4 (queued), cam 1: K0 (interleaved)
    auto push = [&](uint8_t cam, bool key, uint32_t s) { return q.push(au(cam, key, s, D).data(), L); };
    CHECK(push(0, false, 1)); CHECK(push(0, false, 2)); CHECK(push(1, true, 10)); CHECK(push(0, true, 3)); CHECK(push(0, false, 4));
    // 5 x ~20 KB = 100 KB: the next unit does not fit -> cam 0's units before its queued keyframe go (P1, P2)
    CHECK(push(0, false, 5));
    CHECK_EQ(q.stats().dropped[0], 2u);
    CHECK_EQ(q.stats().dropped[1], 0u);
    CHECK_EQ(q.take_idr_request(), 0);  // a keyframe is queued: the stream resumes at it, no IDR needed
    // order: cam1 K10, cam0 K3 (DROPPED_BEFORE), P4, P5
    CHECK(vpop(q, &p)); CHECK(p.cam == 1 && p.au_seq == 10 && !(p.flags & PL_AU_DROPPED_BEFORE));
    CHECK_EQ(p.seq, 2u);  // the endpoint seq skipped the 2 dropped units at the first pop
    CHECK(vpop(q, &p)); CHECK(p.cam == 0 && p.au_seq == 3 && (p.flags & PL_AU_DROPPED_BEFORE));
    CHECK_EQ(p.seq, 3u);
    CHECK(vpop(q, &p)); CHECK(p.au_seq == 4 && !(p.flags & PL_AU_DROPPED_BEFORE));  // flag only on the first unit after the loss
    CHECK(vpop(q, &p)); CHECK(p.au_seq == 5);
}

TEST(videoq_no_keyframe_queued_requests_idr_and_skips_until_key) {
    VideoQueue q(1u << 20);
    q.set_limit(110000);
    Popped p;
    const size_t D = 20000, L = sizeof(pl_video_au) + D;
    auto push = [&](uint8_t cam, bool key, uint32_t s) { return q.push(au(cam, key, s, D).data(), L); };
    CHECK(push(0, true, 0));
    for (uint32_t i = 1; i < 5; i++) CHECK(push(0, false, i));  // K P P P P = 100 KB, full
    CHECK(!push(0, false, 5));                                    // does not fit; first queued unit is a keyframe: nothing to drop
    CHECK_EQ(q.take_idr_request(), 1);
    CHECK_EQ(q.take_idr_request(), 0);                            // cleared
    CHECK(!push(0, false, 6));                                    // skipping until a keyframe
    CHECK(!push(0, false, 7));
    CHECK_EQ(q.stats().dropped[0], 3u);
    CHECK(vpop(q, &p));                                           // make room
    CHECK(vpop(q, &p));
    CHECK(vpop(q, &p));
    CHECK(!push(0, false, 8));                                    // still skipping although there is room
    CHECK(push(0, true, 9));                                      // the keyframe resumes
    CHECK(push(0, false, 10));
    // drain: the first unit after the loss is flagged
    bool flagged = false;
    uint32_t last = 0;
    while (vpop(q, &p)) { if (p.flags & PL_AU_DROPPED_BEFORE) { flagged = true; last = p.au_seq; } }
    CHECK(flagged);
    CHECK_EQ(last, 9u);
}

TEST(videoq_keyframe_supersedes_and_other_camera_untouched) {
    VideoQueue q(1u << 20);
    q.set_limit(110000);
    Popped p;
    const size_t D = 20000, L = sizeof(pl_video_au) + D;
    auto push = [&](uint8_t cam, bool key, uint32_t s) { return q.push(au(cam, key, s, D).data(), L); };
    CHECK(push(0, true, 0)); CHECK(push(0, false, 1)); CHECK(push(1, true, 20)); CHECK(push(1, false, 21)); CHECK(push(0, false, 2));
    // an incoming cam 0 keyframe does not fit: all older cam 0 units are superseded, cam 1 stays
    CHECK(push(0, true, 3));
    CHECK_EQ(q.stats().dropped[0], 3u);
    CHECK_EQ(q.stats().dropped[1], 0u);
    CHECK_EQ(q.take_idr_request(), 0);
    CHECK(vpop(q, &p)); CHECK_EQ(p.au_seq, 20u);
    CHECK(vpop(q, &p)); CHECK_EQ(p.au_seq, 21u);
    CHECK(vpop(q, &p)); CHECK(p.au_seq == 3 && (p.flags & PL_AU_DROPPED_BEFORE));
}

TEST(videoq_limit_formula_and_hard_cap) {
    CHECK_EQ(VideoQueue::limit_for_kbps(1000), 1u << 20);              // 0.5 s = 62.5 KB < 1 MiB
    CHECK_EQ(VideoQueue::limit_for_kbps(50000), 3125000u);             // 0.5 s at 50 Mbit/s
    CHECK_EQ(VideoQueue::limit_for_kbps(200000), 4u << 20);            // capped at 4 MiB
    VideoQueue q;
    q.set_limit(100u << 20);
    std::vector<uint8_t> big = au(0, true, 0, 3u << 20);
    CHECK(q.push(big.data(), big.size()));
    big = au(0, true, 1, 2u << 20);
    CHECK(q.push(big.data(), big.size()) );  // key supersedes the older unit: still within 4 MiB
    CHECK(q.bytes() <= (4u << 20));
}

// A picture between 1 and 2 MiB is one message, also while the queue limit is that of a low configured rate.
TEST(videoq_picture_over_1_mib_passes_at_a_low_rate) {
    VideoQueue q;
    q.set_limit(VideoQueue::limit_for_kbps(4000));
    const size_t D = 3u << 19;   // 1.5 MiB
    std::vector<uint8_t> big = au(0, true, 7, D);
    CHECK(q.push(big.data(), big.size()));
    std::vector<uint8_t> out(PL_MAX_MSG_BULK_IN + 64);
    const size_t n = q.pop_frame(out.data(), out.size(), 0);
    CHECK(n > (1u << 20) && n <= PL_MAX_MSG_BULK_IN);
    Frame f;
    CHECK(frame_parse(out.data(), n, &f, PL_MAX_MSG_BULK_IN) == Parse::Ok);
    CHECK_EQ(f.h.payload_len, big.size());
}
