// Comma-only tests of podlinkd/prehold.h (the video held while the recorder has no file), driven the way Recorder::hold drives it.
// Built and run by tests/test_podlinkd_prestart.py together with link/tests/main.cpp.
#include "../prehold.h"
#include "../../link/tests/test.hpp"

#include <vector>

using podlinkd::AuInfo;
using podlinkd::PreHold;
using podlinkd::keep_by_time;
using podlinkd::pre_hold_limit;

namespace {

constexpr int64_t kFrameNs = 50000000;   // 20 pictures a second

// One camera: picture n (1, 2, ...), every `gop`-th a keyframe. given_up = the au_seq of every unit reported as not written, in order.
struct Cam {
    PreHold hold;
    uint32_t gop, kbps, seq = 0;
    size_t limit;
    bool by_time;
    std::vector<uint32_t> given_up;
    size_t peak = 0;
    std::vector<uint8_t> buf = std::vector<uint8_t>(2u << 20);

    Cam(uint32_t gop_, uint32_t kbps_) : gop(gop_), kbps(kbps_), limit(pre_hold_limit(kbps_, gop_, 20)), by_time(keep_by_time(gop_, 20)) {}

    uint8_t codec = 2;

    void step(size_t len, int64_t jitter_ns = 0, int force_key = 0) {
        AuInfo a;
        a.codec = codec;
        a.au_seq = ++seq;
        a.sof_pod = static_cast<uint64_t>(1000000000 + seq * kFrameNs + jitter_ns);
        const bool key = (seq - 1) % gop == 0 || force_key;
        const auto drop = [this](const AuInfo& u) { given_up.push_back(u.au_seq); };
        if (!key && hold.empty()) { given_up.push_back(a.au_seq); return; }
        if (!hold.push(a, buf.data(), len, key, limit, by_time, drop)) given_up.push_back(a.au_seq);
        if (hold.bytes() > peak) peak = hold.bytes();
    }
    // every picture is either held or reported, once, oldest first: the reports are 1 .. first held - 1
    void check_counts() const {
        CHECK_EQ(given_up.size() + hold.size(), seq);
        for (size_t i = 0; i < given_up.size(); i++) CHECK_EQ(given_up[i], i + 1);
        if (!hold.empty()) { CHECK(hold.front().key); CHECK_EQ(hold.front().info.au_seq, given_up.size() + 1); }
    }
};

}  // namespace

TEST(prehold_rule_by_configuration) {
    CHECK(!keep_by_time(20, 20));                                // default quality: a keyframe every second
    CHECK(keep_by_time(1, 20));                                  // max
    CHECK(!keep_by_time(0, 20));
    CHECK(!keep_by_time(20, 0));
    CHECK_EQ(pre_hold_limit(4000, 20, 20), 2u << 20);            // as before the time rule: record
    CHECK_EQ(pre_hold_limit(12000, 20, 20), 2u << 20);           // high: 1.875 MB, the 2 MiB floor
    CHECK_EQ(pre_hold_limit(25000, 20, 20), 3906250);            // max on an old pod
    CHECK_EQ(pre_hold_limit(80000, 20, 20), 6u << 20);
    CHECK_EQ(pre_hold_limit(80000, 1, 20), 12187500);            // max: 1.25 x 0.975 s x 10 MB/s
    CHECK_EQ(pre_hold_limit(160000, 1, 20), 12u << 20);          // the cap
}

TEST(prehold_all_keyframes_keeps_about_a_second) {
    Cam c(1, 80000);
    for (int i = 0; i < 100; i++) c.step(500000);
    CHECK_EQ(c.hold.size(), 20);                                 // the 20 pictures of one default-quality group, not one
    c.check_counts();
    Cam j(1, 80000);                                             // jitter of the capture stamps does not change the number
    for (int i = 0; i < 101; i++) j.step(500000, i % 2 ? 2000000 : -2000000);
    CHECK_EQ(j.hold.size(), 20);
    j.check_counts();
}

TEST(prehold_default_quality_keeps_the_newest_group_only) {
    Cam c(20, 4000);
    for (uint32_t i = 1; i <= 200; i++) {
        c.step(i % 20 == 1 ? 120000 : 22000, i % 3 ? 3000000 : -40000000);   // stamps off by up to 40 ms change nothing
        CHECK_EQ(c.hold.size(), (i - 1) % 20 + 1);
    }
    c.check_counts();
    c.step(22000, 0, 1);                                         // an asked-for keyframe in the middle of a group replaces it, as before
    c.step(22000);
    c.step(22000, 0, 1);
    CHECK_EQ(c.hold.size(), 1);
    c.check_counts();
}

TEST(prehold_default_quality_overflow_gives_up_the_group) {
    Cam c(20, 4000);
    for (int i = 0; i < 10; i++) c.step(300000);                 // 2 MiB holds six of these
    CHECK(c.hold.empty());
    CHECK_EQ(c.given_up.size(), 10);
    c.check_counts();
}

TEST(prehold_byte_cap_four_cameras_at_80_mbit) {
    // four cameras at 80 Mbit/s: 500 kB a picture as configured, and an encoder running 30 % over (650 kB)
    for (size_t len : {static_cast<size_t>(500000), static_cast<size_t>(650000), static_cast<size_t>(2000000)}) {
        std::vector<Cam> cams(4, Cam(1, 80000));
        for (int i = 0; i < 100; i++) for (auto& c : cams) c.step(len);
        size_t total = 0;
        for (auto& c : cams) {
            CHECK(c.peak <= c.limit);
            CHECK(c.limit <= (12u << 20));
            CHECK_EQ(c.hold.size(), std::min<size_t>(20, c.limit / len));   // the newest that fit: the oldest go first
            c.check_counts();
            total += c.peak;
        }
        CHECK(total <= (48u << 20));
    }
}

TEST(prehold_byte_cap_drops_whole_groups_from_the_front) {
    Cam c(5, 80000);                                             // keyframes 0.25 s apart: the time rule, groups of five
    for (int i = 0; i < 100; i++) c.step(1000000);
    CHECK(c.peak <= c.limit);
    CHECK(c.hold.front().key);
    CHECK(c.hold.size() >= 6 && c.hold.size() <= 12);
    c.check_counts();
    Cam one(5, 80000);                                           // a single group that does not fit: given up, wait for the next keyframe
    one.limit = 2500000;
    for (int i = 0; i < 4; i++) one.step(1000000);
    CHECK(one.hold.empty());
    CHECK_EQ(one.given_up.size(), 4);
    one.check_counts();
}

TEST(prehold_unit_count_bound_and_clock_restart) {
    Cam c(1, 80000);
    for (int i = 0; i < 400; i++) c.step(10, -(i * kFrameNs));   // a pod whose capture time never moves
    CHECK_EQ(c.hold.size(), podlinkd::kPendMaxUnits);
    c.check_counts();
    c.step(10, -402 * kFrameNs);                                 // the capture clock went back (a new pod clock): the old units go
    CHECK_EQ(c.hold.size(), 1);
    c.check_counts();
}

TEST(prehold_another_codec_gives_up_the_held_pictures) {
    for (uint32_t gop : {1u, 5u, 20u}) {
        Cam c(gop, 4000);
        for (int i = 0; i < 12; i++) c.step(1000);
        const size_t held = c.hold.size();
        CHECK(held > 0);
        c.codec = 1;                                             // the codec setting changed: the pod's next picture is a keyframe
        c.step(1000, 0, 1);
        CHECK_EQ(c.hold.size(), 1);
        CHECK_EQ(c.hold.front().info.codec, 1);
        c.check_counts();                                        // each given-up picture reported once, oldest first
        c.step(1000);
        for (const auto& u : c.hold.take()) CHECK_EQ(u.info.codec, 1);
    }
    Cam d(20, 4000);                                             // another codec without a keyframe: nothing left that it could follow
    for (int i = 0; i < 5; i++) d.step(1000);
    d.codec = 1;
    d.step(1000);
    CHECK(d.hold.empty());
    CHECK_EQ(d.given_up.size(), 6);
    for (size_t i = 0; i < d.given_up.size(); i++) CHECK_EQ(d.given_up[i], i + 1);
}
