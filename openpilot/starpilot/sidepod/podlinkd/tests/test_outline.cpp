// outline.h (comma side of the pod's outline learner) alone: what is sent and when, what of a pod is kept, the files. Time is given by
// hand. Part of the link program's C++ run (tools/sidepod_link_cpp.sh).
#include <stdlib.h>
#include <sys/stat.h>

#include <string>
#include <vector>

#include "../../link/tests/test.hpp"
#include "../outline.h"

using namespace podlinkd;
namespace ol = podlinkd::outline;

namespace {

constexpr int64_t kMs = ol::kMs, kSec = ol::kSec;
constexpr int64_t kT0 = 1000 * kSec;
constexpr uint32_t kSession = 77;

std::vector<uint8_t> status_msg(uint32_t session, uint64_t t_alive, uint32_t sum0 = 0) {
    pl_outline_status s = {};
    s.cameras = 3;
    s.session = session;
    s.run = 5;
    s.seat = 11;
    s.t_alive_ns = t_alive;
    pl_outline_status_cam cam[2] = {};
    cam[0].state = sum0 ? PL_OUTLINE_STATE_LEARNED : 1;
    cam[0].progress = sum0 ? 100 : 40;
    cam[0].line_checksum = sum0;
    cam[1].state = 1;
    memcpy(s.cam, cam, sizeof cam);
    std::vector<uint8_t> b(sizeof s);
    b.resize(pl::build_outline_status(b.data(), b.size(), s));
    return b;
}

std::vector<uint8_t> line_msg(unsigned cam, uint16_t col = 3) {
    pl_outline h = {};
    h.camera = static_cast<uint8_t>(cam);
    h.run = 5;
    h.role = static_cast<uint8_t>(cam);
    h.side = 1;
    h.method_version = 1;
    h.seat = 11;
    h.width = h.height = 64;
    h.count = 16;
    const float rot[9] = {0, 0, 1, -1, 0, 0, 0, -1, 0};
    memcpy(h.rotation, rot, sizeof rot);
    uint16_t cols[16];
    for (auto& c : cols) c = col;
    std::vector<uint8_t> b(sizeof h + sizeof cols);
    b.resize(pl::build_outline(b.data(), b.size(), h, cols));
    return b;
}

// an exchange with the switch on, a pod connected and a context that left at kT0
struct Open {
    ol::Exchange ex;
    int64_t offset = 0;   // pod time = comma boot time + offset
    bool clock = true;
    Open() {
        ex.set_on(true);
        ex.session("PODA");
        ex.context_went(kT0);
    }
    void status(const std::vector<uint8_t>& b, int64_t now = kT0, bool offered = true) {
        ex.on_status(b.data(), b.size(), offered, kSession, now, [&](int64_t pod, int64_t* boot) { *boot = pod - offset; return clock; });
    }
    void line(const std::vector<uint8_t>& b, int64_t now = kT0, bool offered = true) { ex.on_line(b.data(), b.size(), offered, now); }
    bool got(ol::Said* s) { return ex.take(s, ex.view().epoch); }
    // nothing at all was kept
    bool nothing() {
        ol::Said s;
        return !got(&s);
    }
};

struct Tmp {
    std::string top, dir;
    Tmp() {
        char t[] = "/tmp/olineXXXXXX";
        top = mkdtemp(t);
        dir = top + "/sidepod_outline";
    }
    ~Tmp() {
        const std::string cmd = "rm -rf " + top;
        if (system(cmd.c_str())) {}
    }
    void put(const std::string& name, const char* magic, uint64_t t, const void* body, size_t n, mode_t mode = 0600, uint16_t version = 1) const {
        mkdir(dir.c_str(), 0700);
        const std::string p = dir + "/" + name;
        unlink(p.c_str());
        FILE* f = fopen(p.c_str(), "wb");
        if (!f) return;
        const uint16_t head[2] = {version, 0};
        fwrite(magic, 1, 4, f);
        fwrite(head, 1, 4, f);
        fwrite(&t, 1, 8, f);
        fwrite(body, 1, n, f);
        fclose(f);
        chmod(p.c_str(), mode);
    }
    std::vector<uint8_t> read(const std::string& name) const {
        std::vector<uint8_t> out;
        FILE* f = fopen((dir + "/" + name).c_str(), "rb");
        if (!f) return out;
        int c;
        while ((c = fgetc(f)) != EOF) out.push_back(static_cast<uint8_t>(c));
        fclose(f);
        return out;
    }
    bool has(const std::string& name) const { return access((dir + "/" + name).c_str(), F_OK) == 0; }
};

pl_ego_state ego_body() {
    pl_ego_state e = {};
    e.struct_version = 1;
    e.flags = PL_EGO_FORWARD;
    e.speed_mm_s = 1000;
    e.road_mm = 4242;
    return e;
}

}  // namespace

TEST(outline_c_nothing_goes_out_unless_on_connected_and_young) {
    ol::Exchange ex;
    ol::Ego e, got;
    e.t_boot = kT0;
    ex.session("PODA");
    ex.set_ego(e);                                  // switch off: not even kept
    CHECK(!ex.due_ego(kT0, &got));
    ex.set_on(true);
    CHECK(!ex.due_ego(kT0, &got));
    ex.set_ego(e);
    CHECK(ex.due_ego(kT0, &got) && got.t_boot == e.t_boot);
    CHECK(!ex.due_ego(kT0 + 300 * kMs, &got));      // the same value is never sent twice
    e.t_boot = kT0 + 100 * kMs;
    ex.set_ego(e);
    CHECK(!ex.due_ego(kT0 + 199 * kMs, &got));      // at most one in 200 ms
    CHECK(ex.due_ego(kT0 + 200 * kMs, &got));
    e.t_boot = kT0 + 1000 * kMs;
    ex.set_ego(e);
    CHECK(!ex.due_ego(e.t_boot + 500 * kMs, &got));          // 500 ms old: not sent
    CHECK(ex.due_ego(e.t_boot + 500 * kMs - 1, &got));
    e.t_boot = kT0 + 5000 * kMs;
    ex.set_ego(e);
    CHECK(!ex.due_ego(e.t_boot - 100 * kMs, &got));          // from the future
    ex.set_on(false);
    CHECK(!ex.due_ego(e.t_boot, &got));
    ex.set_on(true);
    CHECK(!ex.due_ego(e.t_boot, &got));             // off forgot it
    ol::Context c, gc;
    c.t_boot = kT0;
    ex.set_context(c, ex.view().epoch + 1);         // read for another session
    CHECK(!ex.due_context(kT0, &gc));
    ex.set_context(c, ex.view().epoch);
    CHECK(!ex.due_context(kT0 + 5 * kSec, &gc));    // 5 s old
    CHECK(ex.due_context(kT0 + 5 * kSec - 1, &gc));
    CHECK(!ex.due_context(kT0 + 5 * kSec - 1, &gc));
    ex.lost();
    ex.set_context(c, ex.view().epoch);
    CHECK(!ex.due_context(kT0, &gc));               // no link
}

TEST(outline_c_a_pod_speaks_only_to_an_open_door) {
    const auto st = status_msg(kSession, kT0);
    const auto ln = line_msg(0);
    {   // no bit 15
        Open o;
        o.status(st, kT0, false);
        o.line(ln, kT0, false);
        CHECK(o.nothing());
        CHECK_EQ(o.ex.count.unasked.load(), 2);
    }
    {   // switch off
        Open o;
        o.ex.set_on(false);
        o.status(st);
        o.line(ln);
        o.ex.set_on(true);
        CHECK(o.nothing());
        CHECK_EQ(o.ex.count.unasked.load(), 2);
    }
    {   // no context yet in this session
        Open o;
        o.ex.session("PODA");
        o.status(st);
        o.line(ln);
        CHECK(o.nothing());
        CHECK_EQ(o.ex.count.unasked.load(), 2);
    }
    {   // the last context 5 s ago
        Open o;
        o.status(st, kT0 + 5 * kSec);
        CHECK(o.nothing());
        Open p;
        p.offset = 0;
        p.status(status_msg(kSession, kT0 + 5 * kSec - 1), kT0 + 5 * kSec - 1);
        ol::Said s;
        CHECK(p.got(&s));
    }
    {   // link lost: what was kept is gone
        Open o;
        o.status(st);
        o.ex.lost();
        CHECK(o.nothing());
        o.line(ln);
        CHECK(o.nothing());
    }
}

TEST(outline_c_valid_status_and_lines_are_kept_as_sent) {
    Open o;
    o.offset = 7 * kSec;   // the pod's clock is ahead
    const auto st = status_msg(kSession, static_cast<uint64_t>(kT0 + o.offset - 30 * kMs));
    const auto l0 = line_msg(0, 3), l1 = line_msg(1, 4);
    o.status(st);
    o.line(l0);
    o.line(l1);
    ol::Said s;
    CHECK(o.got(&s));
    CHECK_EQ(s.status_len, st.size());
    CHECK(memcmp(s.status, st.data(), st.size()) == 0);
    CHECK_EQ(s.t_alive_boot, static_cast<uint64_t>(kT0 - 30 * kMs));   // in the comma's time
    CHECK(s.line_len[0] == l0.size() && memcmp(s.line[0], l0.data(), l0.size()) == 0);
    CHECK(s.line_len[1] == l1.size() && memcmp(s.line[1], l1.data(), l1.size()) == 0);
    CHECK(o.nothing());   // taken
    CHECK_EQ(o.ex.count.dropped(), 0);
}

// A pod that sends anything else: a counter moves and nothing else.
TEST(outline_c_every_broken_message_only_counts) {
    const auto good_st = status_msg(kSession, kT0);
    const auto good_ln = line_msg(0);
    unsigned tried = 0;
    const auto only_counts = [&](const std::vector<uint8_t>& b, bool line) {
        Open o;
        if (line) o.line(b);
        else o.status(b);
        tried++;
        return o.nothing() && o.ex.count.refused.load() == 1 && o.ex.count.dropped() == 1;
    };
    // status: every length but its own, and every rule of outline_status_ok one at a time
    for (size_t n = 0; n <= sizeof(pl_outline_status) + 1; n++) {
        if (n == sizeof(pl_outline_status)) continue;
        auto b = good_st;
        b.resize(n);
        CHECK(only_counts(b, false));
    }
    const size_t c0 = offsetof(pl_outline_status, cam);
    const auto poke = [](std::vector<uint8_t> b, size_t at, uint8_t v) { b[at] = v; return b; };
    CHECK(only_counts(poke(good_st, 0, 2), false));                                                      // version
    CHECK(only_counts(poke(good_st, offsetof(pl_outline_status, cameras), 0), false));
    CHECK(only_counts(poke(good_st, offsetof(pl_outline_status, cameras), 4), false));
    CHECK(only_counts(poke(good_st, offsetof(pl_outline_status, cameras), 2), false));                   // block of a camera not named
    CHECK(only_counts(poke(good_st, offsetof(pl_outline_status, storage), 200), false));
    CHECK(only_counts(poke(good_st, c0 + offsetof(pl_outline_status_cam, state), 9), false));
    CHECK(only_counts(poke(good_st, c0 + offsetof(pl_outline_status_cam, progress), 101), false));
    CHECK(only_counts(poke(good_st, c0 + offsetof(pl_outline_status_cam, progress), 100), false));       // 100 without "learned"
    CHECK(only_counts(poke(good_st, c0 + offsetof(pl_outline_status_cam, line_checksum), 1), false));    // a line without "learned"
    for (unsigned cam = 0; cam < 2; cam++) {   // each camera's block on its own
        const size_t k = c0 + cam * sizeof(pl_outline_status_cam);
        CHECK(only_counts(poke(good_st, k + offsetof(pl_outline_status_cam, state), PL_OUTLINE_STATE_MAX + 1), false));
        CHECK(only_counts(poke(good_st, k + offsetof(pl_outline_status_cam, progress), 101), false));
        auto learned = poke(good_st, k + offsetof(pl_outline_status_cam, state), PL_OUTLINE_STATE_LEARNED);
        CHECK(only_counts(learned, false));                                                              // learned, no 100, no line
        CHECK(only_counts(poke(learned, k + offsetof(pl_outline_status_cam, progress), 100), false));     // learned without a line
        CHECK(only_counts(poke(learned, k + offsetof(pl_outline_status_cam, line_checksum), 1), false));  // learned below 100
    }
    CHECK(only_counts(status_msg(kSession + 1, kT0), false));                                            // another pod session
    for (const char* field : {"session", "run"}) {
        auto b = good_st;
        const size_t at = field[0] == 's' ? offsetof(pl_outline_status, session) : offsetof(pl_outline_status, run);
        for (size_t k = 0; k < 4; k++) b[at + k] = 0;
        CHECK(only_counts(b, false));
    }
    CHECK(only_counts(status_msg(kSession, static_cast<uint64_t>(kT0 + 100 * kMs + 1)), false));         // alive in the future
    {
        Open o;
        o.status(status_msg(kSession, static_cast<uint64_t>(kT0 + 100 * kMs)));
        ol::Said s;
        CHECK(o.got(&s));
    }
    // line: lengths, checksum, and fields behind a right checksum
    for (size_t n : {size_t(0), size_t(1), sizeof(pl_outline) - 1, sizeof(pl_outline), good_ln.size() - 1, good_ln.size() + 1, ol::kLineMax, ol::kLineMax + 1}) {
        auto b = good_ln;
        b.resize(n);
        CHECK(only_counts(b, true));
    }
    const auto resum = [](std::vector<uint8_t> b) {
        const uint32_t c = pl::crc32(b.data() + PL_OUTLINE_CHECKED_FROM, b.size() - PL_OUTLINE_CHECKED_FROM);
        memcpy(b.data() + offsetof(pl_outline, checksum), &c, 4);
        return b;
    };
    CHECK(only_counts(poke(good_ln, 0, 2), true));                                                       // version
    CHECK(only_counts(poke(good_ln, offsetof(pl_outline, camera), 2), true));
    CHECK(only_counts(poke(good_ln, offsetof(pl_outline, pad), 1), true));
    CHECK(only_counts(poke(good_ln, good_ln.size() - 1, 1), true));                                      // checksum
    CHECK(only_counts(resum(poke(good_ln, offsetof(pl_outline, role), 2)), true));
    CHECK(only_counts(resum(poke(good_ln, offsetof(pl_outline, side), 0)), true));
    CHECK(only_counts(resum(poke(good_ln, offsetof(pl_outline, count), 15)), true));
    CHECK(only_counts(resum(poke(good_ln, offsetof(pl_outline, width), 65)), true));
    const auto put = [&](size_t at, const void* v, size_t n) {
        auto b = good_ln;
        memcpy(b.data() + at, v, n);
        return resum(b);
    };
    const uint32_t zero32 = 0, over = PL_OUTLINE_EVIDENCE_COUNT_MAX + 1;
    const uint16_t zero16 = 0, big = 4096, odd_h = 66;
    const float minus = -0.5f, above1 = 1.5f, huge = 1e30f, turned = static_cast<float>(PL_OUTLINE_ROTATION_MAX) * 2.0f;
    CHECK(only_counts(put(offsetof(pl_outline, run), &zero32, 4), true));
    CHECK(only_counts(put(offsetof(pl_outline, pad2), &big, 2), true));
    CHECK(only_counts(put(offsetof(pl_outline, side), "\3", 1), true));
    CHECK(only_counts(put(offsetof(pl_outline, method_version), &zero16, 2), true));
    CHECK(only_counts(put(offsetof(pl_outline, seat), &zero32, 4), true));
    CHECK(only_counts(put(offsetof(pl_outline, width), &big, 2), true));
    CHECK(only_counts(put(offsetof(pl_outline, height), &big, 2), true));
    CHECK(only_counts(put(offsetof(pl_outline, height), &odd_h, 2), true));
    CHECK(only_counts(put(offsetof(pl_outline, pictures), &over, 4), true));
    CHECK(only_counts(put(offsetof(pl_outline, stretches), &over, 4), true));
    CHECK(only_counts(put(offsetof(pl_outline, rotation), &turned, 4), true));
    for (size_t at : {offsetof(pl_outline, metres), offsetof(pl_outline, half90), offsetof(pl_outline, half_max)}) {
        CHECK(only_counts(put(at, &minus, 4), true));
        CHECK(only_counts(put(at, &huge, 4), true));
    }
    for (size_t at : {offsetof(pl_outline, support), offsetof(pl_outline, share)}) {
        CHECK(only_counts(put(at, &minus, 4), true));
        CHECK(only_counts(put(at, &above1, 4), true));
    }
    {   // a line with no checksum
        auto b = good_ln;
        memset(b.data() + offsetof(pl_outline, checksum), 0, 4);
        CHECK(only_counts(b, true));
    }
    {
        auto b = good_ln;   // a column outside the picture
        const uint16_t col = 64;
        memcpy(b.data() + sizeof(pl_outline), &col, 2);
        CHECK(only_counts(resum(b), true));
        b = good_ln;        // a number that is no number
        const uint32_t nan = 0x7fc00000u;
        memcpy(b.data() + offsetof(pl_outline, rotation), &nan, 4);
        CHECK(only_counts(resum(b), true));
    }
    {   // without a clock match nothing of a status is written
        Open o;
        o.clock = false;
        o.status(good_st);
        CHECK(o.nothing() && o.ex.count.no_time.load() == 1);
        Open p;
        p.status(status_msg(kSession, UINT64_MAX));
        CHECK(p.nothing() && p.ex.count.no_time.load() == 1);
    }
    CHECK(tried > 115);
}

TEST(outline_c_at_most_two_a_second) {
    Open o;
    const auto st = status_msg(kSession, kT0);
    const auto ln = line_msg(0);
    for (int i = 0; i < 100; i++) {
        o.status(st, kT0 + i * kMs);
        o.line(ln, kT0 + i * kMs);
    }
    CHECK_EQ(o.ex.count.status.load(), 2);
    CHECK_EQ(o.ex.count.line.load(), 2);
    CHECK_EQ(o.ex.count.flood.load(), 196);
    o.status(st, kT0 + kSec - 1);
    CHECK_EQ(o.ex.count.status.load(), 2);
    o.status(st, kT0 + kSec);
    o.status(st, kT0 + kSec + kMs);
    CHECK_EQ(o.ex.count.status.load(), 4);
}

TEST(outline_c_desk_reads_only_proper_inputs_and_writes_one_file_per_pod) {
    Tmp t;
    ol::Desk desk(t.dir);
    ol::Exchange ex0, ex1;
    ol::Exchange* ex[2] = {&ex0, &ex1};
    int64_t now = kT0;
    const auto turn = [&](bool on) { now += 120 * kMs; desk.service(now, on, ex, 2); };
    const pl_ego_state ego = ego_body();
    pl_outline_context ctx = {};
    ctx.seat = 99;
    ex0.session("PODA");
    ex1.session("PODB");
    t.put("ego", "PEGO", static_cast<uint64_t>(now), &ego, sizeof ego);
    t.put("PODA.context", "PCTX", static_cast<uint64_t>(now), &ctx, sizeof ctx);
    turn(false);                       // off: nothing read, nothing written
    ol::Ego g;
    ol::Context c;
    CHECK(!ex0.due_ego(now, &g) && !ex0.due_context(now, &c));
    turn(true);
    CHECK(ex0.due_ego(now, &g) && g.msg.road_mm == 4242);
    CHECK(ex0.due_context(now, &c) && c.msg.seat == 99);
    CHECK(!ex1.due_context(now, &c));  // each pod its own context
    CHECK(ex1.due_ego(now, &g));       // the speed is for all
    CHECK_EQ(ex0.count.bad_input.load(), 0);
    // refused inputs: magic, version, size, mode, link
    now += kSec;
    struct Bad { const char* magic; uint16_t version; size_t n; mode_t mode; };
    for (const Bad b : {Bad{"PEGX", 1, sizeof ego, 0600}, Bad{"PEGO", 2, sizeof ego, 0600}, Bad{"PEGO", 1, sizeof ego - 1, 0600},
                        Bad{"PEGO", 1, sizeof ego + 1, 0600}, Bad{"PEGO", 1, sizeof ego, 0644}}) {
        uint8_t body[sizeof(pl_ego_state) + 1] = {};
        t.put("ego", "PEGO", static_cast<uint64_t>(now), &ego, sizeof ego);
        turn(true);                    // a good one first, so that the next refusal is counted again
        CHECK(ex0.due_ego(now, &g));
        memcpy(body, &ego, sizeof ego);
        now += kSec;
        const uint32_t before = ex0.count.bad_input.load();
        t.put("ego", b.magic, static_cast<uint64_t>(now), body, b.n, b.mode, b.version);
        turn(true);
        CHECK(!ex0.due_ego(now, &g));
        CHECK_EQ(ex0.count.bad_input.load(), before + 1);
    }
    now += kSec;
    t.put("real", "PEGO", static_cast<uint64_t>(now), &ego, sizeof ego);   // young: only the link keeps it from being sent
    unlink((t.dir + "/ego").c_str());
    CHECK(symlink((t.dir + "/real").c_str(), (t.dir + "/ego").c_str()) == 0);
    turn(true);
    CHECK(!ex0.due_ego(now, &g));

    // output: one file per pod, atomic, 0600; gone with the link, the session and the switch
    const auto st = status_msg(kSession, static_cast<uint64_t>(now));
    const auto ln = line_msg(1);
    const auto say = [&] {
        ex0.context_went(now);
        ex0.on_status(st.data(), st.size(), true, kSession, now, [](int64_t p, int64_t* b) { *b = p; return true; });
        ex0.on_line(ln.data(), ln.size(), true, now);
        turn(true);
    };
    say();
    const auto f = t.read("PODA.outline");
    CHECK_EQ(f.size(), ol::kOutHead + st.size() + ln.size());
    if (f.size() == ol::kOutHead + st.size() + ln.size()) {
        CHECK(memcmp(f.data(), "POUT", 4) == 0 && f[4] == 1 && f[6] == ol::kOutHead);
        uint16_t lens[4];
        memcpy(lens, f.data() + 24, 8);
        CHECK(lens[0] == st.size() && lens[1] == 0 && lens[2] == ln.size() && lens[3] == 0);
        CHECK(memcmp(f.data() + ol::kOutHead, st.data(), st.size()) == 0);
        CHECK(memcmp(f.data() + ol::kOutHead + st.size(), ln.data(), ln.size()) == 0);
    }
    struct stat s;
    CHECK(stat((t.dir + "/PODA.outline").c_str(), &s) == 0 && (s.st_mode & 07777) == 0600);
    CHECK(!t.has("PODA.outline.tmp"));
    CHECK(!t.has("PODB.outline"));
    ex0.lost();
    turn(true);
    CHECK(!t.has("PODA.outline"));
    ex0.session("PODA");
    turn(true);
    say();
    CHECK(t.has("PODA.outline"));
    ex0.session("PODA");               // another pod session
    turn(true);
    CHECK(!t.has("PODA.outline"));
    say();
    CHECK(t.has("PODA.outline"));
    turn(false);                       // switch off
    CHECK(!t.has("PODA.outline"));
    turn(true);
    say();
    t.put("PODZ.outline", "POUT", 1, "", 0);
    CHECK(desk.clean());               // at start and stop: outputs go, inputs stay
    CHECK(!t.has("PODA.outline") && !t.has("PODZ.outline") && t.has("PODA.context"));
}

TEST(outline_c_desk_uses_no_folder_that_is_not_ours_alone) {
    Tmp t;
    mkdir(t.dir.c_str(), 0755);
    chmod(t.dir.c_str(), 0755);
    ol::Desk desk(t.dir);
    CHECK(!desk.clean());
    ol::Exchange ex0;
    ol::Exchange* ex[1] = {&ex0};
    ex0.session("PODA");
    const pl_ego_state ego = ego_body();
    t.put("ego", "PEGO", static_cast<uint64_t>(kT0), &ego, sizeof ego);
    desk.service(kT0, true, ex, 1);
    ol::Ego g;
    CHECK(!ex0.due_ego(kT0, &g));
    const auto st = status_msg(kSession, kT0);
    ex0.context_went(kT0);
    ex0.on_status(st.data(), st.size(), true, kSession, kT0, [](int64_t p, int64_t* b) { *b = p; return true; });
    desk.service(kT0 + kSec, true, ex, 1);
    CHECK(!t.has("PODA.outline"));
    CHECK_EQ(ex0.count.unwritten.load(), 1);
    CHECK(ol::folder_path("a/b").empty());
    CHECK(ol::folder_path("w7") == "/dev/shm/sidepod_outline_w7");
    CHECK(ol::folder_path("") == "/dev/shm/sidepod_outline");
}
