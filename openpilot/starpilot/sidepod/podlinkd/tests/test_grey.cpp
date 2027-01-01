// podlinkd's grey-picture side (grey.h): rounding, the request file, when a request is due, and what the folder gets.
#include <stdlib.h>

#include <string>

#include "../../link/tests/test.hpp"
#include "../grey.h"

using namespace podlinkd::grey;

namespace {
std::string temp_folder() {
    char t[] = "/tmp/greytestXXXXXX";
    return std::string(mkdtemp(t));
}
void put_request(const std::string& dir, uint32_t number, uint64_t t_ns) {
    uint8_t raw[kRequestBytes] = {'P', 'G', 'R', 'Q', 1, 0, 0, 0};
    memcpy(raw + 8, &number, 4);
    memcpy(raw + 12, &t_ns, 8);
    const int fd = ::open((dir + "/PA.0.req").c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0600);
    ::fchmod(fd, 0600);
    if (::write(fd, raw, sizeof raw) != static_cast<ssize_t>(sizeof raw)) abort();
    ::close(fd);
}
bool exists(const std::string& p) { struct stat st; return ::lstat(p.c_str(), &st) == 0; }
Picture picture(uint64_t t_ns) {
    Picture p;
    p.width = 16; p.height = 4; p.t_ns = t_ns; p.number = 7; p.uncertainty = 3;
    p.px.assign(64, 100);
    return p;
}
}  // namespace

TEST(grey_uncertainty_is_rounded_up_and_never_zero) {
    CHECK_EQ(uncertainty_01ms(0, true), 1);
    CHECK_EQ(uncertainty_01ms(1, true), 1);
    CHECK_EQ(uncertainty_01ms(100000, true), 1);
    CHECK_EQ(uncertainty_01ms(100001, true), 2);
    CHECK_EQ(uncertainty_01ms(250000, false), 103);
    CHECK_EQ(uncertainty_01ms(~0ull / 2, false), 65535);
}

TEST(grey_names_and_folder) {
    CHECK(serial_ok("PA_1-x"));
    CHECK(serial_ok(std::string(64, 'a')));
    CHECK(!serial_ok(std::string(65, 'a')));
    CHECK(!serial_ok(""));
    CHECK(!serial_ok("../x"));
    CHECK(!serial_ok("a.b"));
    CHECK(folder_path("") == "/dev/shm/sidepod_grey");
    CHECK(folder_path("w1") == "/dev/shm/sidepod_grey_w1");
    CHECK(folder_path("a/b").empty());
    CHECK(!Folder::is_picture_name("PA.0.req"));
    CHECK(Folder::is_picture_name("PA.1.pic.tmp"));
}

TEST(grey_a_request_is_asked_once_and_900_ms_apart) {
    Exchange ex;
    uint32_t n = 0;
    Request r{1, 100 * kSec};
    ex.set_want(0, &r);
    CHECK(!ex.due(0, 5 * kSec, 100 * kSec, &n));          // switch off
    ex.set_on(true);
    ex.set_want(0, &r);
    CHECK(!ex.due(0, 5 * kSec, 100 * kSec, &n));          // no pod
    ex.session("PA");
    CHECK(!ex.due(0, 5 * kSec, 102 * kSec, &n));          // 2 s old
    CHECK(ex.due(0, 5 * kSec, 100 * kSec, &n));
    CHECK(!ex.due(0, 9 * kSec, 100 * kSec, &n));          // the same request
    r.number = 2;
    ex.set_want(0, &r);
    CHECK(!ex.due(0, 5 * kSec + 899 * kMs, 100 * kSec, &n));
    CHECK(ex.due(0, 5 * kSec + 900 * kMs, 100 * kSec, &n));
    uint32_t file = 0;
    int64_t sent = 0;
    CHECK(!ex.answer(0, n + 1, 6 * kSec, &file, &sent));
    CHECK(!ex.answer(1, n, 6 * kSec, &file, &sent));
    CHECK(!ex.answer(0, n, 5 * kSec + 900 * kMs + 2 * kSec, &file, &sent));   // too late
    CHECK(ex.answer(0, n, 6 * kSec, &file, &sent));
    CHECK_EQ(file, 2u);
    CHECK(!ex.answer(0, n, 6 * kSec, &file, &sent));      // one request, one answer
    Picture p = picture(1);
    ex.lost();
    ex.submit(0, &p);
    CHECK(!ex.take(0, &p));                               // nothing gets through without a pod
}

TEST(grey_the_folder_gets_only_a_wanted_fresh_picture_of_this_session) {
    const std::string top = temp_folder(), dir = top + "/g";
    const std::string pic = dir + "/PA.0.pic";
    Exchange ex;
    Exchange* slots[1] = {&ex};
    Desk desk(dir);
    const int64_t t0 = 1000 * kSec;
    desk.service(t0, false, slots, 1);
    ex.session("PA");
    desk.service(t0, true, slots, 1);
    CHECK(!exists(dir));                                   // nothing made for nothing
    ::mkdir(dir.c_str(), 0700);
    ::chmod(dir.c_str(), 0700);
    auto hand = [&](int64_t now, uint64_t captured) {
        desk.service(now, true, slots, 1);                 // the switch on, the slot's session seen
        Picture p = picture(captured);
        ex.submit(0, &p);
        desk.service(now, true, slots, 1);
    };
    put_request(dir, 1, t0);
    hand(t0, t0 - 2 * kSec - kMs);                         // captured too long ago
    CHECK(!exists(pic));
    hand(t0, t0 + kSec);                                   // from the future
    CHECK(!exists(pic));
    hand(t0, t0 + 50 * kMs);                               // captured after now, by more than its stated uncertainty
    CHECK(!exists(pic));
    hand(t0, t0 - 100 * kMs);
    CHECK(exists(pic));
    CHECK_EQ(ex.count.delivered.load(), 1u);
    CHECK_EQ(ex.count.refused.load(), 3u);
    ex.drop();                                             // silent link
    desk.service(t0, true, slots, 1);
    CHECK(!exists(pic));
    hand(t0 + kSec, t0 + kSec - 50 * kMs);                 // wanted still
    CHECK(exists(pic));
    const int64_t captured = t0 + kSec - 50 * kMs;
    for (int64_t at = 2; at <= 5; at++) {                  // the learner keeps asking, nothing new comes
        put_request(dir, 1 + at, t0 + at * kSec);
        desk.service(t0 + at * kSec, true, slots, 1);
    }
    CHECK(exists(pic));                                    // the file is kept while its capture is at most 5 s old
    desk.service(captured + 5 * kSec, true, slots, 1);
    CHECK(exists(pic));
    put_request(dir, 9, captured + 5 * kSec);
    desk.service(captured + 5 * kSec + kMs, true, slots, 1);
    CHECK(!exists(pic));                                   // older: removed although it is still asked for
    ::unlink((dir + "/PA.0.req").c_str());
    hand(t0 + 9 * kSec, t0 + 9 * kSec - 50 * kMs);         // no request any more
    CHECK(!exists(pic));
    put_request(dir, 3, t0 + 10 * kSec);
    hand(t0 + 10 * kSec, t0 + 10 * kSec);
    CHECK(exists(pic));
    ex.session("PA");                                      // the pod program restarted
    desk.service(t0 + 10 * kSec, true, slots, 1);
    CHECK(!exists(pic));
    CHECK(desk.clean());
    ::chmod(dir.c_str(), 0750);                            // not ours alone: nothing is written into it
    CHECK(!desk.clean());
    hand(t0 + 10 * kSec, t0 + 10 * kSec);
    CHECK(!exists(pic));
    ::chmod(dir.c_str(), 0700);
    ::unlink((dir + "/PA.0.req").c_str());
    ::rmdir(dir.c_str());
    ::rmdir(top.c_str());
}

TEST(grey_a_picture_is_replaced_whole_never_written_over) {
    const std::string top = temp_folder(), dir = top + "/g", pic = dir + "/PA.0.pic";
    const Folder f(dir);
    CHECK(f.write("PA", 0, picture(1)));
    const int old = ::open(pic.c_str(), O_RDONLY);       // a reader in the middle of the old picture
    CHECK(f.write("PA", 0, picture(2)));
    struct stat a, b;
    CHECK(::fstat(old, &a) == 0 && ::stat(pic.c_str(), &b) == 0);
    CHECK(a.st_ino != b.st_ino);
    CHECK_EQ(a.st_size, static_cast<off_t>(kHeaderBytes + 64));
    CHECK_EQ(b.st_mode & 07777, 0600u);
    CHECK(!exists(pic + ".tmp"));
    ::close(old);
    CHECK(!f.write("../x", 0, picture(1)));
    ::unlink(pic.c_str());
    ::rmdir(dir.c_str());
    ::rmdir(top.c_str());
}

namespace {
pl_grey_pic answer_header(uint8_t status, uint16_t w, uint16_t h) {
    pl_grey_pic g = {};
    g.status = status; g.shrink = PL_GREY_SHRINK; g.width = w; g.height = h; g.frame_id = 5;
    return g;
}
}  // namespace

TEST(grey_no_answer_with_a_status_ever_becomes_a_picture) {
    // handed to the function directly, pixels and all: what a parser would have refused must not matter here
    const std::vector<uint8_t> px(64, 9);
    Picture p;
    for (const uint8_t status : {PL_GREY_GIVEN_UP, PL_GREY_NOT_RUNNING, PL_GREY_SWITCHED_OFF, PL_GREY_UNSUPPORTED}) {
        CHECK(!make_picture(answer_header(status, 16, 4), px.data(), px.size(), 64, 16, 7, &p));
        CHECK(p.px.empty());
    }
    CHECK(!make_picture(answer_header(PL_GREY_PICTURE, 16, 4), px.data(), px.size(), 1920, 1080, 7, &p));   // not the sensor's size
    CHECK(!make_picture(answer_header(PL_GREY_PICTURE, 16, 4), px.data(), px.size() - 1, 64, 16, 7, &p));
    CHECK(make_picture(answer_header(PL_GREY_PICTURE, 16, 4), px.data(), px.size(), 64, 16, 7, &p));
    CHECK_EQ(p.px.size(), 64u);
    CHECK_EQ(p.number, 7u);
}

TEST(grey_after_a_status_nothing_is_asked) {
    Exchange ex;
    uint32_t n = 0;
    Request r{0, 100 * kSec};
    int64_t now = 10 * kSec;
    auto ask = [&] {
        r.number++;
        ex.set_want(0, &r);
        now += kSec;
        return ex.due(0, now, 100 * kSec, &n);
    };
    ex.set_on(true);
    ex.session("PA");
    CHECK(ask());
    ex.pod_said(PL_GREY_GIVEN_UP);
    CHECK(ask());                                   // given up: the next request is served
    ex.pod_said(PL_GREY_NOT_RUNNING);
    CHECK(!ask());
    CHECK(!ask());
    ex.pod_running();
    CHECK(ask());
    ex.pod_said(PL_GREY_SWITCHED_OFF);
    CHECK(!ask());
    ex.pod_running();                               // running again does not lift this one
    CHECK(!ask());
    ex.set_on(false);
    ex.set_on(true);
    CHECK(!ask());                                  // nor does the switch
    ex.session("PA");                               // a new pod session does
    CHECK(ask());
}

TEST(grey_a_capture_time_is_believed_only_between_request_and_arrival) {
    const int64_t now = 100 * kSec, rx = now - 10 * kMs, sent = now - 100 * kMs, bound = 2 * kMs;
    CHECK(capture_time_ok(rx - 30 * kMs, bound, rx, sent, now));
    CHECK(capture_time_ok(rx, bound, rx, sent, now));
    CHECK(capture_time_ok(rx + bound, bound, rx, sent, now));          // inside what the conversion may be wrong
    CHECK(!capture_time_ok(rx + bound + 1, bound, rx, sent, now));     // "captured" after it arrived
    CHECK(!capture_time_ok(rx + 80 * kMs, bound, rx, sent, now));
    CHECK(!capture_time_ok(rx - 30 * kMs, bound, -1, sent, now));      // arrival unknown
    CHECK(!capture_time_ok(now - kPictureMaxAgeNs - 1, bound, rx, now - 3 * kSec, now));
    CHECK(!capture_time_ok(sent - kBeforeRequestNs - 1, bound, rx, sent, now));
    CHECK(capture_time_ok(sent - kBeforeRequestNs, bound, rx, sent, now));
}
