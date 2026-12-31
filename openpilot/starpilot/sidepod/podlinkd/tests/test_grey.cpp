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
    hand(t0, t0 - 100 * kMs);
    CHECK(exists(pic));
    CHECK_EQ(ex.count.delivered.load(), 1u);
    CHECK_EQ(ex.count.refused.load(), 2u);
    ex.drop();                                             // silent link
    desk.service(t0, true, slots, 1);
    CHECK(!exists(pic));
    hand(t0 + kSec, t0 + kSec - 50 * kMs);                 // wanted still
    CHECK(exists(pic));
    put_request(dir, 2, t0 + kSec);
    desk.service(t0 + 2 * kSec, true, slots, 1);
    desk.service(t0 + 2 * kSec + 5 * kSec, true, slots, 1);
    CHECK(exists(pic));                                    // kept 5 s after its last request
    desk.service(t0 + 2 * kSec + 5 * kSec + kMs, true, slots, 1);
    CHECK(!exists(pic));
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
