// Small grey pictures from a pod for the outline learner (PL_FEAT_GREY). The learner asks with a request file, podlinkd asks
// the pod (one request, at most one picture), checks the answer and hands it over as a picture file in a memory folder of this
// user. No message service carries a picture: nothing is recorded and nothing is uploaded.
//
// Rule for everything here: a stale, damaged, refused or foreign picture is never written, and after the link is lost no
// picture stays in the folder. No serial and no path goes into a log line: the slot number only.
//
// Exchange: one per slot, shared by the slot's link thread (which asks and receives) and the main thread (which reads the
// request files and writes the pictures). Desk: the main thread's side of it. Header only, so the C++ tests compile it alone.
#pragma once

#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <stdint.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include "../link/crc32.hpp"
#include "../link/podlink.h"

namespace podlinkd {
namespace grey {

constexpr size_t kRequestBytes = 20, kHeaderBytes = 48;
constexpr int64_t kMs = 1000000, kSec = 1000000000;
constexpr int64_t kRequestMaxAgeNs = 2 * kSec;       // a request file older than this asks for nothing
constexpr int64_t kRequestFutureNs = 100 * kMs;      // a time ahead of ours by more than this is no time
constexpr int64_t kBetweenNs = 900 * kMs;            // between two GREY_REQ of one camera
constexpr uint16_t kValidMs = 1000;                  // of a GREY_REQ
constexpr int64_t kAnswerMaxNs = 2 * kSec;           // an answer later than this is not the answer any more
constexpr int64_t kPictureMaxAgeNs = 2 * kSec;       // a picture captured longer ago is not written (the reader's limit, too)
constexpr int64_t kBeforeRequestNs = 500 * kMs;      // the pod takes a frame after the request: one captured long before is not its answer
// A picture file is removed this long after its CAPTURE, whatever is still asked: a stale picture does not stay in the folder.
// (A file is only written for a fresh request, so this also removes it no later than this after the last request.)
constexpr int64_t kFileMaxAgeNs = 5 * kSec;
constexpr int64_t kReadEveryNs = 100 * kMs;          // the request files

struct Request {
    uint32_t number = 0;
    uint64_t t_ns = 0;          // comma boot time at which it was written
};

struct Picture {
    uint32_t frame_id = 0, number = 0;   // number: of the request FILE
    uint64_t t_ns = 0;                   // capture (mid exposure), comma boot time
    uint16_t width = 0, height = 0, uncertainty = 0;   // uncertainty of t_ns, 0.1 ms
    uint8_t range = 0;
    std::vector<uint8_t> px;
};

inline bool serial_ok(const std::string& s) {
    if (s.empty() || s.size() > 64) return false;
    for (const char c : s)
        if (!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '_' || c == '-')) return false;
    return true;
}

// Empty: the prefix cannot be part of a name (the feature is then off).
inline std::string folder_path(const std::string& prefix) {
    if (prefix.find('/') != std::string::npos) return std::string();
    return prefix.empty() ? std::string("/dev/shm/sidepod_grey") : "/dev/shm/sidepod_grey_" + prefix;
}

// The capture-time uncertainty of a picture file: the conversion bound rounded UP to 0.1 ms, at least 1; 10 ms more when the
// frame's exposure time is not marked accurate.
inline uint16_t uncertainty_01ms(uint64_t bound_ns, bool exposure_accurate) {
    uint64_t v = bound_ns / 100000 + (bound_ns % 100000 ? 1 : 0);
    v = std::max<uint64_t>(v, 1);
    if (!exposure_accurate) v += 100;
    return static_cast<uint16_t>(std::min<uint64_t>(v, 65535));
}

inline bool parse_request(const uint8_t* p, size_t n, unsigned cam, Request* r) {
    if (n != kRequestBytes || memcmp(p, "PGRQ", 4) != 0) return false;
    uint16_t version, c;
    memcpy(&version, p + 4, 2);
    memcpy(&c, p + 6, 2);
    if (version != 1 || c != cam) return false;
    memcpy(&r->number, p + 8, 4);
    memcpy(&r->t_ns, p + 12, 8);
    return true;
}

inline bool request_fresh(const Request& r, int64_t now_boot_ns) {
    const int64_t age = now_boot_ns - static_cast<int64_t>(r.t_ns);
    return r.t_ns <= static_cast<uint64_t>(INT64_MAX) && age < kRequestMaxAgeNs && age > -kRequestFutureNs;
}

inline void build_header(uint8_t (&h)[kHeaderBytes], unsigned cam, const Picture& p) {
    memset(h, 0, sizeof h);
    const uint16_t version = 1, header = kHeaderBytes;
    memcpy(h, "PGRY", 4);
    memcpy(h + 4, &version, 2);
    memcpy(h + 6, &header, 2);
    h[8] = static_cast<uint8_t>(cam);
    h[9] = PL_GREY_PICTURE;
    h[10] = p.range;
    memcpy(h + 12, &p.frame_id, 4);
    memcpy(h + 16, &p.number, 4);
    memcpy(h + 20, &p.t_ns, 8);
    memcpy(h + 28, &p.width, 2);
    memcpy(h + 30, &p.height, 2);
    const uint32_t crc = pl::crc32(p.px.data(), p.px.size());
    memcpy(h + 32, &crc, 4);
    memcpy(h + 36, &p.uncertainty, 2);
}

// The one place where an answer becomes a picture: status "picture" and the sensor's own size, whatever let the message get this
// far. False: nothing is written into *p. (The capture time is filled in by the caller, from the frame.)
inline bool make_picture(const pl_grey_pic& h, const uint8_t* data, size_t len, unsigned sensor_w, unsigned sensor_h, uint32_t number, Picture* p) {
    if (h.status != PL_GREY_PICTURE || h.shrink != PL_GREY_SHRINK || h.range > 1) return false;
    if (h.width * PL_GREY_SHRINK != sensor_w || h.height * PL_GREY_SHRINK != sensor_h) return false;
    if (len != static_cast<size_t>(h.width) * h.height || !len) return false;
    p->frame_id = h.frame_id;
    p->number = number;
    p->width = h.width;
    p->height = h.height;
    p->range = h.range;
    p->px.assign(data, data + len);
    return true;
}

// May a converted capture time be believed? All comma boot time, ns; `bound`: by how much the conversion may be wrong; rx_boot: when
// the picture arrived (negative: unknown). Not too old, not from before it was asked for, and never later than its own arrival.
inline bool capture_time_ok(int64_t capture, int64_t bound, int64_t rx_boot, int64_t sent_boot, int64_t now_boot) {
    return rx_boot >= 0 && now_boot - capture <= kPictureMaxAgeNs && capture >= sent_boot - kBeforeRequestNs && capture - bound <= rx_boot;
}

struct Counters {
    std::atomic<uint32_t> requested{0}, delivered{0}, refused{0}, no_time{0};
    // why refused (the debug line): parts of `refused`
    std::atomic<uint32_t> given_up{0}, not_running{0}, switched_off{0}, unsupported{0}, unwritten{0};
};

// ---- shared by one link thread and the main thread -----------------------------------------------------------------------
class Exchange {
 public:
    Counters count;

    // ---- main thread
    void set_on(bool on) {
        std::lock_guard<std::mutex> lk(mu_);
        if (on_ == on) return;
        on_ = on;
        if (!on) { drop_locked(); want_valid_[0] = want_valid_[1] = false; }
    }
    void set_want(unsigned cam, const Request* r) {
        std::lock_guard<std::mutex> lk(mu_);
        want_valid_[cam & 1] = r != nullptr;
        if (r) want_[cam & 1] = *r;
    }
    bool take(unsigned cam, Picture* out) {
        std::lock_guard<std::mutex> lk(mu_);
        if (!full_[cam & 1]) return false;
        std::swap(*out, pic_[cam & 1]);
        full_[cam & 1] = false;
        return true;
    }
    struct View {
        std::string serial;
        uint64_t epoch = 0;       // moves whenever what was asked for or received so far no longer counts
        bool connected = false;
    };
    View view() const {
        std::lock_guard<std::mutex> lk(mu_);
        return View{serial_, epoch_, connected_};
    }

    // ---- link thread
    bool on() const { std::lock_guard<std::mutex> lk(mu_); return on_; }
    void session(const std::string& serial) {   // a new pod session on this slot
        std::lock_guard<std::mutex> lk(mu_);
        serial_ = serial;
        connected_ = true;
        served_[0] = served_[1] = false;
        held_ = refused_for_good_ = false;
        drop_locked();
    }
    // What the pod answered instead of a picture. "Not running": nothing more until the pod is seen running again. "Switched
    // off": nothing more in this pod session.
    void pod_said(uint8_t status) {
        std::lock_guard<std::mutex> lk(mu_);
        if (status == PL_GREY_NOT_RUNNING) held_ = true;
        if (status == PL_GREY_SWITCHED_OFF) refused_for_good_ = true;
    }
    void pod_running() {   // the pod states it is ACTIVE and not throttled
        std::lock_guard<std::mutex> lk(mu_);
        held_ = false;
    }
    void lost() {
        std::lock_guard<std::mutex> lk(mu_);
        connected_ = false;
        drop_locked();
    }
    void drop() {   // the pod has gone silent: the session stands, what was under way does not
        std::lock_guard<std::mutex> lk(mu_);
        drop_locked();
    }
    // Is a GREY_REQ due for this camera? True: send it with *number; it is recorded as sent.
    bool due(unsigned cam, int64_t now_ns, int64_t now_boot_ns, uint32_t* number) {
        const unsigned c = cam & 1;
        std::lock_guard<std::mutex> lk(mu_);
        if (!on_ || !connected_ || held_ || refused_for_good_ || !want_valid_[c] || !request_fresh(want_[c], now_boot_ns)) return false;
        if (served_[c] && want_[c].number == last_[c].number && want_[c].t_ns == last_[c].t_ns) return false;
        if (asked_[c] && now_ns - sent_ns_[c] < kBetweenNs) return false;
        served_[c] = asked_[c] = open_[c] = true;
        last_[c] = want_[c];
        sent_ns_[c] = now_ns;
        sent_boot_ns_[c] = now_boot_ns;
        number_[c] = ++link_number_;
        *number = number_[c];
        count.requested++;
        return true;
    }
    // An answer to link request `number`: true closes it and gives the request file's number and when it was sent.
    bool answer(unsigned cam, uint32_t number, int64_t now_ns, uint32_t* file_number, int64_t* sent_boot_ns) {
        const unsigned c = cam & 1;
        std::lock_guard<std::mutex> lk(mu_);
        if (!open_[c] || number != number_[c] || now_ns - sent_ns_[c] >= kAnswerMaxNs) return false;
        open_[c] = false;
        *file_number = last_[c].number;
        *sent_boot_ns = sent_boot_ns_[c];
        return true;
    }
    // Newest wins; never blocks beyond the copy of a pointer. `p` gets the buffer that was there.
    void submit(unsigned cam, Picture* p) {
        std::lock_guard<std::mutex> lk(mu_);
        if (!on_ || !connected_) return;
        std::swap(pic_[cam & 1], *p);
        full_[cam & 1] = true;
    }

 private:
    void drop_locked() {
        epoch_++;
        open_[0] = open_[1] = false;
        full_[0] = full_[1] = false;
    }
    mutable std::mutex mu_;
    std::string serial_;
    bool on_ = false, connected_ = false, held_ = false, refused_for_good_ = false;
    uint64_t epoch_ = 0;
    Request want_[2], last_[2];
    bool want_valid_[2] = {false, false}, served_[2] = {false, false}, asked_[2] = {false, false}, open_[2] = {false, false},
         full_[2] = {false, false};
    int64_t sent_ns_[2] = {0, 0}, sent_boot_ns_[2] = {0, 0};
    uint32_t number_[2] = {0, 0}, link_number_ = 0;
    Picture pic_[2];
};

// ---- the folder ----------------------------------------------------------------------------------------------------------
class Folder {
 public:
    explicit Folder(std::string path) : path_(std::move(path)) {}

    // A descriptor of the folder if it is a real directory of this user with mode 0700, else -1. create: make it when missing.
    int open_dir(bool create) const {
        if (path_.empty()) return -1;
        if (create && ::mkdir(path_.c_str(), 0700) == 0) ::chmod(path_.c_str(), 0700);   // whatever the umask says
        const int fd = ::open(path_.c_str(), O_RDONLY | O_DIRECTORY | O_NOFOLLOW | O_CLOEXEC);
        if (fd < 0) return -1;
        struct stat st;
        if (::fstat(fd, &st) != 0 || !S_ISDIR(st.st_mode) || st.st_uid != ::geteuid() || (st.st_mode & 07777) != 0700) {
            ::close(fd);
            return -1;
        }
        return fd;
    }

    // Our pictures and their temporaries, nothing else. The learner's request files are its own. False: something stands where
    // the folder should be and it is not a folder of ours (nothing is then read or written there).
    bool clean() const {
        const int fd = open_dir(false);
        if (fd < 0) { struct stat st; return path_.empty() ? false : ::lstat(path_.c_str(), &st) != 0; }
        DIR* d = ::fdopendir(::dup(fd));
        if (d) {
            std::vector<std::string> ours;
            while (const dirent* e = ::readdir(d))
                if (is_picture_name(e->d_name)) ours.push_back(e->d_name);
            ::closedir(d);
            for (const auto& n : ours) ::unlinkat(fd, n.c_str(), 0);
        }
        ::close(fd);
        return true;
    }

    static bool is_picture_name(const std::string& n) {
        for (const char* tail : {".0.pic", ".1.pic", ".0.pic.tmp", ".1.pic.tmp"}) {
            const size_t k = strlen(tail);
            if (n.size() > k && n.compare(n.size() - k, k, tail) == 0 && serial_ok(n.substr(0, n.size() - k))) return true;
        }
        return false;
    }

    // True: a request of this camera that asks now. Anything odd (link, type, owner, mode, size, version, camera, age) asks nothing.
    bool read_request(const std::string& serial, unsigned cam, int64_t now_boot_ns, Request* r) const {
        if (!serial_ok(serial) || cam > 1) return false;
        const int dir = open_dir(false);
        if (dir < 0) return false;
        const int fd = ::openat(dir, name(serial, cam, "req").c_str(), O_RDONLY | O_NOFOLLOW | O_NONBLOCK | O_CLOEXEC);
        ::close(dir);
        if (fd < 0) return false;
        uint8_t raw[kRequestBytes + 1];
        struct stat st;
        ssize_t n = -1;
        if (::fstat(fd, &st) == 0 && S_ISREG(st.st_mode) && st.st_uid == ::geteuid() && (st.st_mode & 07777) == 0600 &&
            st.st_size == static_cast<off_t>(kRequestBytes))
            n = ::read(fd, raw, sizeof raw);
        ::close(fd);
        return n == static_cast<ssize_t>(kRequestBytes) && parse_request(raw, kRequestBytes, cam, r) && request_fresh(*r, now_boot_ns);
    }

    // Complete or not at all: a temporary name in the folder, then renamed over the old picture. No disk sync (memory).
    bool write(const std::string& serial, unsigned cam, const Picture& p) const {
        if (!serial_ok(serial) || cam > 1 || p.px.size() != static_cast<size_t>(p.width) * p.height) return false;
        const int dir = open_dir(true);
        if (dir < 0) return false;
        const std::string tmp = name(serial, cam, "pic.tmp"), final_name = name(serial, cam, "pic");
        ::unlinkat(dir, tmp.c_str(), 0);
        const int fd = ::openat(dir, tmp.c_str(), O_WRONLY | O_CREAT | O_EXCL | O_NOFOLLOW | O_CLOEXEC, 0600);
        bool ok = fd >= 0;
        if (ok) {
            uint8_t h[kHeaderBytes];
            build_header(h, cam, p);
            ok = ::fchmod(fd, 0600) == 0 && write_all(fd, h, sizeof h) && write_all(fd, p.px.data(), p.px.size());
            ok = ::close(fd) == 0 && ok;
            ok = ok && ::renameat(dir, tmp.c_str(), dir, final_name.c_str()) == 0;
            if (!ok) ::unlinkat(dir, tmp.c_str(), 0);
        }
        ::close(dir);
        return ok;
    }

    void remove(const std::string& serial, unsigned cam) const {
        if (!serial_ok(serial) || cam > 1) return;
        const int dir = open_dir(false);
        if (dir < 0) return;
        ::unlinkat(dir, name(serial, cam, "pic").c_str(), 0);
        ::close(dir);
    }

 private:
    static std::string name(const std::string& serial, unsigned cam, const char* kind) {
        return serial + "." + std::to_string(cam) + "." + kind;
    }
    static bool write_all(int fd, const uint8_t* p, size_t n) {
        while (n) {
            const ssize_t k = ::write(fd, p, n);
            if (k < 0 && errno == EINTR) continue;
            if (k <= 0) return false;
            p += k;
            n -= static_cast<size_t>(k);
        }
        return true;
    }
    const std::string path_;
};

// ---- main thread ---------------------------------------------------------------------------------------------------------
class Desk {
 public:
    static constexpr int kSlots = 2;
    explicit Desk(std::string folder) : folder_(std::move(folder)) {}

    bool clean() const { return folder_.clean(); }   // at start and at stop

    // Once per turn of the main loop. `now_boot_ns` is comma boot time.
    void service(int64_t now, bool on, Exchange* const* ex, int n) {
        for (int i = 0; i < n && i < kSlots; i++) slot(now, on, *ex[i], st_[i]);
    }

 private:
    struct Slot {
        std::string serial;
        uint64_t epoch = 0;
        bool have[2] = {false, false};
        int64_t captured_ns[2] = {0, 0}, next_read = 0;
        Picture buf[2];
    };
    void remove_all(Slot& s) const {
        for (unsigned c = 0; c < 2; c++)
            if (s.have[c]) { folder_.remove(s.serial, c); s.have[c] = false; }
    }
    void slot(int64_t now, bool on, Exchange& ex, Slot& s) {
        ex.set_on(on);
        const Exchange::View v = ex.view();
        if (v.serial != s.serial || v.epoch != s.epoch) {   // link lost, silent, another pod session, switched off
            remove_all(s);
            s.serial = v.serial;
            s.epoch = v.epoch;
            s.next_read = 0;
        }
        if (!on || !v.connected || !serial_ok(v.serial)) {
            remove_all(s);
            for (unsigned c = 0; c < 2; c++) { ex.set_want(c, nullptr); ex.take(c, &s.buf[c]); }
            return;
        }
        if (now >= s.next_read) {
            s.next_read = now + kReadEveryNs;
            for (unsigned c = 0; c < 2; c++) {
                Request r;
                const bool ok = folder_.read_request(s.serial, c, now, &r);
                ex.set_want(c, ok ? &r : nullptr);
            }
        }
        for (unsigned c = 0; c < 2; c++) {
            if (ex.take(c, &s.buf[c])) {
                const Picture& p = s.buf[c];
                Request r;
                // still wanted (the request file is read again), not too old, and nothing happened to the link meanwhile
                const bool wanted = folder_.read_request(s.serial, c, now, &r);
                const int64_t age = now - static_cast<int64_t>(p.t_ns);
                const int64_t bound = static_cast<int64_t>(p.uncertainty) * 100000;   // never captured later than now
                if (wanted && age <= kPictureMaxAgeNs && age >= -bound && ex.view().epoch == s.epoch && folder_.write(s.serial, c, p)) {
                    s.have[c] = true;
                    s.captured_ns[c] = static_cast<int64_t>(p.t_ns);
                    ex.count.delivered++;
                } else {
                    ex.count.refused++;
                    ex.count.unwritten++;
                }
            }
            if (s.have[c] && now - s.captured_ns[c] > kFileMaxAgeNs) { folder_.remove(s.serial, c); s.have[c] = false; }
        }
    }
    const Folder folder_;
    Slot st_[kSlots];
};

}  // namespace grey
}  // namespace podlinkd
