// The comma side of the outline learner that runs ON THE POD (PL_FEAT_OUTLINE). podlinkd only forwards and checks:
//
//   to the pod      EGO_STATE and OUTLINE_CONTEXT, from two files that podcalibd (or, parked, tools/outline_feed.py) writes
//   from the pod    OUTLINE_STATUS and OUTLINE, checked by the shared rules of link/msg.hpp, into one file per pod
//
// Nothing here reads the outline for any use: no zone, no tracker, no calibration. No message service carries it: nothing is recorded
// and nothing is uploaded. No serial, seat or line ever goes into a log line.
//
// The folder (memory): /dev/shm/sidepod_outline[_<prefix>], mode 0700; files 0600, written to a temporary name and renamed.
//   ego               in    "PEGO" u16 version 1, u16 0, u64 t (comma boot ns), pl_ego_state (32 B; its t_ns is filled in here)
//   <serial>.context  in    "PCTX" same head, pl_outline_context (256 B; its t_ns is filled in here)
//   <serial>.outline  out   "POUT" u16 version 1, u16 header bytes 32, u64 t_alive (comma boot ns, 0 = no status), u64 written (comma
//                           boot ns), u16 status bytes (0 or 64), u16 line 0 bytes, u16 line 1 bytes, u16 0, then the three as the pod
//                           sent them (line = its OUTLINE message). A reader takes a line only if the status names its checksum.
// An input is sent once, only while it is young (ego 0.5 s, context 5 s). The output file is removed when the link is lost, the pod
// session changes or the switch goes off.
//
// Exchange: one per slot, shared by the slot's link thread (which sends and receives) and the main thread (which reads and writes the
// files). Desk: the main thread's side. Header only, so the C++ tests compile it alone.
#pragma once

#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <stdint.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

#include <atomic>
#include <mutex>
#include <string>
#include <vector>

#include "../link/msg.hpp"
#include "grey.h"   // serial_ok

namespace podlinkd {
namespace outline {

constexpr int64_t kMs = 1000000, kSec = 1000000000;
constexpr int64_t kEgoMaxAgeNs = 500 * kMs;        // an `ego` file older than this is not sent
constexpr int64_t kContextMaxAgeNs = 5 * kSec;     // a context file older than this is not sent; and the pod may only speak this long after one
constexpr int64_t kFutureNs = 100 * kMs;           // a time ahead of ours by more than this is no time
constexpr int64_t kSendGapNs = 200 * kMs;          // per pod and message: at most 5 a second (the writers write 4)
constexpr int64_t kEgoReadNs = 50 * kMs, kContextReadNs = 100 * kMs;
constexpr int kPerSecond = 2;                      // accepted per pod and second: statuses; lines
constexpr size_t kInHead = 16, kOutHead = 32;
constexpr size_t kStatusBytes = sizeof(pl_outline_status), kLineMax = sizeof(pl_outline) + 2 * PL_OUTLINE_COLS_MAX;
constexpr size_t kOutMax = kOutHead + kStatusBytes + 2 * kLineMax;

inline std::string folder_path(const std::string& prefix) {
    if (prefix.find('/') != std::string::npos) return std::string();
    return prefix.empty() ? std::string("/dev/shm/sidepod_outline") : "/dev/shm/sidepod_outline_" + prefix;
}

// age of a comma boot time: young enough and not from the future
inline bool young(uint64_t t_ns, int64_t now_boot, int64_t max_age) {
    if (t_ns == 0 || t_ns > static_cast<uint64_t>(INT64_MAX)) return false;
    const int64_t age = now_boot - static_cast<int64_t>(t_ns);
    return age < max_age && age > -kFutureNs;
}

struct Counters {
    std::atomic<uint32_t> sent_ego{0}, sent_context{0}, status{0}, line{0};
    std::atomic<uint32_t> bad_input{0};                                // an input file that is no valid message
    std::atomic<uint32_t> refused{0}, unasked{0}, flood{0}, no_time{0};   // from the pod, dropped
    std::atomic<uint32_t> unwritten{0};
    uint32_t dropped() const { return refused + unasked + flood + no_time; }
};

struct Ego { uint64_t t_boot = 0; pl_ego_state msg = {}; };
struct Context { uint64_t t_boot = 0; pl_outline_context msg = {}; };

// What the pod has said in this session.
struct Said {
    uint64_t t_alive_boot = 0;
    size_t status_len = 0, line_len[2] = {0, 0};
    uint8_t status[kStatusBytes] = {};
    uint8_t line[2][kLineMax] = {};
};

class Exchange {
 public:
    Counters count;

    // ---- main thread ----------------------------------------------------------------------------------------------------
    void set_on(bool on) {
        std::lock_guard<std::mutex> lk(mu_);
        if (on_ == on) return;
        on_ = on;
        if (!on) drop_locked();
    }
    void set_ego(const Ego& e) { std::lock_guard<std::mutex> lk(mu_); if (on_) ego_ = e; }
    void set_context(const Context& c, uint64_t epoch) { std::lock_guard<std::mutex> lk(mu_); if (on_ && epoch == epoch_) ctx_ = c; }
    struct View {
        std::string serial;
        uint64_t epoch = 0;   // moves whenever what was read or received so far no longer counts
        bool connected = false;
    };
    View view() const { std::lock_guard<std::mutex> lk(mu_); return View{serial_, epoch_, connected_}; }
    // True: something new was received; *out = everything received in this session.
    bool take(Said* out, uint64_t epoch) {
        std::lock_guard<std::mutex> lk(mu_);
        if (!dirty_ || epoch != epoch_) return false;
        dirty_ = false;
        *out = said_;
        return true;
    }

    // ---- link thread ----------------------------------------------------------------------------------------------------
    bool on() const { std::lock_guard<std::mutex> lk(mu_); return on_; }
    void session(const std::string& serial) {   // a new pod session on this slot
        std::lock_guard<std::mutex> lk(mu_);
        serial_ = serial;
        connected_ = true;
        drop_locked();
    }
    void lost() {
        std::lock_guard<std::mutex> lk(mu_);
        connected_ = false;
        drop_locked();
    }

    // The message to send now, its time still to be set: true at most once per file content and per kSendGapNs.
    bool due_ego(int64_t now_boot, Ego* e) {
        std::lock_guard<std::mutex> lk(mu_);
        if (!on_ || !connected_ || !young(ego_.t_boot, now_boot, kEgoMaxAgeNs) || ego_.t_boot == ego_sent_ || (ego_at_ && now_boot - ego_at_ < kSendGapNs))
            return false;
        ego_sent_ = ego_.t_boot;
        ego_at_ = now_boot;
        *e = ego_;
        return true;
    }
    bool due_context(int64_t now_boot, Context* c) {
        std::lock_guard<std::mutex> lk(mu_);
        if (!on_ || !connected_ || !young(ctx_.t_boot, now_boot, kContextMaxAgeNs) || ctx_.t_boot == ctx_sent_ || (ctx_at_ && now_boot - ctx_at_ < kSendGapNs))
            return false;
        ctx_sent_ = ctx_.t_boot;
        ctx_at_ = now_boot;
        *c = ctx_;
        return true;
    }
    void context_went(int64_t now_boot) { std::lock_guard<std::mutex> lk(mu_); context_went_ = now_boot; }   // it left on the link

    // A message of the pod. Kept only with the switch on, from a pod that offered the bit, within 5 s of a context we sent in
    // this session, valid by the shared rules and inside the rate. Everything else changes a counter and nothing else.
    // to_boot(pod_ns, &boot_ns): the pod time in comma boot time, false without a clock match.
    template <class ToBoot>
    void on_status(const uint8_t* p, size_t n, bool offered, uint32_t pod_session, int64_t now_boot, ToBoot&& to_boot) {
        if (!welcome(offered, now_boot)) { count.unasked++; return; }
        pl_outline_status st;
        if (!pl::parse_outline_status(p, n, &st) || st.session != pod_session) { count.refused++; return; }
        const uint64_t alive = st.t_alive_ns;
        int64_t boot = 0;
        if (alive > static_cast<uint64_t>(INT64_MAX) || !to_boot(static_cast<int64_t>(alive), &boot) || boot <= 0) { count.no_time++; return; }
        if (boot - now_boot > kFutureNs) { count.refused++; return; }
        std::lock_guard<std::mutex> lk(mu_);
        if (!inside_rate(status_times_, now_boot)) { count.flood++; return; }
        memcpy(said_.status, p, n);
        said_.status_len = n;
        said_.t_alive_boot = static_cast<uint64_t>(boot);
        dirty_ = true;
        count.status++;
    }
    void on_line(const uint8_t* p, size_t n, bool offered, int64_t now_boot) {
        if (!welcome(offered, now_boot)) { count.unasked++; return; }
        pl::OutlineView v;
        if (n > kLineMax || !pl::parse_outline(p, n, &v)) { count.refused++; return; }
        std::lock_guard<std::mutex> lk(mu_);
        if (!inside_rate(line_times_, now_boot)) { count.flood++; return; }
        memcpy(said_.line[v.h.camera], p, n);
        said_.line_len[v.h.camera] = n;
        dirty_ = true;
        count.line++;
    }

 private:
    bool welcome(bool offered, int64_t now_boot) const {
        std::lock_guard<std::mutex> lk(mu_);
        return on_ && connected_ && offered && context_went_ && now_boot - context_went_ < kContextMaxAgeNs;
    }
    static bool inside_rate(int64_t (&last)[kPerSecond], int64_t now) {
        int oldest = 0;
        for (int i = 1; i < kPerSecond; i++)
            if (last[i] < last[oldest]) oldest = i;
        if (last[oldest] && now - last[oldest] < kSec) return false;
        last[oldest] = now;
        return true;
    }
    void drop_locked() {
        epoch_++;
        said_ = Said();
        dirty_ = false;
        ego_ = Ego();
        ctx_ = Context();
        ego_sent_ = ctx_sent_ = 0;
        ego_at_ = ctx_at_ = context_went_ = 0;
        for (int i = 0; i < kPerSecond; i++) status_times_[i] = line_times_[i] = 0;
    }
    mutable std::mutex mu_;
    std::string serial_;
    bool on_ = false, connected_ = false, dirty_ = false;
    uint64_t epoch_ = 0;
    Said said_;
    Ego ego_;
    Context ctx_;
    uint64_t ego_sent_ = 0, ctx_sent_ = 0;
    int64_t ego_at_ = 0, ctx_at_ = 0, context_went_ = 0;
    int64_t status_times_[kPerSecond] = {}, line_times_[kPerSecond] = {};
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

    // An input file: a plain file of this user, mode 0600, exactly head + `body` bytes. Anything else: false. *bad: a file is there
    // and is not one of these.
    bool read(const std::string& name, const char* magic, uint64_t* t_boot, void* body, size_t body_len, bool* bad) const {
        *bad = false;
        const int dir = open_dir(false);
        if (dir < 0) return false;
        const int fd = ::openat(dir, name.c_str(), O_RDONLY | O_NOFOLLOW | O_NONBLOCK | O_CLOEXEC);
        ::close(dir);
        if (fd < 0) { *bad = errno != ENOENT; return false; }
        uint8_t raw[kInHead + sizeof(pl_outline_context) + 1];
        const size_t want = kInHead + body_len;
        struct stat st;
        ssize_t n = -1;
        if (want < sizeof raw && ::fstat(fd, &st) == 0 && S_ISREG(st.st_mode) && st.st_uid == ::geteuid() && (st.st_mode & 07777) == 0600)
            n = ::read(fd, raw, sizeof raw);   // one byte of room more than the largest: a longer file reads as too long
        ::close(fd);
        uint16_t version = 0, zero = 1;
        if (n != static_cast<ssize_t>(want)) { *bad = true; return false; }
        memcpy(&version, raw + 4, 2);
        memcpy(&zero, raw + 6, 2);
        if (memcmp(raw, magic, 4) != 0 || version != 1 || zero != 0) { *bad = true; return false; }
        memcpy(t_boot, raw + 8, 8);
        memcpy(body, raw + kInHead, body_len);
        return true;
    }

    bool write(const std::string& serial, const Said& s, uint64_t now_boot) const {
        if (!grey::serial_ok(serial)) return false;
        const int dir = open_dir(true);
        if (dir < 0) return false;
        uint8_t raw[kOutMax] = {};
        const uint16_t head[2] = {1, static_cast<uint16_t>(kOutHead)};
        const uint16_t lens[4] = {static_cast<uint16_t>(s.status_len), static_cast<uint16_t>(s.line_len[0]), static_cast<uint16_t>(s.line_len[1]), 0};
        memcpy(raw, "POUT", 4);
        memcpy(raw + 4, head, 4);
        memcpy(raw + 8, &s.t_alive_boot, 8);
        memcpy(raw + 16, &now_boot, 8);
        memcpy(raw + 24, lens, 8);
        size_t n = kOutHead;
        memcpy(raw + n, s.status, s.status_len); n += s.status_len;
        for (unsigned c = 0; c < 2; c++) { memcpy(raw + n, s.line[c], s.line_len[c]); n += s.line_len[c]; }
        const std::string tmp = serial + ".outline.tmp", final_name = serial + ".outline";
        ::unlinkat(dir, tmp.c_str(), 0);
        const int fd = ::openat(dir, tmp.c_str(), O_WRONLY | O_CREAT | O_EXCL | O_NOFOLLOW | O_CLOEXEC, 0600);
        bool ok = fd >= 0;
        if (ok) {
            ok = ::fchmod(fd, 0600) == 0 && ::write(fd, raw, n) == static_cast<ssize_t>(n);
            ok = ::close(fd) == 0 && ok;
            ok = ok && ::renameat(dir, tmp.c_str(), dir, final_name.c_str()) == 0;
            if (!ok) ::unlinkat(dir, tmp.c_str(), 0);
        }
        ::close(dir);
        return ok;
    }

    void remove(const std::string& serial) const {
        if (!grey::serial_ok(serial)) return;
        const int dir = open_dir(false);
        if (dir < 0) return;
        ::unlinkat(dir, (serial + ".outline").c_str(), 0);
        ::close(dir);
    }

    // Our own files (the outputs and their temporaries), at start and at stop; the inputs are their writer's. False: something
    // stands where the folder should be and it is not a folder of ours.
    bool clean() const {
        const int fd = open_dir(false);
        if (fd < 0) { struct stat st; return path_.empty() ? false : ::lstat(path_.c_str(), &st) != 0; }
        DIR* d = ::fdopendir(::dup(fd));
        if (d) {
            std::vector<std::string> ours;
            while (const dirent* e = ::readdir(d))
                if (is_output_name(e->d_name)) ours.push_back(e->d_name);
            ::closedir(d);
            for (const auto& n : ours) ::unlinkat(fd, n.c_str(), 0);
        }
        ::close(fd);
        return true;
    }

    static bool is_output_name(const std::string& n) {
        for (const char* tail : {".outline", ".outline.tmp"}) {
            const size_t k = strlen(tail);
            if (n.size() > k && n.compare(n.size() - k, k, tail) == 0 && grey::serial_ok(n.substr(0, n.size() - k))) return true;
        }
        return false;
    }

 private:
    const std::string path_;
};

// ---- main thread ---------------------------------------------------------------------------------------------------------
class Desk {
 public:
    static constexpr int kSlots = 2;
    explicit Desk(std::string folder) : folder_(std::move(folder)) {}

    bool clean() const { return folder_.clean(); }

    // Once per turn of the main loop. `now` is comma boot time.
    void service(int64_t now, bool on, Exchange* const* ex, int n) {
        bool read_ego = on && now >= next_ego_, have_ego = false;
        Ego ego;
        if (read_ego) {
            next_ego_ = now + kEgoReadNs;
            bool bad = false;
            have_ego = folder_.read("ego", "PEGO", &ego.t_boot, &ego.msg, sizeof ego.msg, &bad);
            if (bad && n > 0 && !ego_bad_) ex[0]->count.bad_input++;
            ego_bad_ = bad;
        }
        for (int i = 0; i < n && i < kSlots; i++) slot(now, on, *ex[i], st_[i], have_ego ? &ego : nullptr);
    }

 private:
    struct Slot {
        std::string serial;
        uint64_t epoch = 0;
        bool written = false, ctx_bad = false;
        int64_t next_read = 0;
        Said buf;
    };
    void forget(Slot& s) const {
        if (s.written) { folder_.remove(s.serial); s.written = false; }
    }
    void slot(int64_t now, bool on, Exchange& ex, Slot& s, const Ego* ego) {
        ex.set_on(on);
        const Exchange::View v = ex.view();
        if (v.serial != s.serial || v.epoch != s.epoch) {   // link lost, another pod session, switched off
            forget(s);
            s.serial = v.serial;
            s.epoch = v.epoch;
            s.next_read = 0;
        }
        if (!on || !v.connected || !grey::serial_ok(v.serial)) { forget(s); return; }
        if (ego) ex.set_ego(*ego);
        if (now >= s.next_read) {
            s.next_read = now + kContextReadNs;
            Context c;
            bool bad = false;
            if (folder_.read(s.serial + ".context", "PCTX", &c.t_boot, &c.msg, sizeof c.msg, &bad)) ex.set_context(c, s.epoch);
            if (bad && !s.ctx_bad) ex.count.bad_input++;
            s.ctx_bad = bad;
        }
        if (ex.take(&s.buf, s.epoch)) {
            if (folder_.write(s.serial, s.buf, static_cast<uint64_t>(now))) s.written = true;
            else ex.count.unwritten++;
        }
    }
    const Folder folder_;
    Slot st_[kSlots];
    int64_t next_ego_ = 0;
    bool ego_bad_ = false;
};

}  // namespace outline
}  // namespace podlinkd
