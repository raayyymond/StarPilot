#include "recorder.h"

#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <sys/eventfd.h>
#include <sys/file.h>
#include <sys/inotify.h>
#include <sys/stat.h>
#include <sys/xattr.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <vector>

#include "common/swaglog.h"
#include "common/timing.h"

namespace podlinkd {
namespace {

constexpr size_t kRingBytes = 16u << 20;    // per pod: 32 MiB in all; an entry may be at most half, above PL_MAX_MSG_BULK_IN
constexpr uint32_t kRingEntries = 256;      // power of two
constexpr int64_t kKeyRequestGapNs = 500000000;
constexpr int64_t kGrantMaxAgeNs = 10000000000ll;     // video only while the grant file is younger than this
// The camera (0 / 1) a video file was made for. Only the recorder's own guard on this device: a plain copy drops it.
constexpr const char* kCamXattr = "user.sidepod.cam";
constexpr int64_t kGrantCheckGapNs = 1000000000ll;    // the file is looked at once per second while the grant holds,
constexpr int64_t kGrantWaitGapNs = 200000000ll;      // every 200 ms while it is missing (podlogd starts after podlinkd: the first grant comes late)
constexpr int64_t kStopDrainNs = 3000000000ll;        // at stop: how long queued units are still written (the manager kills after 5 s)

inline int64_t now_ns() { return static_cast<int64_t>(nanos_since_boot()); }

bool parse_seg(const std::string& name, const std::string& route, int* seg) {
    const std::string prefix = route + "--";
    if (name.size() <= prefix.size() || name.compare(0, prefix.size(), prefix) != 0) return false;
    long v = 0;
    for (size_t i = prefix.size(); i < name.size(); i++) {
        if (name[i] < '0' || name[i] > '9' || v > 100000000) return false;
        v = v * 10 + (name[i] - '0');
    }
    *seg = static_cast<int>(v);
    return true;
}

}  // namespace

struct Recorder::Ring {
    struct Entry { AuInfo info; uint64_t end = 0; uint32_t off = 0; };
    std::unique_ptr<uint8_t[]> buf{new uint8_t[kRingBytes]()};     // value-initialised: every page is touched at start-up,
    std::unique_ptr<Entry[]> ent{new Entry[kRingEntries]()};       // so the receive path never page-faults in new memory
    std::atomic<uint32_t> ehead{0}, etail{0};
    std::atomic<uint64_t> bhead{0}, btail{0};
};

struct Recorder::CamFile {
    int fd = -1, seg = -1, dir = -1;   // dir: index into dirs_
    std::string dir_path;              // the directory the file is in: route AND segment (the number alone repeats across routes)
    uint64_t pos = 0;                  // end of the last unit written completely
    uint8_t codec = 0;
    bool bad = false;                  // a write failed: wait for the next keyframe to open a fresh file
};

struct Recorder::DirLock {
    int seg = -1, fd = -1, refs = 0;
    std::string path;                  // identity of the lock: full directory path, so route changes never alias
};

Recorder::Recorder(const Options& opt, Publisher& pub)
    : opt_(opt), pub_(pub), cams_(new CamFile[kMaxPods * 2]), dirs_(new DirLock[6]), pend_(new PreHold[kMaxPods * 2]), scratch_(new Publisher::Scratch()) {
    for (int i = 0; i < kMaxPods; i++) {
        ring_[i].reset(new Ring());
        kf_[i] = 0;
        gone_[i] = 0;
        before_key_[i] = 0;
        queue_peak_[i] = 0;
        hold_limit_[i * 2] = hold_limit_[i * 2 + 1] = opt.test_hold_bytes > 0 ? static_cast<uint32_t>(opt.test_hold_bytes) : kPendMin;
        hold_by_time_[i * 2] = hold_by_time_[i * 2 + 1] = false;
        dropped_[i] = partial_[i] = backoff_skipped_[i] = disk_errors_[i] = 0;
        backoff_until_[i * 2] = backoff_until_[i * 2 + 1] = 0;
        last_kf_req_[i * 2] = 0;
        last_kf_req_[i * 2 + 1] = 0;
        started_[i * 2] = started_[i * 2 + 1] = false;
        not_started_[i] = 0;
    }
    if (!opt.log_root.empty()) grant_path_ = opt.log_root + "/.grant";   // no log root: no grant, no video (closed by default)
    root_ = opt.record_dir.empty() ? (opt.log_root.empty() ? std::string() : opt.log_root) : std::string();
}

Recorder::~Recorder() { stop(); }

void Recorder::start() {
    efd_ = eventfd(0, EFD_CLOEXEC | EFD_NONBLOCK);
    if (!opt_.record_dir.empty()) {
        // bench mode: fixed target, no inotify; the same files and the same index messages
        mkdir(opt_.record_dir.c_str(), 0775);
        target_dir_ = opt_.record_dir;
        target_seg_ = 0;
        target_seg_snapshot_ = 0;
        target_valid_ = true;
        index_ = fopen((opt_.record_dir + "/pod_index.csv").c_str(), "a");
    } else {
        ifd_ = inotify_init1(IN_CLOEXEC | IN_NONBLOCK);
        if (ifd_ >= 0 && !root_.empty()) {
            if (inotify_add_watch(ifd_, root_.c_str(), IN_CREATE | IN_MOVED_TO | IN_ONLYDIR) < 0)
                LOGW("podlinkd: inotify on %s: %s (retried at the next route change)", root_.c_str(), strerror(errno));
        }
    }
    check_grant();   // the first answer before any unit can arrive
    th_ = std::thread([this] { thread_main(); });
}

void Recorder::stop() {
    if (th_.joinable()) {
        stop_ = true;
        uint64_t one = 1;
        if (efd_ >= 0 && write(efd_, &one, sizeof one) < 0) {}
        th_.join();
    }
    if (efd_ >= 0) { ::close(efd_); efd_ = -1; }
    if (ifd_ >= 0) { ::close(ifd_); ifd_ = -1; }
    if (index_) { fclose(index_); index_ = nullptr; }
}

void Recorder::set_route(const std::string& route) {
    {
        pl::MutexLock lk(mu_);
        if (route == route_pending_ && route_ver_.load() != 0) return;
        route_pending_ = route;
        route_ver_++;
    }
    uint64_t one = 1;
    if (efd_ >= 0 && write(efd_, &one, sizeof one) < 0) {}
}

void Recorder::set_hold(int slot, uint32_t kbps_cam0, uint32_t kbps_cam1, uint32_t gop, uint32_t fps) {
    if (fps == 0) return;
    const uint32_t kbps[2] = {kbps_cam0, kbps_cam1};
    for (int c = 0; c < 2; c++) {
        hold_by_time_[slot * 2 + c] = keep_by_time(gop, fps);
        if (opt_.test_hold_bytes <= 0) hold_limit_[slot * 2 + c] = pre_hold_limit(kbps[c], gop, fps);
    }
}

void Recorder::pod_gone(int slot) {
    gone_[slot].store((1ull << 32) | ring_[slot]->ehead.load(std::memory_order_acquire), std::memory_order_release);
    uint64_t one = 1;
    if (efd_ >= 0 && write(efd_, &one, sizeof one) < 0) {}
}

Recorder::Submit Recorder::submit(int slot, const AuInfo& info, const uint8_t* data, size_t len) {
    // No grant (yet) is no reason to refuse: podlogd may simply not have touched the grant file yet (it starts after podlinkd). The writer holds
    // the units from the last keyframe while it may not write and opens the file at that keyframe once the grant is there (pre-roll).
    Ring& r = *ring_[slot];
    const uint32_t eh = r.ehead.load(std::memory_order_relaxed);
    if (eh - r.etail.load(std::memory_order_acquire) >= kRingEntries || len > kRingBytes / 2) { dropped_[slot]++; return Submit::Full; }
    uint64_t pos = r.bhead.load(std::memory_order_relaxed);
    size_t off = static_cast<size_t>(pos % kRingBytes);
    if (off + len > kRingBytes) { pos += kRingBytes - off; off = 0; }   // an entry is contiguous: skip the tail of the ring
    if (pos + len - r.btail.load(std::memory_order_acquire) > kRingBytes) { dropped_[slot]++; return Submit::Full; }
    memcpy(r.buf.get() + off, data, len);
    Ring::Entry& e = r.ent[eh % kRingEntries];
    e.info = info;
    e.info.len = static_cast<uint32_t>(len);
    e.end = pos + len;
    e.off = static_cast<uint32_t>(off);
    r.bhead.store(pos + len, std::memory_order_release);
    r.ehead.store(eh + 1, std::memory_order_release);
    const uint32_t depth = eh + 1 - r.etail.load(std::memory_order_acquire);
    if (depth > queue_peak_[slot].load(std::memory_order_relaxed)) queue_peak_[slot].store(depth, std::memory_order_relaxed);   // one producer per ring
    uint64_t one = 1;
    if (write(efd_, &one, sizeof one) < 0) {}
    return Submit::Queued;
}

void Recorder::request_key(int slot, int cam, bool now) {
    const int64_t t = now_ns();
    std::atomic<int64_t>& last = last_kf_req_[slot * 2 + (cam & 1)];
    if (!now && last.load() != 0 && t - last.load() < kKeyRequestGapNs) return;
    last = t;
    kf_[slot] |= static_cast<uint8_t>(1u << cam);
}

// ---- writer thread ------------------------------------------------------------------------------------------
void Recorder::thread_main() {
    while (!stop_) {
        pollfd p[2] = {{efd_, POLLIN, 0}, {ifd_, POLLIN, 0}};
        poll(p, ifd_ >= 0 ? 2 : 1, 100);
        uint64_t junk;
        if (efd_ >= 0 && read(efd_, &junk, sizeof junk) < 0) {}
#ifdef PODLINKD_TEST_WRITER_STALL
        PODLINKD_TEST_WRITER_STALL();   // tests/recorder_race.cpp only: hold the writer here. Not defined in any product build
#endif
        check_grant();
        if (route_ver_.load() != route_seen_) on_route_change();
        if (ifd_ >= 0) drain_inotify();
        for (int s = 0; s < kMaxPods; s++) close_gone(s);
        for (int i = 0; i < kMaxPods * 2; i++) try_open_pending(i / 2, i, false);   // a target that appeared now takes the held units without waiting for the next unit
        bool more = true;
        while (more && !stop_) {
            more = false;
            for (int s = 0; s < kMaxPods; s++) {
                close_gone(s);                // between two units: never before one that was queued ahead of the call
                Ring& r = *ring_[s];
                const uint32_t et = r.etail.load(std::memory_order_relaxed);
                if (et == r.ehead.load(std::memory_order_acquire)) continue;
                const Ring::Entry& e = r.ent[et % kRingEntries];
                process(s, e.info, r.buf.get() + e.off, e.info.len);
                r.btail.store(e.end, std::memory_order_release);
                r.etail.store(et + 1, std::memory_order_release);
                more = true;
            }
        }
    }
    // stop: the units still queued are processed (a recording ends on the last unit received), the held ones that no file took are reported.
    // For at most kStopDrainNs: a slow disk must not keep the daemon from ending; what is left then is reported as not written (a loss once the
    // camera had started) and said in the log. One write() that never returns is not covered: this thread is in it.
    const int64_t until = now_ns() + kStopDrainNs;
    uint64_t left = 0;
    for (int s = 0; s < kMaxPods; s++) {
        Ring& r = *ring_[s];
        for (uint32_t et = r.etail.load(); et != r.ehead.load(std::memory_order_acquire); et++) {
            const Ring::Entry& e = r.ent[et % kRingEntries];
            if (now_ns() < until) {
                process(s, e.info, r.buf.get() + e.off, e.info.len);
            } else {
                not_written(s, s * 2 + (e.info.cam & 1), e.info);
                left++;
            }
            r.etail.store(et + 1, std::memory_order_release);
        }
    }
    if (left) LOGE("podlinkd: stopping: %llu queued video unit(s) not written: the queue was not empty after %lld s", static_cast<unsigned long long>(left),
                   static_cast<long long>(kStopDrainNs / 1000000000ll));
    for (int i = 0; i < kMaxPods * 2; i++) { try_open_pending(i / 2, i, false); drop_pending(i / 2, i); }
    close_all();
}

// The grant: podlogd touches <log root>/.grant on every pass that allows writing. Younger than 10 s (and not from the future by more than
// that: a clock set back must not keep an old file alive): video may be written. Otherwise every open file is closed (so its segment
// directory is released to the deleter and no unit can follow a gap inside a file). Units are NOT refused meanwhile: they are held from the
// last keyframe or about the last second (bounded, see hold()); what the hold gives up is pre-start before the camera's first file of the route and a loss after it.
// When the grant returns the cameras have no file, so each opens a new one at the held (or next) keyframe with parameter sets (the writer
// asks the pod for one): a decoder always starts on a keyframe. Looked at once per second while granted, every 200 ms while it is missing.
void Recorder::check_grant() {
    const int64_t t = now_ns();
    if (t < next_grant_check_) return;
    next_grant_check_ = t + (granted_.load() ? kGrantCheckGapNs : kGrantWaitGapNs);
    bool ok = false;
    struct stat st;
    if (!grant_path_.empty() && stat(grant_path_.c_str(), &st) == 0 && S_ISREG(st.st_mode)) {
        timespec now_rt;
        clock_gettime(CLOCK_REALTIME, &now_rt);
        const int64_t age = (static_cast<int64_t>(now_rt.tv_sec) - static_cast<int64_t>(st.st_mtim.tv_sec)) * 1000000000ll +
                            (static_cast<int64_t>(now_rt.tv_nsec) - static_cast<int64_t>(st.st_mtim.tv_nsec));
        ok = age < kGrantMaxAgeNs && age > -kGrantMaxAgeNs;
    }
    if (ok == granted_.load()) return;
    granted_ = ok;
    if (ok) {
        next_grant_check_ = t + kGrantCheckGapNs;
        LOGW("podlinkd: video grant present: recording starts at the held keyframe");
    } else {
        LOGW("podlinkd: video grant missing or older than 10 s: video is dropped until it returns");
        close_all();
        std::lock_guard<std::mutex> lk(smu_);
        for (auto& f : st_file_) f.clear();
    }
}

void Recorder::on_route_change() {
    std::string route;
    {
        pl::MutexLock lk(mu_);
        route = route_pending_;
        route_seen_ = route_ver_.load();
    }
    if (!opt_.record_dir.empty()) return;   // bench mode ignores the route
    route_ = route;
    target_seg_ = -1;
    target_seg_snapshot_ = -1;
    target_dir_.clear();
    target_valid_ = false;
    close_all();   // the old route's files and directory locks go now; a new route never inherits them
    for (auto& st : started_) st = false;   // a new route is a new recording: its cameras start again at a keyframe
    { std::lock_guard<std::mutex> lk(smu_); st_dir_.clear(); }
    if (route_.empty()) return;
    if (ifd_ >= 0 && !root_.empty()) inotify_add_watch(ifd_, root_.c_str(), IN_CREATE | IN_MOVED_TO | IN_ONLYDIR);  // no-op if watched
    scan_target();
}

void Recorder::scan_target() {
    if (root_.empty() || route_.empty()) return;
    DIR* d = opendir(root_.c_str());
    if (!d) return;
    int best = -1;
    std::string best_name;
    while (dirent* e = readdir(d)) {
        int seg;
        if (parse_seg(e->d_name, route_, &seg) && seg > best) { best = seg; best_name = e->d_name; }
    }
    closedir(d);
    if (best >= 0) note_segment(best, root_ + "/" + best_name);
}

void Recorder::drain_inotify() {
    alignas(inotify_event) char buf[4096];
    for (;;) {
        const ssize_t n = read(ifd_, buf, sizeof buf);
        if (n <= 0) return;
        for (char* p = buf; p < buf + n;) {
            const inotify_event* ev = reinterpret_cast<const inotify_event*>(p);
            p += sizeof(inotify_event) + ev->len;
            if (ev->mask & IN_Q_OVERFLOW) { scan_target(); continue; }
            if (route_.empty() || !(ev->mask & IN_ISDIR) || ev->len == 0) continue;
            int seg;
            if (parse_seg(ev->name, route_, &seg) && seg > target_seg_) note_segment(seg, root_ + "/" + ev->name);
        }
    }
}

// A segment directory newer than the one in use: new files start there at the next keyframe of each camera.
void Recorder::note_segment(int seg, const std::string& dir) {
    if (seg <= target_seg_) return;
    struct stat st;
    if (stat(dir.c_str(), &st) != 0 || !S_ISDIR(st.st_mode)) return;
    target_seg_ = seg;
    target_seg_snapshot_ = seg;
    target_dir_ = dir;
    target_valid_ = true;
    {
        std::lock_guard<std::mutex> lk(smu_);
        const size_t slash = dir.rfind('/');
        st_dir_ = slash == std::string::npos ? dir : dir.substr(slash + 1);
    }
    for (int s = 0; s < kMaxPods; s++) kf_[s] |= 3;   // every camera: switch within one GOP at the latest
}

// The camera the file of this name in the target directory is marked for; -1: no file, no mark, or a filesystem without attributes.
int Recorder::marked_cam(const AuInfo& info) const {
    if (opt_.test_no_xattr) return -1;
    char v = 0;
    const std::string path = target_dir_ + "/pod_" + info.name + (info.codec == PL_CODEC_H264 ? ".h264" : ".hevc");
    if (getxattr(path.c_str(), kCamXattr, &v, 1) != 1 || (v != '0' && v != '1')) return -1;
    return v - '0';
}

// A new (empty) file gets its camera's number. A filesystem that cannot take it changes nothing about the recording.
void Recorder::mark_cam(int fd, int cam) {
    const char v = static_cast<char>('0' + cam);
    int err = ENOTSUP;
    if (!opt_.test_no_xattr) err = fsetxattr(fd, kCamXattr, &v, 1, 0) == 0 ? 0 : errno;
    if (err && !mark_failed_) {
        mark_failed_ = true;
        LOGW("podlinkd: cannot mark video files with their camera (%s): after a restart within a segment the two cameras' names are not checked", strerror(err));
    }
}

bool Recorder::open_cam(int slot, CamFile& c, const AuInfo& info) {
    // directory lock: shared, so the deleter's LOCK_EX | LOCK_NB fails while a file of ours is open in it
    int di = -1;
    for (int i = 0; i < 6; i++) if (dirs_[i].refs > 0 && dirs_[i].path == target_dir_) di = i;
    if (di < 0) {
        for (int i = 0; i < 6 && di < 0; i++) if (dirs_[i].refs == 0) di = i;
        if (di < 0) return false;
        const int fd = open(target_dir_.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC);
        if (fd < 0) return false;
        if (flock(fd, LOCK_SH | LOCK_NB) != 0) { ::close(fd); return false; }   // the deleter holds it right now
        dirs_[di].seg = target_seg_;
        dirs_[di].fd = fd;
        dirs_[di].path = target_dir_;
    }
    char name[40];
    snprintf(name, sizeof name, "pod_%s.%s", info.name, info.codec == PL_CODEC_H264 ? "h264" : "hevc");
    const int fd = openat(dirs_[di].fd, name, O_WRONLY | O_CREAT | O_APPEND | O_CLOEXEC, 0644);
    if (fd < 0) {
        const int e = errno;
        if (dirs_[di].refs == 0) { ::close(dirs_[di].fd); dirs_[di] = DirLock(); }
        errno = e;
        return false;
    }
    struct stat st;
    c.pos = fstat(fd, &st) == 0 ? static_cast<uint64_t>(st.st_size) : 0;   // a restarted daemon appends
    if (c.pos == 0) mark_cam(fd, info.cam & 1);
    c.fd = fd;
    c.seg = target_seg_;
    c.dir_path = target_dir_;
    c.dir = di;
    c.codec = info.codec;
    c.bad = false;
    dirs_[di].refs++;
    (void)slot;
    return true;
}

void Recorder::close_cam(CamFile& c) {
    if (c.fd >= 0) ::close(c.fd);   // no fsync: loggerd's own writers only flush and close
    if (c.dir >= 0 && --dirs_[c.dir].refs <= 0) {
        ::close(dirs_[c.dir].fd);   // releases the flock
        dirs_[c.dir] = DirLock();
    }
    c = CamFile();
}

// A failed open or write: count it, log it at most once per 30 s (with the number suppressed), and back off before the
// next try (1 s, doubling to 30 s) so a full disk is not hammered at every keyframe of both cameras.
void Recorder::disk_failed(int slot, int cam, const char* what, int err, int64_t t) {
    write_errors_++;
    disk_errors_[slot]++;
    Fail& f = fail_[slot * 2 + (cam & 1)];
    f.backoff = f.backoff ? std::min<int64_t>(f.backoff * 2, 30000000000ll) : 1000000000ll;
    f.next_try = t + f.backoff;
    backoff_until_[slot * 2 + (cam & 1)] = f.next_try;
    if (f.last_log == 0 || t - f.last_log >= 30000000000ll) {
        LOGE("podlinkd: %s of pod %d camera %d failed: %s (%llu similar errors not logged; retrying in %lld s)", what, slot, cam, strerror(err),
             static_cast<unsigned long long>(f.suppressed), static_cast<long long>(f.backoff / 1000000000ll));
        f.last_log = t;
        f.suppressed = 0;
    } else {
        f.suppressed++;
    }
}

Recorder::Status Recorder::status(int slot) const {
    Status s;
    s.recording = target_valid_.load();
    s.segment = s.recording ? target_seg_snapshot_.load() : -1;
    const Ring& r = *ring_[slot];
    s.queue_depth = r.ehead.load(std::memory_order_acquire) - r.etail.load(std::memory_order_acquire);
    s.queue_peak = queue_peak_[slot].load();
    s.dropped = dropped_[slot].load();
    s.disk_errors = disk_errors_[slot].load();
    s.partial_writes = partial_[slot].load();
    s.backoff_skipped = backoff_skipped_[slot].load();
    const int64_t t = now_ns();
    s.backing_off = t < backoff_until_[slot * 2].load() || t < backoff_until_[slot * 2 + 1].load();
    s.not_started = not_started_[slot].load();
    s.granted = granted_.load();
    {
        std::lock_guard<std::mutex> lk(smu_);
        strncpy(s.directory, st_dir_.c_str(), sizeof s.directory - 1);
        for (int c = 0; c < 2; c++) strncpy(s.files[c], st_file_[slot * 2 + c].c_str(), sizeof s.files[c] - 1);
    }
    return s;
}

// Every unit queued before pod_gone is dealt with first: closing earlier lost the last pictures of a session when the writer was behind.
void Recorder::close_gone(int slot) {
    uint64_t mark = gone_[slot].load(std::memory_order_acquire);
    if (!mark || static_cast<int32_t>(ring_[slot]->etail.load(std::memory_order_relaxed) - static_cast<uint32_t>(mark)) < 0) return;
    if (!gone_[slot].compare_exchange_strong(mark, 0)) return;   // called again meanwhile: looked at on the next turn
    for (int c = 0; c < 2; c++) {
        close_cam(cams_[slot * 2 + c]);
        drop_pending(slot, slot * 2 + c);
    }
}

void Recorder::close_all() {
    for (int i = 0; i < kMaxPods * 2; i++) close_cam(cams_[i]);
}

void Recorder::publish_idx(const AuInfo& info, bool written, int seg, uint64_t offset, bool pre_start) {
    pub_.encode_idx(*scratch_, info, written, seg, offset, now_ns(), pre_start);
    if (index_ && written)
        fprintf(index_, "%d,%u,%u,%u,%d,%llu,%u,%u,%llu\n", info.slot, info.cam, info.au_seq, info.frame_id, seg,
                static_cast<unsigned long long>(offset), info.len, info.flags, static_cast<unsigned long long>(info.mid_ns));
    if (index_ && (info.au_seq % 20) == 0) fflush(index_);
}

// Writes one unit into the open file of camera `ci` and publishes its index entry. On a short write the file is cut back to the end of the
// last complete unit and closed (a truncated unit can not be resumed); the camera then waits for the next keyframe with parameter sets.
bool Recorder::write_one(int slot, int ci, CamFile& c, const AuInfo& info, const uint8_t* data, size_t len) {
    bool written = false;
    uint64_t offset = 0;
    int seg = -1;
    if (opt_.test_write_delay_ms > 0) std::this_thread::sleep_for(std::chrono::milliseconds(opt_.test_write_delay_ms));
    size_t done = 0;
    while (done < len) {
        const ssize_t n = ::write(c.fd, data + done, len - done);
        if (n < 0 && errno == EINTR) continue;
        if (n <= 0) break;
        done += static_cast<size_t>(n);
    }
    if (done == len) {
        written = true;
        if (fail_[ci].backoff) { fail_[ci].backoff = 0; fail_[ci].next_try = 0; backoff_until_[ci] = 0; }   // the disk works again (the log throttle stays)
        offset = c.pos;
        seg = c.seg;
        c.pos += len;
    } else {
        // A short write leaves a truncated access unit at the end of the file, which no decoder can resume
        // after. Policy: cut the file back to the end of the last complete unit (c.pos), say the unit was not
        // written (the published index entry has written = false), close the file and wait for the next
        // keyframe with parameter sets (opened again in append mode at the cut), with the disk back-off.
        const int err = errno;
        if (::ftruncate(c.fd, static_cast<off_t>(c.pos)) != 0) LOGE("podlinkd: cannot cut %s back to its last good unit: %s", c.dir_path.c_str(), strerror(errno));
        partial_[slot]++;
        disk_failed(slot, info.cam & 1, "writing a unit", err ? err : EIO, now_ns());
        close_cam(c);
        { std::lock_guard<std::mutex> lk(smu_); st_file_[ci].clear(); }
    }
    publish_idx(info, written, seg, offset);
    return written;
}

// The units of a camera that has no file (prehold.h: the newest keyframe's group, or about the last second when keyframes come closer
// than that; bounded by hold_limit_, see set_hold). Units given up are reported as not written; so is a unit before any keyframe, or one that
// overflows the bound, and the camera then waits for the next keyframe.
void Recorder::hold(int slot, int ci, const AuInfo& info, const uint8_t* data, size_t len, bool key) {
    PreHold& p = pend_[ci];
    if (!key && p.empty()) {
        if (target_valid_.load() && now_ns() >= fail_[ci].next_try) request_key(slot, info.cam & 1);   // nothing to write into: ask for a keyframe
        if (started_[ci].load()) before_key_[slot]++;
        not_written(slot, ci, info, false);           // after the start a loss (counted in before_key_), before it pre-start
        return;
    }
    const auto drop = [&](const AuInfo& u) { not_written(slot, ci, u); };
    if (!p.push(info, data, len, key, hold_limit_[ci].load(), hold_by_time_[ci].load(), drop)) not_written(slot, ci, info);   // too much to hold
}

void Recorder::not_written(int slot, int ci, const AuInfo& info, bool count) {
    if (started_[ci].load()) {
        if (count) dropped_[slot]++;
        publish_idx(info, false, -1, 0, false);
    } else {
        not_started_[slot]++;
        publish_idx(info, false, -1, 0, true);
    }
}

void Recorder::drop_pending(int slot, int ci) {
    pend_[ci].clear([&](const AuInfo& u) { not_written(slot, ci, u); });
}

// A target, a grant and no back-off: open the file at the held keyframe and write the held units, oldest first.
void Recorder::try_open_pending(int slot, int ci, bool count_skip) {
    PreHold& p = pend_[ci];
    if (p.empty() || !target_valid_.load() || !granted_.load()) return;
    CamFile& c = cams_[ci];
    const int64_t t_now = now_ns();
    if (t_now < fail_[ci].next_try) {
        if (count_skip) backoff_skipped_[slot]++;      // a disk error is being waited out: no open at this keyframe
        return;
    }
    AuInfo first = p.front().info;
    // the position letter: what this camera's file in this segment already has; else what the pod says now (the newest held unit), and never
    // the name the other camera of the pod has taken here
    first.name[1] = p.back().info.name[1];
    if (named_dir_[ci] == target_dir_) first.name[1] = named_[ci][1];
    else if (named_dir_[ci ^ 1] == target_dir_ && named_[ci ^ 1][1] == first.name[1]) first.name[1] = first.name[1] == 'r' ? 'f' : 'r';
    // What the files themselves say (it outlives a restart and a new slot): a file marked for this camera is taken again, one marked for the
    // other camera is never written; unmarked files are not looked at.
    const int mine = first.cam & 1;
    AuInfo alt = first;
    alt.name[1] = first.name[1] == 'r' ? 'f' : 'r';
    const int here = marked_cam(first), there = marked_cam(alt);
    if (here != mine && (there == mine || here >= 0)) first = alt;
    const bool taken = here == (mine ^ 1) && there == (mine ^ 1);      // both names hold the other camera: wait for the next segment
    errno = EEXIST;
    if (!taken && open_cam(slot, c, first)) {
        named_dir_[ci] = target_dir_;
        memcpy(named_[ci], first.name, sizeof named_[ci]);
        started_[ci] = true;                           // the camera's recording starts here: from now on an unwritten unit is a loss
        std::lock_guard<std::mutex> lk(smu_);
        char name[40];
        snprintf(name, sizeof name, "pod_%s.%s", first.name, first.codec == PL_CODEC_H264 ? "h264" : "hevc");
        st_file_[ci] = name;
    } else {
        disk_failed(slot, first.cam & 1, "opening the recording file", errno, t_now);
        std::lock_guard<std::mutex> lk(smu_);
        st_file_[ci].clear();
        return;                                        // the units stay held: the next try, or the next keyframe, decides
    }
    for (auto& u : p.take()) {
        if (c.fd >= 0) write_one(slot, ci, c, u.info, u.data.data(), u.data.size());
        else not_written(slot, ci, u.info);            // a write failed in the middle of the held units: the camera had started, a loss
    }
}

void Recorder::process(int slot, const AuInfo& info, const uint8_t* data, size_t len) {
    const int ci = slot * 2 + (info.cam & 1);
    CamFile& c = cams_[ci];
    const bool key = (info.flags & PL_AU_KEY) && (info.flags & PL_AU_PARAMS);
    // No grant: check_grant closed every file, so the unit goes to the pre-roll below and waits there (bounded) for the grant; a unit the hold
    // gives up is a loss once the camera had started (a grant lapse in the middle of a drive), pre-start before that.
    // a new segment (or codec): the file changes at a keyframe; until then the camera keeps writing into its old file
    if (c.fd >= 0 && key && target_valid_ && (c.dir_path != target_dir_ || c.codec != info.codec)) close_cam(c);
    if (c.fd >= 0) {
        write_one(slot, ci, c, info, data, len);
        return;
    }
    hold(slot, ci, info, data, len, key);
    try_open_pending(slot, ci, key);
}

}  // namespace podlinkd
