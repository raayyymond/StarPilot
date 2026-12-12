#include "recorder.h"

#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <sys/eventfd.h>
#include <sys/file.h>
#include <sys/inotify.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>

#include "common/swaglog.h"
#include "common/timing.h"

namespace podlinkd {
namespace {

constexpr size_t kRingBytes = 4u << 20;     // per pod: 8 MiB in all (section 2.3)
constexpr uint32_t kRingEntries = 256;      // power of two
constexpr int64_t kKeyRequestGapNs = 500000000;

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
    uint64_t pos = 0;
    uint8_t codec = 0;
    bool bad = false;                  // a write failed: wait for the next keyframe to open a fresh file
};

struct Recorder::DirLock {
    int seg = -1, fd = -1, refs = 0;
};

Recorder::Recorder(const Options& opt, Publisher& pub)
    : opt_(opt), pub_(pub), cams_(new CamFile[kMaxPods * 2]), dirs_(new DirLock[6]), scratch_(new Publisher::Scratch()) {
    for (int i = 0; i < kMaxPods; i++) {
        ring_[i].reset(new Ring());
        kf_[i] = 0;
        gone_[i] = false;
        before_key_[i] = 0;
        last_kf_req_[i * 2] = 0;
        last_kf_req_[i * 2 + 1] = 0;
    }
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
        target_valid_ = true;
        index_ = fopen((opt_.record_dir + "/pod_index.csv").c_str(), "a");
    } else {
        ifd_ = inotify_init1(IN_CLOEXEC | IN_NONBLOCK);
        if (ifd_ >= 0 && !root_.empty()) {
            if (inotify_add_watch(ifd_, root_.c_str(), IN_CREATE | IN_MOVED_TO | IN_ONLYDIR) < 0)
                LOGW("podlinkd: inotify on %s: %s (retried at the next route change)", root_.c_str(), strerror(errno));
        }
    }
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

void Recorder::pod_gone(int slot) {
    gone_[slot] = true;
    uint64_t one = 1;
    if (efd_ >= 0 && write(efd_, &one, sizeof one) < 0) {}
}

Recorder::Submit Recorder::submit(int slot, const AuInfo& info, const uint8_t* data, size_t len) {
    if (!target_valid_.load(std::memory_order_relaxed)) return Submit::NoTarget;
    Ring& r = *ring_[slot];
    const uint32_t eh = r.ehead.load(std::memory_order_relaxed);
    if (eh - r.etail.load(std::memory_order_acquire) >= kRingEntries || len > kRingBytes / 2) return Submit::Full;
    uint64_t pos = r.bhead.load(std::memory_order_relaxed);
    size_t off = static_cast<size_t>(pos % kRingBytes);
    if (off + len > kRingBytes) { pos += kRingBytes - off; off = 0; }   // an entry is contiguous: skip the tail of the ring
    if (pos + len - r.btail.load(std::memory_order_acquire) > kRingBytes) return Submit::Full;
    memcpy(r.buf.get() + off, data, len);
    Ring::Entry& e = r.ent[eh % kRingEntries];
    e.info = info;
    e.info.len = static_cast<uint32_t>(len);
    e.end = pos + len;
    e.off = static_cast<uint32_t>(off);
    r.bhead.store(pos + len, std::memory_order_release);
    r.ehead.store(eh + 1, std::memory_order_release);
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
        if (route_ver_.load() != route_seen_) on_route_change();
        if (ifd_ >= 0) drain_inotify();
        for (int s = 0; s < kMaxPods; s++) {
            if (gone_[s].exchange(false)) for (int c = 0; c < 2; c++) close_cam(cams_[s * 2 + c]);
        }
        bool more = true;
        while (more && !stop_) {
            more = false;
            for (int s = 0; s < kMaxPods; s++) {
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
    close_all();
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
    target_dir_.clear();
    target_valid_ = false;
    if (route_.empty()) { close_all(); return; }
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
    target_dir_ = dir;
    target_valid_ = true;
    for (int s = 0; s < kMaxPods; s++) kf_[s] |= 3;   // every camera: switch within one GOP at the latest
}

bool Recorder::open_cam(int slot, CamFile& c, const AuInfo& info) {
    // directory lock: shared, so the deleter's LOCK_EX | LOCK_NB fails while a file of ours is open in it
    int di = -1;
    for (int i = 0; i < 6; i++) if (dirs_[i].refs > 0 && dirs_[i].seg == target_seg_) di = i;
    if (di < 0) {
        for (int i = 0; i < 6 && di < 0; i++) if (dirs_[i].refs == 0) di = i;
        if (di < 0) return false;
        const int fd = open(target_dir_.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC);
        if (fd < 0) return false;
        if (flock(fd, LOCK_SH | LOCK_NB) != 0) { ::close(fd); return false; }   // the deleter holds it right now
        dirs_[di].seg = target_seg_;
        dirs_[di].fd = fd;
    }
    char name[40];
    snprintf(name, sizeof name, "pod_%s.%s", info.name, info.codec == PL_CODEC_H264 ? "h264" : "hevc");
    const int fd = openat(dirs_[di].fd, name, O_WRONLY | O_CREAT | O_APPEND | O_CLOEXEC, 0644);
    if (fd < 0) {
        if (dirs_[di].refs == 0) { ::close(dirs_[di].fd); dirs_[di].fd = -1; dirs_[di].seg = -1; }
        return false;
    }
    struct stat st;
    c.pos = fstat(fd, &st) == 0 ? static_cast<uint64_t>(st.st_size) : 0;   // a restarted daemon appends
    c.fd = fd;
    c.seg = target_seg_;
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

void Recorder::close_all() {
    for (int i = 0; i < kMaxPods * 2; i++) close_cam(cams_[i]);
}

void Recorder::process(int slot, const AuInfo& info, const uint8_t* data, size_t len) {
    CamFile& c = cams_[slot * 2 + (info.cam & 1)];
    const bool key = (info.flags & PL_AU_KEY) && (info.flags & PL_AU_PARAMS);
    bool written = false;
    uint64_t offset = 0;
    int seg = -1;
    if (target_valid_) {
        const bool stale = c.fd < 0 || c.seg != target_seg_ || c.codec != info.codec;
        if (stale && key) {
            close_cam(c);
            if (!open_cam(slot, c, info)) { write_errors_++; request_key(slot, info.cam & 1); }
        }
        if (c.fd < 0 || c.bad) {
            before_key_[slot]++;                       // nothing to write into: wait for a keyframe with parameter sets
            request_key(slot, info.cam & 1);
        } else {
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
                offset = c.pos;
                seg = c.seg;
                c.pos += len;
            } else {
                write_errors_++;
                LOGE("podlinkd: write to segment %d failed: %s", c.seg, strerror(errno));
                close_cam(c);
                request_key(slot, info.cam & 1);
            }
        }
    }
    const int64_t t_written = now_ns();
    pub_.encode_idx(*scratch_, info, written, seg, offset, t_written);
    if (index_ && written)
        fprintf(index_, "%d,%u,%u,%u,%d,%llu,%u,%u,%llu\n", slot, info.cam, info.au_seq, info.frame_id, seg,
                static_cast<unsigned long long>(offset), info.len, info.flags, static_cast<unsigned long long>(info.mid_ns));
    if (index_ && (info.au_seq % 20) == 0) fflush(index_);
}

}  // namespace podlinkd
