// Video recording (section 7.3). The link threads copy each access unit into a per-pod SPSC byte ring (no
// allocation, no lock, never blocks); one writer thread drains the rings, follows loggerd's segment directories with
// inotify, writes pod_<side><position>.hevc / .h264 at keyframes that carry parameter sets, holds flock(LOCK_SH)
// on every directory it has a file open in, never creates .lock files, and publishes one podEncodeIdx per unit.
#pragma once

#include <stdint.h>

#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include "../link/txq.hpp"
#include "prehold.h"
#include "publisher.h"
#include "types.h"

namespace podlinkd {

class Recorder {
 public:
    // Full: the ring is full (counted in dropped). Without a grant or a target a unit is queued all the same: the writer holds it (pre-roll).
    enum class Submit { Queued, Full };

    Recorder(const Options& opt, Publisher& pub);
    ~Recorder();
    void start();
    void stop();

    // Manager thread: the route loggerd is writing ("" = none: nothing is recorded).
    void set_route(const std::string& route);

    // Link thread of `slot`. Copies the unit; the caller publishes the index entry itself unless it was queued.
    Submit submit(int slot, const AuInfo& info, const uint8_t* data, size_t len);
    // Cameras of `slot` that need a keyframe now (bit per camera); clears the request.
    uint8_t take_keyframe_mask(int slot) { return kf_[slot].exchange(0); }
    // The pod went away (called by its link thread): the units queued before this call are written, then its files are closed so the
    // directories can be released.
    void pod_gone(int slot);
    // Ask for a keyframe of camera `cam` (rate limited unless `now`); the link thread sends the KEYFRAME_REQ.
    void request_key(int slot, int cam, bool now = false);
    // Link thread, when the pod's effective configuration is known: the rule and the byte limit of the pre-roll of its cameras (prehold.h:
    // keyframe interval and cap rate; at most 12 MiB per camera, 48 MiB for four).
    void set_hold(int slot, uint32_t kbps_cam0, uint32_t kbps_cam1, uint32_t gop, uint32_t fps);
    bool recording() const { return target_valid_.load(); }
    uint64_t before_keyframe(int slot) const { return before_key_[slot].load(); }
    uint64_t write_errors() const { return write_errors_.load(); }

    using Status = RecStatus;   // what PodLinkState publishes about the recording of one pod (types.h)
    Status status(int slot) const;

 private:
    struct Ring;
    struct CamFile;
    struct DirLock;
    void thread_main();
    void process(int slot, const AuInfo& info, const uint8_t* data, size_t len);
    void on_route_change();
    void scan_target();
    void drain_inotify();
    void note_segment(int seg, const std::string& dir);
    bool open_cam(int slot, CamFile& c, const AuInfo& info);
    int marked_cam(const AuInfo& info) const;
    void mark_cam(int fd, int cam);
    void close_cam(CamFile& c);
    void close_all();
    void close_gone(int slot);             // writer thread: see pod_gone
    // Pre-roll (writer thread): while a camera has no file (no segment yet, route not known yet, directory locked, disk back-off) its units
    // are held from a keyframe with parameter sets (prehold.h says which: about the last second); the file opens at that keyframe and the held
    // units are written first, so a recording starts on a decodable keyframe and loses no unit that arrived once the target existed.
    void publish_idx(const AuInfo& info, bool written, int seg, uint64_t offset, bool pre_start = false);
    // A unit that is not written: before its camera started recording in this route it is pre-start (counted in not_started_, index
    // entry preStart = true; not a loss); after the start it is a loss (counted in dropped_ unless `count` is false).
    void not_written(int slot, int ci, const AuInfo& info, bool count = true);
    bool write_one(int slot, int ci, CamFile& c, const AuInfo& info, const uint8_t* data, size_t len);
    void hold(int slot, int ci, const AuInfo& info, const uint8_t* data, size_t len, bool key);
    void try_open_pending(int slot, int ci, bool count_skip);
    void drop_pending(int slot, int ci);
    void check_grant();                    // writer thread: once per second, the age of <log root>/.grant

    Options opt_;
    Publisher& pub_;
    std::unique_ptr<Ring> ring_[kMaxPods];
    std::unique_ptr<CamFile[]> cams_;     // [slot * 2 + cam]
    std::unique_ptr<DirLock[]> dirs_;
    // Per camera [slot * 2 + cam]: the segment directory and name of the file it opened last (writer thread only). A pod's camera positions
    // can change within a session: a segment keeps the names it has, and two cameras never write one file.
    std::string named_dir_[kMaxPods * 2];
    char named_[kMaxPods * 2][4] = {};
    bool mark_failed_ = false;             // said once (writer thread only)
    std::atomic<uint32_t> hold_limit_[kMaxPods * 2];
    std::atomic<bool> hold_by_time_[kMaxPods * 2];
    std::unique_ptr<PreHold[]> pend_;     // [slot * 2 + cam]: the units held while no file is open (writer thread only)
    std::unique_ptr<Publisher::Scratch> scratch_;
    std::thread th_;
    std::atomic<bool> stop_{false};
    int efd_ = -1, ifd_ = -1;
    pl::Mutex mu_;                         // route
    std::string route_pending_;
    std::atomic<uint64_t> route_ver_{0};
    uint64_t route_seen_ = 0;
    std::string route_, root_;
    int target_seg_ = -1;
    std::atomic<int> target_seg_snapshot_{-1};
    std::string target_dir_;
    std::atomic<bool> target_valid_{false};
    std::atomic<uint8_t> kf_[kMaxPods];
    std::atomic<uint64_t> gone_[kMaxPods];   // 0: no; else bit 32 + the ring's entry count at pod_gone (files close once that many are done)
    std::atomic<uint64_t> before_key_[kMaxPods];
    std::atomic<uint64_t> write_errors_{0};
    // Space grant of podlogd (design, space budget): video is written only while <log root>/.grant is younger than kGrantMaxAgeNs.
    std::string grant_path_;
    std::atomic<bool> granted_{false};     // written by the writer thread, read by the link threads
    int64_t next_grant_check_ = 0;         // writer thread (and start(), before the thread exists)
    // disk-error back-off per camera (writer thread only, except the counters)
    struct Fail { int64_t next_try = 0, backoff = 0, last_log = 0; uint64_t suppressed = 0; };
    Fail fail_[kMaxPods * 2];
    std::atomic<uint32_t> queue_peak_[kMaxPods];
    std::atomic<uint64_t> dropped_[kMaxPods], partial_[kMaxPods], backoff_skipped_[kMaxPods], disk_errors_[kMaxPods];
    std::atomic<int64_t> backoff_until_[kMaxPods * 2];
    mutable std::mutex smu_;               // st_dir_, st_file_ (written by the writer thread, read by the publisher)
    std::string st_dir_;
    std::string st_file_[kMaxPods * 2];
    void disk_failed(int slot, int cam, const char* what, int err, int64_t t);
    std::atomic<int64_t> last_kf_req_[kMaxPods * 2];
    // Per camera: a file has been opened in the current route (the camera's recording has started). Writer thread writes; reset at a
    // route change. A unit not written before this is pre-start, after it a loss.
    std::atomic<bool> started_[kMaxPods * 2];
    std::atomic<uint64_t> not_started_[kMaxPods];
    FILE* index_ = nullptr;
};

}  // namespace podlinkd
