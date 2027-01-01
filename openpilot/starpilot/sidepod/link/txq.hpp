// txq.hpp - bounded transmit queues of section 2.3.
//
//   RtQueue    : priority queue for the interrupt IN endpoint. 6 classes, FIFO inside a class, 64 messages /
//                256 KiB. When full: ML messages (DET, LANE) older than 100 ms go first, then the oldest message of
//                the lowest class present (the new message itself if it is the lowest). Per-class drop counters.
//   VideoQueue : FIFO of VIDEO_AU payloads for the bulk IN endpoint, limit max(1 MiB, 0.5 s at the configured rate),
//                hard cap 4 MiB. Overflow drops that camera's queued units up to its next queued keyframe, requests
//                an IDR when the stream cannot resume at once, and flags the next unit sent DROPPED_BEFORE.
//
// Locking: one mutex per queue, held only for O(entries) work with no allocation and no system calls (a queue
// operation is a few hundred ns). On Linux the mutex has the PTHREAD_PRIO_INHERIT protocol, so a normal-priority
// producer holding it cannot keep the SCHED_FIFO transmit thread waiting (no priority inversion); where priority
// inheritance does not exist (MinGW, the Windows stand-in) a plain std::mutex is used, which is acceptable for a
// bench tool. All storage is allocated in the constructor.
//
// Sequence numbers: the endpoint `seq` is assigned when a message is popped for transmission, and every message
// dropped since the previous one makes the next seq skip, so a seq gap seen by the receiver equals the number of
// messages the sender dropped (3.1, 3.5) and seq stays monotonic although the queue reorders by priority.
#ifndef PL_TXQ_HPP
#define PL_TXQ_HPP

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include <condition_variable>
#include <memory>
#include <mutex>

#if defined(__linux__)
#include <pthread.h>
#include <time.h>
#endif

#include "frame.hpp"
#include "podlink.h"

namespace pl {

// ---- mutex / condition variable with priority inheritance where available ----------------------------------
#if defined(__linux__)
class Mutex {
 public:
    Mutex() {
        pthread_mutexattr_t a;
        pthread_mutexattr_init(&a);
        pthread_mutexattr_setprotocol(&a, PTHREAD_PRIO_INHERIT);
        pthread_mutex_init(&m_, &a);
        pthread_mutexattr_destroy(&a);
    }
    ~Mutex() { pthread_mutex_destroy(&m_); }
    Mutex(const Mutex&) = delete;
    Mutex& operator=(const Mutex&) = delete;
    void lock() { pthread_mutex_lock(&m_); }
    void unlock() { pthread_mutex_unlock(&m_); }
    pthread_mutex_t* native() { return &m_; }

 private:
    pthread_mutex_t m_;
};
class CondVar {
 public:
    CondVar() {
        pthread_condattr_t a;
        pthread_condattr_init(&a);
        pthread_condattr_setclock(&a, CLOCK_MONOTONIC);
        pthread_cond_init(&c_, &a);
        pthread_condattr_destroy(&a);
    }
    ~CondVar() { pthread_cond_destroy(&c_); }
    CondVar(const CondVar&) = delete;
    CondVar& operator=(const CondVar&) = delete;
    void notify_all() { pthread_cond_broadcast(&c_); }
    // Wait (mutex held) for a notification or timeout_ms; spurious wake-ups possible. Callers re-check state.
    void wait_for(Mutex& m, int timeout_ms) {
        timespec ts;
        clock_gettime(CLOCK_MONOTONIC, &ts);
        ts.tv_sec += timeout_ms / 1000;
        ts.tv_nsec += static_cast<long>(timeout_ms % 1000) * 1000000L;
        if (ts.tv_nsec >= 1000000000L) { ts.tv_sec++; ts.tv_nsec -= 1000000000L; }
        pthread_cond_timedwait(&c_, m.native(), &ts);
    }

 private:
    pthread_cond_t c_;
};
#else
class Mutex {
 public:
    void lock() { m_.lock(); }
    void unlock() { m_.unlock(); }
    std::mutex& native() { return m_; }

 private:
    std::mutex m_;
};
class CondVar {
 public:
    void notify_all() { c_.notify_all(); }
    void wait_for(Mutex& m, int timeout_ms) {
        std::unique_lock<std::mutex> lk(m.native(), std::adopt_lock);
        c_.wait_for(lk, std::chrono::milliseconds(timeout_ms));
        lk.release();
    }

 private:
    std::condition_variable c_;
};
#endif
class MutexLock {
 public:
    explicit MutexLock(Mutex& m) : m_(m) { m_.lock(); }
    ~MutexLock() { m_.unlock(); }
    MutexLock(const MutexLock&) = delete;
    MutexLock& operator=(const MutexLock&) = delete;

 private:
    Mutex& m_;
};

// ---- byte arena: first-fit allocator over one preallocated block, fixed block table ------------------------
class ByteArena {
 public:
    static constexpr size_t kMaxBlocks = 640;
    explicit ByteArena(size_t capacity) : cap_((capacity + 7) & ~size_t(7)), mem_(new uint8_t[cap_]) { reset(); }
    uint8_t* base() { return mem_.get(); }
    size_t capacity() const { return cap_; }
    void reset() { nb_ = 1; b_[0] = {0, cap_, true}; }
    // Allocate n bytes (8-aligned); returns the offset or SIZE_MAX if there is no contiguous block.
    size_t alloc(size_t n) {
        n = (n + 7) & ~size_t(7);
        if (n == 0) n = 8;
        for (size_t i = 0; i < nb_; i++) {
            if (!b_[i].free || b_[i].len < n) continue;
            const size_t off = b_[i].off;
            if (b_[i].len > n) {
                if (nb_ >= kMaxBlocks) continue;  // cannot split: try another block
                memmove(&b_[i + 1], &b_[i], (nb_ - i) * sizeof(Blk));
                nb_++;
                b_[i + 1].off = off + n;
                b_[i + 1].len = b_[i].len - n;
                b_[i + 1].free = true;
                b_[i].len = n;
            }
            b_[i].free = false;
            return off;
        }
        return SIZE_MAX;
    }
    // Free the block at off and merge with free neighbours.
    void release(size_t off) {
        size_t lo = 0, hi = nb_;
        while (lo < hi) { const size_t mid = (lo + hi) / 2; if (b_[mid].off < off) lo = mid + 1; else hi = mid; }
        if (lo >= nb_ || b_[lo].off != off) return;
        b_[lo].free = true;
        if (lo + 1 < nb_ && b_[lo + 1].free) { b_[lo].len += b_[lo + 1].len; erase(lo + 1); }
        if (lo > 0 && b_[lo - 1].free) { b_[lo - 1].len += b_[lo].len; erase(lo); }
    }

 private:
    struct Blk { size_t off, len; bool free; };
    void erase(size_t i) { memmove(&b_[i], &b_[i + 1], (nb_ - i - 1) * sizeof(Blk)); nb_--; }
    size_t cap_;
    std::unique_ptr<uint8_t[]> mem_;
    Blk b_[kMaxBlocks];
    size_t nb_ = 1;
};

// ---- RT queue -----------------------------------------------------------------------------------------------
// Priority classes of section 2.3 (0 = highest).
enum RtClass : int {
    kClsSync = 0,    // SYNC_RSP
    kClsControl = 1, // CONFIG_STATE, ACK, EVENT (and HELLO, BLOB_STATUS)
    kClsMl = 2,      // FRAME_META, DET, LANE
    kClsImu = 3,
    kClsHealth = 4,  // HEALTH (and anything unknown)
    kClsOutline = 5, // OUTLINE_STATUS, OUTLINE: below HEALTH, so a full queue drops them first. HEALTH's rt_dropped does not carry it
    kNumRtClasses = 6
};

// Class of a message type.
inline int rt_class_of(uint16_t t) {
    switch (t) {
        case PL_MSG_SYNC_RSP: return kClsSync;
        case PL_MSG_CONFIG_STATE: case PL_MSG_ACK: case PL_MSG_EVENT: case PL_MSG_HELLO: case PL_MSG_BLOB_STATUS: return kClsControl;
        case PL_MSG_FRAME_META: case PL_MSG_DET: case PL_MSG_LANE: return kClsMl;
        case PL_MSG_IMU: return kClsImu;
        case PL_MSG_OUTLINE_STATUS: case PL_MSG_OUTLINE: return kClsOutline;
        default: return kClsHealth;
    }
}

struct RtQueueStats {
    uint32_t dropped[kNumRtClasses] = {};  // per class: lost to overflow (includes age drops)
    uint32_t dropped_age = 0;              // of which: ML messages older than 100 ms
    uint32_t peak_msgs = 0, peak_bytes = 0;
    uint64_t pushed = 0, popped = 0;
};

class RtQueue {
 public:
    static constexpr size_t kMaxMsgs = 64;
    static constexpr int64_t kMlMaxAgeNs = 100000000;  // 100 ms
    explicit RtQueue(size_t max_msgs = kMaxMsgs, size_t max_bytes = 256 * 1024)
        : max_msgs_(max_msgs > kMaxMsgs ? kMaxMsgs : max_msgs), max_bytes_(max_bytes), arena_(max_bytes + 1024) {
        reset();
    }

    // Queue a message (payload of type `type`). now_ns = enqueue time (age drop). Returns false if this message
    // itself was dropped (counted). Never blocks.
    bool push(uint16_t type, const void* payload, size_t len, int64_t now_ns) {
        const int cls = rt_class_of(type);
        MutexLock lk(mu_);
        const size_t wire = wire_size(len);
        if (wire > PL_MAX_MSG_RT_IN || wire > max_bytes_) return drop_new(cls);
        bool purged = false;
        for (;;) {
            size_t off = SIZE_MAX;
            if (nmsg_ < max_msgs_ && bytes_ + wire <= max_bytes_ && free_ != kNil) off = arena_.alloc(len);
            if (off != SIZE_MAX) {
                const uint8_t e = free_;
                free_ = ent_[e].next;
                ent_[e] = {off, len, type, now_ns, kNil};
                if (len) memcpy(arena_.base() + off, payload, len);
                if (tail_[cls] == kNil) head_[cls] = e; else ent_[tail_[cls]].next = e;
                tail_[cls] = e;
                nmsg_++;
                bytes_ += wire;
                if (nmsg_ > st_.peak_msgs) st_.peak_msgs = static_cast<uint32_t>(nmsg_);
                if (bytes_ > st_.peak_bytes) st_.peak_bytes = static_cast<uint32_t>(bytes_);
                st_.pushed++;
                cv_.notify_all();
                return true;
            }
            if (!purged) { purged = true; if (purge_stale_ml(now_ns)) continue; }
            int low = -1;
            for (int c = kNumRtClasses - 1; c >= 0; c--) if (head_[c] != kNil) { low = c; break; }
            if (low < 0 || cls > low) return drop_new(cls);  // nothing queued, or the new message is the lowest
            drop_head(low);
        }
    }

    // Wait up to timeout_ms for a message, then write it as a complete frame (header with the seq described at the
    // top, payload, CRCs; t_tx still 0: stamp with frame_stamp before submitting) into out. Returns the wire size,
    // 0 on timeout or close, or when cap is too small (the message stays queued).
    size_t pop_frame(uint8_t* out, size_t cap, int timeout_ms, uint16_t* type = nullptr) {
        MutexLock lk(mu_);
        if (nmsg_ == 0 && !closed_ && timeout_ms > 0) cv_.wait_for(mu_, timeout_ms);
        if (nmsg_ == 0) return 0;
        int c = 0;
        while (head_[c] == kNil) c++;
        const uint8_t e = head_[c];
        const Ent en = ent_[e];
        if (cap < wire_size(en.len)) return 0;
        const uint32_t seq = next_seq_ + skip_;  // messages dropped since the last pop appear as a gap before this one
        const size_t n = frame_init(out, en.type, seq, en.len);
        if (en.len) memcpy(out + PL_HDR_SIZE, arena_.base() + en.off, en.len);
        frame_seal(out);
        next_seq_ = seq + 1;
        skip_ = 0;
        head_[c] = en.next;
        if (head_[c] == kNil) tail_[c] = kNil;
        release(e);
        st_.popped++;
        if (type) *type = en.type;
        return n;
    }

    // Wake a blocked pop_frame and make later calls return 0 at once.
    void close() { MutexLock lk(mu_); closed_ = true; cv_.notify_all(); }
    // Flush everything and restart the sequence at 0 (FunctionFS ENABLE, host silent). Counters are kept.
    void reset() {
        MutexLock lk(mu_);
        arena_.reset();
        for (size_t i = 0; i + 1 < kMaxMsgs; i++) ent_[i].next = static_cast<uint8_t>(i + 1);
        ent_[kMaxMsgs - 1].next = kNil;
        free_ = 0;
        for (int c = 0; c < kNumRtClasses; c++) head_[c] = tail_[c] = kNil;
        nmsg_ = bytes_ = 0;
        next_seq_ = 0;
        skip_ = 0;
        closed_ = false;
    }
    RtQueueStats stats() { MutexLock lk(mu_); return st_; }
    size_t size() { MutexLock lk(mu_); return nmsg_; }
    size_t bytes() { MutexLock lk(mu_); return bytes_; }

 private:
    static constexpr uint8_t kNil = 0xFF;
    struct Ent { size_t off, len; uint16_t type; int64_t t_enq; uint8_t next; };

    void release(uint8_t e) {
        arena_.release(ent_[e].off);
        bytes_ -= wire_size(ent_[e].len);
        nmsg_--;
        ent_[e].next = free_;
        free_ = e;
    }
    bool drop_new(int cls) { st_.dropped[cls]++; skip_++; return false; }
    void drop_head(int cls) {
        const uint8_t e = head_[cls];
        head_[cls] = ent_[e].next;
        if (head_[cls] == kNil) tail_[cls] = kNil;
        release(e);
        st_.dropped[cls]++;
        skip_++;
    }
    // Drop DET / LANE messages older than 100 ms; true if any was dropped.
    bool purge_stale_ml(int64_t now) {
        bool any = false;
        uint8_t prev = kNil;
        for (uint8_t e = head_[kClsMl]; e != kNil;) {
            const uint8_t nx = ent_[e].next;
            const bool ml = ent_[e].type == PL_MSG_DET || ent_[e].type == PL_MSG_LANE;
            if (ml && now - ent_[e].t_enq > kMlMaxAgeNs) {
                if (prev == kNil) head_[kClsMl] = nx; else ent_[prev].next = nx;
                if (tail_[kClsMl] == e) tail_[kClsMl] = prev;
                release(e);
                st_.dropped[kClsMl]++;
                st_.dropped_age++;
                skip_++;
                any = true;
            } else {
                prev = e;
            }
            e = nx;
        }
        return any;
    }

    size_t max_msgs_, max_bytes_;
    ByteArena arena_;
    Mutex mu_;
    CondVar cv_;
    Ent ent_[kMaxMsgs];
    uint8_t head_[kNumRtClasses], tail_[kNumRtClasses], free_ = 0;
    size_t nmsg_ = 0, bytes_ = 0;
    uint32_t next_seq_ = 0, skip_ = 0;
    bool closed_ = false;
    RtQueueStats st_;
};

// ---- video queue --------------------------------------------------------------------------------------------
struct VideoQueueStats {
    uint32_t dropped[4] = {};      // access units lost, per camera (queued units removed + incoming dropped)
    uint32_t peak_bytes = 0;
    uint64_t pushed = 0, popped = 0;
};

class VideoQueue {
 public:
    static constexpr size_t kMaxUnits = 256;
    static constexpr size_t kHardCap = 4u << 20;
    static constexpr unsigned kMaxCams = 4;
    // Queue limit for a total configured rate: max(1 MiB, 0.5 s at that rate), capped at 4 MiB.
    static size_t limit_for_kbps(uint32_t total_kbps) {
        size_t b = static_cast<size_t>(total_kbps) * 1000u / 8u / 2u;
        if (b < (1u << 20)) b = 1u << 20;
        return b > kHardCap ? kHardCap : b;
    }
    explicit VideoQueue(size_t hard_cap = kHardCap) : hard_(hard_cap), limit_(hard_cap < (1u << 20) ? hard_cap : (1u << 20)),
                                                       arena_(hard_cap + 4096) { reset(); }

    // Set the current limit (clamped to the hard cap); does not drop already queued units.
    void set_limit(size_t bytes) { MutexLock lk(mu_); limit_ = bytes > hard_ ? hard_ : bytes; }

    // Queue a VIDEO_AU payload (pl_video_au header + access unit; cam and keyframe are read from the header).
    // Returns false when the unit itself was dropped (counted; an IDR will be requested if needed).
    bool push(const uint8_t* payload, size_t len) {
        if (len < sizeof(pl_video_au)) return false;
        const unsigned cam = payload[2] < kMaxCams ? payload[2] : kMaxCams - 1;
        const bool key = (rd16(payload + 4) & PL_AU_KEY) != 0;
        MutexLock lk(mu_);
        if (skipping_[cam]) {
            if (!key) return drop_incoming(cam, false);
            skipping_[cam] = false;  // a keyframe resumes the stream
        }
        if (!fits(len)) {
            const bool removed = drop_cam_until_key(cam);
            if (key && !fits(len)) drop_cam_all(cam);
            if (fits(len) && !key && removed && !has_key(cam)) {
                // the units this one refers to are gone and no keyframe is queued: it cannot be decoded
                return drop_incoming(cam, true);
            }
            if (!fits(len)) return drop_incoming(cam, true);
        }
        const size_t off = arena_.alloc(len);
        if (off == SIZE_MAX || free_ == kNil) return drop_incoming(cam, true);
        const uint8_t e = free_;
        free_ = ent_[e].next;
        ent_[e] = {off, len, static_cast<uint8_t>(cam), key, latch_[cam], kNil};
        latch_[cam] = false;
        memcpy(arena_.base() + off, payload, len);
        if (tail_ == kNil) head_ = e; else ent_[tail_].next = e;
        tail_ = e;
        n_++;
        bytes_ += len;
        if (bytes_ > st_.peak_bytes) st_.peak_bytes = static_cast<uint32_t>(bytes_);
        st_.pushed++;
        cv_.notify_all();
        return true;
    }

    // Wait up to timeout_ms; write the oldest unit as a complete VIDEO_AU frame into out (t_tx still 0). The
    // DROPPED_BEFORE flag is set in the payload copy if this camera lost units since its previous one. Returns the
    // wire size or 0 (timeout, close, or cap too small: the unit stays queued).
    size_t pop_frame(uint8_t* out, size_t cap, int timeout_ms, uint8_t* cam = nullptr) {
        MutexLock lk(mu_);
        if (n_ == 0 && !closed_ && timeout_ms > 0) cv_.wait_for(mu_, timeout_ms);
        if (n_ == 0) return 0;
        const uint8_t e = head_;
        const Ent en = ent_[e];
        if (cap < wire_size(en.len)) return 0;
        const uint32_t seq = next_seq_ + skip_;
        const size_t n = frame_init(out, PL_MSG_VIDEO_AU, seq, en.len);
        memcpy(out + PL_HDR_SIZE, arena_.base() + en.off, en.len);
        if (en.dropped_before)  // the unit that follows a loss in stream order carries the flag
            wr16(out + PL_HDR_SIZE + 4, static_cast<uint16_t>(rd16(out + PL_HDR_SIZE + 4) | PL_AU_DROPPED_BEFORE));
        frame_seal(out);
        next_seq_ = seq + 1;
        skip_ = 0;
        head_ = en.next;
        if (head_ == kNil) tail_ = kNil;
        release(e);
        st_.popped++;
        if (cam) *cam = en.cam;
        return n;
    }

    // Sequence number for a non-video frame sent on the same endpoint (LOG, test data): shares the counter with
    // pop_frame so seq stays consecutive on the bulk IN stream.
    uint32_t take_seq() {
        MutexLock lk(mu_);
        const uint32_t seq = next_seq_ + skip_;
        next_seq_ = seq + 1;
        skip_ = 0;
        return seq;
    }
    // Cameras that need an IDR now (bit per camera); clears the request. The encoder side calls this per unit.
    uint8_t take_idr_request() { MutexLock lk(mu_); const uint8_t m = idr_; idr_ = 0; return m; }
    void close() { MutexLock lk(mu_); closed_ = true; cv_.notify_all(); }
    // Flush everything, restart seq at 0, forget drop state (ENABLE).
    void reset() {
        MutexLock lk(mu_);
        arena_.reset();
        for (size_t i = 0; i + 1 < kMaxUnits; i++) ent_[i].next = static_cast<uint8_t>(i + 1);
        ent_[kMaxUnits - 1].next = kNil;
        free_ = 0;
        head_ = tail_ = kNil;
        n_ = bytes_ = 0;
        next_seq_ = 0;
        skip_ = 0;
        idr_ = 0;
        closed_ = false;
        for (unsigned c = 0; c < kMaxCams; c++) skipping_[c] = latch_[c] = false;
    }
    VideoQueueStats stats() { MutexLock lk(mu_); return st_; }
    size_t bytes() { MutexLock lk(mu_); return bytes_; }
    size_t size() { MutexLock lk(mu_); return n_; }

 private:
    static constexpr uint8_t kNil = 0xFF;
    struct Ent { size_t off, len; uint8_t cam; bool key; bool dropped_before; uint8_t next; };

    // an empty queue takes any unit the arena holds: one large picture can be bigger than the limit of a low configured rate
    bool fits(size_t len) const { return n_ < kMaxUnits - 1 && (bytes_ + len <= limit_ || (n_ == 0 && len <= hard_)); }
    void release(uint8_t e) {
        arena_.release(ent_[e].off);
        bytes_ -= ent_[e].len;
        n_--;
        ent_[e].next = free_;
        free_ = e;
    }
    bool has_key(unsigned cam) const {
        for (uint8_t e = head_; e != kNil; e = ent_[e].next) if (ent_[e].cam == cam && ent_[e].key) return true;
        return false;
    }
    void remove_entry(uint8_t prev, uint8_t e) {
        const uint8_t nx = ent_[e].next;
        if (prev == kNil) head_ = nx; else ent_[prev].next = nx;
        if (tail_ == e) tail_ = prev;
        const unsigned cam = ent_[e].cam;
        release(e);
        st_.dropped[cam]++;
        skip_++;
        mark_successor(cam, nx);
    }
    // Remove the camera's queued units that precede its first queued keyframe. True if any was removed.
    bool drop_cam_until_key(unsigned cam) {
        bool any = false;
        uint8_t prev = kNil;
        for (uint8_t e = head_; e != kNil;) {
            const uint8_t nx = ent_[e].next;
            if (ent_[e].cam == cam) {
                if (ent_[e].key) break;
                remove_entry(prev, e);
                any = true;
            } else {
                prev = e;
            }
            e = nx;
        }
        return any;
    }
    // Remove every queued unit of the camera (an incoming keyframe supersedes them).
    void drop_cam_all(unsigned cam) {
        uint8_t prev = kNil;
        for (uint8_t e = head_; e != kNil;) {
            const uint8_t nx = ent_[e].next;
            if (ent_[e].cam == cam) remove_entry(prev, e); else prev = e;
            e = nx;
        }
    }
    // The next unit of this camera in stream order (queued after `from`, else the next one pushed) gets DROPPED_BEFORE.
    void mark_successor(unsigned cam, uint8_t from) {
        for (uint8_t e = from; e != kNil; e = ent_[e].next)
            if (ent_[e].cam == cam) { ent_[e].dropped_before = true; return; }
        latch_[cam] = true;
    }
    bool drop_incoming(unsigned cam, bool enter_skipping) {
        st_.dropped[cam]++;
        latch_[cam] = true;
        skip_++;
        if (enter_skipping) { skipping_[cam] = true; idr_ = static_cast<uint8_t>(idr_ | (1u << cam)); }
        return false;
    }

    size_t hard_, limit_;
    ByteArena arena_;
    Mutex mu_;
    CondVar cv_;
    Ent ent_[kMaxUnits];
    uint8_t head_ = kNil, tail_ = kNil, free_ = 0, idr_ = 0;
    size_t n_ = 0, bytes_ = 0;
    uint32_t next_seq_ = 0, skip_ = 0;
    bool closed_ = false;
    bool skipping_[kMaxCams] = {}, latch_[kMaxCams] = {};  // latch_: the next pushed unit of the camera gets DROPPED_BEFORE
    VideoQueueStats st_;
};

}  // namespace pl
#endif
