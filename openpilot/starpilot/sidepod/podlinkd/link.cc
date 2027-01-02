#include "link.h"

#include <math.h>
#include <unistd.h>

#include <algorithm>
#include <deque>
#include <vector>
#include <cstdlib>
#include <chrono>

#include "../link/msg.hpp"
#include "../link/stats.hpp"
#include "../link/sync.hpp"
#include "../link/transport_unix.hpp"
#ifdef PL_WITH_LIBUSB
#include "../link/transport_usb.hpp"
#endif
#include "common/swaglog.h"
#include "imuhold.h"
#include "prefs.h"
#include "usbev.h"

namespace podlinkd {
namespace {

constexpr int64_t kMs = 1000000, kSec = 1000000000;
constexpr size_t kMaxImuRecs = 2048;
constexpr int64_t kSnapshotEveryNs = 500 * kMs;
constexpr int64_t kLadderHoldNs = 700 * kMs;     // a ladder step stays visible for at least one 2 Hz publication
constexpr int64_t kOwnStallNs = 250 * kMs;       // a longer gap between two ladder passes (normally ms): the rest of it was not watched
constexpr int64_t kOwnStallResendNs = kSec;      // after a gap this long the configuration goes out again at once (the pod may have stopped)
constexpr int kBuckets = 12;
constexpr int64_t kMetaWaitNs = 30 * kMs;        // a video unit waits at most this long for the FRAME_META of its frame (see on_video)
constexpr size_t kMaxPendingAu = 16;             // per camera; beyond this the oldest is released unresolved
constexpr uint32_t kFaultClockAdj = PL_FAULT_CLOCK_ADJ;

inline int64_t u2i(uint64_t v) { return static_cast<int64_t>(v); }
uint32_t random_u32() {
    timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    uint64_t x = static_cast<uint64_t>(ts.tv_nsec) * 0x9E3779B97F4A7C15ull ^ static_cast<uint64_t>(ts.tv_sec) ^ (static_cast<uint64_t>(getpid()) << 32);
    x ^= x >> 29; x *= 0xBF58476D1CE4E5B9ull; x ^= x >> 32;
    uint32_t r = static_cast<uint32_t>(x);
    return r ? r : 1;
}
bool same_config(const pl_config& a, const pl_config& b) {
    pl_config x = a, y = b;
    x.config_seq = y.config_seq = 0;
    return memcmp(&x, &y, sizeof x) == 0;
}

// The factory record of a pod's HELLO (POD_FACTORY_CAL.md 3.1 / 3.7): what the comma knows, as the PodLinkState.Pod.FactoryState enum value
// (0 unknown, 1 unsupported, 2 none, 3 open, 4 sealed, 5 corrupt, 6 rejected, 7 wrongSerial). Only open / sealed fill `rec` and `crc`: a record is
// never handed on unless magic, version, size, crc32 and the serial of THIS HELLO all agree, and the state TLV agrees with the record.
enum FactoryEnum : uint8_t { F_UNKNOWN = 0, F_UNSUPPORTED, F_NONE, F_OPEN, F_SEALED, F_CORRUPT, F_REJECTED, F_WRONG_SERIAL };
const char* const kFactoryName[] = {"unknown", "unsupported", "none", "open", "sealed", "corrupt", "rejected", "wrongSerial"};
uint8_t factory_verdict(const pl::HelloInfo& h, uint32_t* crc, uint8_t* rec) {
    *crc = 0;
    memset(rec, 0, PL_FACTORY_RECORD_SIZE);
    if (!h.has_factory_state) return h.has_factory ? F_REJECTED : F_UNSUPPORTED;   // a pod that does not know the store (an older build)
    const uint8_t st = h.factory_state.state;
    if (st == PL_FACTORY_NONE || st == PL_FACTORY_CORRUPT) {
        if (h.has_factory) return F_REJECTED;                                       // a record the pod's own state denies
        return st == PL_FACTORY_NONE ? F_NONE : F_CORRUPT;
    }
    if (st != PL_FACTORY_OPEN && st != PL_FACTORY_SEALED) return F_REJECTED;       // a state this build does not know
    if (!h.has_factory) return F_REJECTED;                                          // "a record" with none attached
    const pl::FactoryCheck c = pl::factory_record_check(h.factory, h.factory_len, h.serial);
    if (c == pl::FactoryCheck::Serial) return F_WRONG_SERIAL;
    if (c != pl::FactoryCheck::Ok) return F_REJECTED;
    uint32_t rc;
    memcpy(&rc, h.factory + pl::kFactoryCrcOff, 4);
    if (rc != h.factory_state.record_crc) return F_REJECTED;                         // the two TLVs describe different records
    *crc = rc;
    memcpy(rec, h.factory, PL_FACTORY_RECORD_SIZE);
    return st == PL_FACTORY_SEALED ? F_SEALED : F_OPEN;
}

}  // namespace

// ---- session state: everything that belongs to one connection --------------------------------------------------
struct PodLink::Session {
    struct Bucket { int64_t sec = -1; uint32_t count = 0, lost = 0; };
    struct Mid { uint32_t frame_id = 0; int64_t mid_pod = 0; bool used = false, exposure_ok = false; uint64_t sof_pod = 0; };
    // A video unit whose FRAME_META has not been seen yet (the bulk endpoint overtook the real-time one): the whole message is
    // held, payload copied (rare path: allocates), until the metadata arrives or kMetaWaitNs after reception.
    struct PendingAu { pl::RxMsg m; std::vector<uint8_t> payload; int64_t deadline = 0; };

    Session() : rt_gap(true), bulk_gap(true), batch_gap(true) {
        for (int i = 0; i < 2; i++) { frame_gap[i] = pl::GapCounter(true); au_gap[i] = pl::GapCounter(true); }
    }
    // identity
    pl::HelloInfo pod;
    bool have_pod = false, incompatible = false;
    pl::Caps caps;
    int64_t t_connect = 0, t_hello = 0, last_rt_in = 0, last_hello_sent = 0, last_rt_in_boot = -1;
    // time
    pl::SyncClient sync{0x2545F4914F6CDD1Dull};   // schedule, tokens, estimator: the same code podbench runs
    pl::ImuClock imu_clock;
    ImuHold imu_hold;                      // IMU batches waiting for imu_clock to become valid (imuhold.h)
    pl::TickContinuity tick_cont;
    uint32_t violations = 0;               // times the estimate was discarded by a clock violation
    // loss accounting
    pl::GapCounter rt_gap, bulk_gap, batch_gap;
    pl::GapCounter frame_gap[2], au_gap[2];
    pl::MlCoverage cov[2][2];
    uint64_t tick_discont_base = 0, resyncs = 0, last_skipped = 0, video_before_key = 0, writer_dropped = 0;
    // streams
    pl::StreamStats stats[kNumStreams];
    Bucket buckets[kNumStreams][kBuckets];
    uint64_t tot_count[kNumStreams] = {}, tot_lost[kNumStreams] = {};
    int64_t last_msg[kNumStreams] = {};
    bool skip_to_key[2] = {false, false};
    Mid mid[2][64];
    unsigned mid_head[2] = {0, 0};
    uint32_t last_meta_id[2] = {0, 0};
    int64_t last_meta_rx[2] = {0, 0};
    std::deque<PendingAu> pend[2];
    uint64_t au_held = 0, au_released_unresolved = 0, au_flushed_at_end = 0;
    bool fault_clock_seen = false;
    int64_t fault_clock_noted = 0;
    // configuration
    pl::Caps cfg_caps;
    uint64_t settings_ver = ~0ull;
    Settings settings;
    bool config_ready = false, have_sent = false, rejected_valid = false, standby_sent = false;
    pl_config last_sent{}, rejected{}, effective{};
    bool have_effective = false;
    int64_t config_sent_ns = 0;
    unsigned config_retries = 0;
    int64_t mode_diff_since = 0;    // since when the pod's reported state contradicts the mode last sent (0 = it does not)
    unsigned reasserts = 0;         // CONFIG_SETs sent for that reason since pod and comma last agreed (back-off)
    uint32_t applied_seq = 0;
    uint16_t cfg_status = 0, cfg_bad_offset = 0;
    uint8_t pod_state = 0;          // pl_state + 1; 0 = unknown
    uint32_t fault_bits = 0;
    bool health_valid = false;
    pl_health health{};
    // A picture that overtook its FRAME_META (BULK_IN and RT_IN are not ordered to each other): it waits for that message and for
    // nothing else. One per camera; the frame's time is still the only time it can get.
    struct GreyWait { bool used = false; uint64_t t_sof = 0; int64_t sent_boot = 0, rx = 0, rx_boot = 0, rx_end = 0; grey::Picture pic; } grey_wait[2];
    int64_t grey_log_next = 0;
    uint32_t grey_logged = 0;
    int64_t outline_log_next = 0;
    uint32_t outline_logged = 0;
    int64_t health_rx = 0, applied_ns = 0, health_rx_boot = -1;
    // recovery ladder
    int64_t ladder_ns = 0;          // the last ladder pass
    bool step1 = false, step2 = false, step3 = false;
    uint8_t recovery = REC_NONE;
    int64_t recovery_set = 0, last_snapshot = 0;
    uint64_t last_sig = ~0ull;      // signature of the state last published (see service())
    uint32_t last_stale = 0;        // stream stale flags last published
    int64_t last_kf_sent = 0;
    // USB activity events (usbev.h): what was last reported, so only changes and a slow counters line are sent
    uint32_t usb_ctr_n = 0;
    int64_t usb_chk_next = 0, usb_ctr_next = 0, usb_ctr_prev_t = 0, usb_err_next[4] = {};
    pl::EpStats usb_prev[4];
    uint64_t usb_err_rep[4][4] = {};   // [endpoint][errors, bad_frames, dropped, skipped_bytes]: totals already reported
};

PodLink::PodLink(int slot, const Options& opt, SettingsHub& hub, Publisher& pub, Recorder& rec, grey::Exchange& grey,
                 outline::Exchange& outline)
    : slot_(slot), opt_(opt), hub_(hub), pub_(pub), rec_(rec), grey_(grey), outline_(outline), rxbuf_(new uint8_t[PL_MAX_MSG_BULK_IN + 4096]),
      txbuf_(new uint8_t[2048]), payload_(new uint8_t[2048]), imu_ns_(new int64_t[kMaxImuRecs]) {
    comma_session_ = random_u32();
}

PodLink::~PodLink() {
    stop();
    join();
}

void PodLink::set_unix_prefix(const std::string& p) { unix_prefix_ = p; }
void PodLink::set_usb_serial(const std::string& s) { std::lock_guard<std::mutex> lk(tmu_); serial_ = s; }
void PodLink::retarget_usb(const std::string& s) {
    std::lock_guard<std::mutex> lk(tmu_);
    new_serial_ = s;
    retarget_ = true;
}
std::string PodLink::usb_serial() const { std::lock_guard<std::mutex> lk(tmu_); return retarget_ ? new_serial_ : serial_; }

void PodLink::start() {
    th_ = std::thread([this] { thread_main(); });
}
void PodLink::stop() { stop_ = true; }
void PodLink::join() { if (th_.joinable()) th_.join(); }

PodSnapshot PodLink::snapshot() {
    std::lock_guard<std::mutex> lk(tmu_);
    PodSnapshot r = snap_;
    snap_.n_bins = 0;   // each closed bin is published once
    return r;
}

// ---- connection loop -------------------------------------------------------------------------------------------
std::unique_ptr<pl::Transport> PodLink::open_transport() {
    std::string err;
    if (!unix_prefix_.empty()) {
        return pl::UnixTransport::connect(unix_prefix_, clk_, 150, &err);
    }
#ifdef PL_WITH_LIBUSB
    pl::UsbTransport::Options o;
    o.realtime = opt_.realtime;
    {
        std::lock_guard<std::mutex> lk(tmu_);
        if (retarget_) { serial_ = new_serial_; retarget_ = false; }
        o.serial = serial_;
    }
    if (o.serial.empty()) return nullptr;
    return pl::UsbTransport::open(o, clk_, &err);
#else
    return nullptr;
#endif
}

void PodLink::thread_main() {
    bool open_fail_noted = false;
    int64_t open_fail_last = 0, open_fail_n = 0;
    while (!stop_) {
        sample_map();   // a map reading older than any stamp the transport's receive thread takes once it is open (see run_session)
        std::unique_ptr<pl::Transport> t = open_transport();
        if (!t) {
            if (down_since_ == 0) down_since_ = clk_.now_ns();
            // no pod to open (or the open failed): one event when the wait starts, then one per 30 s (not one per retry)
            open_fail_n++;
            if (!open_fail_noted || clk_.now_ns() - open_fail_last > 30 * kSec) {
                if (!(usb_mode() && usb_serial().empty()))
                    usbev().emit(slot_, "open_failed", usbev_fmt(",\"serial\":%s,\"tries\":%lld", usbev_str(usb_mode() ? usb_serial() : unix_prefix_).c_str(),
                                                               static_cast<long long>(open_fail_n)));
                open_fail_noted = true;
                open_fail_last = clk_.now_ns();
            }
            {
                std::lock_guard<std::mutex> lk(tmu_);
                snap_.connected = false;
                if (snap_.present) snap_.recovery = REC_WAITING;
            }
            const int64_t until = clk_.now_ns() + (usb_mode() ? 500 : 100) * kMs;
            while (!stop_ && clk_.now_ns() < until) usleep(20000);
            continue;
        }
        tr_ = t.get();
        usb_ = usb_mode() ? t.get() : nullptr;
        link_ups_++;
        open_fail_noted = false;
        open_fail_n = 0;
        const int64_t up_at = clk_.now_ns();
        {
            int speed = 0;   // libusb_speed: 1 low, 2 full, 3 high, 4 super, 5 super plus, 0 unknown
#ifdef PL_WITH_LIBUSB
            if (usb_) if (auto* u = dynamic_cast<pl::UsbTransport*>(usb_)) speed = u->usb_speed();
#endif
            usbev().emit(slot_, "open", usbev_fmt(",\"serial\":%s,\"transport\":\"%s\",\"linkUps\":%u,\"speed\":%d",
                                                usbev_str(usb_mode() ? usb_serial() : unix_prefix_).c_str(), usb_mode() ? "usb" : "unix", link_ups_, speed));
        }
        const bool ok = run_session(*t);
        flush_pending_at_end();
        rec_.pod_gone(slot_);
        tr_ = nullptr;
        usb_ = nullptr;
        t.reset();
        down_since_ = clk_.now_ns();
        usbev().emit(slot_, "close", usbev_fmt(",\"reason\":\"%s\",\"upMs\":%lld,\"linkUps\":%u", stop_ ? "stop" : ok ? "link_lost" : "ladder_exhausted",
                                             static_cast<long long>((down_since_ - up_at) / kMs), link_ups_));
        disconnected_snapshot();
        if (stop_) break;
        // back-off before the next open: after a ladder exhaustion 1 s, doubling to 10 s while opening keeps failing
        const int64_t wait_ms = ok ? 200 : backoff_ms_;
        if (!ok) backoff_ms_ = std::min<int64_t>(backoff_ms_ * 2, 10000);
        const int64_t until = clk_.now_ns() + wait_ms * kMs;
        while (!stop_ && clk_.now_ns() < until) usleep(20000);
    }
}

// A session ends (link lost, ladder exhausted, shutdown) with video units still held for their metadata: they are written and
// indexed now, with the metadata unresolved (midExposureValid false, midExposureNs 0), and counted - never lost silently.
void PodLink::flush_pending_at_end() {
    if (!s_) return;
    Session& s = *s_;
    flush_imu_hold(false, "session_end");
    uint64_t n = 0;
    no_mid_ = true;
    for (int c = 0; c < 2; c++) {
        while (!s.pend[c].empty()) {
            s.au_released_unresolved++;
            s.au_flushed_at_end++;
            n++;
            process_video(s.pend[c].front().m);
            s.pend[c].pop_front();
        }
    }
    no_mid_ = false;
    if (n) LOGW("podlinkd[%d]: session ended with %llu held video unit(s): written with metadata unresolved (held %llu, unresolved %llu, flushed at end %llu in this session)",
                slot_, static_cast<unsigned long long>(n), static_cast<unsigned long long>(s.au_held),
                static_cast<unsigned long long>(s.au_released_unresolved), static_cast<unsigned long long>(s.au_flushed_at_end));
}

void PodLink::disconnected_snapshot() {
    hub_.set_pod_active(slot_, false);
    grey_.lost();
    outline_.lost();
    {
        std::lock_guard<std::mutex> lk(tmu_);
        snap_.connected = false;
        snap_.recovery = REC_WAITING;
        for (auto& s : snap_.streams) s.running = false;
        for (auto& c : snap_.cam_running) c = false;
    }
    note_change();   // link down: published at once
}

// ---- one session ----------------------------------------------------------------------------------------------
bool PodLink::run_session(pl::Transport& t) {
    (void)t;
    s_.reset(new Session());
    Session& s = *s_;
    sample_map();   // the map must hold a reading older than the session's first stamp (t_connect), or that stamp is never convertible
    const int64_t now = clk_.now_ns();
    s.t_connect = s.last_rt_in = s.ladder_ns = now;
    char tname[16];   // this session's receive threads, started before, keep their own name; those of later sessions inherit this one
    snprintf(tname, sizeof tname, "podlinkd-%d", slot_);
    pthread_setname_np(pthread_self(), tname);
    s.last_rt_in_boot = boot_.now_checked_ns();
    s.settings_ver = ~0ull;
    s.sync.set_asymmetry_ns(0);
    down_since_ = 0;
    rt_seq_.reset();
    {
        std::lock_guard<std::mutex> lk(tmu_);
        snap_ = PodSnapshot();
        snap_.present = true;
        snap_.link_up_count = link_ups_;
        snap_.recovery = REC_NONE;
        snap_.sync_violations = 0;
        snap_.session_id = 0;
        if (!serial_.empty()) strncpy(snap_.serial, serial_.c_str(), sizeof snap_.serial - 1);
    }
    send_hello();
    for (;;) {
        if (stop_) { send_standby_best_effort(); return true; }
        if (!tr_->connected()) return true;
        if (!pump_one(3)) return true;
        const int64_t n = clk_.now_ns();
        service(n);
        if (s.step3) return false;
    }
}

bool PodLink::pump_one(int wait_ms) {
    pl::RxMsg m;
    const int r = tr_->recv(&m, rxbuf_.get(), PL_MAX_MSG_BULK_IN + 4096, wait_ms);
    if (r == pl::TR_DISCONNECTED) return false;
    if (r == pl::TR_OVERFLOW) return true;
    if (r == 1) {
        on_message(m);
        // drain what is queued without sleeping: the queue is bounded and the other endpoint may have more
        for (int i = 0; i < 64; i++) {
            pl::RxMsg m2;
            const int r2 = tr_->recv(&m2, rxbuf_.get(), PL_MAX_MSG_BULK_IN + 4096, 0);
            if (r2 == pl::TR_DISCONNECTED) return false;
            if (r2 != 1) break;
            on_message(m2);
            if (!tr_->connected()) break;
        }
    }
    return true;
}

// ---- sending --------------------------------------------------------------------------------------------------
bool PodLink::send_rt(uint16_t type, const void* payload, size_t n, int64_t* t_tx) {
    const size_t len = pl::frame_encode(txbuf_.get(), 2048, type, rt_seq_.take(), payload, n);
    if (!len) return false;
    return tr_->send(pl::Ep::RtOut, txbuf_.get(), len, 20, t_tx) > 0;
}

void PodLink::send_hello() {
    pl::HelloInfo h;
    h.role = PL_ROLE_COMMA;
    h.session_id = comma_session_;
    strncpy(h.name, "podlinkd", sizeof h.name - 1);
    strncpy(h.sw, "1", sizeof h.sw - 1);
    const size_t n = pl::build_hello(payload_.get(), 2048, h);
    if (n) send_rt(PL_MSG_HELLO, payload_.get(), n);
    s_->last_hello_sent = clk_.now_ns();
}

// One SYNC_REQ for pl::SyncClient: t1 is the stamp the transport puts in the header of this very request.
bool PodLink::send_sync_req(uint32_t token, int64_t now, int64_t* t1) {
    const size_t n = pl::build_sync_req(payload_.get(), 2048, token, static_cast<uint64_t>(now));
    const size_t len = n ? pl::frame_encode(txbuf_.get(), 2048, PL_MSG_SYNC_REQ, rt_seq_.take(), payload_.get(), n) : 0;
    return len && tr_->send(pl::Ep::RtOut, txbuf_.get(), len, 20, t1) > 0;
}

bool PodLink::send_command(uint8_t cmd) {
    if (cmd == PL_CMD_CLEAR_FAULTS && failed_clear_sends_ < opt_.fault_clear_sends) { failed_clear_sends_++; return false; }
    const size_t n = pl::build_command(payload_.get(), 2048, cmd, 0);
    return n && send_rt(PL_MSG_COMMAND, payload_.get(), n);
}

void PodLink::send_keyframe_req(uint8_t mask) {
    const size_t n = pl::build_keyframe_req(payload_.get(), 2048, mask);
    if (n) send_rt(PL_MSG_KEYFRAME_REQ, payload_.get(), n);
}

// ---- configuration ---------------------------------------------------------------------------------------------
// Take new settings when the manager published some: side and asymmetry apply at once.
void PodLink::refresh_settings() {
    Session& s = *s_;
    if (s.settings_ver == hub_.version()) return;
    s.settings = hub_.get();
    s.settings_ver = s.settings.version;
    const PodPref* pref = s.settings.prefs.find(s.pod.serial);
    side_ = pref ? pref->side : 0;
    snap_asym_ = s.settings.prefs.valid ? s.settings.prefs.asymmetry_ns : 0;
    snap_asym_cal_ = s.settings.prefs.valid && s.settings.prefs.asymmetry_calibrated;
    s.sync.set_asymmetry_ns(snap_asym_);
    std::lock_guard<std::mutex> lk(tmu_);
    snap_.listed = pref != nullptr;
    snap_.side = side_;
    snap_.calibration = pref && !pref->calibration.empty() && access((opt_.calibration_dir + "/" + pref->calibration).c_str(), R_OK) == 0;
}

void PodLink::maybe_send_config(int64_t now, bool force) {
    Session& s = *s_;
    if (!s.have_pod || s.incompatible) return;
    if (!s.config_ready) {
        const pl::SyncEstimate e = s.sync.estimate(now);
        if (e.state == pl::SyncState::Locked || now - s.t_hello >= 2 * kSec) s.config_ready = true;
        else return;
    }
    refresh_settings();
    const PodPref* pref = s.settings.prefs.find(s.pod.serial);
    hub_.set_pod_active(slot_, pref != nullptr && s.settings.prefs.valid);
    PodConfig pc = compute_config(s.settings, pref, s.caps, std::max(1, hub_.active_pods()),
                                  s.pod.has_minor ? s.pod.proto_minor : 0);
    pc.cfg.struct_version = 1;
    const bool differs = !s.have_sent || !same_config(pc.cfg, s.last_sent);
    const bool unacked = s.have_sent && s.applied_seq != s.last_sent.config_seq;
    bool need = force || (differs && !(s.rejected_valid && same_config(pc.cfg, s.rejected)));
    if (!need && unacked && !s.rejected_valid && now - s.config_sent_ns > kSec && s.config_retries < 3) {
        need = true;   // no CONFIG_STATE within 1 s: send it again (a fresh sequence number)
        s.config_retries++;
    }
    // The pod can leave the commanded mode by itself (host silent for 2 s: design 2.4).  It keeps applied_seq, so neither `differs` nor
    // `unacked` sees it: compare its reported state with the mode sent.  Only STANDBY and ACTIVE count; STARTING / STOPPING are on their
    // way, FAULT / UPDATE / BOOT are the pod's own.  0.5 s of contradiction, also after any send, then again 1, 2, 4, 8, 8 ... s apart.
    const bool pod_standby = s.pod_state == PL_STATE_STANDBY + 1, pod_active = s.pod_state == PL_STATE_ACTIVE + 1;
    const bool want_active = s.last_sent.mode == PL_MODE_ACTIVE;
    if (s.have_sent && pc.cfg.mode != s.last_sent.mode) s.reasserts = 0;   // a new command starts afresh
    bool reassert = false;
    if (!s.have_sent || s.rejected_valid || !(want_active ? pod_standby : pod_active)) {
        s.mode_diff_since = 0;
        if (s.have_sent && (want_active ? pod_active : pod_standby)) s.reasserts = 0;
    } else if (!s.mode_diff_since) {
        s.mode_diff_since = now;
    } else if (!need && now - std::max(s.mode_diff_since, s.config_sent_ns) >= 500 * kMs &&
               (!s.reasserts || now - s.config_sent_ns >= (kSec << std::min(s.reasserts - 1, 3u)))) {
        need = reassert = true;
    }
    if (!need) return;
    if (force) s.rejected_valid = false;
    const uint32_t boot_ms = static_cast<uint32_t>(now / kMs);
    pc.cfg.config_seq = std::max<uint32_t>(last_cfg_seq_ + 1, boot_ms);
    last_cfg_seq_ = pc.cfg.config_seq;
    const size_t n = pl::build_config_set(payload_.get(), 2048, pc.cfg);
    if (!n || !send_rt(PL_MSG_CONFIG_SET, payload_.get(), n)) return;
    if (differs || force || reassert) s.config_retries = 0;
    if (reassert) {
        s.reasserts++;
        LOGW("podlinkd[%d]: pod %s reports state %u, wanted mode %u: configuration sent again (%u)", slot_, s.pod.serial, s.pod_state - 1u,
             pc.cfg.mode, s.reasserts);
        usbev().emit(slot_, "reassert", usbev_fmt(",\"pod\":%u,\"want\":%u,\"n\":%u", s.pod_state, pc.cfg.mode, s.reasserts));
    }
    s.mode_diff_since = 0;
    s.last_sent = pc.cfg;
    s.have_sent = true;
    s.config_sent_ns = now;
    // (the burst on a change into ACTIVE belongs to pl::SyncClient::service: design 5.9, not a call here)
}

void PodLink::send_standby_best_effort() {
    Session& s = *s_;
    if (!s.have_pod || s.incompatible || !tr_ || !tr_->connected()) return;
    pl_config c = pl::config_default();
    const PodPref* pref = s.settings.prefs.find(s.pod.serial);
    c.side = pref ? pref->side : 0;
    c.config_seq = ++last_cfg_seq_;
    const size_t n = pl::build_config_set(payload_.get(), 2048, c);
    if (n) send_rt(PL_MSG_CONFIG_SET, payload_.get(), n);
    usleep(30000);
}

// ---- message handling ------------------------------------------------------------------------------------------
// tmu_ held. Judge the factory record of this HELLO and put the verdict (and the record only if it verified) into the snapshot.
void PodLink::set_factory_locked(const pl::HelloInfo& h) {
    const uint8_t before = snap_.factory_state;
    snap_.factory_state = factory_verdict(h, &snap_.factory_crc, snap_.factory_record);
    if (snap_.factory_state != before) {
        if (snap_.factory_state == F_OPEN || snap_.factory_state == F_SEALED) LOGW("podlinkd[%d]: pod %s: factory record %s, crc %08x", slot_, h.serial, kFactoryName[snap_.factory_state], snap_.factory_crc);
        else LOGW("podlinkd[%d]: pod %s: no usable factory record (%s)", slot_, h.serial, kFactoryName[snap_.factory_state]);
    }
}

static bool cameras_differ(const pl::HelloInfo& a, const pl::HelloInfo& b) {
    if (a.n_sensors != b.n_sensors) return true;
    for (unsigned i = 0; i < b.n_sensors && i < 2; i++)
        if (memcmp(&a.sensors[i], &b.sensors[i], sizeof a.sensors[i]) != 0) return true;
    return false;
}

// tmu_ held. The camera list of the session and everything copied from it: what is named, computed or published from now on uses it.
void PodLink::set_cameras_locked(const pl::HelloInfo& h) {
    Session& s = *s_;
    s.pod.n_sensors = h.n_sensors;
    memcpy(s.pod.sensors, h.sensors, sizeof s.pod.sensors);
    s.caps.num_cams = static_cast<uint8_t>(h.n_sensors ? h.n_sensors : 2);
    snap_.n_cams = h.n_sensors;
    for (unsigned i = 0; i < h.n_sensors && i < 2; i++) snap_.sensors[i] = h.sensors[i];
    LOGW("podlinkd[%d]: pod %s: camera list changed: camera 0 is %s", slot_, h.serial, h.n_sensors && h.sensors[0].position == 1 ? "rear" : "forward");
}

void PodLink::new_pod_session(const pl::HelloInfo& h, int64_t now) {
    Session& s = *s_;
    s.pod = h;
    s.have_pod = true;
    s.t_hello = now;
    s.sync.reset(now);
    s.imu_clock.reset();
    s.imu_hold.reset_policy();
    s.tick_cont.reset();
    s.rt_gap.reset(); s.bulk_gap.reset(); s.batch_gap.reset();
    for (int i = 0; i < 2; i++) {
        s.frame_gap[i].reset(); s.au_gap[i].reset();
        s.skip_to_key[i] = false;
        s.mid_head[i] = 0;
        s.last_meta_id[i] = 0; s.last_meta_rx[i] = 0;   // the new session's frame ids start again: "metadata in flight" starts from nothing
        for (auto& m : s.mid[i]) m = Session::Mid();
        for (int k = 0; k < 2; k++) s.cov[i][k] = pl::MlCoverage();
    }
    for (int k = 0; k < kNumStreams; k++) {
        s.stats[k].reset();
        for (auto& b : s.buckets[k]) b = Session::Bucket();
        s.tot_count[k] = s.tot_lost[k] = 0;
        s.last_msg[k] = 0;
    }
    s.tick_discont_base = 0;
    s.resyncs = s.video_before_key = s.writer_dropped = 0;
    s.config_ready = s.have_sent = s.rejected_valid = s.have_effective = false;
    s.config_retries = 0;
    s.mode_diff_since = 0;
    s.reasserts = 0;
    if (ot_.serial != h.serial) ot_ = Overtemp();   // another pod in this slot
    ot_.serial = h.serial;
    // A new pod process or link can be in a new FAULT with no state seen in between (a hot pod goes STANDBY -> FAULT).  A remembered
    // FAULT of another cause is forgotten, so that the next report names the cause; a heat FAULT is kept (the cooled pod may not say it).
    if (!ot_.thermal) ot_.fault = false;
    ot_.cool_since = ot_.run_since = 0;            // nothing is known of the gap
    s.applied_seq = 0;
    s.cfg_status = s.cfg_bad_offset = 0;
    s.pod_state = 0;
    s.fault_bits = 0;   // placeholder only: pod_state 0 (unknown) is published with it until the pod's first state; consumers read it as "not reported yet"
    s.health_valid = false;
    s.grey_wait[0].used = s.grey_wait[1].used = false;
    grey_.session(h.serial);
    outline_.session(h.serial);
    s.outline_log_next = 0;
    s.settings_ver = ~0ull;
    s.caps = pl::Caps();
    if (h.has_features) s.caps.features = h.features;
    s.caps.num_cams = static_cast<uint8_t>(h.n_sensors ? h.n_sensors : 2);
    s.incompatible = h.proto_version != PL_PROTO_VERSION;
    if (s.incompatible) LOGE("podlinkd[%d]: pod %s speaks protocol %u, this daemon speaks %u: not configuring it", slot_, h.serial, h.proto_version, PL_PROTO_VERSION);
    const Settings st = hub_.get();
    const PodPref* pref = st.prefs.find(h.serial);
    side_ = pref ? pref->side : 0;
    {
        std::lock_guard<std::mutex> lk(tmu_);
        snap_.present = true;
        snap_.connected = true;
        strncpy(snap_.serial, h.serial, sizeof snap_.serial - 1);
        strncpy(snap_.name, h.name, sizeof snap_.name - 1);
        strncpy(snap_.sw, h.sw, sizeof snap_.sw - 1);
        snap_.proto = h.proto_version;
        snap_.proto_minor = h.proto_minor;
        snap_.session_id = h.session_id;
        snap_.hw_rev = h.hw.hw_rev;
        snap_.boot_count = h.hw.boot_count;
        memcpy(snap_.app_sha, h.hw.app_sha256_head, 8);
        snap_.features = h.features;
        snap_.usb_speed = h.usb_speed;
        snap_.listed = pref != nullptr;
        snap_.side = pref ? pref->side : 0;
        snap_.n_cams = h.n_sensors;
        for (unsigned i = 0; i < h.n_sensors && i < 2; i++) snap_.sensors[i] = h.sensors[i];
        set_factory_locked(h);
        snap_.calibration = false;
        if (pref && !pref->calibration.empty()) snap_.calibration = access((opt_.calibration_dir + "/" + pref->calibration).c_str(), R_OK) == 0;
        snap_.recovery = s.recovery;
    }
}

void PodLink::on_hello(const pl::RxMsg& m) {
    Session& s = *s_;
    pl::HelloInfo h;
    if (!pl::parse_hello(m.payload, m.h.payload_len, &h) || h.role != PL_ROLE_POD) return;
    const bool fresh = !s.have_pod || h.session_id != s.pod.session_id || strncmp(h.serial, s.pod.serial, sizeof h.serial) != 0;
    if (fresh) {
        // A pod process restart does not drop the link: it arrives here as a new session id on the same connection. That is a
        // session end for the units still held for their metadata of the old session: written and counted now, with the old
        // session's estimate and counters, before new_pod_session() resets them (they would otherwise wait for metadata that
        // can never come, or be written under the new session's frame ids).
        if (s.have_pod) flush_pending_at_end();
        new_pod_session(h, m.t_rx_ns);
        s.rt_gap.observe(m.h.seq);   // adopt the sequence of this first message
        backoff_ms_ = 1000;
    }
    if (!fresh) {   // the same session announces itself again (a retry, or a side change): the factory record is read again, never assumed
        std::lock_guard<std::mutex> lk(tmu_);
        set_factory_locked(h);
        // and so is the camera list: a right pod learns its side only when its streams start, and its camera positions change then
        if (cameras_differ(s.pod, h)) set_cameras_locked(h);
    }
    // the pod announces itself again (its own restart or a retry): answer so it learns our session.  A new pod session is always answered; a
    // repeated HELLO of the same session only when our last HELLO is older than 200 ms.  The pod (podd, fakepod) answers EVERY HELLO with a
    // HELLO: answering every one here too made a HELLO ping-pong at the link round-trip rate (measured with fakepod: ~1,480 HELLO/s each way
    // per pod, 20 wake-ups per published message, 41 % of a core on the comma); the 200 ms limit ends the exchange after one round.
    if (fresh || m.t_rx_ns - s.last_hello_sent > 200 * kMs) send_hello();
}

Times PodLink::make_times(int64_t t_rx, int64_t t_rx_boot, int64_t t_rx_end) {
    Times tm;
    tm.est = s_->sync.estimate(t_rx);
    tm.ok = tm.est.valid;
    tm.t_rx = t_rx;
    tm.t_rx_boot = t_rx_boot;
    tm.t_rx_end = t_rx_end;
    if (t_rx_boot < 0) rx_missing_++;
    tm.map = &map_;
    // timeFlags (design 5.7) that hold for every message of this pod: the asymmetry is the per-host preference (uncalibrated
    // unless the preferences say a calibration record exists: a measured constant can be 0), the clock model is unverified until 5.6 step 6 has passed for this
    // hardware revision (no such record exists yet), and 5.3 check c may have fired.
    tm.flags = static_cast<uint16_t>((snap_asym_cal_ ? 0 : TF_ASYMMETRY_UNCAL) | TF_CLOCK_MODEL_UNVERIFIED |
                                     (tm.est.clock_model_violated ? TF_CLOCK_MODEL_VIOLATED : 0));
    return tm;
}

// The estimator discarded its estimate (a sample contradicted its bound: the pod clock stepped): it relocks by itself
// (SyncClient restarted the burst); what was derived from the old conversion goes too.
void PodLink::clock_violation(int64_t now) {
    (void)now;
    Session& s = *s_;
    s.violations++;
    usbev().emit(slot_, "clock_violation", usbev_fmt(",\"n\":%u", s.violations));
    flush_imu_hold(false, "clock_violation");   // held batches go out unconverted: the finding then reports the fault
    s.imu_hold.reset_policy();
    s.imu_clock.reset();
    for (auto& st : s.stats) st.break_chain();
    {
        std::lock_guard<std::mutex> lk(tmu_);
        snap_.sync_violations = s.violations;
    }
}

void PodLink::after_sync_feed(int64_t now) {
    if (s_->sync.take_reset()) clock_violation(now);
}

void PodLink::on_sync_rsp(const pl::RxMsg& m) {
    Session& s = *s_;
    pl_sync_rsp r;
    if (!pl::parse_sync_rsp(m.payload, m.h.payload_len, &r)) return;
    s.sync.on_response(r.token, r.t2_ns, m.h.t_tx_ns, m.t_rx_ns);   // plausibility and the bound check are the estimator's
    after_sync_feed(m.t_rx_ns);
}

// ---- stream accounting ----------------------------------------------------------------------------------------
void PodLink::count_only(int k, int64_t t_rx, uint32_t lost) {
    Session& s = *s_;
    s.tot_count[k]++;
    s.tot_lost[k] += lost;
    s.last_msg[k] = t_rx;
    Session::Bucket& b = s.buckets[k][(t_rx / kSec) % kBuckets];
    if (b.sec != t_rx / kSec) { b.sec = t_rx / kSec; b.count = b.lost = 0; }
    b.count++;
    b.lost += lost;
}

void PodLink::note(int k, int64_t t_rx, uint32_t lost, bool conv, const Times& tm, int64_t tx_pod, int64_t t_pub, int64_t ref_pod,
                   int64_t sof_pod, uint32_t stream_id) {
    count_only(k, t_rx, lost);
    if (lost) {
        Session& s = *s_;
        s.stats[k].add_lost(lost);
    }
    // t_rx and the link-clock stamps are in one domain; t_pub (and the BOOTTIME conversion of the reference stamp) in the other
    int64_t ref_boot = 0, b = 0, e = 0;
    const bool mapped = conv && tm.ok && !tm.failed && tm.map && tm.map->to_boot(tm.to_link(ref_pod), &ref_boot, &e) && tm.map->to_boot(t_rx, &b, &e);
    if (mapped) s_->stats[k].record(t_rx, t_rx - tm.to_link(tx_pod), t_pub - ref_boot, tm.to_link(sof_pod), stream_id, tm.est.epoch);
    else s_->stats[k].break_chain();   // an unconverted stretch is not a period
}

int64_t PodLink::mid_lookup(int cam, uint32_t frame_id, bool* ok, bool* exposure_ok) const {
    const Session& s = *s_;
    for (const auto& m : s.mid[cam & 1]) {
        if (m.used && m.frame_id == frame_id) { *ok = true; if (exposure_ok) *exposure_ok = m.exposure_ok; return m.mid_pod; }
    }
    *ok = false;
    if (exposure_ok) *exposure_ok = false;
    return 0;
}

void PodLink::on_frame_meta(const pl::RxMsg& m) {
    Session& s = *s_;
    pl_frame_meta fm;
    if (!pl::parse_frame_meta(m.payload, m.h.payload_len, &fm) || fm.cam > 1) return;
    Times tm = make_times(m.t_rx_ns, m.t_rx_boot_ns, m.t_rx_end_ns);
    const uint32_t lost = s.frame_gap[fm.cam].observe(fm.frame_id);
    s.last_meta_id[fm.cam] = fm.frame_id;
    s.last_meta_rx[fm.cam] = m.t_rx_ns;
    // mid-exposure in pod time (5.2): needs the camera's SENSOR constants
    int64_t mid_pod = 0;
    bool have_mid = false;
    if (fm.cam < s.pod.n_sensors) {
        const pl_tlv_sensor& sn = s.pod.sensors[fm.cam];
        const int64_t rows = (fm.height ? fm.height : sn.height) / 2;
        const double row_ns = static_cast<double>(rows) * static_cast<double>(sn.line_time_ns) * static_cast<double>(sn.rows_per_output_row_q8) / 256.0;
        mid_pod = u2i(fm.t_sof_ns) + sn.sof_to_row0_ns + static_cast<int64_t>(llround(row_ns)) - static_cast<int64_t>(fm.exposure_us) * 500;
        have_mid = true;
        Session::Mid& e = s.mid[fm.cam][s.mid_head[fm.cam]++ % 64];
        e.frame_id = fm.frame_id; e.mid_pod = mid_pod; e.used = true; e.exposure_ok = (fm.flags & PL_META_EXPOSURE_ACCURATE) != 0;
        e.sof_pod = fm.t_sof_ns;
        if (fm.cam < 2 && s.grey_wait[fm.cam].used && static_cast<int32_t>(fm.frame_id - s.grey_wait[fm.cam].pic.frame_id) >= 0) grey_date(fm.cam);
    }
    // PodFrame: sof, and (centre row) the row timing and exposure terms; none of them is calibrated (no calibration records exist)
    tm.flags |= TF_SOF_UNCAL;
    if (have_mid) tm.flags |= TF_ROW_TIMING_UNCAL | ((fm.flags & PL_META_EXPOSURE_ACCURATE) ? 0 : TF_EXPOSURE_UNCERTAIN);
    // ML coverage: which model results this frame should produce
    const bool streams_det = s.have_effective && (s.effective.streams & PL_STREAM_DET) && s.effective.mode == PL_MODE_ACTIVE;
    const bool streams_lane = s.have_effective && (s.effective.streams & PL_STREAM_LANE) && s.effective.mode == PL_MODE_ACTIVE;
    const bool cam_on = s.have_effective && (s.effective.ml_cam_mask & (1u << fm.cam));
    const unsigned every = s.have_effective && s.effective.ml_every ? s.effective.ml_every : 1;
    const bool due = cam_on && (fm.frame_id % every) == 0;
    s.cov[fm.cam][0].on_meta(fm.frame_id, streams_det && due);
    s.cov[fm.cam][1].on_meta(fm.frame_id, streams_lane && due);
    const int64_t t_pub = pub_.frame(scratch_, slot_, snap_side(), fm, m.h.seq, m.h.t_tx_ns, m.t_rx_ns, tm, have_mid ? mid_pod : 0);
    note(S_META0 + fm.cam, m.t_rx_ns, lost, true, tm, u2i(m.h.t_tx_ns), t_pub, have_mid ? mid_pod : u2i(fm.t_sof_ns), u2i(fm.t_sof_ns), fm.frame_id);
    release_pending(fm.cam, m.t_rx_ns);   // a video unit may have been waiting for exactly this metadata
}

void PodLink::on_list(const pl::RxMsg& m, bool lane) {
    Session& s = *s_;
    pl::ListView v;
    const bool ok = lane ? pl::parse_list_hdr(m.payload, m.h.payload_len, &v) : pl::parse_det(m.payload, m.h.payload_len, &v);
    if (!ok || v.h.cam > 1) return;
    Times tm = make_times(m.t_rx_ns, m.t_rx_boot_ns, m.t_rx_end_ns);
    pl::MlCoverage& cov = s.cov[v.h.cam][lane ? 1 : 0];
    const uint64_t before = cov.missing();
    cov.on_result(v.h.frame_id);
    const uint32_t lost = static_cast<uint32_t>(cov.missing() - before);
    bool mid_ok = false, exp_ok = false;
    const int64_t mid_pod = mid_lookup(v.h.cam, v.h.frame_id, &mid_ok, &exp_ok);
    tm.flags |= TF_SOF_UNCAL;   // the ML stamps are those of the frame: sof, and its mid-exposure when the metadata is known
    if (mid_ok) tm.flags |= TF_ROW_TIMING_UNCAL | (exp_ok ? 0 : TF_EXPOSURE_UNCERTAIN);
    int64_t t_pub;
    if (lane) t_pub = pub_.lanes(scratch_, slot_, snap_side(), v, m.h.seq, m.h.t_tx_ns, m.t_rx_ns, tm, mid_pod, mid_ok);
    else t_pub = pub_.detections(scratch_, slot_, snap_side(), v, m.h.seq, m.h.t_tx_ns, m.t_rx_ns, tm, mid_pod, mid_ok);
    note((lane ? S_LANE0 : S_DET0) + v.h.cam, m.t_rx_ns, lost, true, tm, u2i(m.h.t_tx_ns), t_pub, mid_ok ? mid_pod : u2i(v.h.t_sof_ns),
         u2i(v.h.t_sof_ns), v.h.frame_id);
}

void PodLink::on_imu(const pl::RxMsg& m) {
    Session& s = *s_;
    pl::ImuView v;
    if (!pl::parse_imu(m.payload, m.h.payload_len, &v)) return;
    // receive-time bookkeeping: always now, whether the batch is held or not
    const uint32_t lost = s.batch_gap.observe(v.h.batch_seq);
    if (v.h.tick_period_ps) {
        const unsigned odr = s.have_effective && s.effective.imu_odr_hz ? s.effective.imu_odr_hz : 240;
        s.tick_cont.set_step(1e12 / static_cast<double>(odr) / static_cast<double>(v.h.tick_period_ps));
        s.imu_clock.observe_batch(v.h.tick_int, u2i(v.h.t_int_ns), v.h.tick_period_ps);
    }
    for (unsigned i = 0; i < v.h.count; i++) s.tick_cont.observe(pl::imu_at(v, i).tick);
    // While the IMU clock has no fit (the first ~1 s of a session) a batch with a sound link estimate waits (imuhold.h) and goes out
    // converted when the fit exists; without an estimate it could not be converted later either, so it goes out as it always did.
    const bool can_hold = s.sync.estimate(m.t_rx_ns).valid && v.h.tick_period_ps && v.h.count <= kMaxImuRecs;
    const ImuHold::Flush f = s.imu_hold.on_batch(m, lost, s.imu_clock.valid(), can_hold, clk_.now_ns(),
                                                 [this](const pl::RxMsg& hm, uint32_t hl, bool conv, bool held) { return publish_imu(hm, hl, conv, held); });
    report_imu_flush(f);
}

// Publish one IMU batch with its own receive stamps; converted when `convert`, the link estimate of that receive time is valid and the IMU
// clock has a fit. Returns whether it went out converted.
bool PodLink::publish_imu(const pl::RxMsg& m, uint32_t lost, bool convert, bool held) {
    Session& s = *s_;
    pl::ImuView v;
    if (!pl::parse_imu(m.payload, m.h.payload_len, &v)) return false;
    Times tm = make_times(m.t_rx_ns, m.t_rx_boot_ns, m.t_rx_end_ns);
    const bool times = convert && tm.ok && s.imu_clock.valid() && v.h.count <= kMaxImuRecs;
    if (times) for (unsigned i = 0; i < v.h.count; i++) imu_ns_[i] = s.imu_clock.sample_pod_time(pl::imu_at(v, i).tick, v.h.group_delay_us);
    // (design 5.7: that term is stampBoundNs, not part of syncBoundNs; the INT1 floor is not calibrated, so no correction and a bit)
    tm.stamp_bound_ns = times ? s.imu_clock.bound_ns() : 0;
    tm.flags |= TF_IMU_GROUP_DELAY_DATASHEET | (s.imu_clock.int1_calibrated() ? 0 : TF_IMU_INT1_UNCAL);
    const int64_t t_pub = pub_.imu(scratch_, slot_, snap_side(), v, m.h.seq, m.h.t_tx_ns, m.t_rx_ns, tm, times ? imu_ns_.get() : nullptr);
    const int64_t ref = times && v.h.count ? imu_ns_[v.h.count - 1] : u2i(v.h.t_int_ns);
    // A held batch's publish delay is the hold, not a latency of the link or the pod: the statistics get the latency it would have had without the wait.
    const int64_t held_ns = held ? std::max<int64_t>(0, clk_.now_ns() - m.t_rx_ns) : 0;
    note(S_IMU, m.t_rx_ns, lost, times, tm, u2i(m.h.t_tx_ns), t_pub - held_ns, ref, u2i(v.h.t_int_ns), v.h.batch_seq);
    return times;
}

// Held IMU batches go out now (convert = false: a fault; see imuhold.h).
void PodLink::flush_imu_hold(bool convert, const char* why) {
    if (!s_) return;
    report_imu_flush(s_->imu_hold.flush(convert, why, clk_.now_ns(),
                                        [this](const pl::RxMsg& hm, uint32_t hl, bool conv, bool held) { return publish_imu(hm, hl, conv, held); }));
}

// One usage event per flush (count, converted, how long the oldest was held); one log line too when batches went out unconverted.
void PodLink::report_imu_flush(const ImuHold::Flush& f) {
    if (!f.n) return;
    usbev().emit(slot_, "imu_hold_flush", usbev_fmt(",\"n\":%zu,\"converted\":%zu,\"heldMs\":%lld,\"why\":\"%s\"", f.n, f.converted,
                                                  static_cast<long long>(f.held_ns / kMs), f.why));
    if (f.converted < f.n)
        LOGW("podlinkd[%d]: %zu held IMU batch(es) published unconverted (%s), oldest held %lld ms", slot_, f.n - f.converted, f.why,
             static_cast<long long>(f.held_ns / kMs));
}

void PodLink::on_health(const pl::RxMsg& m) {
    Session& s = *s_;
    pl_health h;
    if (!pl::parse_health(m.payload, m.h.payload_len, &h)) return;
    s.health = h;
    s.health_valid = true;
    s.health_rx = m.t_rx_ns;
    s.health_rx_boot = m.t_rx_boot_ns;
    if (h.state == PL_STATE_ACTIVE && h.throttle_level == 0) grey_.pod_running();
    if (h.state <= PL_STATE_UPDATE) s.pod_state = static_cast<uint8_t>(h.state + 1);
    s.fault_bits = h.fault_bits;
    note_pod_clock(m.t_rx_ns);
    if (h.state <= PL_STATE_UPDATE) overtemp_report(m.t_rx_ns, false);
    if (h.state == PL_STATE_FAULT && ot_.thermal) {
        // the temperature and the throttle level decide, not bit 6: the pod keeps that for as long as the FAULT.  0 = no reading.
        if (h.cpu_temp_c10 == 0 || h.cpu_temp_c10 >= kOvertempCoolC10 || h.throttle_level >= 3) ot_.cool_since = 0;
        else if (!ot_.cool_since) ot_.cool_since = m.t_rx_ns;
    }
}

// Pod fault bit 9 (the pod's own check: CLOCK_MONOTONIC no longer follows CLOCK_MONOTONIC_RAW, design 5.1) is a model violation
// (5.3 check c). Reported on the rising edge and again every 30 s while the pod keeps reporting it (the flag lasts 60 s).
void PodLink::note_pod_clock(int64_t now) {
    Session& s = *s_;
    const bool bit = (s.fault_bits & kFaultClockAdj) != 0;
    if (bit && (!s.fault_clock_seen || now - s.fault_clock_noted >= 30 * kSec)) {
        s.sync.note_pod_clock_fault(now);
        s.fault_clock_noted = now;
        after_sync_feed(now);
    }
    s.fault_clock_seen = bit;
}

void PodLink::on_config_state(const pl::RxMsg& m) {
    Session& s = *s_;
    pl_config_state cs;
    if (!pl::parse_config_state(m.payload, m.h.payload_len, &cs)) return;
    s.cfg_status = cs.status;
    s.cfg_bad_offset = cs.bad_offset;
    s.applied_seq = cs.applied_seq;
    s.fault_bits = cs.fault_bits;
    note_pod_clock(m.t_rx_ns);
    if (cs.state <= PL_STATE_UPDATE) {
        s.pod_state = static_cast<uint8_t>(cs.state + 1);
        overtemp_report(m.t_rx_ns, true);
    }
    if (cs.status != PL_ST_OK) {
        // rejected: keep what the pod runs, do not send the same thing again (until the settings or the link change)
        if (s.have_sent) { s.rejected = s.last_sent; s.rejected_valid = true; }
        LOGW("podlinkd[%d]: pod %s rejected CONFIG_SET: status %u at offset %u", slot_, s.pod.serial, cs.status, cs.bad_offset);
        return;
    }
    s.rejected_valid = false;
    s.effective = cs.effective;
    s.have_effective = true;
    rec_.set_hold(slot_, cs.effective.video_kbps[0], cs.effective.video_kbps[1], cs.effective.video_gop, cs.effective.cam_fps);
    { std::lock_guard<std::mutex> lk(tmu_); snap_.have_effective = true; snap_.effective = cs.effective; }
    s.applied_ns = m.t_rx_ns;
    // nominal periods for the jitter statistics
    const int64_t frame_ns = cs.effective.cam_fps ? kSec / cs.effective.cam_fps : 0;
    for (int c = 0; c < 2; c++) {
        s.stats[S_META0 + c].set_nominal_period(frame_ns);
        s.stats[S_VIDEO0 + c].set_nominal_period(frame_ns);
        s.stats[S_DET0 + c].set_nominal_period(frame_ns * std::max<int>(1, cs.effective.ml_every));
        s.stats[S_LANE0 + c].set_nominal_period(frame_ns * std::max<int>(1, cs.effective.ml_every));
        s.stats[S_DET0 + c].set_id_step(std::max<uint32_t>(1, cs.effective.ml_every));   // frame ids of the ML streams step by ml_every
        s.stats[S_LANE0 + c].set_id_step(std::max<uint32_t>(1, cs.effective.ml_every));
    }
    s.stats[S_IMU].set_nominal_period(static_cast<int64_t>(cs.effective.imu_batch_ms) * kMs);
}

// A video unit is written and indexed in the order of its camera's bulk endpoint, but its FRAME_META travels on the real-time
// endpoint, and the two have no common order: the unit can be here first, which used to leave midExposureValid false in its
// index entry. When the metadata of a frame newer than the last one seen is plausibly in flight (metadata of this camera was
// received within the last 500 ms), the whole message is held until the metadata arrives or kMetaWaitNs after the unit was
// received, whichever comes first; the units behind it of the same camera wait too (the file order is the bulk order). After
// the wait the unit is written and published with midExposureValid false and midExposureNs 0, as before; nothing is lost
// and nothing is delayed by more than kMetaWaitNs (30 ms; a frame is 50 ms at 20 Hz). At most kMaxPendingAu units wait per
// camera; the oldest goes out unresolved beyond that.
void PodLink::on_video(const pl::RxMsg& m) {
    Session& s = *s_;
    pl::AuView v;
    if (!pl::parse_video_au(m.payload, m.h.payload_len, &v) || v.h.cam > 1) return;
    const unsigned cam = v.h.cam;
    bool mid_ok = false;
    mid_lookup(static_cast<int>(cam), v.h.frame_id, &mid_ok, nullptr);
    const bool meta_in_flight = s.last_meta_rx[cam] != 0 && m.t_rx_ns - s.last_meta_rx[cam] < 500 * kMs &&
                                static_cast<int32_t>(v.h.frame_id - s.last_meta_id[cam]) > 0;
    if (s.pend[cam].empty() && (mid_ok || !meta_in_flight)) { process_video(m); return; }
    Session::PendingAu p;
    p.m = m;
    p.payload.assign(m.payload, m.payload + m.h.payload_len);
    p.m.payload = p.payload.data();
    p.deadline = m.t_rx_ns + kMetaWaitNs;
    s.pend[cam].push_back(std::move(p));
    s.au_held++;
    release_pending(static_cast<int>(cam), m.t_rx_ns);
}

// Release the held units of `cam` in order: the front one goes when its metadata is here, the wait is over, or the queue is full.
void PodLink::release_pending(int cam, int64_t now) {
    Session& s = *s_;
    auto& q = s.pend[cam & 1];
    while (!q.empty()) {
        Session::PendingAu& p = q.front();
        pl::AuView v;
        bool mid_ok = false;
        if (pl::parse_video_au(p.m.payload, p.m.h.payload_len, &v)) mid_lookup(cam, v.h.frame_id, &mid_ok, nullptr);
        const bool expired = now >= p.deadline || q.size() >= kMaxPendingAu;
        if (!mid_ok && !expired) break;
        if (!mid_ok) s.au_released_unresolved++;
        process_video(p.m);
        q.pop_front();
    }
}

void PodLink::process_video(const pl::RxMsg& m) {
    Session& s = *s_;
    pl::AuView v;
    if (!pl::parse_video_au(m.payload, m.h.payload_len, &v) || v.h.cam > 1) return;
    const unsigned cam = v.h.cam;
    const uint32_t lost = s.au_gap[cam].observe(v.h.au_seq);
    Times tm = make_times(m.t_rx_ns, m.t_rx_boot_ns, m.t_rx_end_ns);
    bool mid_ok = false, exp_ok = false;
    const int64_t mid_pod = no_mid_ ? 0 : mid_lookup(static_cast<int>(cam), v.h.frame_id, &mid_ok, &exp_ok);
    AuInfo a;
    a.slot = static_cast<uint8_t>(slot_);
    a.side = snap_side();
    a.cam = static_cast<uint8_t>(cam);
    a.codec = v.h.codec;
    a.flags = v.h.flags;
    a.width = v.h.width;
    a.height = v.h.height;
    a.frame_id = v.h.frame_id;
    a.au_seq = v.h.au_seq;
    a.seq = m.h.seq;
    a.len = static_cast<uint32_t>(v.len);
    a.sof_pod = v.h.t_sof_ns;
    a.enc_pod = v.h.t_enc_ns;
    a.tx_pod = m.h.t_tx_ns;
    // sof, enc, tx, [mid]: all convert with a valid bound or none does (Times::convert_all)
    int64_t pod_st[4], boot_st[4];
    size_t nst = 0;
    pod_st[nst++] = u2i(v.h.t_sof_ns); pod_st[nst++] = u2i(v.h.t_enc_ns); pod_st[nst++] = u2i(m.h.t_tx_ns);
    if (mid_ok) pod_st[nst++] = mid_pod;
    a.converted = tm.convert_all(pod_st, nst, boot_st);
    a.rx_ns = tm.rx_boot_ns();   // UINT64_MAX (invalid) when the BOOTTIME map does not reach the receive time, not 0
    a.sync_state = tm.state();
    a.mid_valid = a.converted && mid_ok;
    if (a.converted) {
        a.sof_ns = static_cast<uint64_t>(std::max<int64_t>(0, boot_st[0]));
        a.enc_ns = static_cast<uint64_t>(std::max<int64_t>(0, boot_st[1]));
        a.tx_ns = static_cast<uint64_t>(std::max<int64_t>(0, boot_st[2]));
        if (mid_ok) a.mid_ns = static_cast<uint64_t>(std::max<int64_t>(0, boot_st[3]));
    }
    a.bound = tm.bound();   // after the conversions: the maximum over the stamps converted
    a.stamp_bound = 0;
    // sof as the frame; the video unit's frame id is carried by the encoder, which 5.6 step 2 has not verified on this hardware
    a.time_flags = static_cast<uint16_t>(tm.flags | TF_SOF_UNCAL | TF_VIDEO_FRAME_ID_UNVERIFIED |
                                         (mid_ok ? (TF_ROW_TIMING_UNCAL | (exp_ok ? 0 : TF_EXPOSURE_UNCERTAIN)) : 0));
    const char side = a.side == 1 ? 'l' : a.side == 2 ? 'r' : 'u';
    const bool rear = cam < s.pod.n_sensors && s.pod.sensors[cam].position == 1;
    a.name[0] = side;
    a.name[1] = rear ? 'r' : 'f';
    a.name[2] = 0;
    // the writer queue: a unit that does not fit is dropped and the camera waits for the next keyframe
    const bool key = (v.h.flags & PL_AU_KEY) && (v.h.flags & PL_AU_PARAMS);
    if (key) s.skip_to_key[cam] = false;
    bool queued = false;
    bool dropped = false;
    if (!s.skip_to_key[cam]) {
        const Recorder::Submit r = rec_.submit(slot_, a, v.data, v.len);
        queued = r == Recorder::Submit::Queued;
        if (r == Recorder::Submit::Full) {     // (no grant yet / no target: queued all the same; the writer holds the units from the last keyframe)
            dropped = true;
            s.skip_to_key[cam] = true;
            rec_.request_key(slot_, static_cast<int>(cam), true);
        }
    } else {
        dropped = true;
    }
    if (dropped) s.writer_dropped++;
    int64_t t_pub = boot_.now_ns();
    if (!queued) t_pub = pub_.encode_idx(scratch_, a, false, -1, 0, 0);
    note(S_VIDEO0 + static_cast<int>(cam), m.t_rx_ns, lost, a.converted, tm, u2i(m.h.t_tx_ns), t_pub, mid_ok ? mid_pod : u2i(v.h.t_sof_ns),
         u2i(v.h.t_sof_ns), v.h.au_seq);
}

void PodLink::on_message(const pl::RxMsg& m) {
    Session& s = *s_;
    sample_map();   // a reading of the link-clock -> BOOTTIME pair at least once per millisecond, also while draining a burst
    const uint16_t type = m.h.msg_type;
    if (m.ep == pl::Ep::RtIn) {
        s.last_rt_in = std::max(s.last_rt_in, m.t_rx_ns);   // a backlog after our own stall is older than the clock the ladder moved on
        s.last_rt_in_boot = m.t_rx_boot_ns;
        if (s.recovery != REC_NONE && m.t_rx_ns - s.recovery_set > kLadderHoldNs) set_recovery(REC_NONE, m.t_rx_ns);
        s.step1 = s.step2 = false;
        s.rt_gap.observe(m.h.seq);
    }
    // every message of the bulk endpoint takes a number of one sequence (video, pictures, log): all are counted here, so only a
    // message that did not arrive reads as lost
    if (m.ep == pl::Ep::BulkIn) s.bulk_gap.observe(m.h.seq);
    if (type == PL_MSG_HELLO) { on_hello(m); return; }
    if (type == PL_MSG_EVENT) on_event(m);   // also before HELLO: a pod announces a new session before it answers
    if (!s.have_pod) return;
    // one-packet messages are up samples; the estimator checks each against the bound in force and discards itself if a
    // sample contradicts it, so the conversion below (made after the feed) is then unconverted
    if (m.ep == pl::Ep::RtIn && type != PL_MSG_SYNC_RSP) {
        s.sync.on_one_way(m.wire_len, m.t_rx_ns, m.h.t_tx_ns);
        after_sync_feed(m.t_rx_ns);
    }
    switch (type) {
        case PL_MSG_SYNC_RSP: on_sync_rsp(m); break;
        case PL_MSG_FRAME_META: on_frame_meta(m); break;
        case PL_MSG_DET: on_list(m, false); break;
        case PL_MSG_LANE: on_list(m, true); break;
        case PL_MSG_IMU: on_imu(m); break;
        case PL_MSG_HEALTH: on_health(m); break;
        case PL_MSG_CONFIG_STATE: on_config_state(m); break;
        case PL_MSG_VIDEO_AU: on_video(m); break;
        case PL_MSG_GREY_PIC: on_grey_pic(m); break;
        case PL_MSG_OUTLINE_STATUS: on_outline(m, false); break;
        case PL_MSG_OUTLINE: on_outline(m, true); break;
        case PL_MSG_LOG: {
            pl::LogView lv;
            if (pl::parse_log(m.payload, m.h.payload_len, &lv)) LOGD("podlinkd[%d] pod log: %.*s", slot_, static_cast<int>(lv.text_len), lv.text);
            break;
        }
        default: break;   // ACK, EVENT (handled above) and anything unknown: nothing more to do
    }
}

void PodLink::on_event(const pl::RxMsg& m) {
    pl::EventView ev;
    const bool ok = pl::parse_event(m.payload, m.h.payload_len, &ev);
    const uint16_t code = ok ? static_cast<uint16_t>(ev.e.code) : 0;   // unreadable: counted and limited with the unknown codes
    uint64_t skipped = 0;
    if (!pod_events_.take(code, m.t_rx_ns, &skipped)) return;
    const std::string text = ok ? pod_event_text(ev.text, ev.text_len) : "unreadable EVENT message";
    char line[256];
    snprintf(line, sizeof line, "podlinkd[%d]: pod %s event %s (code %u, arg %u): %s%s", slot_, s_->have_pod ? s_->pod.serial : "?",
             pod_event_name(code), static_cast<unsigned>(code), ok ? static_cast<unsigned>(ev.e.arg) : 0u, text.c_str(),
             skipped ? (" [" + std::to_string(skipped) + " earlier of this kind not logged]").c_str() : "");
    if (pod_event_is_warning(code)) LOGW("%s", line);
    else LOG("%s", line);
}

// ---- over-temperature (design 4.4) ----------------------------------------------------------------------------
// A state the pod reported.  Only CONFIG_STATE ends a FAULT: every state change sends one, while a HEALTH queued before the change can
// arrive after it (lower priority) and must not make the comma forget the cause.
void PodLink::overtemp_report(int64_t now, bool from_config_state) {
    Session& s = *s_;
    if (s.pod_state != PL_STATE_ACTIVE + 1) ot_.run_since = 0;
    else if (!ot_.run_since) ot_.run_since = now;
    if (s.pod_state != PL_STATE_FAULT + 1) {
        if (!from_config_state || !ot_.fault) return;
        if (ot_.thermal) LOGW("podlinkd[%d]: pod %s left the over-temperature fault", slot_, s.pod.serial);
        ot_.fault = ot_.thermal = false;
        ot_.cool_since = 0;
        return;
    }
    if (ot_.fault) return;
    ot_.fault = true;
    // over-temperature bit and something could still run without it (else the FAULT is the cameras' or the ISP's: not ours to clear)
    const uint32_t cams = PL_FAULT_CAM0 | PL_FAULT_CAM1;
    ot_.thermal = (s.fault_bits & PL_FAULT_OVERTEMP) && !(s.fault_bits & PL_FAULT_ISP) && (s.fault_bits & cams) != cams;
    if (!ot_.thermal) return;
    ot_.since = now;
    ot_.cool_since = 0;
    LOGW("podlinkd[%d]: pod %s is off with over-temperature (%u clear attempt(s) so far)", slot_, s.pod.serial, ot_.attempts);
    if (ot_.attempts >= kOvertempFailedAttempts) overtemp_overheating("faulted again");
}

void PodLink::overtemp_overheating(const char* why) {
    if (ot_.overheating) return;
    ot_.overheating = true;
    LOGW("podlinkd[%d]: pod %s is overheating: %u attempts to restart it failed (%s)", slot_, s_->pod.serial, ot_.attempts, why);
    usbev().emit(slot_, "overheating", usbev_fmt(",\"on\":1,\"n\":%u", ot_.attempts));
}

// Clears the FAULT once the pod has been cool for kOvertempCoolS, with a growing distance between attempts.  Not while the recovery
// ladder is at work (a silent pod is its business; a restarted podd forgets the FAULT by itself).
void PodLink::overtemp_service(int64_t now) {
    Session& s = *s_;
    const int64_t sec = opt_.test_overtemp_second_ms * kMs;
    if (ot_.attempts && ot_.run_since && now - ot_.run_since >= kOvertempResetS * sec) {
        LOGW("podlinkd[%d]: pod %s ran normally for %d s: over-temperature attempts reset", slot_, s.pod.serial, kOvertempResetS);
        if (ot_.overheating) usbev().emit(slot_, "overheating", ",\"on\":0");
        ot_.attempts = 0;
        ot_.overheating = false;
    }
    if (!ot_.thermal || s.pod_state != PL_STATE_FAULT + 1) return;
    if (ot_.attempts >= kOvertempFailedAttempts && now - ot_.since >= kOvertempVerdictS * sec) overtemp_overheating("still off");
    if (!s.health_valid || now - s.health_rx > kHealthFreshS * kSec) ot_.cool_since = 0;
    const unsigned step = std::min<unsigned>(ot_.attempts, std::size(kOvertempRetryS) - 1);
    if (!s.config_ready || s.recovery != REC_NONE || !ot_.cool_since || now - ot_.cool_since < kOvertempCoolS * sec ||
        now - ot_.since < kOvertempRetryS[step] * sec) return;
    if (!send_command(PL_CMD_CLEAR_FAULTS)) return;   // not sent, so no attempt: again on the next pass
    ot_.attempts++;
    ot_.since = now;
    ot_.cool_since = 0;
    LOGW("podlinkd[%d]: pod %s has cooled (%.1f C): clearing its over-temperature fault (attempt %u)", slot_, s.pod.serial,
         s.health.cpu_temp_c10 / 10.0, ot_.attempts);
    usbev().emit(slot_, "clear_faults", usbev_fmt(",\"n\":%u,\"tempC10\":%d", ot_.attempts, s.health.cpu_temp_c10));
    maybe_send_config(now, true);   // the wanted configuration again: the pod is in STANDBY once it took the command
}

// The pod's fault bits as published.  In state FAULT, bit 6 means "over-temperature caused this FAULT", from its start to its end:
// kept here for a pod that drops the bit once it is cool.  In any other state it is the pod's own "at the limit now".
uint32_t PodLink::shown_faults() const {
    const Session& s = *s_;
    const bool hold = ot_.thermal && s.pod_state == PL_STATE_FAULT + 1;
    return s.fault_bits | (hold ? static_cast<uint32_t>(PL_FAULT_OVERTEMP) : 0u);
}

// ---- small grey pictures (grey.h) ------------------------------------------------------------------------------
void PodLink::grey_request(int64_t now) {
    Session& s = *s_;
    if (!grey_.on()) return;
    if (s.grey_log_next == 0) s.grey_log_next = now + 60 * kSec;
    if (now >= s.grey_log_next) {   // one line a minute, only while requests run; counters since the daemon started
        s.grey_log_next = now + 60 * kSec;
        const grey::Counters& k = grey_.count;
        if (k.requested != s.grey_logged) {
            s.grey_logged = k.requested;
            LOGD("podlinkd[%d]: grey pictures: requested %u delivered %u refused %u (given up %u, not running %u, switched off %u, unsupported %u, not written %u) no time %u",
                 slot_, k.requested.load(), k.delivered.load(), k.refused.load(), k.given_up.load(), k.not_running.load(), k.switched_off.load(),
                 k.unsupported.load(), k.unwritten.load(), k.no_time.load());
        }
    }
    // only a pod that offers it, running, heard from, whose stamps can be converted, and that has not said no
    if (!pl::pod_offers_grey(s.pod) || s.pod_state != PL_STATE_ACTIVE + 1 || s.recovery != REC_NONE ||
        (s.health_valid && s.health.reserved[0] == PL_GREY_HEALTH_OFF) || !s.sync.estimate(now).valid) return;
    for (unsigned cam = 0; cam < s.pod.n_sensors && cam < 2; cam++) {
        uint32_t number = 0;
        if (!grey_.due(cam, now, boot_.now_ns(), &number)) continue;
        const size_t n = pl::build_grey_req(payload_.get(), 2048, static_cast<uint8_t>(cam), number, grey::kValidMs);
        if (n) send_rt(PL_MSG_GREY_REQ, payload_.get(), n);   // not sent: no answer, the learner asks again
    }
}

// One answer to one request of ours, or nothing: whatever does not agree is counted and dropped, and no file comes of it.
void PodLink::on_grey_pic(const pl::RxMsg& m) {
    Session& s = *s_;
    pl::GreyView v;
    uint32_t file_number = 0;
    int64_t sent_boot = 0;
    if (!pl::parse_grey_pic(m.payload, m.h.payload_len, &v) || v.h.cam > 1 || v.h.shrink != PL_GREY_SHRINK || v.h.range > 1 ||
        v.h.status > PL_GREY_UNSUPPORTED || !grey_.answer(v.h.cam, v.h.request, m.t_rx_ns, &file_number, &sent_boot)) {
        grey_.count.refused++;
        return;
    }
    const unsigned cam = v.h.cam;
    if (v.h.status != PL_GREY_PICTURE) {
        grey_.count.refused++;
        if (v.h.status == PL_GREY_GIVEN_UP) grey_.count.given_up++;
        else if (v.h.status == PL_GREY_NOT_RUNNING) grey_.count.not_running++;
        else if (v.h.status == PL_GREY_SWITCHED_OFF) grey_.count.switched_off++;
        else grey_.count.unsupported++;
        grey_.pod_said(v.h.status);
        return;
    }
    // the size is the sensor's, a quarter of each axis: never what the message says (grey.h make_picture)
    Session::GreyWait& w = s.grey_wait[cam];
    grey::Picture pic;
    if (cam >= s.pod.n_sensors || !grey::make_picture(v.h, v.data, v.len, s.pod.sensors[cam].width, s.pod.sensors[cam].height, file_number, &pic)) {
        grey_.count.refused++;
        return;
    }
    if (w.used) grey_.count.no_time++;   // its FRAME_META never came
    w.pic = std::move(pic);
    w.used = true;
    w.t_sof = v.h.t_sof_ns;
    w.sent_boot = sent_boot;
    w.rx = m.t_rx_ns; w.rx_boot = m.t_rx_boot_ns; w.rx_end = m.t_rx_end_ns;
    // the frame's FRAME_META is here already, or is one of the next two: otherwise the picture's frame is unknown
    uint32_t newest = 0;
    bool any = false, known = false;
    for (const auto& e : s.mid[cam]) {
        if (!e.used) continue;
        if (!any || static_cast<int32_t>(e.frame_id - newest) > 0) newest = e.frame_id;
        known = known || e.frame_id == v.h.frame_id;
        any = true;
    }
    const int32_t ahead = static_cast<int32_t>(v.h.frame_id - newest);
    if (known || !any || ahead <= 0 || ahead > 2) grey_date(cam);
}

// Date a checked picture by its frame and hand it on; without a time it is dropped, never given the arrival time.
void PodLink::grey_date(unsigned cam) {
    Session& s = *s_;
    Session::GreyWait& w = s.grey_wait[cam];
    w.used = false;
    // capture time: the mid exposure of that frame, as for its detections; never the arrival time
    const Session::Mid* mid = nullptr;
    for (const auto& e : s.mid[cam])
        if (e.used && e.frame_id == w.pic.frame_id && e.sof_pod == w.t_sof) mid = &e;
    Times tm = make_times(w.rx, w.rx_boot, w.rx_end);
    int64_t pod = mid ? mid->mid_pod : 0, boot = 0;
    if (!mid || !tm.convert_all(&pod, 1, &boot) || tm.bound() == UINT64_MAX || boot <= 0) {
        grey_.count.no_time++;
        return;
    }
    // too old, taken before it was asked for, or "captured" after it arrived (the time map refuses most of those already)
    if (!grey::capture_time_ok(boot, static_cast<int64_t>(tm.bound()), w.rx_boot, w.sent_boot, boot_.now_ns())) {
        grey_.count.refused++;
        return;
    }
    w.pic.t_ns = static_cast<uint64_t>(boot);
    w.pic.uncertainty = grey::uncertainty_01ms(tm.bound(), mid->exposure_ok);
    grey_.submit(cam, &w.pic);
}

// ---- the outline learner on the pod (outline.h) ------------------------------------------------------------------
// Speed and context go out only to a pod that offers the bit, while the switch is on (Exchange::due_* are false when off), with the
// time of the value moved to the pod's clock: pod time now minus the value's age. Without a clock match nothing is sent.
void PodLink::outline_service(int64_t now) {
    Session& s = *s_;
    const int64_t now_boot = boot_.now_ns();
    if (s.outline_log_next == 0) s.outline_log_next = now + 60 * kSec;
    if (now >= s.outline_log_next) {   // one line a minute, only when something was dropped or refused: counts, never a value
        s.outline_log_next = now + 60 * kSec;
        const outline::Counters& k = outline_.count;
        const uint32_t total = k.dropped() + k.bad_input + k.unwritten;
        if (total != s.outline_logged) {
            s.outline_logged = total;
            LOGD("podlinkd[%d]: outline: from the pod refused %u unasked %u too many %u no time %u; input files refused %u; not written %u",
                 slot_, k.refused.load(), k.unasked.load(), k.flood.load(), k.no_time.load(), k.bad_input.load(), k.unwritten.load());
        }
    }
    if (!outline_.on() || !pl::pod_offers_outline(s.pod) || s.recovery != REC_NONE) return;
    const pl::SyncEstimate e = s.sync.estimate(now);
    if (!e.valid) return;
    const int64_t pod_now = now + static_cast<int64_t>(llround(e.offset_at(now)));
    const auto pod_time = [&](uint64_t t_boot) { return pod_now - std::max<int64_t>(0, now_boot - static_cast<int64_t>(t_boot)); };
    outline::Context c;
    if (outline_.due_context(now_boot, &c)) {   // the context before the speed: the pod listens to the speed under a context
        const int64_t t = pod_time(c.t_boot);
        c.msg.t_ns = static_cast<uint64_t>(t);
        const size_t n = t > 0 ? pl::build_outline_context(payload_.get(), 2048, c.msg) : 0;
        if (!n) outline_.count.bad_input++;
        else if (send_rt(PL_MSG_OUTLINE_CONTEXT, payload_.get(), n)) { outline_.context_went(now_boot); outline_.count.sent_context++; }
    }
    outline::Ego g;
    if (outline_.due_ego(now_boot, &g)) {
        const int64_t t = pod_time(g.t_boot);
        g.msg.t_ns = static_cast<uint64_t>(t);
        const size_t n = t > 0 ? pl::build_ego_state(payload_.get(), 2048, g.msg) : 0;
        if (!n) outline_.count.bad_input++;
        else if (send_rt(PL_MSG_EGO_STATE, payload_.get(), n)) outline_.count.sent_ego++;
    }
}

void PodLink::on_outline(const pl::RxMsg& m, bool line) {
    Session& s = *s_;
    const bool offered = pl::pod_offers_outline(s.pod);
    if (line) { outline_.on_line(m.payload, m.h.payload_len, offered, boot_.now_ns()); return; }
    outline_.on_status(m.payload, m.h.payload_len, offered, s.pod.session_id, boot_.now_ns(), [&](int64_t pod, int64_t* boot) {
        Times tm = make_times(m.t_rx_ns, m.t_rx_boot_ns, m.t_rx_end_ns);
        return tm.convert_all(&pod, 1, boot) && tm.bound() != UINT64_MAX;
    });
}

// ---- timers ---------------------------------------------------------------------------------------------------
void PodLink::set_recovery(uint8_t step, int64_t now) {
    static const char* const kStep[] = {"none", "resend", "restart", "usbReset", "waiting"};
    if (step != s_->recovery)
        usbev().emit(slot_, "recovery", usbev_fmt(",\"step\":\"%s\",\"silenceMs\":%lld", step < 5 ? kStep[step] : "?",
                                                static_cast<long long>((now - s_->last_rt_in) / kMs)));
    if (step != REC_NONE) {   // a silent pod: nothing under way or handed over stays
        grey_.drop();
        s_->grey_wait[0].used = s_->grey_wait[1].used = false;
    }
    s_->recovery = step;
    s_->recovery_set = now;
    std::lock_guard<std::mutex> lk(tmu_);
    snap_.recovery = step;
}

bool PodLink::ladder(int64_t now) {
    Session& s = *s_;
    // Silence that builds up while this thread does not run (podlinkd stopped or starved) is not the pod's: what it sent may still be on
    // its way up.  Of each gap at most kOwnStallNs counts: the silence clock moves on by the rest.  A thread that keeps running late still
    // gathers silence (kOwnStallNs per pass), so repeated stalls cannot hide a silent pod for ever.
    const int64_t gap = now - s.ladder_ns;
    s.ladder_ns = now;
    if (gap > kOwnStallNs) {
        s.last_rt_in = std::min(now, s.last_rt_in + gap - kOwnStallNs);
        usbev().emit(slot_, "own_stall", usbev_fmt(",\"gapMs\":%lld", static_cast<long long>(gap / kMs)));
        // A pod that heard nothing from us for that long may have gone to STANDBY: tell it again now instead of after the re-assert
        // rule's 0.5 s of contradiction.  Not while that rule is backing off, after a rejection, or unless it last said STANDBY / ACTIVE.
        if (gap > kOwnStallResendNs && s.have_sent && !s.rejected_valid && !s.reasserts && now - s.config_sent_ns >= 500 * kMs &&
            (s.pod_state == PL_STATE_STANDBY + 1 || s.pod_state == PL_STATE_ACTIVE + 1))
            maybe_send_config(now, true);
    }
    const int64_t silence = now - s.last_rt_in;
    // expected period of RT_IN traffic: the SYNC period (1 s in STANDBY, about 50 ms otherwise)
    const bool standby = !(s.have_effective && s.effective.mode == PL_MODE_ACTIVE);
    const int64_t p3 = 3 * (standby ? kSec : 50 * kMs);
    const int64_t t1 = std::max<int64_t>(kSec, p3);
    const int64_t t2 = std::max<int64_t>({3 * kSec, p3, t1 + kSec});
    const int64_t t3 = std::max<int64_t>({6 * kSec, p3, t2 + 3 * kSec / 2});
    if (silence > t1 && !s.step1) {
        s.step1 = true;
        set_recovery(REC_RESEND, now);
        send_hello();
        maybe_send_config(now, true);
    }
    if (silence > t2 && !s.step2) {
        s.step2 = true;
        set_recovery(REC_RESTART, now);
        send_command(PL_CMD_RESTART_PODD);
    }
    if (silence > t3 && !s.step3) {
        s.step3 = true;
        set_recovery(REC_USB_RESET, now);
#ifdef PL_WITH_LIBUSB
        if (usb_) if (auto* u = dynamic_cast<pl::UsbTransport*>(usb_)) usbev().emit(slot_, "usb_reset", usbev_fmt(",\"ok\":%d", u->reset_device() ? 1 : 0));
#endif
        if (!usb_) tr_->close();
        {
            std::lock_guard<std::mutex> lk(tmu_);
            snap_.connected = false;
        }
        // keep the step visible for one publication, then the thread reports waitingForPod
        const int64_t until = clk_.now_ns() + kLadderHoldNs;
        while (!stop_ && clk_.now_ns() < until) usleep(20000);
        return false;
    }
    return true;
}

uint32_t PodLink::expected_period_ms(int k) const {
    const Session& s = *s_;
    if (!s.have_effective) return 1000;
    const pl_config& c = s.effective;
    const uint32_t frame = c.cam_fps ? 1000 / c.cam_fps : 50;
    switch (stream_kind(k)) {
        case K_META: case K_VIDEO: return frame;
        case K_DET: case K_LANE: return frame * std::max<uint32_t>(1, c.ml_every);
        default: return c.imu_batch_ms;
    }
}

bool PodLink::stream_expected(int k) const {
    const Session& s = *s_;
    if (!s.have_effective || s.effective.mode != PL_MODE_ACTIVE) return false;
    const pl_config& c = s.effective;
    const int cam = stream_cam(k);
    const uint8_t running = pl::cameras_running(c);
    switch (stream_kind(k)) {
        case K_META: return running & (1u << cam);
        case K_DET: return (c.streams & PL_STREAM_DET) && (c.ml_cam_mask & (1u << cam));
        case K_LANE: return (c.streams & PL_STREAM_LANE) && (c.ml_cam_mask & (1u << cam));
        case K_IMU: return c.streams & PL_STREAM_IMU;
        default: return (c.streams & (PL_STREAM_VIDEO0 << cam)) != 0;
    }
}

void PodLink::sample_map() {
    const int64_t n = clk_.now_ns();
    if (n - map_last_ >= kMs) { map_.sample(); map_last_ = n; }   // once per 1 ms tick at the most: RAW, MONO, RAW, REALTIME, RAW (vDSO)
}

void PodLink::service(int64_t now) {
    Session& s = *s_;
    sample_map();
    for (int c = 0; c < 2; c++) if (!s.pend[c].empty()) release_pending(c, now);
    report_imu_flush(s.imu_hold.flush_if_old(now, [this](const pl::RxMsg& hm, uint32_t hl, bool conv, bool held) { return publish_imu(hm, hl, conv, held); }));
    if (!s.have_pod) {
        if (now - s.last_hello_sent >= kSec) send_hello();   // pod HELLO not seen yet
    } else if (!s.incompatible) {
        refresh_settings();
        const bool standby = !(s.have_effective && s.effective.mode == PL_MODE_ACTIVE);
        s.sync.service(now, standby, [&](uint32_t token, int64_t* t1) { return send_sync_req(token, now, t1); });
        after_sync_feed(now);
        maybe_send_config(now, false);
        overtemp_service(now);
        grey_request(now);
        outline_service(now);
        const uint8_t mask = rec_.take_keyframe_mask(slot_);
        if (mask && s.have_effective) send_keyframe_req(mask);
    }
    if (!ladder(now)) return;
    // A change of what the state message reports (link up, pod state / mode, fault bits, config verdict, recovery step) is
    // published at once, once per change, in addition to the regular rhythm: the snapshot is rebuilt now and the publisher is told.
    const uint64_t sig = (static_cast<uint64_t>(s.have_pod) << 63) | (static_cast<uint64_t>(tr_ && tr_->connected()) << 62) |
                         (static_cast<uint64_t>(s.pod_state) << 48) | (static_cast<uint64_t>(s.have_effective ? s.effective.mode + 1 : 0) << 44) |
                         (static_cast<uint64_t>(s.recovery & 0xf) << 40) | (static_cast<uint64_t>(s.cfg_status & 0xff) << 32) | shown_faults();
    // the stale flags (build_snapshot's rule) are part of "what the state message reports": a stream that stops is flagged within its threshold
    // (300 ms or 3 periods), not at the next 0.5 s snapshot
    uint32_t stale_mask = 0;
    for (int k = 0; k < kNumStreams; k++) {
        const int64_t thr = std::max<int64_t>(300 * kMs, 3 * static_cast<int64_t>(expected_period_ms(k)) * kMs);
        const int64_t since = std::max(s.last_msg[k], s.applied_ns);
        if (stream_expected(k) && s.applied_ns != 0 && now - since > thr) stale_mask |= 1u << k;
    }
    const bool changed = sig != s.last_sig || stale_mask != s.last_stale;
    s.last_stale = stale_mask;
    if (changed || now - s.last_snapshot >= kSnapshotEveryNs) {
        s.last_snapshot = now;
        s.last_sig = sig;
        build_snapshot(now);
        if (changed) {
            note_change();
            usbev().emit(slot_, "state", usbev_fmt(",\"up\":%d,\"pod\":%u,\"mode\":%d,\"rec\":%u,\"cfg\":%u,\"fault\":%u,\"stale\":%u",
                                                 (tr_ && tr_->connected()) ? 1 : 0, s.pod_state, s.have_effective ? s.effective.mode : -1, s.recovery,
                                                 s.cfg_status, shown_faults(), stale_mask) + usbev_fmt(",\"ot\":%u", ot_.attempts));
        }
    }
    usb_events(now, stale_mask);
}

// USB activity events (usbev.h): error counts of the four endpoints as events (at most one per endpoint and kind per 200 ms, with the count since the
// last one), and a counters line every kUsbCountersMs: cumulative totals of the endpoints, the recorder queue, the clock estimate.
void PodLink::usb_events(int64_t now, uint32_t stale_mask) {
    Session& s = *s_;
    if (!usbev().enabled() || !tr_ || now < s.usb_chk_next) return;
    s.usb_chk_next = now + 20 * kMs;
    static const char* const kEp[4] = {"rtIn", "rtOut", "bulkIn", "bulkOut"};
    static const char* const kKind[4] = {"xfer_err", "crc_err", "rx_queue_drop", "resync_skip"};
    pl::EpStats st[4];
    for (int e = 0; e < 4; e++) {
        st[e] = tr_->stats(static_cast<pl::Ep>(e));
        const uint64_t tot[4] = {st[e].errors, st[e].bad_frames, st[e].dropped, st[e].skipped_bytes};
        for (int k = 0; k < 4; k++) {
            if (tot[k] <= s.usb_err_rep[e][k] || now < s.usb_err_next[e]) continue;
            usbev().emit(slot_, kKind[k], usbev_fmt(",\"ep\":\"%s\",\"n\":%llu,\"total\":%llu", kEp[e], static_cast<unsigned long long>(tot[k] - s.usb_err_rep[e][k]),
                                                  static_cast<unsigned long long>(tot[k])), true);
            s.usb_err_rep[e][k] = tot[k];
        }
        if (now >= s.usb_err_next[e]) s.usb_err_next[e] = now + 200 * kMs;
    }
    if (s.usb_ctr_next == 0) { s.usb_ctr_next = now + opt_.usb_counters_ms * kMs; s.usb_ctr_prev_t = now; return; }
    if (now < s.usb_ctr_next) return;
    const double dt = std::max(1e-3, static_cast<double>(now - s.usb_ctr_prev_t) / 1e9);
    std::string ep;
    for (int e = 0; e < 4; e++) {
        ep += usbev_fmt("%s\"%s\":[%llu,%llu,%.0f]", e ? "," : "", kEp[e], static_cast<unsigned long long>(st[e].msgs), static_cast<unsigned long long>(st[e].bytes),
                        static_cast<double>(st[e].bytes - s.usb_prev[e].bytes) * 8.0 / 1000.0 / dt);
    }
    const RecStatus r = rec_.status(slot_);
    const pl::SyncEstimate est = s.sync.estimate(now);
    std::string h;
    if (s.health_valid && s.usb_ctr_n++ % 5 == 0) h = usbev_fmt(",\"health\":{\"vq\":%u,\"rtq\":%u,\"vdrop\":[%u,%u],\"imuOver\":%u,\"podCrc\":%u}", s.health.video_queue_peak, s.health.rt_queue_peak,
                                    s.health.video_dropped[0], s.health.video_dropped[1], s.health.imu_overruns, s.health.crc_errors);
    usbev().emit(slot_, "ctr", usbev_fmt(",\"dtMs\":%lld,\"ep\":{%s},\"rec\":[%u,%u,%llu,%llu],\"sync\":[%d,%lld,%u,%u],\"stale\":%u,\"ot\":%u,\"evFail\":%llu,\"evSup\":%llu%s",
                                       static_cast<long long>(dt * 1000.0 + 0.5), ep.c_str(), r.queue_depth, r.queue_peak, static_cast<unsigned long long>(r.dropped),
                                       static_cast<unsigned long long>(r.disk_errors), static_cast<int>(est.state), static_cast<long long>(est.valid ? est.bound_ns : -1),
                                       est.violations, est.steps, stale_mask, ot_.attempts, static_cast<unsigned long long>(usbev().failed()), static_cast<unsigned long long>(usbev().suppressed()),
                                       h.c_str()) + pod_events_.counts_json());
    for (int e = 0; e < 4; e++) s.usb_prev[e] = st[e];
    s.usb_ctr_prev_t = now;
    s.usb_ctr_next = now + opt_.usb_counters_ms * kMs;
}

void PodLink::build_snapshot(int64_t now) {
    Session& s = *s_;
    PodSnapshot p;
    {
        std::lock_guard<std::mutex> lk(tmu_);
        p = snap_;   // identity fields were filled at HELLO
    }
    p.present = true;
    p.connected = s.have_pod && tr_ && tr_->connected();
    p.grey_state = grey_.on() && s.health_valid ? s.health.reserved[0] : 0;
    p.state = s.pod_state;
    p.fault_bits = shown_faults();
    p.applied_seq = s.applied_seq;
    p.config_status = s.cfg_status;
    p.config_bad_offset = s.cfg_bad_offset;
    p.recovery = s.recovery;
    p.link_up_count = link_ups_;
    // CLOCK_BOOTTIME read at the message's arrival (never converted through the map); NO value (UINT64_MAX) only when that clock call failed
    // (counted in rxStampMissing). mapUnconverted stays for readers of the old layout and no longer counts anything.
    p.last_rx_ns = s.last_rt_in_boot >= 0 ? static_cast<uint64_t>(s.last_rt_in_boot) : UINT64_MAX;   // read at arrival: the map plays no part
    {
        int64_t b = 0, e = 0;
        p.e_map_ns = map_.convert(now, &b, &e) ? e : 0;   // 0: no map for this moment (eMapNs' documented "none")
    }
    p.map_jumps = map_.jumps();
    p.map_ambiguous = map_.ambiguous();
    p.map_conflicts = map_.conflicts();
    p.map_unconverted = map_unconverted_;
    p.map_readings_dropped = map_.readings_dropped();
    p.map_convert_refused = map_.convert_refused();
    p.map_arrival_conversions = map_.arrival_used();
    p.rx_stamp_missing = rx_missing_;
    p.health_valid = s.health_valid;
    p.health = s.health;
    p.health_rx_ns = s.health_valid && s.health_rx_boot >= 0 ? static_cast<uint64_t>(s.health_rx_boot) : UINT64_MAX;
    p.sync = s.sync.estimate(now);
    pl::SyncEstimator::BinRecord fresh[kMaxBins];   // bins closed since the last snapshot
    int n_fresh = 0;
    for (;;) {
        pl::SyncEstimator::BinRecord tmp[8];
        const size_t n = s.sync.estimator().drain_bins(tmp, 8);
        if (!n) break;
        for (size_t i = 0; i < n; i++) {
            if (n_fresh == kMaxBins) { for (int k = 1; k < kMaxBins; k++) fresh[k - 1] = fresh[k]; n_fresh--; }
            fresh[n_fresh++] = tmp[i];
        }
    }
    p.n_bins = 0;
    p.asymmetry_ns = snap_asym_;
    p.sync_violations = s.violations;
    for (unsigned c = 0; c < 2; c++)
        p.cam_running[c] = s.have_effective && s.effective.mode == PL_MODE_ACTIVE && (pl::cameras_running(s.effective) & (1u << c));
    const int64_t sec = now / kSec;
    for (int k = 0; k < kNumStreams; k++) {
        StreamSnap& q = p.streams[k];
        q = StreamSnap();
        q.running = stream_expected(k);
        const int64_t thr = std::max<int64_t>(300 * kMs, 3 * static_cast<int64_t>(expected_period_ms(k)) * kMs);
        const int64_t since = std::max(s.last_msg[k], s.applied_ns);
        q.stale = q.running && s.applied_ns != 0 && now - since > thr;
        for (const auto& b : s.buckets[k]) if (b.sec > sec - 10 && b.sec <= sec) { q.count += b.count; q.lost += b.lost; }
        q.total_count = s.tot_count[k];
        q.total_lost = s.tot_lost[k];
        const double span = std::min<double>(10.0, std::max(1.0, static_cast<double>(now - s.t_hello) / 1e9));
        q.hz = static_cast<float>(q.count / span);
        const pl::StreamSummary sm = s.stats[k].summarize(now);
        q.total[0] = static_cast<int64_t>(sm.total.p50); q.total[1] = static_cast<int64_t>(sm.total.p95);
        q.total[2] = static_cast<int64_t>(sm.total.p99); q.total[3] = static_cast<int64_t>(sm.total.max);
        q.link[0] = static_cast<int64_t>(sm.link.p50); q.link[1] = static_cast<int64_t>(sm.link.p95);
        q.link[2] = static_cast<int64_t>(sm.link.p99); q.link[3] = static_cast<int64_t>(sm.link.max);
        q.total_valid = sm.total.count > 0;
        q.link_valid = sm.link.count > 0;
        q.sof_std = static_cast<float>(sm.period_dev.stddev); q.sof_max = static_cast<float>(sm.period_dev.max_abs);
        q.rx_std = static_cast<float>(sm.arrival_dev.stddev); q.rx_max = static_cast<float>(sm.arrival_dev.max_abs);
    }
    // loss marks
    p.rt_seq_gaps = s.rt_gap.lost();
    p.bulk_seq_gaps = s.bulk_gap.lost();
    p.frame_id_gaps = s.frame_gap[0].lost() + s.frame_gap[1].lost();
    p.missing_det = s.cov[0][0].missing() + s.cov[1][0].missing();
    p.missing_lane = s.cov[0][1].missing() + s.cov[1][1].missing();
    p.au_seq_gaps = s.au_gap[0].lost() + s.au_gap[1].lost();
    p.batch_seq_gaps = s.batch_gap.lost();
    p.tick_discont = s.tick_cont.discontinuities();
    const pl::EpStats rt = tr_->stats(pl::Ep::RtIn), bk = tr_->stats(pl::Ep::BulkIn);
    p.crc_errors = rt.bad_frames + bk.bad_frames;
    if (bk.skipped_bytes > s.last_skipped) { s.resyncs++; s.last_skipped = bk.skipped_bytes; }
    p.resyncs = s.resyncs;
    p.video_before_key = rec_.before_keyframe(slot_);
    p.writer_dropped = s.writer_dropped;
    p.rec = rec_.status(slot_);
    p.proto_mismatch = s.incompatible;
    p.daemon_proto = PL_PROTO_VERSION;
    p.have_effective = s.have_effective;
    p.effective = s.effective;
    std::lock_guard<std::mutex> lk(tmu_);
    PodSnapshot old = snap_;   // bins not yet taken by the publisher stay in front of the fresh ones
    snap_ = p;
    for (int i = 0; i < old.n_bins; i++) snap_.bins[snap_.n_bins++] = old.bins[i];
    for (int i = 0; i < n_fresh; i++) {
        if (snap_.n_bins == kMaxBins) { for (int k = 1; k < kMaxBins; k++) snap_.bins[k - 1] = snap_.bins[k]; snap_.n_bins--; }
        snap_.bins[snap_.n_bins++] = fresh[i];
    }
}

}  // namespace podlinkd
