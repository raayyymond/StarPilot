#include "link.h"

#include <math.h>
#include <unistd.h>

#include <algorithm>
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
#include "prefs.h"

namespace podlinkd {
namespace {

constexpr int64_t kMs = 1000000, kSec = 1000000000;
constexpr size_t kMaxImuRecs = 2048;
constexpr int64_t kSnapshotEveryNs = 500 * kMs;
constexpr int64_t kLadderHoldNs = 700 * kMs;     // a ladder step stays visible for at least one 2 Hz publication
constexpr int kBuckets = 12;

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

}  // namespace

// ---- session state: everything that belongs to one connection --------------------------------------------------
struct PodLink::Session {
    struct Bucket { int64_t sec = -1; uint32_t count = 0, lost = 0; };
    struct Mid { uint32_t frame_id = 0; int64_t mid_pod = 0; bool used = false; };

    Session() : rt_gap(true), bulk_gap(true), batch_gap(true) {
        for (int i = 0; i < 2; i++) { frame_gap[i] = pl::GapCounter(true); au_gap[i] = pl::GapCounter(true); }
    }
    // identity
    pl::HelloInfo pod;
    bool have_pod = false, incompatible = false;
    pl::Caps caps;
    int64_t t_connect = 0, t_hello = 0, last_rt_in = 0, last_hello_sent = 0;
    // time
    pl::SyncEstimator est;
    pl::SyncSchedule sched{0x2545F4914F6CDD1Dull};
    pl::ImuClock imu_clock;
    pl::TickContinuity tick_cont;
    int64_t next_sync = 0, burst_until = 0;
    uint32_t sync_token = 0;
    uint32_t violations = 0;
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
    // configuration
    pl::Caps cfg_caps;
    uint64_t settings_ver = ~0ull;
    Settings settings;
    bool config_ready = false, have_sent = false, rejected_valid = false, standby_sent = false;
    pl_config last_sent{}, rejected{}, effective{};
    bool have_effective = false;
    int64_t config_sent_ns = 0;
    unsigned config_retries = 0;
    uint32_t applied_seq = 0;
    uint16_t cfg_status = 0, cfg_bad_offset = 0;
    uint8_t pod_state = 0;          // pl_state + 1; 0 = unknown
    uint32_t fault_bits = 0;
    bool health_valid = false;
    pl_health health{};
    int64_t health_rx = 0, applied_ns = 0;
    // recovery ladder
    bool step1 = false, step2 = false, step3 = false;
    uint8_t recovery = REC_NONE;
    int64_t recovery_set = 0, last_snapshot = 0;
    int64_t last_kf_sent = 0;
};

PodLink::PodLink(int slot, const Options& opt, SettingsHub& hub, Publisher& pub, Recorder& rec)
    : slot_(slot), opt_(opt), hub_(hub), pub_(pub), rec_(rec), rxbuf_(new uint8_t[PL_MAX_MSG_BULK_IN + 4096]),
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
    while (!stop_) {
        std::unique_ptr<pl::Transport> t = open_transport();
        if (!t) {
            if (down_since_ == 0) down_since_ = clk_.now_ns();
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
        const bool ok = run_session(*t);
        rec_.pod_gone(slot_);
        tr_ = nullptr;
        usb_ = nullptr;
        t.reset();
        down_since_ = clk_.now_ns();
        disconnected_snapshot();
        if (stop_) break;
        // back-off before the next open: after a ladder exhaustion 1 s, doubling to 10 s while opening keeps failing
        const int64_t wait_ms = ok ? 200 : backoff_ms_;
        if (!ok) backoff_ms_ = std::min<int64_t>(backoff_ms_ * 2, 10000);
        const int64_t until = clk_.now_ns() + wait_ms * kMs;
        while (!stop_ && clk_.now_ns() < until) usleep(20000);
    }
}

void PodLink::disconnected_snapshot() {
    std::lock_guard<std::mutex> lk(tmu_);
    snap_.connected = false;
    snap_.recovery = REC_WAITING;
    for (auto& s : snap_.streams) s.running = false;
    for (auto& c : snap_.cam_running) c = false;
}

// ---- one session ----------------------------------------------------------------------------------------------
bool PodLink::run_session(pl::Transport& t) {
    (void)t;
    s_.reset(new Session());
    Session& s = *s_;
    const int64_t now = clk_.now_ns();
    s.t_connect = s.last_rt_in = now;
    s.settings_ver = ~0ull;
    s.est.set_asymmetry_ns(0);
    down_since_ = 0;
    rt_seq_.reset();
    memset(sync_tok_, 0, sizeof sync_tok_);
    {
        std::lock_guard<std::mutex> lk(tmu_);
        const PodSnapshot keep_counts = snap_;
        snap_ = PodSnapshot();
        snap_.present = true;
        snap_.link_up_count = link_ups_;
        snap_.recovery = REC_NONE;
        snap_.sync_violations = 0;
        snap_.session_id = 0;
        if (!serial_.empty()) strncpy(snap_.serial, serial_.c_str(), sizeof snap_.serial - 1);
        (void)keep_counts;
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

void PodLink::send_sync(int64_t now) {
    Session& s = *s_;
    const uint32_t token = ++s.sync_token;
    // t1 is the stamp the transport puts in the header of this very request (returned by send); matching is by token
    const size_t n = pl::build_sync_req(payload_.get(), 2048, token, static_cast<uint64_t>(now));
    const size_t len = n ? pl::frame_encode(txbuf_.get(), 2048, PL_MSG_SYNC_REQ, rt_seq_.take(), payload_.get(), n) : 0;
    if (!len) return;
    int64_t t1 = 0;
    if (tr_->send(pl::Ep::RtOut, txbuf_.get(), len, 20, &t1) > 0) {
        sync_t1_[token & 7] = t1;
        sync_tok_[token & 7] = token;
    }
    s.next_sync = now + s.sched.next_interval_ns(now < s.burst_until ? pl::SyncSchedule::Burst
                                                  : (s.have_effective && s.effective.mode == PL_MODE_ACTIVE ? pl::SyncSchedule::Normal
                                                                                                            : pl::SyncSchedule::Standby));
}

void PodLink::send_command(uint8_t cmd) {
    const size_t n = pl::build_command(payload_.get(), 2048, cmd, 0);
    if (n) send_rt(PL_MSG_COMMAND, payload_.get(), n);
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
    s.est.set_asymmetry_ns(snap_asym_);
    std::lock_guard<std::mutex> lk(tmu_);
    snap_.listed = pref != nullptr;
    snap_.side = side_;
    snap_.calibration = pref && !pref->calibration.empty() && access((opt_.calibration_dir + "/" + pref->calibration).c_str(), R_OK) == 0;
}

void PodLink::maybe_send_config(int64_t now, bool force) {
    Session& s = *s_;
    if (!s.have_pod || s.incompatible) return;
    if (!s.config_ready) {
        const pl::SyncEstimate e = s.est.estimate(now);
        if (e.state == pl::SyncState::Locked || now - s.t_hello >= 2 * kSec) s.config_ready = true;
        else return;
    }
    refresh_settings();
    const PodPref* pref = s.settings.prefs.find(s.pod.serial);
    PodConfig pc = compute_config(s.settings, pref, s.caps);
    pc.cfg.struct_version = 1;
    const bool differs = !s.have_sent || !same_config(pc.cfg, s.last_sent);
    const bool unacked = s.have_sent && s.applied_seq != s.last_sent.config_seq;
    bool need = force || (differs && !(s.rejected_valid && same_config(pc.cfg, s.rejected)));
    if (!need && unacked && !s.rejected_valid && now - s.config_sent_ns > kSec && s.config_retries < 3) {
        need = true;   // no CONFIG_STATE within 1 s: send it again (a fresh sequence number)
        s.config_retries++;
    }
    if (!need) return;
    if (force) s.rejected_valid = false;
    const uint32_t boot_ms = static_cast<uint32_t>(now / kMs);
    pc.cfg.config_seq = std::max<uint32_t>(last_cfg_seq_ + 1, boot_ms);
    last_cfg_seq_ = pc.cfg.config_seq;
    const size_t n = pl::build_config_set(payload_.get(), 2048, pc.cfg);
    if (!n || !send_rt(PL_MSG_CONFIG_SET, payload_.get(), n)) return;
    if (differs || force) s.config_retries = 0;
    s.last_sent = pc.cfg;
    s.have_sent = true;
    s.config_sent_ns = now;
    // the sync schedule follows the mode: burst on every change into ACTIVE keeps the estimator fed
    if (pc.cfg.mode == PL_MODE_ACTIVE) s.burst_until = std::max(s.burst_until, now + 500 * kMs);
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
void PodLink::new_pod_session(const pl::HelloInfo& h, int64_t now) {
    Session& s = *s_;
    s.pod = h;
    s.have_pod = true;
    s.t_hello = now;
    s.est.reset();
    s.imu_clock.reset();
    s.tick_cont.reset();
    s.rt_gap.reset(); s.bulk_gap.reset(); s.batch_gap.reset();
    for (int i = 0; i < 2; i++) {
        s.frame_gap[i].reset(); s.au_gap[i].reset();
        s.skip_to_key[i] = false;
        s.mid_head[i] = 0;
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
    s.applied_seq = 0;
    s.cfg_status = s.cfg_bad_offset = 0;
    s.pod_state = 0;
    s.fault_bits = 0;
    s.health_valid = false;
    s.settings_ver = ~0ull;
    s.caps = pl::Caps();
    if (h.has_features) s.caps.features = h.features;
    s.caps.num_cams = static_cast<uint8_t>(h.n_sensors ? h.n_sensors : 2);
    s.burst_until = now + 2 * kSec;
    s.next_sync = now;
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
        new_pod_session(h, m.t_rx_ns);
        s.rt_gap.observe(m.h.seq);   // adopt the sequence of this first message
        backoff_ms_ = 1000;
    }
    // the pod announces itself again (its own restart or a retry): answer so it learns our session
    if (!fresh || m.t_rx_ns - s.last_hello_sent > 200 * kMs) send_hello();
}

Times PodLink::make_times(int64_t t_rx, bool step) {
    Times tm;
    tm.est = s_->est.estimate(t_rx);
    tm.ok = tm.est.valid && !step;
    return tm;
}

void PodLink::clock_violation(int64_t now) {
    Session& s = *s_;
    s.violations++;
    s.est.reset();
    s.imu_clock.reset();
    s.burst_until = now + 2 * kSec;
    s.next_sync = now;
    {
        std::lock_guard<std::mutex> lk(tmu_);
        snap_.sync_violations = s.violations;
    }
}

void PodLink::on_sync_rsp(const pl::RxMsg& m) {
    Session& s = *s_;
    pl_sync_rsp r;
    if (!pl::parse_sync_rsp(m.payload, m.h.payload_len, &r)) return;
    const unsigned k = r.token & 7;
    if (sync_tok_[k] != r.token) return;   // not a request we still remember
    const int64_t t1 = sync_t1_[k], t2 = u2i(r.t2_ns), t3 = u2i(m.h.t_tx_ns), t4 = m.t_rx_ns;
    sync_tok_[k] = 0;
    const pl::SyncEstimate e = s.est.estimate(t4);
    if (e.valid) {
        const int64_t margin = 200000 + 2 * std::llabs(snap_asym_);
        const double theta1 = e.offset_at(t1), theta4 = e.offset_at(t4);
        const bool down_bad = static_cast<double>(t2 - t1) < theta1 - static_cast<double>(e.bound_ns + margin);
        const bool up_bad = static_cast<double>(t3 - t4) > theta4 + static_cast<double>(e.bound_ns + margin);
        if (down_bad || up_bad) { clock_violation(t4); return; }
    }
    s.est.add_sync(t1, t2, t3, t4);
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
                   int64_t sof_pod) {
    count_only(k, t_rx, lost);
    if (lost) {
        Session& s = *s_;
        s.stats[k].add_lost(lost);
    }
    if (conv && tm.ok) s_->stats[k].record(t_rx, t_rx - tm.to_comma(tx_pod), t_pub - tm.to_comma(ref_pod), tm.to_comma(sof_pod));
}

int64_t PodLink::mid_lookup(int cam, uint32_t frame_id, bool* ok) const {
    const Session& s = *s_;
    for (const auto& m : s.mid[cam & 1]) {
        if (m.used && m.frame_id == frame_id) { *ok = true; return m.mid_pod; }
    }
    *ok = false;
    return 0;
}

void PodLink::on_frame_meta(const pl::RxMsg& m, bool step) {
    Session& s = *s_;
    pl_frame_meta fm;
    if (!pl::parse_frame_meta(m.payload, m.h.payload_len, &fm) || fm.cam > 1) return;
    const Times tm = make_times(m.t_rx_ns, step);
    const uint32_t lost = s.frame_gap[fm.cam].observe(fm.frame_id);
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
        e.frame_id = fm.frame_id; e.mid_pod = mid_pod; e.used = true;
    }
    // ML coverage: which model results this frame should produce
    const bool streams_det = s.have_effective && (s.effective.streams & PL_STREAM_DET) && s.effective.mode == PL_MODE_ACTIVE;
    const bool streams_lane = s.have_effective && (s.effective.streams & PL_STREAM_LANE) && s.effective.mode == PL_MODE_ACTIVE;
    const bool cam_on = s.have_effective && (s.effective.ml_cam_mask & (1u << fm.cam));
    const unsigned every = s.have_effective && s.effective.ml_every ? s.effective.ml_every : 1;
    const bool due = cam_on && (fm.frame_id % every) == 0;
    s.cov[fm.cam][0].on_meta(fm.frame_id, streams_det && due);
    s.cov[fm.cam][1].on_meta(fm.frame_id, streams_lane && due);
    const int64_t t_pub = pub_.frame(scratch_, slot_, snap_side(), fm, m.h.seq, m.h.t_tx_ns, m.t_rx_ns, tm, have_mid ? mid_pod : 0);
    note(S_META0 + fm.cam, m.t_rx_ns, lost, true, tm, u2i(m.h.t_tx_ns), t_pub, have_mid ? mid_pod : u2i(fm.t_sof_ns), u2i(fm.t_sof_ns));
}

void PodLink::on_list(const pl::RxMsg& m, bool lane, bool step) {
    Session& s = *s_;
    pl::ListView v;
    const bool ok = lane ? pl::parse_list_hdr(m.payload, m.h.payload_len, &v) : pl::parse_det(m.payload, m.h.payload_len, &v);
    if (!ok || v.h.cam > 1) return;
    const Times tm = make_times(m.t_rx_ns, step);
    pl::MlCoverage& cov = s.cov[v.h.cam][lane ? 1 : 0];
    const uint64_t before = cov.missing();
    cov.on_result(v.h.frame_id);
    const uint32_t lost = static_cast<uint32_t>(cov.missing() - before);
    bool mid_ok = false;
    const int64_t mid_pod = mid_lookup(v.h.cam, v.h.frame_id, &mid_ok);
    int64_t t_pub;
    if (lane) t_pub = pub_.lanes(scratch_, slot_, snap_side(), v, m.h.seq, m.h.t_tx_ns, m.t_rx_ns, tm, mid_pod, mid_ok);
    else t_pub = pub_.detections(scratch_, slot_, snap_side(), v, m.h.seq, m.h.t_tx_ns, m.t_rx_ns, tm, mid_pod, mid_ok);
    note((lane ? S_LANE0 : S_DET0) + v.h.cam, m.t_rx_ns, lost, true, tm, u2i(m.h.t_tx_ns), t_pub, mid_ok ? mid_pod : u2i(v.h.t_sof_ns),
         u2i(v.h.t_sof_ns));
}

void PodLink::on_imu(const pl::RxMsg& m, bool step) {
    Session& s = *s_;
    pl::ImuView v;
    if (!pl::parse_imu(m.payload, m.h.payload_len, &v)) return;
    const Times tm = make_times(m.t_rx_ns, step);
    const uint32_t lost = s.batch_gap.observe(v.h.batch_seq);
    if (v.h.tick_period_ps) {
        const unsigned odr = s.have_effective && s.effective.imu_odr_hz ? s.effective.imu_odr_hz : 240;
        s.tick_cont.set_step(1e12 / static_cast<double>(odr) / static_cast<double>(v.h.tick_period_ps));
        s.imu_clock.observe_batch(v.h.tick_int, u2i(v.h.t_int_ns), v.h.tick_period_ps);
    }
    for (unsigned i = 0; i < v.h.count; i++) s.tick_cont.observe(pl::imu_at(v, i).tick);
    const bool times = tm.ok && s.imu_clock.valid() && v.h.count <= kMaxImuRecs;
    if (times) for (unsigned i = 0; i < v.h.count; i++) imu_ns_[i] = s.imu_clock.sample_pod_time(pl::imu_at(v, i).tick, v.h.group_delay_us);
    const int64_t t_pub = pub_.imu(scratch_, slot_, snap_side(), v, m.h.seq, m.h.t_tx_ns, m.t_rx_ns, tm, times ? imu_ns_.get() : nullptr);
    const int64_t ref = times && v.h.count ? imu_ns_[v.h.count - 1] : u2i(v.h.t_int_ns);
    note(S_IMU, m.t_rx_ns, lost, times, tm, u2i(m.h.t_tx_ns), t_pub, ref, u2i(v.h.t_int_ns));
}

void PodLink::on_health(const pl::RxMsg& m) {
    Session& s = *s_;
    pl_health h;
    if (!pl::parse_health(m.payload, m.h.payload_len, &h)) return;
    s.health = h;
    s.health_valid = true;
    s.health_rx = m.t_rx_ns;
    if (h.state <= PL_STATE_UPDATE) s.pod_state = static_cast<uint8_t>(h.state + 1);
    s.fault_bits = h.fault_bits;
}

void PodLink::on_config_state(const pl::RxMsg& m) {
    Session& s = *s_;
    pl_config_state cs;
    if (!pl::parse_config_state(m.payload, m.h.payload_len, &cs)) return;
    s.cfg_status = cs.status;
    s.cfg_bad_offset = cs.bad_offset;
    s.applied_seq = cs.applied_seq;
    s.fault_bits = cs.fault_bits;
    if (cs.state <= PL_STATE_UPDATE) s.pod_state = static_cast<uint8_t>(cs.state + 1);
    if (cs.status != PL_ST_OK) {
        // rejected: keep what the pod runs, do not send the same thing again (until the settings or the link change)
        if (s.have_sent) { s.rejected = s.last_sent; s.rejected_valid = true; }
        LOGW("podlinkd[%d]: pod %s rejected CONFIG_SET: status %u at offset %u", slot_, s.pod.serial, cs.status, cs.bad_offset);
        return;
    }
    s.rejected_valid = false;
    s.effective = cs.effective;
    s.have_effective = true;
    s.applied_ns = m.t_rx_ns;
    // nominal periods for the jitter statistics
    const int64_t frame_ns = cs.effective.cam_fps ? kSec / cs.effective.cam_fps : 0;
    for (int c = 0; c < 2; c++) {
        s.stats[S_META0 + c].set_nominal_period(frame_ns);
        s.stats[S_VIDEO0 + c].set_nominal_period(frame_ns);
        s.stats[S_DET0 + c].set_nominal_period(frame_ns * std::max<int>(1, cs.effective.ml_every));
        s.stats[S_LANE0 + c].set_nominal_period(frame_ns * std::max<int>(1, cs.effective.ml_every));
    }
    s.stats[S_IMU].set_nominal_period(static_cast<int64_t>(cs.effective.imu_batch_ms) * kMs);
}

void PodLink::on_video(const pl::RxMsg& m, bool step) {
    Session& s = *s_;
    pl::AuView v;
    if (!pl::parse_video_au(m.payload, m.h.payload_len, &v) || v.h.cam > 1) return;
    const unsigned cam = v.h.cam;
    s.bulk_gap.observe(m.h.seq);
    const uint32_t lost = s.au_gap[cam].observe(v.h.au_seq);
    const Times tm = make_times(m.t_rx_ns, step);
    bool mid_ok = false;
    const int64_t mid_pod = mid_lookup(static_cast<int>(cam), v.h.frame_id, &mid_ok);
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
    a.rx_ns = static_cast<uint64_t>(m.t_rx_ns);
    a.converted = tm.ok;
    a.sync_state = tm.state();
    a.bound = tm.bound();
    a.mid_valid = tm.ok && mid_ok;
    if (tm.ok) {
        a.sof_ns = static_cast<uint64_t>(std::max<int64_t>(0, tm.to_comma(u2i(v.h.t_sof_ns))));
        a.enc_ns = static_cast<uint64_t>(std::max<int64_t>(0, tm.to_comma(u2i(v.h.t_enc_ns))));
        a.tx_ns = static_cast<uint64_t>(std::max<int64_t>(0, tm.to_comma(u2i(m.h.t_tx_ns))));
        if (mid_ok) a.mid_ns = static_cast<uint64_t>(std::max<int64_t>(0, tm.to_comma(mid_pod)));
    }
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
        if (r == Recorder::Submit::Full) {
            dropped = true;
            s.skip_to_key[cam] = true;
            rec_.request_key(slot_, static_cast<int>(cam), true);
        }
    } else {
        dropped = true;
    }
    if (dropped) s.writer_dropped++;
    int64_t t_pub = clk_.now_ns();
    if (!queued) t_pub = pub_.encode_idx(scratch_, a, false, -1, 0, 0);
    note(S_VIDEO0 + static_cast<int>(cam), m.t_rx_ns, lost, true, tm, u2i(m.h.t_tx_ns), t_pub, mid_ok ? mid_pod : u2i(v.h.t_sof_ns),
         u2i(v.h.t_sof_ns));
}

void PodLink::on_message(const pl::RxMsg& m) {
    Session& s = *s_;
    const uint16_t type = m.h.msg_type;
    if (m.ep == pl::Ep::RtIn) {
        s.last_rt_in = m.t_rx_ns;
        if (s.recovery != REC_NONE && m.t_rx_ns - s.recovery_set > kLadderHoldNs) set_recovery(REC_NONE, m.t_rx_ns);
        s.step1 = s.step2 = false;
        s.rt_gap.observe(m.h.seq);
    }
    if (type == PL_MSG_HELLO) { on_hello(m); return; }
    if (!s.have_pod) return;
    // consistency of the one-packet up-samples with the estimate in force: a stamp later than the largest possible
    // offset means the pod clock stepped (or the estimate is broken): do not convert this message
    bool step = false;
    if (m.ep == pl::Ep::RtIn && pl::SyncEstimator::up_eligible(m.wire_len) && type != PL_MSG_SYNC_RSP) {
        const pl::SyncEstimate e = s.est.estimate(m.t_rx_ns);
        if (e.valid) {
            const double u = static_cast<double>(u2i(m.h.t_tx_ns) - m.t_rx_ns);
            const double hi = e.offset_at(m.t_rx_ns) + static_cast<double>(e.bound_ns + 200000 + 2 * std::llabs(snap_asym_));
            if (u > hi) { step = true; clock_violation(m.t_rx_ns); }
        }
        if (!step) s.est.add_up(m.t_rx_ns, u2i(m.h.t_tx_ns));
    }
    switch (type) {
        case PL_MSG_SYNC_RSP: on_sync_rsp(m); break;
        case PL_MSG_FRAME_META: on_frame_meta(m, step); break;
        case PL_MSG_DET: on_list(m, false, step); break;
        case PL_MSG_LANE: on_list(m, true, step); break;
        case PL_MSG_IMU: on_imu(m, step); break;
        case PL_MSG_HEALTH: on_health(m); break;
        case PL_MSG_CONFIG_STATE: on_config_state(m); break;
        case PL_MSG_VIDEO_AU: on_video(m, step); break;
        case PL_MSG_LOG: {
            pl::LogView lv;
            if (pl::parse_log(m.payload, m.h.payload_len, &lv)) LOGD("podlinkd[%d] pod log: %.*s", slot_, static_cast<int>(lv.text_len), lv.text);
            break;
        }
        default: break;   // ACK, EVENT and anything unknown: nothing to do
    }
}

// ---- timers ---------------------------------------------------------------------------------------------------
void PodLink::set_recovery(uint8_t step, int64_t now) {
    s_->recovery = step;
    s_->recovery_set = now;
    std::lock_guard<std::mutex> lk(tmu_);
    snap_.recovery = step;
}

bool PodLink::ladder(int64_t now) {
    Session& s = *s_;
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
        if (usb_) if (auto* u = dynamic_cast<pl::UsbTransport*>(usb_)) u->reset_device();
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

void PodLink::service(int64_t now) {
    Session& s = *s_;
    s.est.tick(now);
    if (!s.have_pod) {
        if (now - s.last_hello_sent >= kSec) send_hello();   // pod HELLO not seen yet
    } else if (!s.incompatible) {
        refresh_settings();
        if (now >= s.next_sync) send_sync(now);
        maybe_send_config(now, false);
        const uint8_t mask = rec_.take_keyframe_mask(slot_);
        if (mask && s.have_effective) send_keyframe_req(mask);
    }
    if (!ladder(now)) return;
    if (now - s.last_snapshot >= kSnapshotEveryNs) {
        s.last_snapshot = now;
        build_snapshot(now);
    }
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
    p.state = s.pod_state;
    p.fault_bits = s.fault_bits;
    p.applied_seq = s.applied_seq;
    p.config_status = s.cfg_status;
    p.config_bad_offset = s.cfg_bad_offset;
    p.recovery = s.recovery;
    p.link_up_count = link_ups_;
    p.last_rx_ns = static_cast<uint64_t>(s.last_rt_in);
    p.health_valid = s.health_valid;
    p.health = s.health;
    p.health_rx_ns = static_cast<uint64_t>(s.health_rx);
    p.sync = s.est.estimate(now);
    pl::SyncEstimator::BinRecord fresh[kMaxBins];   // bins closed since the last snapshot
    int n_fresh = 0;
    for (;;) {
        pl::SyncEstimator::BinRecord tmp[8];
        const size_t n = s.est.drain_bins(tmp, 8);
        if (!n) break;
        for (size_t i = 0; i < n; i++) {
            if (n_fresh == kMaxBins) { for (int k = 1; k < kMaxBins; k++) fresh[k - 1] = fresh[k]; n_fresh--; }
            fresh[n_fresh++] = tmp[i];
        }
    }
    p.n_bins = 0;
    p.asymmetry_ns = snap_asym_;
    p.sync_violations = s.violations;
    const Settings& st = s.settings;
    (void)st;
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
