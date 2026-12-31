// Shared types of podlinkd: command line options, the settings the manager thread hands to the link threads, and
// the snapshot a link thread publishes about its pod (read by the 2 Hz podLinkState publisher).
#pragma once

#include <stdint.h>
#include <string.h>

#include <atomic>
#include <mutex>
#include <string>
#include <vector>

#include "../link/podlink.h"
#include "../link/sync.hpp"

namespace podlinkd {

constexpr int kMaxPods = 2;
// linkBudgetKbps: a stored 120000 is the old default (saved whole documents carry it) and is read as the new one; preferences.py does the same.
constexpr int kDefaultLinkBudgetKbps = 164000, kOldDefaultLinkBudgetKbps = 120000;
constexpr int kNumStreams = 9;  // meta0 meta1 det0 det1 lane0 lane1 imu video0 video1
enum StreamIndex { S_META0 = 0, S_DET0 = 2, S_LANE0 = 4, S_IMU = 6, S_VIDEO0 = 7 };
enum StreamKind { K_META = 0, K_DET = 1, K_LANE = 2, K_IMU = 3, K_VIDEO = 4 };  // = PodLinkState.Pod.Stream.Kind
inline StreamKind stream_kind(int i) { return i < 2 ? K_META : i < 4 ? K_DET : i < 6 ? K_LANE : i == 6 ? K_IMU : K_VIDEO; }
inline int stream_cam(int i) { return i < S_IMU ? i % 2 : i == S_IMU ? -1 : i - S_VIDEO0; }

// PodLinkState.Pod.RecoveryStep
enum Recovery : uint8_t { REC_NONE = 0, REC_RESEND = 1, REC_RESTART = 2, REC_USB_RESET = 3, REC_WAITING = 4 };

// Over-temperature recovery (design 4.4): the pod stays in FAULT after it has cooled, until the comma sends CLEAR_FAULTS.
constexpr int kOvertempCoolC10 = 950;                     // cool = below 95 C: margin to the pod's FAULT at 105 C, where it has no hysteresis
constexpr int kOvertempCoolS = 60;                        // ... for this long
constexpr int kOvertempRetryS[] = {0, 60, 300, 900};      // the next attempt at the earliest this long after the n-th failed (last repeats)
constexpr unsigned kOvertempFailedAttempts = 3;           // then the pod is reported as overheating
constexpr int kOvertempVerdictS = 10;                     // an attempt that has not ended the FAULT by then has failed
constexpr int kOvertempResetS = 600;                      // this long ACTIVE: attempts count from none again
constexpr int kHealthFreshS = 12;                         // an older HEALTH (0.2 Hz outside ACTIVE) says nothing about now

struct Options {
    std::string transport = "usb";   // "usb" or "unix:/prefix[,unix:/prefix2]"
    std::string record_dir;          // bench: write the pod files here instead of following loggerd
    std::string log_root;            // default: the tree's log root (LOG_ROOT or the device path)
    std::string calibration_dir = "/data/sidepod/calibration";
    std::string check_prefs;         // test hook: parse this file as the preferences document and exit
    int test_hold_bytes = 0;         // fault injection: the pre-roll hold limit of every camera (0: sized from the configured bitrate)
    bool test_no_xattr = false;      // fault injection: the filesystem takes no file attributes
    int test_write_delay_ms = 0;     // fault injection: the writer sleeps this long before every disk write
    bool realtime = true;            // ask for SCHED_FIFO for the libusb event thread
    int usb_counters_ms = 2000;      // period of the USB counters line of the pod recording (usbev.h); 0 = off is not offered: events stay
    int test_overtemp_second_ms = 1000;   // test hook: the length of a "second" in the over-temperature times (not of kHealthFreshS)
    int fault_clear_sends = 0;       // fault injection: this many CLEAR_FAULTS cannot be sent
};

// ---- preferences -> settings --------------------------------------------------------------------------------
struct PodPref {
    std::string serial;
    uint8_t side = 0;                // 1 left, 2 right
    std::string calibration;         // file name inside the calibration directory, or empty
};

struct Prefs {
    bool valid = false;              // a document that passed the checks of preferences.py; otherwise everything is off
    bool enabled = false;
    std::string mode = "auto", video = "record", codec = "h265";
    bool ml = true, imu = true, block_lane_change = false;
    int link_budget_kbps = kDefaultLinkBudgetKbps;
    int64_t asymmetry_ns = 0;
    bool asymmetry_calibrated = false;   // a calibration record of asymmetry_ns exists (optional key asymmetryCalibrated; absent = false)
    std::vector<PodPref> pods;
    const PodPref* find(const std::string& serial) const {
        for (const auto& p : pods) if (p.serial == serial) return &p;
        return nullptr;
    }
};

struct Settings {
    Prefs prefs;
    bool onroad = false;
    std::string route;               // CurrentRoute ("" = no route: no recording)
    uint64_t version = 0;            // bumped on every change
};

// Settings shared from the manager thread to the link threads (copied out only when the version changed).
class SettingsHub {
 public:
    // Link threads: this slot has a connected pod that is assigned in the preferences. The link budget is divided among
    // these pods (not among the pods the document lists), so a lone connected pod gets the whole budget and a pod that is
    // not there takes none of it.
    void set_pod_active(int slot, bool active) { if (slot >= 0 && slot < kMaxPods) act_[slot] = active; }
    int active_pods() const { int n = 0; for (int i = 0; i < kMaxPods; i++) n += act_[i].load() ? 1 : 0; return n; }
    void set(const Settings& s) {
        std::lock_guard<std::mutex> lk(mu_);
        s_ = s;
        s_.version = ++ver_;
    }
    Settings get() const { std::lock_guard<std::mutex> lk(mu_); return s_; }
    uint64_t version() const { return ver_.load(); }

 private:
    mutable std::mutex mu_;
    Settings s_;
    std::atomic<uint64_t> ver_{0};
    std::atomic<bool> act_[kMaxPods] = {};
};

struct AuInfo {                      // one access unit: everything PodEncodeIdx needs, converted at reception
    uint8_t slot = 0, side = 0, cam = 0, codec = 0;
    uint16_t flags = 0, width = 0, height = 0;
    uint32_t frame_id = 0, au_seq = 0, seq = 0, len = 0;
    uint64_t sof_pod = 0, enc_pod = 0, tx_pod = 0, rx_ns = 0, sof_ns = 0, mid_ns = 0, enc_ns = 0, tx_ns = 0, bound = 0, stamp_bound = 0;
    uint16_t time_flags = 0;
    bool converted = false, mid_valid = false;
    uint8_t sync_state = 0;
    char name[4] = {};               // "lf" "lr" "rf" "rr" (side, position): the file is pod_<name>.hevc / .h264
};

// ---- per-pod snapshot ---------------------------------------------------------------------------------------
struct StreamSnap {
    bool running = false, stale = false;
    uint32_t count = 0, lost = 0;     // in the window
    uint64_t total_count = 0, total_lost = 0;
    float hz = 0;
    int64_t total[4] = {}, link[4] = {};   // p50 p95 p99 max, ns
    float sof_std = 0, sof_max = 0, rx_std = 0, rx_max = 0;
    bool total_valid = false, link_valid = false;   // the window held converted samples; otherwise the quantiles are not data
};

constexpr int kMaxBins = 16;

// Recording status of one pod (Recorder::status): what PodLinkState.Pod.recording publishes.
struct RecStatus {
    bool recording = false;            // a target segment directory is set
    int32_t segment = -1;              // its number (-1: none)
    char directory[64] = {};           // its name, "<route>--<segment>"
    char files[2][32] = {};            // file open for each camera of this pod ("" = none), e.g. "pod_lf.hevc"
    uint32_t queue_depth = 0;          // access units waiting for the writer now
    uint32_t queue_peak = 0;           // most ever waiting
    uint64_t dropped = 0;              // units lost after their camera started recording (queue full, overflow, replaced, grant lapse)
    uint64_t disk_errors = 0;          // failed opens and writes
    uint64_t partial_writes = 0;       // writes cut short: the file was truncated back to the last good unit
    uint64_t backoff_skipped = 0;      // keyframes on which no open was tried because of the back-off
    bool backing_off = false;          // a camera of this pod is waiting out a disk error
    uint64_t not_started = 0;          // units not written before their camera started recording in this route (not a loss)
    bool granted = false;              // the space grant is fresh now
};

struct PodSnapshot {
    pl::SyncEstimator::BinRecord bins[kMaxBins];   // closed estimator bins not yet published (taken by the publisher)
    int n_bins = 0;
    bool present = false;            // the slot has seen a pod since the daemon started
    bool connected = false;
    char serial[48] = {}, name[48] = {}, sw[48] = {};
    uint8_t side = 0;                // 0 unassigned, 1 left, 2 right
    bool listed = false, calibration = false;
    uint8_t proto = 0, proto_minor = 0, hw_rev = 0, usb_speed = 0, app_sha[8] = {};
    uint32_t session_id = 0, boot_count = 0, features = 0;
    uint8_t state = 0;               // PodLinkState.Pod.State (0 unknown, then pl_state + 1 ... see state_to_snap)
    uint32_t fault_bits = 0, applied_seq = 0;   // fault_bits is the pod's report (plus PodLink::shown_faults): 0 while `state` is 0 (unknown) means "not reported yet", not "no fault"
    uint16_t config_status = 0, config_bad_offset = 0;
    bool have_effective = false;     // CONFIG_STATE carried the pl_config the pod runs
    pl_config effective = {};
    // Factory record, as podlinkd checked it at the pod's last HELLO (PodLinkState.Pod.factoryState / factoryRecord / factoryCrc).
    // `factory_state` is the schema enum: 0 unknown, 1 unsupported, 2 none, 3 open, 4 sealed, 5 corrupt, 6 rejected, 7 wrongSerial.
    // `unknown` with `connected` false: the pod has not announced itself in this session (a reader keeps what it knows of the pod).
    // The record bytes are kept only for open / sealed (they verified); every other state leaves them zero and factory_crc 0.
    uint8_t factory_state = 0;
    uint32_t factory_crc = 0;
    uint8_t factory_record[PL_FACTORY_RECORD_SIZE] = {};
    bool proto_mismatch = false;     // the pod speaks another protocol version: not configured, needs an update (or the comma does)
    uint8_t daemon_proto = PL_PROTO_VERSION;
    RecStatus rec;
    uint8_t recovery = REC_NONE;
    uint32_t link_up_count = 0;
    uint64_t last_rx_ns = UINT64_MAX;  // CLOCK_BOOTTIME; UINT64_MAX: none (the map refused the stamp)
    bool health_valid = false;
    uint64_t health_rx_ns = UINT64_MAX;
    pl_health health = {};
    pl::SyncEstimate sync;
    int64_t asymmetry_ns = 0;
    uint32_t sync_violations = 0;    // estimates withdrawn because a sample contradicted them (counted as steps)
    int64_t e_map_ns = 0;            // bound of the link clock -> CLOCK_BOOTTIME map in force at the snapshot (0: no map yet)
    uint32_t map_jumps = 0, map_ambiguous = 0, map_conflicts = 0, map_unconverted = 0;   // BootMap events (5.1), cumulative
    uint32_t map_readings_dropped = 0, map_convert_refused = 0, rx_stamp_missing = 0, map_arrival_conversions = 0;
    unsigned n_cams = 0;
    pl_tlv_sensor sensors[2] = {};
    bool cam_running[2] = {};
    StreamSnap streams[kNumStreams];
    // PodLinkState.Pod.Loss
    uint64_t rt_seq_gaps = 0, bulk_seq_gaps = 0, frame_id_gaps = 0, missing_det = 0, missing_lane = 0, au_seq_gaps = 0,
             batch_seq_gaps = 0, tick_discont = 0, crc_errors = 0, resyncs = 0, video_before_key = 0, writer_dropped = 0;
    // small grey pictures (grey.h): the pod's HEALTH byte (only while the switch is on) and counts since the daemon started
    uint8_t grey_state = 0;
    uint32_t grey_requested = 0, grey_delivered = 0, grey_refused = 0, grey_no_time = 0;
    int64_t snap_ns = 0;
};

}  // namespace podlinkd
