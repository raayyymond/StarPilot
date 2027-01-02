// One link thread per pod: connection, handshake, SYNC, estimator, time conversion, statistics, configuration,
// recovery ladder and publishing for one pod (docs/POD_LINK_DESIGN.md sections 4 and 5). The transport's own event
// thread only stamps and parses; everything here runs on this thread, so a stuck pod never delays the other one.
#pragma once

#include <stdint.h>

#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include "../link/clock.hpp"
#include "../link/transport.hpp"
#include "publisher.h"
#include "recorder.h"
#include "grey.h"
#include "outline.h"
#include "imuhold.h"
#include "podevent.h"
#include "types.h"

namespace podlinkd {

class PodLink {
 public:
    PodLink(int slot, const Options& opt, SettingsHub& hub, Publisher& pub, Recorder& rec, grey::Exchange& grey, outline::Exchange& outline);
    ~PodLink();

    // Exactly one of the two before start(): a Unix socket prefix (bench), or a USB serial.
    void set_unix_prefix(const std::string& prefix);
    void set_usb_serial(const std::string& serial);
    void retarget_usb(const std::string& serial);   // another pod took this slot (the old one is gone)

    void start();
    void stop();                                    // asks the thread to leave a STANDBY config behind and exit
    void join();

    PodSnapshot snapshot();   // takes the closed sync bins: call once per podLinkState
    bool usb_mode() const { return unix_prefix_.empty(); }
    std::string usb_serial() const;
    int64_t down_since_ns() const { return down_since_.load(); }   // 0 while connected
    // Counts the state changes worth an immediate podLinkState (link up / down, pod state, fault bits, applied mode, recovery step).
    // The publisher thread compares it with its last value and sends ONE extra message per observed change (design: stop-fast C2).
    uint32_t change_seq() const { return change_seq_.load(); }

 private:
    struct Session;
    void thread_main();
    std::unique_ptr<pl::Transport> open_transport();
    bool run_session(pl::Transport& t);             // false: leave the connection and wait (ladder exhausted / error)
    bool pump_one(int wait_ms);

    void on_message(const pl::RxMsg& m);
    void on_hello(const pl::RxMsg& m);
    void on_sync_rsp(const pl::RxMsg& m);
    void on_frame_meta(const pl::RxMsg& m);
    void on_list(const pl::RxMsg& m, bool lane);
    void on_imu(const pl::RxMsg& m);
    bool publish_imu(const pl::RxMsg& m, uint32_t lost, bool convert, bool held);
    void flush_imu_hold(bool convert, const char* why);
    void report_imu_flush(const ImuHold::Flush& f);
    void on_health(const pl::RxMsg& m);
    void on_config_state(const pl::RxMsg& m);
    void on_event(const pl::RxMsg& m);              // logs and counts a pod EVENT (podevent.h); nothing depends on it
    void on_video(const pl::RxMsg& m);              // holds the unit briefly if its FRAME_META is still in flight
    void process_video(const pl::RxMsg& m);
    void release_pending(int cam, int64_t now);
    void grey_request(int64_t now);                 // small grey pictures (grey.h): ask when one is wanted and the pod can
    void outline_service(int64_t now);              // the pod's outline learner (outline.h): speed and context out
    void on_outline(const pl::RxMsg& m, bool line);   // its status and line in
    void on_grey_pic(const pl::RxMsg& m);           // check the answer
    void grey_date(unsigned cam);                   // date it by its frame, hand it to the main thread
    void sample_map();
    void note_pod_clock(int64_t now);

    bool send_rt(uint16_t type, const void* payload, size_t n, int64_t* t_tx = nullptr);
    void send_hello();
    bool send_sync_req(uint32_t token, int64_t now, int64_t* t1);   // the request SyncClient asked for; t1 = header stamp
    void after_sync_feed(int64_t now);               // a clock violation discarded the estimate: drop what depended on it
    bool send_command(uint8_t cmd);                 // false: it did not go out
    void send_keyframe_req(uint8_t mask);
    void maybe_send_config(int64_t now, bool force);
    void send_standby_best_effort();
    void usb_events(int64_t now, uint32_t stale_mask);   // USB activity events (usbev.h)
    void service(int64_t now);                      // timers: sync, config, keyframe, ladder, staleness, snapshot
    bool ladder(int64_t now);                       // false: step 3 done, leave the session
    void clock_violation(int64_t now);
    void new_pod_session(const pl::HelloInfo& h, int64_t now);
    void set_cameras_locked(const pl::HelloInfo& h);       // tmu_ held
    void set_factory_locked(const pl::HelloInfo& h);   // tmu_ held: judge the HELLO's factory record into snap_
    void flush_pending_at_end();

    Times make_times(int64_t t_rx, int64_t t_rx_boot, int64_t t_rx_end);
    int64_t mid_lookup(int cam, uint32_t frame_id, bool* ok, bool* exposure_ok) const;
    void note(int stream, int64_t t_rx, uint32_t lost, bool conv, const Times& tm, int64_t tx_pod, int64_t t_pub, int64_t ref_pod,
              int64_t sof_pod, uint32_t stream_id);
    void count_only(int stream, int64_t t_rx, uint32_t lost);
    void build_snapshot(int64_t now);
    void set_recovery(uint8_t step, int64_t now);
    void disconnected_snapshot();
    uint32_t expected_period_ms(int stream) const;
    bool stream_expected(int stream) const;
    // over-temperature recovery (design 4.4)
    void overtemp_report(int64_t now, bool from_config_state);
    void overtemp_service(int64_t now);
    void overtemp_overheating(const char* why);
    uint32_t shown_faults() const;

    const int slot_;
    const Options opt_;
    SettingsHub& hub_;
    Publisher& pub_;
    Recorder& rec_;
    grey::Exchange& grey_;
    outline::Exchange& outline_;
    pl::RawClock clk_;                              // the link clock (CLOCK_MONOTONIC_RAW): transport stamps, the estimator, every timer
    pl::BootClock boot_;                            // CLOCK_BOOTTIME: what is published
    pl::BootMap map_;                               // link clock -> CLOCK_BOOTTIME with its error bound (5.1); link thread only
    int64_t map_last_ = 0;
    uint32_t rx_missing_ = 0;                       // messages whose arrival BOOTTIME reading failed
    uint32_t map_unconverted_ = 0;                  // kept for the old layout: lastRxNs / health.rxNs come from arrival readings now, so nothing is counted here
    std::string unix_prefix_;
    mutable std::mutex tmu_;                        // serial_, snapshot_
    std::string serial_, new_serial_;
    std::atomic<bool> retarget_{false};
    PodSnapshot snap_;
    std::thread th_;
    std::atomic<bool> stop_{false};
    std::atomic<int64_t> down_since_{0};
    std::atomic<uint32_t> change_seq_{0};
    void note_change() { change_seq_.fetch_add(1); }
    pl::Transport* tr_ = nullptr;
    pl::Transport* usb_ = nullptr;                  // = tr_ when it is a UsbTransport
    std::unique_ptr<Session> s_;
    std::unique_ptr<uint8_t[]> rxbuf_, txbuf_, payload_;
    std::unique_ptr<int64_t[]> imu_ns_;
    Publisher::Scratch scratch_;
    void refresh_settings();
    uint8_t snap_side() const { return side_.load(); }
    pl::TxSeq rt_seq_;
    // What the comma knows of one pod's over-temperature FAULT.  Kept across link sessions: the attempts must not start afresh with each.
    struct Overtemp {
        std::string serial;
        bool fault = false;          // the pod is in FAULT ...
        bool thermal = false;        // ... and its first report gave over-temperature as the cause
        bool overheating = false;    // kOvertempFailedAttempts have failed (logged and reported once)
        unsigned attempts = 0;       // CLEAR_FAULTS sent since the pod last ran for kOvertempResetS
        int64_t since = 0;           // start of this FAULT, or the last attempt: the back-off counts from here
        int64_t cool_since = 0;      // the HEALTH reports have been cool since (0: they have not)
        int64_t run_since = 0;       // ACTIVE since (0: not)
    } ot_;
    PodEventLog pod_events_;   // kept across link sessions: a reconnect does not refill the log budget or restart the counts
    int failed_clear_sends_ = 0;   // --fault-clear-sends: failures injected so far
    std::atomic<uint8_t> side_{0};
    bool no_mid_ = false;            // process_video: ignore the metadata (units flushed at the end of a session)
    int64_t snap_asym_ = 0;
    bool snap_asym_cal_ = false;     // the preferences say a calibration record of snap_asym_ exists
    uint32_t comma_session_ = 0;
    uint32_t last_cfg_seq_ = 0;
    int64_t backoff_ms_ = 1000;
    uint32_t link_ups_ = 0;
};

}  // namespace podlinkd
