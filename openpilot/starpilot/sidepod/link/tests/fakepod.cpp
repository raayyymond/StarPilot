// fakepod - a small test fixture: a pod speaking protocol v2 over the Unix-socket transport, built on the link core.
// Answers HELLO and SYNC (pod clock with a known offset and drift), validates and applies CONFIG_SET, and, when
// ACTIVE, emits synthetic FRAME_META / DET / LANE / IMU / VIDEO_AU / HEALTH at the configured rates. Also echoes
// LOOPBACK_REQ and runs the BW test. The real simulator (podd --sim) is another package.
//
//   fakepod --socket PREFIX [--serial S] [--session-id N] [--offset-ns N] [--drift-ppm P] [--delay-us N] [--jitter-us N]
//           [--down-delay-us N] [--beat-us A --beat-ms T] [--seconds S] [--truth-file F] [--step-at-ms T --step-ns N]
//           [--corrupt-ppm N] [--proto-minor N] [--au-bytes N] [--features HEX] [--det-count N] [--lane-lines N] [--lane-pts N] [--once]
//           [--factory none|empty|valid|design|corrupt|other|badcrc|badver] [--host-silence-ms N]
//           [--health-ms N] [--thermal-guard 0|1]
//
// By default the pod behaves like a real one: when the host goes away it listens again (a new ENABLE) until
// killed; --once exits instead. --host-silence-ms N: like the real pod (design 2.4), an ACTIVE pod that receives nothing on RT_OUT for
// N ms goes to STANDBY, reports it and prints "host-silent" (default: off).
// --health-ms N: the HEALTH period outside ACTIVE (default 5000, like podd). --thermal-guard 0: an older podd, which starts when told to
// while hot, drops the over-temperature bit as soon as it is cool and loses the clock-adjusted bit at CLEAR_FAULTS. Runtime faults are read from stdin, one command per line:
//   delay US [JITTER_US]     extra delay on every pod -> host write          down US     extra delay on the host -> pod path
//   corrupt PPM              flip a byte of one write in a million           stall MS    block all writes for MS
//   disconnect               pull the cable (the pod then listens again)     step NS     step the pod clock
//   restart [OFFSET_NS]      pod process restart: new session id, flushed queues, no fault bits, clock origin moved by OFFSET_NS
//   drop HEXTYPE N           discard the next N RT messages of that type (ffff = any) after their seq is taken
//   drop-au N                discard the next N VIDEO_AU after their seq is taken
//   rt-late MS               queue each frame's FRAME_META / DET / LANE for MS ms, the VIDEO_AU of the frame goes at once
//                            (the video unit overtakes its metadata: bulk and real-time endpoints have no common order)
//   skip-det N, skip-lane N  do not produce the next N DET / LANE messages (no seq gap: a model that skipped a frame)
//   reject N [STATUS [OFF]]  answer the next N CONFIG_SET with that error (default BAD_ARG at offset 12)
//   standby [N]              leave ACTIVE as on host silence: STANDBY, CONFIG_STATE (applied_seq kept); the next N CONFIG_SET are
//                            accepted but the pod stays in STANDBY
//   active                   the reverse: report ACTIVE (and stream) without being asked
//   fault [BITS]             go to FAULT (default bits: over-temperature): CONFIG_SET is accepted and stored, the state stays until
//                            CLEAR_FAULTS (printed as "clear-faults")
//   temp C10                 CPU temperature in tenths of a degree (default 550), reported in HEALTH; like podd: from 1050 the
//                            over-temperature bit is set and an ACTIVE pod goes to FAULT, as does one told to start; below it the bit
//                            clears, except in a FAULT that heat caused; while hot CLEAR_FAULTS keeps the bit and the state
//   ignore-clear N           the next N CLEAR_FAULTS are lost: acknowledged, nothing changes
//   pairstats                print "PAIRSTATS written=N skipped=N min_ns=N max_ns=N" (the (RAW, BOOTTIME) pairs of the truth file)
//   quit
// Grey pictures (PL_FEAT_GREY) only when --features names bit 12 (the default features do not): each GREY_REQ is answered once, with a
// made-up marker picture from the camera's next frame, or with a status. Without the bit a request is ignored, as by an older pod.
// Every GREY_REQ received prints "grey-req ...", every GREY_PIC queued "grey-pic ...".
//   grey status N            answer every following request with that status and no picture (0 = pictures again)
//   grey drop N              give no answer to the next N requests
//   grey bad WHAT            spoil the next picture: cam, shrink, range, header, size (width), short, long, request or frame
//   grey unasked [CAM]       send one picture nobody asked for (a pod that breaks the rule)
//   outline unasked          send one outline status and one line nobody asked for (no context, with or without bit 15)
// stdout: READY (listening), CONNECTED, DISCONNECTED, and one line per command that was understood.
// The truth file (format version 2, see rawboot.hpp) holds "origin_ns offset_ns drift_ppm v2", one "P raw_ns boot_ns width_ns" pair every 20 ms
// (the narrowest of 16 readings, written with its bracket width) and one "S comma_ns delta_ns" line per clock step / restart.
// Test rig only: the environment variable FAKEPOD_INFLATE_BRACKET_NS="LO,HI" (e.g. "520,2000") makes every clock reading of the pair thread
// take a random LO..HI ns longer (half before, half after the BOOTTIME read), so that a PC behaves like the comma 4, where the narrowest
// (RAW, BOOTTIME, RAW) bracket is 520 ns. Unset = no change.
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <algorithm>
#include <atomic>
#include <deque>
#include <mutex>
#include <string>
#include <chrono>
#include <thread>
#include <vector>

#include "../frame.hpp"
#include "../msg.hpp"
#include "../stats.hpp"
#include "../sync.hpp"
#include "../transport_unix.hpp"
#include "../txq.hpp"
#include "factory_golden.hpp"
#include "rawboot.hpp"

using namespace pl;

namespace {

struct Options {
    std::string socket, truth_file, serial = "FAKE0001";
    std::string factory = "none";   // HELLO factory content, see Pod::fill_factory
    uint32_t session_id = 0xFA4E0001u;
    int64_t offset_ns = 5000ll * 1000000000ll;
    double drift_ppm = 30;
    int64_t delay_us = 0, jitter_us = 0, down_delay_us = 0, beat_us = 0, beat_ms = 7000;
    double seconds = 0;
    int64_t step_at_ms = -1, step_ns = 0;
    uint32_t corrupt_ppm = 0;
    unsigned proto_version = 0;   // 0 = this build's PL_PROTO_VERSION
    unsigned proto_minor = PL_PROTO_MINOR;   // --proto-minor 0: an old pod (MAX_PAYLOAD bulk 1 MiB, takes video_kbps <= 40000 and video_gop >= 5 only)
    size_t au_bytes = 0;          // --au-bytes N: every access unit is N bytes (capped to the largest one message carries)
    uint32_t features = PL_FEAT_LOOPBACK | PL_FEAT_BW_TEST | PL_FEAT_BLOB | PL_FEAT_DET | PL_FEAT_LANE | PL_FEAT_H264 |
                        PL_FEAT_H265 | PL_FEAT_IMU | PL_FEAT_INTR_RT | PL_FEAT_STANDBY;
    int det_count = 9, lane_lines = 7, lane_pts = 42;
    bool once = false;
    bool no_key = false;            // --no-key 1: never send a key frame (a pod whose encoder gives none: the recorder cannot open a file)
    int64_t host_silence_ms = 0;    // --host-silence-ms N (0 = off)
    int64_t health_ms = 5000;       // --health-ms N: the HEALTH period outside ACTIVE
    bool thermal_guard = true;      // --thermal-guard 0|1
};

void say(const char* s) { printf("%s\n", s); fflush(stdout); }

struct Pod {
    Options opt;
    RawClock base;      // the pod clock is built on CLOCK_MONOTONIC_RAW, the clock the comma-side estimator runs on: BOOTTIME is steered by
                        // the host time service (rate changes of 18 ppm/s seen), which breaks the estimator model (3 ppm/s)
    BootClock boot;     // only for the truth file: pairs (RAW, BOOTTIME) so that a test can map the truth to the comma BOOTTIME axis
    std::unique_ptr<SkewClock> clk;
    std::mutex truth_mu;
    FILE* truth = nullptr;

    // state that survives a session (a pod process restart changes it through restart_pod())
    std::atomic<uint32_t> session_id{0};
    std::atomic<uint32_t> epoch{0};       // bumped by restart: the generator restarts its counters
    std::atomic<int64_t> down_extra_ns{0}, base_delay_ns{0}, base_jitter_ns{0};
    std::atomic<int> reject_left{0}, reject_status{PL_ST_BAD_ARG}, reject_off{12};
    std::atomic<int> drop_type{-1}, drop_left{0}, drop_au_left{0}, skip_det{0}, skip_lane{0}, rt_late_ms{0}, standby_left{0};
    std::atomic<int> temp_c10{550}, ignore_clear{0};
    bool hot() const { return temp_c10.load() >= 1050; }   // podd's throttle level 3 (health.cpp)
    std::atomic<uint32_t> corrupt_ppm{0};
    std::atomic<bool> quit{false};

    // ---- one connection -------------------------------------------------------------------------------------
    struct Session {
        std::unique_ptr<UnixTransport> tp;
        RtQueue rtq;
        VideoQueue vq;
        std::atomic<bool> stop{false};
        std::mutex mu;  // config state
        pl_config cfg = config_default();
        uint8_t state = PL_STATE_STANDBY;
        uint32_t applied_seq = 0, last_seq = 0, fault_bits = 0, host_session = 0;
        bool have_seq = false, have_host = false;
        bool heat_fault = false;   // the FAULT was caused by the temperature
        std::atomic<int64_t> last_host_ns{0};    // the last RT_OUT frame (--host-silence-ms)
        std::atomic<int64_t> last_hello_ns{0};   // the pod HELLO rule: a repeated HELLO of the same host session is answered at most every 200 ms; unpaired: one per second
        std::atomic<uint8_t> force_key{0};
        std::mutex sidemu;
        std::deque<std::pair<uint16_t, std::vector<uint8_t>>> side;
        pl_bw_start bw = {};
        bool bw_active = false;
        uint32_t bw_next = 0, bw_ok = 0, bw_bad = 0, bw_missing = 0;
        uint64_t bw_bytes = 0, bw_t0 = 0, bw_t1 = 0;
        std::vector<std::thread> workers;
        std::mutex greymu;                     // below: the grey requests and the one outgoing slot per camera (newest wins)
        bool grey_open[2] = {false, false};
        uint32_t grey_request[2] = {0, 0};
        std::vector<uint8_t> grey_slot[2];
    };
    Session* ss = nullptr;
    uint32_t kept_faults = 0;   // a link drop does not clear podd's fault bits (a restart does)
    Caps caps;

    rawboot::Counters pair_counters;
    std::atomic<int> grey_status{PL_GREY_PICTURE}, grey_drop{0}, grey_unasked{-1};
    std::mutex greybad_mu;
    std::string grey_bad;                      // "grey bad WHAT": applies to the next picture
    std::atomic<uint32_t> grey_sent[2] = {{0}, {0}}, grey_given_up[2] = {{0}, {0}};
    bool offers_grey() const { return (opt.features & PL_FEAT_GREY) != 0; }

    // The outline learner (PL_FEAT_OUTLINE, only when --features names bit 15): made-up status once a second and a made-up line
    // every 10 s, only while the last context it accepted is under 5 s old. Every EGO_STATE / OUTLINE_CONTEXT received is printed.
    std::atomic<int64_t> outline_ctx_ns{INT64_MIN};
    std::atomic<uint32_t> outline_seat{0};
    bool offers_outline() const { return (opt.features & PL_FEAT_OUTLINE) != 0; }
    std::atomic<bool> outline_unasked{false};
    void on_outline_in(const Frame& f) {
        char ln[96];
        if (f.h.msg_type == PL_MSG_EGO_STATE) {
            pl_ego_state e;
            const bool ok = parse_ego_state(f.payload, f.h.payload_len, &e);
            snprintf(ln, sizeof ln, "outline-ego ok=%d", ok ? 1 : 0);
        } else {
            pl_outline_context c;
            const bool ok = parse_outline_context(f.payload, f.h.payload_len, &c);
            if (ok && offers_outline()) { outline_seat = c.seat; outline_ctx_ns = base.now_ns(); }
            snprintf(ln, sizeof ln, "outline-context ok=%d", ok ? 1 : 0);
        }
        say(ln);
    }
    void outline_tick(Session& s, int64_t* last_status, int64_t* last_line) {
        const int64_t now = base.now_ns(), ctx = outline_ctx_ns.load();
        const bool unasked = outline_unasked.exchange(false);
        if (unasked) *last_status = *last_line = INT64_MIN;
        else if (!offers_outline() || ctx == INT64_MIN || now - ctx >= 5000000000ll) { *last_line = INT64_MIN; return; }
        uint8_t b[800];
        if (*last_status == INT64_MIN || now - *last_status >= 1000000000ll) {
            *last_status = now;
            pl_outline_status st = {};
            const uint32_t sid = session_id;
            st.cameras = PL_OUTLINE_CAM_MASK; st.session = sid ? sid : 1; st.run = 1; st.seat = outline_seat.load();
            st.t_alive_ns = static_cast<uint64_t>(clk->now_ns());
            rt_push(s, PL_MSG_OUTLINE_STATUS, b, build_outline_status(b, sizeof b, st));
        }
        if (*last_line == INT64_MIN || now - *last_line >= 10000000000ll) {   // a line names a seat
            *last_line = now;
            pl_outline h = {};
            h.method_version = 1; h.side = 1; h.width = 480; h.height = 320; h.seat = outline_seat.load() ? outline_seat.load() : 1; h.run = 1;
            const std::vector<uint16_t> cols(80, 7);
            rt_push(s, PL_MSG_OUTLINE, b, build_outline(b, sizeof b, h, cols.data()));
            if (unasked) say("outline-unasked-sent");
        }
    }

    // A made-up picture nobody can take for a camera's: a text marker, then a ramp, all inside the limited range 16..235.
    static std::vector<uint8_t> grey_pixels(unsigned cam, uint32_t frame_id, unsigned w, unsigned h) {
        std::vector<uint8_t> px(static_cast<size_t>(w) * h);
        for (size_t i = 0; i < px.size(); i++) px[i] = static_cast<uint8_t>(16 + (i % w + 3 * (i / w) + frame_id + 100 * cam) % 220);
        static const char mark[] = "FAKEPOD-GREY-PIC";
        memcpy(px.data(), mark, std::min(px.size(), sizeof mark - 1));
        return px;
    }
    // Queue the one answer to a request: a picture (status 0) or the header alone.
    void grey_answer(Session& s, unsigned cam, int status, uint32_t request, uint32_t frame_id, uint64_t t_sof) {
        pl_grey_pic h = {};
        h.cam = static_cast<uint8_t>(cam); h.status = static_cast<uint8_t>(status); h.shrink = PL_GREY_SHRINK; h.request = request;
        h.frame_id = frame_id; h.t_sof_ns = t_sof;
        std::vector<uint8_t> px;
        if (status == PL_GREY_PICTURE) {
            h.width = 1920 / PL_GREY_SHRINK; h.height = 1080 / PL_GREY_SHRINK; h.job_us = 3200;
            px = grey_pixels(cam, frame_id, h.width, h.height);
            grey_sent[cam]++;
        } else if (status == PL_GREY_GIVEN_UP) {
            grey_given_up[cam]++;
        }
        h.sent = grey_sent[cam]; h.given_up = grey_given_up[cam];
        std::vector<uint8_t> m(sizeof h + px.size());
        build_grey_pic(m.data(), m.size(), h, px.data(), px.size());
        std::string bad;
        if (status == PL_GREY_PICTURE) { std::lock_guard<std::mutex> lk(greybad_mu); bad.swap(grey_bad); }
        if (bad == "cam") m[offsetof(pl_grey_pic, cam)] = 2;
        else if (bad == "shrink") m[offsetof(pl_grey_pic, shrink)] = 2;
        else if (bad == "range") m[offsetof(pl_grey_pic, range)] = 2;
        else if (bad == "header") m[offsetof(pl_grey_pic, header_bytes)] = 52;
        else if (bad == "size") m[offsetof(pl_grey_pic, width)] ^= 1;
        else if (bad == "short") m.resize(m.size() - 1);
        else if (bad == "long") m.push_back(0);
        else if (bad == "request") m[offsetof(pl_grey_pic, request) + 3] ^= 0x80;
        else if (bad == "frame") m[offsetof(pl_grey_pic, frame_id) + 3] ^= 0x80;
        char ln[96];
        snprintf(ln, sizeof ln, "grey-pic cam=%u status=%d request=%u frame=%u", cam, status, request, frame_id);
        say(ln);
        std::lock_guard<std::mutex> lk(s.greymu);
        s.grey_slot[cam] = std::move(m);
    }
    void on_grey_req(Session& s, const Frame& f) {
        pl_grey_req r;
        const bool ok = parse_grey_req(f.payload, f.h.payload_len, &r);
        char ln[96];
        snprintf(ln, sizeof ln, "grey-req cam=%u request=%u valid=%u ok=%d", ok ? r.cam : 0u, ok ? r.request : 0u, ok ? r.valid_ms : 0u, ok ? 1 : 0);
        say(ln);
        if (!offers_grey() || !ok) return;
        if (grey_drop.load() > 0) { grey_drop--; return; }
        uint8_t state;
        { std::lock_guard<std::mutex> lk(s.mu); state = s.state; }
        if (grey_status.load() != PL_GREY_PICTURE) { grey_answer(s, r.cam, grey_status.load(), r.request, 0, 0); return; }
        if (state != PL_STATE_ACTIVE) { grey_answer(s, r.cam, PL_GREY_NOT_RUNNING, r.request, 0, 0); return; }
        std::lock_guard<std::mutex> lk(s.greymu);
        s.grey_open[r.cam] = true;
        s.grey_request[r.cam] = r.request;
    }
    // generator: the camera's frame is out; answer an open request from it
    void grey_frame(Session& s, const pl_config& c, unsigned cam, uint32_t frame_id, uint64_t t_sof) {
        if (!offers_grey()) return;
        int unasked = static_cast<int>(cam);
        if (grey_unasked.compare_exchange_strong(unasked, -1)) grey_answer(s, cam, PL_GREY_PICTURE, 0, frame_id, t_sof);
        uint32_t request;
        {
            std::lock_guard<std::mutex> lk(s.greymu);
            if (!s.grey_open[cam]) return;
            s.grey_open[cam] = false;
            request = s.grey_request[cam];
        }
        const bool models = (c.ml_cam_mask & (1u << cam)) && (c.streams & (PL_STREAM_DET | PL_STREAM_LANE));
        const bool warm = temp_c10.load() >= 950;   // throttle level above 0
        grey_answer(s, cam, !models || warm ? PL_GREY_NOT_RUNNING : PL_GREY_PICTURE, request, frame_id, t_sof);
    }
    // leaving ACTIVE, a restart: requests and unsent pictures are gone
    void grey_clear(Session& s) {
        std::lock_guard<std::mutex> lk(s.greymu);
        for (unsigned cam = 0; cam < 2; cam++) { s.grey_open[cam] = false; s.grey_slot[cam].clear(); }
    }
    void truth_raw(const char* s) {
        std::lock_guard<std::mutex> lk(truth_mu);
        if (!truth) return;
        fputs(s, truth);
        fflush(truth);
    }
    void truth_line(const char* fmt, long long a, long long b) {
        std::lock_guard<std::mutex> lk(truth_mu);
        if (!truth) return;
        fprintf(truth, fmt, a, b);
        fflush(truth);
    }
    void clock_step(int64_t delta) {
        clk->step(delta);
        truth_line("S %lld %lld\n", static_cast<long long>(base.now_ns()), static_cast<long long>(delta));
    }

    void rt_push(Session& s, uint16_t type, const void* p, size_t n) { s.rtq.push(type, p, n, clk->now_ns()); }
    void side_push(Session& s, uint16_t type, const void* p, size_t n) {
        std::lock_guard<std::mutex> lk(s.sidemu);
        const uint8_t* b = static_cast<const uint8_t*>(p);
        s.side.emplace_back(type, std::vector<uint8_t>(b, b + n));
    }

    // What the HELLO says about the factory record (--factory NAME, or the stdin command "factory NAME"; read at every HELLO, so a
    // reconnect or restart picks the new value up):
    //   none     an old pod: neither TLV (the default)        empty    state NONE, no record
    //   valid    OPEN, a valid record (source jig) of this serial     design   the same with source 2 (design stub)
    //   corrupt  state CORRUPT, no record                      other    OPEN and a record whose crc is right but whose serial is another unit's
    //   badcrc   OPEN and a record with one flipped bit (a pod that lies)    badver   OPEN and a record of version 2 (valid crc)
    static std::vector<uint8_t> factory_record(const std::string& serial, uint8_t source, int version = 1) {
        std::vector<uint8_t> r = pl_test::record_for(serial, source);
        if (version != 1) { memcpy(r.data() + 4, &version, 2); pl_test::refresh_crc(&r); }
        return r;
    }
    void fill_factory(HelloInfo* h) {
        const std::string m = factory_mode();
        if (m == "none") return;
        h->has_factory_state = true;
        pl_tlv_factory_state& st = h->factory_state;
        if (m == "empty") return;
        if (m == "corrupt") { st.state = PL_FACTORY_CORRUPT; return; }
        std::vector<uint8_t> r = factory_record(opt.serial, m == "design" ? 2 : 1, m == "badver" ? 2 : 1);
        if (m == "other") r = factory_record("SOMEONE-ELSE-" + opt.serial, 1);
        if (m == "badcrc") r[100] ^= 0x10;
        st.state = PL_FACTORY_OPEN; st.copies = 1; st.record_version = 1;
        memcpy(&st.record_crc, r.data() + 284, 4);
        h->has_factory = true;
        memcpy(h->factory, r.data(), 288);
    }
    std::string factory_mode() { std::lock_guard<std::mutex> lk(fmu); return fmode; }
    std::mutex fmu;
    std::string fmode = "none";

    void send_hello(Session& s) {
        HelloInfo h;
        h.role = PL_ROLE_POD;
        h.session_id = session_id;
        if (opt.proto_version) h.proto_version = static_cast<uint8_t>(opt.proto_version);   // test: a pod of another protocol
        strcpy(h.name, "fakepod");
        strcpy(h.sw, "fakepod 1");
        snprintf(h.serial, sizeof h.serial, "%s", opt.serial.c_str());
        h.has_features = true;
        h.features = opt.features;
        h.has_max = true; h.max.rt = PL_MAX_MSG_RT_IN; h.max.bulk = opt.proto_minor ? PL_MAX_MSG_BULK_IN : 1024u * 1024u;
        h.has_speed = true; h.usb_speed = 3;
        h.has_minor = true; h.proto_minor = static_cast<uint8_t>(opt.proto_minor);
        h.has_hw = true; h.hw.hw_rev = 2; h.hw.boot_count = 7; memcpy(h.hw.app_sha256_head, "\xde\xad\xbe\xef\x01\x02\x03\x04", 8);
        h.n_sensors = 2;
        for (unsigned i = 0; i < 2; i++) {
            h.sensors[i].cam = static_cast<uint8_t>(i); h.sensors[i].position = static_cast<uint8_t>(i);
            h.sensors[i].width = 1920; h.sensors[i].height = 1080; h.sensors[i].fps = 20; h.sensors[i].line_time_ns = 14800;
            h.sensors[i].sof_to_row0_ns = 1500; h.sensors[i].rows_per_output_row_q8 = 512; strcpy(h.sensors[i].name, "fake");
        }
        fill_factory(&h);
        h.n_models = 2;
        h.models[0].kind = 0; h.models[0].in_w = 832; h.models[0].in_h = 480; strcpy(h.models[0].name, "det.fake");
        h.models[1].kind = 1; h.models[1].in_w = 512; h.models[1].in_h = 320; strcpy(h.models[1].name, "lane.fake");
        uint8_t buf[1024];
        const size_t n = build_hello(buf, sizeof buf, h);
        rt_push(s, PL_MSG_HELLO, buf, n);
        s.last_hello_ns = base.now_ns();
    }

    void send_config_state(Session& s, const CfgCheck& r) {
        uint8_t buf[128];
        const size_t n = build_config_state(buf, sizeof buf, r.status, r.bad_offset, s.state, s.applied_seq, s.fault_bits, s.cfg);
        rt_push(s, PL_MSG_CONFIG_STATE, buf, n);
    }
    // s.mu held. The pod leaves ACTIVE by itself: the sequence number stays applied, only the state says it.
    void leave_to(Session& s, uint8_t state) {
        s.cfg.mode = PL_MODE_STANDBY;
        s.state = state;
        send_config_state(s, CfgCheck());
    }
    // s.mu held. podd's set_limits: the bit follows the temperature (a guarded pod keeps it in a FAULT heat caused).
    void apply_temp(Session& s) {
        if (!hot()) {
            if (!(opt.thermal_guard && s.state == PL_STATE_FAULT && s.heat_fault)) s.fault_bits &= ~static_cast<uint32_t>(PL_FAULT_OVERTEMP);
            return;
        }
        s.fault_bits |= PL_FAULT_OVERTEMP;
        if (s.state == PL_STATE_ACTIVE) { s.heat_fault = true; leave_to(s, PL_STATE_FAULT); }
    }
    void send_ack(Session& s, uint16_t type, uint32_t seq, uint16_t status) {
        uint8_t buf[32];
        rt_push(s, PL_MSG_ACK, buf, build_ack(buf, sizeof buf, type, seq, status));
    }

    // ---- RT receive ---------------------------------------------------------------------------------------------
    void rt_rx(Session& s) {
        std::vector<uint8_t> buf(PL_MAX_MSG_BULK_IN + 64);
        while (!s.stop && s.tp->connected()) {
            RxMsg m;
            const int rc = s.tp->recv(&m, buf.data(), buf.size(), 100);
            if (rc == 0) continue;
            if (rc < 0) break;
            if (m.ep == Ep::BulkOut) { Frame bf; bf.h = m.h; bf.payload = m.payload; bf.wire_len = m.wire_len; on_bulk_frame(s, bf); continue; }
            // pod clock, first statement after the transport read, plus any injected host -> pod delay
            const int64_t t2 = m.t_rx_ns + down_extra_ns.load();
            Frame f;
            f.h = m.h; f.payload = m.payload; f.wire_len = m.wire_len;
            s.last_host_ns = base.now_ns();
            switch (f.h.msg_type) {
                case PL_MSG_HELLO: {
                    HelloInfo hi;
                    bool answer = true;   // the pod rule: a HELLO of a NEW host session at once, a repeated one only when our last HELLO is older than 200 ms
                    if (parse_hello(f.payload, f.h.payload_len, &hi)) {
                        std::lock_guard<std::mutex> lk(s.mu);
                        answer = !s.have_host || hi.session_id != s.host_session || base.now_ns() - s.last_hello_ns.load() > 200000000ll;
                        if (!s.have_host || hi.session_id != s.host_session) {  // a new host session: drop the applied config
                            s.have_host = true; s.host_session = hi.session_id;
                            s.cfg = config_default(); s.state = PL_STATE_STANDBY; s.have_seq = false; s.applied_seq = 0;
                            s.heat_fault = false;
                            outline_ctx_ns = INT64_MIN;
                        }
                    }
                    if (answer) send_hello(s);
                    break;
                }
                case PL_MSG_LOOPBACK_REQ: rt_push(s, PL_MSG_LOOPBACK_RSP, f.payload, f.h.payload_len); break;
                case PL_MSG_SYNC_REQ: {
                    pl_sync_req rq;
                    uint8_t r[32];
                    if (parse_sync_req(f.payload, f.h.payload_len, &rq)) rt_push(s, PL_MSG_SYNC_RSP, r, build_sync_rsp(r, sizeof r, rq, static_cast<uint64_t>(t2)));
                    break;
                }
                case PL_MSG_CONFIG_SET: {
                    std::lock_guard<std::mutex> lk(s.mu);
                    pl_config c;
                    CfgCheck r = config_check_payload(f.payload, f.h.payload_len, caps, s.last_seq, s.have_seq, &c);
                    if (r.ok() && !opt.proto_minor) {   // the limits of a minor 0 pod
                        for (unsigned i = 0; i < 2 && r.ok(); i++)
                            if (c.video_kbps[i] > 40000u) { r.status = PL_ST_BAD_ARG; r.bad_offset = static_cast<uint16_t>(16 + 4 * i); }
                        if (r.ok() && c.video_gop < 5) { r.status = PL_ST_BAD_ARG; r.bad_offset = 24; }
                    }
                    if (r.ok() && reject_left.load() > 0) {
                        reject_left--;
                        r.status = static_cast<uint16_t>(reject_status.load());
                        r.bad_offset = static_cast<uint16_t>(reject_off.load());
                    }
                    if (r.ok()) {
                        s.cfg = c; s.have_seq = true; s.last_seq = s.applied_seq = c.config_seq;
                        uint32_t kbps = 0;   // the video queue limit, as podd sets it
                        for (int i = 0; i < 2; i++) if (c.streams & (PL_STREAM_VIDEO0 << i)) kbps += c.video_kbps[i];
                        s.vq.set_limit(std::max(VideoQueue::limit_for_kbps(kbps), 2 * opt.au_bytes));
                        if (s.state != PL_STATE_FAULT) s.state = c.mode == PL_MODE_ACTIVE ? PL_STATE_ACTIVE : PL_STATE_STANDBY;
                        if (opt.thermal_guard && hot() && s.state == PL_STATE_ACTIVE) {   // refused: too hot to start
                            s.fault_bits &= ~static_cast<uint32_t>(PL_FAULT_CAM0 | PL_FAULT_CAM1 | PL_FAULT_ISP);
                            s.fault_bits |= PL_FAULT_OVERTEMP; s.heat_fault = true; s.cfg.mode = PL_MODE_STANDBY; s.state = PL_STATE_FAULT;
                        }
                        if (standby_left.load() > 0) { standby_left--; s.cfg.mode = PL_MODE_STANDBY; s.state = PL_STATE_STANDBY; }
                    }
                    char cl[200];
                    snprintf(cl, sizeof cl, "config seq=%u status=%u mode=%u streams=%u codec=%u kbps=%u,%u gop=%u fps=%u side=%u rc=%u", c.config_seq,
                             static_cast<unsigned>(r.status), c.mode, c.streams, c.video_codec, c.video_kbps[0], c.video_kbps[1], c.video_gop, c.cam_fps, c.side, c.video_rc);
                    say(cl);
                    send_config_state(s, r);
                    break;
                }
                case PL_MSG_COMMAND: {
                    pl_command c;
                    if (parse_command(f.payload, f.h.payload_len, &c)) {
                        if (c.cmd == PL_CMD_CLEAR_FAULTS) {
                            std::lock_guard<std::mutex> lk(s.mu);
                            say("clear-faults");
                            if (ignore_clear.load() > 0) ignore_clear--;
                            else {
                                s.fault_bits = (hot() ? static_cast<uint32_t>(PL_FAULT_OVERTEMP) : 0u) |
                                               (opt.thermal_guard ? s.fault_bits & static_cast<uint32_t>(PL_FAULT_CLOCK_ADJ) : 0u);
                                if (s.state == PL_STATE_FAULT && !hot()) { s.heat_fault = false; leave_to(s, PL_STATE_STANDBY); }
                            }
                        }
                        send_ack(s, PL_MSG_COMMAND, f.h.seq, c.cmd >= 1 && c.cmd <= 4 ? PL_ST_OK : PL_ST_BAD_ARG);
                        if (c.cmd == PL_CMD_RESTART_PODD) { say("restart-command"); restart_pod(0); }
                    }
                    break;
                }
                case PL_MSG_GREY_REQ: on_grey_req(s, f); break;
                case PL_MSG_EGO_STATE: case PL_MSG_OUTLINE_CONTEXT: on_outline_in(f); break;
                case PL_MSG_KEYFRAME_REQ: {
                    pl_keyframe_req k;
                    if (parse_keyframe_req(f.payload, f.h.payload_len, &k)) {
                        s.force_key |= k.cam_mask;
                        send_ack(s, PL_MSG_KEYFRAME_REQ, f.h.seq, PL_ST_OK);
                        char kl[40];
                        snprintf(kl, sizeof kl, "keyframe-req mask=%u", k.cam_mask);
                        say(kl);
                    }
                    break;
                }
                default: break;
            }
        }
    }

    // ---- RT transmit --------------------------------------------------------------------------------------------
    void rt_tx(Session& s) {
        std::vector<uint8_t> buf(PL_MAX_MSG_RT_IN + 64);
        while (!s.stop && s.tp->connected()) {
            const size_t n = s.rtq.pop_frame(buf.data(), buf.size(), 100);
            if (!n) continue;
            const int dt = drop_type.load();
            if (dt >= 0 && drop_left.load() > 0 && (dt == 0xFFFF || dt == rd16(buf.data() + 6))) { drop_left--; continue; }  // seq already taken: a gap
            if (s.tp->send(Ep::RtIn, buf.data(), n, 1000) < 0 && !s.tp->connected()) break;  // the transport stamps t_tx
        }
    }

    // ---- bulk ---------------------------------------------------------------------------------------------------
    void bulk_tx(Session& s) {
        std::vector<uint8_t> buf(PL_MAX_MSG_BULK_IN + 64);
        while (!s.stop && s.tp->connected()) {
            std::pair<uint16_t, std::vector<uint8_t>> sd;
            bool have = false;
            {
                std::lock_guard<std::mutex> lk(s.sidemu);
                if (!s.side.empty()) { sd = std::move(s.side.front()); s.side.pop_front(); have = true; }
            }
            size_t n = 0;
            if (have) n = frame_encode(buf.data(), buf.size(), sd.first, s.vq.take_seq(), sd.second.data(), sd.second.size());
            else n = s.vq.pop_frame(buf.data(), buf.size(), 2);
            if (!n && !have) {   // a grey picture goes only when neither the side queue nor the video queue holds anything
                std::vector<uint8_t> g;
                {
                    std::lock_guard<std::mutex> lk(s.greymu);
                    for (auto& slot : s.grey_slot)
                        if (!slot.empty()) { g.swap(slot); break; }
                }
                if (!g.empty()) {
                    n = frame_encode(buf.data(), buf.size(), PL_MSG_GREY_PIC, s.vq.take_seq(), g.data(), g.size());
                    if (s.tp->send(Ep::BulkIn, buf.data(), n, 5000) < 0 && !s.tp->connected()) break;
                    continue;
                }
            }
            if (!n) continue;
            if (!have && drop_au_left.load() > 0) { drop_au_left--; continue; }
            if (s.tp->send(Ep::BulkIn, buf.data(), n, 5000) < 0 && !s.tp->connected()) break;
        }
    }

    void bw_report(Session& s, uint8_t dir, uint32_t ok, uint32_t bad, uint32_t missing, uint64_t bytes, uint64_t elapsed) {
        pl_bw_report r = {};
        r.struct_version = 1; r.direction = dir; r.chunks_ok = ok; r.chunks_bad = bad; r.chunks_missing = missing; r.bytes = bytes; r.elapsed_ns = elapsed;
        side_push(s, PL_MSG_BW_REPORT, &r, sizeof r);
    }

    void bw_generate(Session& s, pl_bw_start b) {
        const uint64_t t0 = static_cast<uint64_t>(clk->now_ns());
        uint64_t bytes = 0;
        std::vector<uint8_t> pl(b.chunk_bytes);
        for (uint32_t i = 0; i < b.chunk_count && !s.stop; i++) {
            pl_bw_data d = {};
            d.struct_version = 1; d.chunk_index = i;
            memcpy(pl.data(), &d, sizeof d);
            bw_fill(b.pattern, i, pl.data() + sizeof d, b.chunk_bytes - sizeof d);
            while (!s.stop) { std::lock_guard<std::mutex> lk(s.sidemu); if (s.side.size() < 4) break; std::this_thread::sleep_for(std::chrono::microseconds(200)); }
            side_push(s, PL_MSG_BW_DATA, pl.data(), pl.size());
            bytes += b.chunk_bytes;
        }
        while (!s.stop) { { std::lock_guard<std::mutex> lk(s.sidemu); if (s.side.empty()) break; } std::this_thread::sleep_for(std::chrono::milliseconds(1)); }
        bw_report(s, PL_BW_DEV_TO_HOST, b.chunk_count, 0, 0, bytes, static_cast<uint64_t>(clk->now_ns()) - t0);
    }

    void on_bulk_frame(Session& s, const Frame& f) {
        switch (f.h.msg_type) {
            case PL_MSG_LOOPBACK_REQ: side_push(s, PL_MSG_LOOPBACK_RSP, f.payload, f.h.payload_len); break;
            case PL_MSG_BW_START: {
                pl_bw_start b;
                if (!parse_fixed(f.payload, f.h.payload_len, &b) || b.chunk_bytes < sizeof(pl_bw_data) || b.chunk_bytes > PL_MAX_MSG_BULK_IN - 64) {
                    send_ack(s, PL_MSG_BW_START, f.h.seq, PL_ST_BAD_ARG);
                    break;
                }
                send_ack(s, PL_MSG_BW_START, f.h.seq, PL_ST_OK);
                if (b.direction == PL_BW_DEV_TO_HOST) s.workers.emplace_back([this, &s, b] { bw_generate(s, b); });
                else { s.bw = b; s.bw_active = true; s.bw_next = s.bw_ok = s.bw_bad = s.bw_missing = 0; s.bw_bytes = s.bw_t0 = s.bw_t1 = 0; }
                break;
            }
            case PL_MSG_BW_DATA: {
                pl_bw_data d;
                if (!s.bw_active || !parse_fixed(f.payload, f.h.payload_len, &d)) break;
                const uint64_t now = static_cast<uint64_t>(clk->now_ns());
                if (!s.bw_t0) s.bw_t0 = now;
                s.bw_t1 = now;
                if (d.chunk_index > s.bw_next) s.bw_missing += d.chunk_index - s.bw_next;
                s.bw_next = d.chunk_index + 1;
                bool ok = f.h.payload_len == s.bw.chunk_bytes;
                if (ok && (s.bw.flags & PL_BW_F_VERIFY)) ok = bw_check(s.bw.pattern, d.chunk_index, f.payload + sizeof d, f.h.payload_len - sizeof d);
                if (ok) { s.bw_ok++; s.bw_bytes += f.h.payload_len; } else s.bw_bad++;
                if (d.chunk_index + 1 >= s.bw.chunk_count) {
                    s.bw_active = false;
                    bw_report(s, PL_BW_HOST_TO_DEV, s.bw_ok, s.bw_bad, s.bw_missing + (s.bw_next < s.bw.chunk_count ? s.bw.chunk_count - s.bw_next : 0), s.bw_bytes, s.bw_t1 - s.bw_t0);
                }
                break;
            }
            default: break;
        }
    }

    // ---- synthetic data -----------------------------------------------------------------------------------------
    // Access unit content: Annex-B NAL prefixes (parameter sets + IDR for a keyframe) then bytes (i*31 + frame_id).
    static size_t make_au(uint8_t* au, size_t len, bool key, uint8_t codec, uint32_t fid) {
        static const uint8_t h265_key[] = {0, 0, 0, 1, 0x40, 1, 0xAA, 0xBB, 0, 0, 0, 1, 0x42, 1, 0xCC, 0xDD, 0, 0, 0, 1, 0x44, 1, 0xEE, 0xFF, 0, 0, 0, 1, 0x26, 1};
        static const uint8_t h265_p[] = {0, 0, 0, 1, 0x02, 1};
        static const uint8_t h264_key[] = {0, 0, 0, 1, 0x67, 0xAA, 0xBB, 0, 0, 0, 1, 0x68, 0xCC, 0, 0, 0, 1, 0x65, 0x88};
        static const uint8_t h264_p[] = {0, 0, 0, 1, 0x41, 0x9A};
        const uint8_t* hd = codec == PL_CODEC_H264 ? (key ? h264_key : h264_p) : (key ? h265_key : h265_p);
        const size_t hn = codec == PL_CODEC_H264 ? (key ? sizeof h264_key : sizeof h264_p) : (key ? sizeof h265_key : sizeof h265_p);
        if (len < hn) len = hn;
        memcpy(au, hd, hn);
        for (size_t i = hn; i < len; i++) au[i] = static_cast<uint8_t>(i * 31 + fid);
        return len;
    }

    void generator(Session& s) {
        pl_config c;
        int64_t next_frame[2] = {0, 0}, next_imu = 0, last_health = INT64_MIN;
        uint32_t frame_id[2] = {0, 0}, au_seq[2] = {0, 0}, frames_since_key[2] = {1u << 30, 1u << 30}, batch_seq = 0, tick = 1000;
        uint32_t my_epoch = epoch.load();
        int64_t active_since = 0;
        bool was_active = false;
        std::vector<uint8_t> pl(65536), au(PL_MAX_MSG_BULK_IN - PL_HDR_SIZE - 1 - sizeof(pl_video_au)), payload;
        struct Late { int64_t due; uint16_t type; std::vector<uint8_t> data; };
        std::deque<Late> late;   // the frame messages held back by rt-late
        auto frame_push = [&](Session& ss_, uint16_t type, const void* p, size_t n) {
            const int ms = rt_late_ms.load();
            if (ms <= 0 && late.empty()) { rt_push(ss_, type, p, n); return; }
            const uint8_t* b = static_cast<const uint8_t*>(p);
            late.push_back({clk->now_ns() + static_cast<int64_t>(ms) * 1000000, type, std::vector<uint8_t>(b, b + n)});   // behind earlier ones: order kept
        };
        int64_t last_outline_status = INT64_MIN, last_outline_line = INT64_MIN;
        while (!s.stop && s.tp->connected()) {
            while (!late.empty() && late.front().due <= clk->now_ns()) { rt_push(s, late.front().type, late.front().data.data(), late.front().data.size()); late.pop_front(); }
            if (epoch.load() != my_epoch) {  // the pod process restarted: counters start again
                my_epoch = epoch.load();
                frame_id[0] = frame_id[1] = au_seq[0] = au_seq[1] = batch_seq = 0;
                frames_since_key[0] = frames_since_key[1] = 1u << 30;
                tick = 1000;
                active_since = 0;
            }
            const int64_t now = clk->now_ns();
            uint8_t st;
            uint32_t faults;
            {
                std::lock_guard<std::mutex> lk(s.mu);
                if (opt.host_silence_ms > 0 && s.state == PL_STATE_ACTIVE && base.now_ns() - s.last_host_ns.load() > opt.host_silence_ms * 1000000ll) {
                    s.rtq.reset(); s.vq.reset();   // podd flushes its transmit queues here: nothing older follows the STANDBY report
                    leave_to(s, PL_STATE_STANDBY);
                    say("host-silent");
                }
                c = s.cfg; st = s.state; faults = s.fault_bits;
            }
            const bool active = st == PL_STATE_ACTIVE;
            if (was_active && !active) grey_clear(s);
            was_active = active;
            if (!active) active_since = 0;
            else if (!active_since) { active_since = now; next_frame[0] = now + 5000000; next_frame[1] = now + 5000000 + 1000000000 / c.cam_fps / 2; next_imu = now + 10000000; }
            const uint8_t cams = cameras_running(c);
            if (active) {
                for (unsigned cam = 0; cam < 2; cam++) {
                    if (!(cams & (1u << cam)) || now < next_frame[cam]) continue;
                    next_frame[cam] += 1000000000ll / c.cam_fps;
                    const uint32_t fid = ++frame_id[cam];
                    const int64_t t_sof = now - 12000000, t_isp = now;
                    pl_frame_meta m = {};
                    m.struct_version = 1; m.cam = static_cast<uint8_t>(cam); m.flags = PL_META_AE_CONVERGED; m.frame_id = fid;
                    m.t_sof_ns = static_cast<uint64_t>(t_sof); m.t_isp_ns = static_cast<uint64_t>(t_isp); m.exposure_us = 8000; m.gain_q8 = 512;
                    m.width = 1920; m.height = 1080;
                    uint8_t mb[64];
                    frame_push(s, PL_MSG_FRAME_META, mb, build_frame_meta(mb, sizeof mb, m));
                    const bool ml = (c.ml_cam_mask & (1u << cam)) && (fid % c.ml_every == 0);
                    if (ml && (c.streams & PL_STREAM_DET)) {
                        if (skip_det.load() > 0) skip_det--;
                        else {
                            DetBuilder b(pl.data(), pl.size(), static_cast<uint8_t>(cam), fid, 0xFA4E0001u, static_cast<uint64_t>(t_sof),
                                         static_cast<uint64_t>(clk->now_ns()), c.det_dedup ? PL_DET_DEDUP : 0);
                            for (int i = 0; i < opt.det_count && i < c.det_max; i++) {
                                pl_det d = {};
                                d.score = 0.9f - 0.01f * static_cast<float>(i); d.cls = static_cast<uint8_t>(i % 5);
                                for (int k = 0; k < 5; k++) { d.kp[k][0] = static_cast<float>(100 + 10 * i + k); d.kp[k][1] = static_cast<float>(200 + k); d.kp[k][2] = 1.0f; }
                                b.add(d);
                            }
                            frame_push(s, PL_MSG_DET, pl.data(), b.finish());
                        }
                    }
                    if (ml && (c.streams & PL_STREAM_LANE)) {
                        if (skip_lane.load() > 0) skip_lane--;
                        else {
                            LaneBuilder b(pl.data(), pl.size(), static_cast<uint8_t>(cam), fid, 0xFA4E0002u, static_cast<uint64_t>(t_sof),
                                          static_cast<uint64_t>(clk->now_ns()));
                            std::vector<pl_lane_pt> pts(static_cast<size_t>(opt.lane_pts));
                            for (int line = 0; line < opt.lane_lines; line++) {
                                for (int k = 0; k < opt.lane_pts; k++) { pts[static_cast<size_t>(k)].x = static_cast<float>(100 * line + k); pts[static_cast<size_t>(k)].y = static_cast<float>(1000 - 10 * k); }
                                b.add_line(line == 6 ? PL_LANE_ROAD_EDGE : PL_LANE_LANE, 0, 0.8f, pts.data(), static_cast<unsigned>(opt.lane_pts));
                            }
                            frame_push(s, PL_MSG_LANE, pl.data(), b.finish());
                        }
                    }
                    if (c.streams & (1u << cam)) {
                        const bool key = !opt.no_key && (frames_since_key[cam] >= c.video_gop || (s.force_key & (1u << cam)));
                        if (key) { frames_since_key[cam] = 0; s.force_key &= static_cast<uint8_t>(~(1u << cam)); }
                        frames_since_key[cam]++;
                        const size_t want = opt.au_bytes ? opt.au_bytes : static_cast<size_t>(c.video_kbps[cam]) * 125u / c.cam_fps * (key && c.video_gop > 1 ? 6u : 1u);
                        const size_t len = make_au(au.data(), std::min(want, au.size()), key, c.video_codec, fid);
                        pl_video_au h = {};
                        h.cam = static_cast<uint8_t>(cam); h.codec = c.video_codec; h.flags = static_cast<uint16_t>(key ? PL_AU_KEY | PL_AU_PARAMS : 0); h.frame_id = fid;
                        h.au_seq = ++au_seq[cam]; h.t_sof_ns = static_cast<uint64_t>(t_sof); h.t_enc_ns = static_cast<uint64_t>(clk->now_ns());
                        h.width = 1920; h.height = 1080;
                        payload.resize(sizeof h + len);
                        build_video_au(payload.data(), payload.size(), h, au.data(), len);
                        s.vq.push(payload.data(), payload.size());
                    }
                    grey_frame(s, c, cam, fid, static_cast<uint64_t>(t_sof));
                }
                if ((c.streams & PL_STREAM_IMU) && now >= next_imu) {
                    next_imu += static_cast<int64_t>(c.imu_batch_ms) * 1000000;
                    pl_imu_hdr h = {};
                    h.gyro_fs = c.imu_gyro_fs; h.accel_fs = c.imu_accel_fs; h.batch_seq = batch_seq++;
                    h.tick_period_ps = 21180000; h.group_delay_us = 800;
                    const uint32_t n = c.imu_odr_hz * c.imu_batch_ms / 1000u;
                    const uint32_t step = static_cast<uint32_t>(1e12 / c.imu_odr_hz / 21180000.0);
                    h.tick_int = tick + n * step;
                    h.t_int_ns = static_cast<uint64_t>(now - 20000);
                    uint8_t ib[1024];
                    ImuBuilder ib_(ib, sizeof ib, h);
                    for (uint32_t i = 0; i < n; i++) { pl_imu_rec r = {}; r.tick = tick + (i + 1) * step; r.accel[2] = 4096; ib_.add(r); }
                    tick += n * step;
                    rt_push(s, PL_MSG_IMU, ib, ib_.finish());
                }
            }
            // like podd (emit_health): the period of the CURRENT state, from the last HEALTH, so the first ACTIVE HEALTH follows
            // the switch by at most 1 s (a 5 s STANDBY gap must not outlive the comma's 4 s clock map)
            if (last_health == INT64_MIN || now - last_health >= (active ? 1000000000ll : opt.health_ms * 1000000ll)) {
                last_health = now;
                pl_health h = {};
                h.struct_version = 1; h.state = st; h.fault_bits = faults; h.usb_speed = 3; h.uptime_s = static_cast<uint32_t>(now / 1000000000ll);
                h.cpu_temp_c10 = static_cast<int16_t>(temp_c10.load());
                h.throttle_level = static_cast<uint8_t>(hot() ? 3 : temp_c10.load() >= 1000 ? 2 : temp_c10.load() >= 950 ? 1 : 0); h.mem_available_kb = 600000; h.cam_fps_c10[0] = h.cam_fps_c10[1] = static_cast<uint16_t>(c.cam_fps * 10);
                if (offers_grey()) h.reserved[0] = grey_status.load() == PL_GREY_SWITCHED_OFF ? PL_GREY_HEALTH_OFF : PL_GREY_HEALTH_READY;
                const RtQueueStats rs = s.rtq.stats();
                for (int i = 0; i < 5; i++) h.rt_dropped[i] = rs.dropped[i];
                h.crc_errors = static_cast<uint32_t>(s.tp->stats(Ep::RtOut).bad_frames + s.tp->stats(Ep::BulkOut).bad_frames);
                uint8_t hb[128];
                rt_push(s, PL_MSG_HEALTH, hb, build_health(hb, sizeof hb, h));
            }
            outline_tick(s, &last_outline_status, &last_outline_line);
            std::this_thread::sleep_for(std::chrono::microseconds(500));
        }
    }

    // A pod process restart: new session id, flushed queues, endpoint sequences from 0, STANDBY, a new clock origin.
    void restart_pod(int64_t clock_jump_ns) {
        Session* s = ss;
        if (!s) return;
        session_id = session_id.load() + 1;
        epoch++;
        if (clock_jump_ns) clock_step(clock_jump_ns);
        else truth_line("S %lld %lld\n", static_cast<long long>(base.now_ns()), 0LL);
        {
            std::lock_guard<std::mutex> lk(s->mu);
            s->cfg = config_default(); s->state = PL_STATE_STANDBY; s->have_seq = false; s->applied_seq = 0; s->have_host = false; s->heat_fault = false; s->fault_bits = 0;
        }
        s->rtq.reset();
        s->vq.reset();
        grey_clear(*s);
        for (int i = 0; i < 2; i++) grey_sent[i] = grey_given_up[i] = 0;
        grey_status = PL_GREY_PICTURE;   // the switch-off lasts until the pod program restarts
        send_hello(*s);
    }

    // ---- one connection, start to finish -------------------------------------------------------------------------
    // Returns false when the pod should exit.
    bool serve() {
        std::string err;
        Session s;
        s.tp = UnixTransport::listen(opt.socket, *clk, &err);
        if (!s.tp) { fprintf(stderr, "fakepod: %s\n", err.c_str()); return false; }
        apply_faults(s);
        if (opt.beat_us > 0) {   // the beat's value at phase 0 from the first write: the loop below sets it only at its first 20 ms pass
            s.tp->faults().delay_ns = base_delay_ns.load() + opt.beat_us * 500;
            down_extra_ns = opt.down_delay_us * 1000 + opt.beat_us * 500;
        }
        say("READY");
        bool accepted = false;
        while (!quit && !(accepted = s.tp->accept(200))) {}
        if (!accepted) return false;
        say("CONNECTED");
        ss = &s;
        outline_ctx_ns = INT64_MIN;   // a context belongs to the session it was sent in
        {
            std::lock_guard<std::mutex> lk(s.mu);
            s.fault_bits = kept_faults;
            apply_temp(s);   // the over-temperature bit follows the temperature, as after podd's link_disable
        }
        send_hello(s);
        std::thread t1([&] { rt_rx(s); }), t2([&] { rt_tx(s); }), t3([&] { bulk_tx(s); }), t5([&] { generator(s); });
        const int64_t t_start = base.now_ns();
        bool stepped = false, beat_on = opt.beat_us > 0;
        while (s.tp->connected() && !quit) {
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
            const int64_t el = base.now_ns() - t_start;
            if (opt.seconds > 0 && static_cast<double>(el) > opt.seconds * 1e9) { quit = true; break; }
            if (!stepped && opt.step_at_ms >= 0 && el > opt.step_at_ms * 1000000ll) { clock_step(opt.step_ns); stepped = true; }
            if (beat_on) {  // a slow common-mode delay pattern on both directions
                const double ph = 2.0 * M_PI * static_cast<double>(el) / (static_cast<double>(opt.beat_ms) * 1e6);
                const int64_t extra = static_cast<int64_t>(static_cast<double>(opt.beat_us) * 1000.0 * (0.5 + 0.5 * sin(ph)));
                s.tp->faults().delay_ns = base_delay_ns.load() + extra;
                down_extra_ns = opt.down_delay_us * 1000 + extra;
            }
            bool unpaired;
            { std::lock_guard<std::mutex> lk(s.mu); unpaired = !s.have_host; }
            if (unpaired && base.now_ns() - s.last_hello_ns.load() >= 1000000000ll) send_hello(s);   // unpaired: one HELLO at least every second
            apply_faults(s);
        }
        s.stop = true;
        ss = nullptr;
        { std::lock_guard<std::mutex> lk(s.mu); kept_faults = s.fault_bits; }
        s.rtq.close();
        s.vq.close();
        s.tp->close();
        t1.join(); t2.join(); t3.join(); t5.join();
        for (auto& w : s.workers) w.join();
        say("DISCONNECTED");
        return !quit && !opt.once;
    }
    void apply_faults(Session& s) {
        if (opt.beat_us <= 0) s.tp->faults().delay_ns = base_delay_ns.load();
        s.tp->faults().jitter_ns = base_jitter_ns.load();
        s.tp->faults().corrupt_ppm = corrupt_ppm.load();
    }

    // ---- stdin commands -------------------------------------------------------------------------------------------
    void command(const std::string& line) {
        char cmd[32] = {};
        long long a = 0, b = 0, c = 0;
        const int n = sscanf(line.c_str(), "%31s %lli %lli %lli", cmd, &a, &b, &c);
        if (n < 1) return;
        const std::string k = cmd;
        if (k == "factory") {   // factory MODE: what the next HELLO says (see fill_factory); then "disconnect" / "restart" to have it sent
            char mode[32] = {};
            if (sscanf(line.c_str(), "%*s %31s", mode) != 1) { fprintf(stderr, "fakepod: factory needs a mode\n"); return; }
            std::lock_guard<std::mutex> lk(fmu);
            fmode = mode;
            say("ok factory");
            return;
        }
        if (k == "outline") {
            outline_unasked = true;
            say("ok outline");
            return;
        }
        if (k == "grey") {
            char what[16] = {}, arg[16] = {};
            const int m = sscanf(line.c_str(), "%*s %15s %15s", what, arg);
            const std::string w = what;
            if (w == "status" && m == 2) grey_status = atoi(arg);
            else if (w == "drop" && m == 2) grey_drop = atoi(arg);
            else if (w == "bad" && m == 2) { std::lock_guard<std::mutex> lk(greybad_mu); grey_bad = arg; }
            else if (w == "unasked") grey_unasked = m == 2 ? atoi(arg) : 0;
            else { fprintf(stderr, "fakepod: bad command '%s'\n", line.c_str()); return; }
            say("ok grey");
            return;
        }
        Session* s = ss;
        if (k == "delay" && n >= 2) { base_delay_ns = a * 1000; base_jitter_ns = n >= 3 ? b * 1000 : 0; }
        else if (k == "down" && n >= 2) down_extra_ns = a * 1000;
        else if (k == "corrupt" && n >= 2) corrupt_ppm = static_cast<uint32_t>(a);
        else if (k == "stall" && n >= 2) { if (s) s->tp->stall_ms(static_cast<int>(a)); }
        else if (k == "disconnect") { if (s) s->tp->disconnect(); }
        else if (k == "step" && n >= 2) clock_step(a);
        else if (k == "restart") restart_pod(n >= 2 ? a : 0);
        else if (k == "drop" && n >= 3) { drop_left = static_cast<int>(b); drop_type = static_cast<int>(a); }
        else if (k == "drop-au" && n >= 2) drop_au_left = static_cast<int>(a);
        else if (k == "skip-det" && n >= 2) skip_det = static_cast<int>(a);
        else if (k == "rt-late" && n >= 2) rt_late_ms = static_cast<int>(a);
        else if (k == "skip-lane" && n >= 2) skip_lane = static_cast<int>(a);
        else if (k == "reject" && n >= 2) { reject_status = n >= 3 ? static_cast<int>(b) : PL_ST_BAD_ARG; reject_off = n >= 4 ? static_cast<int>(c) : 12; reject_left = static_cast<int>(a); }
        else if (k == "standby") {
            standby_left = n >= 2 ? static_cast<int>(a) : 0;
            if (s) { std::lock_guard<std::mutex> lk(s->mu); leave_to(*s, PL_STATE_STANDBY); }
        }
        else if (k == "active") {
            if (s) { std::lock_guard<std::mutex> lk(s->mu); s->cfg.mode = PL_MODE_ACTIVE; s->state = PL_STATE_ACTIVE; s->last_host_ns = base.now_ns(); send_config_state(*s, CfgCheck()); }
        }
        else if (k == "fault") {
            if (s) { std::lock_guard<std::mutex> lk(s->mu); s->fault_bits |= n >= 2 ? static_cast<uint32_t>(a) : static_cast<uint32_t>(PL_FAULT_OVERTEMP); s->heat_fault = n < 2; leave_to(*s, PL_STATE_FAULT); }
        }
        else if (k == "ignore-clear" && n >= 2) ignore_clear = static_cast<int>(a);
        else if (k == "temp" && n >= 2) {
            temp_c10 = static_cast<int>(a);
            if (s) { std::lock_guard<std::mutex> lk(s->mu); apply_temp(*s); }
        }
        else if (k == "pairstats") {
            const int64_t mn = pair_counters.min_width.load();
            printf("PAIRSTATS written=%llu skipped=%llu min_ns=%lld max_ns=%lld\n", static_cast<unsigned long long>(pair_counters.written.load()),
                   static_cast<unsigned long long>(pair_counters.skipped.load()), static_cast<long long>(mn == INT64_MAX ? -1 : mn),
                   static_cast<long long>(pair_counters.max_width.load()));
            fflush(stdout);
        }
        else if (k == "quit") { quit = true; if (s) s->tp->close(); }
        else { fprintf(stderr, "fakepod: bad command '%s'\n", line.c_str()); return; }
        say(("ok " + k).c_str());
    }
};

bool parse_args(int argc, char** argv, Options* o) {
    for (int i = 1; i < argc; i++) {
        const std::string a = argv[i];
        auto val = [&](const char* name, std::string* out) {
            if (a == name && i + 1 < argc) { *out = argv[++i]; return true; }
            return false;
        };
        std::string v;
        if (val("--socket", &o->socket) || val("--truth-file", &o->truth_file) || val("--serial", &o->serial)) continue;
        if (val("--factory", &o->factory)) continue;
        if (val("--no-key", &v)) { o->no_key = v != "0"; continue; }
        if (val("--host-silence-ms", &v)) { o->host_silence_ms = atoll(v.c_str()); continue; }
        if (val("--health-ms", &v)) { o->health_ms = atoll(v.c_str()); continue; }
        if (val("--thermal-guard", &v)) { o->thermal_guard = v != "0"; continue; }
        if (val("--session-id", &v)) { o->session_id = static_cast<uint32_t>(strtoul(v.c_str(), nullptr, 0)); continue; }
        if (val("--proto-version", &v)) { o->proto_version = static_cast<unsigned>(strtoul(v.c_str(), nullptr, 0)); continue; }
        if (val("--proto-minor", &v)) { o->proto_minor = static_cast<unsigned>(strtoul(v.c_str(), nullptr, 0)); continue; }
        if (val("--au-bytes", &v)) { o->au_bytes = static_cast<size_t>(strtoull(v.c_str(), nullptr, 0)); continue; }
        if (val("--features", &v)) { o->features = static_cast<uint32_t>(strtoul(v.c_str(), nullptr, 16)); continue; }
        if (val("--offset-ns", &v)) { o->offset_ns = atoll(v.c_str()); continue; }
        if (val("--drift-ppm", &v)) { o->drift_ppm = atof(v.c_str()); continue; }
        if (val("--delay-us", &v)) { o->delay_us = atoll(v.c_str()); continue; }
        if (val("--jitter-us", &v)) { o->jitter_us = atoll(v.c_str()); continue; }
        if (val("--down-delay-us", &v)) { o->down_delay_us = atoll(v.c_str()); continue; }
        if (val("--beat-us", &v)) { o->beat_us = atoll(v.c_str()); continue; }
        if (val("--beat-ms", &v)) { o->beat_ms = atoll(v.c_str()); continue; }
        if (val("--seconds", &v)) { o->seconds = atof(v.c_str()); continue; }
        if (val("--step-at-ms", &v)) { o->step_at_ms = atoll(v.c_str()); continue; }
        if (val("--step-ns", &v)) { o->step_ns = atoll(v.c_str()); continue; }
        if (val("--corrupt-ppm", &v)) { o->corrupt_ppm = static_cast<uint32_t>(atoll(v.c_str())); continue; }
        if (val("--det-count", &v)) { o->det_count = atoi(v.c_str()); continue; }
        if (val("--lane-lines", &v)) { o->lane_lines = atoi(v.c_str()); continue; }
        if (val("--lane-pts", &v)) { o->lane_pts = atoi(v.c_str()); continue; }
        if (a == "--once") { o->once = true; continue; }
        fprintf(stderr, "fakepod: unknown option %s\n", a.c_str());
        return false;
    }
    return !o->socket.empty();
}

}  // namespace

int main(int argc, char** argv) {
    Pod pod;
    if (!parse_args(argc, argv, &pod.opt)) {
        fprintf(stderr, "usage: fakepod --socket PREFIX [--serial S] [--session-id N] [--offset-ns N] [--drift-ppm P] [--delay-us N] [--jitter-us N]\n"
                        "               [--down-delay-us N] [--beat-us A --beat-ms T] [--seconds S] [--truth-file F] [--step-at-ms T --step-ns N]\n"
                        "               [--corrupt-ppm N] [--proto-minor N] [--au-bytes N] [--features HEX] [--det-count N] [--lane-lines N] [--lane-pts N] [--once] [--host-silence-ms N] [--health-ms N] [--thermal-guard 0|1]\n");
        return 2;
    }
    const int64_t origin = pod.base.now_ns();
    pod.clk.reset(new SkewClock(pod.base, origin + pod.opt.offset_ns, pod.opt.drift_ppm));
    pod.session_id = pod.opt.session_id;
    pod.fmode = pod.opt.factory;
    pod.base_delay_ns = pod.opt.delay_us * 1000;
    pod.base_jitter_ns = pod.opt.jitter_us * 1000;
    pod.down_extra_ns = pod.opt.down_delay_us * 1000;
    pod.corrupt_ppm = pod.opt.corrupt_ppm;
    if (!pod.opt.truth_file.empty()) {  // theta(t) = offset + drift * (t - t_origin), t in comma CLOCK_MONOTONIC_RAW time; "P raw boot width" lines map RAW to BOOTTIME
        pod.truth = fopen(pod.opt.truth_file.c_str(), "w");
        if (pod.truth) {
            char hdr[128];
            rawboot::format_header(hdr, sizeof hdr, static_cast<long long>(origin), static_cast<long long>(pod.opt.offset_ns), pod.opt.drift_ppm);
            pod.truth_raw(hdr);
        }
    }
    if (pod.truth) {   // dense (RAW, BOOTTIME) pairs every 20 ms: the narrowest bracket of 16 readings, written with its width (rawboot.hpp)
        long long infl_lo = 0, infl_hi = 0;   // test rig only: FAKEPOD_INFLATE_BRACKET_NS="LO,HI" emulates a slow clock source (the comma 4)
        if (const char* e = getenv("FAKEPOD_INFLATE_BRACKET_NS")) {
            if (sscanf(e, "%lld,%lld", &infl_lo, &infl_hi) != 2 || infl_lo < 0 || infl_hi < infl_lo) {
                fprintf(stderr, "fakepod: bad FAKEPOD_INFLATE_BRACKET_NS '%s' (want LO,HI in ns)\n", e);
                return 2;
            }
        }
        std::thread([&pod, infl_lo, infl_hi] {
            uint64_t rng = 0x9E3779B97F4A7C15ull;
            auto spin = [&pod](int64_t ns) { const int64_t t0 = pod.base.now_ns(); while (pod.base.now_ns() - t0 < ns) {} };
            auto extra = [&]() -> int64_t {
                if (infl_hi <= 0) return 0;
                rng ^= rng << 13; rng ^= rng >> 7; rng ^= rng << 17;
                return infl_lo + static_cast<int64_t>(rng % static_cast<uint64_t>(infl_hi - infl_lo + 1));
            };
            for (;;) {
                const rawboot::Pair pr = rawboot::best_pair([&pod] { return pod.base.now_ns(); }, [&] {
                    const int64_t d = extra();
                    spin(d / 2);
                    const int64_t b = pod.boot.now_ns();
                    spin(d - d / 2);
                    return b;
                });
                pod.pair_counters.note(pr);
                if (pr.ok) {
                    char ln[128];
                    rawboot::format_pair(ln, sizeof ln, pr);
                    pod.truth_raw(ln);
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(20));
            }
        }).detach();
    }
    std::thread cmd([&] {
        char line[256];
        while (fgets(line, sizeof line, stdin)) pod.command(line);
    });
    cmd.detach();
    while (!pod.quit && pod.serve()) {}
    fflush(stdout);
    _exit(0);  // the detached stdin reader may still be blocked in fgets
}
