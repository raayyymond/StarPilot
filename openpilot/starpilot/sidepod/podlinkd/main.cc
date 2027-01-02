// podlinkd: comma-side daemon of the pod link (docs/POD_LINK_DESIGN.md). Owns the USB (or, for benches and tests,
// Unix-socket) links to up to two side pods, converts their time stamps to the comma clock, publishes
// podLinkState / podFrame / podDetections / podLanes / podImu / podEncodeIdx and records the pod video.
//
//   podlinkd [--transport usb | --transport unix:/prefix[,unix:/prefix2]] [--record-dir DIR] [--log-root DIR]
//            [--check-prefs FILE (judge a preferences document, print valid|invalid, exit)] [--calibration-dir DIR] [--no-realtime] [--fault-write-delay-ms N]
//
// Threads: main (settings, discovery, 2 Hz podLinkState), one link thread per pod (which owns that pod's transport
// event thread), one recorder (disk) thread.
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/timex.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <memory>
#include <string>
#include <tuple>
#include <vector>

#include "common/hardware/hw.h"
#include "common/params.h"
#include "common/swaglog.h"
#include "common/timing.h"
#include "grey.h"
#include "outline.h"
#include "link.h"
#include "prefs.h"
#include "publisher.h"
#include "recorder.h"
#include "usbev.h"
#include "release_args.h"
#ifdef PL_WITH_LIBUSB
#include "../link/transport_usb.hpp"
#endif

using namespace podlinkd;

namespace {

std::atomic<bool> g_stop{false};
void on_signal(int) { g_stop = true; }

bool parse_args(int argc, char** argv, Options* o) {
    for (int i = 1; i < argc; i++) {
        const std::string a = argv[i];
        auto val = [&](std::string* out) { if (i + 1 >= argc) return false; *out = argv[++i]; return true; };
        std::string v;
        if (refused_in_release(a)) { fprintf(stderr, "podlinkd: %s is a development option, not available in a release\n", a.c_str()); return false; }
        if (a == "--transport") { if (!val(&o->transport)) return false; }
        else if (a == "--record-dir") { if (!val(&o->record_dir)) return false; }
        else if (a == "--log-root") { if (!val(&o->log_root)) return false; }
        else if (a == "--calibration-dir") { if (!val(&o->calibration_dir)) return false; }
        else if (a == "--fault-write-delay-ms") { if (!val(&v)) return false; o->test_write_delay_ms = atoi(v.c_str()); }
        else if (a == "--fault-hold-bytes") { if (!val(&v)) return false; o->test_hold_bytes = atoi(v.c_str()); }
        else if (a == "--fault-clear-sends") { if (!val(&v)) return false; o->fault_clear_sends = atoi(v.c_str()); }
        else if (a == "--fault-no-xattr") o->test_no_xattr = true;
        else if (a == "--no-realtime") o->realtime = false;
        else if (a == "--usb-counters-ms") { if (!val(&v)) return false; o->usb_counters_ms = std::max(250, atoi(v.c_str())); }
        else if (a == "--test-overtemp-second-ms") { if (!val(&v)) return false; o->test_overtemp_second_ms = std::max(1, atoi(v.c_str())); }
        else if (a == "--check-prefs") { if (!val(&o->check_prefs)) return false; }
        else { fprintf(stderr, "podlinkd: unknown argument %s\n", a.c_str()); return false; }
    }
    return true;
}

std::vector<std::string> split_unix(const std::string& t) {
    std::vector<std::string> out;
    size_t pos = 0;
    while (pos < t.size()) {
        size_t c = t.find(',', pos);
        if (c == std::string::npos) c = t.size();
        const std::string item = t.substr(pos, c - pos);
        if (item.compare(0, 5, "unix:") == 0 && item.size() > 5) out.push_back(item.substr(5));
        pos = c + 1;
    }
    return out;
}

}  // namespace

int main(int argc, char** argv) {
    // Upload isolation (docs/POD_UPLOAD_ISOLATION.md, I3): a pod process carries SIDEPOD_PROC=1, set by the pod supervisor at exec. Without it
    // this daemon would log into the stock sink and be reported as a stock process, so it refuses before it opens anything (no files, no
    // sockets, no USB, no msgq), also for --check-prefs.
    {
        const char* marker = getenv(pod_isolation_gen::kEnv);   // "SIDEPOD_PROC"
        if (!marker || strcmp(marker, "1") != 0) {
            fprintf(stderr, "podlinkd: refusing to start without SIDEPOD_PROC=1 (it is started by the pod supervisor)\n");
            return 2;
        }
    }
    // swaglog prints WARNING and above with printf: to a file or a pipe stdio buffers 4 kB, so a warning ("session ended with N held
    // video unit(s)", a rejected config, a failed write) would reach the log long after it happened or not at all if the daemon is
    // killed. Line buffering makes each line visible at once.
    setvbuf(stdout, nullptr, _IOLBF, 0);
    Options opt;
    if (!parse_args(argc, argv, &opt)) return 2;
    if (!opt.check_prefs.empty()) {   // test hook: judge one preferences document with the daemon's own parser; prints valid / invalid
        FILE* f = fopen(opt.check_prefs.c_str(), "rb");
        if (!f) return 2;
        std::string raw;
        char buf[4096];
        size_t k;
        while ((k = fread(buf, 1, sizeof buf, f)) > 0) raw.append(buf, k);
        fclose(f);
        Prefs p;
        const bool ok = parse_prefs(raw, &p);
        printf("%s\n", ok ? "valid" : "invalid");
        return ok ? 0 : 1;
    }
    if (opt.log_root.empty()) opt.log_root = Path::log_root();
    usbev().open(opt.log_root);   // USB activity events go to podlogd (usbev.h)
    const bool use_usb = opt.transport == "usb";
    std::vector<std::string> prefixes;
    if (!use_usb) {
        prefixes = split_unix(opt.transport);
        if (prefixes.empty() || prefixes.size() > static_cast<size_t>(kMaxPods)) {
            fprintf(stderr, "podlinkd: --transport usb | unix:/path[,unix:/path2]\n");
            return 2;
        }
    }
#ifndef PL_WITH_LIBUSB
    if (use_usb) { fprintf(stderr, "podlinkd: built without USB support\n"); return 2; }
#endif
    struct sigaction sa = {};
    sa.sa_handler = on_signal;
    sigaction(SIGTERM, &sa, nullptr);
    sigaction(SIGINT, &sa, nullptr);
    signal(SIGPIPE, SIG_IGN);
    signal(SIGXFSZ, SIG_IGN);   // a file size limit (or quota) must come back as a write error, not kill the daemon

    Publisher pub;
    Recorder rec(opt, pub);
    SettingsHub hub;
    Publisher::Scratch scratch;
    Params params;

    // settings: the mode preference is polled every 100 ms (a mode change must reach the pod quickly: stop-fast item C1);
    // onroad state and route are polled every 500 ms as before. One poll of the preference = one plain file read of our own
    // key through Params::get (no lock, no write, no wake-up of other processes); the code base has no change notification
    // for params (only recorder.cc uses inotify, for its own folders), so polling is the mechanism.
    // A document that cannot be read or is invalid is a fault, never "off": the last good one stays (preferences.effective). Before the first good
    // one, the manager's copy in the pod root (preferences.remember; --log-root is that folder) stands in; with neither, everything is off.
    std::string last_raw = "\x01";
    PrefsFile last_file = PrefsFile::kAbsent;
    Prefs good;
    bool have_good = false;
    bool last_onroad = false, first = true;
    int64_t next_onroad = 0;
    std::string route;
    bool onroad_now = false;
    bool grey_on = false;   // the switch of the outline learner: only then is a pod asked for pictures (grey.h) and sent speed and
                            // context (outline.h); missing = off
    auto poll_settings = [&]() {
        std::string raw;
        const PrefsFile file = read_prefs_file(params.getParamPath("SidePodPreferences"), &raw);
        const int64_t t_now = static_cast<int64_t>(nanos_since_boot());
        if (first || t_now >= next_onroad) {
            onroad_now = params.get("IsOffroad") == "0";
            route = onroad_now ? params.get("CurrentRoute") : std::string();
            grey_on = params.get("SidePodOutlineLearner") == "1";
            next_onroad = t_now + 500000000;
        }
        const bool onroad = onroad_now;
        const std::string& r = route;
        if (first || raw != last_raw || file != last_file || onroad != last_onroad) {
            Settings s;
            if (file == PrefsFile::kAbsent || (file == PrefsFile::kRead && parse_prefs(raw, &s.prefs))) {
                good = s.prefs;
                have_good = true;
            } else {
                std::string copy;
                Prefs stored;
                if (!have_good && read_prefs_file(opt.log_root + "/prefs_last_good.json", &copy) == PrefsFile::kRead && parse_prefs(copy, &stored)) {
                    good = stored;
                    have_good = true;
                }
                s.prefs = good;
                if (first || raw != last_raw || file != last_file) {
                    LOGW("podlinkd: SidePodPreferences %s: keeping the last good ones (enabled=%d)",
                         file == PrefsFile::kRead ? "invalid" : "unreadable", static_cast<int>(good.enabled));
                }
            }
            s.onroad = onroad;
            hub.set(s);
            last_raw = raw;
            last_file = file;
            last_onroad = onroad;
            first = false;
        }
        rec.set_route(r);
    };
    poll_settings();
    rec.start();

    grey::Exchange grey_ex[kMaxPods];
    grey::Exchange* grey_slots[kMaxPods] = {&grey_ex[0], &grey_ex[1]};
    static_assert(kMaxPods == grey::Desk::kSlots, "one grey exchange per pod slot");
    grey::Desk desk(grey::folder_path(Path::openpilot_prefix()));
    // what an earlier run left behind
    if (!desk.clean()) LOGW("podlinkd: grey pictures off: their folder is not a folder of this user with mode 0700");
    outline::Exchange outline_ex[kMaxPods];
    outline::Exchange* outline_slots[kMaxPods] = {&outline_ex[0], &outline_ex[1]};
    static_assert(kMaxPods == outline::Desk::kSlots, "one outline exchange per pod slot");
    outline::Desk outline_desk(outline::folder_path(Path::openpilot_prefix()));
    if (!outline_desk.clean()) LOGW("podlinkd: the pod's outline is off: its folder is not a folder of this user with mode 0700");
    for (auto* e : outline_slots) e->set_on(grey_on);
    std::unique_ptr<PodLink> links[kMaxPods];
    int n_links = 0;
    for (const auto& p : prefixes) {
        links[n_links].reset(new PodLink(n_links, opt, hub, pub, rec, grey_ex[n_links], outline_ex[n_links]));
        links[n_links]->set_unix_prefix(p);
        links[n_links]->start();
        n_links++;
    }

    int64_t next_settings = 0, next_publish = 0, next_discovery = 0;
    std::vector<std::tuple<std::string, int, int>> listed;   // pod devices on the bus at the last discovery (serial, bus, address)
    uint32_t seen_change[kMaxPods] = {};
    while (!g_stop) {
        const int64_t now = static_cast<int64_t>(nanos_since_boot());
        if (now >= next_settings) { poll_settings(); next_settings = now + 100000000; }
#ifdef PL_WITH_LIBUSB
        if (use_usb && now >= next_discovery) {
            next_discovery = now + 1000000000;
            const auto devs = pl::UsbTransport::enumerate(PL_USB_VID, PL_USB_PID);
            {   // appear / gone / re-enumeration (a new bus address) of pod devices, from the bus listing
                std::vector<std::tuple<std::string, int, int>> now_set;
                for (const auto& d : devs) now_set.emplace_back(d.serial, d.bus, d.address);
                for (const auto& n : now_set)
                    if (std::find(listed.begin(), listed.end(), n) == listed.end())
                        usbev().emit(-1, "enum", usbev_fmt(",\"state\":\"appear\",\"serial\":%s,\"bus\":%d,\"addr\":%d", usbev_str(std::get<0>(n)).c_str(), std::get<1>(n), std::get<2>(n)));
                for (const auto& o : listed)
                    if (std::find(now_set.begin(), now_set.end(), o) == now_set.end())
                        usbev().emit(-1, "enum", usbev_fmt(",\"state\":\"gone\",\"serial\":%s,\"bus\":%d,\"addr\":%d", usbev_str(std::get<0>(o)).c_str(), std::get<1>(o), std::get<2>(o)));
                listed = now_set;
            }
            for (const auto& d : devs) {
                if (d.serial.empty()) continue;   // unreadable (permissions): cannot tell pods apart
                bool known = false;
                for (int i = 0; i < n_links; i++) known = known || links[i]->usb_serial() == d.serial;
                if (known) continue;
                if (n_links < kMaxPods) {
                    links[n_links].reset(new PodLink(n_links, opt, hub, pub, rec, grey_ex[n_links], outline_ex[n_links]));
                    links[n_links]->set_usb_serial(d.serial);
                    links[n_links]->start();
                    LOGW("podlinkd: pod %s on slot %d", d.serial.c_str(), n_links);
                    n_links++;
                } else {
                    // both slots belong to serials that are not here any more: the new pod takes the one down longest
                    int best = -1;
                    int64_t oldest = 0;
                    for (int i = 0; i < n_links; i++) {
                        const int64_t ds = links[i]->down_since_ns();
                        if (ds != 0 && now - ds > 10000000000ll && (best < 0 || ds < oldest)) { best = i; oldest = ds; }
                    }
                    if (best >= 0) { links[best]->retarget_usb(d.serial); LOGW("podlinkd: pod %s takes slot %d", d.serial.c_str(), best); }
                }
            }
        }
#else
        (void)next_discovery;
#endif
        bool changed = false;   // a link reported a state change: one extra podLinkState now, the 0.5 s rhythm restarts from it
        for (int i = 0; i < n_links; i++) {
            const uint32_t c = links[i]->change_seq();
            if (c != seen_change[i]) { seen_change[i] = c; changed = true; }
        }
        if (changed || now >= next_publish) {
            next_publish = now + 500000000;
            PodSnapshot snaps[kMaxPods];
            for (int i = 0; i < n_links; i++) {
                snaps[i] = links[i]->snapshot();
                const grey::Counters& k = grey_ex[i].count;
                snaps[i].grey_requested = k.requested; snaps[i].grey_delivered = k.delivered;
                snaps[i].grey_refused = k.refused; snaps[i].grey_no_time = k.no_time;
            }
            struct timex tx = {};
            tx.modes = 0;
            const int64_t freq = adjtimex(&tx) >= 0 ? static_cast<int64_t>(tx.freq) : 0;
            pub.link_state(scratch, snaps, kMaxPods, freq);
        }
        desk.service(static_cast<int64_t>(nanos_since_boot()), grey_on, grey_slots, kMaxPods);   // request and picture files
        outline_desk.service(static_cast<int64_t>(nanos_since_boot()), grey_on, outline_slots, kMaxPods);   // speed, context; status and line
        usleep(20000);
    }
    for (int i = 0; i < n_links; i++) links[i]->stop();
    for (int i = 0; i < n_links; i++) links[i]->join();
    desk.clean();
    outline_desk.clean();
    rec.stop();
    return 0;
}
