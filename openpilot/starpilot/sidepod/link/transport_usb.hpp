// transport_usb.hpp - host-side Transport over libusb-1.0, asynchronous (sections 1.2, 2.3, 5.2).
// Compiled only when PL_WITH_LIBUSB is defined (the pod build never needs libusb); link with -lusb-1.0.
//
//  * Device selection by VID/PID and serial string (two pods may be attached): UsbTransport::open.
//  * Endpoints come from the interface descriptor: the first interface with >= 2 IN and >= 2 OUT bulk/interrupt
//    endpoints. The RT pair is the interrupt endpoints (or, if there are none, the lower-addressed bulk pair).
//    The transfer type used for RT_IN / RT_OUT is the one in the endpoint descriptor, so interrupt and bulk RT
//    endpoints run the identical host code.
//  * IN: N transfers are always queued per IN endpoint (default 4 x 32 KiB RT, 4 x 256 KiB bulk). Every completion
//    callback takes the reference clock as its FIRST statement (t_rx), the one event thread checks the frames
//    (RxHub) and queues them for the consumer thread; it never blocks on the consumer (a full queue drops, counted).
//  * The event thread requests real-time priority (SCHED_FIFO on Linux, THREAD_PRIORITY_TIME_CRITICAL on
//    Windows); if refused it carries on and realtime_note() says why.
//  * OUT: send() copies the frame into a free transfer slot, stamps t_tx and seals the header CRC, and submits;
//    it returns once the transfer is submitted (several can be in flight). Failures count per endpoint.
//  * Hot-plug: after connected() turns false call reopen() (e.g. once a second) until it succeeds; it tears the
//    old session down completely (cancel, drain, release, close) before opening the next one.
#ifndef PL_TRANSPORT_USB_HPP
#define PL_TRANSPORT_USB_HPP

#if defined(PL_WITH_LIBUSB)

#if __has_include(<libusb-1.0/libusb.h>)
#include <libusb-1.0/libusb.h>
#else
#include <libusb.h>
#endif

#include <stdio.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <tuple>
#include <vector>

#if defined(_WIN32)
#include <windows.h>
#else
#include <errno.h>
#include <pthread.h>
#include <sched.h>
#endif

#include "transport.hpp"

namespace pl {

class UsbTransport : public Transport {
 public:
    struct Options {
        uint16_t vid = PL_USB_VID, pid = PL_USB_PID;
        std::string serial;                  // empty = first device
        int rt_xfers = 4, bulk_xfers = 4;    // IN transfers always queued per endpoint
        size_t rt_xfer_bytes = 32768, bulk_xfer_bytes = 262144;
        int out_slots = 4;                   // OUT transfers in flight per endpoint
        bool realtime = true;                // ask for real-time priority for the event thread
        int rt_priority = 50;                // SCHED_FIFO priority (Linux)
        size_t queue_bytes = 8u << 20, queue_rt_reserve = 1u << 20;
        int out_timeout_ms = 5000;           // libusb timeout of one OUT transfer
    };
    struct DeviceInfo { std::string serial; int bus = 0, address = 0; };

    // All attached devices with this VID/PID (serial read from the string descriptor; empty if unreadable). A device
    // is opened (and its string descriptor read over EP0) only the first time it is seen at a bus / address: later calls
    // answer from a cache, so polling this every second neither opens a device that is already claimed by a transport
    // nor disturbs its control endpoint. Entries of devices that are gone are dropped (a re-plug is read again).
    static std::vector<DeviceInfo> enumerate(uint16_t vid, uint16_t pid) {
        static std::mutex cache_mu;
        static std::map<std::tuple<int, int, int, int>, std::string> cache;   // (bus, address, bcdDevice, iSerialNumber) -> serial
        std::lock_guard<std::mutex> cache_lk(cache_mu);
        std::set<std::tuple<int, int, int, int>> present;
        std::vector<DeviceInfo> out;
        libusb_context* ctx = nullptr;
        if (libusb_init(&ctx) != 0) return out;
        libusb_device** list = nullptr;
        const ssize_t n = libusb_get_device_list(ctx, &list);
        for (ssize_t i = 0; i < n; i++) {
            libusb_device_descriptor d;
            if (libusb_get_device_descriptor(list[i], &d) != 0 || d.idVendor != vid || d.idProduct != pid) continue;
            DeviceInfo di;
            di.bus = libusb_get_bus_number(list[i]);
            di.address = libusb_get_device_address(list[i]);
            const auto key = std::make_tuple(di.bus, di.address, static_cast<int>(d.bcdDevice), static_cast<int>(d.iSerialNumber));
            present.insert(key);
            const auto hit = cache.find(key);
            if (hit != cache.end()) {
                di.serial = hit->second;
            } else {
                libusb_device_handle* h = nullptr;
                if (libusb_open(list[i], &h) == 0) {
                    char s[128] = {};
                    if (d.iSerialNumber) libusb_get_string_descriptor_ascii(h, d.iSerialNumber, reinterpret_cast<unsigned char*>(s), sizeof s);
                    di.serial = s;
                    libusb_close(h);
                }
                if (!di.serial.empty()) cache[key] = di.serial;   // unreadable (permissions): try again next time
            }
            out.push_back(di);
        }
        if (n >= 0) libusb_free_device_list(list, 1);
        for (auto it = cache.begin(); it != cache.end();) it = present.count(it->first) ? std::next(it) : cache.erase(it);
        libusb_exit(ctx);
        return out;
    }

    // Open and start receiving. nullptr + *err on failure.
    static std::unique_ptr<UsbTransport> open(const Options& opt, const Clock& clk, std::string* err) {
        std::unique_ptr<UsbTransport> t(new UsbTransport(opt, clk));
        std::string e;
        if (!t->open_device(&e)) { if (err) *err = e; return nullptr; }
        return t;
    }

    ~UsbTransport() override { close_session(); }

    // After the device went away (or a reset): close the old session completely and open the device again.
    bool reopen(std::string* err = nullptr) {
        close_session();
        hub_.reset_connection();
        std::string e;
        const bool ok = open_device(&e);
        if (!ok && err) *err = e;
        return ok;
    }
    // USB port reset of the device (recovery ladder); the session ends: call reopen() afterwards.
    bool reset_device() {
        if (!h_) return false;
        const int r = libusb_reset_device(h_);
        mark_gone();
        return r == 0;
    }

    int recv(RxMsg* m, uint8_t* buf, size_t cap, int timeout_ms) override { return hub_.pop(m, buf, cap, timeout_ms); }
    EpStats stats(Ep ep) const override { return hub_.stats(ep); }
    bool connected() const override { return up_.load() && !hub_.disconnected(); }
    void close() override { close_session(); hub_.set_disconnected(); }

    int64_t send(Ep ep, const uint8_t* frame, size_t len, int timeout_ms, int64_t* t_tx_ns = nullptr) override {
        if (ep != Ep::RtOut && ep != Ep::BulkOut) return TR_OVERFLOW;
        if (len < PL_HDR_SIZE || len > ep_max_message(ep)) return TR_OVERFLOW;
        if (!connected()) return TR_DISCONNECTED;
        const int i = static_cast<int>(ep);
        Xfer* x = nullptr;
        {
            std::unique_lock<std::mutex> lk(omu_[i]);
            const auto until = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
            for (;;) {
                for (auto& s : out_[i]) if (!s->active.load()) { x = s.get(); break; }
                if (x || !up_) break;
                if (ocv_[i].wait_until(lk, until) == std::cv_status::timeout) break;
            }
            if (!x) return up_ ? static_cast<int64_t>(TR_TIMEOUT) : static_cast<int64_t>(TR_DISCONNECTED);
            x->active = true;
        }
        memcpy(x->buf.get(), frame, len);
        const int64_t t = clk_.now_ns();  // t_tx: the statements between this stamp and the submit are all that remain
        frame_stamp(x->buf.get(), static_cast<uint64_t>(t));
        fill(x, static_cast<int>(len), opt_.out_timeout_ms);
        inflight_++;
        const int r = libusb_submit_transfer(x->t);
        if (t_tx_ns) *t_tx_ns = t;
        if (r != 0) {
            inflight_--;
            hub_.add_error(ep);
            { std::lock_guard<std::mutex> lk(omu_[i]); x->active = false; }
            ocv_[i].notify_one();
            if (r == LIBUSB_ERROR_NO_DEVICE) { mark_gone(); return TR_DISCONNECTED; }
            return TR_ERROR;
        }
        return static_cast<int64_t>(len);
    }

    // ---- information ----
    bool realtime_ok() const { return rt_ok_.load(); }
    // "SCHED_FIFO 50" / "THREAD_PRIORITY_TIME_CRITICAL" if granted, otherwise why not (the transport runs anyway).
    std::string realtime_note() const { std::lock_guard<std::mutex> lk(note_mu_); return rt_note_; }
    int usb_speed() const { return dev_ ? libusb_get_device_speed(dev_) : 0; }
    std::string serial() const { return serial_; }
    // Transfers deliberately leaked by teardown (libusb did not return them), process-wide.
    static size_t leaked_transfers() { return leaked_.load(); }
    uint8_t endpoint_address(Ep e) const { return addr_[static_cast<int>(e)]; }
    bool endpoint_is_interrupt(Ep e) const { return intr_[static_cast<int>(e)]; }
    const Options& options() const { return opt_; }

 private:
    struct Xfer {
        UsbTransport* self = nullptr;
        Ep ep = Ep::RtIn;
        libusb_transfer* t = nullptr;
        std::unique_ptr<uint8_t[]> buf;
        size_t cap = 0;
        std::atomic<bool> active{false};
        int err_run = 0;
    };

    UsbTransport(const Options& o, const Clock& c) : opt_(o), clk_(c), hub_(o.queue_bytes, o.queue_rt_reserve) {}

    static std::string hex4(unsigned v) { char b[8]; snprintf(b, sizeof b, "%04x", v); return b; }

    bool open_device(std::string* err) {
        if (libusb_init(&ctx_) != 0) { ctx_ = nullptr; *err = "libusb_init failed"; return false; }
        libusb_device** list = nullptr;
        const ssize_t n = libusb_get_device_list(ctx_, &list);
        std::string seen, open_err;
        for (ssize_t i = 0; i < n && !h_; i++) {
            libusb_device_descriptor d;
            if (libusb_get_device_descriptor(list[i], &d) != 0 || d.idVendor != opt_.vid || d.idProduct != opt_.pid) continue;
            libusb_device_handle* h = nullptr;
            const int r = libusb_open(list[i], &h);
            if (r != 0) { open_err = std::string("found the device but cannot open it (") + libusb_error_name(r) + "; WinUSB driver on Windows, udev rule on Linux)"; continue; }
            char s[128] = {};
            if (d.iSerialNumber) libusb_get_string_descriptor_ascii(h, d.iSerialNumber, reinterpret_cast<unsigned char*>(s), sizeof s);
            if (!opt_.serial.empty() && opt_.serial != s) { seen += std::string(seen.empty() ? "" : ", ") + s; libusb_close(h); continue; }
            h_ = h;
            dev_ = list[i];
            serial_ = s;
        }
        if (n >= 0) libusb_free_device_list(list, 1);  // the open handle holds its own reference
        if (!h_) {
            *err = !open_err.empty() ? open_err
                   : !seen.empty()   ? "no pod with serial " + opt_.serial + " (present: " + seen + ")"
                                     : "no USB device " + hex4(opt_.vid) + ":" + hex4(opt_.pid);
            teardown();
            return false;
        }
        if (!claim(err)) { teardown(); return false; }
        build_transfers();
        up_ = true;
        running_ = true;
        stop_deadline_ns_ = 0;
        prio_done_ = false;
        ev_ = std::thread([this] { event_loop(); });
        for (int i = 0; i < 200 && !prio_done_.load(); i++) std::this_thread::sleep_for(std::chrono::milliseconds(5));
        for (auto& x : in_) {
            if (!submit_in(x.get())) {
                if (err) *err = std::string("cannot queue IN transfer on ") + hex4(x->ep == Ep::RtIn ? addr_[0] : addr_[2]);
                close_session();
                return false;
            }
        }
        return true;
    }

    bool claim(std::string* err) {
        libusb_config_descriptor* cfg = nullptr;
        if (libusb_get_active_config_descriptor(dev_, &cfg) != 0) { *err = "cannot read the configuration descriptor"; return false; }
        bool found = false;
        for (int i = 0; i < cfg->bNumInterfaces && !found; i++) {
            for (int a = 0; a < cfg->interface[i].num_altsetting && !found; a++) {
                const libusb_interface_descriptor& d = cfg->interface[i].altsetting[a];
                struct E { uint8_t addr; bool intr; };
                std::vector<E> in, out;
                for (int k = 0; k < d.bNumEndpoints; k++) {
                    const libusb_endpoint_descriptor& e = d.endpoint[k];
                    const unsigned type = e.bmAttributes & LIBUSB_TRANSFER_TYPE_MASK;
                    if (type != LIBUSB_TRANSFER_TYPE_BULK && type != LIBUSB_TRANSFER_TYPE_INTERRUPT) continue;
                    ((e.bEndpointAddress & LIBUSB_ENDPOINT_IN) ? in : out).push_back({e.bEndpointAddress, type == LIBUSB_TRANSFER_TYPE_INTERRUPT});
                }
                if (in.size() < 2 || out.size() < 2) continue;
                auto assign = [&](std::vector<E>& v, Ep rt, Ep bulk) {
                    std::stable_sort(v.begin(), v.end(), [](const E& x, const E& y) { return x.intr != y.intr ? x.intr : x.addr < y.addr; });
                    addr_[static_cast<int>(rt)] = v[0].addr; intr_[static_cast<int>(rt)] = v[0].intr;
                    addr_[static_cast<int>(bulk)] = v[1].addr; intr_[static_cast<int>(bulk)] = v[1].intr;
                };
                assign(in, Ep::RtIn, Ep::BulkIn);
                assign(out, Ep::RtOut, Ep::BulkOut);
                iface_ = d.bInterfaceNumber;
                found = true;
            }
        }
        libusb_free_config_descriptor(cfg);
        if (!found) { *err = "no interface with 2 IN + 2 OUT endpoints (is this the v2 pod gadget?)"; return false; }
        libusb_set_auto_detach_kernel_driver(h_, 1);  // not supported on Windows: ignored
        const int r = libusb_claim_interface(h_, iface_);
        if (r != 0) { *err = std::string("claim interface: ") + libusb_error_name(r); return false; }
        claimed_ = true;
        return true;
    }

    void build_transfers() {
        auto make = [&](Ep ep, size_t bytes) {
            std::unique_ptr<Xfer> x(new Xfer);
            x->self = this;
            x->ep = ep;
            x->cap = bytes;
            x->buf.reset(new uint8_t[bytes]);
            x->t = libusb_alloc_transfer(0);
            return x;
        };
        for (int k = 0; k < opt_.rt_xfers; k++) in_.push_back(make(Ep::RtIn, opt_.rt_xfer_bytes));
        for (int k = 0; k < opt_.bulk_xfers; k++) in_.push_back(make(Ep::BulkIn, opt_.bulk_xfer_bytes));
        for (int k = 0; k < opt_.out_slots; k++) {
            out_[static_cast<int>(Ep::RtOut)].push_back(make(Ep::RtOut, PL_MAX_MSG_RT_OUT));
            out_[static_cast<int>(Ep::BulkOut)].push_back(make(Ep::BulkOut, PL_MAX_MSG_BULK_OUT));
        }
    }

    // Fill the libusb transfer of x; the transfer type comes from the endpoint descriptor.
    void fill(Xfer* x, int len, int timeout_ms) {
        const int i = static_cast<int>(x->ep);
        if (intr_[i]) libusb_fill_interrupt_transfer(x->t, h_, addr_[i], x->buf.get(), len, &UsbTransport::on_complete, x, static_cast<unsigned>(timeout_ms));
        else libusb_fill_bulk_transfer(x->t, h_, addr_[i], x->buf.get(), len, &UsbTransport::on_complete, x, static_cast<unsigned>(timeout_ms));
    }
    bool submit_in(Xfer* x) {
        fill(x, static_cast<int>(x->cap), 0);  // IN: no timeout, always queued
        x->active = true;
        inflight_++;
        if (libusb_submit_transfer(x->t) == 0) return true;
        x->active = false;
        inflight_--;
        return false;
    }

    // Completion callback (event thread). t_rx is the first statement.
    static void LIBUSB_CALL on_complete(libusb_transfer* t) {
        Xfer* x = static_cast<Xfer*>(t->user_data);
        if (!x->self) return;   // leaked by a teardown that gave up on it: its transport is gone
        const int64_t t_rx = x->self->clk_.now_ns();
        const int64_t t_rx_boot = x->self->boot_.now_checked_ns();   // CLOCK_BOOTTIME back to back with t_rx: the published receive time
        const int64_t t_rx_end = x->self->clk_.now_ns();   // closes the arrival pair (raw, boot, raw)
        x->self->complete(x, t, t_rx, t_rx_boot, t_rx_end);
    }
    void finish(Xfer* x) {
        const int i = static_cast<int>(x->ep);
        if (!ep_is_in(x->ep)) {
            { std::lock_guard<std::mutex> lk(omu_[i]); x->active = false; }
            ocv_[i].notify_one();
        } else {
            x->active = false;
        }
        inflight_--;
    }
    void complete(Xfer* x, libusb_transfer* t, int64_t t_rx, int64_t t_rx_boot, int64_t t_rx_end) {
        const Ep ep = x->ep;
        const int st = t->status;
        if (st == LIBUSB_TRANSFER_NO_DEVICE) { mark_gone(); finish(x); return; }
        if (st == LIBUSB_TRANSFER_CANCELLED) { finish(x); return; }
        if (!ep_is_in(ep)) {  // OUT
            if (st != LIBUSB_TRANSFER_COMPLETED) hub_.add_error(ep);
            finish(x);
            return;
        }
        if (st == LIBUSB_TRANSFER_COMPLETED) {
            x->err_run = 0;
            if (t->actual_length > 0) {
                if (ep_is_rt(ep)) hub_.on_message(ep, x->buf.get(), static_cast<size_t>(t->actual_length), t_rx, t_rx_boot, t_rx_end);
                else hub_.on_stream(ep, x->buf.get(), static_cast<size_t>(t->actual_length), t_rx, t_rx_boot, t_rx_end);
            }
        } else {
            hub_.add_error(ep);  // STALL, ERROR, OVERFLOW, TIMED_OUT
            if (++x->err_run >= 100) { mark_gone(); finish(x); return; }
        }
        if (!running_.load()) { finish(x); return; }
        if (libusb_submit_transfer(t) != 0) {
            hub_.add_error(ep);
            mark_gone();
            finish(x);
        }
    }

    // The device is gone (or unusable): wake everyone, stop re-queuing.
    void mark_gone() {
        up_ = false;
        hub_.set_disconnected();
        for (int i = 0; i < kNumEp; i++) { std::lock_guard<std::mutex> lk(omu_[i]); ocv_[i].notify_all(); }
    }

    void event_loop() {
        raise_priority();
        for (;;) {
            if (!running_.load()) {
                if (inflight_.load() <= 0) break;
                if (stop_deadline_ns_.load() && clk_.now_ns() > stop_deadline_ns_.load()) break;  // a transfer never came back
            }
            timeval tv = {0, 50000};
            libusb_handle_events_timeout_completed(ctx_, &tv, nullptr);
        }
    }
    void raise_priority() {
        std::string note;
        bool ok = false;
        if (!opt_.realtime) {
            note = "real-time priority not requested";
        } else {
#if defined(_WIN32)
            ok = SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_TIME_CRITICAL) != 0;
            note = ok ? "THREAD_PRIORITY_TIME_CRITICAL" : "THREAD_PRIORITY_TIME_CRITICAL refused (error " + std::to_string(GetLastError()) + "); normal priority";
#else
            sched_param sp = {};
            sp.sched_priority = opt_.rt_priority;
            const int r = pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
            ok = r == 0;
            note = ok ? "SCHED_FIFO " + std::to_string(opt_.rt_priority)
                      : "SCHED_FIFO " + std::to_string(opt_.rt_priority) + " refused (" + strerror(r) + "); normal priority";
#endif
        }
        { std::lock_guard<std::mutex> lk(note_mu_); rt_note_ = note; }
        rt_ok_ = ok;
        prio_done_ = true;
    }

    // Cancel, drain, free, release, close, exit. Safe to call twice and on a half-open session.
    void close_session() {
        up_ = false;
        if (ev_.joinable()) {
            running_ = false;
            stop_deadline_ns_ = clk_.now_ns() + 2000000000ll;
            for (auto& x : in_) if (x->active.load()) libusb_cancel_transfer(x->t);
            for (auto& v : out_) for (auto& x : v) if (x->active.load()) libusb_cancel_transfer(x->t);
            for (int i = 0; i < kNumEp; i++) { std::lock_guard<std::mutex> lk(omu_[i]); ocv_[i].notify_all(); }
            ev_.join();
        }
        running_ = false;
        teardown();
    }
    // Free the session. A transfer that is still active here (the event thread gave up after the 2 s deadline, so
    // libusb never returned it) is owned by libusb: freeing it, its buffer, the device handle or the context would be a
    // use-after-free whenever it completes. Those are leaked on purpose, with an error line, and counted
    // (leaked_transfers()); everything that is safely ours is released as before.
    void teardown() {
        size_t stuck = 0;
        auto reap = [&](std::vector<std::unique_ptr<Xfer>>& v) {
            for (auto& x : v) {
                if (x->active.load()) { stuck++; x->self = nullptr; (void)x.release(); }   // leaked: libusb still owns t and buf
                else if (x->t) libusb_free_transfer(x->t);
            }
            v.clear();
        };
        reap(in_);
        for (auto& v : out_) reap(v);
        inflight_ = 0;
        if (stuck) {
            leaked_.fetch_add(stuck);
            fprintf(stderr, "podlink: USB teardown: %zu transfer(s) not returned by libusb after cancel + 2 s; leaking them, the device handle and the context deliberately\n", stuck);
            h_ = nullptr;      // not closed: libusb_close with transfers pending is undefined
            ctx_ = nullptr;    // not exited, for the same reason
        } else {
            if (h_) {
                if (claimed_) libusb_release_interface(h_, iface_);
                libusb_close(h_);
            }
            h_ = nullptr;
            if (ctx_) libusb_exit(ctx_);
            ctx_ = nullptr;
        }
        claimed_ = false;
        dev_ = nullptr;
    }

    Options opt_;
    const Clock& clk_;
    BootClock boot_;
    RxHub hub_;
    libusb_context* ctx_ = nullptr;
    libusb_device_handle* h_ = nullptr;
    libusb_device* dev_ = nullptr;
    std::string serial_;
    int iface_ = 0;
    bool claimed_ = false;
    uint8_t addr_[kNumEp] = {};
    bool intr_[kNumEp] = {};
    std::vector<std::unique_ptr<Xfer>> in_, out_[kNumEp];
    std::mutex omu_[kNumEp];
    std::condition_variable ocv_[kNumEp];
    std::thread ev_;
    std::atomic<bool> up_{false}, running_{false}, prio_done_{false}, rt_ok_{false};
    std::atomic<int> inflight_{0};
    std::atomic<int64_t> stop_deadline_ns_{0};
    static inline std::atomic<size_t> leaked_{0};
    mutable std::mutex note_mu_;
    std::string rt_note_;
};

}  // namespace pl
#endif  // PL_WITH_LIBUSB
#endif
