// USB activity events of podlinkd (dry-run record "USB activity", link side). podlinkd knows when a pod appears, opens, loses, recovers and resets, how
// many messages / bytes / errors each endpoint carried and what the recorder queue looks like. Each of these is one JSON line, time-stamped with
// CLOCK_BOOTTIME (the clock the Pod* messages publish), sent as ONE datagram to the Unix socket `<log root>/.usbev` that podlogd binds. podlogd writes the
// line into the open pod segment (`usb.<k>.jsonl`, see podlog/usbevents.py), so the events rotate with the video and model records and never reach the
// stock log tree. Events only: no per-transfer or per-packet record, no payload. This header is the whole sender: no thread, never blocks, never throws.
// If podlogd is not running the datagram is lost and counted; the counters are cumulative, so a lost event never makes a total wrong.
// Error bursts (`limited` events) pass a token bucket (5 per second, burst 20); when it refuses, the next accepted line is preceded by one
// `suppressed` record that says how many similar events were left out.
#pragma once

#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>

#include <atomic>
#include <mutex>
#include <string>

namespace podlinkd {

inline int64_t usbev_boottime_ns() {
    timespec ts;
    return clock_gettime(CLOCK_BOOTTIME, &ts) == 0 ? static_cast<int64_t>(ts.tv_sec) * 1000000000ll + ts.tv_nsec : -1;
}

// printf into a std::string (the field lists of an event line)
inline std::string usbev_fmt(const char* f, ...) {
    char buf[1024];
    va_list ap;
    va_start(ap, f);
    const int n = vsnprintf(buf, sizeof buf, f, ap);
    va_end(ap);
    if (n < 0) return std::string();
    return std::string(buf, static_cast<size_t>(n < static_cast<int>(sizeof buf) ? n : static_cast<int>(sizeof buf) - 1));
}

// a JSON string literal; quotes and control characters escaped or replaced (serials and reasons are ASCII in practice)
inline std::string usbev_str(const std::string& s) {
    std::string o = "\"";
    for (unsigned char c : s) {
        if (c == '"' || c == '\\') { o += '\\'; o += static_cast<char>(c); }
        else if (c < 0x20 || c >= 0x7f) o += '?';
        else o += static_cast<char>(c);
    }
    return o + "\"";
}

class UsbEvents {
 public:
    static UsbEvents& get() { static UsbEvents u; return u; }

    // Idempotent. `<log_root>/.usbev` (sun_path holds 107 characters; a longer path leaves the sender off).
    void open(const std::string& log_root) {
        std::lock_guard<std::mutex> lk(mu_);
        if (fd_ >= 0 || log_root.empty()) return;
        const std::string path = log_root + "/.usbev";
        if (path.size() >= sizeof addr_.sun_path) return;
        fd_ = socket(AF_UNIX, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
        if (fd_ < 0) return;
        memset(&addr_, 0, sizeof addr_);
        addr_.sun_family = AF_UNIX;
        memcpy(addr_.sun_path, path.c_str(), path.size());
    }
    bool enabled() const { return fd_ >= 0; }

    // One event of pod `slot` (-1: none). `fields` is "" or starts with a comma: `,"k":v,...` (valid JSON members).
    void emit(int slot, const char* ev, const std::string& fields = std::string(), bool limited = false) {
        if (fd_ < 0) return;
        const int64_t bt = usbev_boottime_ns();
        if (limited) {
            uint64_t n = 0;
            if (!take(bt, &n)) return;
            if (n) send(bt, slot, "suppressed", usbev_fmt(",\"n\":%llu,\"what\":\"similar error events\"", static_cast<unsigned long long>(n)));
        }
        send(bt, slot, ev, fields);
    }
    uint64_t failed() const { return failed_.load(std::memory_order_relaxed); }       // datagrams the socket refused (no podlogd, queue full)
    uint64_t suppressed() const { return suppressed_total_.load(std::memory_order_relaxed); }
    uint64_t sent() const { return sent_.load(std::memory_order_relaxed); }

 private:
    void send(int64_t bt, int slot, const char* ev, const std::string& fields) {
        std::string line = usbev_fmt("{\"src\":\"link\",\"bt\":%lld,\"slot\":%d,\"ev\":\"%s\"", static_cast<long long>(bt), slot, ev);
        line += fields;
        line += "}";
        if (line.size() > 1400) return;   // one datagram, one line; the fields of every caller are far smaller
        const ssize_t r = sendto(fd_, line.data(), line.size(), MSG_DONTWAIT, reinterpret_cast<const sockaddr*>(&addr_), sizeof addr_);
        if (r < 0) failed_.fetch_add(1, std::memory_order_relaxed);
        else sent_.fetch_add(1, std::memory_order_relaxed);
    }
    // true: send it; *pending = events left out since the last accepted one (to be reported first)
    bool take(int64_t now, uint64_t* pending) {
        std::lock_guard<std::mutex> lk(bmu_);
        if (last_ == 0) { last_ = now; tokens_ = 20.0; }
        tokens_ += static_cast<double>(now - last_) * 5.0 / 1e9;
        if (tokens_ > 20.0) tokens_ = 20.0;
        last_ = now;
        if (tokens_ < 1.0) { held_++; suppressed_total_.fetch_add(1, std::memory_order_relaxed); return false; }
        tokens_ -= 1.0;
        *pending = held_;
        held_ = 0;
        return true;
    }
    int fd_ = -1;
    sockaddr_un addr_ = {};
    std::mutex mu_, bmu_;
    double tokens_ = 20.0;
    int64_t last_ = 0;
    uint64_t held_ = 0;
    std::atomic<uint64_t> failed_{0}, suppressed_total_{0}, sent_{0};
};

inline UsbEvents& usbev() { return UsbEvents::get(); }

}  // namespace podlinkd
