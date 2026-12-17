// transport_unix.hpp - Transport (message-level, see transport.hpp) over Unix-domain sockets with fault injection (Linux only; empty elsewhere).
// One socket per logical endpoint: <prefix>.rt_in, .rt_out (SOCK_SEQPACKET: message-preserving) and .bulk_in,
// .bulk_out (SOCK_STREAM). The pod side listens, the host side connects. Faults apply to the writes made through
// this object: delay + jitter (the send returns after the delay: t_tx was stamped before it, so t_rx - t_tx
// includes it), stall (writes block until the stall ends), byte corruption, and disconnect.
#ifndef PL_TRANSPORT_UNIX_HPP
#define PL_TRANSPORT_UNIX_HPP

#if defined(__linux__)

#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <string.h>
#include <thread>
#include <vector>

#include "transport.hpp"

namespace pl {

class UnixTransport : public Transport {
 public:
    // Fault-injection knobs; all may be changed while running.
    struct Faults {
        std::atomic<int64_t> delay_ns{0};         // fixed delay added to every write
        std::atomic<int64_t> jitter_ns{0};        // plus uniform [0, jitter_ns]
        std::atomic<uint32_t> corrupt_ppm{0};     // chance per write (parts per million) that one byte is flipped
        std::atomic<int64_t> stall_until_ns{0};   // writes block until MonoClock reaches this
    };

    ~UnixTransport() override {
        close();
        for (auto& th : readers_) if (th.joinable()) th.join();
        for (int i = 0; i < kNumEp; i++) {
            if (fd_[i] >= 0) ::close(fd_[i]);
            if (lfd_[i] >= 0) ::close(lfd_[i]);
        }
        if (listening_) for (int i = 0; i < kNumEp; i++) ::unlink(path(i).c_str());
    }

    // Pod side: create the four listening sockets. Returns nullptr and fills *err on failure.
    static std::unique_ptr<UnixTransport> listen(const std::string& prefix, const Clock& clk, std::string* err = nullptr) {
        std::unique_ptr<UnixTransport> t(new UnixTransport(prefix, clk));
        t->listening_ = true;
        for (int i = 0; i < kNumEp; i++) {
            ::unlink(t->path(i).c_str());
            const int fd = ::socket(AF_UNIX, kind(i) | SOCK_CLOEXEC, 0);
            sockaddr_un a;
            if (fd < 0 || !make_addr(t->path(i), &a) || ::bind(fd, reinterpret_cast<sockaddr*>(&a), sizeof a) < 0 || ::listen(fd, 1) < 0) {
                if (err) *err = "listen " + t->path(i) + ": " + strerror(errno);
                if (fd >= 0) ::close(fd);
                return nullptr;
            }
            t->lfd_[i] = fd;
        }
        return t;
    }

    // Pod side: wait until the host has connected all four endpoints.
    bool accept(int timeout_ms) {
        const int64_t end = mono_.now_ns() + static_cast<int64_t>(timeout_ms) * 1000000;
        for (;;) {
            pollfd p[kNumEp];
            int np = 0, idx[kNumEp];
            for (int i = 0; i < kNumEp; i++) if (fd_[i] < 0) { p[np] = {lfd_[i], POLLIN, 0}; idx[np++] = i; }
            if (!np) break;
            const int64_t left = (end - mono_.now_ns()) / 1000000;
            if (left <= 0) return false;
            if (::poll(p, static_cast<nfds_t>(np), static_cast<int>(left)) <= 0) continue;
            for (int k = 0; k < np; k++)
                if (p[k].revents & POLLIN) fd_[idx[k]] = ::accept4(lfd_[idx[k]], nullptr, nullptr, SOCK_CLOEXEC);
        }
        start_readers();
        return true;
    }

    // Host side: connect all four endpoints, retrying until timeout_ms (the pod may not be listening yet).
    static std::unique_ptr<UnixTransport> connect(const std::string& prefix, const Clock& clk, int timeout_ms,
                                                  std::string* err = nullptr) {
        std::unique_ptr<UnixTransport> t(new UnixTransport(prefix, clk));
        const int64_t end = t->mono_.now_ns() + static_cast<int64_t>(timeout_ms) * 1000000;
        for (int i = 0; i < kNumEp; i++) {
            for (;;) {
                const int fd = ::socket(AF_UNIX, kind(i) | SOCK_CLOEXEC, 0);
                sockaddr_un a;
                if (fd >= 0 && make_addr(t->path(i), &a) && ::connect(fd, reinterpret_cast<sockaddr*>(&a), sizeof a) == 0) {
                    t->fd_[i] = fd;
                    break;
                }
                const int e = errno;
                if (fd >= 0) ::close(fd);
                if (t->mono_.now_ns() > end) {
                    if (err) *err = "connect " + t->path(i) + ": " + strerror(e);
                    return nullptr;
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
            }
        }
        t->start_readers();
        return t;
    }

    Faults& faults() { return faults_; }
    // Simulate pulling the cable: both directions fail from now on.
    void disconnect() { close(); }
    // Convenience: block all writes for ms from now.
    void stall_ms(int ms) { faults_.stall_until_ns = mono_.now_ns() + static_cast<int64_t>(ms) * 1000000; }

    bool connected() const override { return up_.load(); }
    void close() override {
        up_ = false;
        for (int i = 0; i < kNumEp; i++) if (fd_[i] >= 0) ::shutdown(fd_[i], SHUT_RDWR);
        hub_.set_disconnected();
    }

    int recv(RxMsg* m, uint8_t* buf, size_t cap, int timeout_ms) override { return hub_.pop(m, buf, cap, timeout_ms); }
    EpStats stats(Ep ep) const override { return hub_.stats(ep); }

    int64_t send(Ep ep, const uint8_t* frame, size_t len, int timeout_ms, int64_t* t_tx_ns = nullptr) override {
        const int i = static_cast<int>(ep);
        if (!up_ || fd_[i] < 0) return TR_DISCONNECTED;
        if (len < PL_HDR_SIZE || len > ep_max_message(ep) || ep_is_in(ep) == !listening_) return TR_OVERFLOW;
        std::lock_guard<std::mutex> lk(wmu_[i]);
        std::vector<uint8_t>& w = wbuf_[i];
        w.assign(frame, frame + len);
        const int64_t t = clk_.now_ns();  // t_tx: immediately before the write is handed over
        frame_stamp(w.data(), static_cast<uint64_t>(t));
        if (t_tx_ns) *t_tx_ns = t;
        // stall
        for (;;) {
            const int64_t until = faults_.stall_until_ns.load();
            const int64_t now = mono_.now_ns();
            if (now >= until) break;
            if (!up_) return TR_DISCONNECTED;
            std::this_thread::sleep_for(std::chrono::nanoseconds(std::min<int64_t>(until - now, 2000000)));
        }
        // delay + jitter
        int64_t d = faults_.delay_ns.load();
        const int64_t j = faults_.jitter_ns.load();
        if (j > 0) d += static_cast<int64_t>(rnd() % static_cast<uint64_t>(j + 1));
        if (d > 0) std::this_thread::sleep_for(std::chrono::nanoseconds(d));
        // corruption
        const uint32_t ppm = faults_.corrupt_ppm.load();
        if (ppm && rnd() % 1000000u < ppm) w[rnd() % len] ^= static_cast<uint8_t>(1u << (rnd() % 8));
        const uint8_t* buf = w.data();
        size_t off = 0;
        while (off < len) {
            pollfd p = {fd_[i], POLLOUT, 0};
            const int r = ::poll(&p, 1, timeout_ms);
            if (r == 0) return off ? static_cast<int64_t>(off) : TR_TIMEOUT;
            if (r < 0 && errno != EINTR) return TR_ERROR;
            if (r < 0) continue;
            const ssize_t n = ::send(fd_[i], buf + off, len - off, MSG_NOSIGNAL | MSG_DONTWAIT);
            if (n < 0) {
                if (errno == EAGAIN || errno == EINTR) continue;
                hub_.add_error(ep);
                up_ = false;
                hub_.set_disconnected();
                return TR_DISCONNECTED;
            }
            off += static_cast<size_t>(n);
            if (ep_is_rt(ep)) break;  // message-preserving: all or nothing
        }
        return static_cast<int64_t>(len);
    }

 private:
    UnixTransport(const std::string& prefix, const Clock& clk) : prefix_(prefix), clk_(clk) {
        for (int i = 0; i < kNumEp; i++) fd_[i] = lfd_[i] = -1;
    }
    // One reader thread per receiving endpoint: stamp t_rx right after the read, hand the bytes to the hub.
    void start_readers() {
        up_ = true;
        const Ep rx[2] = {listening_ ? Ep::RtOut : Ep::RtIn, listening_ ? Ep::BulkOut : Ep::BulkIn};
        for (Ep e : rx) readers_.emplace_back([this, e] { reader(e); });
    }
    void reader(Ep ep) {
        const int i = static_cast<int>(ep);
        std::vector<uint8_t> buf(ep_is_rt(ep) ? ep_max_message(ep) + 1 : 65536);
        while (up_) {
            pollfd p = {fd_[i], POLLIN, 0};
            const int r = ::poll(&p, 1, 100);
            if (r == 0 || (r < 0 && errno == EINTR)) continue;
            if (r < 0) { hub_.add_error(ep); break; }
            const ssize_t n = ::recv(fd_[i], buf.data(), buf.size(), ep_is_rt(ep) ? MSG_TRUNC : 0);
            const int64_t t_rx = clk_.now_ns();
            const int64_t t_rx_boot = boot_.now_checked_ns();   // back to back with t_rx
            const int64_t t_rx_end = clk_.now_ns();             // closes the arrival pair (raw, boot, raw)
            if (n == 0) break;
            if (n < 0) { if (errno == EAGAIN || errno == EINTR) continue; hub_.add_error(ep); break; }
            if (ep_is_rt(ep)) {
                if (static_cast<size_t>(n) > ep_max_message(ep)) hub_.add_error(ep);  // truncated: message lost
                else hub_.on_message(ep, buf.data(), static_cast<size_t>(n), t_rx, t_rx_boot, t_rx_end);
            } else hub_.on_stream(ep, buf.data(), static_cast<size_t>(n), t_rx, t_rx_boot, t_rx_end);
        }
        up_ = false;
        hub_.set_disconnected();
    }
    static int kind(int i) { return (i == 0 || i == 1) ? SOCK_SEQPACKET : SOCK_STREAM; }
    std::string path(int i) const {
        static const char* n[kNumEp] = {".rt_in", ".rt_out", ".bulk_in", ".bulk_out"};
        return prefix_ + n[i];
    }
    static bool make_addr(const std::string& p, sockaddr_un* a) {
        if (p.size() >= sizeof a->sun_path) return false;
        memset(a, 0, sizeof *a);
        a->sun_family = AF_UNIX;
        memcpy(a->sun_path, p.c_str(), p.size() + 1);
        return true;
    }
    uint64_t rnd() {  // xorshift64, guarded by the callers' per-endpoint locks only approximately: fine for fault noise
        uint64_t x = rng_.load(std::memory_order_relaxed);
        x ^= x << 13; x ^= x >> 7; x ^= x << 17;
        rng_.store(x, std::memory_order_relaxed);
        return x;
    }

    std::string prefix_;
    const Clock& clk_;
    BootClock boot_;
    MonoClock mono_;
    int fd_[kNumEp], lfd_[kNumEp];
    bool listening_ = false;
    std::atomic<bool> up_{false};
    std::mutex wmu_[kNumEp];
    std::vector<uint8_t> wbuf_[kNumEp];
    RxHub hub_;
    std::vector<std::thread> readers_;
    Faults faults_;
    std::atomic<uint64_t> rng_{0x9E3779B97F4A7C15ull};
};

}  // namespace pl
#endif  // __linux__
#endif
