// The recorder's queue at the end of a session and at stop (recorder.cc). Built by test_podlinkd_recrace.py only: recorder.cc is included
// with a stall point for its writer thread; the publisher and the logger are stood in for, so nothing else is linked.
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

#include <atomic>
#include <string>

static std::atomic<bool> stall{false}, stalled{false};
#define PODLINKD_TEST_WRITER_STALL() do { while (stall.load()) { stalled = true; usleep(1000); } stalled = false; } while (0)
#include "recorder.cc"

static std::atomic<int> written{0}, unwritten{0}, said_left{0};

PubMaster::~PubMaster() {}
void cloudlog_e(int, const char*, int, const char*, const char* fmt, ...) { if (strstr(fmt, "queued video unit")) said_left++; }

namespace podlinkd {
Publisher::Publisher() {}
Publisher::~Publisher() {}
int64_t Publisher::encode_idx(Scratch&, const AuInfo&, bool ok, int32_t, uint64_t, int64_t, bool) {
    (ok ? written : unwritten)++;
    return 0;
}
}  // namespace podlinkd

using namespace podlinkd;

static bool submit(Recorder& rec, uint32_t seq, bool key) {
    static const uint8_t data[64] = {0, 0, 0, 1};
    AuInfo a;
    a.codec = PL_CODEC_H265;
    a.flags = key ? (PL_AU_KEY | PL_AU_PARAMS) : 0;
    a.au_seq = seq;
    memcpy(a.name, "lf", 3);
    return rec.submit(0, a, data, sizeof data) == Recorder::Submit::Queued;
}

template <class F> static bool wait_for(F f) {
    for (int i = 0; i < 10000 && !f(); i++) usleep(1000);
    return f();
}

#define CHECK(x) do { if (!(x)) { printf("FAILED line %d: %s (written %d, not written %d)\n", __LINE__, #x, written.load(), unwritten.load()); return 1; } } while (0)

int main(int argc, char** argv) {
    if (argc != 3) return 2;
    const std::string mode = argv[1], dir = argv[2];
    FILE* g = fopen((dir + "/.grant").c_str(), "w");
    CHECK(g);
    fclose(g);
    Options opt;
    opt.log_root = dir;
    opt.record_dir = dir;
    if (mode == "slow") opt.test_write_delay_ms = 200;
    Publisher pub;
    Recorder rec(opt, pub);
    rec.start();
    CHECK(submit(rec, 0, true));
    CHECK(wait_for([] { return written.load() == 1; }));
    if (mode == "gone") {   // the writer is behind when the session ends: three units queued, then the pod goes, then a new session's keyframe
        stall = true;
        CHECK(wait_for([] { return stalled.load(); }));
        for (uint32_t i = 1; i <= 3; i++) CHECK(submit(rec, i, false));
        rec.pod_gone(0);
        CHECK(submit(rec, 4, true));
        stall = false;
        CHECK(wait_for([] { return written.load() + unwritten.load() >= 5; }));
        rec.stop();
        CHECK(written.load() == 5 && unwritten.load() == 0 && said_left.load() == 0);
        struct stat st;
        CHECK(stat((dir + "/pod_lf.hevc").c_str(), &st) == 0 && st.st_size == 5 * 64);
    } else {                // a writer too slow for its queue at stop: 39 units of 200 ms each are 7.8 s, the bound is 3 s
        for (uint32_t i = 1; i < 40; i++) CHECK(submit(rec, i, false));
        const int64_t t0 = now_ns();
        rec.stop();
        const int64_t ms = (now_ns() - t0) / 1000000;
        printf("stop took %lld ms, written %d, not written %d\n", static_cast<long long>(ms), written.load(), unwritten.load());
        CHECK(ms < 6000);
        CHECK(written.load() + unwritten.load() == 40 && unwritten.load() > 0 && written.load() > 5);
        CHECK(rec.status(0).dropped == static_cast<uint64_t>(unwritten.load()) && said_left.load() == 1);
    }
    printf("ok\n");
    return 0;
}
