// Unit tests: latency percentiles, jitter, loss accounting.
#include "../stats.hpp"
#include "test.hpp"

using namespace pl;

TEST(window_percentiles_and_sliding) {
    Window<2048> w;
    for (int i = 1; i <= 100; i++) w.add(i * 1000000ll, i);  // values 1..100 at 1..100 ms
    Summary s = w.summarize(100 * 1000000ll);
    CHECK_EQ(s.count, 100);
    CHECK_EQ(s.p50, 50);
    CHECK_EQ(s.p95, 95);
    CHECK_EQ(s.p99, 99);
    CHECK_EQ(s.max, 100);
    CHECK_EQ(s.min, 1);
    CHECK_NEAR(s.mean, 50.5, 1e-9);
    CHECK_NEAR(s.stddev, 28.866, 0.01);
    // sliding: 10 s later everything has aged out
    s = w.summarize(100 * 1000000ll + 10000000000ll);
    CHECK_EQ(s.count, 0);
    // only the newer half inside a 50 ms span
    s = w.summarize(100 * 1000000ll, 50 * 1000000ll);
    CHECK_EQ(s.count, 50);
    CHECK_EQ(s.min, 51);
    // a single sample
    Window<8> one;
    one.add(5, 7.5);
    s = one.summarize(10);
    CHECK(s.count == 1 && s.p50 == 7.5 && s.p99 == 7.5 && s.max == 7.5);
}

TEST(window_fixed_memory_overwrites_oldest) {
    Window<16> w;
    for (int i = 0; i < 100; i++) w.add(i, i);
    const Summary s = w.summarize(100, 1000);
    CHECK_EQ(s.count, 16);
    CHECK_EQ(s.min, 84);
    CHECK_EQ(s.max, 99);
}

TEST(stream_stats_latency_and_jitter) {
    StreamStats st(50000000);  // 20 Hz
    int64_t t = 1000000000ll;
    for (int i = 0; i < 200; i++) {
        const int64_t sof = t, rx = t + 40000000 + (i % 10) * 100000;  // arrival jitter up to 0.9 ms
        st.record(rx, 500000 + (i % 10) * 100000, rx - sof + 30000000, sof + ((i % 5 == 0) ? 200000 : 0));
        t += 50000000;
    }
    const StreamSummary s = st.summarize(t + 40000000);
    CHECK_EQ(s.count, 200);
    CHECK(s.link.count > 100);
    CHECK_EQ(s.link.max, 1400000);
    CHECK(s.link.p50 >= 900000 && s.link.p50 <= 1000000);
    CHECK(s.total.p99 >= s.total.p95 && s.total.p95 >= s.total.p50);
    CHECK(s.period_dev.max_abs > 150000 && s.period_dev.max_abs < 250000);  // the 0.2 ms t_sof wobble
    CHECK(s.arrival_dev.max_abs > 0);
    CHECK(s.arrival_dev.stddev > 0);
}

TEST(gap_counter_endpoint_seq_and_adopt) {
    GapCounter g;  // strict: first seq must be 0 after ENABLE
    CHECK_EQ(g.observe(0), 0u);
    CHECK_EQ(g.observe(1), 0u);
    CHECK_EQ(g.observe(4), 2u);   // 2, 3 lost
    CHECK_EQ(g.observe(5), 0u);
    CHECK_EQ(g.lost(), 2u);
    CHECK_EQ(g.observe(5), 0u);   // duplicate
    CHECK_EQ(g.backward(), 1u);
    CHECK_EQ(g.observe(100), 94u);
    CHECK_EQ(g.lost(), 96u);
    g.reset();
    CHECK_EQ(g.observe(3), 3u);   // first message after ENABLE has seq 3: three were dropped before it
    GapCounter a(true);           // adopt: joined mid-stream
    CHECK_EQ(a.observe(1000), 0u);
    CHECK_EQ(a.observe(1002), 1u);
    GapCounter w(true);           // wrap-around
    w.observe(0xFFFFFFFEu);
    CHECK_EQ(w.observe(0xFFFFFFFFu), 0u);
    CHECK_EQ(w.observe(0u), 0u);
    CHECK_EQ(w.observe(2u), 1u);
}

TEST(ml_coverage_counts_frames_without_result) {
    MlCoverage m;
    for (uint32_t f = 0; f < 10; f++) m.on_meta(f, true);
    for (uint32_t f : {0u, 1u, 2u, 4u, 5u, 9u}) m.on_result(f);  // 3, 6, 7, 8 never answered
    CHECK_EQ(m.done(), 6u);
    CHECK_EQ(m.missing(), 4u);
    CHECK_EQ(m.pending(), 0u);
    // ml_every = 2: only the expected frames count
    MlCoverage e;
    for (uint32_t f = 0; f < 10; f++) e.on_meta(f, f % 2 == 0);
    for (uint32_t f : {0u, 2u, 4u, 6u, 8u}) e.on_result(f);
    CHECK_EQ(e.missing(), 0u);
    CHECK_EQ(e.done(), 5u);
}

TEST(tick_continuity) {
    TickContinuity t(197.0);
    for (uint32_t i = 0; i < 100; i++) t.observe(0xFFFFFF00u + i * 197u);  // wraps
    CHECK_EQ(t.discontinuities(), 0u);
    t.observe(0xFFFFFF00u + 100u * 197u + 5000u);  // jump
    CHECK_EQ(t.discontinuities(), 1u);
}
