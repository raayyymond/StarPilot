// Comma-only tests of podlinkd/podevent.h: names, rate limit, counts, the text. Built and run by tools/sidepod_link_cpp.sh.
#include "../podevent.h"
#include "../../link/tests/test.hpp"

#include <string>

using podlinkd::PodEventLog;
using podlinkd::pod_event_name;
using podlinkd::pod_event_text;

TEST(podevent_names_and_unknown_codes) {
    // every code of the pod's `enum EventCode`, so that two swapped names cannot pass
    const char* names[] = {"state", "crc_error", "host_silent", "fault", "link_up", "link_down",
                           "config_rejected", "watchdog", "blob", "throttle", "new_session"};
    for (int i = 0; i < 11; i++) CHECK(std::string(pod_event_name(static_cast<uint16_t>(i + 1))) == names[i]);
    CHECK(std::string(pod_event_name(0)) == "unknown");
    CHECK(std::string(pod_event_name(12)) == "unknown");
    CHECK(std::string(pod_event_name(65535)) == "unknown");
}

TEST(podevent_a_flood_is_rate_limited_per_code_and_counted) {
    PodEventLog log;
    uint64_t skipped = 99;
    int lines = 0;
    for (int i = 0; i < 1000; i++) lines += log.take(4, 1000000000ll + i * 1000000ll, &skipped) ? 1 : 0;   // 1000 in 1 s
    CHECK_EQ(lines, PodEventLog::kBurst);
    CHECK_EQ(log.count(4), 1000u);
    CHECK(log.take(1, 2000000000ll, &skipped));                    // another code is not held back by it
    CHECK_EQ(skipped, 0u);
    CHECK(log.take(4, 1000000000ll + PodEventLog::kRefillNs, &skipped));
    CHECK_EQ(skipped, 995u);                                       // the next line says how many were left out
    CHECK(!log.take(4, 1000000000ll + PodEventLog::kRefillNs + 1, &skipped));
}

TEST(podevent_unknown_codes_share_one_bucket_and_one_count) {
    PodEventLog log;
    CHECK(log.counts_json().empty());
    uint64_t skipped = 0;
    int lines = 0;
    for (int code = 100; code < 200; code++) lines += log.take(static_cast<uint16_t>(code), 5, &skipped) ? 1 : 0;
    CHECK_EQ(lines, PodEventLog::kBurst);
    CHECK(log.take(9, 5, &skipped));
    CHECK(log.counts_json() == ",\"podEv\":{\"unknown\":100,\"blob\":1}");
}

TEST(podevent_text_is_one_short_printable_line) {
    const std::string raw = std::string("cam0: a\nb\x01") + std::string(300, 'x');
    const std::string t = pod_event_text(raw.data(), raw.size());
    CHECK_EQ(t.size(), 120u);
    CHECK(t.compare(0, 10, "cam0: a?b?") == 0);
    CHECK(pod_event_text(nullptr, 0).empty());
}
