#pragma once
// Options a release build of podlinkd refuses: they exist for tests and benches (a unix-socket transport instead of USB, recording, an injected
// write delay, the preferences check hook, no realtime scheduling, the period of the USB counters line, shortened over-temperature times).  `SIDEPOD_RELEASE` is defined by the release build (see
// openpilot/common/sidepod_release.h); a development build accepts everything.
#include <string>

namespace podlinkd {
inline bool refused_in_release(const std::string &flag) {
#ifdef SIDEPOD_RELEASE
    return flag == "--transport" || flag == "--record-dir" || flag == "--fault-write-delay-ms" || flag == "--fault-hold-bytes" || flag == "--check-prefs" || flag == "--no-realtime" || flag == "--usb-counters-ms" || flag == "--test-overtemp-second-ms" || flag == "--fault-clear-sends" || flag == "--fault-no-xattr";
#else
    (void)flag;
    return false;
#endif
}
}  // namespace podlinkd
