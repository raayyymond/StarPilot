// World helper (review 2, mutant X5): a marked C++ pod test process. It logs through common/swaglog.cc with cloudlog(), the path every C++ pod
// process (podlinkd) uses, so that a C++ side of the swaglog routing that stops honouring the marker (common/hardware/hw.h) is seen by the WORLD:
// the line would then reach logmessaged and the stock swaglog / rlog. usage: cpp_canary <seconds>   (started with SIDEPOD_PROC=1)
#include <chrono>
#include <cstdlib>
#include <thread>

#include "common/swaglog.h"

int main(int argc, char **argv) {
  const double seconds = argc > 1 ? atof(argv[1]) : 3.0;
  const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
  for (int n = 0; std::chrono::steady_clock::now() < end; n++) {
    if (n % 20 == 0) {
      cloudlog(CLOUDLOG_DEBUG, "PODLOGMARK_debug cpp canary link up serial PODSN7F3A91C2 %d", n);
      cloudlog(CLOUDLOG_INFO, "PODLOGMARK_info cpp canary podlinkd %d", n);
      cloudlog(CLOUDLOG_WARNING, "PODLOGMARK_warning cpp canary podlinkd %d", n);
      cloudlog(CLOUDLOG_ERROR, "PODLOGMARK_error cpp canary podlinkd %d", n);
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  return 0;
}
