#include <algorithm>
#include <cassert>
#include <sstream>
#include <string>
#include <vector>

#include "openpilot/cereal/messaging/messaging.h"
#include "common/params.h"
#include "common/pod_isolation.h"  // SIDEPOD
#include "common/sidepod_release.h"  // SIDEPOD
#include "common/swaglog.h"
#include "system/loggerd/logger.h"
#include "system/loggerd/zstd_writer.h"

static kj::Array<capnp::word> build_boot_log() {
  MessageBuilder msg;
  auto boot = msg.initEvent().initBoot();

  boot.setWallTimeNanos(nanos_since_epoch());

  // SIDEPOD: the serials the pod side has seen (<pod root>/known_serials, written by podlogd) are pod lines in the text below
  const auto pod_serials = pod_isolation::read_known_serials(sidepod_release::dev_getenv("POD_LOG_ROOT", Hardware::PC() ? Path::comma_home() + "/media/0/podlog" : std::string("/data/media/0/podlog")));

  std::string pstore = sidepod_release::dev_getenv("PSTORE_PATH", "/sys/fs/pstore");  // SIDEPOD: overridable so the real binary can be tested (not in a release)
  std::map<std::string, std::string> pstore_map = util::read_files_in_dir(pstore);

  int i = 0;
  auto lpstore = boot.initPstore().initEntries(pstore_map.size());
  for (auto& kv : pstore_map) {
    auto lentry = lpstore[i];
    kv.second = pod_isolation::scrub(kv.second, pod_serials);  // SIDEPOD: comma connect gets stock information only
    lentry.setKey(kv.first);
    lentry.setValue(capnp::Data::Reader((const kj::byte*)kv.second.data(), kv.second.size()));
    i++;
  }

  // Gather output of commands
  std::vector<std::string> bootlog_commands = {
    "[ -x \"$(command -v journalctl)\" ] && journalctl -b -n 2000 -o short-monotonic --no-pager",
  };


  auto commands = boot.initCommands().initEntries(bootlog_commands.size());
  for (int j = 0; j < bootlog_commands.size(); j++) {
    auto lentry = commands[j];

    lentry.setKey(bootlog_commands[j]);

    const std::string result = pod_isolation::scrub(util::check_output(bootlog_commands[j]), pod_serials);  // SIDEPOD
    lentry.setValue(capnp::Data::Reader((const kj::byte*)result.data(), result.size()));
  }

  boot.setLaunchLog(pod_isolation::scrub(util::read_file("/tmp/launch_log"), pod_serials));  // SIDEPOD
  return capnp::messageToFlatArray(msg);
}

int main(int argc, char** argv) {
  const std::string id = logger_get_identifier("BootCount");
  const std::string path = Path::log_root() + "/boot/" + id + ".zst";
  LOGW("bootlog to %s", path.c_str());

  // Open bootlog
  bool r = util::create_directories(Path::log_root() + "/boot/", 0775);
  assert(r);

  const std::string provider = Params().get("ConnectProvider");
  const std::string cloud = provider.empty() ? "comma" : provider;
  const std::string marker = Path::log_root() + "/boot/.cloud-" + id + ".zst";
  const bool tagged = logger_write_cloud_marker(marker, cloud);
  assert(tagged);

  ZstdFileWriter file(path, LOG_COMPRESSION_LEVEL);
  // Write initdata
  file.write(logger_build_init_data().asBytes());
  // Write bootlog
  file.write(build_boot_log().asBytes());

  // Write out bootlog param to match routes with bootlog
  Params().put("CurrentBootlog", id.c_str());

  return 0;
}
