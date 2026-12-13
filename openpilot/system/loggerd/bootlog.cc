#include <algorithm>
#include <cassert>
#include <sstream>
#include <string>
#include <vector>

#include "openpilot/cereal/messaging/messaging.h"
#include "common/params.h"
#include "common/swaglog.h"
#include "system/loggerd/logger.h"
#include "system/loggerd/zstd_writer.h"

// SIDEPOD (upload isolation, starpilot/sidepod/podlog/UPLOADS.md): the bootlog goes to comma connect, so journal / launch-log lines
// that name the side-pod stack are dropped. The words are starpilot/sidepod/podlog/pod_markers.txt, the file python's
// is_pod_text() uses (run from system/loggerd, like the manager does). If the file cannot be read the text is dropped whole.
static std::string drop_pod_lines(const std::string &text) {
  static const std::string kMarkers = "../../starpilot/sidepod/podlog/pod_markers.txt";
  std::vector<std::string> markers;
  std::istringstream mf(util::read_file(kMarkers));
  for (std::string m; std::getline(mf, m);) {
    std::transform(m.begin(), m.end(), m.begin(), ::tolower);
    if (!m.empty()) markers.push_back(m);
  }
  if (markers.empty()) return "";
  std::string out;
  for (size_t pos = 0; pos < text.size();) {  // lines keep their own line ending, so text without a pod word is returned unchanged
    size_t end = text.find('\n', pos);
    end = (end == std::string::npos) ? text.size() : end + 1;
    std::string line = text.substr(pos, end - pos), low = line;
    std::transform(low.begin(), low.end(), low.begin(), ::tolower);
    bool pod = std::any_of(markers.begin(), markers.end(), [&](const std::string &m) { return low.find(m) != std::string::npos; });
    if (!pod) out += line;
    pos = end;
  }
  return out;
}

static kj::Array<capnp::word> build_boot_log() {
  MessageBuilder msg;
  auto boot = msg.initEvent().initBoot();

  boot.setWallTimeNanos(nanos_since_epoch());

  std::string pstore = util::getenv("PSTORE_PATH", "/sys/fs/pstore");  // SIDEPOD: overridable so the real binary can be tested
  std::map<std::string, std::string> pstore_map = util::read_files_in_dir(pstore);

  int i = 0;
  auto lpstore = boot.initPstore().initEntries(pstore_map.size());
  for (auto& kv : pstore_map) {
    auto lentry = lpstore[i];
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

    const std::string result = drop_pod_lines(util::check_output(bootlog_commands[j]));  // SIDEPOD
    lentry.setValue(capnp::Data::Reader((const kj::byte*)result.data(), result.size()));
  }

  boot.setLaunchLog(drop_pod_lines(util::read_file("/tmp/launch_log")));  // SIDEPOD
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
