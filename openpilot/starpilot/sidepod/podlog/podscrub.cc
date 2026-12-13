// podscrub: stdin -> stdout through pod_isolation::scrub (docs 4). A test tool, and optional reuse for the diagnostics bundle (docs Q4).
// Optional argv[1]: a pod root directory; its `known_serials` file (written by podlogd) lists the serials that count as pod lines.
#include <iostream>
#include <iterator>
#include <string>
#include <vector>

#include "common/pod_isolation.h"

int main(int argc, char **argv) {
  std::ios::sync_with_stdio(false);
  const std::string in((std::istreambuf_iterator<char>(std::cin)), std::istreambuf_iterator<char>());
  const std::vector<std::string> serials = argc > 1 ? pod_isolation::read_known_serials(argv[1]) : std::vector<std::string>{};
  std::cout << pod_isolation::scrub(in, serials);
  return 0;
}
