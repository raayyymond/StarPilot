// podscrub: stdin -> stdout through pod_isolation::scrub (docs 4). A test tool, and optional reuse for the diagnostics bundle (docs Q4).
#include <iostream>
#include <iterator>
#include <string>

#include "common/pod_isolation.h"

int main() {
  std::ios::sync_with_stdio(false);
  const std::string in((std::istreambuf_iterator<char>(std::cin)), std::istreambuf_iterator<char>());
  std::cout << pod_isolation::scrub(in);
  return 0;
}
