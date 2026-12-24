// Package 7: bench of the native world tracker .  SKELETON; no build rule: a named binary in the Makefile must also be
// registered in common/pod_isolation (test_static).  By hand, in track/native after `make`: g++ -std=c++17 -I. -Isrc tools/bench_world.cpp build/*.o  Owner: W7.
#include <cstdio>

#include "podtrack_world.h"

int main() {
  std::printf("pw_abi %d: no bench yet\n", pw_abi());
  return 0;
}
