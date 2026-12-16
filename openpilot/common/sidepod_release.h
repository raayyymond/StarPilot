#pragma once
// The C++ half of the release switch (python: starpilot/sidepod/release.py, common/pod_isolation.py dev_env).  `SIDEPOD_RELEASE` is defined by the
// release build (tools/release/build_sidepod_release.py sets it for scons; SConstruct turns it into -DSIDEPOD_RELEASE).  A development switch of C++
// code is read ONLY through dev_getenv: in a release it is compiled to "unset".
#include <cstdlib>
#include <string>

namespace sidepod_release {
#ifdef SIDEPOD_RELEASE
inline constexpr bool kRelease = true;
#else
inline constexpr bool kRelease = false;
#endif

inline std::string dev_getenv(const char *name, const std::string &default_val = "") {
  if (kRelease) return default_val;
  const char *v = std::getenv(name);
  return (v && *v) ? std::string(v) : default_val;
}
}  // namespace sidepod_release
