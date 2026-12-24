// Package 7: the C interface podtrack_world.h.  SKELETON: pw_abi / pw_sizeof / pw_config_* are real (they are fixed by the header and world_config.def);
// no tracker can be made yet and every call on one answers PT_ERR_ARG ("nothing has changed").  Owner: W7.
#include "world_tracker.hpp"

namespace {
struct Constant { const char* name; double value; };
constexpr Constant CONSTANTS[] = {
#define W(T, n, d) {#n, static_cast<double>(d)},
#define M(T, n, d) {#n, static_cast<double>(d)},
#include "world_config.def"
#undef W
#undef M
};
constexpr int N_CONSTANTS = static_cast<int>(sizeof(CONSTANTS) / sizeof(CONSTANTS[0]));
}  // namespace

extern "C" {
int pw_abi(void) { return PW_ABI; }

int pw_sizeof(int which) {
  switch (which) {
    case 0: return static_cast<int>(sizeof(pw_camera));
    case 1: return static_cast<int>(sizeof(pw_det));
    case 2: return static_cast<int>(sizeof(pw_line));
    case 3: return static_cast<int>(sizeof(pw_edge));
    case 4: return static_cast<int>(sizeof(pw_picture));
    case 5: return static_cast<int>(sizeof(pw_track_out));
    case 6: return static_cast<int>(sizeof(pw_zone_out));
    case 7: return static_cast<int>(sizeof(pw_out));
    case 8: return static_cast<int>(sizeof(pw_stats));
    case 9: return static_cast<int>(sizeof(pw_lens));
    default: return -1;
  }
}

int pw_config_count(void) { return N_CONSTANTS; }
const char* pw_config_name(int i) { return i >= 0 && i < N_CONSTANTS ? CONSTANTS[i].name : nullptr; }
double pw_config_default(int i) { return i >= 0 && i < N_CONSTANTS ? CONSTANTS[i].value : ptw::NaN; }

pw_tracker* pw_create(const pt_zone_config*, int, const double*, int) { return nullptr; }
void pw_destroy(pw_tracker*) {}
int pw_reset(pw_tracker*) { return PT_ERR_ARG; }
int pw_set_zone(pw_tracker*, const pt_zone_config*) { return PT_ERR_ARG; }
int pw_set_camera(pw_tracker*, const pw_camera*, int) { return PT_ERR_ARG; }
int pw_remove_camera(pw_tracker*, int, int) { return PT_ERR_ARG; }
int pw_frame(pw_tracker*, const pw_picture*) { return PT_ERR_ARG; }
int pw_publish(pw_tracker*, double, const double[3], const int*, const pw_out**) { return PT_ERR_ARG; }
int pw_get_stats(pw_tracker*, pw_stats*) { return PT_ERR_ARG; }
}  // extern "C"
