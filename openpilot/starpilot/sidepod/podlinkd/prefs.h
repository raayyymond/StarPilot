// SidePodPreferences (the strict JSON document of preferences.py) and the pl_config it implies for one pod.
#pragma once

#include <string>

#include "../link/msg.hpp"
#include "types.h"

namespace podlinkd {

// Parse and check the document with the same rules as preferences.decode(): exact key set, types, enums, ranges,
// one pod per side. On any failure *out is the disabled default (valid = false) and false is returned.
bool parse_prefs(const std::string& raw, Prefs* out);

// What the pod should be told. `pref` is the entry for the pod's serial (nullptr: connected but unassigned).
// Unassigned pods, disabled or invalid preferences and offroad "auto" mode give STANDBY with no streams.
// Never exceeds what the pod advertised (caps); the codec falls back to the other one if only that is advertised.
struct PodConfig {
    pl_config cfg;
    bool active = false;             // mode ACTIVE requested
};
// sharing_pods: how many pods are connected and assigned right now (>= 1: this one); the link budget is divided among them.
PodConfig compute_config(const Settings& s, const PodPref* pref, const pl::Caps& caps, int sharing_pods = 1);

// Preset names -> video kbit/s per camera (0 = no video).
int preset_kbps(const std::string& video);

}  // namespace podlinkd
