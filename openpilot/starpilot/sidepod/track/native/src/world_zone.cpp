// Package 3 (world_zone.hpp).  SKELETON: every function is a placeholder that does nothing / answers "unknown".  Owner: W3.
#include "world_zone.hpp"

namespace ptw {
void EdgeFilter::init(int, double) {}
Edge EdgeFilter::update(double, const EdgeIn*, const WorldCfg&) { return Edge{}; }
double zone_overlap_p(const ZoneTrack&, const pt_zone_config&, int) { return NaN; }
void SideZone::init(int, const pt_zone_config&, const WorldCfg&) {}
void SideZone::set_zone(const pt_zone_config&) {}
void SideZone::add_view(double, const double[2], const Rays&, int) {}
void SideZone::drop_camera(int) {}
void SideZone::restart(double) {}
void SideZone::merged(int64_t, int64_t) {}
double SideZone::seen_share(double, const Edge*, bool, double) { return 0.0; }
ZoneAnswer SideZone::step(double, const std::vector<ZoneTrack>&, const Edge&, int) { return ZoneAnswer{}; }
uint64_t seen_through(const double[NCELL][2], const double[2], const Rays&, const WorldCfg&) { return 0; }
}  // namespace ptw
