// Package 5 (world_tracker.hpp, the life half).  SKELETON: every function is a placeholder that does nothing / answers "none".  Owner: W5.
#include "world_tracker.hpp"

namespace ptw {
void World::init(const pt_zone_config&, int, const WorldCfg&, const MeasCfg&) {}
void World::reset() {}
void World::restart(double) {}
void World::set_zone(const pt_zone_config&) {}
void World::set_calibration(int) {}
void World::remove_camera(int) {}
void World::stage_twins(Work&) {}
void World::stage_births(const Pic&, Work&) {}
void World::stage_exclude() {}
void World::stage_guard() {}
void World::stage_prune() {}
void World::stage_forget_dead() {}
void World::stage_zones(const Pic&, Work&) {}
void World::merge(Track&, Track&) {}
bool World::in_margin(double, double, double, double) const { return false; }
bool World::near_zone(const Track&) const { return false; }
ZoneTrack World::zone_track(const Track&, const double[3], double, double) const { return ZoneTrack{}; }
Edge World::edge_of(int, const EdgeIn&) { return Edge{}; }
void World::publish(double, const double[3], const int*, pw_out&) const {}
Track* World::find(int64_t) { return nullptr; }
}  // namespace ptw
