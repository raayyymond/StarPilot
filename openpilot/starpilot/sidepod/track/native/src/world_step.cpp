// Package 4 (world_tracker.hpp, the step half).  SKELETON: every function is a placeholder; frame() refuses every picture.  Owner: W4.
#include "world_tracker.hpp"

namespace ptw {
bool World::time_guard(double, bool, double) { return false; }
bool World::frame(const Pic&) { return false; }
void World::begin(const Pic&, Work&) {}
void World::stage_boxes(const Pic&, Work&) {}
void World::stage_slow(const Pic&, Work&) {}
void World::stage_pair(const Pic&, Work&) {}
void World::stage_reattach(const Pic&, Work&) {}
void World::stage_update(const Pic&, Work&) {}
void World::stage_body(const Pic&, Work&) {}
void World::stage_distinct(Work&) {}
void World::stage_miss(const Pic&, Work&) {}
bool World::world_box(const BoxMeas&, const BoxMeas&, int, double, Box&) const { return false; }
Box World::for_track(const Pic&, const Track&, const Box& b, double) const { return b; }
bool World::row(const Track&, double&) const { return false; }
void World::confirm(Track&) {}
}  // namespace ptw
