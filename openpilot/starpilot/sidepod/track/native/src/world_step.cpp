// Package 4 (world_tracker.hpp, the step half).  SKELETON: placeholders, frame() refuses every picture, EXCEPT row, written at integration because
// package 5 calls it (a birth updates the shape).  Owner: W4.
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
bool World::row(const Track& k, double& heading) const {
  if (!k.stand || !has_still || t - still_since < cfg.row_still_s) return false;
  double cs = 0, sn = 0;
  int n = 0;
  const double* p = k.pos();
  for (const Track& o : tracks) {
    if (o.id == k.id || !o.conf || !o.stand || (o.cls != 0 && o.cls != 1) || o.n_shape < cfg.row_shape_min) continue;
    const double dx = o.pos()[0] - p[0], dy = o.pos()[1] - p[1];
    if (dx * dx + dy * dy > cfg.row_dist * cfg.row_dist) continue;
    cs += std::cos(2 * o.h);
    sn += std::sin(2 * o.h);
    n++;
  }
  if (n < cfg.row_min_n || std::hypot(cs, sn) < cfg.row_agree * n) return false;
  heading = std::atan2(sn, cs) / 2;
  return true;
}
void World::confirm(Track&) {}
}  // namespace ptw
