// Package 5 (world_tracker.hpp, the life half).  SKELETON: placeholders that do nothing / answer "none", EXCEPT find, in_margin, near_zone and
// zone_track, written at integration because package 4 calls them.  Owner: W5.
#include "world_tracker.hpp"

#include "internal.hpp"      // pt::zone_bsz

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
bool World::in_margin(double x, double y, double L, double W) const {
  const double m = cfg.zone_margin;
  for (int s = 0; s < 2; s++) {
    if (!(sides >> s & 1)) continue;
    double x0, x1, y0, y1;
    pt::zone_bsz(zone, s ? -1 : 1, x0, x1, y0, y1);
    if (x0 - m - L / 2 <= x && x <= x1 + m + L / 2 && y0 - m / 2 - W / 2 <= y && y <= y1 + m / 2 + W / 2) return true;
  }
  return false;
}
bool World::near_zone(const Track& k) const {
  const ZoneTrack zt = zone_track(k, pose, 0.0, 0.0);
  return in_margin(zt.x, zt.y, k.L, k.W);
}
ZoneTrack World::zone_track(const Track& k, const double pose_[3], double age, double ahead_s) const {
  const double c = std::cos(pose_[2]), s = std::sin(pose_[2]);
  const double* p = k.pos();
  const double dx = p[0] + k.vx() * ahead_s - pose_[0], dy = p[1] + k.vy() * ahead_s - pose_[1];
  ZoneTrack z{};
  z.id = k.id; z.cls = k.cls; z.x = c * dx + s * dy; z.h = wrap(k.h - pose_[2]); z.L = k.L; z.W = k.W;
  z.y = keep_off_ego(z.x, -s * dx + c * dy, z.h, k.L, k.W, zone);
  const double R[2][2] = {{c, s}, {-s, c}};
  double RP[2][2];
  for (int i = 0; i < 2; i++)
    for (int j = 0; j < 2; j++) RP[i][j] = R[i][0] * k.cov(0, j) + R[i][1] * k.cov(1, j);
  for (int i = 0; i < 2; i++)
    for (int j = 0; j < 2; j++) z.cov[i][j] = RP[i][0] * R[j][0] + RP[i][1] * R[j][1];
  const double head = cfg.head_sigma_deg * (PI / 180.0);
  z.cov[2][2] = head * head;
  z.age = age;
  z.p_exist = 1 - std::exp(-(cfg.pd_min > k.l ? cfg.pd_min : k.l));          // Python max(k.l, pd_min)
  z.t_body = k.t_body;
  return z;
}
Edge World::edge_of(int, const EdgeIn&) { return Edge{}; }
void World::publish(double, const double[3], const int*, pw_out&) const {}
Track* World::find(int64_t id) {
  for (Track& k : tracks)
    if (k.id == id) return &k;
  return nullptr;
}
}  // namespace ptw
