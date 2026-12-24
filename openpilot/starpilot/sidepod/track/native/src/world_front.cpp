// Package 1 (world_front.hpp).  SKELETON: every function is a placeholder that does nothing / answers "none".  Owner: W1.
#include "world_front.hpp"

namespace ptw {
void Lens::init(const pw_lens&, const double[9], const double[3]) {}
bool Lens::pixel_to_ray(double, double, double[3], double&) const { return false; }
bool mask_cell(double, double, int, int, int, int, int&, int&) { return false; }
void BodyMask::build(const pw_camera&, double, bool) {}
bool BodyMask::on(double, double) const { return false; }
bool StillSpots::seen(double, double, double) { return false; }
void OwnCarFilter::init(const pw_camera&, const Lens&, const pt_zone_config&) {}
int OwnCarFilter::box(double, int, const double[5], const double[5]) { return CLEAR; }
double range_bias_sigma(double, const MeasCfg&) { return NaN; }
double bias_keep(double, bool, const MeasCfg&) { return NaN; }
bool measure(const Lens&, const pw_det&, int, const MeasCfg&, BoxMeas&) { return false; }
bool centre_from_corners(const BoxMeas&, double, double, double, const MeasCfg&, BoxMeas&) { return false; }
double view_pd(const Lens&, double, double, const WorldCfg&) { return NaN; }
void FrontEnd::init(const pw_camera&, const pt_zone_config&) {}
void FrontEnd::boxes(double, const pw_det*, int, const MeasCfg&, std::vector<BoxMeas>&) {}
void FrontEnd::rays(const pw_line*, int, const WorldCfg&, Rays&) const {}
}  // namespace ptw
