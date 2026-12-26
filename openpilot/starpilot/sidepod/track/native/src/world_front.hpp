// Package 1.  own-car outline filter (ownmask.py version 2), measurement (measure.py), what a camera sees (views.py), front end (adapter.py).
#pragma once
#include <memory>
#include <cstdint>
#include <vector>
#include "world_types.hpp"
namespace ptw {
struct Lens {                                          // calibration.CameraModel, the parts used
  pw_lens c; double R[9], p[3]; double end;            // end = podcal.lens.rising_end(k)
  std::vector<double> tab_th, tab_td;                  // views._inverse_table (8000 entries, cut where td stops rising)
  void init(const pw_lens& l, const double R9[9], const double p3[3]);
  bool pixel_to_ray(double u, double v, double ray[3], double& theta) const;    // Newton, then bisection; false = NaN (beyond the model)
};
bool mask_cell(double u, double v, int width, int height, int rows, int cols, int& i, int& j);    // ownmask.mask_cell
struct BodyMask {
  int w = 0, h = 0, rows = 0, cols = 0; std::vector<uint8_t> m;
  void build(const pw_camera& c, double margin, bool handle_growth);
  bool on(double u, double v) const;
};
struct StillSpots {
  struct S { double u, v, first, last; }; std::vector<S> s;
  bool seen(double t, double u, double v);
};
struct OwnCarFilter {
  const pw_camera* cam = nullptr; const Lens* lens = nullptr; pt_zone_config zone{};
  BodyMask body, line_body; StillSpots spots;
  void init(const pw_camera& c, const Lens& l, const pt_zone_config& z);
  enum Why { OTHER = 0, INSIDE = 1, PART = 2 };                                // the Verdict.reason that rules.py 3c asks about
  int box(double t, int cls, const double kx[5], const double ky[5], Why* why = nullptr);   // OwnLevel; changes `spots`
  bool road_point(double u, double v, double& x, double& y, double& theta) const;          // false = None
  // adapter.speaks_against_empty
  bool speaks_against_empty(int cls, double score, const double kx[5], const double ky[5], Why why, double min_score) const;
};
double range_bias_sigma(double R, const MeasCfg& c);
double bias_keep(double view_change, bool camera_changed, const MeasCfg& c);
bool measure(const Lens& l, const pw_det& d, int own, const MeasCfg& c, BoxMeas& out);                                   // false = None
bool centre_from_corners(const BoxMeas& m, double heading, double L, double W, const MeasCfg& c, BoxMeas& out);           // false = None
double view_pd(const Lens& l, double az, double rng, const WorldCfg& c);                                                  // views.view_fn
struct FrontEnd {                                      // one camera
  std::unique_ptr<pw_camera> cam; Lens lens; OwnCarFilter own;
  void init(const pw_camera& c, const pt_zone_config& z);
  // boxes and rays REPLACE `out` (the reference returns new lists).  pw_reset also clears own.spots.s ("handle memory goes").
  // withheld: if given, how many of them the own-car filter withheld that reach into the zone of this camera's side (score at least min_score)
  void boxes(double t, const pw_det* d, int n, const MeasCfg& c, std::vector<BoxMeas>& out, double min_score = 0, int* withheld = nullptr);
  void rays(const pw_line* l, int n, const WorldCfg& c, Rays& out) const;       // 4x interpolation, cut at line_body, line_rays
};
}  // namespace ptw
