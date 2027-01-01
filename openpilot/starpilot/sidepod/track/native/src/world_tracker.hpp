// Packages 4 (world_step.cpp) and 5 (world_life.cpp).  tracker.py.  Stage functions so that each can be tested alone from an injected state.
// Tracks are walked in ascending id at every place (they are appended with rising ids and only filtered).
#pragma once
#include "world_filters.hpp"
#include "world_front.hpp"
#include "world_zone.hpp"
#include <cstdint>
#include <utility>
#include <vector>
namespace ptw {
struct Pic {                                           // tracker.py Picture after the front end
  double t = 0; bool has_now = false; double now = 0;
  CamId cam; double origin[2] = {0, 0}, pose[3] = {0, 0, 0}, speed = 0;
  std::vector<BoxMeas> boxes; Rays rays; const Lens* lens = nullptr;             // lens NULL: `flat_view` is used (synthetic scenes)
  double (*flat_view)(int cam, double az, double rng) = nullptr;
  bool placer = true;                                                           // false: corner boxes keep their centre guess (Picture.placer None)
  EdgeIn edge[2]; int reason[2] = {0, 0};
  int withheld[2] = {0, 0};                             // by side: boxes the own-car filter withheld that reach into that zone
};
struct Pair { int64_t id; Box b; };
struct Work {                                          // what one picture hands from stage to stage
  double O[2], psi, lag; std::vector<Box> boxes; std::vector<Pair> pairs; std::vector<int64_t> used_t, body; std::vector<uint8_t> used_b;
};
struct World {
  WorldCfg cfg; MeasCfg mc; pt_zone_config zone{}; int sides = 1;
  RulesCfg rules;                                       // set before init(); zones[] keeps a pointer to it
  std::vector<Track> tracks; int64_t next_id = 1;
  bool has_t = false, has_still = false, has_ahead = false, has_back = false;
  double t = 0, pose[3] = {0, 0, 0}, speed = 0, still_since = 0, ahead = 0, back = 0;
  int reason[2] = {0, 0};
  SideZone zones[2]; EdgeFilter edge_filters[2]; Edge edges[2];
  bool has_map[2] = {false, false}; double map_t[2] = {0, 0}; Edge map_edge[2];
  bool has_answer[2] = {false, false}; ZoneAnswer answers[2];
  std::vector<std::pair<int64_t, Held>> held;                                   // ascending id
  pw_stats stats{};
  // Set where the reference would raise (update / shape_update false, det <= 0, update_scalar NaN from finite inputs, math.log(0), a singular
  // matrix).  pw_frame / pw_publish then return PT_ERR_INTERNAL and the caller resets; reset() clears it.  The stage functions stay void.
  mutable bool failed = false;
  // --- world_step.cpp (package 4)
  bool time_guard(double t, bool has_now, double now);                          // uses restart()
  bool frame(const Pic& p);                                                     // false = refused; the stage order of tracker.py frame()
  void begin(const Pic& p, Work& w);                                            // predict or lag, pose, still_since, O, psi
  void stage_boxes(const Pic& p, Work& w);
  void stage_slow(const Pic& p, Work& w);
  void stage_pair(const Pic& p, Work& w);
  void stage_reattach(const Pic& p, Work& w);
  void stage_update(const Pic& p, Work& w);
  void stage_body(const Pic& p, Work& w);
  void stage_distinct(Work& w);
  void stage_miss(const Pic& p, Work& w);
  bool world_box(const BoxMeas& m, const BoxMeas& placed, int i, double psi, Box& out) const;
  Box for_track(const Pic& p, const Track& k, const Box& b, double psi) const;
  bool row(const Track& k, double& heading) const;                              // _row
  void confirm(Track& k);
  void mismatch(const Pic& p, Track& k, const Box& b, const double O[2]);        // rule mismatch (_mismatch)
  // --- world_life.cpp (package 5)
  // zones[].init keeps a POINTER to this->cfg: a World is never copied or moved after init (or the pointers are set again).
  // set_zone and restart build the edge filters anew (EdgeFilter::init), as the reference makes new ones.
  void init(const pt_zone_config& z, int sides_, const WorldCfg& c, const MeasCfg& m);
  void reset(); void restart(double t); void set_zone(const pt_zone_config& z); void set_calibration(int cam); void remove_camera(int cam);
  void stage_twins(Work& w);
  void stage_births(const Pic& p, Work& w);
  void stage_exclude(); void stage_guard(); void stage_prune(); void stage_forget_dead();
  void stage_zones(const Pic& p, Work& w);                                      // edges, box rays, answers, held
  void merge(Track& keep, Track& gone);
  bool in_margin(double x, double y, double L, double W) const;
  bool near_zone(const Track& k) const;
  ZoneTrack zone_track(const Track& k, const double pose_[3], double age, double ahead_s) const;
  Edge edge_of(int side, const EdgeIn& e);
  void publish(double t_ref, const double pose_[3], const int* reason_, pw_out& out) const;
  std::vector<ZoneTrack> tentative_tracks(const double pose_[3], double ahead_s) const;    // _tentative
  bool box_in_zone(const BoxMeas& m, int side) const;           // _box_in_zone, margin 0
  Track* find(int64_t id);
};
}  // namespace ptw
