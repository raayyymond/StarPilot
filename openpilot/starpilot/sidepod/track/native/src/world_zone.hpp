// Package 3.  zone.py and edge.py.  sgn: +1 left, -1 right.
#pragma once
#include "world_types.hpp"
#include <cstdint>
#include <deque>
#include <vector>
namespace ptw {
struct EdgeFilter {
  int sgn = 1; double half_width = 0; bool has_since = false, has_last = false; double since = 0;
  struct { double t, dist, sigma, x0, x1; } last{};
  void init(int sgn_, double half_width_);
  Edge update(double t, const EdgeIn* e, const WorldCfg& c);                    // NULL = no news
};
double zone_overlap_p(const ZoneTrack& tk, const pt_zone_config& z, int sgn);   // the right side asked as the mirrored left; uses pt::p_overlap
bool quad_in_rect(const double q[][2], int k, double x0, double x1, double y0, double y1);   // zone.py quad_in_rect; k = 1..4 corners
enum AgainstKind { AGAINST_WEAK = 0, AGAINST_WITHHELD = 1 };
// NCELL is fixed (33 = 3 x 11): pw_create refuses cells_along != 11.  `c` points at the caller's WorldCfg, which must stay at its address.
struct SideZone {
  int sgn = 1; const WorldCfg* c = nullptr; const RulesCfg* rules = nullptr; pt_zone_config zone{};
  double cells[NCELL][2];
  struct View { double t; int cam; uint64_t seen; };
  std::deque<View> window;                                                      // bit i = cell i
  IdMap<double> latch, body;
  IdMap<double> mis;                                                            // rule mismatch: id -> last sighting that was off
  bool has_released = false, has_t0 = false, has_nl = false; double released_t = 0, t0 = 0, nl_since = 0, nl_last = 0;
  // state of the safety rules (rules.py)
  struct Against { double t; int cam, kind, n; };
  std::deque<Against> against;                                                  // boxes of one picture that speak against an empty zone
  bool has_ok = false; double ok_since = 0;                                     // free_dwell_s
  IdMap<int> kind;                                                              // class of a latched track
  IdMap<int> went;                                                              // long_hold: held although its track went elsewhere
  IdMap<double> body_s;                                                         // body_cap: s of body-only renewal while we moved
  IdMap<int> capped;                                                            // body_cap: the cap was reached
  bool has_prev = false, has_clear = false; double t_prev = 0, clear_t = 0;     // body_cap: the step before; last clear box in the zone
  IdMap<double> empty_since;                                                    // release_dwell_s, per latched track
  bool has_exp_since = false; double exp_since = 0;                             // the same for the expired hold
  bool has_expired = false; double expired = 0;                                 // expired_unknown
  // cfg and rules must stay at their addresses
  void init(int sgn_, const pt_zone_config& z, const WorldCfg& cfg, const RulesCfg& rules_);
  void add_against(double t, int kind_, int n, int cam);
  void set_zone(const pt_zone_config& z);                                       // window goes, holds stay
  void add_view(double t, const double origin[2], const Rays& r, int cam);
  void drop_camera(int cam);
  void restart(double t);
  void note_clear(double t) { has_clear = true; clear_t = t; }                  // body_cap
  void merged(int64_t old_id, int64_t new_id);
  double seen_share(double t, const Edge* e, bool has_after, double after, double within);   // within NaN: no age test (None)
  ZoneAnswer step(double t, const std::vector<ZoneTrack>& tracks, const Edge& e, int reason,
                  const std::vector<ZoneTrack>& tentative = {}, double speed = 0);      // publish() calls it on a copy
 private:
  int release_state(bool has_since, double& since, double t, double t_in);   // -1 not seen empty, 0 not long enough, 1 let go
  bool seen_enough_to_go(double t, double t_in);                              // long_hold
  bool stays(double t, const ZoneTrack& tk, double t_in);                     // long_hold: a held vehicle whose track is elsewhere
  void body_cap(double t, double speed, bool evidence);                       // rule body_cap
  void ordinary_again(int64_t id);                                            // long_hold: a kept hold no longer is one
  int why_not_free(double t, const std::vector<ZoneTrack>& tracks, const std::vector<ZoneTrack>& tentative);
 public:
};
uint64_t seen_through(const double cells[NCELL][2], const double origin[2], const Rays& r, const WorldCfg& c);
}  // namespace ptw
