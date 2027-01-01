// Types of the native world tracker, shared by every world_*.cpp.  FROZEN by the port plan: a package that needs a change asks, it does not edit.
#pragma once
#include <array>
#include <cmath>
#include <cstdint>
#include <deque>
#include <limits>
#include <utility>
#include <vector>
#include "numerics.hpp"
#include "../podtrack_world.h"

namespace ptw {
using pt::PI; using pt::TWO_PI; using pt::INF;
constexpr double NaN = std::numeric_limits<double>::quiet_NaN();
constexpr int NB = 72, NCELL = 33, MAX_LIVE = 64;
enum OwnLevel { CLEAR = 0, PARTIAL = 1, OWN = 2 };

struct WorldCfg {
#define W(T, n, d) T n = d;
#define M(T, n, d)
#include "world_config.def"
#undef W
#undef M
};
struct MeasCfg {
#define W(T, n, d)
#define M(T, n, d) T n = d;
#include "world_config.def"
#undef W
#undef M
};

// ZoneRules (rules.py); default-constructed = the Python default, the strict set
struct RulesCfg {
#define R(T, n, d) T n = d;
#define O(n, d) double n = d;
#include "world_rules.def"
#undef R
#undef O
};

inline double wrap(double a) { return pt::wrap_pi(a); }
inline int group(int cls) { return cls <= 1 ? 0 : cls == 3 ? 2 : 1; }    // vehicles / two-wheelers / persons; cls is 0..4, checked at the C interface
inline bool vehicle(int cls) { return cls == 0 || cls == 1; }
struct Prior { double L, sL, W, sW; };
constexpr Prior PRIOR[5] = {{4.6, .35, 1.85, .10}, {7.5, 2.0, 2.5, .12}, {1.9, .2, .7, .1}, {.6, .05, .6, .05}, {1.8, .2, .6, .1}};
constexpr double CORN[4][2] = {{.5, .5}, {.5, -.5}, {-.5, -.5}, {-.5, .5}};    // FL FR RR RL, units of (length, width)

struct CamId { int side = 0, view = 0; int bit() const { return side * 2 + view; } };    // 0..3

// track/measure.py BoxMeas.  has_az false: the centre has no road point.
struct BoxMeas {
  int cls = 0; double score = 0; int own = CLEAR;
  double origin[2] = {0, 0}, lens_h = 0;
  bool has_az = false, from_corners = false;
  double az = NaN, lr = NaN, s_az = NaN, s_lr = NaN, s_b = NaN;
  double pt_az[5], pt_R[5], pt_th[5];
  bool pt_ok[5], pt_cut[5];
};

// tracker.py _Box: one box in the road-fixed frame.  `m` points into the picture's list.
struct Box {
  const BoxMeas* m = nullptr;
  int i = 0, cls = 0, own = CLEAR; double score = 0;
  double az = 0, lr = 0, R = 0, sa = 0, sr = 0, sb = 0;
  bool centre_ok = true;
  double paz[4], pR[4]; bool pok[4], pcut[4];
};

struct Rays { std::vector<double> az, rng; };          // vehicle frame, from the lens

struct Edge {                                          // edge.py NearEdge
  bool valid = false; double dist = NaN, sigma = NaN, x_from = NaN, x_to = NaN, age = NaN; int line_id = -1; bool slot = false;
};
struct EdgeIn { int kind = PW_EDGE_NONE; Edge near; int n = 0; const double *xs = nullptr, *ys = nullptr, *var = nullptr; const uint8_t* known = nullptr; };

// a small map id -> value, kept in ascending id order (Python dicts are only ever looked up by id, never walked in insertion order)
template <class V> struct IdMap {
  std::vector<std::pair<int64_t, V>> v;
  V* find(int64_t id) { for (auto& e : v) if (e.first == id) return &e.second; return nullptr; }
  const V* find(int64_t id) const { return const_cast<IdMap*>(this)->find(id); }
  V& at(int64_t id, V init) {                          // setdefault
    size_t i = 0; while (i < v.size() && v[i].first < id) i++;
    if (i == v.size() || v[i].first != id) v.insert(v.begin() + static_cast<long>(i), {id, init});
    return v[i].second;
  }
  void set(int64_t id, V x) { at(id, x) = x; }
  void erase(int64_t id) { for (size_t i = 0; i < v.size(); i++) if (v[i].first == id) { v.erase(v.begin() + static_cast<long>(i)); return; } }
};

struct Track {                                         // tracker.py Track; the same names
  int64_t id = 0; int cls = 0;
  double t0 = 0, t_seen = 0, t_clear = 0, t_body = -INF;
  double mis_since = INF, mis_seen = -INF;              // rule mismatch
  double cls_w[5] = {0, 0, 0, 0, 0};                   // 0 = never voted; the class with the largest weight, smallest number on a tie
  bool stand = true, conf = false, in_view = true, occluded = false;
  double p_stand = .5, az_last = 0;
  double xS[3], PS[3][3], xM[5], PM[5][5];             // (x, y, b)   (x, y, vx, vy, b)
  int cam = -1;                                        // CamId::bit() of the last camera, -1 none
  double last_cam_t[4] = {-INF, -INF, -INF, -INF};     // -INF = no entry
  double l = 0, rate = .6, n_opp = 4, score_mean = 0; int hits = 1;
  double hist[NB] = {}, h = 0, L = 0, vL = 0, W = 0, vW = 0; int n_shape = 0;
  IdMap<double> ov; IdMap<int> twin, distinct;
  const double* pos() const { return stand ? xS : xM; }
  double vx() const { return stand ? 0.0 : xM[2]; }
  double vy() const { return stand ? 0.0 : xM[3]; }
  double cov(int i, int j) const { return stand ? PS[i][j] : PM[i][j]; }
};

struct Held { int cls = 0; double pos[2], h = 0, L = 0, W = 0, cov[2][2], l = 0; bool car = false; };    // tracker.py self.held

struct ZoneTrack { int64_t id; int cls; double x, y, h, L, W, cov[3][3], age, p_exist, t_body; bool both = false; };
struct ZoneAnswer { int state = PW_UNKNOWN, cause = PW_CAUSE_NONE, reason = 0; bool narrow = false; double share = 0, probability = 0; std::vector<int64_t> ids; int block = PW_BLOCK_NONE; };
}  // namespace ptw
