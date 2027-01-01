// Package 4 (world_tracker.hpp, the step half): tracker.py, the time guard, the order of one picture and stages 1-6 and 8, rule for rule.  Owner: W4.
//
// Where Python would raise (math.log of a value <= 0, math.sin / cos of an infinite angle, a division by a Python float zero, math.exp
// overflow, a leaf that says so) World::failed is set and the picture ends there, as the exception would end it.
#include "world_tracker.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace ptw {
namespace {

// Python's max(a, b) / min(a, b) keep the first argument unless the second is strictly larger / smaller (this decides what NaN does).
inline double py_max(double a, double b) { return b > a ? b : a; }
inline double py_min(double a, double b) { return b < a ? b : a; }

// a < b for sort keys, NaN after every number: std::sort needs an order even for keys that never compare.
inline bool key_less(double a, double b) { return std::isnan(b) ? !std::isnan(a) : a < b; }
inline bool key_differs(double a, double b) { return key_less(a, b) || key_less(b, a); }

inline bool has_id(const std::vector<int64_t>& v, int64_t id) { return std::find(v.begin(), v.end(), id) != v.end(); }

// lens position of the picture on the road, direction and distance of a track from it
struct Seen { double r, az; };
inline Seen seen_from(const Track& k, const double O[2]) {
  const double dx = k.pos()[0] - O[0], dy = k.pos()[1] - O[1];
  return {std::hypot(dx, dy), std::atan2(dy, dx)};
}

struct Innovs { Innov<3> S; Innov<5> M; };
inline Innovs innov(const Track& k, const Box& b, const double O[2], double lag) {
  return {innovation<3>(k.xS, k.PS, b.az, b.lr, b.sa, b.sr, O, lag), innovation<5>(k.xM, k.PM, b.az, b.lr, b.sa, b.sr, O, lag)};
}

// the gate of pairing and of the body boxes: the standing guess counts only while it is believed at all
inline double gate_d2(const Track& k, const Innovs& in, const WorldCfg& c) {
  return py_min(k.p_stand > c.pair_stand_min ? in.S.d2 : INF, in.M.d2);
}

inline double gain(double score, const WorldCfg& c) {
  const double values[5] = {c.gain_values_0, c.gain_values_1, c.gain_values_2, c.gain_values_3, c.gain_values_4};
  return values[(score >= c.gain_scores_0) + (score >= c.gain_scores_1) + (score >= c.gain_scores_2) + (score >= c.gain_scores_3)];
}

// Track.vote: the largest weight wins, the smallest class number on a tie.  A weight of 0 is "never voted".
void vote(Track& k, int cls, double score, double decay) {
  for (double& w : k.cls_w)
    if (w != 0) w *= decay;
  k.cls_w[cls] += score;
  int best = -1;
  for (int c = 0; c < 5; c++)
    if ((k.cls_w[c] != 0 || c == cls) && (best < 0 || k.cls_w[c] > k.cls_w[best])) best = c;
  k.cls = best;
}

// _length: ln(flat-road length / class length) and its variance of a car whose four corners are all seen.  false = None.
bool length_reading(const Track& k, const Box& b, const WorldCfg& c, bool& failed, double& ln, double& var) {
  if (!c.len_on || k.cls != 0 || b.cls != 0 || b.R > c.len_max_r) return false;
  for (int i = 0; i < 4; i++)
    if (!(b.pok[i] && !b.pcut[i])) return false;
  double gx[4], gy[4];
  for (int i = 0; i < 4; i++) {
    gx[i] = b.pR[i] * std::cos(b.paz[i]);
    gy[i] = b.pR[i] * std::sin(b.paz[i]);
  }
  const double L = std::hypot((gx[0] + gx[1] - gx[2] - gx[3]) / 2, (gy[0] + gy[1] - gy[2] - gy[3]) / 2);
  if (!(c.len_l_min < L && L < c.len_l_max)) return false;
  if (std::isinf(b.az - k.h)) {
    failed = true;
    return false;
  }
  const double asp = std::fabs(std::sin(b.az - k.h));
  const double sig = c.len_factor * (c.len_sigma + c.len_sigma_per_m * b.R) * py_max(1.0, c.len_min_aspect / py_max(asp, c.len_asp_floor));
  ln = std::log(L / PRIOR[0].L);
  var = sig * sig;
  return true;
}

// update_scalar as a term of the log likelihood; a NaN from finite inputs is where the reference raises
template <int N> double scalar_term(double x[N], double P[N][N], int i, double reading, double var, const WorldCfg& c, bool& failed) {
  const double y = reading - x[i];
  const bool finite = std::isfinite(y) && std::isfinite(var) && std::isfinite(P[i][i]);
  const double d = update_scalar<N>(x, P, i, y, var, c.len_outlier);
  if (finite && std::isnan(d)) failed = true;
  return py_min(d, c.d2_max);
}

void shape(World& w, Track& k, const Box& b, const double O[2], double psi) {
  double heading = 0;
  const bool has_row = vehicle(k.cls) && w.row(k, heading);
  if (!shape_update(k, b, O, psi, w.cfg, has_row ? &heading : nullptr)) w.failed = true;
}

// _update: one paired track and its box
void update_track(World& w, const Pic& p, Track& k, const Box& b, const Work& wk) {
  const WorldCfg& c = w.cfg;
  const Innovs in = innov(k, b, wk.O, wk.lag);
  if (in.S.det <= 0 || in.M.det <= 0) {                // math.log
    w.failed = true;
    return;
  }
  double lS = -0.5 * py_min(in.S.d2, c.d2_max) - 0.5 * std::log(in.S.det);
  double lM = -0.5 * py_min(in.M.d2, c.d2_max) - 0.5 * std::log(in.M.det);
  if (!update<3>(k.xS, k.PS, in.S, c.gate) || !update<5>(k.xM, k.PM, in.M, c.gate)) {
    w.failed = true;
    return;
  }
  double ln = 0, var = 0;
  if (length_reading(k, b, c, w.failed, ln, var)) {    // the length the box shows on the flat road is a second reading of the range error
    lS -= 0.5 * scalar_term<3>(k.xS, k.PS, 2, ln, var, c, w.failed);
    lM -= 0.5 * scalar_term<5>(k.xM, k.PM, 4, ln, var, c, w.failed);
  }
  const double rest = 1 - k.p_stand;
  if (w.failed || rest == 0 || k.p_stand / rest <= 0) {        // division by zero, math.log
    w.failed = true;
    return;
  }
  const double q = std::log(k.p_stand / rest) + c.temper * (lS - lM);
  k.p_stand = 1 / (1 + std::exp(-py_min(c.mode_logit_max, py_max(-c.mode_logit_max, q))));
  if (k.p_stand < c.mode_dead && in.S.d2 > c.gate) {   // standing is refuted: start it again at the moving guess
    constexpr int from[3] = {0, 1, 4};
    for (int i = 0; i < 3; i++) {
      k.xS[i] = k.xM[from[i]];
      for (int j = 0; j < 3; j++) k.PS[i][j] = k.PM[from[i]][from[j]];
    }
  }
  if (k.stand && k.p_stand < c.moving_below) k.stand = false;
  else if (!k.stand && k.p_stand > c.standing_above) k.stand = true;
  vote(k, b.cls, b.score, c.vote_decay);
  if (b.own == CLEAR) k.t_clear = py_max(k.t_clear, p.t);
  k.t_seen = py_max(k.t_seen, p.t);
  k.hits += 1;
  k.cam = p.cam.bit();
  k.last_cam_t[k.cam] = py_max(p.t, k.last_cam_t[k.cam]);
  k.l = py_min(c.l_max, k.l + gain(b.score, c));
  if (k.n_opp + 1 == 0) {                              // division by zero
    w.failed = true;
    return;
  }
  k.rate += (1 - k.rate) / (k.n_opp + 1);
  k.n_opp = py_min(k.n_opp + 1, c.rate_n_max);
  k.score_mean += c.score_gain * (b.score - k.score_mean);
  shape(w, k, b, wk.O, wk.psi);
  if (!w.failed) w.confirm(k);
  if (!w.failed) w.mismatch(p, k, b, wk.O);
}

// _miss: a track that neither got a box nor is seen on our body
void miss_track(World& w, const Pic& p, Track& k, const Work& wk) {
  const WorldCfg& c = w.cfg;
  const Seen s = seen_from(k, wk.O);
  const double az = wrap(s.az - wk.psi);
  double pd = p.lens ? view_pd(*p.lens, az, s.r, c) : p.flat_view ? p.flat_view(p.cam.bit(), az, s.r) : 0.0;
  k.occluded = false;
  if (pd > c.pd_min) {                                 // hidden behind a nearer vehicle?
    for (const Track& o : w.tracks) {
      if (o.id == k.id || !o.conf) continue;
      const Seen q = seen_from(o, wk.O);
      if (q.r < s.r - c.occl_nearer && std::fabs(wrap(q.az - s.az)) < std::atan2(c.occl_half, q.r)) {
        pd = c.pd_min;
        k.occluded = true;
        break;
      }
    }
  }
  k.in_view = pd > c.pd_min;
  if (c.pd_rate_ref == 0 || (pd > c.pd_min && k.n_opp + 1 == 0)) {      // division by zero
    w.failed = true;
    return;
  }
  if (pd > c.pd_min) {
    k.rate += (0 - k.rate) / (k.n_opp + 1) * py_min(1.0, pd / c.pd_rate_ref);
    k.n_opp = py_min(k.n_opp + 1, c.rate_n_max);
  }
  const double x = py_min(c.miss_max, pd * k.rate / c.pd_rate_ref);
  if (x > 0) {
    if (1 - x <= 0) {                                  // math.log
      w.failed = true;
      return;
    }
    k.l += c.pd_corr * std::log(1 - x);
  }
}

}  // namespace

// -> false for a picture that must be refused.  One wrong stamp does not move the clock; a real jump restarts the tracker.
bool World::time_guard(double tp, bool has_now, double now) {
  if (!std::isfinite(tp)) {
    stats.refused_time++;
    return false;
  }
  if (has_now && tp > now + cfg.future_s) {
    stats.refused_future++;
    return false;
  }
  if (!has_t) {
  } else if (tp - t > cfg.jump_ahead_s) {
    if (!has_ahead || !(0.0 <= tp - ahead && tp - ahead <= cfg.jump_ahead_s)) {
      has_ahead = true;
      ahead = tp;
      stats.refused_ahead++;
      return false;
    }
    restart(tp);
  } else if (t - tp > cfg.late_s + 1e-9) {
    if (!has_back || !(back <= tp && tp <= back + cfg.jump_ahead_s)) {
      has_back = true;
      back = tp;
    }
    if (tp - back < cfg.jump_back_s) {
      stats.refused_late++;
      return false;
    }
    restart(tp);
  }
  has_ahead = has_back = false;
  return true;
}

void World::begin(const Pic& p, Work& w) {
  w = Work{};
  for (int s = 0; s < 2; s++) reason[s] = (sides >> s & 1) ? p.reason[s] : 0;
  if (!has_t) {
    has_t = true;
    t = p.t;
  }
  if (p.t < t) {
    w.lag = t - p.t;
  } else {
    const double dt = p.t - t;
    if (dt > 0)
      for (Track& k : tracks) predict(k, dt, cfg);
    t = p.t;
    for (int i = 0; i < 3; i++) pose[i] = p.pose[i];
    speed = p.speed;
    if (std::fabs(speed) >= cfg.row_still_v) {
      has_still = false;
    } else if (!has_still) {
      has_still = true;
      still_since = t;
    }
  }
  w.psi = p.pose[2];
  if (std::isinf(w.psi)) {                             // math.cos
    failed = true;
    return;
  }
  const double c = std::cos(w.psi), s = std::sin(w.psi);
  w.O[0] = p.pose[0] + c * p.origin[0] - s * p.origin[1];
  w.O[1] = p.pose[1] + s * p.origin[0] + c * p.origin[1];
}

bool World::world_box(const BoxMeas& m, const BoxMeas& placed, int i, double psi, Box& out) const {
  if (!placed.has_az) return false;
  Box b;
  b.m = &m;
  b.i = i;
  b.cls = m.cls;
  b.score = m.score;
  b.own = m.own;
  b.az = wrap(placed.az + psi);
  b.lr = placed.lr;
  b.R = std::exp(placed.lr);
  if (std::isinf(b.R) && std::isfinite(placed.lr)) {   // math.exp overflows
    failed = true;
    return false;
  }
  b.sa = placed.s_az;
  b.sr = placed.s_lr;
  b.sb = !std::isnan(placed.s_b) && placed.s_b != 0 ? placed.s_b : range_bias_sigma(b.R, mc);
  b.centre_ok = !m.from_corners;
  for (int n = 0; n < 4; n++) {
    const bool fin = std::isfinite(m.pt_R[n]);
    b.pR[n] = fin ? py_min(m.pt_R[n], 90.0) : 90.0;
    b.paz[n] = m.pt_az[n] + psi;
    b.pok[n] = m.pt_ok[n] && fin && m.pt_th[n] < cfg.th_edge;
    b.pcut[n] = m.pt_cut[n];
  }
  out = b;
  return true;
}

// the box as seen by track k: a corner-placed vehicle uses the track's own shape
Box World::for_track(const Pic& p, const Track& k, const Box& b, double psi) const {
  if (b.centre_ok || !vehicle(k.cls) || !p.placer) return b;
  BoxMeas placed;
  if (!centre_from_corners(*b.m, wrap(k.h - psi), k.L, k.W, mc, placed)) return b;
  Box out = b;
  world_box(*b.m, placed, b.i, psi, out);
  return out;
}

// world-frame boxes of this picture, one per vehicle, strongest first
void World::stage_boxes(const Pic& p, Work& w) {
  std::vector<Box> out;
  out.reserve(p.boxes.size());
  for (size_t i = 0; i < p.boxes.size(); i++) {
    const BoxMeas& m = p.boxes[i];
    if (m.own == OWN) continue;
    BoxMeas corners;
    const BoxMeas* placed = &m;
    if (m.from_corners && vehicle(m.cls) && p.placer &&
        centre_from_corners(m, 0.0, PRIOR[m.cls].L, PRIOR[m.cls].W, mc, corners))
      placed = &corners;                               // no usable corner: the centre guess with its inflated noise
    if (!placed->has_az) continue;
    Box b;
    if (world_box(m, *placed, static_cast<int>(i), w.psi, b)) out.push_back(b);
    if (failed) return;
  }
  std::sort(out.begin(), out.end(), [](const Box& a, const Box& b) {
    return key_differs(a.score, b.score) ? key_less(-a.score, -b.score) : a.i < b.i;
  });
  w.boxes.clear();
  for (const Box& b : out) {
    bool dup = false;
    for (const Box& o : w.boxes)
      if (group(o.cls) == group(b.cls) && std::fabs(wrap(o.az - b.az)) * py_min(o.R, b.R) < cfg.dup_across &&
          std::fabs(o.lr - b.lr) < cfg.dup_log) {
        dup = true;
        break;
      }
    if (!dup) w.boxes.push_back(b);
  }
}

// forget part of the slow range error with the change of view
void World::stage_slow(const Pic& p, Work& w) {
  const int cam = p.cam.bit();
  for (Track& k : tracks) {
    const Seen s = seen_from(k, w.O);
    const bool taken_over = k.cam >= 0 && cam != k.cam && k.last_cam_t[cam] < t - cfg.cam_change_s;
    const double a = bias_keep(s.az - k.az_last, taken_over, mc);
    k.az_last = s.az;
    forget_bias(k, a, range_bias_sigma(s.r, mc));
  }
}

// pair boxes and tracks, cheapest first: (cost, track id, box index)
void World::stage_pair(const Pic& p, Work& w) {
  struct Cand { double cost; int64_t id; int j; Box b; };
  std::vector<Cand> cand;
  for (const Track& k : tracks) {
    const Seen s = seen_from(k, w.O);
    for (size_t j = 0; j < w.boxes.size(); j++) {
      const Box& b0 = w.boxes[j];
      const bool feeds = b0.own == CLEAR || (k.conf && t - k.t_clear <= cfg.soft_s);
      if (group(k.cls) != group(b0.cls) || !feeds) continue;
      if (std::fabs(wrap(b0.az - s.az)) * py_min(s.r, b0.R) > cfg.pair_across_max && b0.centre_ok) continue;
      const Box b = for_track(p, k, b0, w.psi);
      if (failed) return;
      const Innovs in = innov(k, b, w.O, w.lag);
      if (in.S.det <= 0 || in.M.det <= 0) {            // math.log
        failed = true;
        return;
      }
      const double cS = in.S.d2 + std::log(in.S.det) - 2 * std::log(py_max(k.p_stand, cfg.pair_p_floor));
      const double cM = in.M.d2 + std::log(in.M.det) - 2 * std::log(py_max(1 - k.p_stand, cfg.pair_p_floor));
      if (gate_d2(k, in, cfg) < cfg.gate) {
        const double cost = py_min(cS, cM) - (k.conf ? cfg.pair_conf_bonus : 0.0) + (b.score < cfg.start ? cfg.pair_weak_cost : 0.0);
        cand.push_back({cost, k.id, static_cast<int>(j), b});
      }
    }
  }
  std::sort(cand.begin(), cand.end(), [](const Cand& a, const Cand& b) {
    if (key_differs(a.cost, b.cost)) return key_less(a.cost, b.cost);
    return a.id != b.id ? a.id < b.id : a.j < b.j;
  });
  w.pairs.clear();
  w.used_t.clear();
  w.used_b.assign(w.boxes.size(), 0);
  for (const Cand& c : cand) {
    if (has_id(w.used_t, c.id) || w.used_b[static_cast<size_t>(c.j)]) continue;
    w.used_t.push_back(c.id);
    w.used_b[static_cast<size_t>(c.j)] = 1;
    w.pairs.push_back({c.id, c.b});
  }
}

// a confirmed track without a box takes a free box near its direction before a second number is born
void World::stage_reattach(const Pic& p, Work& w) {
  w.used_b.resize(w.boxes.size(), 0);
  for (Track& k : tracks) {
    if (has_id(w.used_t, k.id) || !k.conf) continue;
    const Seen s = seen_from(k, w.O);
    double best = 0;
    int best_j = -1;
    Box best_b;
    for (size_t j = 0; j < w.boxes.size(); j++) {
      const Box& b0 = w.boxes[j];
      if (w.used_b[j] || b0.own != CLEAR || group(k.cls) != group(b0.cls)) continue;
      const Box b = for_track(p, k, b0, w.psi);
      if (failed) return;
      const double a = std::fabs(wrap(b.az - s.az)) * py_min(s.r, b.R);
      const double q = std::fabs(b.lr - std::log(py_max(s.r, 0.3)));
      if (a < cfg.re_across && q < cfg.re_log && (best_j < 0 || a + q < best)) {
        best = a + q;
        best_j = static_cast<int>(j);
        best_b = b;
      }
    }
    if (best_j < 0) continue;
    const double u[2] = {std::cos(s.az), std::sin(s.az)};
    const double along = cfg.re_var_range * s.r;
    for (int i = 0; i < 2; i++)
      for (int j = 0; j < 2; j++) {
        const double v = along * along * (u[i] * u[j]) + cfg.re_var_iso * (i == j ? 1.0 : 0.0);
        k.PS[i][j] += v;
        k.PM[i][j] += v;
      }
    w.used_t.push_back(k.id);
    w.used_b[static_cast<size_t>(best_j)] = 1;
    w.pairs.push_back({k.id, best_b});
    stats.reattached++;
  }
}

// update paired tracks (both guesses, mode, existence, shape)
void World::stage_update(const Pic& p, Work& w) {
  for (const Pair& pr : w.pairs) {
    Track* k = find(pr.id);
    if (!k) continue;
    update_track(*this, p, *k, pr.b, w);
    if (failed) return;
  }
}

// a box partly on our body may no longer move a track, but the vehicle is still detected: mark the confirmed track it belongs to
void World::stage_body(const Pic& p, Work& w) {
  for (const Pair& pr : w.pairs) {
    Track* k = pr.b.own == PARTIAL ? find(pr.id) : nullptr;
    if (k) k->t_body = py_max(k->t_body, p.t);
  }
  w.used_b.resize(w.boxes.size(), 0);
  w.body.clear();
  for (size_t j = 0; j < w.boxes.size(); j++) {
    const Box& b0 = w.boxes[j];
    if (w.used_b[j] || b0.own != PARTIAL) continue;
    Track* best = nullptr;
    double best_g = 0;
    for (Track& k : tracks) {
      if (!k.conf || has_id(w.used_t, k.id) || has_id(w.body, k.id) || group(k.cls) != group(b0.cls)) continue;
      const Box b = for_track(p, k, b0, w.psi);
      if (failed) return;
      const double g = gate_d2(k, innov(k, b, w.O, w.lag), cfg);
      if (g < cfg.gate && (!best || g < best_g)) {     // tracks in ascending id: the lower id keeps a tie
        best = &k;
        best_g = g;
      }
    }
    if (best) {
      best->t_body = py_max(best->t_body, p.t);
      w.body.push_back(best->id);
    }
  }
}

// "seen together": both tracks of every two pairs of this picture.  A pair's track may just have been merged away as a twin: the other one
// still counts it (stage_forget_dead drops the entry at the end of the picture).
void World::stage_distinct(Work& w) {
  for (size_t i = 0; i < w.pairs.size(); i++)
    for (size_t j = 0; j < i; j++) {
      const int64_t ia = w.pairs[i].id, ib = w.pairs[j].id;
      if (Track* a = find(ia)) a->distinct.at(ib, 0)++;
      if (Track* b = find(ib)) b->distinct.at(ia, 0)++;
    }
}

void World::stage_miss(const Pic& p, Work& w) {
  for (Track& k : tracks) {
    if (has_id(w.used_t, k.id) || has_id(w.body, k.id)) continue;
    miss_track(*this, p, k, w);
    if (failed) return;
  }
}

// tracker.py frame(): -> false when the picture is refused (time)
bool World::frame(const Pic& p) {
  if (!time_guard(p.t, p.has_now, p.now)) return false;
  Work w{};
  begin(p, w);
  if (!failed) stage_boxes(p, w);
  if (!failed) stage_slow(p, w);
  if (!failed) stage_pair(p, w);
  if (!failed) stage_reattach(p, w);
  if (!failed) stage_update(p, w);
  if (!failed) stage_body(p, w);
  if (!failed) stage_twins(w);
  if (!failed) stage_distinct(w);
  if (!failed && !w.lag) stage_miss(p, w);             // a late picture has no misses and no zone answer
  if (!failed) stage_births(p, w);
  if (!failed) stage_exclude();
  if (!failed) stage_guard();
  if (!failed) stage_prune();
  if (!failed) stage_forget_dead();
  if (!failed && !w.lag) stage_zones(p, w);
  return true;
}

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

void World::confirm(Track& k) {
  if (k.conf) return;
  int need;
  double lmin;
  if (k.cls == 3) {                                    // a person
    need = cfg.n_conf_person;
    lmin = cfg.conf_l_person;
  } else {
    const bool weak = k.score_mean < cfg.start && !near_zone(k);
    need = weak ? cfg.n_conf_weak : cfg.n_conf;
    lmin = cfg.conf_l;
  }
  if (k.l > lmin && k.hits >= need) k.conf = true;
}

}  // namespace ptw
