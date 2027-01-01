// Package 3 (world_zone.hpp): port of track/world/zone.py and edge.py, rule for rule.  The reference is the specification; keep the order and the
// direction of every comparison (NaN must answer as in Python).  See zone.py for the decision table.
#include "world_zone.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <utility>
#include <vector>

#include "internal.hpp"   // pt::p_overlap, pt::zone_bsz (the old core; used, not changed)

namespace ptw {
namespace {
constexpr int ALONG = NCELL / 3;                                   // cells_along; 3 rows = cell_gaps.  W7 must refuse another cells_along.

inline bool vehicle_class(int cls) { return cls == 0 || cls == 1 || cls == 2 || cls == 4; }   // zone.py VEHICLE_CLASSES (not world_types vehicle())
inline double py_max(double a, double b) { return b > a ? b : a; }    // Python max(a, b): the first unless the second is greater
}  // namespace

// ------------------------------------------------------------------------------------------------ edge.py
void EdgeFilter::init(int sgn_, double half_width_) {
  *this = EdgeFilter{};
  sgn = sgn_;
  half_width = half_width_;
}

Edge EdgeFilter::update(double t, const EdgeIn* e, const WorldCfg& c) {
  if (e != nullptr && e->kind == PW_EDGE_SLOT && e->xs != nullptr && e->ys != nullptr && e->known != nullptr) {
    // check(): the stations beside us describe one plausible edge
    std::vector<double> var;
    var.reserve(static_cast<size_t>(e->n > 0 ? e->n : 0));
    int m = 0;
    double y_lo = 0, y_hi = 0, x_lo = 0, x_hi = 0;
    for (int i = 0; i < e->n; i++) {
      const double x = e->xs[i], y = e->ys[i];
      if (!(e->known[i] && std::isfinite(y) && std::fabs(y) < c.edge_abs_max && x >= c.edge_x0 - 1e-6 && x <= c.edge_x1 + 1e-6)) continue;
      const double ys = y * sgn;
      if (m == 0) { y_lo = y_hi = ys; x_lo = x_hi = x; }
      y_lo = std::min(y_lo, ys); y_hi = std::max(y_hi, ys);
      x_lo = std::min(x_lo, x); x_hi = std::max(x_hi, x);
      if (e->var != nullptr && std::isfinite(e->var[i]) && e->var[i] >= 0) var.push_back(e->var[i]);
      m++;
    }
    const double dist = y_lo - half_width;
    if (m >= c.edge_min_n && m > 0 && y_hi - y_lo < c.edge_spread && c.edge_gap_min <= dist && dist <= c.edge_gap_max) {
      double sig = 0.0;
      if (!var.empty()) {
        std::sort(var.begin(), var.end());
        const size_t h = var.size() / 2;
        sig = std::sqrt(var.size() % 2 ? var[h] : (var[h - 1] + var[h]) / 2.0);
      }
      if (!has_last || t - last.t > c.edge_drop_s + 1e-6) { since = t; has_since = true; }
      last = {t, dist, py_max(sig, c.edge_sigma_floor), x_lo, x_hi};
      has_last = true;
    }
  }
  if (!has_last) return Edge{};
  const double age = t - last.t;
  if (age > c.edge_drop_s + 1e-6 || last.t - since < c.edge_hold_s - 1e-6) return Edge{};
  Edge out;
  out.valid = true;
  out.dist = last.dist; out.sigma = last.sigma; out.x_from = last.x0; out.x_to = last.x1;
  out.age = py_max(age, 0.0);
  out.slot = true;
  return out;
}

// ------------------------------------------------------------------------------------------------ zone.py
double zone_overlap_p(const ZoneTrack& tk, const pt_zone_config& z, int sgn) {
  // the right side is asked as the mirrored left side: p_overlap's sample offsets are not symmetric
  const double m[3] = {1.0, static_cast<double>(sgn), static_cast<double>(sgn)};
  pt::OutRec o{};
  o.cls = tk.cls;
  o.x[0] = tk.x; o.x[1] = sgn * tk.y;
  o.has_rect = true;
  o.rect[0] = tk.x; o.rect[1] = sgn * tk.y; o.rect[2] = sgn * tk.h; o.rect[3] = tk.L; o.rect[4] = tk.W;
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++) o.rect_P[i * 3 + j] = m[i] * tk.cov[i][j] * m[j];
  double x0, x1, y0, y1;
  pt::zone_bsz(z, 1, x0, x1, y0, y1);
  return pt::p_overlap(o, x0, x1, y0, y1, 1.0);
}

bool quad_in_rect(const double q[][2], int k, double x0, double x1, double y0, double y1) {
  constexpr int N = 8;
  for (int i = 0; i < k; i++) {
    const double* a = q[i];
    const double* b = q[(i + 1) % k];
    for (int j = 0; j <= N; j++) {                    // np.linspace(0, 1, 9): both ends
      const double u = j * (1.0 / N);
      const double px = a[0] + u * (b[0] - a[0]), py = a[1] + u * (b[1] - a[1]);
      if (px >= x0 && px <= x1 && py >= y0 && py <= y1) return true;
    }
  }
  const double cx = (x0 + x1) / 2, cy = (y0 + y1) / 2;
  bool pos = true, neg = true;                        // the rectangle's centre inside the quadrilateral
  for (int i = 0; i < k; i++) {
    const double* a = q[i];
    const double* b = q[(i + 1) % k];
    const double ex = b[0] - a[0], ey = b[1] - a[1], dx = cx - a[0], dy = cy - a[1];
    const double z = ex * dy - ey * dx;
    pos = pos && z > 0;
    neg = neg && z < 0;
  }
  return pos || neg;
}

uint64_t seen_through(const double cells[NCELL][2], const double origin[2], const Rays& r, const WorldCfg& c) {
  const size_t n = std::min(r.az.size(), r.rng.size());
  if (n == 0) return 0;
  double ca[NCELL], cr[NCELL], near = INF;
  for (int k = 0; k < NCELL; k++) {
    const double dx = cells[k][0] - origin[0], dy = cells[k][1] - origin[1];
    ca[k] = std::atan2(dy, dx);
    cr[k] = std::hypot(dx, dy);
    if (cr[k] < near) near = cr[k];
  }
  // speed rules (same bits as the plain loop): a ray no farther than the nearest cell sees nothing; a seen cell is not asked again; a ray whose bearing is
  // clearly more than cell_bearing from the cell's (mod 2 pi) is rejected before the modulo
  const double reach = near + c.cell_behind, lo = c.cell_bearing + 1e-9, hi = TWO_PI - c.cell_bearing - 1e-9;
  const uint64_t all = (uint64_t{1} << NCELL) - 1;
  uint64_t got = 0;
  for (size_t i = 0; i < n && got != all; i++) {
    const double az = r.az[i], rng = r.rng[i];
    if (!(rng > reach)) continue;
    for (int k = 0; k < NCELL; k++) {
      if (got >> k & 1) continue;
      if (!(rng > cr[k] + c.cell_behind)) continue;
      const double raw = az - ca[k], a = std::fabs(raw);
      if (a > lo && a < hi) continue;
      if (std::fabs(pt::pymod(raw + PI, TWO_PI) - PI) < c.cell_bearing) got |= uint64_t{1} << k;
    }
  }
  return got;
}

void SideZone::init(int sgn_, const pt_zone_config& z, const WorldCfg& cfg, const RulesCfg& rules_) {
  *this = SideZone{};
  sgn = sgn_;
  c = &cfg;
  rules = &rules_;
  set_zone(z);
}

void SideZone::set_zone(const pt_zone_config& z) {
  zone = z;
  // cells(): np.linspace along x (last point exactly the end), rows by cell_gaps from our body side
  const double a = (z.ego_rear - z.bsz_behind) + c->cell_inset_rear, b = z.ego_front - c->cell_inset_front;
  const double step = (b - a) / (ALONG - 1);
  const double gaps[3] = {c->cell_gaps_0, c->cell_gaps_1, c->cell_gaps_2};
  for (int j = 0; j < 3; j++) {
    const double y = sgn * (z.ego_half_width + gaps[j]);
    for (int i = 0; i < ALONG; i++) {
      cells[j * ALONG + i][0] = i == ALONG - 1 ? b : i * step + a;
      cells[j * ALONG + i][1] = y;
    }
  }
  window.clear();
  against.clear();
  has_ok = false;
}

void SideZone::add_against(double t, int kind_, int n, int cam) {
  if (n) against.push_back({t, cam, kind_, n});
}

void SideZone::add_view(double t, const double origin[2], const Rays& r, int cam) { window.push_back({t, cam, seen_through(cells, origin, r, *c)}); }

void SideZone::drop_camera(int cam) {
  window.erase(std::remove_if(window.begin(), window.end(), [cam](const View& w) { return w.cam == cam; }), window.end());
  against.erase(std::remove_if(against.begin(), against.end(), [cam](const Against& a) { return a.cam == cam; }), against.end());
}

void SideZone::restart(double t) {
  window.clear();
  against.clear();
  has_ok = false;
  empty_since.v.clear();
  has_exp_since = false;
  if (has_expired) expired = t;
  for (auto& e : latch.v) e.second = t;
  body.v.clear();
  has_prev = has_clear = false;       // body_cap: what it has counted stays
  mis.v.clear();
  t_prev = clear_t = 0;
  has_released = has_t0 = has_nl = false;
  released_t = t0 = nl_since = nl_last = 0;
}

void SideZone::merged(int64_t old_id, int64_t new_id) {
  // one hold that asks for every point keeps the joint hold asking for it
  bool any = false, all = true;
  for (const int64_t i : {old_id, new_id})
    if (latch.find(i)) {
      any = true;
      all = all && went.find(i);
    }
  if ((latch.find(old_id) && went.find(old_id)) || (latch.find(new_id) && went.find(new_id))) empty_since.erase(new_id);
  went.erase(old_id);
  went.erase(new_id);
  if (any && all) went.set(new_id, 1);
  // body_cap: the joint hold has counted as little as either of the two, and is capped only if every hold in it was
  double counted = INF;
  bool every = true;
  for (const int64_t i : {old_id, new_id})
    if (latch.find(i)) {
      const double* s = body_s.find(i);
      counted = std::min(counted, s ? *s : 0.0);
      every = every && capped.find(i);
    }
  for (const int64_t i : {old_id, new_id}) { body_s.erase(i); capped.erase(i); }
  if (any && counted > 0) body_s.set(new_id, counted);
  if (any && every) capped.set(new_id, 1);
  for (IdMap<double>* d : {&latch, &body}) {
    const double* found = d->find(old_id);
    if (found == nullptr) continue;
    const double held = *found;
    d->erase(old_id);
    const double* other = d->find(new_id);
    d->set(new_id, py_max(held, other ? *other : -INF));
  }
}

double SideZone::seen_share(double t, const Edge* e, bool has_after, double after, double within) {
  const double base = py_max(py_max(c->clear_window_s, std::isnan(rules->free_window_s) ? 0.0 : rules->free_window_s),
                             std::isnan(rules->release_window_s) ? 0.0 : rules->release_window_s);
  const double keep = py_max(base, rules->long_hold ? rules->long_hold_window_s : 0.0);   // beyond `base`: for long_hold alone
  while (!window.empty() && t - window.front().t > keep + 1e-6) window.pop_front();
  uint64_t got = 0;
  bool older = std::isnan(within);   // without an age test: from the front, leave out what would have been dropped without long_hold
  for (const View& w : window) {     // every entry's age is tested: a late picture stands behind a newer one
    if (older) {
      if (t - w.t > base + 1e-6) continue;
      older = false;
    }
    if ((std::isnan(within) || t - w.t <= within + 1e-6) && (!has_after || w.t > after + 1e-6)) got |= w.seen;
  }
  int nd = 0, ng = 0;
  const bool edge = e != nullptr && e->valid;
  for (int k = 0; k < NCELL; k++) {
    if (edge) {   // cells behind a valid edge are not asked for (only for `free`; a release passes no edge)
      const double x = cells[k][0], out = cells[k][1] * sgn - zone.ego_half_width;
      const bool along = x >= e->x_from - c->cell_edge_margin && x <= e->x_to + c->cell_edge_margin;
      if (along && out > e->dist + c->edge_sigma_k * e->sigma) continue;
    }
    nd++;
    ng += static_cast<int>(got >> k & 1);
  }
  return nd ? static_cast<double>(ng) / nd : 0.0;
}

// every sample point (whatever an edge says) seen empty after `t_in`, and that for release_dwell_s.  since: from when the condition holds
int SideZone::release_state(bool has_since, double& since, double t, double t_in) {
  const double need = std::isnan(rules->release_share) ? c->clear_share : rules->release_share;
  if (seen_share(t, nullptr, true, t_in, rules->release_window_s) < need - 1e-9) return -1;
  if (!has_since) since = t;
  return t - since >= rules->release_dwell_s - 1e-6 ? 1 : 0;
}

// long_hold: enough of the sample points seen empty, lately and after `t_in`
bool SideZone::seen_enough_to_go(double t, double t_in) {
  return seen_share(t, nullptr, true, t_in, rules->long_hold_window_s) >= rules->long_hold_share - 1e-9;
}

void SideZone::ordinary_again(int64_t id) {            // nothing of its release dwell while long_hold kept it counts
  if (!went.find(id)) return;
  went.erase(id);
  empty_since.erase(id);
}
bool SideZone::stays(double t, const ZoneTrack& tk, double t_in) {
  if (!(rules->long_hold && (went.find(tk.id) || tk.L >= rules->long_hold_length || tk.both))) return false;
  return !seen_enough_to_go(t, t_in);
}

// the safety rules that keep an apparently empty zone from reading free -> PW_BLOCK_* of the first that applies, or NONE
int SideZone::why_not_free(double t, const std::vector<ZoneTrack>& tracks, const std::vector<ZoneTrack>& tentative) {
  const double longest = py_max(rules->weak_window_s, rules->withheld_window_s);
  while (!against.empty() && t - against.front().t > longest + 1e-6) against.pop_front();
  auto boxes = [this, t](int kind_, double window_s) {
    int sum = 0;
    for (const Against& a : against)
      if (a.kind == kind_ && t - a.t <= window_s + 1e-6) sum += a.n;
    return sum;
  };
  if (!std::isnan(rules->tentative_p))
    for (const ZoneTrack& k : tentative)
      if (k.age <= rules->tentative_seen_s + 1e-6 && zone_overlap_p(k, zone, sgn) >= rules->tentative_p) return PW_BLOCK_TENTATIVE;
  if (!std::isnan(rules->maybe_p))
    for (const ZoneTrack& k : tracks)
      if (zone_overlap_p(k, zone, sgn) >= rules->maybe_p) return PW_BLOCK_MAYBE;
  if (rules->weak_n != 0 && boxes(AGAINST_WEAK, rules->weak_window_s) >= rules->weak_n) return PW_BLOCK_WEAK_BOX;
  if (rules->withheld_n != 0 && boxes(AGAINST_WITHHELD, rules->withheld_window_s) >= rules->withheld_n) return PW_BLOCK_WITHHELD;
  if (!std::isnan(rules->large_p))
    for (const std::vector<ZoneTrack>* list : {&tracks, &tentative})
      for (const ZoneTrack& k : *list) {
        if (!(k.cls == 1 && k.age <= rules->large_seen_s + 1e-6)) continue;
        ZoneTrack bigger = k;
        bigger.L = k.L + 2 * rules->large_along;
        bigger.W = k.W + 2 * rules->large_across;
        if (zone_overlap_p(bigger, zone, sgn) >= rules->large_p) return PW_BLOCK_LARGE;
      }
  if (!std::isnan(rules->mismatch_m)) {
    for (size_t k = mis.v.size(); k-- > 0;)
      if (!(t - mis.v[k].second <= rules->mismatch_last_s + 1e-6)) mis.v.erase(mis.v.begin() + static_cast<long>(k));
    if (!mis.v.empty()) return PW_BLOCK_MISMATCH;
  }
  return PW_BLOCK_NONE;
}

// rule body_cap (zone.py SideZone.body_cap)
void SideZone::body_cap(double t, double speed, bool evidence) {
  const double dt = has_prev ? std::min(std::max(t - t_prev, 0.0), c->zone_seen_s) : 0.0;
  t_prev = t;
  has_prev = true;
  if (evidence || (has_clear && t - clear_t <= c->zone_seen_s + 1e-6)) {
    body_s.v.clear();
    capped.v.clear();
    return;
  }
  const bool moving = std::fabs(speed) > rules->body_cap_speed;
  for (const auto& x : latch.v) {
    const double* b = body.find(x.first);
    if (went.find(x.first)) {
      body_s.erase(x.first);
      capped.erase(x.first);
    } else if (moving && b && *b >= x.second - 1e-6) {
      double& s = body_s.at(x.first, 0.0);
      s += dt;
      if (s >= rules->body_cap_s - 1e-6) capped.set(x.first, 1);
    }
  }
}

ZoneAnswer SideZone::step(double t, const std::vector<ZoneTrack>& tracks, const Edge& e, int reason, const std::vector<ZoneTrack>& tentative, double speed) {
  if (!has_t0) { t0 = t; has_t0 = true; }
  const bool narrow = e.valid && c->edge_no_lane <= e.dist && e.dist < c->edge_narrow;
  // no_lane(): switch on, today's edge slot, near enough with its uncertainty, steady
  bool no_lane = false;
  if (c->no_lane && e.valid && e.slot && e.dist + c->edge_sigma_k * e.sigma < c->edge_no_lane) {
    if (!has_nl || t - nl_last > c->edge_drop_s + 1e-6) nl_since = t;
    nl_last = t;
    has_nl = true;
    no_lane = t - nl_since >= c->edge_no_lane_steady_s - 1e-6;
  }
  std::vector<int64_t> seen;
  seen.reserve(tracks.size() + latch.v.size());
  double q = 1.0;
  for (const ZoneTrack& tk : tracks) {
    const double po = zone_overlap_p(tk, zone, sgn);
    const bool inside = po >= c->p_on;
    // a hold long_hold keeps is renewed only by a footprint in the zone: else boxes on our body would lift its time limit
    if (vehicle_class(tk.cls) && t - tk.t_body <= c->zone_seen_s + 1e-6 && (inside || (latch.find(tk.id) && !went.find(tk.id)))) {
      ordinary_again(tk.id);                         // in the zone again
      const double* l = latch.find(tk.id);
      latch.set(tk.id, py_max(tk.t_body, l ? *l : -INF));
      const double* b = body.find(tk.id);
      body.set(tk.id, py_max(tk.t_body, b ? *b : -INF));
    }
    if (po > 0) q *= 1.0 - (tk.p_exist < 1.0 ? tk.p_exist : 1.0) * po;
    if (tk.age <= c->zone_seen_s + 1e-6) {
      if (inside) {
        seen.push_back(tk.id);
        ordinary_again(tk.id);
        if (vehicle_class(tk.cls)) {
          const double* l = latch.find(tk.id);
          latch.set(tk.id, py_max(t - tk.age, l ? *l : -INF));
        } else {
          released_t = t; has_released = true;     // a pedestrian: held rel_s only
        }
      } else if (const double* held = latch.find(tk.id)) {      // tracked elsewhere
        if (!went.find(tk.id)) {                                 // rel_s runs from when it went, kept by long_hold or not
          released_t = t; has_released = true;
          empty_since.erase(tk.id);
        }
        if (stays(t, tk, *held)) went.set(tk.id, 1);             // held on: the road was not seen empty
        else latch.erase(tk.id);
      }
    }
  }
  const double share = seen_share(t, rules->free_all_cells ? nullptr : &e, false, 0, rules->free_window_s);
  IdMap<int> classes;                                // of the latched tracks, remembered while the track itself is gone
  for (const auto& x : latch.v) {
    const int* was = kind.find(x.first);
    int cls = was ? *was : 0;
    for (const ZoneTrack& tk : tracks)
      if (tk.id == x.first) cls = tk.cls;
    classes.set(x.first, cls);
  }
  kind = std::move(classes);
  size_t keep = 0;
  for (size_t i = 0; i < latch.v.size(); i++) {
    const int64_t id = latch.v[i].first;
    const double t_in = latch.v[i].second;
    const double* bp = body.find(id);
    const double tb = bp ? *bp : -INF;
    if (went.find(id) && seen_enough_to_go(t, t_in)) continue;   // kept by long_hold, now enough road was seen empty
    if (t - t_in > c->latch_s + 1e-6) {
      if (rules->expired_unknown) {                      // never seen empty since: not free either, until it is
        expired = has_expired ? py_max(t_in, expired) : t_in;
        has_expired = true;
        if (rules->long_hold) has_exp_since = false;     // a kept hold may have started that dwell: without the rule no limit would have
      }
      continue;
    }
    if (!(rules->large_no_release && *kind.find(id) == 1) &&      // the road is seen under a high trailer: seen empty says nothing about it
        std::find(seen.begin(), seen.end(), id) == seen.end() && t - tb > c->clear_window_s + 1e-6) {
      const double* found = empty_since.find(id);
      double since = found ? *found : 0.0;
      const int state = release_state(found != nullptr, since, t, py_max(t_in, tb));      // seen empty (every cell) after that vehicle's last box
      if (state < 0) empty_since.erase(id);
      else empty_since.set(id, since);
      if (state > 0) continue;
    }
    latch.v[keep++] = latch.v[i];
  }
  latch.v.resize(keep);
  body.v.erase(std::remove_if(body.v.begin(), body.v.end(), [this](const std::pair<int64_t, double>& x) { return !latch.find(x.first); }), body.v.end());
  went.v.erase(std::remove_if(went.v.begin(), went.v.end(), [this](const std::pair<int64_t, int>& x) { return !latch.find(x.first); }), went.v.end());
  if (has_expired) {
    const int state = release_state(has_exp_since, exp_since, t, expired);
    has_exp_since = state >= 0;
    if (state > 0) has_expired = false;
  }
  empty_since.v.erase(std::remove_if(empty_since.v.begin(), empty_since.v.end(),
                                     [this](const std::pair<int64_t, double>& x) { return !latch.find(x.first); }), empty_since.v.end());
  has_exp_since = has_exp_since && has_expired;

  ZoneAnswer a;
  a.narrow = narrow;
  a.share = share;
  const bool any_seen = !seen.empty();
  const bool empty = share >= (std::isnan(rules->free_share) ? c->clear_share : rules->free_share) - 1e-9;
  int why = has_expired ? PW_BLOCK_EXPIRED : why_not_free(t, tracks, tentative);
  if (!empty || why || any_seen || !latch.v.empty()) has_ok = false;
  else if (!has_ok) { ok_since = t; has_ok = true; }
  if (empty && !why && has_ok && t - ok_since < rules->free_dwell_s - 1e-6) why = PW_BLOCK_DWELL;
  if (rules->body_cap) {
    bool evidence = false;
    for (const ZoneTrack& tk : tracks) evidence = evidence || (vehicle_class(tk.cls) && std::find(seen.begin(), seen.end(), tk.id) != seen.end());
    for (const ZoneTrack& k : tentative)
      evidence = evidence || (vehicle_class(k.cls) && k.age <= c->zone_seen_s + 1e-6 && zone_overlap_p(k, zone, sgn) >= c->p_on);
    body_cap(t, speed, evidence);
  }
  body_s.v.erase(std::remove_if(body_s.v.begin(), body_s.v.end(), [this](const std::pair<int64_t, double>& x) { return !latch.find(x.first); }), body_s.v.end());
  capped.v.erase(std::remove_if(capped.v.begin(), capped.v.end(), [this](const std::pair<int64_t, int>& x) { return !latch.find(x.first); }), capped.v.end());
  a.ids = std::move(seen);
  bool held = false;
  for (const auto& x : latch.v)
    if (!capped.find(x.first)) { a.ids.push_back(x.first); held = true; }
  std::sort(a.ids.begin(), a.ids.end());
  a.ids.erase(std::unique(a.ids.begin(), a.ids.end()), a.ids.end());

  if (reason != 0) { a.state = PW_UNKNOWN; a.cause = PW_CAUSE_EXTERNAL; a.reason = reason; }
  else if (t - t0 < c->warmup_s) { a.state = PW_UNKNOWN; a.cause = PW_CAUSE_WARMUP; }
  else if (any_seen) { a.state = PW_OCCUPIED; a.cause = PW_CAUSE_VEHICLE; }
  else if (held || (has_released && t - released_t < c->rel_s)) { a.state = PW_OCCUPIED; a.cause = PW_CAUSE_HOLD; }
  else if (no_lane) { a.state = PW_OCCUPIED; a.cause = PW_CAUSE_NO_LANE; }
  else if (!capped.v.empty()) { a.state = PW_UNKNOWN; a.cause = PW_CAUSE_NO_EVIDENCE; a.block = PW_BLOCK_BODY_CAP; }
  // with no_lane on, an edge that is not known could be the one that would block: no `free` without a valid edge
  else if (empty && !why && !(c->no_lane && !e.valid)) { a.state = PW_FREE; a.cause = PW_CAUSE_NONE; }
  else { a.state = PW_UNKNOWN; a.cause = PW_CAUSE_NO_EVIDENCE; a.block = empty ? why : PW_BLOCK_NONE; }
  a.probability = a.state == PW_UNKNOWN ? 0.0 : a.state == PW_OCCUPIED ? py_max(1.0 - q, c->p_on) : 1.0 - q;
  return a;
}
}  // namespace ptw
