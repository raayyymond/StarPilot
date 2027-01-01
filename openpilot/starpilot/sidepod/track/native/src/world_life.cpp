// Package 5 (world_tracker.hpp, the life half): port of track/world/tracker.py, rule for rule: starting, merging and ending tracks, the zones' share of a
// picture, the held states, publish, reset and reconfiguration.  The reference is the specification: keep the order and the direction of every
// comparison (NaN must answer as in Python).  Tracks are walked in ascending id everywhere.
#include <algorithm>
#include <cstring>
#include <cmath>
#include <cstdint>
#include <utility>
#include <vector>

#include "world_tracker.hpp"

#include "internal.hpp"      // pt::zone_bsz

namespace ptw {
namespace {
inline double py_max(double a, double b) { return b > a ? b : a; }    // Python max(a, b): the first unless the second is greater
inline double py_min(double a, double b) { return b < a ? b : a; }    // Python min(a, b)

// tracker.py gain(): the log-odds one sighting adds
double gain_of(double score, const WorldCfg& c) {
  const double steps[4] = {c.gain_scores_0, c.gain_scores_1, c.gain_scores_2, c.gain_scores_3};
  const double values[5] = {c.gain_values_0, c.gain_values_1, c.gain_values_2, c.gain_values_3, c.gain_values_4};
  int n = 0;
  for (double s : steps) n += score >= s ? 1 : 0;
  return values[n];
}

// our car's frame of a road-fixed point (tracker.py _car)
void to_car(const double p[2], const double pose[3], double& x, double& y) {
  const double c = std::cos(pose[2]), s = std::sin(pose[2]);
  const double dx = p[0] - pose[0], dy = p[1] - pose[1];
  x = c * dx + s * dy;
  y = -s * dx + c * dy;
}

// R @ in @ R.T with R = [[c, s], [-s, c]]
void rotate_cov(const double pose[3], const double in[2][2], double out[2][2]) {
  const double c = std::cos(pose[2]), s = std::sin(pose[2]);
  const double R[2][2] = {{c, s}, {-s, c}};
  double RP[2][2];
  for (int i = 0; i < 2; i++)
    for (int j = 0; j < 2; j++) RP[i][j] = R[i][0] * in[0][j] + R[i][1] * in[1][j];
  for (int i = 0; i < 2; i++)
    for (int j = 0; j < 2; j++) out[i][j] = RP[i][0] * R[j][0] + RP[i][1] * R[j][1];
}

bool finite_state(const Track& k) {
  for (double v : k.xS) if (!std::isfinite(v)) return false;
  for (double v : k.xM) if (!std::isfinite(v)) return false;
  for (const auto& r : k.PS) for (double v : r) if (!std::isfinite(v)) return false;
  for (const auto& r : k.PM) for (double v : r) if (!std::isfinite(v)) return false;
  for (int i = 0; i < 3; i++) if (!(k.PS[i][i] >= 0.0)) return false;
  for (int i = 0; i < 5; i++) if (!(k.PM[i][i] >= 0.0)) return false;
  return true;
}

// the ids any zone holds, ascending, each once.  alive: tracker.py _kept_alive, only the holds that also keep their track (not long_hold's)
std::vector<int64_t> latched(const World& w, bool alive = false) {
  std::vector<int64_t> out;
  for (int s = 0; s < 2; s++) {
    if (!(w.sides >> s & 1)) continue;
    for (const auto& e : w.zones[s].latch.v)
      if (!(alive && w.zones[s].went.find(e.first))) out.push_back(e.first);
  }
  std::sort(out.begin(), out.end());
  out.erase(std::unique(out.begin(), out.end()), out.end());
  return out;
}
bool has_id(const std::vector<int64_t>& ascending, int64_t id) { return std::binary_search(ascending.begin(), ascending.end(), id); }

// tracker.py _zone_tracks: the confirmed tracks the zones are asked about
std::vector<ZoneTrack> zone_tracks(const World& w, const double pose[3], double ahead) {
  const std::vector<int64_t> held = latched(w, true);
  std::vector<ZoneTrack> out;
  out.reserve(w.tracks.size());
  for (const Track& k : w.tracks)
    if (k.conf && (k.l >= 0 || has_id(held, k.id))) out.push_back(w.zone_track(k, pose, w.t - k.t_seen, ahead));
  return out;
}

std::vector<std::pair<int64_t, Held>>::iterator held_at(std::vector<std::pair<int64_t, Held>>& h, int64_t id) {
  return std::lower_bound(h.begin(), h.end(), id, [](const std::pair<int64_t, Held>& e, int64_t i) { return e.first < i; });
}

// everything of one side that restarts with the clock or the car: the edge filter and what it and the line map said
void new_edges(World& w, int s) {
  w.edge_filters[s].init(s ? -1 : 1, w.zone.ego_half_width);
  w.edges[s] = Edge{};
  w.has_map[s] = false;
  w.map_t[s] = 0;
  w.map_edge[s] = Edge{};
}

// the state of a tracker just made (tracker.py __init__), keeping next_id, the car, the sides and the constants
void clear_state(World& w) {
  w.tracks.clear();
  w.has_t = w.has_still = w.has_ahead = w.has_back = false;
  w.t = w.still_since = w.ahead = w.back = 0;
  w.pose[0] = w.pose[1] = w.pose[2] = 0;
  w.speed = 0;
  w.held.clear();
  w.stats = pw_stats{};          // the reference's reset() forgets the counters too
  w.failed = false;
  for (int s = 0; s < 2; s++) {
    w.reason[s] = 0;
    w.has_answer[s] = false;
    w.answers[s] = ZoneAnswer{};
    if (w.sides >> s & 1) {
      w.zones[s].init(s ? -1 : 1, w.zone, w.cfg, w.rules);
      new_edges(w, s);
    } else {
      w.zones[s] = SideZone{};
      w.edge_filters[s] = EdgeFilter{};
      w.edges[s] = Edge{};
      w.has_map[s] = false;
      w.map_t[s] = 0;
      w.map_edge[s] = Edge{};
    }
  }
}

// one birth (tracker.py _birth)
void birth(World& w, const Box& b, const Pic& p, const double O[2], double psi) {
  const WorldCfg& c = w.cfg;
  Track k;
  k.id = w.next_id++;
  k.t0 = k.t_seen = k.t_clear = p.t;
  k.cls = b.cls;
  k.cls_w[b.cls] = b.score;
  k.score_mean = b.score;
  start_states(O, b.az, b.R, b.sa, b.sr, b.sb, psi, c, k);
  k.p_stand = b.cls == 0 || b.cls == 1 || b.cls == 4 ? c.p_stand0 : 0.5;
  k.az_last = b.az;
  k.l = c.l0 + gain_of(b.score, c);
  k.rate = c.rate0;
  k.n_opp = c.rate_n0;
  k.cam = p.cam.bit();
  k.last_cam_t[k.cam] = p.t;
  shape_init(k, psi);
  double row_heading = 0;
  const bool has_row = (k.cls == 0 || k.cls == 1) && w.row(k, row_heading);
  if (!shape_update(k, b, O, psi, c, has_row ? &row_heading : nullptr)) {
    w.failed = true;            // the reference raises before the track is listed
    return;
  }
  w.tracks.push_back(std::move(k));
}

// the "seen beyond" rays of the boxes that are clear of our body: a vehicle seen behind a point shows that the view to it is free
bool add_box_rays(const std::vector<Box>& boxes, double psi, const WorldCfg& c, Rays& r) {
  for (const Box& b : boxes) {
    if (b.own != CLEAR || b.score < c.cell_box_score || !(b.pok[0] && b.pok[1] && b.pok[2] && b.pok[3])) continue;
    double a[4], sum = 0;
    for (int i = 0; i < 4; i++) a[i] = b.paz[i] - psi;
    double prev = a[0];
    for (int i = 1; i < 4; i++) {                       // np.unwrap
      const double cur = a[i], d = cur - prev;
      double m = pt::pymod(d + PI, TWO_PI) - PI;
      if (m == -PI && d > 0) m = PI;
      sum += std::fabs(d) < PI ? 0.0 : m - d;
      a[i] = cur + sum;
      prev = cur;
    }
    double lo = a[0], hi = a[0];
    for (int i = 1; i < 4; i++) {                       // numpy's min / max: a NaN wins
      if (a[i] < lo || std::isnan(a[i])) lo = a[i];
      if (a[i] > hi || std::isnan(a[i])) hi = a[i];
    }
    const double cells = std::ceil((hi - lo) / c.ray_box_step - 1e-9);
    if (!(cells < 1e6)) return false;                   // int(nan / inf) raises in the reference
    const int num = std::max(1, static_cast<int>(cells)) + 1;
    double rmin = b.pR[0];
    for (int i = 1; i < 4; i++)
      if (b.pR[i] < rmin) rmin = b.pR[i];
    const double step = (hi - lo) / (num - 1);
    for (int i = 0; i < num; i++) {                     // np.linspace: both ends included, the last exactly hi
      r.az.push_back(i == num - 1 ? hi : lo + i * step);
      r.rng.push_back(rmin);
    }
  }
  return true;
}

// tracker.py _remember_held
void remember_held(World& w) {
  const std::vector<int64_t> ids = latched(w);
  for (const Track& k : w.tracks) {
    if (!has_id(ids, k.id)) continue;
    Held h;
    h.cls = k.cls;
    h.pos[0] = k.pos()[0]; h.pos[1] = k.pos()[1];
    h.h = k.h; h.L = k.L; h.W = k.W;
    for (int i = 0; i < 2; i++)
      for (int j = 0; j < 2; j++) h.cov[i][j] = k.cov(i, j);
    h.l = k.l;
    h.car = false;
    auto it = held_at(w.held, k.id);
    if (it != w.held.end() && it->first == k.id) it->second = h;
    else w.held.insert(it, {k.id, h});
  }
  w.held.erase(std::remove_if(w.held.begin(), w.held.end(), [&ids](const std::pair<int64_t, Held>& e) { return !has_id(ids, e.first); }), w.held.end());
}

void drop_tracks(std::vector<Track>& tracks, const std::vector<int64_t>& drop) {
  if (drop.empty()) return;
  tracks.erase(std::remove_if(tracks.begin(), tracks.end(), [&drop](const Track& k) { return std::find(drop.begin(), drop.end(), k.id) != drop.end(); }),
               tracks.end());
}
}  // namespace

// ------------------------------------------------------------ reset and reconfiguration
void World::init(const pt_zone_config& z, int sides_, const WorldCfg& c, const MeasCfg& m) {
  const pt_zone_config zc = z;          // the arguments may be this World's own members
  const WorldCfg wc = c;
  const MeasCfg mm = m;
  zone = zc;
  sides = sides_;
  cfg = wc;
  mc = mm;
  next_id = 1;
  clear_state(*this);
}

void World::reset() { clear_state(*this); }      // ids are not used again

void World::restart(double t_new) {
  stats.restart++;
  for (auto& [id, h] : held) {
    if (h.car) continue;
    double x, y;
    to_car(h.pos, pose, x, y);
    h.car = true;
    h.pos[0] = x; h.pos[1] = y;
    h.h = wrap(h.h - pose[2]);          // cov stays as it was, as in the reference
  }
  tracks.clear();
  has_t = has_still = false;
  t = still_since = 0;
  for (int s = 0; s < 2; s++) {
    if (!(sides >> s & 1)) continue;
    zones[s].restart(t_new);
    new_edges(*this, s);
  }
  for (int s = 0; s < 2; s++) {
    has_answer[s] = false;
    answers[s] = ZoneAnswer{};
  }
}

// an impossible car changes nothing (the reference raises ValueError; the C interface refuses it first)
void World::set_zone(const pt_zone_config& z) {
  double v[13];
  static_assert(sizeof(pt_zone_config) == sizeof v, "a field was added to pt_zone_config: check it here");
  std::memcpy(v, &z, sizeof v);
  for (double x : v)
    if (!std::isfinite(x)) return;
  if (!(z.ego_front > z.ego_rear && z.ego_half_width > 0)) return;
  zone = z;
  for (int s = 0; s < 2; s++) {
    if (!(sides >> s & 1)) continue;
    zones[s].set_zone(zone);
    new_edges(*this, s);
  }
}

// the calibration of camera `cam` changed: tracks are road-fixed and stay; what the old one said about range is not trusted
void World::set_calibration(int cam) {
  if (cam < 0 || cam > 3) return;
  for (int s = 0; s < 2; s++)
    if (sides >> s & 1) zones[s].drop_camera(cam);
  for (Track& k : tracks) {
    if (k.last_cam_t[cam] == -INF) continue;
    const double* p = k.pos();
    const double R = std::hypot(p[0] - pose[0], p[1] - pose[1]);
    const double sb = range_bias_sigma(R, mc), grow = (cfg.recal_range * R) * (cfg.recal_range * R);
    k.xS[2] = 0.0;
    k.xM[4] = 0.0;
    for (int j = 0; j < 3; j++) k.PS[2][j] = k.PS[j][2] = 0.0;
    for (int j = 0; j < 5; j++) k.PM[4][j] = k.PM[j][4] = 0.0;
    k.PS[2][2] = sb * sb;
    k.PM[4][4] = sb * sb;
    k.PS[0][0] += grow; k.PS[1][1] += grow;
    k.PM[0][0] += grow; k.PM[1][1] += grow;
  }
}

// camera `cam` is gone: what it saw empty no longer counts; its tracks stay
void World::remove_camera(int cam) {
  if (cam < 0 || cam > 3) return;
  for (int s = 0; s < 2; s++)
    if (sides >> s & 1) zones[s].drop_camera(cam);
  for (Track& k : tracks) {
    k.last_cam_t[cam] = -INF;
    if (k.cam == cam) k.cam = -1;
  }
}

// ------------------------------------------------------------ duplicates
void World::stage_twins(Work& w) {
  struct V { Track* k; double az, r; };
  std::vector<V> v;
  v.reserve(tracks.size());
  for (Track& k : tracks) {
    if (!(k.cls == 0 || k.cls == 1)) continue;
    const double dx = k.pos()[0] - w.O[0], dy = k.pos()[1] - w.O[1];
    v.push_back({&k, std::atan2(dy, dx), std::hypot(dx, dy)});
  }
  auto used = [&w](int64_t id) { return std::find(w.used_t.begin(), w.used_t.end(), id) != w.used_t.end(); };
  std::vector<int64_t> drop;
  auto dropped = [&drop](int64_t id) { return std::find(drop.begin(), drop.end(), id) != drop.end(); };
  for (size_t x = 0; x < v.size(); x++) {
    Track& a = *v[x].k;
    const double aa = v[x].az, ra = v[x].r;
    for (size_t y = 0; y < x; y++) {
      Track& b = *v[y].k;
      const double ab = v[y].az, rb = v[y].r;
      const bool na = used(a.id), nb = used(b.id);
      if (!(na || nb)) continue;
      bool apart = std::fabs(wrap(aa - ab)) * py_min(ra, rb) > cfg.twin_across;
      if (!apart) {
        const double ratio = py_max(ra, 0.3) / py_max(rb, 0.3);
        if (ratio <= 0) { failed = true; return; }      // math.log raises
        apart = std::fabs(std::log(ratio)) > cfg.twin_log;
      }
      if (apart) {
        a.twin.erase(b.id);
        continue;
      }
      const int* had = a.twin.find(b.id);
      const int n = (had ? *had : 0) + (na != nb ? 1 : -cfg.twin_apart);
      a.twin.set(b.id, std::max(n, cfg.twin_floor));
      if (n >= cfg.twin_n) {
        // (conf, hits, -id): the higher one stays
        const bool keep_a = a.conf != b.conf ? a.conf : a.hits != b.hits ? a.hits > b.hits : a.id <= b.id;
        Track& k = keep_a ? a : b;
        Track& o = keep_a ? b : a;
        if (dropped(o.id) || dropped(k.id)) continue;
        drop.push_back(o.id);
        merge(k, o);
      }
    }
  }
  drop_tracks(tracks, drop);
}

void World::merge(Track& keep, Track& gone) {
  keep.l = py_max(keep.l, gone.l);
  keep.t_seen = py_max(keep.t_seen, gone.t_seen);
  keep.t_clear = py_max(keep.t_clear, gone.t_clear);
  keep.t_body = py_max(keep.t_body, gone.t_body);
  keep.conf = keep.conf || gone.conf;
  for (int s = 0; s < 2; s++)
    if (sides >> s & 1) zones[s].merged(gone.id, keep.id);
  auto it = held_at(held, gone.id);
  if (it != held.end() && it->first == gone.id) {       // held.setdefault(keep, held.pop(gone))
    const Held h = it->second;
    held.erase(it);
    auto to = held_at(held, keep.id);
    if (to == held.end() || to->first != keep.id) held.insert(to, {keep.id, h});
  }
}

// two vehicles cannot share road
void World::stage_exclude() {
  std::vector<Track*> v;
  v.reserve(tracks.size());
  for (Track& k : tracks)
    if (k.cls == 0 || k.cls == 1) v.push_back(&k);
  const int hits_max = cfg.excl_hits_max;
  // descending by (conf, min(hits, excl_hits_max), -t0, -id): confirmed, seen more, older, lower id first
  std::sort(v.begin(), v.end(), [hits_max](const Track* a, const Track* b) {
    if (a->conf != b->conf) return a->conf;
    const int ha = std::min(a->hits, hits_max), hb = std::min(b->hits, hits_max);
    if (ha != hb) return ha > hb;
    if (a->t0 != b->t0) return a->t0 < b->t0;
    return a->id < b->id;
  });
  std::vector<int64_t> drop;
  auto dropped = [&drop](int64_t id) { return std::find(drop.begin(), drop.end(), id) != drop.end(); };
  for (size_t i = 0; i < v.size(); i++) {
    Track& a = *v[i];
    if (dropped(a.id)) continue;
    for (size_t j = i + 1; j < v.size(); j++) {
      Track& b = *v[j];
      if (dropped(b.id)) continue;
      const double dx = b.pos()[0] - a.pos()[0], dy = b.pos()[1] - a.pos()[1];
      if (dx * dx + dy * dy > cfg.excl_dist * cfg.excl_dist) {       // no timer survives a pair that moved apart
        a.ov.erase(b.id);
        b.ov.erase(a.id);
        continue;
      }
      const double ov = overlap(a.pos(), a.h, a.L, a.W, b.pos(), b.h, b.L, b.W);
      if (ov < cfg.excl_overlap) {
        a.ov.erase(b.id);
        b.ov.erase(a.id);
        continue;
      }
      const double t1 = a.ov.at(b.id, t);
      const int* seen_both = a.distinct.find(b.id);
      const int together = seen_both ? *seen_both : 0;
      double hold = !b.conf ? cfg.excl_new_s : together < cfg.excl_together_n ? cfg.excl_s : cfg.excl_seen_both_s;
      if (ov > cfg.excl_full && together < cfg.excl_together_n) hold = py_min(hold, cfg.excl_full_s);
      if (t - t1 >= hold) {
        drop.push_back(b.id);
        merge(a, b);
      }
    }
  }
  drop_tracks(tracks, drop);
}

// ------------------------------------------------------------ births
void World::stage_births(const Pic& p, Work& w) {
  for (size_t j = 0; j < w.boxes.size(); j++) {
    const Box& b = w.boxes[j];
    if ((j < w.used_b.size() && w.used_b[j]) || b.own != CLEAR || b.score < cfg.low) continue;
    const double at[2] = {w.O[0] + b.R * std::cos(b.az), w.O[1] + b.R * std::sin(b.az)};
    double x, y;
    to_car(at, p.pose, x, y);
    const Prior& pr = PRIOR[b.cls];
    if (b.centre_ok && zone.ego_rear - cfg.inside_rear_extra < x && x < zone.ego_front && std::fabs(y) < zone.ego_half_width + cfg.inside_y_extra) {
      stats.start_inside_ego++;                   // a vehicle centred there would stand in our car
      continue;
    }
    if (b.score < cfg.start && (b.score < cfg.start_zone || !(b.cls == 0 || b.cls == 1) || !in_margin(x, y, pr.L, pr.W))) continue;
    bool near = false;
    for (const Track& k : tracks) {
      if (group(k.cls) != group(b.cls)) continue;
      const double dx = k.pos()[0] - w.O[0], dy = k.pos()[1] - w.O[1];
      const double r = std::hypot(dx, dy);
      if (std::fabs(wrap(b.az - std::atan2(dy, dx))) * py_min(r, b.R) < cfg.near_across && std::fabs(b.lr - std::log(py_max(r, 0.3))) < cfg.near_log) {
        near = true;
        break;
      }
    }
    if (near) {
      stats.duplicate_start++;
      continue;
    }
    birth(*this, b, p, w.O, w.psi);
    if (failed) return;
  }
}

// ------------------------------------------------------------ end
void World::stage_guard() {
  const size_t before = tracks.size();
  tracks.erase(std::remove_if(tracks.begin(), tracks.end(), [](const Track& k) { return !finite_state(k); }), tracks.end());
  stats.non_finite_dropped += static_cast<int64_t>(before - tracks.size());      // a zone that held it keeps holding
}

void World::stage_prune() {
  const std::vector<int64_t> zone_held = latched(*this, true);
  std::vector<size_t> keep;
  keep.reserve(tracks.size());
  for (size_t i = 0; i < tracks.size(); i++) {
    const Track& k = tracks[i];
    const double* p = k.pos();
    const double r = std::hypot(p[0] - pose[0], p[1] - pose[1]);
    const double un = t - k.t_seen;
    const bool lost = std::sqrt(py_max(py_max(k.cov(0, 0), k.cov(1, 1)), 0.0)) > py_max(cfg.lost_sigma, cfg.lost_range * r);
    bool dead;
    if (has_id(zone_held, k.id)) {                 // the zone holds it: missed boxes do not end it
      dead = r > cfg.max_range;
    } else {
      dead = r > cfg.max_range || k.l < (k.conf ? cfg.l_end : cfg.l_end_new) || (!k.conf && (t - k.t0 > cfg.new_age_s || un > cfg.new_unseen_s));
      if (!dead && un > cfg.lost_after_s) {
        if (!k.stand && un > cfg.unseen_move_s) dead = true;
        else if (k.stand && !k.in_view && un > cfg.unseen_stand_s) dead = true;
        else if (lost) dead = true;
      }
    }
    if (!dead) keep.push_back(i);
  }
  const size_t cap = static_cast<size_t>(std::max(cfg.max_tracks, 0));
  if (keep.size() > cap) {                        // held first, then confirmed, then the more certain, then the lower id
    std::stable_sort(keep.begin(), keep.end(), [this, &zone_held](size_t ia, size_t ib) {
      const Track &a = tracks[ia], &b = tracks[ib];
      const bool ha = has_id(zone_held, a.id), hb = has_id(zone_held, b.id);
      if (ha != hb) return ha;
      if (a.conf != b.conf) return a.conf;
      if (a.l != b.l) return a.l > b.l;
      return a.id < b.id;
    });
    keep.resize(cap);
    std::sort(keep.begin(), keep.end());          // back to ascending id (the list's order)
    stats.capacity++;
  }
  if (keep.size() == tracks.size()) return;
  for (size_t i = 0; i < keep.size(); i++)
    if (keep[i] != i) tracks[i] = std::move(tracks[keep[i]]);
  tracks.resize(keep.size());
}

void World::stage_forget_dead() {
  auto live = [this](int64_t id) { return find(id) != nullptr; };
  auto forget = [&live](auto& m) {
    m.v.erase(std::remove_if(m.v.begin(), m.v.end(), [&live](const auto& e) { return !live(e.first); }), m.v.end());
  };
  for (Track& k : tracks) {
    forget(k.ov);
    forget(k.twin);
    forget(k.distinct);
  }
}

// ------------------------------------------------------------ zones and output
void World::stage_zones(const Pic& p, Work& w) {
  Rays rays = p.rays;
  if (!add_box_rays(w.boxes, p.pose[2], cfg, rays)) { failed = true; return; }
  const std::vector<ZoneTrack> asked = zone_tracks(*this, pose, 0.0), tentative = tentative_tracks(pose, 0.0);
  for (int s = 0; s < 2; s++) {
    if (!(sides >> s & 1)) continue;
    edges[s] = edge_of(s, p.edge[s]);
    zones[s].add_view(t, p.origin, rays, p.cam.bit());
    if (rules.weak_n != 0) {
      int n = 0;
      for (const BoxMeas& m : p.boxes)
        n += m.own != OWN && (m.cls == 0 || m.cls == 1 || m.cls == 2 || m.cls == 4) && m.score >= rules.weak_score && box_in_zone(m, s);
      zones[s].add_against(t, AGAINST_WEAK, n, p.cam.bit());
    }
    if (rules.withheld_n != 0) zones[s].add_against(t, AGAINST_WITHHELD, p.withheld[s], p.cam.bit());
    if (rules.body_cap)
      for (const BoxMeas& m : p.boxes)
        if (m.own == CLEAR && (m.cls == 0 || m.cls == 1 || m.cls == 2 || m.cls == 4) && m.score >= rules.weak_score && box_in_zone(m, s)) {
          zones[s].note_clear(t);
          break;
        }
    answers[s] = zones[s].step(t, asked, edges[s], reason[s], tentative, speed);
    has_answer[s] = true;
  }
  remember_held(*this);
}

std::vector<ZoneTrack> World::tentative_tracks(const double pose_[3], double ahead_s) const {
  const std::vector<int64_t> holding = latched(*this, true);
  std::vector<ZoneTrack> out;
  for (const Track& k : tracks)
    if (!(k.conf && (k.l >= 0 || has_id(holding, k.id)))) out.push_back(zone_track(k, pose_, t - k.t_seen, ahead_s));
  return out;
}

// does the road outline of a box (its road corners, vehicle frame) reach into the zone of `side`?  Corners above the horizon cannot tell
bool World::box_in_zone(const BoxMeas& m, int side) const {
  double q[4][2];
  int k = 0;
  for (int i = 0; i < 4; i++) {
    const double R = m.pt_R[i], az = m.pt_az[i];
    if (!(std::isfinite(R) && std::isfinite(az))) continue;
    q[k][0] = m.origin[0] + R * std::cos(az);
    q[k][1] = m.origin[1] + R * std::sin(az);
    k++;
  }
  if (!k) return false;
  double x0, x1, y0, y1;
  pt::zone_bsz(zone, side ? -1 : 1, x0, x1, y0, y1);
  return quad_in_rect(q, k, x0, x1, y0, y1);
}

// _mismatch: a sighting whose place is not the track's.  A run of them marks the sides whose zone either place comes near; one that agrees ends it.
void World::mismatch(const Pic& p, Track& k, const Box& b, const double O[2]) {
  if (std::isnan(rules.mismatch_m) || !k.conf || b.own != CLEAR) return;
  if (p.t - k.mis_seen > rules.mismatch_gap_s + 1e-6) k.mis_since = INF;
  k.mis_seen = py_max(k.mis_seen, p.t);
  const double seen[2] = {O[0] + b.R * std::cos(b.az), O[1] + b.R * std::sin(b.az)};
  const double* at = k.stand ? k.xS : k.xM;             // Track.pos
  if (std::hypot(seen[0] - at[0], seen[1] - at[1]) <= py_max(rules.mismatch_m, rules.mismatch_rel * b.R)) {
    k.mis_since = INF;
    for (int s = 0; s < 2; s++)
      if (sides >> s & 1) zones[s].mis.erase(k.id);
    return;
  }
  k.mis_since = py_min(k.mis_since, p.t);
  if (p.t - k.mis_since < rules.mismatch_s - 1e-6) return;
  double place[2][2];
  to_car(seen, p.pose, place[0][0], place[0][1]);
  to_car(at, p.pose, place[1][0], place[1][1]);
  const double m = rules.mismatch_margin;
  for (int s = 0; s < 2; s++) {
    if (!(sides >> s & 1)) continue;
    double x0, x1, y0, y1;
    pt::zone_bsz(zone, s ? -1 : 1, x0, x1, y0, y1);
    for (const auto& c : place) {                       // an outline of 4.2 x 1.8 m along our car
      const double q[4][2] = {{c[0] + 2.1, c[1] + 0.9}, {c[0] + 2.1, c[1] - 0.9}, {c[0] - 2.1, c[1] - 0.9}, {c[0] - 2.1, c[1] + 0.9}};
      if (quad_in_rect(q, 4, x0 - m, x1 + m, y0 - m, y1 + m)) zones[s].mis.set(k.id, p.t);
    }
  }
}

// the edge of `side` after a picture that brought `e` for it: the line map's NearEdge, today's slot, or nothing (then the old one ages)
Edge World::edge_of(int side, const EdgeIn& e) {
  if (e.kind == PW_EDGE_NEAR) {
    has_map[side] = true;
    map_t[side] = t;
    map_edge[side] = e.near;
    return e.near;
  }
  if (e.kind != PW_EDGE_NONE) {
    has_map[side] = false;
    map_t[side] = 0;
    map_edge[side] = Edge{};
    return edge_filters[side].update(t, &e, cfg);
  }
  if (!has_map[side]) return edge_filters[side].update(t, nullptr, cfg);
  const double age = t - map_t[side];
  if (!map_edge[side].valid || age > cfg.edge_drop_s + 1e-6) return Edge{};
  Edge out = map_edge[side];
  out.age = map_edge[side].age + age;
  return out;
}

// the output in our car's frame at the reference time; the state is not changed (the zones are asked on copies)
void World::publish(double t_ref, const double pose_[3], const int* reason_, pw_out& out) const {
  std::memset(&out, 0, sizeof out);
  if (!has_t) return;
  const double at = py_max(t, py_min(t_ref, t + cfg.lead_max_s));
  const double* ps = pose_ ? pose_ : pose;
  const int* why = reason_ ? reason_ : reason;
  const double lead = at - t;
  out.t = t;
  out.t_ref = at;

  const std::vector<ZoneTrack> asked = zone_tracks(*this, ps, lead), tentative = tentative_tracks(ps, lead);
  // no picture was accepted for too long: what was seen empty then says nothing now (the raw reference time, before the clip)
  const bool old = !std::isnan(rules.free_max_age_s) && t_ref - t > rules.free_max_age_s;
  std::vector<int64_t> named = latched(*this);
  for (int s = 0; s < 2; s++) {
    if (!(sides >> s & 1) || !has_answer[s]) continue;
    SideZone copy = zones[s];
    ZoneAnswer a = copy.step(t, asked, edges[s], why[s], tentative);
    if (old && a.state == PW_FREE) {
      a.state = PW_UNKNOWN; a.cause = PW_CAUSE_NO_EVIDENCE; a.probability = 0.0; a.block = PW_BLOCK_STALE;
    }
    pw_zone_out& z = out.zone[s];
    z.has = 1;
    z.state = a.state; z.cause = a.cause; z.reason = a.reason; z.block = a.block; z.narrow = a.narrow ? 1 : 0;
    z.share = a.share; z.probability = a.probability;
    z.n_ids = static_cast<int>(std::min<size_t>(a.ids.size(), PW_MAX_OUT));
    for (int i = 0; i < z.n_ids; i++) z.ids[i] = a.ids[static_cast<size_t>(i)];
    named.insert(named.end(), a.ids.begin(), a.ids.end());
  }
  std::sort(named.begin(), named.end());
  named.erase(std::unique(named.begin(), named.end()), named.end());

  const double head = cfg.head_sigma_deg * (PI / 180.0);
  auto fill = [&](pw_track_out& o, int64_t id, int cls, double x, double y, double h, double L, double W, const double cov2[2][2], double l) {
    o.id = id; o.cls = cls;
    o.x = x; o.y = keep_off_ego(x, y, h, L, W, zone); o.heading = h; o.length = L; o.width = W;
    o.cov[0] = cov2[0][0]; o.cov[1] = cov2[0][1]; o.cov[3] = cov2[1][0]; o.cov[4] = cov2[1][1];
    o.cov[8] = head * head;
    o.p_exist = 1 - std::exp(-py_max(l, cfg.pd_min));
  };

  for (const Track& k : tracks) {
    const bool is_named = has_id(named, k.id);
    if (!(k.conf && k.l >= 0) && !is_named) continue;
    const double vx = k.vx(), vy = k.vy();
    const double p[2] = {k.pos()[0] + vx * lead, k.pos()[1] + vy * lead};
    double x, y;
    to_car(p, ps, x, y);
    const double h = wrap(k.h - ps[2]);
    if (!is_named && zone.ego_rear <= x && x <= zone.ego_front && std::fabs(y) < zone.ego_half_width - cfg.inside_pub_y)
      continue;                        // centred inside our own car: not a road user
    if (out.n >= PW_MAX_OUT) break;
    const double cov_w[2][2] = {{k.cov(0, 0), k.cov(0, 1)}, {k.cov(1, 0), k.cov(1, 1)}};
    double cov2[2][2];
    rotate_cov(ps, cov_w, cov2);
    pw_track_out& o = out.tracks[out.n++];
    fill(o, k.id, k.cls, x, y, h, k.L, k.W, cov2, k.l);
    double sp = std::hypot(vx, vy);
    if (vx * std::cos(k.h) + vy * std::sin(k.h) < 0) sp = -sp;
    o.speed = sp;
    for (int c = 0; c < 4; c++)
      if (k.last_cam_t[c] != -INF && k.last_cam_t[c] > t - cfg.seen_by_s) o.seen_mask |= 1 << c;
    o.coasting = o.seen_mask ? 0 : 1;
    if (!k.stand) {
      const double vw[2][2] = {{k.PM[2][2], k.PM[2][3]}, {k.PM[3][2], k.PM[3][3]}};
      double vc[2][2];
      rotate_cov(ps, vw, vc);
      o.vcov[0] = vc[0][0]; o.vcov[1] = vc[0][1]; o.vcov[2] = vc[1][0]; o.vcov[3] = vc[1][1];
    }
  }
  // held, but the track itself is gone: its last place, marked as coasting
  for (int64_t id : named) {
    bool live = false;
    for (const Track& k : tracks) live = live || k.id == id;
    if (live) continue;
    const auto it = std::lower_bound(held.begin(), held.end(), id, [](const std::pair<int64_t, Held>& e, int64_t i) { return e.first < i; });
    if (it == held.end() || it->first != id) continue;
    if (out.n >= PW_MAX_OUT) break;
    const Held& h = it->second;
    double x = h.pos[0], y = h.pos[1], hd = h.h, cov2[2][2];
    if (h.car) {
      std::memcpy(cov2, h.cov, sizeof cov2);
    } else {
      to_car(h.pos, ps, x, y);
      hd = wrap(h.h - ps[2]);
      rotate_cov(ps, h.cov, cov2);
    }
    pw_track_out& o = out.tracks[out.n++];
    fill(o, id, h.cls, x, y, hd, h.L, h.W, cov2, h.l);
    o.coasting = 1;
  }
}

// ------------------------------------------------------------ helpers both halves call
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
  const double* p = k.pos();
  const double at[2] = {p[0] + k.vx() * ahead_s, p[1] + k.vy() * ahead_s};
  ZoneTrack z{};
  z.id = k.id; z.cls = k.cls;
  double y;
  to_car(at, pose_, z.x, y);
  z.h = wrap(k.h - pose_[2]); z.L = k.L; z.W = k.W;
  z.y = keep_off_ego(z.x, y, z.h, k.L, k.W, zone);
  const double cov_w[2][2] = {{k.cov(0, 0), k.cov(0, 1)}, {k.cov(1, 0), k.cov(1, 1)}};
  double cov2[2][2];
  rotate_cov(pose_, cov_w, cov2);
  for (int i = 0; i < 2; i++)
    for (int j = 0; j < 2; j++) z.cov[i][j] = cov2[i][j];
  const double head = cfg.head_sigma_deg * (PI / 180.0);
  z.cov[2][2] = head * head;
  z.age = age;
  z.p_exist = 1 - std::exp(-(cfg.pd_min > k.l ? cfg.pd_min : k.l));          // Python max(k.l, pd_min)
  z.t_body = k.t_body;
  if (rules.long_hold)                               // tracker.py _both_cameras: camera bits are side * 2 + view
    for (int s = 0; s < 2; s++)
      z.both = z.both || (k.last_cam_t[2 * s] > t - rules.long_hold_both_s && k.last_cam_t[2 * s + 1] > t - rules.long_hold_both_s);
  return z;
}
Track* World::find(int64_t id) {
  for (Track& k : tracks)
    if (k.id == id) return &k;
  return nullptr;
}
}  // namespace ptw
