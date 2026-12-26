// Package 7: the C interface podtrack_world.h.  A handle is one World plus the front end of each camera.  Every argument is checked before anything
// changes (PT_ERR_ARG / PT_ERR_RANGE leave the handle as it was); no exception crosses the interface (PT_ERR_INTERNAL until pw_reset).  Owner: W7.
#include <cmath>
#include <limits>
#include <type_traits>
#include <memory>
#include <new>

#include "world_tracker.hpp"

namespace {
struct Constant { const char* name; double value; bool integer; };
constexpr Constant CONSTANTS[] = {
#define W(T, n, d) {#n, static_cast<double>(d), static_cast<T>(0.5) == static_cast<T>(0)},
#define M(T, n, d) {#n, static_cast<double>(d), static_cast<T>(0.5) == static_cast<T>(0)},
#include "world_config.def"
#undef W
#undef M
};
constexpr int N_CONSTANTS = static_cast<int>(sizeof(CONSTANTS) / sizeof(CONSTANTS[0]));
constexpr int MAX_SIZE = 8192, MIN_SIZE = 16;      // picture sizes (ownmask.parse_outlines)
constexpr double MAX_PIXEL = 1e5;                  // outline numbers (ownmask._finite)

using ptw::NaN;
struct Rule { const char* name; double value; bool optional, integer, boolean; };
constexpr Rule RULES[] = {
#define R(T, n, d) {#n, static_cast<double>(d), false, static_cast<T>(0.5) == static_cast<T>(0), std::is_same<T, bool>::value},
#define O(n, d) {#n, d, true, false, false},
#include "world_rules.def"
#undef R
#undef O
};
constexpr int N_RULES = static_cast<int>(sizeof(RULES) / sizeof(RULES[0]));

// the values of pw_rules_default() order -> the struct; false: a value of the wrong kind, or a rule the native tracker does not have
bool make_rules(const double* v, ptw::RulesCfg& rules) {
  for (int i = 0; i < N_RULES; i++) {
    if (!(std::isfinite(v[i]) || (RULES[i].optional && std::isnan(v[i])))) return false;
    if (RULES[i].integer && !(std::fabs(v[i]) <= 1e9 && std::floor(v[i]) == v[i])) return false;
    if (RULES[i].boolean && !(v[i] == 0.0 || v[i] == 1.0)) return false;
  }
  int i = 0;
#define R(T, n, d) rules.n = static_cast<T>(v[i++]);
#define O(n, d) rules.n = v[i++];
#include "world_rules.def"
#undef R
#undef O
  return std::isnan(rules.inside_margin) && std::isnan(rules.box_clear_margin);
}

bool finite(const double* v, int n) {
  for (int i = 0; i < n; i++)
    if (!std::isfinite(v[i])) return false;
  return true;
}

// the values of pw_config_default() order -> the structs; false: something the native tracker cannot hold
bool make_config(const double* v, ptw::WorldCfg& cfg, ptw::MeasCfg& mc) {
  for (int i = 0; i < N_CONSTANTS; i++) {
    if (!std::isfinite(v[i])) return false;
    if (CONSTANTS[i].integer && !(std::fabs(v[i]) <= 1e9 && std::floor(v[i]) == v[i])) return false;
  }
  int i = 0;
#define W(T, n, d) cfg.n = static_cast<T>(v[i++]);
#define M(T, n, d) mc.n = static_cast<T>(v[i++]);
#include "world_config.def"
#undef W
#undef M
  return cfg.cells_along * 3 == ptw::NCELL && cfg.cells_along == 11 && cfg.max_tracks >= 1 && cfg.max_tracks <= ptw::MAX_LIVE;
}

// the checks of tracker.WorldTracker.set_zone
bool zone_ok(const pt_zone_config* z) {
  if (!z) return false;
  const double v[] = {z->ego_front, z->ego_rear, z->ego_half_width, z->lat_min, z->lat_max, z->bsz_behind, z->p_on,
                      z->hold_s, z->hold_tol_s, z->warmup_s, z->scale, z->unseen_in_s, z->unseen_out_s};
  return finite(v, static_cast<int>(sizeof(v) / sizeof(v[0]))) && z->ego_front > z->ego_rear && z->ego_half_width > 0;
}

bool camera_ok(const pw_camera& c) {
  const pw_lens& l = c.lens;
  if (l.width < MIN_SIZE || l.width > MAX_SIZE || l.height < MIN_SIZE || l.height > MAX_SIZE) return false;
  const double v[] = {l.fx, l.fy, l.cx, l.cy};
  if (!finite(v, 4) || !finite(l.k, 4) || l.fx == 0.0 || l.fy == 0.0 || !finite(c.R, 9) || !finite(c.p, 3)) return false;
  if (c.n_poly < 1 || c.n_poly > PW_MAX_POLY) return false;
  for (int q = 0; q < c.n_poly; q++) {
    if (c.poly_n[q] < 3 || c.poly_n[q] > PW_MAX_POLY_PTS) return false;
    for (int e = 0; e < c.poly_n[q]; e++)
      if (!(std::fabs(c.poly[q][e][0]) <= MAX_PIXEL && std::fabs(c.poly[q][e][1]) <= MAX_PIXEL)) return false;
  }
  if (c.has_handle) {
    const double h[] = {c.handle_box[0], c.handle_box[1], c.handle_box[2], c.handle_box[3], c.handle_max_width, c.handle_grow_px, c.handle_grow_radius};
    for (const double x : h)
      if (!(std::fabs(x) <= MAX_PIXEL)) return false;
  }
  return true;
}

int check_picture(const pw_picture& p) {
  if (p.side < 0 || p.side > 1 || p.view < 0 || p.view > 1 || p.n_dets < 0 || p.n_lines < 0) return PT_ERR_ARG;
  if (p.n_dets > PW_MAX_DETS || p.n_lines > PW_MAX_LINES) return PT_ERR_RANGE;
  if ((p.n_dets && !p.dets) || (p.n_lines && !p.lines) || !finite(p.pose, 3) || !std::isfinite(p.speed)) return PT_ERR_ARG;
  for (int i = 0; i < p.n_dets; i++)
    if (p.dets[i].cls < 0 || p.dets[i].cls > 4) return PT_ERR_ARG;
  for (int i = 0; i < p.n_lines; i++) {
    const pw_line& l = p.lines[i];
    if (l.n < 0 || (l.n && (!l.xs || !l.ys))) return PT_ERR_ARG;
    if (l.n > PW_MAX_LINE_PTS) return PT_ERR_RANGE;
  }
  for (const pw_edge& e : p.edge) {
    if (e.kind != PW_EDGE_NONE && e.kind != PW_EDGE_SLOT && e.kind != PW_EDGE_NEAR) return PT_ERR_ARG;
    if (e.kind != PW_EDGE_SLOT) continue;
    if (e.n < 0 || (e.n && (!e.xs || !e.ys || !e.known))) return PT_ERR_ARG;
    if (e.n > PT_MAX_STATIONS) return PT_ERR_RANGE;
  }
  return PT_OK;
}

ptw::EdgeIn edge_in(const pw_edge& e) {
  ptw::EdgeIn in;
  in.kind = e.kind;
  if (e.kind == PW_EDGE_SLOT) {
    in.n = e.n; in.xs = e.xs; in.ys = e.ys; in.var = e.var; in.known = e.known;
  } else if (e.kind == PW_EDGE_NEAR) {
    in.near.valid = e.valid != 0;
    in.near.line_id = e.line_id;
    in.near.dist = e.dist; in.near.sigma = e.sigma; in.near.x_from = e.x_from; in.near.x_to = e.x_to; in.near.age = e.age;
  }
  return in;
}

void clear_front_memory(ptw::FrontEnd* f) {
  if (f) f->own.spots.s.clear();
}
}  // namespace

// World keeps pointers into itself and a FrontEnd into itself: both live on the heap and are never copied
struct pw_tracker {
  ptw::World w;
  std::unique_ptr<ptw::FrontEnd> front[2][2];       // [side][view]
  ptw::Pic pic;                                     // reused: no allocation per picture once the vectors have grown
  pw_out out{};
};

extern "C" {
int pw_abi(void) { return PW_ABI; }

int pw_sizeof(int which) {
  switch (which) {
    case 0: return static_cast<int>(sizeof(pw_camera));
    case 1: return static_cast<int>(sizeof(pw_det));
    case 2: return static_cast<int>(sizeof(pw_line));
    case 3: return static_cast<int>(sizeof(pw_edge));
    case 4: return static_cast<int>(sizeof(pw_picture));
    case 5: return static_cast<int>(sizeof(pw_track_out));
    case 6: return static_cast<int>(sizeof(pw_zone_out));
    case 7: return static_cast<int>(sizeof(pw_out));
    case 8: return static_cast<int>(sizeof(pw_stats));
    case 9: return static_cast<int>(sizeof(pw_lens));
    default: return -1;
  }
}

int pw_config_count(void) { return N_CONSTANTS; }
const char* pw_config_name(int i) { return i >= 0 && i < N_CONSTANTS ? CONSTANTS[i].name : nullptr; }
double pw_config_default(int i) { return i >= 0 && i < N_CONSTANTS ? CONSTANTS[i].value : ptw::NaN; }

int pw_rules_count(void) { return N_RULES; }
const char* pw_rules_name(int i) { return i >= 0 && i < N_RULES ? RULES[i].name : nullptr; }
double pw_rules_default(int i) { return i >= 0 && i < N_RULES ? RULES[i].value : ptw::NaN; }

pw_tracker* pw_create(const pt_zone_config* zone, int sides, const double* cfg, int n_cfg) {
  return pw_create_rules(zone, sides, cfg, n_cfg, nullptr, 0);
}

pw_tracker* pw_create_rules(const pt_zone_config* zone, int sides, const double* cfg, int n_cfg, const double* rules, int n_rules) {
  if (!zone_ok(zone) || sides < 1 || sides > 3 || (cfg && n_cfg != N_CONSTANTS) || (rules && n_rules != N_RULES)) return nullptr;
  try {
    ptw::WorldCfg wc;
    ptw::MeasCfg mc;
    if (cfg && !make_config(cfg, wc, mc)) return nullptr;
    ptw::RulesCfg rc;
    if (rules && !make_rules(rules, rc)) return nullptr;
    std::unique_ptr<pw_tracker> t(new pw_tracker());
    t->w.rules = rc;
    t->w.init(*zone, sides, wc, mc);
    // what the front end and this file read, whatever World::init does with it
    t->w.cfg = wc;
    t->w.mc = mc;
    t->w.zone = *zone;
    t->w.sides = sides;
    return t.release();
  } catch (...) {
    return nullptr;
  }
}

void pw_destroy(pw_tracker* t) { delete t; }

int pw_reset(pw_tracker* t) {
  if (!t) return PT_ERR_ARG;
  try {
    t->w.reset();                                   // clears the counters as well, as the reference's reset() does
    t->w.failed = false;
    for (auto& side : t->front)
      for (auto& f : side) clear_front_memory(f.get());
    return PT_OK;
  } catch (...) {
    t->w.failed = true;
    return PT_ERR_INTERNAL;
  }
}

int pw_set_zone(pw_tracker* t, const pt_zone_config* zone) {
  if (!t || !zone_ok(zone)) return PT_ERR_ARG;
  try {
    t->w.set_zone(*zone);
    t->w.zone = *zone;
    for (auto& side : t->front)
      for (auto& f : side)
        if (f) f->own.init(*f->cam, f->lens, *zone);      // the own-car rule uses our body edges
    return PT_OK;
  } catch (...) {
    t->w.failed = true;
    return PT_ERR_INTERNAL;
  }
}

int pw_set_camera(pw_tracker* t, const pw_camera* cam, int mode) {
  if (!t || !cam || (mode != PW_REFINE && mode != PW_RESEAT)) return PT_ERR_ARG;
  if (cam->side < 0 || cam->side > 1 || cam->view < 0 || cam->view > 1 || !(t->w.sides >> cam->side & 1) || !camera_ok(*cam)) return PT_ERR_ARG;
  try {
    auto f = std::make_unique<ptw::FrontEnd>();
    f->init(*cam, t->w.zone);                       // built before anything changes
    const int id = ptw::CamId{cam->side, cam->view}.bit();
    t->w.set_calibration(id);
    if (mode == PW_RESEAT) t->w.remove_camera(id);
    t->front[cam->side][cam->view] = std::move(f);
    return PT_OK;
  } catch (...) {
    t->w.failed = true;
    return PT_ERR_INTERNAL;
  }
}

int pw_remove_camera(pw_tracker* t, int side, int view) {
  if (!t || side < 0 || side > 1 || view < 0 || view > 1) return PT_ERR_ARG;
  try {
    t->w.remove_camera(ptw::CamId{side, view}.bit());
    t->front[side][view].reset();
    return PT_OK;
  } catch (...) {
    t->w.failed = true;
    return PT_ERR_INTERNAL;
  }
}

int pw_frame(pw_tracker* t, const pw_picture* pic) {
  if (!t || !pic) return PT_ERR_ARG;
  const int bad = check_picture(*pic);
  if (bad != PT_OK) return bad;
  ptw::FrontEnd* f = t->front[pic->side][pic->view].get();
  if (!f) return PT_ERR_ARG;                        // no camera set for this side and view
  if (t->w.failed) return PT_ERR_INTERNAL;
  try {
    ptw::Pic& p = t->pic;
    p.t = pic->t;
    p.has_now = pic->has_now != 0;
    p.now = pic->now;
    p.cam = ptw::CamId{pic->side, pic->view};
    p.origin[0] = f->lens.p[0];
    p.origin[1] = f->lens.p[1];
    for (int i = 0; i < 3; i++) p.pose[i] = pic->pose[i];
    p.speed = pic->speed;
    p.lens = &f->lens;
    p.flat_view = nullptr;
    p.placer = true;
    for (int s = 0; s < 2; s++) {
      p.edge[s] = edge_in(pic->edge[s]);
      p.reason[s] = pic->reason[s];
    }
    // as in the reference the front end runs before the time guard: its door-handle memory sees every picture
    p.withheld[0] = p.withheld[1] = 0;
    f->boxes(pic->t, pic->dets, pic->n_dets, t->w.mc, p.boxes, t->w.rules.withheld_score, &p.withheld[pic->side]);
    f->rays(pic->lines, pic->n_lines, t->w.cfg, p.rays);
    const bool taken = t->w.frame(p);
    if (t->w.failed) return PT_ERR_INTERNAL;
    return taken ? PT_OK : 1;
  } catch (...) {
    t->w.failed = true;
    return PT_ERR_INTERNAL;
  }
}

int pw_publish(pw_tracker* t, double t_ref, const double pose[3], const int* reason, const pw_out** out) {
  if (!t || !pose || !out || !finite(pose, 3)) return PT_ERR_ARG;
  if (t->w.failed) return PT_ERR_INTERNAL;
  try {
    pw_out& o = t->out;
    o.n = 0;
    o.t = o.t_ref = ptw::NaN;                       // stays so while no picture has been taken
    for (pw_zone_out& z : o.zone) z = pw_zone_out{};
    if (t->w.has_t) t->w.publish(t_ref, pose, reason, o);
    if (t->w.failed) return PT_ERR_INTERNAL;
    *out = &o;
    return PT_OK;
  } catch (...) {
    t->w.failed = true;
    return PT_ERR_INTERNAL;
  }
}

int pw_get_stats(pw_tracker* t, pw_stats* out) {
  if (!t || !out) return PT_ERR_ARG;
  *out = t->w.stats;
  return PT_OK;
}
}  // extern "C"
