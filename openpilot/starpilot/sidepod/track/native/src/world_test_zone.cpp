// Package 3: leaf entry points for its own tests, test build only.  Exports are pt_test_world_zone_* (the release check refuses pt_test_).
#ifdef PODTRACK_TEST_API
#include <chrono>
#include <cstring>
#include <cstdint>
#include <vector>

#include "world_zone.hpp"

#define API extern "C" __attribute__((visibility("default")))

namespace {
using ptw::Edge;
struct Zone { ptw::WorldCfg cfg; ptw::RulesCfg rules; ptw::SideZone z; };

// values in world_rules.def order, NaN = None
ptw::RulesCfg rules_of(const double* v) {
  ptw::RulesCfg r;
  int i = 0;
#define R(T, n, d) r.n = static_cast<T>(v[i++]);
#define O(n, d) r.n = v[i++];
#include "world_rules.def"
#undef R
#undef O
  return r;
}
struct Filt { ptw::WorldCfg cfg; ptw::EdgeFilter f; };

// values in world_config.def order (W entries first, then M, which this package does not use)
ptw::WorldCfg cfg_of(const double* v) {
  ptw::WorldCfg c;
  int i = 0;
#define W(T, n, d) c.n = static_cast<T>(v[i++]);
#define M(T, n, d)
#include "world_config.def"
#undef W
#undef M
  return c;
}
// ego_front, ego_rear, ego_half_width, lat_min, lat_max, bsz_behind
pt_zone_config zone_of(const double* v) {
  pt_zone_config z{};
  z.ego_front = v[0]; z.ego_rear = v[1]; z.ego_half_width = v[2]; z.lat_min = v[3]; z.lat_max = v[4]; z.bsz_behind = v[5];
  return z;
}
// valid, dist, sigma, x_from, x_to, age, line_id, slot
Edge edge_of(const double* v) {
  Edge e;
  e.valid = v[0] != 0; e.dist = v[1]; e.sigma = v[2]; e.x_from = v[3]; e.x_to = v[4]; e.age = v[5]; e.line_id = static_cast<int>(v[6]); e.slot = v[7] != 0;
  return e;
}
void edge_out(const Edge& e, double* v) {
  const double o[8] = {static_cast<double>(e.valid), e.dist, e.sigma, e.x_from, e.x_to, e.age, static_cast<double>(e.line_id), static_cast<double>(e.slot)};
  std::memcpy(v, o, sizeof o);
}
ptw::Rays rays_of(int n, const double* az, const double* rng) { return ptw::Rays{std::vector<double>(az, az + n), std::vector<double>(rng, rng + n)}; }
// 18 doubles per track: x, y, h, L, W, cov 3x3 row major, age, p_exist, t_body, both
std::vector<ptw::ZoneTrack> tracks_of(int n, const int64_t* ids, const int* cls, const double* v) {
  std::vector<ptw::ZoneTrack> out(static_cast<size_t>(n));
  for (int i = 0; i < n; i++, v += 18) {
    ptw::ZoneTrack& t = out[static_cast<size_t>(i)];
    t = {ids[i], cls[i], v[0], v[1], v[2], v[3], v[4], {{v[5], v[6], v[7]}, {v[8], v[9], v[10]}, {v[11], v[12], v[13]}}, v[14], v[15], v[16], v[17] != 0};
  }
  return out;
}
}  // namespace

API double pt_test_world_zone_overlap(const int64_t* id, const int* cls, const double* track, const double* zone, int sgn) {
  return ptw::zone_overlap_p(tracks_of(1, id, cls, track)[0], zone_of(zone), sgn);
}
API uint64_t pt_test_world_zone_seen_through(const double* cells, const double* origin, int n, const double* az, const double* rng, const double* cfg) {
  double c[ptw::NCELL][2];
  std::memcpy(c, cells, sizeof c);
  return ptw::seen_through(c, origin, rays_of(n, az, rng), cfg_of(cfg));
}

API void* pt_test_world_zone_new(int sgn, const double* zone, const double* cfg, const double* rules) {
  Zone* h = new Zone{cfg_of(cfg), rules_of(rules), {}};
  h->z.init(sgn, zone_of(zone), h->cfg, h->rules);
  return h;
}
API void pt_test_world_zone_free(void* h) { delete static_cast<Zone*>(h); }
API void pt_test_world_zone_set_zone(void* h, const double* zone) { static_cast<Zone*>(h)->z.set_zone(zone_of(zone)); }
API void pt_test_world_zone_cells(void* h, double* out) { std::memcpy(out, static_cast<Zone*>(h)->z.cells, sizeof(double) * 2 * ptw::NCELL); }
API void pt_test_world_zone_add_view(void* h, double t, const double* origin, int n, const double* az, const double* rng, int cam) {
  static_cast<Zone*>(h)->z.add_view(t, origin, rays_of(n, az, rng), cam);
}
API void pt_test_world_zone_drop_camera(void* h, int cam) { static_cast<Zone*>(h)->z.drop_camera(cam); }
API void pt_test_world_zone_restart(void* h, double t) { static_cast<Zone*>(h)->z.restart(t); }
API void pt_test_world_zone_note_clear(void* h, double t) { static_cast<Zone*>(h)->z.note_clear(t); }
API void pt_test_world_zone_merged(void* h, int64_t a, int64_t b) { static_cast<Zone*>(h)->z.merged(a, b); }
API int pt_test_world_zone_quad(const double* quad, int k, const double* rect) {
  double q[4][2];
  std::memcpy(q, quad, sizeof(double) * 2 * static_cast<size_t>(k));
  return ptw::quad_in_rect(q, k, rect[0], rect[1], rect[2], rect[3]);
}
API void pt_test_world_zone_add_against(void* h, double t, int kind, int n, int cam) { static_cast<Zone*>(h)->z.add_against(t, kind, n, cam); }
API double pt_test_world_zone_seen_share(void* h, double t, const double* edge, int has_after, double after, double within) {
  Edge e;
  if (edge) e = edge_of(edge);
  return static_cast<Zone*>(h)->z.seen_share(t, edge ? &e : nullptr, has_after != 0, after, within);
}
// out_i: state, cause, reason, narrow, n_ids, block; out_d: share, probability.  copy != 0: asked on a copy (publish()), the state does not change.
API void pt_test_world_zone_step(void* h, double t, int n, const int64_t* ids, const int* cls, const double* tracks, const double* edge, int reason, int copy,
                                 int nt, const int64_t* tids, const int* tcls, const double* tentative, int* out_i, double* out_d, int64_t* out_ids,
                                 double speed) {
  ptw::SideZone* z = &static_cast<Zone*>(h)->z;
  ptw::SideZone other;
  if (copy) { other = *z; z = &other; }
  const ptw::ZoneAnswer a = z->step(t, tracks_of(n, ids, cls, tracks), edge_of(edge), reason, tracks_of(nt, tids, tcls, tentative), speed);
  out_i[0] = a.state; out_i[1] = a.cause; out_i[2] = a.reason; out_i[3] = a.narrow; out_i[4] = static_cast<int>(a.ids.size()); out_i[5] = a.block;
  out_d[0] = a.share; out_d[1] = a.probability;
  for (size_t i = 0; i < a.ids.size(); i++) out_ids[i] = a.ids[i];
}
// state: flags = {has_released, has_t0, has_nl}; times = {released_t, t0, nl_since, nl_last}
API void pt_test_world_zone_set_state(void* h, int nw, const double* wt, const int* wcam, const uint64_t* wseen, int nl, const int64_t* lid,
                                      const double* lt, int nb, const int64_t* bid, const double* bt, const int* flags, const double* times) {
  ptw::SideZone& z = static_cast<Zone*>(h)->z;
  z.window.clear(); z.latch.v.clear(); z.body.v.clear();
  for (int i = 0; i < nw; i++) z.window.push_back({wt[i], wcam[i], wseen[i]});
  for (int i = 0; i < nl; i++) z.latch.set(lid[i], lt[i]);
  for (int i = 0; i < nb; i++) z.body.set(bid[i], bt[i]);
  z.has_released = flags[0]; z.has_t0 = flags[1]; z.has_nl = flags[2];
  z.released_t = times[0]; z.t0 = times[1]; z.nl_since = times[2]; z.nl_last = times[3];
}
// n3 = {window, latch, body} lengths; the caller's arrays hold at least cap entries each
API void pt_test_world_zone_get_state(void* h, int cap, int* n3, double* wt, int* wcam, uint64_t* wseen, int64_t* lid, double* lt, int64_t* bid, double* bt,
                                      int* flags, double* times) {
  const ptw::SideZone& z = static_cast<Zone*>(h)->z;
  n3[0] = static_cast<int>(z.window.size()); n3[1] = static_cast<int>(z.latch.v.size()); n3[2] = static_cast<int>(z.body.v.size());
  for (int i = 0; i < n3[0] && i < cap; i++) { wt[i] = z.window[static_cast<size_t>(i)].t; wcam[i] = z.window[static_cast<size_t>(i)].cam; wseen[i] = z.window[static_cast<size_t>(i)].seen; }
  for (int i = 0; i < n3[1] && i < cap; i++) { lid[i] = z.latch.v[static_cast<size_t>(i)].first; lt[i] = z.latch.v[static_cast<size_t>(i)].second; }
  for (int i = 0; i < n3[2] && i < cap; i++) { bid[i] = z.body.v[static_cast<size_t>(i)].first; bt[i] = z.body.v[static_cast<size_t>(i)].second; }
  flags[0] = z.has_released; flags[1] = z.has_t0; flags[2] = z.has_nl;
  times[0] = z.released_t; times[1] = z.t0; times[2] = z.nl_since; times[3] = z.nl_last;
}

// the rules' state, flat: n {t cam kind n}.. has_ok ok_since n {id class}.. n {id since}.. has_exp_since exp_since has_expired expired n {id 1}.. n {id s}.. n {id 1}.. has_prev t_prev has_clear clear_t
API int pt_test_world_zone_get_rules_state(void* h, double* out, int cap) {
  const ptw::SideZone& z = static_cast<Zone*>(h)->z;
  std::vector<double> v;
  v.push_back(static_cast<double>(z.against.size()));
  for (const auto& a : z.against) v.insert(v.end(), {a.t, static_cast<double>(a.cam), static_cast<double>(a.kind), static_cast<double>(a.n)});
  v.insert(v.end(), {static_cast<double>(z.has_ok), z.has_ok ? z.ok_since : 0.0});
  v.push_back(static_cast<double>(z.kind.v.size()));
  for (const auto& e : z.kind.v) v.insert(v.end(), {static_cast<double>(e.first), static_cast<double>(e.second)});
  v.push_back(static_cast<double>(z.empty_since.v.size()));
  for (const auto& e : z.empty_since.v) v.insert(v.end(), {static_cast<double>(e.first), e.second});
  v.insert(v.end(), {static_cast<double>(z.has_exp_since), z.has_exp_since ? z.exp_since : 0.0, static_cast<double>(z.has_expired), z.has_expired ? z.expired : 0.0});
  v.push_back(static_cast<double>(z.went.v.size()));
  for (const auto& e : z.went.v) v.insert(v.end(), {static_cast<double>(e.first), static_cast<double>(e.second)});
  v.push_back(static_cast<double>(z.body_s.v.size()));
  for (const auto& e : z.body_s.v) v.insert(v.end(), {static_cast<double>(e.first), e.second});
  v.push_back(static_cast<double>(z.capped.v.size()));
  for (const auto& e : z.capped.v) v.insert(v.end(), {static_cast<double>(e.first), static_cast<double>(e.second)});
  v.insert(v.end(), {static_cast<double>(z.has_prev), z.has_prev ? z.t_prev : 0.0, static_cast<double>(z.has_clear), z.has_clear ? z.clear_t : 0.0});
  if (out && cap >= static_cast<int>(v.size())) std::memcpy(out, v.data(), v.size() * sizeof(double));
  return static_cast<int>(v.size());
}
API void pt_test_world_zone_set_rules_state(void* h, const double* v) {
  ptw::SideZone& z = static_cast<Zone*>(h)->z;
  z.against.clear(); z.kind.v.clear(); z.empty_since.v.clear(); z.went.v.clear();
  z.body_s.v.clear(); z.capped.v.clear();
  int i = 0;
  for (int n = static_cast<int>(v[i++]); n > 0; n--, i += 4)
    z.against.push_back({v[i], static_cast<int>(v[i + 1]), static_cast<int>(v[i + 2]), static_cast<int>(v[i + 3])});
  z.has_ok = v[i++] != 0; z.ok_since = v[i++];
  for (int n = static_cast<int>(v[i++]); n > 0; n--, i += 2) z.kind.set(static_cast<int64_t>(v[i]), static_cast<int>(v[i + 1]));
  for (int n = static_cast<int>(v[i++]); n > 0; n--, i += 2) z.empty_since.set(static_cast<int64_t>(v[i]), v[i + 1]);
  z.has_exp_since = v[i++] != 0; z.exp_since = v[i++];
  z.has_expired = v[i++] != 0; z.expired = v[i++];
  for (int n = static_cast<int>(v[i++]); n > 0; n--, i += 2) z.went.set(static_cast<int64_t>(v[i]), static_cast<int>(v[i + 1]));
  for (int n = static_cast<int>(v[i++]); n > 0; n--, i += 2) z.body_s.set(static_cast<int64_t>(v[i]), v[i + 1]);
  for (int n = static_cast<int>(v[i++]); n > 0; n--, i += 2) z.capped.set(static_cast<int64_t>(v[i]), static_cast<int>(v[i + 1]));
  z.has_prev = v[i++] != 0; z.t_prev = v[i++];
  z.has_clear = v[i++] != 0; z.clear_t = v[i++];
}

API void* pt_test_world_zone_edge_new(int sgn, double half_width, const double* cfg) {
  Filt* h = new Filt{cfg_of(cfg), {}};
  h->f.init(sgn, half_width);
  return h;
}
API void pt_test_world_zone_edge_free(void* h) { delete static_cast<Filt*>(h); }
// kind: PW_EDGE_*; kind < 0: a null EdgeIn.  var may be null.
API void pt_test_world_zone_edge_update(void* h, double t, int kind, int n, const double* xs, const double* ys, const uint8_t* known, const double* var,
                                        double* out) {
  Filt* f = static_cast<Filt*>(h);
  ptw::EdgeIn in;
  in.kind = kind; in.n = n; in.xs = xs; in.ys = ys; in.known = known; in.var = var;
  edge_out(f->f.update(t, kind < 0 ? nullptr : &in, f->cfg), out);
}

// micro-benchmark of one picture of one side: add_view + step on fixed inputs, `rounds` times; returns ns per picture
API double pt_test_world_zone_bench(void* h, int rounds, const double* origin, int nr, const double* az, const double* rng, int nt, const int64_t* ids,
                                    const int* cls, const double* tracks, const double* edge, double* view_ns) {
  Zone* zh = static_cast<Zone*>(h);
  const ptw::Rays r = rays_of(nr, az, rng);
  const std::vector<ptw::ZoneTrack> tk = tracks_of(nt, ids, cls, tracks);
  const Edge e = edge_of(edge);
  using clock = std::chrono::steady_clock;
  double sink = 0, t = 1.0, in_view = 0;
  const auto a = clock::now();
  for (int i = 0; i < rounds; i++, t += 0.025) {
    const auto v0 = clock::now();
    zh->z.add_view(t, origin, r, i & 1);
    in_view += std::chrono::duration<double, std::nano>(clock::now() - v0).count();
    sink += zh->z.step(t, tk, e, 0).share;
  }
  const double total = std::chrono::duration<double, std::nano>(clock::now() - a).count();
  *view_ns = in_view / rounds + (sink < 0 ? 1 : 0);
  return total / rounds;
}
#endif
