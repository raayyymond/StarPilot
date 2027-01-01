// Package 6 (world_state.hpp): flat state in / out and one stage at a time, test build only.  Exports are pt_test_world_*.  Owner: W6.
// The order of the flat form is world_state.hpp; tests/world_state.py walks the same order.
#ifdef PODTRACK_TEST_API
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <string>
#include <cstdint>
#include <deque>
#include <utility>
#include <vector>
#include "world_state.hpp"

namespace ptw {
namespace {

// ---------------------------------------------------------------- member counts: a field added to a type fails to compile HERE, so it cannot be
// forgotten in the exchange (visit, dump, tests/world_state.py)
#define N3 a, b, c
#define N7 N3, d, e, f, g
#define N8 N7, h
[[maybe_unused]] void count_members(Track& v, Edge& e_, SideZone& z, EdgeFilter& f_, World& w, ZoneAnswer& za, Held& hd, Pic& p, Work& wk, Box& bx,
                                    BoxMeas& bm, EdgeIn& ei, pw_stats& st, SideZone::View& vw) {
  { [[maybe_unused]] auto& [a0, a1, a2, a3, a4, a5, a6, a7, a8, a9, a10, a11, a12, a13, a14, a15, a16, a17, a18, a19, a20, a21, a22, a23, a24, a25, a26,
                            a27, a28, a29, a30, a31, a32, a33, a34, a35] = v; }
  { [[maybe_unused]] auto& [N8] = e_; }
  { [[maybe_unused]] auto& [N8, i, j, k, l, m, n, o, q, r_, s_, t_, u_, v_, w_, x_, y_, z_, za0, za1, za2, za3, za4, za5, za6] = z; }
  { [[maybe_unused]] auto& [N3, d, e, f] = f_; }
  { [[maybe_unused]] auto& [N3, d, e] = f_.last; }
  { [[maybe_unused]] auto& [a0, a1, a2, a3, a4, a5, a6, a7, a8, a9, a10, a11, a12, a13, a14, a15, a16, a17, a18, a19, a20, a21, a22, a23, a24, a25,
                            a26, a27, a28] = w; }
  { [[maybe_unused]] auto& [N8] = za; }
  { [[maybe_unused]] auto& [N8] = hd; }
  { [[maybe_unused]] auto& [N8, i, j, k, l, m, n, o] = p; }
  { [[maybe_unused]] auto& [N8] = wk; }
  { [[maybe_unused]] auto& [N8, i, j, k, l, m, n, o, q] = bx; }
  { [[maybe_unused]] auto& [N8, i, j, k, l, m, n, o, q, r] = bm; }
  { [[maybe_unused]] auto& [N7] = ei; }
  { [[maybe_unused]] auto& [N8, i, j, k] = st; }
  { [[maybe_unused]] auto& [N3] = vw; }
}
#undef N3
#undef N7
#undef N8

// ---------------------------------------------------------------- writer / reader
struct Writer {
  std::vector<double> out;
  void operator()(double v) { out.push_back(v); }
  void operator()(int v) { out.push_back(v); }
  void operator()(int64_t v) { out.push_back(static_cast<double>(v)); }
  void operator()(bool v) { out.push_back(v ? 1.0 : 0.0); }
  void operator()(uint8_t v) { out.push_back(v); }
  void opt(bool has, double v) { out.push_back(has ? v : NaN); }
  template <class V> void map(IdMap<V>& m) {
    (*this)(static_cast<int64_t>(m.v.size()));
    for (auto& e : m.v) { (*this)(e.first); (*this)(e.second); }
  }
  void views(std::deque<SideZone::View>& w) {
    (*this)(static_cast<int64_t>(w.size()));
    for (auto& v : w) { (*this)(v.t); (*this)(v.cam); (*this)(static_cast<int64_t>(v.seen)); }
  }
  void against(std::deque<SideZone::Against>& w) {
    (*this)(static_cast<int64_t>(w.size()));
    for (auto& v : w) { (*this)(v.t); (*this)(v.cam); (*this)(v.kind); (*this)(v.n); }
  }
  void tracks(std::vector<Track>& t) {
    (*this)(static_cast<int64_t>(t.size()));
    for (auto& k : t) visit(*this, k);
  }
  void held(std::vector<std::pair<int64_t, Held>>& h) {
    (*this)(static_cast<int64_t>(h.size()));
    for (auto& [id, x] : h) {
      (*this)(id); (*this)(x.cls); (*this)(x.pos[0]); (*this)(x.pos[1]); (*this)(x.h); (*this)(x.L); (*this)(x.W);
      for (auto& r : x.cov) for (double v : r) (*this)(v);
      (*this)(x.l); (*this)(x.car);
    }
  }
  void ids(std::vector<int64_t>& v) {
    (*this)(static_cast<int64_t>(v.size()));
    for (int64_t i : v) (*this)(i);
  }
};

struct Reader {
  const double* p; size_t n, i = 0; bool ok = true;
  double next() {
    if (i >= n) { ok = false; return 0; }
    return p[i++];
  }
  int64_t integer() {
    double v = next();
    if (!(v >= -9.0e15 && v <= 9.0e15) || v != std::floor(v)) { ok = false; return 0; }
    return static_cast<int64_t>(v);
  }
  size_t count() {                                      // never more than what is left
    int64_t c = integer();
    if (c < 0 || static_cast<size_t>(c) > n - i) { ok = false; return 0; }
    return static_cast<size_t>(c);
  }
  void operator()(double& v) { v = next(); }
  void operator()(int& v) { v = static_cast<int>(integer()); }
  void operator()(int64_t& v) { v = integer(); }
  void operator()(bool& v) { v = integer() != 0; }
  void operator()(uint8_t& v) { v = static_cast<uint8_t>(integer()); }
  void opt(bool& has, double& v) {
    double x = next();
    has = !std::isnan(x);
    v = has ? x : 0.0;
  }
  template <class V> void map(IdMap<V>& m) {
    size_t c = count();
    m.v.clear();
    for (size_t k = 0; k < c && ok; k++) {
      std::pair<int64_t, V> e{};
      (*this)(e.first); (*this)(e.second);
      if (!m.v.empty() && m.v.back().first >= e.first) ok = false;
      m.v.push_back(e);
    }
  }
  void views(std::deque<SideZone::View>& w) {
    size_t c = count();
    w.clear();
    for (size_t k = 0; k < c && ok; k++) {
      SideZone::View v{};
      (*this)(v.t); (*this)(v.cam);
      v.seen = static_cast<uint64_t>(integer());
      w.push_back(v);
    }
  }
  void against(std::deque<SideZone::Against>& w) {
    size_t c = count();
    w.clear();
    for (size_t k = 0; k < c && ok; k++) {
      SideZone::Against v{};
      (*this)(v.t); (*this)(v.cam); (*this)(v.kind); (*this)(v.n);
      w.push_back(v);
    }
  }
  void tracks(std::vector<Track>& t) {
    size_t c = count();
    t.clear();
    for (size_t k = 0; k < c && ok; k++) {
      t.emplace_back();
      visit(*this, t.back());
    }
  }
  void held(std::vector<std::pair<int64_t, Held>>& h) {
    size_t c = count();
    h.clear();
    for (size_t k = 0; k < c && ok; k++) {
      std::pair<int64_t, Held> e{};
      Held& x = e.second;
      (*this)(e.first); (*this)(x.cls); (*this)(x.pos[0]); (*this)(x.pos[1]); (*this)(x.h); (*this)(x.L); (*this)(x.W);
      for (auto& r : x.cov) for (double& v : r) (*this)(v);
      (*this)(x.l); (*this)(x.car);
      h.push_back(e);
    }
  }
  void ids(std::vector<int64_t>& v) {
    size_t c = count();
    v.assign(c, 0);
    for (auto& x : v) (*this)(x);
  }
};

template <class A> void visit_box(A& a, Box& b) {
  a(b.i); a(b.cls); a(b.own); a(b.score); a(b.az); a(b.lr); a(b.R); a(b.sa); a(b.sr); a(b.sb); a(b.centre_ok);
  for (double& x : b.paz) a(x);
  for (double& x : b.pR) a(x);
  for (bool& x : b.pok) a(x);
  for (bool& x : b.pcut) a(x);
}
template <class A> void visit_meas(A& a, BoxMeas& m) {
  a(m.cls); a(m.score); a(m.own); a(m.origin[0]); a(m.origin[1]); a(m.lens_h); a(m.has_az); a(m.from_corners);
  a(m.az); a(m.lr); a(m.s_az); a(m.s_lr); a(m.s_b);
  for (double& x : m.pt_az) a(x);
  for (double& x : m.pt_R) a(x);
  for (double& x : m.pt_th) a(x);
  for (bool& x : m.pt_ok) a(x);
  for (bool& x : m.pt_cut) a(x);
}

// ---------------------------------------------------------------- a second, independent listing by NAME: catches two fields swapped in the order above
struct Dump {
  std::string s;
  void f(const std::string& path, double v) {
    char buf[64];
    std::snprintf(buf, sizeof buf, "%.17g", v);
    s += path; s += ' '; s += buf; s += '\n';
  }
  template <class T> void arr(const std::string& path, const T* v, int n) { for (int i = 0; i < n; i++) f(path + "[" + std::to_string(i) + "]", static_cast<double>(v[i])); }
  template <class V> void map(const std::string& path, const IdMap<V>& m) { for (auto& e : m.v) f(path + "{" + std::to_string(e.first) + "}", static_cast<double>(e.second)); }
  void edge(const std::string& p, const Edge& e) {
    f(p + ".valid", e.valid); f(p + ".dist", e.dist); f(p + ".sigma", e.sigma); f(p + ".x_from", e.x_from); f(p + ".x_to", e.x_to);
    f(p + ".age", e.age); f(p + ".line_id", e.line_id); f(p + ".slot", e.slot);
  }
};

void dump_world(Dump& d, const World& w) {
  d.f("next_id", static_cast<double>(w.next_id));
  if (w.has_t) d.f("t", w.t);
  d.arr("pose", w.pose, 3); d.f("speed", w.speed);
  if (w.has_still) d.f("still_since", w.still_since);
  if (w.has_ahead) d.f("ahead", w.ahead);
  if (w.has_back) d.f("back", w.back);
  for (const Track& k : w.tracks) {
    std::string p = "tracks{" + std::to_string(k.id) + "}";
#define F(n) d.f(p + "." #n, static_cast<double>(k.n))
    F(id); F(cls); F(t0); F(t_seen); F(t_clear); F(t_body); F(mis_since); F(mis_seen); F(stand); F(conf); F(in_view); F(occluded); F(p_stand); F(az_last); F(cam); F(l); F(rate);
    F(n_opp); F(score_mean); F(hits); F(h); F(L); F(vL); F(W); F(vW); F(n_shape);
#undef F
    d.arr(p + ".cls_w", k.cls_w, 5); d.arr(p + ".xS", k.xS, 3); d.arr(p + ".PS", &k.PS[0][0], 9); d.arr(p + ".xM", k.xM, 5);
    d.arr(p + ".PM", &k.PM[0][0], 25); d.arr(p + ".last_cam_t", k.last_cam_t, 4); d.arr(p + ".hist", k.hist, NB);
    d.map(p + ".ov", k.ov); d.map(p + ".twin", k.twin); d.map(p + ".distinct", k.distinct);
  }
  for (int s = 0; s < 2; s++) {
    std::string p = "side" + std::to_string(s);
    const SideZone& z = w.zones[s];
    int i = 0;
    for (auto& v : z.window) {
      std::string q = p + ".window[" + std::to_string(i++) + "]";
      d.f(q + ".t", v.t); d.f(q + ".cam", v.cam); d.f(q + ".seen", static_cast<double>(v.seen));
    }
    d.map(p + ".latch", z.latch); d.map(p + ".body", z.body); d.map(p + ".mis", z.mis);
    if (z.has_released) d.f(p + ".released_t", z.released_t);
    if (z.has_t0) d.f(p + ".t0", z.t0);
    if (z.has_nl) { d.f(p + ".nl_since", z.nl_since); d.f(p + ".nl_last", z.nl_last); }
    int na = 0;
    for (auto& v : z.against) {
      std::string q = p + ".against[" + std::to_string(na++) + "]";
      d.f(q + ".t", v.t); d.f(q + ".cam", v.cam); d.f(q + ".kind", v.kind); d.f(q + ".n", v.n);
    }
    if (z.has_ok) d.f(p + ".ok_since", z.ok_since);
    d.map(p + ".kind", z.kind); d.map(p + ".empty_since", z.empty_since); d.map(p + ".went", z.went);
    if (z.has_exp_since) d.f(p + ".exp_since", z.exp_since);
    if (z.has_expired) d.f(p + ".expired", z.expired);
    const EdgeFilter& e = w.edge_filters[s];
    if (e.has_since) d.f(p + ".filter.since", e.since);
    if (e.has_last) {
      d.f(p + ".filter.last.t", e.last.t); d.f(p + ".filter.last.dist", e.last.dist); d.f(p + ".filter.last.sigma", e.last.sigma);
      d.f(p + ".filter.last.x0", e.last.x0); d.f(p + ".filter.last.x1", e.last.x1);
    }
    d.edge(p + ".edge", w.edges[s]);
    if (w.has_map[s]) { d.f(p + ".map_t", w.map_t[s]); d.edge(p + ".map_edge", w.map_edge[s]); }
    d.f(p + ".reason", w.reason[s]);
    if (w.has_answer[s]) {
      const ZoneAnswer& a = w.answers[s];
      d.f(p + ".answer.state", a.state); d.f(p + ".answer.cause", a.cause); d.f(p + ".answer.reason", a.reason); d.f(p + ".answer.narrow", a.narrow);
      d.f(p + ".answer.share", a.share); d.f(p + ".answer.probability", a.probability);
      d.f(p + ".answer.block", a.block);
      for (size_t i2 = 0; i2 < a.ids.size(); i2++) d.f(p + ".answer.ids[" + std::to_string(i2) + "]", static_cast<double>(a.ids[i2]));
    }
  }
  for (auto& [id, x] : w.held) {
    std::string p = "held{" + std::to_string(id) + "}";
    d.f(p + ".cls", x.cls); d.arr(p + ".pos", x.pos, 2); d.f(p + ".h", x.h); d.f(p + ".L", x.L); d.f(p + ".W", x.W); d.arr(p + ".cov", &x.cov[0][0], 4);
    d.f(p + ".l", x.l); d.f(p + ".car", x.car);
  }
#define C_(n) d.f("stats." #n, static_cast<double>(w.stats.n))
  C_(restart); C_(refused_time); C_(refused_future); C_(refused_ahead); C_(refused_late); C_(reattached); C_(start_inside_ego); C_(duplicate_start);
  C_(non_finite_dropped); C_(capacity); C_(bad_input);
#undef C_
}

double world_flat_view(int cam, double az, double rng) {       // tests/world_util.py view_fn; cam = side * 2 + view
  double yaw = (cam % 2 == 0 ? 45.0 : 135.0) * (cam / 2 == 0 ? 1.0 : -1.0) * PI / 180.0;
  return std::fabs(wrap(az - yaw)) < 60.0 * PI / 180.0 && rng < 30.0 ? 0.75 : 0.0;
}
double world_no_view(int, double, double) { return 0.0; }

struct Harness {
  World w;
  Pic pic;
  Work work;
  std::unique_ptr<Lens> lens[4];
  std::vector<double> ex[2], ey[2], ev[2];
  std::vector<uint8_t> ek[2];
};

int give(const std::vector<double>& v, double* out, int cap) {
  if (out && cap >= static_cast<int>(v.size())) std::memcpy(out, v.data(), v.size() * sizeof(double));
  return static_cast<int>(v.size());
}

}  // namespace
}  // namespace ptw

#define EXPORT extern "C" __attribute__((visibility("default")))
using ptw::Harness;

// cfg: pw_config_count() values in world_config.def order, or NULL = defaults
EXPORT void* pt_test_world_state_new(const pt_zone_config* zone, int sides, const double* cfg, int n_cfg) {
  if (!zone) return nullptr;
  ptw::WorldCfg wc;
  ptw::MeasCfg mc;
  if (cfg) {
    int i = 0;
#define W(T, n, d) if (i < n_cfg) wc.n = static_cast<T>(cfg[i]); i++;
#define M(T, n, d) if (i < n_cfg) mc.n = static_cast<T>(cfg[i]); i++;
#include "world_config.def"
#undef W
#undef M
    if (i != n_cfg) return nullptr;
  }
  auto* h = new Harness;
  h->w.cfg = wc; h->w.mc = mc; h->w.zone = *zone; h->w.sides = sides;
  h->w.init(*zone, sides, wc, mc);                     // package 5
  return h;
}
EXPORT void pt_test_world_state_free(void* h) { delete static_cast<Harness*>(h); }

// the safety rules, pw_rules_count() values in world_rules.def order, NaN = None (also the two the C interface refuses: they are ignored here).
// Set before any state: the zones start afresh
EXPORT int pt_test_world_state_rules(void* hv, const double* v, int n) {
  auto* h = static_cast<Harness*>(hv);
  if (n != pw_rules_count()) return -1;
  int i = 0;
#define R(T, f, d) h->w.rules.f = static_cast<T>(v[i++]);
#define O(f, d) h->w.rules.f = v[i++];
#include "world_rules.def"
#undef R
#undef O
  return 0;
}

// 0 ok, -1 wrong length or a bad value (the state is then unchanged)
EXPORT int pt_test_world_state_set(void* hv, const double* v, int n) {
  auto* h = static_cast<Harness*>(hv);
  ptw::World tmp = h->w;
  ptw::Reader r{v, static_cast<size_t>(n)};
  ptw::visit(r, tmp);
  if (!r.ok || r.i != r.n) return -1;
  tmp.failed = false;
  h->w = std::move(tmp);
  for (int s = 0; s < 2; s++) { h->w.zones[s].c = &h->w.cfg; h->w.zones[s].rules = &h->w.rules; }   // the copy must not point into the old object
  return 0;
}
// -> number of doubles; written only when cap is large enough
EXPORT int pt_test_world_state_get(void* hv, double* out, int cap) {
  ptw::Writer wr;
  ptw::visit(wr, static_cast<Harness*>(hv)->w);
  return ptw::give(wr.out, out, cap);
}
EXPORT int pt_test_world_state_dump(void* hv, char* out, int cap) {
  ptw::Dump d;
  ptw::dump_world(d, static_cast<Harness*>(hv)->w);
  int n = static_cast<int>(d.s.size());
  if (out && cap > n) std::memcpy(out, d.s.c_str(), d.s.size() + 1);
  return n;
}

EXPORT int pt_test_world_state_lens(void* hv, int cam, const pw_lens* l, const double R[9], const double p[3]) {
  auto* h = static_cast<Harness*>(hv);
  if (cam < 0 || cam > 3 || !l) return -1;
  h->lens[cam] = std::make_unique<ptw::Lens>();
  h->lens[cam]->init(*l, R, p);
  return 0;
}

// the picture the next stages work on (after the front end); also clears the Work
EXPORT int pt_test_world_state_pic(void* hv, const double* v, int n) {
  auto* h = static_cast<Harness*>(hv);
  ptw::Reader r{v, static_cast<size_t>(n)};
  ptw::Pic p;
  r(p.t);
  r.opt(p.has_now, p.now);
  r(p.cam.side); r(p.cam.view); r(p.origin[0]); r(p.origin[1]);
  for (double& x : p.pose) r(x);
  r(p.speed);
  size_t nb = r.count();
  for (size_t i = 0; i < nb && r.ok; i++) { p.boxes.emplace_back(); ptw::visit_meas(r, p.boxes.back()); }
  size_t nr = r.count();
  p.rays.az.assign(nr, 0); p.rays.rng.assign(nr, 0);
  for (double& x : p.rays.az) r(x);
  for (double& x : p.rays.rng) r(x);
  int view = 0;
  r(view);                                             // 0 no view function, 1 the flat one of world_util, 2 the lens of the camera
  r(p.placer);
  for (int s = 0; s < 2; s++) {
    ptw::EdgeIn& e = p.edge[s];
    r(e.kind);
    if (e.kind == PW_EDGE_NEAR) {
      r(e.near.valid); r(e.near.dist); r(e.near.sigma); r(e.near.x_from); r(e.near.x_to); r(e.near.age); r(e.near.line_id); r(e.near.slot);
    } else if (e.kind == PW_EDGE_SLOT) {
      size_t m = r.count();
      h->ex[s].assign(m, 0); h->ey[s].assign(m, 0); h->ev[s].assign(m, 0); h->ek[s].assign(m, 0);
      for (double& x : h->ex[s]) r(x);
      for (double& x : h->ey[s]) r(x);
      for (double& x : h->ev[s]) r(x);
      for (uint8_t& x : h->ek[s]) r(x);
      e.n = static_cast<int>(m); e.xs = h->ex[s].data(); e.ys = h->ey[s].data(); e.var = h->ev[s].data(); e.known = h->ek[s].data();
    }
  }
  r(p.reason[0]); r(p.reason[1]);
  r(p.withheld[0]); r(p.withheld[1]);
  if (!r.ok || r.i != r.n) return -1;
  int cam = p.cam.side * 2 + p.cam.view;
  if (cam < 0 || cam > 3) return -1;
  if (view == 2) {
    if (!h->lens[cam]) return -1;
    p.lens = h->lens[cam].get();
  } else {
    p.flat_view = view == 1 ? ptw::world_flat_view : ptw::world_no_view;
  }
  h->pic = std::move(p);
  h->work = ptw::Work{};
  return 0;
}

EXPORT int pt_test_world_state_set_work(void* hv, const double* v, int n) {
  auto* h = static_cast<Harness*>(hv);
  ptw::Reader r{v, static_cast<size_t>(n)};
  ptw::Work w;
  auto box = [&](ptw::Box& b) {
    ptw::visit_box(r, b);
    if (b.i < 0 || static_cast<size_t>(b.i) >= h->pic.boxes.size()) r.ok = false;
    else b.m = &h->pic.boxes[static_cast<size_t>(b.i)];
  };
  r(w.O[0]); r(w.O[1]); r(w.psi); r(w.lag);
  size_t nb = r.count();
  for (size_t i = 0; i < nb && r.ok; i++) { w.boxes.emplace_back(); box(w.boxes.back()); }
  size_t np = r.count();
  for (size_t i = 0; i < np && r.ok; i++) { w.pairs.emplace_back(); r(w.pairs.back().id); box(w.pairs.back().b); }
  r.ids(w.used_t); r.ids(w.body);
  size_t nu = r.count();
  w.used_b.assign(nu, 0);
  for (uint8_t& x : w.used_b) r(x);
  if (!r.ok || r.i != r.n) return -1;
  h->work = std::move(w);
  return 0;
}
EXPORT int pt_test_world_state_get_work(void* hv, double* out, int cap) {
  auto* h = static_cast<Harness*>(hv);
  ptw::Writer wr;
  ptw::Work& w = h->work;
  wr(w.O[0]); wr(w.O[1]); wr(w.psi); wr(w.lag);
  wr(static_cast<int64_t>(w.boxes.size()));
  for (auto& b : w.boxes) ptw::visit_box(wr, b);
  wr(static_cast<int64_t>(w.pairs.size()));
  for (auto& p : w.pairs) { wr(p.id); ptw::visit_box(wr, p.b); }
  wr.ids(w.used_t); wr.ids(w.body);
  wr(static_cast<int64_t>(w.used_b.size()));
  for (uint8_t x : w.used_b) wr(x);
  return ptw::give(wr.out, out, cap);
}

// ONE stage on the state, picture and work held.  The numbers are tests/world_state.py STAGES.  -> 0 / 1 (what the stage returns), -1 unknown stage,
// 2 the stage set World::failed (the reference raises there)
static int run_stage(void* hv, int stage, double arg) {
  auto* h = static_cast<Harness*>(hv);
  ptw::World& w = h->w;
  const ptw::Pic& p = h->pic;
  ptw::Work& k = h->work;
  switch (stage) {
    case 0: return w.time_guard(p.t, p.has_now, p.now);
    case 1: w.begin(p, k); return 0;
    case 2: w.stage_boxes(p, k); return 0;
    case 3: w.stage_slow(p, k); return 0;
    case 4: w.stage_pair(p, k); return 0;
    case 5: w.stage_reattach(p, k); return 0;
    case 6: w.stage_update(p, k); return 0;
    case 7: w.stage_body(p, k); return 0;
    case 8: w.stage_twins(k); return 0;
    case 9: w.stage_distinct(k); return 0;
    case 10: w.stage_miss(p, k); return 0;
    case 11: w.stage_births(p, k); return 0;
    case 12: w.stage_exclude(); return 0;
    case 13: w.stage_guard(); return 0;
    case 14: w.stage_prune(); return 0;
    case 15: w.stage_forget_dead(); return 0;
    case 16: w.stage_zones(p, k); return 0;
    case 17: return w.frame(p);
    case 18: w.reset(); return 0;
    case 19: w.restart(arg); return 0;
    case 20: w.set_calibration(static_cast<int>(arg)); return 0;
    case 21: w.remove_camera(static_cast<int>(arg)); return 0;
    default: return -1;
  }
}
EXPORT int pt_test_world_state_stage(void* hv, int stage, double arg) {
  auto* h = static_cast<Harness*>(hv);
  h->w.failed = false;
  int r = run_stage(hv, stage, arg);
  return r >= 0 && h->w.failed ? 2 : r;
}

// PARTS: the leaf code of one package (W2, W3) run on the state, picture and work held, without the tracker code around it (W4 / W5), so that
// state load -> real C++ -> state compare works before those exist.  tests/test_world_native_stages.py does the same calls on the reference.
//   0 predict (W2): every track by arg[0] seconds
//   1 motion (W2): for every pair of the Work: innovation and update of both guesses, then shape_update without a row heading
//   2 zones (W3): arg = n, then per track id cls x y h L W cov9 age p_exist t_body both (car frame).  Per side: edge filter, add_view, step
// -> 0, 1 where the reference would raise, -1 bad arguments
EXPORT int pt_test_world_state_part(void* hv, int part, const double* arg, int n) {
  auto* h = static_cast<Harness*>(hv);
  ptw::World& w = h->w;
  const ptw::Pic& p = h->pic;
  ptw::Work& k = h->work;
  if (part == 0) {
    if (n != 1) return -1;
    for (ptw::Track& t : w.tracks) ptw::predict(t, arg[0], w.cfg);
    return 0;
  }
  if (part == 1) {
    for (ptw::Pair& pr : k.pairs) {
      ptw::Track* t = nullptr;
      for (ptw::Track& c : w.tracks)
        if (c.id == pr.id) t = &c;
      if (!t) return -1;
      const ptw::Box& b = pr.b;
      const auto iS = ptw::innovation<3>(t->xS, t->PS, b.az, b.lr, b.sa, b.sr, k.O, 0.0);
      const auto iM = ptw::innovation<5>(t->xM, t->PM, b.az, b.lr, b.sa, b.sr, k.O, k.lag);
      if (!ptw::update<3>(t->xS, t->PS, iS, w.cfg.gate) || !ptw::update<5>(t->xM, t->PM, iM, w.cfg.gate)) return 1;
      if (!ptw::shape_update(*t, b, k.O, k.psi, w.cfg, nullptr)) return 1;
    }
    return 0;
  }
  if (part == 2) {
    ptw::Reader r{arg, static_cast<size_t>(n)};
    std::vector<ptw::ZoneTrack> tracks(r.count());
    for (ptw::ZoneTrack& z : tracks) {
      r(z.id); r(z.cls); r(z.x); r(z.y); r(z.h); r(z.L); r(z.W);
      for (auto& row : z.cov)
        for (double& x : row) r(x);
      r(z.age); r(z.p_exist); r(z.t_body); r(z.both);
    }
    if (!r.ok || r.i != r.n || !w.has_t) return -1;
    for (int s = 0; s < 2; s++) {
      if (!(w.sides >> s & 1)) continue;
      // World::init (W5) may still be a stub: the constants of the zone and the filter are taken from fresh ones, the STATE stays as loaded
      ptw::SideZone fresh;
      fresh.init(s ? -1 : 1, w.zone, w.cfg, w.rules);
      ptw::SideZone& z = w.zones[s];
      z.sgn = fresh.sgn; z.c = &w.cfg; z.rules = &w.rules; z.zone = fresh.zone;
      std::memcpy(z.cells, fresh.cells, sizeof z.cells);
      w.edge_filters[s].sgn = s ? -1 : 1;
      w.edge_filters[s].half_width = w.zone.ego_half_width;
      const ptw::EdgeIn& e = p.edge[s];
      w.edges[s] = e.kind == PW_EDGE_NEAR ? e.near : w.edge_filters[s].update(w.t, e.kind == PW_EDGE_SLOT ? &e : nullptr, w.cfg);
      z.add_view(w.t, p.origin, p.rays, p.cam.bit());
      w.answers[s] = z.step(w.t, tracks, w.edges[s], p.reason[s]);
      w.has_answer[s] = true;
    }
    return 0;
  }
  return -1;
}
// the shared helpers of world_life.cpp for track `id`: -> 0 / 1 = near_zone, -1 no such track.  out: the ZoneTrack for (our pose, age, ahead):
// id cls x y h L W cov9 age p_exist t_body both
EXPORT int pt_test_world_state_near(void* hv, int64_t id, double age, double ahead, double out[20]) {
  auto* h = static_cast<Harness*>(hv);
  const ptw::Track* k = h->w.find(id);
  if (!k) return -1;
  const ptw::ZoneTrack z = h->w.zone_track(*k, h->w.pose, age, ahead);
  ptw::Writer wr;
  wr(z.id); wr(z.cls); wr(z.x); wr(z.y); wr(z.h); wr(z.L); wr(z.W);
  for (auto& row : z.cov)
    for (double x : row) wr(x);
  wr(z.age); wr(z.p_exist); wr(z.t_body); wr(z.both);
  std::memcpy(out, wr.out.data(), 20 * sizeof(double));
  return h->w.near_zone(*k);
}
// World::row (world_step.cpp) for track `id`: -> 1 and *heading, 0 none, -1 no such track
EXPORT int pt_test_world_state_row(void* hv, int64_t id, double* heading) {
  auto* h = static_cast<Harness*>(hv);
  const ptw::Track* k = h->w.find(id);
  if (!k) return -1;
  return h->w.row(*k, *heading);
}
EXPORT void pt_test_world_state_set_zone(void* hv, const pt_zone_config* zone) { static_cast<Harness*>(hv)->w.set_zone(*zone); }

// publish() of the state held, flat: t t_ref n {id cls coasting x y heading length width speed p_exist cov9 vcov4 seen_mask} 2x{has state cause reason
// narrow share probability n_ids ids..}.  reason NULL = that of the newest picture
EXPORT int pt_test_world_state_publish(void* hv, double t_ref, const double pose[3], const int* reason, double* out, int cap) {
  auto* h = static_cast<Harness*>(hv);
  auto o = std::make_unique<pw_out>();
  std::memset(o.get(), 0, sizeof(pw_out));
  h->w.publish(t_ref, pose, reason, *o);
  ptw::Writer wr;
  wr(o->t); wr(o->t_ref); wr(o->n);
  for (int i = 0; i < o->n && i < PW_MAX_OUT; i++) {
    const pw_track_out& t = o->tracks[i];
    wr(t.id); wr(t.cls); wr(t.coasting); wr(t.x); wr(t.y); wr(t.heading); wr(t.length); wr(t.width); wr(t.speed); wr(t.p_exist);
    for (double v : t.cov) wr(v);
    for (double v : t.vcov) wr(v);
    wr(t.seen_mask);
  }
  for (const pw_zone_out& z : o->zone) {
    wr(z.has); wr(z.state); wr(z.cause); wr(z.reason); wr(z.narrow); wr(z.share); wr(z.probability); wr(z.block); wr(z.n_ids);
    for (int i = 0; i < z.n_ids && i < PW_MAX_OUT; i++) wr(z.ids[i]);
  }
  return ptw::give(wr.out, out, cap);
}
#endif
