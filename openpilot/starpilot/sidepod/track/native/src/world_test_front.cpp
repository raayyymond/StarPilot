// Package 1: leaf entry points for its own tests, test build only.  Exports are pt_test_world_front_* (the release check refuses pt_test_).
#ifdef PODTRACK_TEST_API
#include <algorithm>
#include <new>
#include <cstdint>
#include <vector>
#include "world_front.hpp"

namespace {
using namespace ptw;
#define TEST_API extern "C" __attribute__((visibility("default")))

struct Cfg { WorldCfg w; MeasCfg m; };

// cfg: the constants in world_config.def order (as pw_create takes them), or null = defaults
Cfg read_cfg(const double* cfg) {
  Cfg c;
  if (!cfg) return c;
  int i = 0;
#define W(T, n, d) c.w.n = static_cast<T>(cfg[i++]);
#define M(T, n, d) c.m.n = static_cast<T>(cfg[i++]);
#include "world_config.def"
#undef W
#undef M
  return c;
}

struct Meas {                                          // BoxMeas, laid out for ctypes
  int cls, own, has_az, from_corners;
  double score, origin[2], lens_h, az, lr, s_az, s_lr, s_b, pt_az[5], pt_R[5], pt_th[5];
  int pt_ok[5], pt_cut[5];
};

void put(const BoxMeas& m, Meas& o) {
  o = {m.cls, m.own, m.has_az, m.from_corners, m.score, {m.origin[0], m.origin[1]}, m.lens_h, m.az, m.lr, m.s_az, m.s_lr, m.s_b, {}, {}, {}, {}, {}};
  for (int i = 0; i < 5; i++) {
    o.pt_az[i] = m.pt_az[i]; o.pt_R[i] = m.pt_R[i]; o.pt_th[i] = m.pt_th[i];
    o.pt_ok[i] = m.pt_ok[i]; o.pt_cut[i] = m.pt_cut[i];
  }
}

BoxMeas get(const Meas& o) {
  BoxMeas m;
  m.cls = o.cls; m.own = o.own; m.has_az = o.has_az != 0; m.from_corners = o.from_corners != 0;
  m.score = o.score; m.origin[0] = o.origin[0]; m.origin[1] = o.origin[1]; m.lens_h = o.lens_h;
  m.az = o.az; m.lr = o.lr; m.s_az = o.s_az; m.s_lr = o.s_lr; m.s_b = o.s_b;
  for (int i = 0; i < 5; i++) {
    m.pt_az[i] = o.pt_az[i]; m.pt_R[i] = o.pt_R[i]; m.pt_th[i] = o.pt_th[i];
    m.pt_ok[i] = o.pt_ok[i] != 0; m.pt_cut[i] = o.pt_cut[i] != 0;
  }
  return m;
}

struct Handle { FrontEnd fe; std::vector<BoxMeas> boxes; Rays rays; };
}  // namespace

TEST_API void* pt_test_world_front_new(const pw_camera* cam, const pt_zone_config* zone) {
  Handle* h = new (std::nothrow) Handle();
  if (h) h->fe.init(*cam, *zone);
  return h;
}
TEST_API void pt_test_world_front_free(void* h) { delete static_cast<Handle*>(h); }

// uv: n pairs; ray: n triples; theta: n.  Returns rising_end of the lens; table_n: length of the inverse table.
TEST_API double pt_test_world_front_rays_of(const void* h, int n, const double* uv, double* ray, double* theta, int* ok, int* table_n) {
  const Lens& l = static_cast<const Handle*>(h)->fe.lens;
  for (int i = 0; i < n; i++) ok[i] = l.pixel_to_ray(uv[2 * i], uv[2 * i + 1], ray + 3 * i, theta[i]);
  if (table_n) *table_n = static_cast<int>(l.tab_td.size());
  return l.end;
}

// cell of a pixel: row * cols + column, or -1
TEST_API int pt_test_world_front_mask_cell(double u, double v, int width, int height) {
  int i = 0, j = 0;
  return mask_cell(u, v, width, height, height / 4, width / 4, i, j) ? i * (width / 4) + j : -1;
}

// out: (height / 4) * (width / 4) bytes
TEST_API void pt_test_world_front_mask(const pw_camera* cam, double margin, int handle_growth, uint8_t* out) {
  BodyMask b;
  b.build(*cam, margin, handle_growth != 0);
  std::copy(b.m.begin(), b.m.end(), out);
}

// boxes through the own-car rule, one after the other: cls (n), kxy (n x 10: x of the 5 points, then y), levels (n)
TEST_API void pt_test_world_front_own(void* h, int n, const double* t, const int* cls, const double* kxy, int* levels) {
  OwnCarFilter& f = static_cast<Handle*>(h)->fe.own;
  for (int i = 0; i < n; i++) levels[i] = f.box(t[i], cls[i], kxy + 10 * i, kxy + 10 * i + 5);
}

// the stored handle memory: up to 8 spots of (u, v, first, last); returns their number
TEST_API int pt_test_world_front_spots(const void* h, double* out) {
  const auto& s = static_cast<const Handle*>(h)->fe.own.spots.s;
  int n = 0;
  for (const auto& x : s) { out[4 * n] = x.u; out[4 * n + 1] = x.v; out[4 * n + 2] = x.first; out[4 * n + 3] = x.last; n++; }
  return n;
}

TEST_API int pt_test_world_front_boxes(void* h, double t, const pw_det* dets, int n, const double* cfg, Meas* out) {
  Handle* p = static_cast<Handle*>(h);
  p->fe.boxes(t, dets, n, read_cfg(cfg).m, p->boxes);
  for (size_t i = 0; i < p->boxes.size(); i++) put(p->boxes[i], out[i]);
  return static_cast<int>(p->boxes.size());
}

// boxes() of one picture: how many the own-car filter withheld that reach into the zone of this camera's side
TEST_API int pt_test_world_front_withheld(void* h, double t, const pw_det* dets, int n, const double* cfg, double min_score) {
  Handle* p = static_cast<Handle*>(h);
  int count = -1;
  p->fe.boxes(t, dets, n, read_cfg(cfg).m, p->boxes, min_score, &count);
  return count;
}

TEST_API int pt_test_world_front_measure(const void* h, const pw_det* det, int own, const double* cfg, Meas* out) {
  BoxMeas m;
  if (!measure(static_cast<const Handle*>(h)->fe.lens, *det, own, read_cfg(cfg).m, m)) return 0;
  put(m, *out);
  return 1;
}

TEST_API int pt_test_world_front_corners(const Meas* m, double heading, double L, double W, const double* cfg, Meas* out) {
  BoxMeas r;
  if (!centre_from_corners(get(*m), heading, L, W, read_cfg(cfg).m, r)) return 0;
  put(r, *out);
  return 1;
}

TEST_API double pt_test_world_front_bias_sigma(double R, const double* cfg) { return range_bias_sigma(R, read_cfg(cfg).m); }
TEST_API double pt_test_world_front_bias_keep(double change, int camera_changed, const double* cfg) {
  return bias_keep(change, camera_changed != 0, read_cfg(cfg).m);
}
TEST_API double pt_test_world_front_view_pd(const void* h, double az, double rng, const double* cfg) {
  return view_pd(static_cast<const Handle*>(h)->fe.lens, az, rng, read_cfg(cfg).w);
}

// lines: n_lines, their point counts, then all x and all y in one array each.  Returns the number of rays; writes at most `cap`.
TEST_API int pt_test_world_front_line_rays(void* h, int n_lines, const int* counts, const double* xs, const double* ys, const double* cfg, int cap,
                                           double* az, double* rng) {
  Handle* p = static_cast<Handle*>(h);
  std::vector<pw_line> lines(static_cast<size_t>(std::max(n_lines, 0)));
  size_t at = 0;
  for (int i = 0; i < n_lines; i++) {
    lines[static_cast<size_t>(i)] = {counts[i], xs + at, ys + at};
    at += static_cast<size_t>(std::max(counts[i], 0));
  }
  p->fe.rays(lines.data(), n_lines, read_cfg(cfg).w, p->rays);
  const int n = static_cast<int>(p->rays.az.size());
  for (int i = 0; i < n && i < cap; i++) { az[i] = p->rays.az[static_cast<size_t>(i)]; rng[i] = p->rays.rng[static_cast<size_t>(i)]; }
  return n;
}
#endif
