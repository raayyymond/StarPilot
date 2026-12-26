// Package 1 (world_front.hpp): own-car outline filter (ownmask.py version 2), box measurement (track/measure.py), what a camera sees
// (track/world/views.py) and the front end of one camera (track/world/adapter.py).  Ported rule for rule; comparisons keep the reference's
// direction so that NaN gives Python's answer.
#include "world_front.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

#include "internal.hpp"   // pt::zone_bsz

namespace ptw {
namespace {

// Python's builtin max(a, b) / min(a, b): the FIRST argument stays when the comparison is false (NaN included).
inline double py_max(double a, double b) { return b > a ? b : a; }
inline double py_min(double a, double b) { return b < a ? b : a; }

constexpr int SCALE = 4;                  // sensor pixels per mask pixel
constexpr int CENTRE = 4;
constexpr int CORNERS_OWN = 3;
constexpr double ROAD_MIN_DOWN = 0.012;
constexpr double CENTRE_TRUST_RAD = 1.15;
constexpr double HANDLE_STILL_S = 1.0, HANDLE_STILL_PX = 8.0, HANDLE_GAP_S = 1.0;
constexpr size_t HANDLE_SPOTS = 8;
constexpr double LINE_MARGIN_PX = 12.0;
constexpr double FOOT_REAR = 0.37, FOOT_FRONT = 0.13, FOOT_SIDE = 0.67;    // ownmask.Footprint margins
constexpr int TABLE_N = 8000;

// ---------------------------------------------------------------------------------------------- lens
double theta_d(const double* k, double t) {
  const double t2 = t * t;
  return t * (1.0 + t2 * (k[0] + t2 * (k[1] + t2 * (k[2] + t2 * k[3]))));
}

double slope_d(const double* k, double t) {
  const double t2 = t * t;
  return 1.0 + t2 * (3 * k[0] + t2 * (5 * k[1] + t2 * (7 * k[2] + t2 * 9 * k[3])));
}

double poly_at(const double* c, int deg, double z) {
  double v = c[deg];
  for (int i = deg - 1; i >= 0; i--) v = v * z + c[i];
  return v;
}

// the real roots (sign changes) of c[0] + c[1] z + ... + c[deg] z^deg in (0, hi], ascending: between two roots of the derivative the
// polynomial is monotone, so each such piece holds at most one
int roots_in(const double* c, int deg, double hi, double* out) {
  while (deg > 0 && c[deg] == 0.0) deg--;
  if (deg == 0) return 0;
  double d[4], cut[6];
  for (int i = 1; i <= deg; i++) d[i - 1] = i * c[i];
  const int nc = roots_in(d, deg - 1, hi, cut + 1);
  cut[0] = 0.0;
  cut[nc + 1] = hi;
  int n = 0;
  for (int s = 0; s <= nc; s++) {
    double a = cut[s], b = cut[s + 1];
    const bool neg = poly_at(c, deg, a) < 0.0;
    if (neg == (poly_at(c, deg, b) < 0.0)) continue;
    for (int it = 0; it < 200; it++) {
      const double m = 0.5 * (a + b);
      if (!(m > a && m < b)) break;
      if ((poly_at(c, deg, m) < 0.0) == neg) a = m; else b = m;
    }
    out[n++] = b;
  }
  return n;
}

// podcal.lens.rising_end: the first theta > 0 at which the slope of theta_d is zero, at most pi
double rising_end(const double* k) {
  const double c[5] = {1.0, 3 * k[0], 5 * k[1], 7 * k[2], 9 * k[3]};     // the slope as a polynomial in theta^2
  double r[4];
  return roots_in(c, 4, PI * PI, r) > 0 ? std::min(PI, std::sqrt(r[0])) : PI;
}

// CameraModel.theta_from_distorted: Newton on the rising branch, bisection where that fails; NaN beyond the branch
double theta_from_distorted(const double* k, double end, double td) {
  double theta = td, step = INF;
  for (int i = 0; i < 50; i++) {
    const double slope = slope_d(k, theta);
    if (!(slope > 1e-6)) break;
    step = (theta_d(k, theta) - td) / slope;
    theta -= step;
    if (std::fabs(step) < 1e-14) break;
  }
  if (std::fabs(step) < 1e-9 && 0.0 <= theta && theta <= end) return theta;
  if (!(td <= theta_d(k, end))) return NaN;
  double lo = 0.0, hi = end;
  for (int i = 0; i < 60; i++) {
    const double mid = 0.5 * (lo + hi);
    if (theta_d(k, mid) < td) lo = mid; else hi = mid;
  }
  return 0.5 * (lo + hi);
}

// np.interp(r, td, th) that starts the search at the place of the previous point (`j`): the same value, without a search over the table
double table_theta(const std::vector<double>& td, const std::vector<double>& th, double r, size_t& j) {
  const size_t n = td.size();
  if (std::isnan(r)) return r;
  if (r > td[n - 1]) return th[n - 1];
  if (r < td[0]) return th[0];
  size_t lo, hi, step = 1;                          // bracket with td[lo] <= r < td[hi] (or hi == n)
  if (td[j] <= r) {
    lo = j;
    hi = j + 1;
    while (hi < n && td[hi] <= r) { lo = hi; step *= 2; hi = lo + step; }
    if (hi > n) hi = n;
  } else {
    hi = j;
    lo = j - 1;                                     // j > 0 here: td[0] <= r
    while (lo > 0 && td[lo] > r) { hi = lo; step *= 2; lo = lo > step ? lo - step : 0; }
  }
  while (hi - lo > 1) {
    const size_t mid = (lo + hi) / 2;
    if (td[mid] <= r) lo = mid; else hi = mid;
  }
  j = lo;
  if (lo >= n - 1) return th[n - 1];
  if (r == td[lo]) return th[lo];
  return (th[lo + 1] - th[lo]) / (td[lo + 1] - td[lo]) * (r - td[lo]) + th[lo];
}

// ---------------------------------------------------------------------------------------------- body mask
// the cells i in [0, n) whose centre (i + .5) * SCALE - .5 can lie in [a, b]; a superset; NaN gives none
void cell_range(double a, double b, int n, int& first, int& last) {
  first = 0;
  last = -1;
  if (!(b >= a)) return;
  const double x = py_max(-1.0, py_min(n + 1.0, a / SCALE - 2.0)), y = py_max(-1.0, py_min(n + 1.0, b / SCALE + 2.0));
  first = std::max(0, static_cast<int>(std::floor(x)));
  last = std::min(n - 1, static_cast<int>(std::ceil(y)));
}

inline double cell_centre(int i) { return (i + 0.5) * SCALE - 0.5; }

// values of np.interp(i, arange(n), a) for 0 <= i <= n - 1
inline double interp_index(const double* a, int n, double i) {
  const int j = static_cast<int>(i);
  if (j >= n - 1) return a[n - 1];
  if (i == j) return a[j];
  const double slope = a[j + 1] - a[j];
  double r = slope * (i - j) + a[j];
  if (std::isnan(r)) {
    r = slope * (i - (j + 1)) + a[j + 1];
    if (std::isnan(r) && a[j] == a[j + 1]) r = a[j];
  }
  return r;
}

// views.line_rays for one pixel; false = dropped (too far off the axis, or no angle)
inline bool line_ray(const Lens& l, const WorldCfg& c, double u, double v, size_t& j, double& az, double& rng) {
  const double x = (u - l.c.cx) / l.c.fx, y = (v - l.c.cy) / l.c.fy;
  const double r = std::hypot(x, y);
  const double th = table_theta(l.tab_td, l.tab_th, r, j);
  if (!(th < c.ray_max_theta)) return false;
  const double k = std::sin(th) / (1e-9 > r ? 1e-9 : r);        // NaN r stays NaN, as np.maximum
  const double cam[3] = {k * x, k * y, std::cos(th)};
  double d[3];
  for (int i = 0; i < 3; i++) d[i] = l.R[3 * i] * cam[0] + l.R[3 * i + 1] * cam[1] + l.R[3 * i + 2] * cam[2];
  const double down = -d[2];
  az = std::atan2(d[1], d[0]);
  if (down > c.ray_min_down) {
    const double t = l.p[2] / (1e-6 > down ? 1e-6 : down);
    rng = std::hypot(d[0], d[1]) * t;
  } else {
    rng = c.ray_far;
  }
  return true;
}

// the vehicle-frame ray of a pixel
inline bool vehicle_ray(const Lens& l, double u, double v, double d[3], double& theta) {
  double ray[3];
  const bool ok = l.pixel_to_ray(u, v, ray, theta);
  for (int i = 0; i < 3; i++) d[i] = l.R[3 * i] * ray[0] + l.R[3 * i + 1] * ray[1] + l.R[3 * i + 2] * ray[2];
  return ok;
}

// ownmask.Handle.holds: the whole box (all 5 keypoints) lies in the handle region
bool handle_holds(const pw_camera& c, const double kx[5], const double ky[5]) {
  const double u0 = c.handle_box[0], v0 = c.handle_box[1], u1 = c.handle_box[2], v1 = c.handle_box[3], g = c.handle_grow_px;
  double lo = kx[0], hi = kx[0];
  for (int i = 1; i < CENTRE; i++) { lo = std::min(lo, kx[i]); hi = std::max(hi, kx[i]); }
  if (!(hi - lo <= c.handle_max_width)) return false;
  for (int i = 0; i < 5; i++)
    if (!(u0 - g <= kx[i] && kx[i] <= u1 + g && v0 - g <= ky[i] && ky[i] <= v1 + g)) return false;
  return true;
}

double edge_factor(double theta, const MeasCfg& c) {
  const double xp[3] = {c.edge_deg_0, c.edge_deg_1, c.edge_deg_2}, fp[3] = {c.edge_factor_0, c.edge_factor_1, c.edge_factor_2};
  return pt::np_interp(theta * (180.0 / PI), xp, fp, 3);
}

}  // namespace

// ================================================================================================ lens
void Lens::init(const pw_lens& l, const double R9[9], const double p3[3]) {
  c = l;
  std::copy(R9, R9 + 9, R);
  std::copy(p3, p3 + 3, p);
  end = rising_end(c.k);
  tab_th.clear();                                   // views._inverse_table
  tab_td.clear();
  tab_th.reserve(TABLE_N);
  tab_td.reserve(TABLE_N);
  const double step = 1.9 / (TABLE_N - 1);
  for (int i = 0; i < TABLE_N; i++) {
    const double th = i == TABLE_N - 1 ? 1.9 : i * step;
    const double td = theta_d(c.k, th);
    if (i > 0 && td - tab_td.back() <= 0) break;
    tab_th.push_back(th);
    tab_td.push_back(td);
  }
}

bool Lens::pixel_to_ray(double u, double v, double ray[3], double& theta) const {
  const double xd = (u - c.cx) / c.fx, yd = (v - c.cy) / c.fy;
  const double rd = std::hypot(xd, yd);
  if (rd < 1e-12) {
    ray[0] = 0.0; ray[1] = 0.0; ray[2] = 1.0;
    theta = 0.0;
    return true;
  }
  theta = theta_from_distorted(c.k, end, rd);
  const double s = std::sin(theta) / rd;
  ray[0] = s * xd;
  ray[1] = s * yd;
  ray[2] = std::cos(theta);
  return !std::isnan(theta);
}

// ================================================================================================ own car
bool mask_cell(double u, double v, int width, int height, int rows, int cols, int& i, int& j) {
  if (!(-0.5 <= u && u <= width - 0.5 && 0 <= v && v < height)) return false;
  const double x = (u + 0.5) / SCALE;
  const int col = u < 0.5 * (width - 1) ? static_cast<int>(std::floor(x)) : static_cast<int>(std::ceil(x)) - 1;
  const int row = static_cast<int>(std::floor((v + 0.5) / SCALE));
  if (row >= rows) return false;
  i = row;
  j = std::min(std::max(col, 0), cols - 1);
  return true;
}

// The same cells as ownmask.BodyMask (inside any polygon, or within `margin` of an edge, or in the grown handle region).  Instead of testing
// every cell against every edge: even-odd parity by scan line, distances only for the cells near an edge.
void BodyMask::build(const pw_camera& cam, double margin, bool handle_growth) {
  w = cam.lens.width;
  h = cam.lens.height;
  rows = h / SCALE;
  cols = w / SCALE;
  m.assign(static_cast<size_t>(rows) * static_cast<size_t>(cols), 0);
  if (cols <= 0 || rows <= 0) return;
  const bool grow = cam.has_handle && handle_growth;
  const double far = grow ? py_max(margin, margin + cam.handle_grow_px) : margin;
  const double cu = 0.5 * (cam.handle_box[0] + cam.handle_box[2]), cv = 0.5 * (cam.handle_box[1] + cam.handle_box[3]);
  std::vector<uint8_t> flip(static_cast<size_t>(cols));
  const int n_poly = std::min(cam.n_poly, static_cast<int>(PW_MAX_POLY));
  for (int q = 0; q < n_poly; q++) {
    const int n = std::min(cam.poly_n[q], static_cast<int>(PW_MAX_POLY_PTS));
    if (n <= 0) continue;
    for (int i = 0; i < rows; i++) {                // inside: crossings to the right of the cell, odd
      const double v = cell_centre(i);
      std::fill(flip.begin(), flip.end(), 0);
      bool any = false;
      for (int e = 0; e < n; e++) {
        const double *a = cam.poly[q][e], *b = cam.poly[q][(e + 1) % n];
        const double au = a[0], av = a[1], bu = b[0], bv = b[1];
        if (av == bv || (av > v) == (bv > v)) continue;
        const double cross = au + (v - av) * (bu - au) / (bv - av);
        // the number of cells of this row with u < cross
        int k = static_cast<int>(py_max(0.0, py_min(static_cast<double>(cols), std::floor((cross + 0.5) / SCALE - 0.5))));
        while (k < cols && cell_centre(k) < cross) k++;
        while (k > 0 && !(cell_centre(k - 1) < cross)) k--;
        if (k > 0) { flip[static_cast<size_t>(k - 1)] ^= 1; any = true; }
      }
      if (!any) continue;
      uint8_t parity = 0;
      for (int j = cols - 1; j >= 0; j--) {
        parity ^= flip[static_cast<size_t>(j)];
        m[static_cast<size_t>(i * cols + j)] |= parity;
      }
    }
    if (!(far >= 0)) continue;                      // a distance is never below a negative limit
    for (int e = 0; e < n; e++) {
      const double *a = cam.poly[q][e], *b = cam.poly[q][(e + 1) % n];
      const double au = a[0], av = a[1], du = b[0] - au, dv = b[1] - av;
      const double len2 = py_max(du * du + dv * dv, 1e-12);
      int j0, j1, i0, i1;
      cell_range(std::min(au, b[0]) - far, std::max(au, b[0]) + far, cols, j0, j1);
      cell_range(std::min(av, b[1]) - far, std::max(av, b[1]) + far, rows, i0, i1);
      for (int i = i0; i <= i1; i++) {
        const double v = cell_centre(i);
        for (int j = j0; j <= j1; j++) {
          uint8_t& cell = m[static_cast<size_t>(i * cols + j)];
          if (cell) continue;
          const double u = cell_centre(j);
          const double t = py_min(py_max(((u - au) * du + (v - av) * dv) / len2, 0.0), 1.0);
          const double dist = std::hypot(u - au - t * du, v - av - t * dv);
          if (dist <= margin || (grow && dist <= margin + cam.handle_grow_px && std::hypot(u - cu, v - cv) <= cam.handle_grow_radius)) cell = 1;
        }
      }
    }
  }
}

bool BodyMask::on(double u, double v) const {
  int i, j;
  return mask_cell(u, v, w, h, rows, cols, i, j) && m[static_cast<size_t>(i * cols + j)] != 0;
}

bool StillSpots::seen(double t, double u, double v) {
  s.erase(std::remove_if(s.begin(), s.end(), [t](const S& x) { return !(std::fabs(t - x.last) <= HANDLE_GAP_S); }), s.end());
  S* best = nullptr;
  double best_d = HANDLE_STILL_PX;
  for (S& x : s) {
    const double d = std::hypot(u - x.u, v - x.v);
    if (d < best_d) { best = &x; best_d = d; }
  }
  if (!best) {
    if (s.size() >= HANDLE_SPOTS) s.erase(std::min_element(s.begin(), s.end(), [](const S& a, const S& b) { return a.last < b.last; }));
    s.push_back({u, v, t, t});
    return false;
  }
  best->last = py_max(best->last, t);
  return t - best->first >= HANDLE_STILL_S;
}

void OwnCarFilter::init(const pw_camera& c, const Lens& l, const pt_zone_config& z) {
  cam = &c;
  lens = &l;
  zone = z;
  body.build(c, 0.0, false);                        // boxes: the traced car only (the handle has its own rule)
  line_body.build(c, LINE_MARGIN_PX, true);
  spots.s.clear();
  spots.s.reserve(HANDLE_SPOTS);
}

bool OwnCarFilter::road_point(double u, double v, double& x, double& y, double& theta) const {
  double d[3];
  vehicle_ray(*lens, u, v, d, theta);
  if (!(d[2] < -ROAD_MIN_DOWN)) return false;
  const double s = lens->p[2] / -d[2];
  x = lens->p[0] + s * d[0];
  y = lens->p[1] + s * d[1];
  return true;
}

bool OwnCarFilter::speaks_against_empty(int cls, double score, const double kx[5], const double ky[5], Why why, double min_score) const {
  if (!(why == PART || why == INSIDE) || !vehicle(cls) || !(score >= min_score)) return false;
  const int sgn = cam->side == PW_LEFT ? 1 : -1;
  double x, y, theta;
  if (why == INSIDE && !(road_point(kx[CENTRE], ky[CENTRE], x, y, theta) && sgn * y > zone.ego_half_width)) return false;
  double x0, x1, y0, y1;
  pt::zone_bsz(zone, sgn, x0, x1, y0, y1);
  for (int i = 0; i < CENTRE; i++)
    if (road_point(kx[i], ky[i], x, y, theta) && x0 <= x && x <= x1 && y0 <= y && y <= y1) return true;
  return false;
}

int OwnCarFilter::box(double t, int cls, const double kx[5], const double ky[5], Why* why) {
  if (why) *why = OTHER;
  for (int i = 0; i < 5; i++)
    if (!std::isfinite(kx[i]) || !std::isfinite(ky[i])) return CLEAR;
  const double u = kx[CENTRE], v = ky[CENTRE];
  if (cam->has_handle && handle_holds(*cam, kx, ky) && spots.seen(t, u, v)) return OWN;
  const bool veh = vehicle(cls);
  if (veh) {                                        // a vehicle cannot stand in our own car
    double x, y, theta;
    if (road_point(u, v, x, y, theta) && theta <= CENTRE_TRUST_RAD && zone.ego_rear - FOOT_REAR <= x && x <= zone.ego_front + FOOT_FRONT &&
        std::fabs(y) <= zone.ego_half_width + FOOT_SIDE) {
      if (why) *why = INSIDE;
      return OWN;
    }
  }
  const bool centre = body.on(u, v);
  if (!veh) return centre ? OWN : CLEAR;
  int corners = 0;
  for (int i = 0; i < CENTRE; i++) corners += body.on(kx[i], ky[i]);
  if (corners >= CORNERS_OWN) return OWN;
  if (centre && why) *why = PART;
  return centre ? PARTIAL : CLEAR;
}

// ================================================================================================ measurement
double range_bias_sigma(double R, const MeasCfg& c) {
  if (R < 7.0) return c.b_sig * (c.b_near + (1.0 - c.b_near) * py_max(0.0, R - 3.0) / 4.0);
  return c.b_sig + (c.b_far - c.b_sig) * py_min(1.0, (R - 7.0) / 7.0);
}

double bias_keep(double view_change, bool camera_changed, const MeasCfg& c) {
  const double a = std::exp(-std::fabs(pt::pymod(view_change + PI, TWO_PI) - PI) / c.b_kappa);
  return camera_changed ? a * c.b_cam : a;
}

bool measure(const Lens& l, const pw_det& d, int own, const MeasCfg& c, BoxMeas& out) {
  if (!std::isfinite(d.score)) return false;
  for (int i = 0; i < 5; i++)
    if (!std::isfinite(d.kx[i]) || !std::isfinite(d.ky[i]) || !std::isfinite(d.vis[i])) return false;
  const double h = l.p[2];
  if (!(h > 0.0)) return false;
  BoxMeas m;
  for (int i = 0; i < 5; i++) {
    m.pt_az[i] = m.pt_R[i] = m.pt_th[i] = NaN;
    m.pt_ok[i] = false;
    const double u = d.kx[i], v = d.ky[i];
    m.pt_cut[i] = u < c.border_px || v < c.border_px || u > l.c.width - 1 - c.border_px || v > l.c.height - 1 - c.border_px;
    double ray[3], theta;
    vehicle_ray(l, u, v, ray, theta);
    if (!(std::isfinite(ray[0]) && std::isfinite(ray[1]) && std::isfinite(ray[2]))) continue;
    m.pt_th[i] = theta;
    m.pt_az[i] = std::atan2(ray[1], ray[0]);
    if (ray[2] < -c.min_down) m.pt_R[i] = py_max(0.5, py_min(c.max_range, h * std::hypot(ray[0], ray[1]) / -ray[2]));
    m.pt_ok[i] = !m.pt_cut[i] && d.vis[i] >= c.min_vis && std::isfinite(m.pt_R[i]);
  }
  const bool has_centre = std::isfinite(m.pt_R[CENTRE]);
  const bool good = has_centre && m.pt_ok[CENTRE] && m.pt_th[CENTRE] <= c.trust_rad;
  bool corners = false;
  for (int i = 0; i < CENTRE; i++) corners = corners || (m.pt_ok[i] && m.pt_th[i] <= c.trust_rad);
  if (!has_centre && !corners) return false;
  m.cls = d.cls;
  m.score = d.score;
  m.own = own;
  m.origin[0] = l.p[0];
  m.origin[1] = l.p[1];
  m.lens_h = h;
  m.from_corners = !good;
  m.has_az = has_centre;
  if (has_centre) {
    const double R = m.pt_R[CENTRE];
    m.az = m.pt_az[CENTRE];
    m.lr = std::log(R);
    m.s_az = c.corr * py_max(c.across_m / py_max(R, 0.5), c.az_min) * edge_factor(m.pt_th[CENTRE], c);
    m.s_lr = c.corr * std::hypot(c.r_fast, c.el * R / h);
    m.s_b = range_bias_sigma(R, c);
    if (!m.pt_ok[CENTRE]) m.s_az = py_max(m.s_az, c.corr * c.corner_sigma_m / py_max(R, 1.5));    // cut or not visible: a guess
  }
  out = m;
  return true;
}

bool centre_from_corners(const BoxMeas& m, double heading, double L, double W, const MeasCfg& c, BoxMeas& out) {
  const double co = std::cos(heading), si = std::sin(heading);
  double sx = 0, sy = 0;
  int n = 0;
  for (int i = 0; i < CENTRE; i++) {
    if (!(m.pt_ok[i] && m.pt_th[i] <= c.trust_rad && m.pt_R[i] < c.corner_max_range)) continue;
    const double a = CORN[i][0] * L, b = CORN[i][1] * W;
    const double x = m.pt_R[i] * std::cos(m.pt_az[i]) - (co * a - si * b), y = m.pt_R[i] * std::sin(m.pt_az[i]) - (si * a + co * b);
    sx = n ? sx + x : x;
    sy = n ? sy + y : y;
    n++;
  }
  if (!n) return false;
  const double dx = sx / n, dy = sy / n;
  const double R = py_max(0.5, std::hypot(dx, dy));
  BoxMeas r = m;
  r.has_az = true;
  r.az = std::atan2(dy, dx);
  r.lr = std::log(R);
  r.s_az = c.corr * c.corner_sigma_m / py_max(R, 1.5);
  r.s_lr = c.corr * py_max(std::hypot(c.r_fast, c.el * R / m.lens_h), c.corner_sigma_m / py_max(R, 1.5));
  r.s_b = range_bias_sigma(R, c);
  out = r;
  return true;
}

// ================================================================================================ what a camera sees
double view_pd(const Lens& l, double az, double rng, const WorldCfg& c) {
  const double d[3] = {rng * std::cos(az), rng * std::sin(az), c.view_target_h - l.p[2]};    // the middle of a car side
  double q[3];
  for (int i = 0; i < 3; i++) q[i] = d[0] * l.R[i] + d[1] * l.R[3 + i] + d[2] * l.R[6 + i];
  const double r = std::hypot(q[0], q[1]);
  const double th = std::atan2(r, q[2]);
  const double deg = th * (180.0 / PI);
  if (deg > c.view_max_deg) return 0.0;
  const double td = theta_d(l.c.k, th);
  const double u = l.c.fx * td * q[0] / py_max(r, 1e-9) + l.c.cx;
  const double v = l.c.fy * td * q[1] / py_max(r, 1e-9) + l.c.cy;
  const double m = c.view_margin_px;
  if (!(-m < u && u < l.c.width + m && -m < v && v < l.c.height + m)) return 0.0;
  const double pd = deg < c.view_deg1 ? c.view_pd1 : deg < c.view_deg2 ? c.view_pd2 : c.view_pd3;
  return pd * (rng < c.view_near ? 1.0 : py_max(c.view_far_floor, 1 - (rng - c.view_near) / c.view_near));
}

// ================================================================================================ front end of one camera
void FrontEnd::init(const pw_camera& c, const pt_zone_config& z) {
  cam = std::make_unique<pw_camera>(c);
  lens.init(cam->lens, cam->R, cam->p);
  own.init(*cam, lens, z);
}

// `out` is replaced (the reference returns a new list per picture)
void FrontEnd::boxes(double t, const pw_det* d, int n, const MeasCfg& c, std::vector<BoxMeas>& out, double min_score, int* withheld) {
  out.clear();
  if (withheld) *withheld = 0;
  for (int i = 0; i < n; i++) {
    OwnCarFilter::Why why;
    const int level = own.box(t, d[i].cls, d[i].kx, d[i].ky, &why);
    if (withheld) *withheld += own.speaks_against_empty(d[i].cls, d[i].score, d[i].kx, d[i].ky, why, min_score);
    if (level == OWN) continue;
    BoxMeas m;
    if (measure(lens, d[i], level, c, m)) out.push_back(m);
  }
}

// `out` is replaced.  Each line is interpolated to 4 times its points, cut where it lies on our body (runs of at least 2 points are
// kept) and put on the road; point by point, without a buffer.
void FrontEnd::rays(const pw_line* lines, int n_lines, const WorldCfg& c, Rays& out) const {
  out.az.clear();
  out.rng.clear();
  size_t j = 0;                                     // place of the previous point in the lens table
  for (int k = 0; k < n_lines; k++) {
    const int n = lines[k].n;
    if (n < 2) continue;
    const int num = 4 * n;
    const double step = static_cast<double>(n - 1) / (num - 1);
    out.az.reserve(out.az.size() + static_cast<size_t>(num));
    out.rng.reserve(out.rng.size() + static_cast<size_t>(num));
    auto emit = [&](double u, double v) {
      double az, rng;
      if (line_ray(lens, c, u, v, j, az, rng)) {
        out.az.push_back(az);
        out.rng.push_back(rng);
      }
    };
    int run = 0;                                    // points off our body since the last one on it
    double first_u = 0, first_v = 0;                // the first of a run waits until a second one follows
    for (int i = 0; i < num; i++) {
      const double x = i == num - 1 ? static_cast<double>(n - 1) : i * step;
      const double u = interp_index(lines[k].xs, n, x), v = interp_index(lines[k].ys, n, x);
      if (own.line_body.on(u, v)) {
        run = 0;
        continue;
      }
      if (++run == 1) {
        first_u = u;
        first_v = v;
        continue;
      }
      if (run == 2) emit(first_u, first_v);
      emit(u, v);
    }
  }
}
}  // namespace ptw
