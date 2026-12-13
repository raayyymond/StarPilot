// Port of track/measurement.py (measurement model, rectangle fits to plane points) and track/plane_state.py.
#include "internal.hpp"

namespace pt {

// fit_sigma() of the reference solved once offline (np.linalg.lstsq on NOISE_TABLE) and pinned as literals; the
// parity test compares them with the Python values.
static const double SIGMA_PLANE[3] = {0.36311371105027473, 0.005740846110568067, 1.4918486925599717e-05};
static const double SIGMA_RECT_IMG[3] = {1.212274346995006e-05, 0.007977383215981711, 1.0517864789467305e-06};
const double H_NOM = 1.95;
const double B_SIGMA = std::sqrt(SIGMA_PLANE[2]) * H_NOM;  // B_SIGMA = sqrt(a4) * H_NOM

const double PRIOR_WL[5][2] = {{1.93, 4.62}, {2.55, 6.9}, {0.7, 1.9}, {0.6, 0.6}, {0.6, 1.8}};
static const double TEMPLATE_FL[5][2] = {{1, 1}, {1, -1}, {-1, -1}, {-1, 1}, {0, 0}};

enum { K_BOX = 0, K_CENTRE = 1, K_RECT = 2, K_RECT_CLIP = 3, K_RECT_IMG = 4 };

// ---------------------------------------------------------------------------------------------- noise model
static double sigma_range(double r, int kind, bool white) {
  const double* c = (kind == K_RECT_IMG) ? SIGMA_RECT_IMG : SIGMA_PLANE;
  double a0 = c[0], a2 = c[1], a4 = c[2];
  if (white && kind != K_RECT_IMG) a4 = 0.0;
  return std::sqrt(a0 + a2 * r * r + a4 * std::pow(r, 4.0));
}

void covariance(const double p[2], int kind, double score, int n_conf, bool clipped, double R[2][2]) {
  double r = std::max(1.0, std::hypot(p[0], p[1]));
  double sr = sigma_range(r, kind, true);  // the reference always calls with white=True
  double s1 = sigma_range(r, kind, true), s0 = sigma_range(0.0, kind, true);
  double sw = s1 * s1 - s0 * s0;
  double st = std::hypot(0.20, 0.5 * std::sqrt(std::max(0.0, sw)));
  double f = 1.0;
  if (clipped) { sr = std::max(sr, 0.9); st = std::max(st, 0.6); }
  if (n_conf <= 1) f *= 1.5;
  f *= 1.0 + 2.0 * std::max(0.0, 0.5 - score) / 0.4;
  double u[2] = {p[0] / r, p[1] / r};
  double v[2] = {-u[1], u[0]};
  double a = sr * sr, b = st * st;
  for (int i = 0; i < 2; i++)
    for (int j = 0; j < 2; j++) R[i][j] = f * (a * (u[i] * u[j]) + b * (v[i] * v[j]));
}

// ---------------------------------------------------------------------------------------------- geometry
void plane_basis(const double n[3], double rt[3], double fw[3]) {
  double f[3] = {0.0 - n[0] * n[2], 0.0 - n[1] * n[2], 1.0 - n[2] * n[2]};
  double nf = norm3(f);
  for (int i = 0; i < 3; i++) f[i] = f[i] / nf;
  double r[3];
  cross3(n, f, r);
  if (r[0] < 0) for (int i = 0; i < 3; i++) r[i] = -r[i];
  for (int i = 0; i < 3; i++) { rt[i] = r[i]; fw[i] = f[i]; }
}

void CamGeom::init(const double K9[9], const double n3[3], double hh, int w, int hgt) {
  Mat<3, 3> Km, Ki;
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++) { K[i][j] = K9[i * 3 + j]; Km.a[i][j] = K[i][j]; }
  if (!inv<3>(Km, Ki)) Ki = zeros<3, 3>();
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++) Kinv[i][j] = Ki.a[i][j];
  for (int i = 0; i < 3; i++) n[i] = n3[i];
  h = hh;
  plane_basis(n, rt, fw);
  W = w;
  H = hgt;
  for (int i = 0; i < 2; i++) { b[i] = 0.0; for (int j = 0; j < 3; j++) M[i][j] = 0.0; }
}

void CamGeom::set_vehicle(const double M6[6], const double b2[2]) {
  for (int i = 0; i < 2; i++) {
    for (int j = 0; j < 3; j++) M[i][j] = M6[i * 3 + j];
    b[i] = b2[i];
  }
}

void CamGeom::plane_to_3d(const double p[2], double P[3]) const {
  for (int k = 0; k < 3; k++) P[k] = (p[0] * rt[k] + p[1] * fw[k]) + h * n[k];
}

void CamGeom::to_vehicle(const double P3[3], const double R2[2][2], double zv[2], double Rv[2][2]) const {
  Mat<2, 3> Mm;
  Mat<3, 2> B;
  for (int i = 0; i < 2; i++)
    for (int j = 0; j < 3; j++) Mm.a[i][j] = M[i][j];
  for (int k = 0; k < 3; k++) { B.a[k][0] = rt[k]; B.a[k][1] = fw[k]; }
  Mat<2, 2> J = mm(Mm, B);
  double mp[2];
  mv(Mm, P3, mp);
  zv[0] = mp[0] + b[0];
  zv[1] = mp[1] + b[1];
  Mat<2, 2> R;
  for (int i = 0; i < 2; i++)
    for (int j = 0; j < 2; j++) R.a[i][j] = R2[i][j];
  Mat<2, 2> o = mm(mm(J, R), tr(J));
  for (int i = 0; i < 2; i++)
    for (int j = 0; j < 2; j++) Rv[i][j] = o.a[i][j];
}

bool CamGeom::ground_px(double u, double v, double p[2], double P[3]) const {
  Mat<3, 3> Ki;
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++) Ki.a[i][j] = Kinv[i][j];
  double uv1[3] = {u, v, 1.0}, r[3];
  mv(Ki, uv1, r);
  double d = dot(n, r, 3);
  if (d <= 1e-6) return false;
  double s = h / d;
  for (int k = 0; k < 3; k++) P[k] = r[k] * s;
  p[0] = dot(P, rt, 3);
  p[1] = dot(P, fw, 3);
  return true;
}

// ---------------------------------------------------------------------------------------------- rectangle fits
static void rect_pts(const double x[3], double w, double l, double R[4][2]) {
  double c = std::cos(x[2]), s = std::sin(x[2]);
  const double T[4][2] = {{-w / 2, l / 2}, {w / 2, l / 2}, {w / 2, -l / 2}, {-w / 2, -l / 2}};
  for (int i = 0; i < 4; i++) {
    R[i][0] = std::fma(T[i][1], -s, T[i][0] * c) + x[0];  // T @ [[c, s], [-s, c]] + x[:2]
    R[i][1] = std::fma(T[i][1], c, T[i][0] * s) + x[1];
  }
}

static double seg_dist(const double p[2], const double a[2], const double b[2]) {
  double ab[2] = {b[0] - a[0], b[1] - a[1]};
  double pa[2] = {p[0] - a[0], p[1] - a[1]};
  double t = std::min(1.0, std::max(0.0, dot(pa, ab, 2) / std::max(1e-12, dot(ab, ab, 2))));
  double q[2] = {pa[0] - t * ab[0], pa[1] - t * ab[1]};
  return std::hypot(q[0], q[1]);
}

// Levenberg-Marquardt with numeric Jacobian and soft-L1 weights (measurement.gauss_newton).  fun(x, r) -> n residuals.
template <int NX, class Fun>
static void gauss_newton(Fun&& fun, double* x, double* r, int& nr, int iters, double f_scale, double lm) {
  const double eps = 1e-4;
  nr = fun(x, r);
  for (int it = 0; it < iters; it++) {
    double J[NRMAX][NX];
    for (int k = 0; k < NX; k++) {
      double xk[NX], rk[NRMAX];
      for (int q = 0; q < NX; q++) xk[q] = x[q];
      xk[k] = x[k] + eps;
      fun(xk, rk);
      for (int i = 0; i < nr; i++) J[i][k] = (rk[i] - r[i]) / eps;
    }
    double w[NRMAX];
    for (int i = 0; i < nr; i++) {
      double z = r[i] / f_scale;
      w[i] = 1.0 / std::sqrt(1.0 + z * z);
    }
    double A[NX * NX], g[NX];
    for (int a = 0; a < NX; a++) {
      for (int b = 0; b < NX; b++) {
        double s = 0.0;
        for (int i = 0; i < nr; i++) s = std::fma(J[i][a], J[i][b] * w[i], s);
        A[a * NX + b] = s;
      }
      double s = 0.0;
      for (int i = 0; i < nr; i++) s = std::fma(J[i][a], w[i] * r[i], s);
      g[a] = s;
    }
    double Mx[NX * NX], step[NX];
    for (int a = 0; a < NX; a++)
      for (int b = 0; b < NX; b++) Mx[a * NX + b] = A[a * NX + b] + (a == b ? lm * (A[a * NX + a] + 1e-9) : 0.0);
    for (int a = 0; a < NX; a++) step[a] = -g[a];
    if (!lu_solve(NX, Mx, 1, step)) break;
    double xn[NX], rn[NRMAX];
    for (int a = 0; a < NX; a++) xn[a] = x[a] + step[a];
    int nn = fun(xn, rn);
    if (dot(rn, rn, nn) < dot(r, r, nr)) {
      for (int a = 0; a < NX; a++) x[a] = xn[a];
      for (int i = 0; i < nn; i++) r[i] = rn[i];
      nr = nn;
      lm *= 0.3;
      double mx = 0.0;
      for (int a = 0; a < NX; a++) mx = std::max(mx, std::fabs(step[a]));
      if (mx < 1e-4) break;
    } else {
      lm *= 10;
    }
  }
}

bool fit_rect(const IP* corner, int nc, const IP* border, int nb, const double* centre, double w, double l, double out[4]) {
  int nct = nc + nb;
  if (nct < 2 && !(nct == 1 && centre != nullptr)) return false;
  double sum[2] = {0.0, 0.0};
  int cnt = 0;
  for (int i = 0; i < nc; i++) { sum[0] += corner[i].p[0]; sum[1] += corner[i].p[1]; cnt++; }
  for (int i = 0; i < nb; i++) { sum[0] += border[i].p[0]; sum[1] += border[i].p[1]; cnt++; }
  if (centre) { sum[0] += centre[0]; sum[1] += centre[1]; cnt++; }
  double m[2] = {sum[0] / cnt, sum[1] / cnt};
  double T[4][2];
  const double z3[3] = {0.0, 0.0, 0.0};
  rect_pts(z3, w, l, T);
  double starts[4];
  int ns = 0;
  if (nc >= 2) {
    int i = corner[0].i, j = corner[1].i;
    double d[2] = {corner[1].p[0] - corner[0].p[0], corner[1].p[1] - corner[0].p[1]};
    double dt[2] = {T[j][0] - T[i][0], T[j][1] - T[i][1]};
    starts[ns++] = std::atan2(dt[0], dt[1]) - std::atan2(d[0], d[1]);
  } else {
    starts[0] = 0.0; starts[1] = PI / 2; starts[2] = PI; starts[3] = -PI / 2;
    ns = 4;
  }
  bool have = false;
  double bx[3] = {0, 0, 0}, bc = 0.0;
  int bn = 0;
  auto fun = [&](const double* x, double* r) -> int {
    double R[4][2];
    rect_pts(x, w, l, R);
    int n = 0;
    for (int k = 0; k < nc; k++) {
      r[n++] = corner[k].p[0] - R[corner[k].i][0];
      r[n++] = corner[k].p[1] - R[corner[k].i][1];
    }
    for (int k = 0; k < nb; k++) {
      int i = border[k].i;
      r[n++] = std::min(seg_dist(border[k].p, R[i], R[(i + 1) % 4]), seg_dist(border[k].p, R[i], R[(i + 3) % 4]));
    }
    if (centre) {
      r[n++] = 0.5 * (centre[0] - x[0]);
      r[n++] = 0.5 * (centre[1] - x[1]);
    }
    return n;
  };
  for (int si = 0; si < ns; si++) {
    double x[3] = {m[0], m[1], starts[si]}, r[NRMAX];
    int nr;
    gauss_newton<3>(fun, x, r, nr, 12, 0.5, 1e-3);
    double c = dot(r, r, nr);
    if (!have || c < bc) { have = true; bc = c; bn = nr; for (int q = 0; q < 3; q++) bx[q] = x[q]; }
  }
  out[0] = bx[0]; out[1] = bx[1]; out[2] = bx[2];
  out[3] = std::sqrt(bc / bn);
  return true;
}

bool fit_rect_img(const double uv[5][2], const int* idx, int nidx, const double K[3][3], const double n[3], const double rt[3],
                  const double fw[3], double w, double l, const double c0[3], double psi0, double c_out[3], double* rms) {
  double up[3] = {-n[0], -n[1], -n[2]};
  double cf[3], cr[3];
  cross3(up, fw, cf);
  cross3(up, rt, cr);
  double a[5], b[5];
  for (int i = 0; i < 5; i++) { a[i] = TEMPLATE_FL[i][0] * l / 2; b[i] = TEMPLATE_FL[i][1] * w / 2; }
  auto fun = [&](const double* x, double* r) -> int {
    double c = std::cos(x[3]), s = std::sin(x[3]);
    double d1[3], d2[3];
    for (int k = 0; k < 3; k++) { d1[k] = c * fw[k] + s * rt[k]; d2[k] = c * cf[k] + s * cr[k]; }
    int nr = 0;
    for (int q = 0; q < nidx; q++) {
      int i = idx[q];
      double P[3];
      for (int k = 0; k < 3; k++) P[k] = (x[k] + a[i] * d1[k]) + b[i] * d2[k];
      double qv[3];
      for (int k = 0; k < 3; k++) {
        double sacc = 0.0;
        for (int j = 0; j < 3; j++) sacc = std::fma(P[j], K[k][j], sacc);
        qv[k] = sacc;
      }
      double z = std::max(qv[2], 0.1);
      r[nr++] = qv[0] / z - uv[i][0];
      r[nr++] = qv[1] / z - uv[i][1];
    }
    return nr;
  };
  double x[4] = {c0[0], c0[1], c0[2], psi0}, r[NRMAX];
  int nr;
  gauss_newton<4>(fun, x, r, nr, 15, 4.0, 1e-3);
  if (x[2] < 0.5) return false;
  double sq[NRMAX];
  for (int i = 0; i < nr; i++) sq[i] = r[i] * r[i];
  for (int k = 0; k < 3; k++) c_out[k] = x[k];
  *rms = std::sqrt(np_sum(sq, nr) / nr);
  return true;
}

// ---------------------------------------------------------------------------------------------- measure()
bool measure(const double box[4], double score_in, int cls, const double kpts[5][3], const CamGeom& cam, double kconf,
             bool use_rect_img, bool want_size, MeasureOut& out) {
  double score = score_in;
  if (score < DET_CONF) return false;
  const int W = cam.W, H = cam.H;
  IP corner[5], border[5];
  int nc = 0, nb = 0;
  bool has_centre = false;
  double centre[2] = {0, 0};
  int inimg[5], nin = 0;
  for (int j = 0; j < 5; j++) {
    if (kpts[j][2] < kconf) continue;
    double u = kpts[j][0], v = kpts[j][1];
    bool onb = u < BORDER || v < BORDER || u > W - 1 - BORDER || v > H - 1 - BORDER;
    double p[2], P[3];
    if (!cam.ground_px(std::min(std::max(u, 0.0), W - 1.0), std::min(std::max(v, 0.0), H - 1.0), p, P)) continue;
    if (j == 4) {
      if (!onb) { has_centre = true; centre[0] = p[0]; centre[1] = p[1]; inimg[nin++] = 4; }
    } else if (onb) {
      border[nb].i = j; border[nb].p[0] = p[0]; border[nb].p[1] = p[1]; nb++;
    } else {
      corner[nc].i = j; corner[nc].p[0] = p[0]; corner[nc].p[1] = p[1]; nc++;
      inimg[nin++] = j;
    }
  }
  int n_conf = nc + nb + (has_centre ? 1 : 0);
  out.has_c_size = false;
  out.has_yaw = false;
  out.yaw = 0.0;
  if (n_conf == 0) {
    double p[2], P[3];
    if (!cam.ground_px((box[0] + box[2]) / 2, std::min(box[3], H - 1.0), p, P)) return false;
    double R[2][2];
    covariance(p, K_CENTRE, score, 1, true, R);
    for (int i = 0; i < 2; i++)
      for (int j = 0; j < 2; j++) out.R[i][j] = R[i][j] * 4.0;
    out.z[0] = p[0]; out.z[1] = p[1];
    for (int k = 0; k < 3; k++) out.P3[k] = P[k];
    out.kind = K_BOX;
    out.n_conf = 0;
    out.clipped = true;
    out.plane = true;
    return true;
  }
  bool clipped = nc < 2;
  bool veh = (cls == 0 || cls == 1);
  int kind;
  double z[2];
  if (veh) {
    double w, l;
    prior_wl(cls, w, l);
    double fr[4];
    bool okfit = fit_rect(corner, nc, border, nb, has_centre ? centre : nullptr, w, l, fr);
    if (okfit) {
      z[0] = fr[0]; z[1] = fr[1];
      out.has_yaw = true; out.yaw = fr[2];
      kind = clipped ? K_RECT_CLIP : K_RECT;
    } else if (has_centre) {
      z[0] = centre[0]; z[1] = centre[1];
      kind = K_CENTRE;
    } else {
      double s0 = 0.0, s1 = 0.0;
      int cnt = 0;
      for (int i = 0; i < nc; i++) { s0 += corner[i].p[0]; s1 += corner[i].p[1]; cnt++; }
      for (int i = 0; i < nb; i++) { s0 += border[i].p[0]; s1 += border[i].p[1]; cnt++; }
      z[0] = s0 / cnt; z[1] = s1 / cnt;
      kind = K_CENTRE;
    }
    double P3[3];
    cam.plane_to_3d(z, P3);
    double rng = std::hypot(z[0], z[1]);
    bool c_size_taken = false;
    if (((use_rect_img && rng > RECT_IMG_MIN) || (want_size && rng > 5.0)) && nin >= 3 && nc >= 2) {
      double uv[5][2];
      for (int i = 0; i < 5; i++) { uv[i][0] = kpts[i][0]; uv[i][1] = kpts[i][1]; }
      double c3[3], rms;
      double psi0 = -(out.has_yaw ? out.yaw : 0.0);
      if (fit_rect_img(uv, inimg, nin, cam.K, cam.n, cam.rt, cam.fw, w, l, P3, psi0, c3, &rms) && rms < 8.0) {
        double z2[2] = {dot(c3, cam.rt, 3), dot(c3, cam.fw, 3)};
        if (std::fabs(std::hypot(z2[0], z2[1]) - rng) < 0.6 * rng) {
          out.has_c_size = true;
          for (int k = 0; k < 3; k++) out.c_size[k] = c3[k];
          c_size_taken = true;
          if (use_rect_img && rng > RECT_IMG_MIN) {
            z[0] = z2[0]; z[1] = z2[1];
            cam.plane_to_3d(z2, P3);
            kind = K_RECT_IMG;
          }
        }
      }
    }
    (void)c_size_taken;
    for (int k = 0; k < 3; k++) out.P3[k] = P3[k];
  } else {
    if (has_centre) {
      z[0] = centre[0]; z[1] = centre[1];
    } else {
      double s0 = 0.0, s1 = 0.0;
      int cnt = 0;
      for (int i = 0; i < nc; i++) { s0 += corner[i].p[0]; s1 += corner[i].p[1]; cnt++; }
      for (int i = 0; i < nb; i++) { s0 += border[i].p[0]; s1 += border[i].p[1]; cnt++; }
      z[0] = s0 / cnt; z[1] = s1 / cnt;
    }
    cam.plane_to_3d(z, out.P3);
    kind = K_CENTRE;
  }
  covariance(z, kind, score, n_conf, clipped && veh, out.R);
  out.z[0] = z[0]; out.z[1] = z[1];
  out.kind = kind;
  out.n_conf = n_conf;
  out.clipped = clipped;
  out.plane = kind != K_RECT_IMG;
  if (!veh) out.has_c_size = false;
  return true;
}

// ---------------------------------------------------------------------------------------------- plane_state.py
static const double PS_SIG[2] = {0.0073, 0.005};
static const double PS_SIG_H = 0.15;
static const double PS_TAU = 3.0, PS_SIG_Y = 0.20, PS_GATE = 9.0;
static const double PS_R_OBS[2] = {6.0, 40.0};

void CamPlaneEstimator::init(const double n0_[3], double h_, const double rt_[3], const double fw_[3]) {
  for (int i = 0; i < 3; i++) { n0[i] = n0_[i]; rt[i] = rt_[i]; fw[i] = fw_[i]; w[i] = 0.0; }
  h = h_;
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++) Q0[i][j] = 0.0;
  Q0[0][0] = PS_SIG[0] * PS_SIG[0];
  Q0[1][1] = PS_SIG[1] * PS_SIG[1];
  Q0[2][2] = std::max(PS_SIG_H, 1e-6) * std::max(PS_SIG_H, 1e-6);
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++) P[i][j] = Q0[i][j];
  has_t = false;
  t = 0.0;
  omega_imu[0] = omega_imu[1] = 0.0;
  n_obs = 0;
}

void CamPlaneEstimator::predict(double t_) {
  if (has_t && t_ > t) {
    double a = std::exp(-(t_ - t) / PS_TAU);
    for (int i = 0; i < 3; i++) w[i] *= a;
    double aa = a * a, oa = 1 - a * a;
    for (int i = 0; i < 3; i++)
      for (int j = 0; j < 3; j++) P[i][j] = aa * P[i][j] + oa * Q0[i][j];
  }
  has_t = true;
  t = t_;
}

bool CamPlaneEstimator::observe(const double c[3]) {
  double r = std::hypot(dot(c, rt, 3), dot(c, fw, 3));
  if (!(PS_R_OBS[0] <= r && r <= PS_R_OBS[1])) return false;
  double x[3];
  cross3(n0, c, x);
  double H[3] = {-dot(rt, x, 3), -dot(fw, x, 3), PS_SIG_H > 0 ? 1.0 : 0.0};
  double y = (dot(n0, c, 3) - h) - (H[0] * omega_imu[0] + H[1] * omega_imu[1]);
  double inn = y - dot(H, w, 3);
  Mat<3, 3> Pm;
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++) Pm.a[i][j] = P[i][j];
  double HP[3];
  vm(H, Pm, HP);
  double S = dot(HP, H, 3) + PS_SIG_Y * PS_SIG_Y;
  if (inn * inn / S > PS_GATE) return false;
  double PH[3];
  mv(Pm, H, PH);
  double K[3];
  for (int i = 0; i < 3; i++) K[i] = PH[i] / S;
  for (int i = 0; i < 3; i++) w[i] = w[i] + K[i] * inn;
  double HP2[3];
  vm(H, Pm, HP2);
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++) P[i][j] = P[i][j] - K[i] * HP2[j];
  n_obs++;
  return true;
}

// plane_state.CamPlaneEstimator.rebase (REFINE): keep the estimated plane, express it against the new nominal plane
void CamPlaneEstimator::rebase(const double n0_[3], double h_, const double rt_[3], const double fw_[3]) {
  bool same = h == h_;
  for (int k = 0; k < 3; k++) same = same && n0[k] == n0_[k] && rt[k] == rt_[k] && fw[k] == fw_[k];
  if (same) return;                                    // identical nominal plane: nothing to re-express
  double n[3];
  normal(n);
  double h_est = height();
  double d[3], om[3];
  for (int k = 0; k < 3; k++) d[k] = n[k] - n0_[k];
  cross3(n0_, d, om);
  w[0] = dot(om, rt_, 3) - omega_imu[0];
  w[1] = dot(om, fw_, 3) - omega_imu[1];
  w[2] = h_est - h_;
  for (int k = 0; k < 3; k++) { n0[k] = n0_[k]; rt[k] = rt_[k]; fw[k] = fw_[k]; }
  h = h_;
}

void CamPlaneEstimator::normal(double n[3]) const {
  double o0 = omega_imu[0] + w[0], o1 = omega_imu[1] + w[1];
  double om[3], cr[3], nn[3];
  for (int k = 0; k < 3; k++) om[k] = o0 * rt[k] + o1 * fw[k];
  cross3(om, n0, cr);
  for (int k = 0; k < 3; k++) nn[k] = n0[k] + cr[k];
  double nr = norm3(nn);
  for (int k = 0; k < 3; k++) n[k] = nn[k] / nr;
}

void imu_omega(const double g_now[3], const double g_mean[3], const double rt[3], const double fw[3], double om[2]) {
  double nm = norm3(g_mean);
  double g0[3] = {g_mean[0] / nm, g_mean[1] / nm, g_mean[2] / nm};
  double c[3];
  cross3(g0, g_now, c);
  om[0] = dot(c, rt, 3);
  om[1] = dot(c, fw, 3);
}

}  // namespace pt
