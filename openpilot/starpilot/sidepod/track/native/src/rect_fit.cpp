// Port of track/rect_fit.py (BEV rectangle estimation from one pose detection) and track/rect_kf.py (temporal rectangle
// filter).
#include "internal.hpp"

namespace pt {

static const double SIGNS[4][2] = {{1, 1}, {1, -1}, {-1, -1}, {-1, 1}};
static const double SIG_DH0 = 0.10, SIG_DH_R = 0.005;
static const double RF_BORDER = 12.0, RF_KCONF = 0.3;

Prior prior_get(bool line2, int cls) {
  switch (cls) {
    case 0: return {4.62, 1.93, 0.45, 0.12};
    case 1: return {6.9, 2.55, 2.5, 0.25};
    case 2: if (line2) return {1.9, 0.5, 0.3, 0.05}; break;
    case 4: if (line2) return {1.8, 0.5, 0.3, 0.05}; break;
    default: break;
  }
  return {4.62, 1.93, 0.45, 0.12};  // prior[0]
}

double sig_dh(double rng, double scale) {
  double a = SIG_DH_R * rng;
  return scale * std::sqrt(SIG_DH0 * SIG_DH0 + a * a);
}

// pix_to_plane: pixel -> (vehicle xy, 2x2 Jacobian d xy / d pixel); false at / above the horizon
void pix_to_plane_ok(const CamGeom& cam, const double q[2], bool& ok, double xy[2], double J[2][2]) {
  Mat<3, 3> Ki;
  Mat<2, 3> Mm;
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++) Ki.a[i][j] = cam.Kinv[i][j];
  for (int i = 0; i < 2; i++)
    for (int j = 0; j < 3; j++) Mm.a[i][j] = cam.M[i][j];
  double in[3] = {q[0], q[1], 1.0}, d[3];
  mv(Ki, in, d);
  double s = dot(cam.n, d, 3);
  if (s <= 1e-4) { ok = false; return; }
  ok = true;
  double P[3];
  double hs = cam.h / s;
  for (int k = 0; k < 3; k++) P[k] = d[k] * hs;
  for (int k = 0; k < 2; k++) {
    double dd[3] = {cam.Kinv[0][k], cam.Kinv[1][k], cam.Kinv[2][k]};
    double nd = dot(cam.n, dd, 3);
    double dP[3];
    for (int c = 0; c < 3; c++) dP[c] = cam.h * (dd[c] / s - d[c] * nd / (s * s));
    double col[2];
    mv(Mm, dP, col);
    J[0][k] = col[0];
    J[1][k] = col[1];
  }
  double mp[2];
  mv(Mm, P, mp);
  xy[0] = mp[0] + cam.b[0];
  xy[1] = mp[1] + cam.b[1];
}

static void kpt_sigma(const double box[4], double conf, double& su, double& sv) {
  double diag = std::hypot(box[2] - box[0], box[3] - box[1]);
  double a = 0.022 * diag, b = 0.012 * diag;
  su = std::sqrt(3.0 * 3.0 + a * a);
  sv = std::sqrt(1.5 * 1.5 + b * b);
  double k = conf < 0.97 ? 2.0 : 1.0;
  su *= k;
  sv *= k;
}

void rf_prep(const double kpts[5][3], const CamGeom& cam, const double box[4], double sig_scale, Cons& cons) {
  cons.n = 0;
  const double floor_ = 0.03;
  for (int j = 0; j < 5; j++) {
    double u = kpts[j][0], v = kpts[j][1], c = kpts[j][2];
    if (c < RF_KCONF) continue;
    bool onb = u < RF_BORDER || v < RF_BORDER || u > cam.W - 1 - RF_BORDER || v > cam.H - 1 - RF_BORDER;
    double q[2] = {std::min(std::max(u, 0.0), cam.W - 1.0), std::min(std::max(v, 0.0), cam.H - 1.0)};
    bool ok;
    double g[2], J[2][2];
    pix_to_plane_ok(cam, q, ok, g, J);
    if (!ok) continue;
    if (j == 4 && onb) continue;
    double su, sv;
    kpt_sigma(box, c, su, sv);
    double dk[2] = {su * su, sv * sv};
    double ss2 = sig_scale * sig_scale;
    Mat<2, 2> Jd, Jm;
    for (int a = 0; a < 2; a++)
      for (int b = 0; b < 2; b++) { Jm.a[a][b] = J[a][b]; Jd.a[a][b] = (J[a][b] * dk[b]) * ss2; }
    Mat<2, 2> S = mm(Jd, tr(Jm));
    double ff = floor_ * floor_;
    S.a[0][0] += ff * 1.0;
    S.a[0][1] += ff * 0.0;
    S.a[1][0] += ff * 0.0;
    S.a[1][1] += ff * 1.0;
    double ev[2], V[4];
    eigh(2, &S.a[0][0], ev, V);
    Constraint& cn = cons.c[cons.n++];
    cn.typ = (j == 4) ? 1 : (onb ? 2 : 0);
    cn.j = j;
    cn.g[0] = g[0]; cn.g[1] = g[1];
    for (int a = 0; a < 2; a++) {
      double sq = std::sqrt(ev[a]);
      for (int b = 0; b < 2; b++) cn.Wm[a][b] = V[b * 2 + a] / sq;  // Wm = (V / sqrt(ev)).T
    }
    for (int a = 0; a < 2; a++)
      for (int b = 0; b < 2; b++) cn.S[a][b] = S.a[a][b];
  }
}

static void corners4(const double s[6], double C[4][2]) {
  double c = std::cos(s[2]), sn = std::sin(s[2]);
  double f[2] = {c, sn}, lft[2] = {-sn, c};
  for (int i = 0; i < 4; i++)
    for (int k = 0; k < 2; k++) C[i][k] = (s[k] + (SIGNS[i][0] * f[k]) * (s[3] / 2)) + (SIGNS[i][1] * lft[k]) * (s[4] / 2);
}

static void seg_vec(const double p[2], const double a[2], const double b[2], double out[2]) {
  double ab[2] = {b[0] - a[0], b[1] - a[1]};
  double pa[2] = {p[0] - a[0], p[1] - a[1]};
  double t = std::min(1.0, std::max(0.0, dot(pa, ab, 2) / std::max(1e-12, dot(ab, ab, 2))));
  out[0] = (p[0] - a[0]) - t * ab[0];
  out[1] = (p[1] - a[1]) - t * ab[1];
}

int rf_residuals(const double s[6], const Cons& cons, const double cam_xy[2], double h, const double* priors,
                 const double* x_pred, const double* Linv, double* r) {
  double C4[4][2];
  corners4(s, C4);
  double k = 1.0 + s[5] / h;
  int n = 0;
  for (int ci = 0; ci < cons.n; ci++) {
    const Constraint& c = cons.c[ci];
    double g[2] = {cam_xy[0] + (c.g[0] - cam_xy[0]) * k, cam_xy[1] + (c.g[1] - cam_xy[1]) * k};
    Mat<2, 2> Wm;
    for (int a = 0; a < 2; a++)
      for (int b = 0; b < 2; b++) Wm.a[a][b] = c.Wm[a][b];
    if (c.typ == 0) {
      double d[2] = {g[0] - C4[c.j][0], g[1] - C4[c.j][1]}, o[2];
      mv(Wm, d, o);
      r[n++] = o[0];
      r[n++] = o[1];
    } else if (c.typ == 1) {
      double d[2] = {g[0] - s[0], g[1] - s[1]}, o[2];
      mv(Wm, d, o);
      r[n++] = o[0];
      r[n++] = o[1];
    } else {
      double gw[2], a[2], b1[2], b2[2], d1[2], d2[2];
      mv(Wm, g, gw);
      mv(Wm, C4[c.j], a);
      mv(Wm, C4[(c.j + 1) % 4], b1);
      mv(Wm, C4[(c.j + 3) % 4], b2);
      seg_vec(gw, a, b1, d1);
      seg_vec(gw, a, b2, d2);
      r[n++] = std::min(std::hypot(d1[0], d1[1]), std::hypot(d2[0], d2[1]));
    }
  }
  if (priors) {
    r[n++] = (s[3] - priors[0]) / priors[2];
    r[n++] = (s[4] - priors[1]) / priors[3];
    r[n++] = (s[5] - priors[4]) / priors[5];
  }
  if (x_pred) {
    double d[6];
    for (int i = 0; i < 6; i++) d[i] = s[i] - x_pred[i];
    d[2] = wrap_pi(d[2]);
    for (int i = 0; i < 6; i++) {
      double acc = 0.0;
      for (int j = 0; j < 6; j++) acc = std::fma(Linv[i * 6 + j], d[j], acc);
      r[n++] = acc;
    }
  }
  return n;
}

namespace {
struct FitCtx {
  const Cons* cons;
  const double* cam_xy;
  double h;
  const double* priors;
  const double* x_pred;
  const double* Linv;
  int nr_rob;
  int eval(const double* s, double* r) const { return rf_residuals(s, *cons, cam_xy, h, priors, x_pred, Linv, r); }
  void weights(const double* r, int n, double* w, double f_scale) const {
    for (int i = 0; i < n; i++) {
      if (i < nr_rob) { double z = r[i] / f_scale; w[i] = 1.0 / std::sqrt(1.0 + z * z); } else w[i] = 1.0;
    }
  }
  double cost(const double* r, int n, double f_scale) const {
    double z1[NRMAX], z2[NRMAX];
    int nr = std::min(nr_rob, n);
    for (int i = 0; i < nr; i++) { double z = r[i] / f_scale; double zz = z * z; z1[i] = std::sqrt(1 + zz) - 1; }
    for (int i = nr; i < n; i++) z2[i - nr] = r[i] * r[i];
    return 2 * f_scale * f_scale * np_sum(z1, nr) + np_sum(z2, n - nr);
  }
  void jac(const double* x, const double* r, int n, double J[NRMAX][6], double eps) const {
    for (int k = 0; k < 6; k++) {
      double xk[6], rk[NRMAX];
      for (int q = 0; q < 6; q++) xk[q] = x[q];
      xk[k] = x[k] + eps;
      eval(xk, rk);
      for (int i = 0; i < n; i++) J[i][k] = (rk[i] - r[i]) / eps;
    }
  }
};

// Levenberg-Marquardt, numeric Jacobian, soft-L1 weights on the first n_robust residuals (rect_fit.solve)
void rf_solve(const FitCtx& F, const double* x0, double* x, double A_out[6][6], double& c_out) {
  const double f_scale = 2.5, eps = 1e-4;
  double lm = 1e-3;
  for (int i = 0; i < 6; i++) x[i] = x0[i];
  double r[NRMAX];
  int n = F.eval(x, r);
  double c = F.cost(r, n, f_scale);
  for (int it = 0; it < 15; it++) {
    double J[NRMAX][6], w[NRMAX];
    F.jac(x, r, n, J, eps);
    F.weights(r, n, w, f_scale);
    double A[36], g[6];
    for (int a = 0; a < 6; a++) {
      for (int b = 0; b < 6; b++) {
        double s = 0.0;
        for (int i = 0; i < n; i++) s = std::fma(J[i][a], J[i][b] * w[i], s);
        A[a * 6 + b] = s;
      }
      double s = 0.0;
      for (int i = 0; i < n; i++) s = std::fma(J[i][a], w[i] * r[i], s);
      g[a] = s;
    }
    double Mx[36], step[6];
    for (int a = 0; a < 6; a++)
      for (int b = 0; b < 6; b++) Mx[a * 6 + b] = A[a * 6 + b] + (a == b ? lm * (A[a * 6 + a] + 1e-9) : 0.0);
    for (int a = 0; a < 6; a++) step[a] = -g[a];
    if (!lu_solve(6, Mx, 1, step)) break;
    double xn[6], rn[NRMAX];
    for (int a = 0; a < 6; a++) xn[a] = x[a] + step[a];
    int nn = F.eval(xn, rn);
    double cn = F.cost(rn, nn, f_scale);
    if (cn < c) {
      for (int a = 0; a < 6; a++) x[a] = xn[a];
      for (int i = 0; i < nn; i++) r[i] = rn[i];
      n = nn;
      c = cn;
      lm *= 0.3;
      double mx = 0.0;
      for (int a = 0; a < 6; a++) mx = std::max(mx, std::fabs(step[a]));
      if (mx < 1e-4) break;
    } else {
      lm *= 10;
      if (lm > 1e6) break;
    }
  }
  double J[NRMAX][6], w[NRMAX];
  F.jac(x, r, n, J, eps);
  F.weights(r, n, w, f_scale);
  for (int a = 0; a < 6; a++)
    for (int b = 0; b < 6; b++) {
      double s = 0.0;
      for (int i = 0; i < n; i++) s = std::fma(J[i][a], J[i][b] * w[i], s);
      A_out[a][b] = s;
    }
  c_out = c;
}
}  // namespace

bool rf_fit(const double kpts[5][3], int cls, const CamGeom& cam, const double box[4], const FitOpts& o, FitResult& out) {
  Cons cons;
  rf_prep(kpts, cam, box, o.sig_scale, cons);
  int nc = 0, nb = 0;
  bool has_c = false;
  for (int i = 0; i < cons.n; i++) {
    nc += cons.c[i].typ == 0;
    nb += cons.c[i].typ == 2;
    has_c = has_c || cons.c[i].typ == 1;
  }
  if (cons.n == 0) return false;
  const double* cam_xy = cam.b;
  double h = cam.h;
  Prior pr = prior_get(o.line2, cls);
  double L0 = pr.L0, W0 = pr.W0, sL = pr.sL, sW = pr.sW;
  if (o.fixed_size) { sL = 0.01; sW = 0.01; }
  double m[2] = {0.0, 0.0};
  for (int i = 0; i < cons.n; i++) { m[0] += cons.c[i].g[0]; m[1] += cons.c[i].g[1]; }
  m[0] /= cons.n;
  m[1] /= cons.n;
  double sdh = o.free_dh ? sig_dh(std::hypot(m[0] - cam_xy[0], m[1] - cam_xy[1]), 1.0) : 1e-3;
  double dh0 = 0.0;
  double Linv[36];
  double priors[6] = {L0, W0, sL, sW, dh0, sdh};
  bool use_priors = true;
  if (o.x_pred) {
    double ev[6], V[36];
    eigh(6, o.P_pred, ev, V);
    for (int a = 0; a < 6; a++) {
      double sq = std::sqrt(std::max(ev[a], 1e-10));
      for (int b = 0; b < 6; b++) Linv[a * 6 + b] = V[b * 6 + a] / sq;  // (V / sqrt(max(ev, 1e-10))).T
    }
    use_priors = false;
  } else if (nc + nb < 2 && !(nc + nb == 1 && has_c)) {
    return false;
  }
  int n_rob = 0;
  for (int i = 0; i < cons.n; i++) n_rob += (cons.c[i].typ != 2) ? 2 : 1;
  FitCtx F{&cons, cam_xy, h, use_priors ? priors : nullptr, o.x_pred, o.x_pred ? Linv : nullptr, n_rob};
  double starts[4][6];
  int ns = 0;
  if (o.x_pred) {
    for (int i = 0; i < 6; i++) starts[0][i] = o.x_pred[i];
    ns = 1;
  } else if (o.has_init) {
    double s0[6] = {o.init[0], o.init[1], o.init[2], L0, W0, dh0};
    for (int i = 0; i < 6; i++) starts[0][i] = s0[i];
    ns = 1;
  } else {
    int cs[5], ncs = 0;
    for (int i = 0; i < cons.n; i++)
      if (cons.c[i].typ == 0) cs[ncs++] = i;
    if (ncs >= 2) {
      const Constraint &ca = cons.c[cs[0]], &cb = cons.c[cs[1]];
      int i = ca.j, j = cb.j;
      double T[4][2];
      for (int q = 0; q < 4; q++) { T[q][0] = SIGNS[q][0] * (L0 / 2); T[q][1] = SIGNS[q][1] * (W0 / 2); }
      double dt[2] = {T[j][0] - T[i][0], T[j][1] - T[i][1]};
      double d[2] = {cb.g[0] - ca.g[0], cb.g[1] - ca.g[1]};
      double s0[6] = {m[0], m[1], std::atan2(d[1], d[0]) - std::atan2(dt[1], dt[0]), L0, W0, dh0};
      for (int q = 0; q < 6; q++) starts[0][q] = s0[q];
      ns = 1;
    } else {
      const double ths[4] = {0.0, PI / 2, PI, -PI / 2};
      for (int k = 0; k < 4; k++) {
        double s0[6] = {m[0], m[1], ths[k], L0, W0, dh0};
        for (int q = 0; q < 6; q++) starts[k][q] = s0[q];
      }
      ns = 4;
    }
  }
  bool have = false;
  double bs[6], bA[6][6], bc = 0.0;
  for (int k = 0; k < ns; k++) {
    double s[6], A[6][6], c;
    rf_solve(F, starts[k], s, A, c);
    if (!have || c < bc) {
      have = true;
      bc = c;
      for (int i = 0; i < 6; i++) bs[i] = s[i];
      for (int i = 0; i < 6; i++)
        for (int j = 0; j < 6; j++) bA[i][j] = A[i][j];
    }
  }
  for (int i = 0; i < 6; i++) out.s[i] = bs[i];
  out.s[2] = wrap_pi(out.s[2]);
  out.s[3] = std::max(out.s[3], 1.0);
  out.s[4] = std::max(out.s[4], 0.5);
  for (int i = 0; i < 6; i++)
    for (int j = 0; j < 6; j++) out.info[i][j] = bA[i][j];
  out.cost = bc;
  out.n_corner = nc;
  out.n_border = nb;
  out.centre = has_c;
  return true;
}

// ================================================================================================ rect_kf.py
static const double RK_SIG_A = 2.0, RK_SIG_V0 = 10.0, RK_Q_POS = 0.05, RK_Q_SIZE = 0.01, RK_TAU_DH = 3.0;

void RectKF::init(const double s6[6], const double P6[6][6], double v0) {
  for (int i = 0; i < 6; i++) x[i] = s6[i];
  x[6] = v0;
  for (int i = 0; i < 7; i++)
    for (int j = 0; j < 7; j++) P[i][j] = 0.0;
  for (int i = 0; i < 6; i++)
    for (int j = 0; j < 6; j++) P[i][j] = P6[i][j];
  P[6][6] = RK_SIG_V0 * RK_SIG_V0;
  n = 1;
}

static void rk_f(const double x[7], double dt, const double d[2], double dpsi, double y[7]) {
  double c = std::cos(-dpsi), s = std::sin(-dpsi);
  double v = x[6] * dt;
  double q[2] = {(x[0] + v * std::cos(x[2])) - d[0], (x[1] + v * std::sin(x[2])) - d[1]};
  for (int i = 0; i < 7; i++) y[i] = x[i];
  y[0] = c * q[0] - s * q[1];
  y[1] = s * q[0] + c * q[1];
  y[2] = x[2] - dpsi;
  y[5] = x[5] * std::exp(-dt / RK_TAU_DH);
}

void RectKF::predict(double dt, const double d[2], double dpsi, const RectKFConfigI& cfg) {
  if (dt <= 0) return;
  double x0[7], y0[7];
  for (int i = 0; i < 7; i++) x0[i] = x[i];
  rk_f(x0, dt, d, dpsi, y0);
  Mat<7, 7> F, Pm;
  for (int k = 0; k < 7; k++) {
    double e[7], yk[7];
    for (int i = 0; i < 7; i++) e[i] = x0[i] + (i == k ? 1e-5 : 0.0);
    rk_f(e, dt, d, dpsi, yk);
    for (int i = 0; i < 7; i++) F.a[i][k] = (yk[i] - y0[i]) / 1e-5;
  }
  for (int i = 0; i < 7; i++)
    for (int j = 0; j < 7; j++) Pm.a[i][j] = P[i][j];
  Mat<7, 7> Pn = mm(mm(F, Pm), tr(F));
  double v = std::fabs(x0[6]);
  double sw = std::min(0.25, 0.02 + 0.02 * v);
  double a = std::exp(-dt / RK_TAU_DH);
  double r = std::hypot(y0[0], y0[1]);
  Pn.a[0][0] += RK_Q_POS * RK_Q_POS * dt;
  Pn.a[1][1] += RK_Q_POS * RK_Q_POS * dt;
  // heading and speed random walks, exactly discretised with their coupling into the position (S4 / S5)
  const double psi = y0[2];
  const double u[2] = {std::cos(psi), std::sin(psi)};
  const double nn[2] = {-std::sin(psi), std::cos(psi)};
  const double vs = x0[6];
  const double q_psi = sw * sw * NOISE_REF_S;
  const double dt2 = std::pow(dt, 2.0), dt3 = std::pow(dt, 3.0);
  Pn.a[2][2] += q_psi * dt;
  const double cps = vs * q_psi * dt2 / 2.0;
  for (int i = 0; i < 2; i++) {
    Pn.a[i][2] += nn[i] * cps;
    Pn.a[2][i] += nn[i] * cps;
  }
  const double cpp = vs * vs * q_psi * dt3 / 3.0;
  for (int i = 0; i < 2; i++)
    for (int j = 0; j < 2; j++) Pn.a[i][j] += (nn[i] * nn[j]) * cpp;
  if (!cfg.fixed_size) {
    Pn.a[3][3] += RK_Q_SIZE * RK_Q_SIZE * dt;
    Pn.a[4][4] += RK_Q_SIZE * RK_Q_SIZE * dt;
  }
  if (!cfg.no_dh) {
    double sd = sig_dh(r, 1.0);
    Pn.a[5][5] += sd * sd * (1 - a * a);
  }
  const double q_v = RK_SIG_A * RK_SIG_A * NOISE_REF_S;
  Pn.a[6][6] += q_v * dt;
  const double cvs = q_v * dt2 / 2.0, cvp = q_v * dt3 / 3.0;
  for (int i = 0; i < 2; i++) {
    Pn.a[i][6] += u[i] * cvs;
    Pn.a[6][i] += u[i] * cvs;
  }
  for (int i = 0; i < 2; i++)
    for (int j = 0; j < 2; j++) Pn.a[i][j] += (u[i] * u[j]) * cvp;
  for (int i = 0; i < 7; i++) x[i] = y0[i];
  for (int i = 0; i < 7; i++)
    for (int j = 0; j < 7; j++) P[i][j] = Pn.a[i][j];
  x[2] = wrap_pi(x[2]);
}

void RectKF::unpredict(double dt, const double d[2], double dpsi, const RectKFConfigI& cfg) {
  if (dt <= 0) return;
  const double c = std::cos(dpsi), s = std::sin(dpsi);
  const double q[2] = {c * x[0] - s * x[1], s * x[0] + c * x[1]};
  const double psi = x[2] + dpsi;
  double xm[7];
  for (int i = 0; i < 7; i++) xm[i] = x[i];
  xm[0] = (q[0] + d[0]) - x[6] * dt * std::cos(psi);
  xm[1] = (q[1] + d[1]) - x[6] * dt * std::sin(psi);
  xm[2] = wrap_pi(psi);
  xm[5] = x[5] / std::exp(-dt / RK_TAU_DH);
  Mat<7, 7> F, Fi, Pc;
  double y0[7];
  rk_f(xm, dt, d, dpsi, y0);
  for (int k = 0; k < 7; k++) {
    double e[7], yk[7];
    for (int i = 0; i < 7; i++) e[i] = xm[i] + (i == k ? 1e-5 : 0.0);
    rk_f(e, dt, d, dpsi, yk);
    for (int i = 0; i < 7; i++) F.a[i][k] = (yk[i] - y0[i]) / 1e-5;
  }
  if (!inv(F, Fi)) return;
  for (int i = 0; i < 7; i++)
    for (int j = 0; j < 7; j++) Pc.a[i][j] = P[i][j];
  Mat<7, 7> Pf = mm(mm(Fi, Pc), tr(Fi));
  RectKF tmp = *this;
  for (int i = 0; i < 7; i++) tmp.x[i] = xm[i];
  for (int i = 0; i < 7; i++)
    for (int j = 0; j < 7; j++) tmp.P[i][j] = Pf.a[i][j];
  tmp.predict(dt, d, dpsi, cfg);
  Mat<7, 7> Pt;
  for (int i = 0; i < 7; i++)
    for (int j = 0; j < 7; j++) Pt.a[i][j] = tmp.P[i][j];
  Mat<7, 7> Q = Pt - mm(mm(F, Pf), tr(F));
  double out[7][7];
  retro_cov<7>(Fi, Pc, Pf, Q, out);
  for (int i = 0; i < 7; i++) x[i] = xm[i];
  for (int i = 0; i < 7; i++)
    for (int j = 0; j < 7; j++) P[i][j] = out[i][j];
}

bool rf_cov_ok(const double P[6][6], const double s[6]) {
  double L[6][6];
  for (int i = 0; i < 6; i++)
    for (int j = 0; j < 6; j++) L[i][j] = 0.0;
  for (int j = 0; j < 6; j++) {
    double d = P[j][j];
    for (int k = 0; k < j; k++) d -= L[j][k] * L[j][k];
    if (!(d > 0.0)) return false;
    L[j][j] = std::sqrt(d);
    for (int i = j + 1; i < 6; i++) {
      double t = P[i][j];
      for (int k = 0; k < j; k++) t -= L[i][k] * L[j][k];
      L[i][j] = t / L[j][j];
    }
  }
  double r2 = s[0] * s[0] + s[1] * s[1];
  double tr = P[0][0] + P[1][1] + P[2][2];
  return tr <= std::max(100.0, r2);
}

bool RectKF::update(const double kpts[5][3], int cls, const CamGeom& cam, const double box[4], const RectKFConfigI& cfg, bool line2) {
  double Pp[6][6], xp[6];
  for (int i = 0; i < 6; i++) {
    xp[i] = x[i];
    for (int j = 0; j < 6; j++) Pp[i][j] = P[i][j];
  }
  if (cfg.size_anchor > 0) {
    Prior pr = prior_get(line2, cls);
    const int idx[2] = {3, 4};
    const double m0s[2] = {pr.L0, pr.W0}, s0s[2] = {pr.sL, pr.sW};
    for (int q = 0; q < 2; q++) {
      int i = idx[q];
      double sq = s0s[q] / cfg.size_anchor;
      double r_ = sq * sq;
      double k_[6], row[6];
      for (int a = 0; a < 6; a++) k_[a] = Pp[a][i] / (Pp[i][i] + r_);
      double dm = m0s[q] - xp[i];
      for (int a = 0; a < 6; a++) xp[a] = xp[a] + k_[a] * dm;
      for (int b = 0; b < 6; b++) row[b] = Pp[i][b];
      for (int a = 0; a < 6; a++)
        for (int b = 0; b < 6; b++) Pp[a][b] = Pp[a][b] - k_[a] * row[b];
    }
    for (int i = 0; i < 6; i++) {
      x[i] = xp[i];
      for (int j = 0; j < 6; j++) P[i][j] = Pp[i][j];
    }
  }
  FitOpts o;
  o.x_pred = xp;
  double Pflat[36];
  for (int i = 0; i < 6; i++)
    for (int j = 0; j < 6; j++) Pflat[i * 6 + j] = Pp[i][j];
  o.P_pred = Pflat;
  o.sig_scale = cfg.sig_scale;
  o.line2 = line2;
  FitResult f;
  if (!rf_fit(kpts, cls, cam, box, o, f)) return false;
  Mat<6, 6> info, Pa;
  for (int i = 0; i < 6; i++)
    for (int j = 0; j < 6; j++) info.a[i][j] = f.info[i][j];
  if (!inv<6>(info, Pa)) return false;
  if (!rf_cov_ok(Pa.a, f.s)) return false;  // singular fit (border-only view): no update, the prediction stands
  double Paa[36], col[6], Cg[6];
  for (int i = 0; i < 6; i++) {
    col[i] = P[i][6];
    for (int j = 0; j < 6; j++) Paa[i * 6 + j] = P[i][j];
  }
  if (!solve_vec(6, Paa, col, Cg)) return false;
  double da[6];
  for (int i = 0; i < 6; i++) da[i] = f.s[i] - x[i];
  da[2] = wrap_pi(da[2]);
  x[6] += dot(Cg, da, 6);
  Mat<6, 6> diff;
  for (int i = 0; i < 6; i++)
    for (int j = 0; j < 6; j++) diff.a[i][j] = P[i][j] - Pa.a[i][j];
  double t1[6];
  vm(Cg, diff, t1);
  double Pbb = P[6][6] - dot(t1, Cg, 6);
  double Pba[6];
  mv(Pa, Cg, Pba);
  for (int i = 0; i < 6; i++) x[i] = f.s[i];
  for (int i = 0; i < 6; i++)
    for (int j = 0; j < 6; j++) P[i][j] = Pa.a[i][j];
  for (int i = 0; i < 6; i++) { P[i][6] = Pba[i]; P[6][i] = Pba[i]; }
  P[6][6] = std::max(Pbb, 1e-4);
  x[3] = std::max(x[3], 1.0);
  x[4] = std::max(x[4], 0.5);
  n++;
  return true;
}

}  // namespace pt
