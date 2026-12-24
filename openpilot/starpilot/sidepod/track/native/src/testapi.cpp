// Leaf test ABI (compiled only with -DPODTRACK_TEST_API; not part of the device build).  Every function takes one flat
// double input vector and writes one flat double output vector; the layouts are the single source of truth for
// tests/native_golden/gen_native_goldens.py and tests/test_track_native_leaves.py (documented next to each function).
#ifdef PODTRACK_TEST_API
#include <cstring>

#include "internal.hpp"

using namespace pt;

struct pt_tracker {   // the same definition as capi.cpp
  pt::Core core;
};

#define TAPI extern "C" __attribute__((visibility("default")))

static void load_cam(const double* c, CamGeom& g) {  // K9 n3 h W H M6 b2  (22 values)
  g.init(c, c + 9, c[12], static_cast<int>(c[13]), static_cast<int>(c[14]));
  g.set_vehicle(c + 15, c + 21);
}

static void kp_from(const double* p, double k[5][3]) {
  for (int i = 0; i < 5; i++) for (int j = 0; j < 3; j++) k[i][j] = p[i * 3 + j];
}

// (cam = K9 n3 h W H M6 b2 = 23 values)
// in(47): box4 score cls kpts15 | K9 n3 h W H M6 b2 | kconf use_rect_img want_size
// out(20): ok z2 R4 P3(3) kind has_yaw yaw n_conf clipped plane has_c_size c_size3
TAPI int pt_test_measure(const double* in, double* out) {
  CamGeom g;
  load_cam(in + 21, g);
  double k[5][3];
  kp_from(in + 6, k);
  MeasureOut m;
  std::memset(out, 0, 20 * sizeof(double));
  bool ok = measure(in, in[4], static_cast<int>(in[5]), k, g, in[44], in[45] != 0, in[46] != 0, m);
  out[0] = ok;
  if (!ok) return 0;
  out[1] = m.z[0]; out[2] = m.z[1];
  for (int i = 0; i < 2; i++) for (int j = 0; j < 2; j++) out[3 + i * 2 + j] = m.R[i][j];
  for (int i = 0; i < 3; i++) out[7 + i] = m.P3[i];
  out[10] = m.kind; out[11] = m.has_yaw; out[12] = m.yaw; out[13] = m.n_conf; out[14] = m.clipped; out[15] = m.plane;
  out[16] = m.has_c_size;
  for (int i = 0; i < 3; i++) out[17 + i] = m.c_size[i];
  return 0;
}

// in(94): kpts15 cls box4 | cam23 | has_init init3 fixed_size free_dh has_pred x_pred6 P_pred36 sig_scale line2
// out(47): ok s6 info36 cost n_corner n_border centre
TAPI int pt_test_rf_fit(const double* in, double* out) {
  double k[5][3];
  kp_from(in, k);
  CamGeom g;
  load_cam(in + 20, g);
  FitOpts o;
  const double* q = in + 43;
  o.has_init = q[0] != 0;
  for (int i = 0; i < 3; i++) o.init[i] = q[1 + i];
  o.fixed_size = q[4] != 0;
  o.free_dh = q[5] != 0;
  bool has_pred = q[6] != 0;
  o.x_pred = has_pred ? q + 7 : nullptr;
  o.P_pred = has_pred ? q + 13 : nullptr;
  o.sig_scale = q[49];
  o.line2 = q[50] != 0;
  FitResult f;
  std::memset(out, 0, 47 * sizeof(double));
  bool ok = rf_fit(k, static_cast<int>(in[15]), g, in + 16, o, f);
  out[0] = ok;
  if (!ok) return 0;
  for (int i = 0; i < 6; i++) out[1 + i] = f.s[i];
  for (int i = 0; i < 6; i++) for (int j = 0; j < 6; j++) out[7 + i * 6 + j] = f.info[i][j];
  out[43] = f.cost; out[44] = f.n_corner; out[45] = f.n_border; out[46] = f.centre;
  return 0;
}

// in(104): x7 P49 kpts15 cls box4 cam23 | fixed_size no_dh sig_scale size_anchor | line2     out(57): ok x7 P49
TAPI int pt_test_rectkf_update(const double* in, double* out) {
  RectKF r;
  std::memset(static_cast<void*>(&r), 0, sizeof r);
  for (int i = 0; i < 7; i++) r.x[i] = in[i];
  for (int i = 0; i < 7; i++) for (int j = 0; j < 7; j++) r.P[i][j] = in[7 + i * 7 + j];
  double k[5][3];
  kp_from(in + 56, k);
  CamGeom g;
  load_cam(in + 76, g);
  RectKFConfigI c{in[99] != 0, in[100] != 0, in[101], in[102]};
  bool ok = r.update(k, static_cast<int>(in[71]), g, in + 72, c, in[103] != 0);
  out[0] = ok;
  for (int i = 0; i < 7; i++) out[1 + i] = r.x[i];
  for (int i = 0; i < 7; i++) for (int j = 0; j < 7; j++) out[8 + i * 7 + j] = r.P[i][j];
  return 0;
}

// in(40): cls x5 P25 q_scale ego8(dt dx dy dpsi speed yaw_rate q_d q_e) | out(30): x5 P25
TAPI int pt_test_kf_predict(const double* in, double* out) {
  KF kf;
  std::memset(static_cast<void*>(&kf), 0, sizeof kf);
  kf.cls = static_cast<int>(in[0]);
  for (int i = 0; i < 5; i++) kf.x[i] = in[1 + i];
  for (int i = 0; i < 5; i++) for (int j = 0; j < 5; j++) kf.P[i][j] = in[6 + i * 5 + j];
  kf.q_scale = in[31];
  EgoMotion e;
  e.dt = in[32]; e.dx = in[33]; e.dy = in[34]; e.dpsi = in[35]; e.speed = in[36]; e.yaw_rate = in[37]; e.q_d = in[38]; e.q_e = in[39];
  kf.predict(e);
  for (int i = 0; i < 5; i++) out[i] = kf.x[i];
  for (int i = 0; i < 5; i++) for (int j = 0; j < 5; j++) out[5 + i * 5 + j] = kf.P[i][j];
  return 0;
}

// in(40): cls x5 P25 z2 R4 hb2 floor   | out(31): x5 P25 d2
TAPI int pt_test_kf_update(const double* in, double* out) {
  KF kf;
  std::memset(static_cast<void*>(&kf), 0, sizeof kf);
  kf.cls = static_cast<int>(in[0]);
  for (int i = 0; i < 5; i++) kf.x[i] = in[1 + i];
  for (int i = 0; i < 5; i++) for (int j = 0; j < 5; j++) kf.P[i][j] = in[6 + i * 5 + j];
  double R[2][2] = {{in[33], in[34]}, {in[35], in[36]}};
  double d2 = kf.update(in + 31, R, in + 37, in[39]);
  for (int i = 0; i < 5; i++) out[i] = kf.x[i];
  for (int i = 0; i < 5; i++) for (int j = 0; j < 5; j++) out[5 + i * 5 + j] = kf.P[i][j];
  out[30] = d2;
  return 0;
}

// in(30): n0_3 h rt3 fw3 w3 P9 omega2 has_t t | op arg(t or c3)   op: 0 predict(arg0), 1 observe(arg0..2)
// layout: [0:3]n0 [3]h [4:7]rt [7:10]fw [10:13]w [13:22]P [22:24]omega [24]has_t [25]t [26]op [27:30]arg    out(13): ok w3 P9
TAPI int pt_test_plane(const double* in, double* out) {
  CamPlaneEstimator e;
  e.init(in, in[3], in + 4, in + 7);
  for (int i = 0; i < 3; i++) e.w[i] = in[10 + i];
  for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) e.P[i][j] = in[13 + i * 3 + j];
  e.omega_imu[0] = in[22]; e.omega_imu[1] = in[23];
  e.has_t = in[24] != 0;
  e.t = in[25];
  bool ok = true;
  if (in[26] == 0) e.predict(in[27]);
  else ok = e.observe(in + 27);
  out[0] = ok;
  for (int i = 0; i < 3; i++) out[1 + i] = e.w[i];
  for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) out[4 + i * 3 + j] = e.P[i][j];
  return 0;
}

// in(33): has_rect rect7 rect_P9 P2(4) x4 has_yaw yaw cls x0 x1 y0 y1 scale | out(1): p
TAPI int pt_test_p_overlap(const double* in, double* out) {
  OutRec o;
  std::memset(static_cast<void*>(&o), 0, sizeof o);
  o.has_rect = in[0] != 0;
  for (int i = 0; i < 7; i++) o.rect[i] = in[1 + i];
  for (int i = 0; i < 9; i++) o.rect_P[i] = in[8 + i];
  for (int i = 0; i < 4; i++) o.P2[i] = in[17 + i];
  for (int i = 0; i < 4; i++) o.x[i] = in[21 + i];
  o.has_yaw = in[25] != 0;
  o.yaw = in[26];
  o.cls = static_cast<int>(in[27]);
  out[0] = p_overlap(o, in[28], in[29], in[30], in[31], in[32]);
  return 0;
}

// rect_fit.cov_ok: in(42): P6x6 row-major (36) s6 | out(1): ok (1 = a rectangle filter may start / update from this covariance)
TAPI int pt_test_cov_ok(const double* in, double* out) {
  double P[6][6];
  for (int i = 0; i < 36; i++) P[i / 6][i % 6] = in[i];
  out[0] = rf_cov_ok(P, in + 36) ? 1.0 : 0.0;
  return 0;
}

// in(35): P5x5 (25) R_last4 | OUT_VEL_SCALE OUT_POS_FLOOR (+ pad) | out(16): P4
TAPI int pt_test_published_cov(const double* in, double* out) {
  pt_config cfg;
  pt_config_default(&cfg);
  cfg.params.OUT_VEL_SCALE = in[29];
  cfg.params.OUT_POS_FLOOR = in[30];
  RectTracker rt;
  rt.init(&cfg.params, &cfg.rect);
  Track trk;
  std::memset(static_cast<void*>(&trk), 0, sizeof trk);
  for (int i = 0; i < 5; i++) for (int j = 0; j < 5; j++) trk.kf.P[i][j] = in[i * 5 + j];
  for (int i = 0; i < 2; i++) for (int j = 0; j < 2; j++) trk.R_last[i][j] = in[25 + i * 2 + j];
  double P4[4][4];
  rt.published_cov(trk, P4);
  for (int i = 0; i < 4; i++) for (int j = 0; j < 4; j++) out[i * 4 + j] = P4[i][j];
  return 0;
}

// K2 (RectTracker::tie): in(86): kf.x5 kf.P5x5 rect.x7 rect.P7x7 | out(87): ok kf.x5 kf.P5x5 rect.x7 rect.P7x7 (the state after the tie; unchanged when ok = 0)
TAPI int pt_test_tie(const double* in, double* out) {
  pt_config cfg;
  pt_config_default(&cfg);
  RectTracker rt;
  rt.init(&cfg.params, &cfg.rect);
  Track trk;
  std::memset(static_cast<void*>(&trk), 0, sizeof trk);
  for (int i = 0; i < 5; i++) trk.kf.x[i] = in[i];
  for (int i = 0; i < 5; i++) for (int j = 0; j < 5; j++) trk.kf.P[i][j] = in[5 + i * 5 + j];
  for (int i = 0; i < 7; i++) trk.rect.x[i] = in[30 + i];
  for (int i = 0; i < 7; i++) for (int j = 0; j < 7; j++) trk.rect.P[i][j] = in[37 + i * 7 + j];
  trk.has_rect = true;
  trk.state = ST_COAST;
  const double before = rt.stat_val[S_rect_tie];
  rt.tie(trk);
  out[0] = rt.stat_val[S_rect_tie] > before ? 1.0 : 0.0;
  for (int i = 0; i < 5; i++) out[1 + i] = trk.kf.x[i];
  for (int i = 0; i < 5; i++) for (int j = 0; j < 5; j++) out[6 + i * 5 + j] = trk.kf.P[i][j];
  for (int i = 0; i < 7; i++) out[31 + i] = trk.rect.x[i];
  for (int i = 0; i < 7; i++) for (int j = 0; j < 7; j++) out[38 + i * 7 + j] = trk.rect.P[i][j];
  return 0;
}

// lanes.resample: in(1 + 3n + 1 + m): n xn yn vn m xt | out(m): y  (n, m <= PT_MAX_STATIONS)
TAPI int pt_test_resample(const double* in, double* out) {
  const int n = static_cast<int>(in[0]);
  const double* xn = in + 1;
  const int m = static_cast<int>(in[1 + 3 * n]);
  resample(xn, xn + n, xn + 2 * n, n, in + 2 + 3 * n, m, out);
  return 0;
}

// MapR.predict on one boundary with 1 m stations (as the edge map): in(5 + 3n): nominal dx dy dpsi n, then y var nhit (n = 61 each)
// out(3n + 1): y var nhit bad_lines
TAPI int pt_test_map_predict(const double* in, double* out) {
  MapR m;
  const double nom[1] = {in[0]};
  if (!m.init(1, nom, 3, 0.01, false, 1.0, true, 8.0, 2.0) || static_cast<int>(in[4]) != m.ns) return -1;
  const int n = m.ns;
  for (int i = 0; i < n; i++) {
    m.y[0][i] = in[5 + i];
    m.var[0][i] = in[5 + n + i];
    m.nhit[0][i] = in[5 + 2 * n + i];
  }
  m.predict(in[1], in[2], in[3]);
  for (int i = 0; i < n; i++) {
    out[i] = m.y[0][i];
    out[n + i] = m.var[0][i];
    out[2 * n + i] = m.nhit[0][i];
  }
  out[3 * n] = m.bad_lines;
  return 0;
}

// linear algebra call sites.  op 0 eigh(n=2|6): in n, A(n*n) -> out ev(n) V(n*n)   op 1 cholesky3: A9 -> ok L9
// op 2 inv: n A -> ok X(n*n)    op 3 solve: n A(n*n) b(n) -> ok x(n)
TAPI int pt_test_linalg(int op, int n, const double* A, const double* b, double* out) {
  switch (op) {
    case 0: eigh(n, A, out, out + n); return 0;
    case 1: {
      double a[3][3], l[3][3];
      for (int i = 0; i < 9; i++) a[i / 3][i % 3] = A[i];
      bool ok = cholesky3(a, l);
      out[0] = ok;
      for (int i = 0; i < 9; i++) out[1 + i] = l[i / 3][i % 3];
      return 0;
    }
    case 2: {
      double W[100], X[100];
      std::memcpy(W, A, sizeof(double) * static_cast<size_t>(n * n));
      for (int i = 0; i < n * n; i++) X[i] = (i / n == i % n) ? 1.0 : 0.0;
      bool ok = lu_solve(n, W, n, X);
      out[0] = ok;
      for (int i = 0; i < n * n; i++) out[1 + i] = X[i];
      return 0;
    }
    case 3: {
      bool ok = solve_vec(n, A, b, out + 1);
      out[0] = ok;
      return 0;
    }
    default: return -1;
  }
}
// The near-edge rules on hand-made inputs (tests/test_track_nearedge.py), in the tracker's own NearEdges state; read back with pt_get_near.
TAPI int pt_test_near_picture(pt_tracker* tr, double t, int side, const double* xy, int n) {
  if (!tr) return 0;
  tr->core.near.add_picture(t, side, std::vector<double>(xy, xy + 2 * n));
  return 1;
}

// T9: the pose (NULL: no ego).  xs / y_left / var_left / y_right / var_right: ns stations (ns = 0: no edge state).
// body3: rear, front, half width.  h2 / has_h2: lens height of the left / right side.
TAPI int pt_test_near_eval(pt_tracker* tr, double t, const double* T9, int ns, const double* xs, const double* yl, const double* vl,
                           const double* yr, const double* vr, const double* body3, const double* h2, const int* has_h2) {
  if (!tr || ns < 0 || ns > PT_MAX_STATIONS) return 0;
  MapR m;
  m.ns = ns;
  for (int i = 0; i < ns; i++) {
    m.XS[i] = xs[i];
    m.y[0][i] = yl[i]; m.var[0][i] = vl[i];
    m.y[1][i] = yr[i]; m.var[1][i] = vr[i];
  }
  double T[3][3];
  if (T9) std::memcpy(T, T9, sizeof T);
  pt_zone_config zc = tr->core.cfg.zone;
  zc.ego_rear = body3[0];
  zc.ego_front = body3[1];
  zc.ego_half_width = body3[2];
  const bool has[2] = {has_h2[0] != 0, has_h2[1] != 0};
  tr->core.near.evaluate(t, T9 ? T : nullptr, ns ? &m : nullptr, zc, h2, has);
  return 1;
}

#endif  // PODTRACK_TEST_API
