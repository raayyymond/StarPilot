// Ports of track/geometry.py, track/ego.py, track/views.py and the EgoMotion class of track/kalman.py.
#include "internal.hpp"

namespace pt {

// ================================================================================================ geometry.py
void rect_corners(const double p[2], double yaw, double w, double l, double C[4][2]) {
  double c = std::cos(yaw), s = std::sin(yaw);
  double f[2] = {c, s}, lft[2] = {-s, c};
  for (int k = 0; k < 2; k++) {
    double A = (f[k] * l) / 2, B = (lft[k] * w) / 2;
    C[0][k] = (p[k] + A) + B;
    C[1][k] = (p[k] + A) - B;
    C[2][k] = (p[k] - A) - B;
    C[3][k] = (p[k] - A) + B;
  }
}

// convex polygon vs axis-aligned rectangle: separating-axis test
bool overlap_axis_rect(const double poly[4][2], double x0, double x1, double y0, double y1) {
  Mat<4, 2> Pm, Zm;
  for (int i = 0; i < 4; i++) { Pm.a[i][0] = poly[i][0]; Pm.a[i][1] = poly[i][1]; }
  const double Z[4][2] = {{x0, y0}, {x1, y0}, {x1, y1}, {x0, y1}};
  for (int i = 0; i < 4; i++) { Zm.a[i][0] = Z[i][0]; Zm.a[i][1] = Z[i][1]; }
  for (int pass = 0; pass < 2; pass++) {
    const Mat<4, 2>& A = pass == 0 ? Pm : Zm;
    const Mat<4, 2>& B = pass == 0 ? Zm : Pm;
    for (int i = 0; i < 4; i++) {
      double e[2] = {A.a[(i + 1) % 4][0] - A.a[i][0], A.a[(i + 1) % 4][1] - A.a[i][1]};
      double ax[2] = {-e[1], e[0]};
      double a[4], b[4];
      mv(A, ax, a);
      mv(B, ax, b);
      double amax = a[0], amin = a[0], bmax = b[0], bmin = b[0];
      for (int k = 1; k < 4; k++) {
        amax = std::max(amax, a[k]); amin = std::min(amin, a[k]);
        bmax = std::max(bmax, b[k]); bmin = std::min(bmin, b[k]);
      }
      if (amax < bmin || bmax < amin) return false;
    }
  }
  return true;
}

double rect_gap(const double p[2], double yaw, double w, double l, double q[2]) {
  double c = std::cos(yaw), sn = std::sin(yaw);
  double d[2] = {-p[0], -p[1]};
  double lx = c * d[0] + sn * d[1], ly = -sn * d[0] + c * d[1];
  double qx = std::min(std::max(lx, -l / 2), l / 2), qy = std::min(std::max(ly, -w / 2), w / 2);
  q[0] = p[0] + (c * qx - sn * qy);
  q[1] = p[1] + (sn * qx + c * qy);
  return std::hypot(q[0], q[1]);
}

// ================================================================================================ 3x3 helpers
void inv3(const double A[3][3], double out[3][3]) {
  Mat<3, 3> a, o;
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++) a.a[i][j] = A[i][j];
  if (!inv<3>(a, o)) o = zeros<3, 3>();
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++) out[i][j] = o.a[i][j];
}

void mul3(const double A[3][3], const double B[3][3], double out[3][3]) {
  Mat<3, 3> a, b;
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++) { a.a[i][j] = A[i][j]; b.a[i][j] = B[i][j]; }
  Mat<3, 3> o = mm(a, b);
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++) out[i][j] = o.a[i][j];
}

// ================================================================================================ kalman.EgoMotion
static const double SIG_YAW_RATE_DEFAULT = 0.3 * (PI / 180.0);  // math.radians(0.3)

void EgoMotion::set(double dt_, double dx_, double dy_, double dpsi_, bool has_speed, double speed_, bool has_yr, double yr_) {
  dt = dt_; dx = dx_; dy = dy_; dpsi = dpsi_;
  if (!has_speed && dt > 0) speed = std::hypot(dx, dy) / dt; else speed = has_speed ? (speed_ != 0.0 ? speed_ : 0.0) : 0.0;
  if (!has_yr && dt > 0) yaw_rate = dpsi / dt; else yaw_rate = has_yr ? (yr_ != 0.0 ? yr_ : 0.0) : 0.0;
  double sd = std::max(0.1, 0.01 * speed);
  q_d = std::pow(sd, 2.0) * NOISE_REF_S;
  q_e = std::pow(SIG_YAW_RATE_DEFAULT, 2.0) * NOISE_REF_S;
}

EgoMotion EgoMotion::zero() {
  EgoMotion e;
  e.set(0, 0, 0, 0, false, 0, false, 0);
  return e;
}

EgoMotion EgoMotion::from_can_imu(double speed, double yaw_rate, double dt) {
  double dpsi = yaw_rate * dt;
  double s = speed * dt;
  EgoMotion e;
  e.set(dt, s * std::cos(dpsi / 2), s * std::sin(dpsi / 2), dpsi, true, speed, true, yaw_rate);
  return e;
}

// ================================================================================================ ego.py
void EgoTrack::clear() {
  n = 0;
  use_pose = false;
  has_last = false;
  last_t = 0.0;
  dropped = 0;
}

void EgoTrack::add(const pt_ego_sample* s_in, int ns) {
  // sorted by time, stable (Python sorted); a sample not newer than the last one is dropped
  std::vector<const pt_ego_sample*> order(static_cast<size_t>(ns));
  for (int i = 0; i < ns; i++) order[static_cast<size_t>(i)] = &s_in[i];
  std::stable_sort(order.begin(), order.end(), [](const pt_ego_sample* a, const pt_ego_sample* b) { return a->t < b->t; });
  int n0 = n;
  bool any_new = false;
  for (const pt_ego_sample* s : order) {
    if (has_last && s->t <= last_t) continue;
    double x, y, yaw_;
    if (n == 0 && !any_new) {
      if (s->has_pose) { x = s->pose[0]; y = s->pose[1]; yaw_ = s->pose[2]; } else { x = 0.0; y = 0.0; yaw_ = 0.0; }
      use_pose = s->has_pose != 0;
    } else {
      double px = this->x[n - 1], py = this->y[n - 1], pyaw = this->yaw[n - 1], pt_ = this->t[n - 1], pv = this->v[n - 1], pw = this->w[n - 1];
      if (s->has_pose) {
        x = s->pose[0]; y = s->pose[1]; yaw_ = s->pose[2];
        double d = yaw_ - pyaw;
        if (std::fabs(d) > PI) yaw_ -= TWO_PI * std::nearbyint(d / TWO_PI);
      } else {
        double dt = s->t - pt_;
        double dpsi = 0.5 * (pw + s->yaw_rate) * dt;
        double ds = 0.5 * (pv + s->speed) * dt;
        x = px + ds * std::cos(pyaw + 0.5 * dpsi);
        y = py + ds * std::sin(pyaw + 0.5 * dpsi);
        yaw_ = pyaw + dpsi;
      }
    }
    if (n == CAP) {  // capacity exceeded: drop the oldest sample (never reached at <= 300 samples / s)
      std::memmove(&this->t[0], &this->t[1], sizeof(double) * (CAP - 1));
      std::memmove(&this->x[0], &this->x[1], sizeof(double) * (CAP - 1));
      std::memmove(&this->y[0], &this->y[1], sizeof(double) * (CAP - 1));
      std::memmove(&this->yaw[0], &this->yaw[1], sizeof(double) * (CAP - 1));
      std::memmove(&this->v[0], &this->v[1], sizeof(double) * (CAP - 1));
      std::memmove(&this->w[0], &this->w[1], sizeof(double) * (CAP - 1));
      n--;
      dropped++;
    }
    this->x[n] = x; this->y[n] = y; this->yaw[n] = yaw_; this->t[n] = s->t; this->v[n] = s->speed; this->w[n] = s->yaw_rate;
    n++;
    last_t = s->t;
    has_last = true;
    any_new = true;
  }
  (void)n0;
  if (any_new) {
    double lim = this->t[n - 1] - KEEP_S;
    int k = 0;
    while (k < n && !(this->t[k] >= lim)) k++;
    if (k > 0) {
      int m = n - k;
      std::memmove(&this->t[0], &this->t[k], sizeof(double) * m);
      std::memmove(&this->x[0], &this->x[k], sizeof(double) * m);
      std::memmove(&this->y[0], &this->y[k], sizeof(double) * m);
      std::memmove(&this->yaw[0], &this->yaw[k], sizeof(double) * m);
      std::memmove(&this->v[0], &this->v[k], sizeof(double) * m);
      std::memmove(&this->w[0], &this->w[k], sizeof(double) * m);
      n = m;
    }
  }
}

void EgoTrack::at(double t_, double o[2], double& yaw_) const {
  o[0] = np_interp(t_, t, x, n);
  o[1] = np_interp(t_, t, y, n);
  yaw_ = np_interp(t_, t, yaw, n);
}

void EgoTrack::T(double t_, double Tm[3][3]) const {
  double o[2], yw;
  at(t_, o, yw);
  double c = std::cos(yw), s = std::sin(yw);
  Tm[0][0] = c; Tm[0][1] = -s; Tm[0][2] = o[0];
  Tm[1][0] = s; Tm[1][1] = c;  Tm[1][2] = o[1];
  Tm[2][0] = 0; Tm[2][1] = 0;  Tm[2][2] = 1.0;
}

double EgoTrack::integral(const double* arr, double t0, double t1) const {
  static_assert(CAP >= 8, "");
  std::vector<double> ts, ys, terms;
  ts.reserve(static_cast<size_t>(n) + 2);
  ts.push_back(t0);
  for (int i = 0; i < n; i++)
    if (t[i] > t0 && t[i] < t1) ts.push_back(t[i]);
  ts.push_back(t1);
  int m = static_cast<int>(ts.size());
  ys.resize(static_cast<size_t>(m));
  for (int i = 0; i < m; i++) ys[static_cast<size_t>(i)] = np_interp(ts[static_cast<size_t>(i)], t, arr, n);
  terms.resize(static_cast<size_t>(m > 1 ? m - 1 : 0));
  for (int i = 0; i + 1 < m; i++) {
    double d = ts[static_cast<size_t>(i) + 1] - ts[static_cast<size_t>(i)];
    terms[static_cast<size_t>(i)] = d * (ys[static_cast<size_t>(i) + 1] + ys[static_cast<size_t>(i)]) / 2.0;
  }
  return np_sum(terms.data(), m - 1);
}

EgoMotion EgoTrack::motion(double t0, double t1) const {
  double dt = t1 - t0;
  if (use_pose) {
    double T0[3][3], T1[3][3], Ti[3][3], D[3][3];
    T(t0, T0);
    T(t1, T1);
    inv3(T0, Ti);
    mul3(Ti, T1, D);
    EgoMotion e;
    e.set(dt, D[0][2], D[1][2], std::atan2(D[1][0], D[0][0]), false, 0, false, 0);
    return e;
  }
  if (dt <= 0) return EgoMotion::zero();
  double s = integral(v, t0, t1), dpsi = integral(w, t0, t1);
  return EgoMotion::from_can_imu(s / dt, dpsi / dt, dt);
}

// ================================================================================================ views.py
void CamView::at_cycle_end(const double K9[9], const double T12[12], const double D[3][3], double plane_h, int w, int h, bool has_row,
                           double row) {
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++) K[i][j] = K9[i * 3 + j];
  Mat<2, 2> Dr;
  for (int i = 0; i < 2; i++)
    for (int j = 0; j < 2; j++) Dr.a[i][j] = D[i][j];
  Mat<2, 3> top;
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++) R[i][j] = T12[i * 4 + j];
  for (int i = 0; i < 2; i++)
    for (int j = 0; j < 3; j++) top.a[i][j] = R[i][j];
  Mat<2, 3> rot = mm(Dr, top);
  for (int i = 0; i < 2; i++)
    for (int j = 0; j < 3; j++) R[i][j] = rot.a[i][j];
  double tt[2] = {T12[3], T12[7]}, dd[2];
  mv(Dr, tt, dd);
  t[0] = dd[0] + D[0][2];
  t[1] = dd[1] + D[1][2];
  t[2] = T12[11];
  zg = T12[11] - plane_h;
  width = w;
  height = h;
  has_ego_row = has_row;
  ego_row = row;
}

void CamView::to_cam(const double p[2], double P[3]) const {
  double v[3] = {p[0] - t[0], p[1] - t[1], zg - t[2]};
  Mat<3, 3> Rt;
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++) Rt.a[i][j] = R[j][i];
  mv(Rt, v, P);
}

bool fov_test(const CamView* views, int nv, const double p[2]) {
  for (int i = 0; i < nv; i++) {
    const CamView& v = views[i];
    double P[3];
    v.to_cam(p, P);
    if (P[2] < 0.5) continue;
    double u = v.K[0][0] * P[0] / P[2] + v.K[0][2];
    double w = v.K[1][1] * P[1] / P[2] + v.K[1][2];
    if (-100 <= u && u < v.width + 100 && 0 <= w && w < v.height + 40) return true;
  }
  return false;
}

bool vis_test(const CamView* views, int nv, double r_max, double band_top, const double p[2]) {
  for (int i = 0; i < nv; i++) {
    const CamView& v = views[i];
    if (std::hypot(p[0] - v.t[0], p[1] - v.t[1]) > r_max) continue;
    double P[3];
    v.to_cam(p, P);
    if (P[2] < 0.5) continue;
    double u = v.K[0][0] * P[0] / P[2] + v.K[0][2];
    double w = v.K[1][1] * P[1] / P[2] + v.K[1][2];
    double row = v.has_ego_row ? v.ego_row : static_cast<double>(v.height);
    if (0 <= u && u <= v.width - 1 && band_top <= w && w < row) return true;  // the columns project_lines keeps
  }
  return false;
}

}  // namespace pt
