// Ports of track/kalman.py (per-object Kalman filter), track/tracker.py (multi-object tracker) and
// track/rect_tracker.py (rectangle-space association, track-owned size class, two-wheeler line state).
#include <cstdio>
#include <cstdlib>
#include <numeric>

#include "internal.hpp"

namespace pt {

// ================================================================================================ kalman.py
static const double ACC_LIMITS[5][2] = {{4.0, 3.0}, {2.5, 2.0}, {4.0, 3.0}, {2.0, 2.0}, {4.0, 3.0}};
static const double VMAX[5] = {60.0, 40.0, 40.0, 4.0, 40.0};
static const double HIGHWAY = 20.0, LAT_HIGHWAY = 1.5, B_TAU = 3.0;

double acc_limit_lon(int cls) { return (cls >= 0 && cls <= 4) ? ACC_LIMITS[cls][0] : 4.0; }
static double acc_limit_lat(int cls) { return (cls >= 0 && cls <= 4) ? ACC_LIMITS[cls][1] : 3.0; }
static double vmax_of(int cls) { return (cls >= 0 && cls <= 4) ? VMAX[cls] : 60.0; }

// kalman.py has its OWN B_SIGMA (0.5 deg); measurement.py (plane-bias coefficient of the noise fit) has another: B_SIGMA in measure.cpp
static const double KB_SIGMA = 0.009;

static inline void solve2(const double S[2][2], const double y[2], double out[2]) {
  double det = S[0][0] * S[1][1] - S[0][1] * S[1][0];
  out[0] = (S[1][1] * y[0] - S[0][1] * y[1]) / det;
  out[1] = (-S[1][0] * y[0] + S[0][0] * y[1]) / det;
}
static inline void inv2(const double S[2][2], double out[2][2]) {
  double det = S[0][0] * S[1][1] - S[0][1] * S[1][0];
  out[0][0] = S[1][1] / det; out[0][1] = -S[0][1] / det;
  out[1][0] = -S[1][0] / det; out[1][1] = S[0][0] / det;
}

void bias_col(const double p[2], const double cam_v[2], double h, double out[2]) {
  double d[2] = {p[0] - cam_v[0], p[1] - cam_v[1]};
  double r = std::hypot(d[0], d[1]);
  if (r < 1e-3) { out[0] = out[1] = 0.0; return; }
  out[0] = d[0] * (r / h);
  out[1] = d[1] * (r / h);
}

void KF::init(const double z[2], const double R[2][2], const double hb[2], int cls_, const double v0[2], const double sig_v0[2]) {
  cls = cls_;
  for (int i = 0; i < 5; i++) {
    x[i] = 0.0;
    for (int j = 0; j < 5; j++) P[i][j] = 0.0;
  }
  x[0] = z[0]; x[1] = z[1];
  if (v0) { x[2] = v0[0]; x[3] = v0[1]; }
  double sb2 = KB_SIGMA * KB_SIGMA;
  for (int i = 0; i < 2; i++)
    for (int j = 0; j < 2; j++) P[i][j] = R[i][j] + sb2 * (hb[i] * hb[j]);
  for (int i = 0; i < 2; i++) { P[i][4] = -sb2 * hb[i]; P[4][i] = -sb2 * hb[i]; }
  P[2][2] = sig_v0[0] * sig_v0[0];
  P[3][3] = sig_v0[1] * sig_v0[1];
  P[4][4] = sb2;
  src = -1;
  q_scale = 1.0;
}

void KF::reset_bias() {
  x[4] = 0.0;
  for (int j = 0; j < 5; j++) { P[4][j] = 0.0; P[j][4] = 0.0; }
  P[4][4] = KB_SIGMA * KB_SIGMA;
}

void KF::acc_sigma(double& lon, double& lat, double& sp) const {
  lon = acc_limit_lon(cls);
  lat = acc_limit_lat(cls);
  sp = std::hypot(x[2], x[3]);
  if (sp > HIGHWAY) lat = std::min(lat, LAT_HIGHWAY);
  lon = lon / 2;
  lat = lat / 2;
}

void KF::sa_matrix(double Sa_out[2][2]) const {
  double slon, slat, sp;
  acc_sigma(slon, slat, sp);
  Mat<2, 2> Sa;
  if (sp > 2.0 && P[2][2] + P[3][3] < 4.0) {
    double h = std::atan2(x[3], x[2]);
    double c = std::cos(h), s = std::sin(h);
    Mat<2, 2> Rh, D = zeros<2, 2>();
    Rh.a[0][0] = c; Rh.a[0][1] = -s; Rh.a[1][0] = s; Rh.a[1][1] = c;
    D.a[0][0] = slon * slon;
    D.a[1][1] = slat * slat;
    Sa = mm(mm(Rh, D), tr(Rh));
  } else {
    double m = std::max(slon, slat);
    double mm2 = m * m;
    Sa = zeros<2, 2>();
    Sa.a[0][0] = 1.0 * mm2; Sa.a[0][1] = 0.0 * mm2; Sa.a[1][0] = 0.0 * mm2; Sa.a[1][1] = 1.0 * mm2;
  }
  for (int i = 0; i < 2; i++)
    for (int j = 0; j < 2; j++) Sa_out[i][j] = Sa.a[i][j];
}

void KF::clamp_speed() {
  double vm = vmax_of(cls);
  double sp = std::hypot(x[2], x[3]);
  if (sp > vm) {
    double f = vm / sp;
    x[2] *= f;
    x[3] *= f;
  }
}

void KF::predict(const EgoMotion& ego) {
  double dt = ego.dt;
  if (dt <= 0) return;
  double c = std::cos(-ego.dpsi), s = std::sin(-ego.dpsi);
  Mat<2, 2> Rt;
  Rt.a[0][0] = c; Rt.a[0][1] = -s; Rt.a[1][0] = s; Rt.a[1][1] = c;
  Mat<5, 5> F = zeros<5, 5>();
  for (int i = 0; i < 2; i++)
    for (int j = 0; j < 2; j++) {
      F.a[i][j] = Rt.a[i][j];
      F.a[i][2 + j] = Rt.a[i][j] * dt;
      F.a[2 + i][2 + j] = Rt.a[i][j];
    }
  double a = std::exp(-dt / B_TAU);
  F.a[4][4] = a;
  double q[2] = {x[0] + x[2] * dt - ego.dx, x[1] + x[3] * dt - ego.dy};
  // white-acceleration spectral density Sq = Rt (Sa K0 q_scale) Rt^T: the old axes rotated by the ego rotation only
  double Sa2[2][2];
  sa_matrix(Sa2);
  Mat<2, 2> Sq0;
  const double qk = NOISE_REF_S * q_scale;
  for (int i = 0; i < 2; i++)
    for (int j = 0; j < 2; j++) Sq0.a[i][j] = Sa2[i][j] * qk;
  Mat<2, 2> Sq = mm(mm(Rt, Sq0), tr(Rt));
  double nx[5], t0[2], t1[2];
  double vv[2] = {x[2], x[3]};
  mv(Rt, q, t0);
  mv(Rt, vv, t1);
  nx[0] = t0[0]; nx[1] = t0[1]; nx[2] = t1[0]; nx[3] = t1[1]; nx[4] = a * x[4];
  for (int i = 0; i < 5; i++) x[i] = nx[i];
  Mat<5, 5> Pm;
  for (int i = 0; i < 5; i++)
    for (int j = 0; j < 5; j++) Pm.a[i][j] = P[i][j];
  Mat<5, 5> Pn = mm(mm(F, Pm), tr(F));
  // exact discretisation of white acceleration over dt: Q(a + b) = F(b) Q(a) F(b)^T + Q(b)
  const double c3 = std::pow(dt, 3.0) / 3.0, c2 = std::pow(dt, 2.0) / 2.0;
  for (int i = 0; i < 2; i++)
    for (int j = 0; j < 2; j++) {
      Pn.a[i][j] += Sq.a[i][j] * c3;
      Pn.a[i][2 + j] += Sq.a[i][j] * c2;
      Pn.a[2 + i][j] += Sq.a[i][j] * c2;
      Pn.a[2 + i][2 + j] += Sq.a[i][j] * dt;
    }
  Pn.a[4][4] += KB_SIGMA * KB_SIGMA * (1 - a * a);
  double J[4] = {x[1], -x[0], x[3], -x[2]};
  double qe_dt = ego.q_e * dt;
  for (int i = 0; i < 4; i++)
    for (int j = 0; j < 4; j++) Pn.a[i][j] += qe_dt * (J[i] * J[j]);
  Pn.a[0][0] += ego.q_d * dt;
  Pn.a[1][1] += ego.q_d * dt;
  for (int i = 0; i < 5; i++)
    for (int j = 0; j < 5; j++) P[i][j] = Pn.a[i][j];
  clamp_speed();
}

static void innovation(const KF& k, const double z[2], const double R[2][2], const double hb[2], Mat<2, 5>& H, double y[2], double S[2][2]) {
  H = zeros<2, 5>();
  H.a[0][0] = H.a[1][1] = 1.0;
  H.a[0][4] = hb[0];
  H.a[1][4] = hb[1];
  double hx[2];
  mv(H, k.x, hx);
  y[0] = z[0] - hx[0];
  y[1] = z[1] - hx[1];
  Mat<5, 5> Pm;
  for (int i = 0; i < 5; i++)
    for (int j = 0; j < 5; j++) Pm.a[i][j] = k.P[i][j];
  Mat<2, 2> HPH = mm(mm(H, Pm), tr(H));
  for (int i = 0; i < 2; i++)
    for (int j = 0; j < 2; j++) S[i][j] = HPH.a[i][j] + R[i][j];
}

double KF::mahalanobis(const double z[2], const double R[2][2], const double hb[2]) const {
  Mat<2, 5> H;
  double y[2], S[2][2], s2[2];
  innovation(*this, z, R, hb, H, y, S);
  solve2(S, y, s2);
  return dot(y, s2, 2);
}

double KF::implied_accel(const double z[2], const double R[2][2], const double hb[2], double dt_since) const {
  Mat<2, 5> H;
  double y[2], S[2][2];
  innovation(*this, z, R, hb, H, y, S);
  double d = std::hypot(y[0], y[1]);
  if (d < 1e-6) return 0.0;
  double u[2] = {y[0] / d, y[1] / d};
  Mat<2, 2> Sm;
  for (int i = 0; i < 2; i++)
    for (int j = 0; j < 2; j++) Sm.a[i][j] = S[i][j];
  double us[2];
  vm(u, Sm, us);
  double excess = std::max(0.0, d - 3.0 * std::sqrt(dot(us, u, 2)));
  double t = std::max(dt_since, 0.05);
  return 2.0 * excess / (t * t);
}

double KF::update(const double z[2], const double R_in[2][2], const double hb[2], double floor_) {
  Mat<2, 5> H;
  double y[2], S[2][2], R[2][2], s2[2];
  for (int i = 0; i < 2; i++)
    for (int j = 0; j < 2; j++) R[i][j] = R_in[i][j];
  innovation(*this, z, R, hb, H, y, S);
  solve2(S, y, s2);
  double d2 = dot(y, s2, 2);
  const double robust_d2 = 9.21;
  if (d2 > robust_d2) {
    double f = d2 / robust_d2;
    for (int i = 0; i < 2; i++)
      for (int j = 0; j < 2; j++) R[i][j] = R[i][j] * f;
    innovation(*this, z, R, hb, H, y, S);  // S = H P H' + inflated R
  }
  double Si[2][2];
  inv2(S, Si);
  Mat<5, 5> Pm;
  for (int i = 0; i < 5; i++)
    for (int j = 0; j < 5; j++) Pm.a[i][j] = P[i][j];
  Mat<2, 2> Sim;
  for (int i = 0; i < 2; i++)
    for (int j = 0; j < 2; j++) Sim.a[i][j] = Si[i][j];
  Mat<5, 2> K = mm(mm(Pm, tr(H)), Sim);
  double Ky[5];
  mv(K, y, Ky);
  for (int i = 0; i < 5; i++) x[i] = x[i] + Ky[i];
  Mat<5, 5> I_KH = eye<5>() - mm(K, H);
  Mat<2, 2> Rm;
  for (int i = 0; i < 2; i++)
    for (int j = 0; j < 2; j++) Rm.a[i][j] = R[i][j];
  Mat<5, 5> Pn = mm(mm(I_KH, Pm), tr(I_KH)) + mm(mm(K, Rm), tr(K));
  for (int i = 0; i < 5; i++)
    for (int j = 0; j < 5; j++) P[i][j] = Pn.a[i][j];
  if (floor_ > 0) {
    double ev[2], V[4];
    eigh(2, &R[0][0], ev, V);
    for (int k = 0; k < 2; k++) {
      double u[2] = {V[0 * 2 + k], V[1 * 2 + k]};
      Mat<2, 2> P2;
      for (int i = 0; i < 2; i++)
        for (int j = 0; j < 2; j++) P2.a[i][j] = P[i][j];
      double up[2];
      vm(u, P2, up);
      double need = floor_ * floor_ * ev[k] - dot(up, u, 2);
      if (need > 0) {
        for (int i = 0; i < 2; i++)
          for (int j = 0; j < 2; j++) P[i][j] += need * (u[i] * u[j]);
      }
    }
  }
  clamp_speed();
  return d2;
}

// ================================================================================================ small containers
double Votes::get(int c) const {
  for (int i = 0; i < n; i++)
    if (cls[i] == c) return v[i];
  return 0.0;
}
void Votes::add(int c, double s) {
  for (int i = 0; i < n; i++)
    if (cls[i] == c) { v[i] = v[i] + s; return; }
  if (n < PT_MAX_CLASSES) { cls[n] = c; v[n] = 0.0 + s; n++; }
}
int Votes::argmax() const {
  int best = 0;
  for (int i = 1; i < n; i++)
    if (v[i] > v[best]) best = i;
  return cls[best];
}

bool HitFrames::has(int fr) const {
  for (int i = 0; i < n; i++)
    if (f[i] == fr) return true;
  return false;
}
void HitFrames::add(int fr) {
  if (has(fr)) return;
  if (n < CAP) f[n++] = fr;
}
void HitFrames::prune_below(int fr) {
  int m = 0;
  for (int i = 0; i < n; i++)
    if (f[i] >= fr) f[m++] = f[i];
  n = m;
}
void HitFrames::unite(const HitFrames& o) {
  for (int i = 0; i < o.n; i++) add(o.f[i]);
}

void MergeT::pop(int i) {
  for (int k = 0; k < n; k++)
    if (id[k] == i) {
      for (int q = k; q + 1 < n; q++) { id[q] = id[q + 1]; t0[q] = t0[q + 1]; }
      n--;
      return;
    }
}
double MergeT::first(int i, double t) {
  for (int k = 0; k < n; k++)
    if (id[k] == i) return t0[k];
  if (n == CAP) {  // full of stale ids: forget the oldest
    for (int q = 0; q + 1 < n; q++) { id[q] = id[q + 1]; t0[q] = t0[q + 1]; }
    n--;
  }
  id[n] = i;
  t0[n] = t;
  n++;
  return t;
}

BoxRec* Track::box_for(int cam) {
  for (int i = 0; i < nboxes; i++)
    if (boxes[i].cam == cam) return &boxes[i];
  return nullptr;
}
void Track::remove_box(int cam) {
  for (int i = 0; i < nboxes; i++)
    if (boxes[i].cam == cam) {
      for (int k = i; k + 1 < nboxes; k++) boxes[k] = boxes[k + 1];
      nboxes--;
      return;
    }
}

const BoxRec* Track::box_for(int cam) const {
  for (int i = 0; i < nboxes; i++)
    if (boxes[i].cam == cam) return &boxes[i];
  return nullptr;
}

const char* const STAT_NAMES[S_COUNT] = {
  "line_init", "matched_kd_lt1", "matched_kd_1_3", "matched_kd_3_9", "matched_kd_ge9", "rect_reinit_kd", "long_by_votes",
  "long_by_extent", "rect_reinit", "rect_reinit_lt15m", "rect_reinit_15_30m", "rect_reinit_ge30m", "rect_update_lt15m",
  "rect_update_15_30m", "rect_update_ge30m", "slaved", "rect_init", "dup_new_merged", "pregate_reject", "kp_reject",
  "kp_fallback", "acc_reject", "kp_cost_used", "merged", "gap_cycles", "gap_restarts", "rect_tie", "rect_withheld"};

double box_iou(const double a[4], const double b[4]) {
  double x1 = std::max(a[0], b[0]), y1 = std::max(a[1], b[1]);
  double x2 = std::min(a[2], b[2]), y2 = std::min(a[3], b[3]);
  double i = std::max(0.0, x2 - x1) * std::max(0.0, y2 - y1);
  double u = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - i;
  return u > 0 ? i / u : 0.0;
}

// ================================================================================================ tracker.py / rect_tracker.py
static int class_group(int c) {  // 0 veh, 1 two, 2 ped (CLASS_GROUP.get(c, 'veh'))
  switch (c) {
    case 2: case 4: return 1;
    case 3: return 2;
    default: return 0;
  }
}

void RectTracker::init(const pt_params* P_, const pt_rect_tracker_config* C_) {
  P = P_;
  C = C_;
  tracks = new Track[MAXT];
  distinct.reserve(2048);
  scratch_meas.reserve(PT_MAX_DETS);
  reset();
}

RectTracker::~RectTracker() { delete[] tracks; }

void RectTracker::save(RtSnap& s) const {
  s.tracks.assign(tracks, tracks + nt);
  s.has_t = has_t; s.has_geom = has_geom; s.has_fov = has_fov; s.has_fov_cyc = has_fov_cyc;
  s.t = t; s.ego_v[0] = ego_v[0]; s.ego_v[1] = ego_v[1]; s.yaw_rate = yaw_rate;
  s.frame = frame; s.next_id = next_id; s.stat_next = stat_next; s.dropped_tracks = dropped_tracks; s.seq = seq;
  s.distinct = distinct;
  for (int i = 0; i < MAXC; i++) s.cam_group[i] = cam_group[i];
  for (int i = 0; i < S_COUNT; i++) { s.stat_val[i] = stat_val[i]; s.stat_seq[i] = stat_seq[i]; }
  s.geom = geom; s.fov = fov; s.fov_cyc = fov_cyc;
}

void RectTracker::load(const RtSnap& s) {
  nt = static_cast<int>(s.tracks.size());
  for (int i = 0; i < nt; i++) tracks[i] = s.tracks[static_cast<size_t>(i)];
  has_t = s.has_t; has_geom = s.has_geom; has_fov = s.has_fov; has_fov_cyc = s.has_fov_cyc;
  t = s.t; ego_v[0] = s.ego_v[0]; ego_v[1] = s.ego_v[1]; yaw_rate = s.yaw_rate;
  frame = s.frame; next_id = s.next_id; stat_next = s.stat_next; dropped_tracks = s.dropped_tracks; seq = s.seq;
  distinct = s.distinct;
  for (int i = 0; i < MAXC; i++) cam_group[i] = s.cam_group[i];
  for (int i = 0; i < S_COUNT; i++) { stat_val[i] = s.stat_val[i]; stat_seq[i] = s.stat_seq[i]; }
  geom = s.geom; fov = s.fov; fov_cyc = s.fov_cyc;
}

void RectTracker::reset() {
  nt = 0;
  has_t = false;
  t = 0.0;
  ego_v[0] = ego_v[1] = 0.0;
  yaw_rate = 0.0;
  frame = 0;
  next_id = 1;
  id_queue.clear();
  created.clear();
  seq = 0;
  skip_merge = false;
  distinct.clear();
  for (int i = 0; i < S_COUNT; i++) { stat_val[i] = 0.0; stat_seq[i] = -1; }
  stat_next = 0;
  has_geom = false;
  has_fov = false;
  dropped_tracks = 0;
}

void RectTracker::restart() {
  nt = 0;
  has_t = false;
  t = 0.0;
  ego_v[0] = ego_v[1] = 0.0;
  yaw_rate = 0.0;
  frame = 0;
  distinct.clear();
  has_geom = false;
  has_fov = false;
  has_fov_cyc = false;
}

void RectTracker::stat_add(Stat s, double v) {
  if (stat_seq[s] < 0) stat_seq[s] = stat_next++;
  stat_val[s] += v;
}

// Tracker.retire_source: tracks whose last update came from `cam` are deleted, the box entry of `cam` goes on every other track
int RectTracker::retire_source(int cam) {
  int n = 0, m = 0;
  for (int i = 0; i < nt; i++) {
    if (tracks[i].kf.src == cam) { n++; continue; }
    tracks[i].remove_box(cam);
    if (m != i) tracks[m] = tracks[i];
    m++;
  }
  nt = m;
  return n;
}

void RectTracker::erase_track(int i) {
  for (int k = i; k + 1 < nt; k++) tracks[k] = tracks[k + 1];
  nt--;
}

bool RectTracker::distinct_has(int a, int b) const {
  unsigned long long k = (static_cast<unsigned long long>(static_cast<unsigned>(std::min(a, b))) << 32) | static_cast<unsigned>(std::max(a, b));
  for (unsigned long long d : distinct)
    if (d == k) return true;
  return false;
}
void RectTracker::distinct_add(int a, int b) {
  unsigned long long k = (static_cast<unsigned long long>(static_cast<unsigned>(std::min(a, b))) << 32) | static_cast<unsigned>(std::max(a, b));
  if (!distinct_has(a, b)) distinct.push_back(k);
}

void RectTracker::predict(double t_, const EgoMotion& ego) {
  if (has_t && ego.dt > 0) {
    double d[2] = {ego.dx, ego.dy};
    RectKFConfigI rc{C->rect.fixed_size != 0, C->rect.no_dh != 0, C->rect.sig_scale, C->rect.size_anchor};
    for (int i = 0; i < nt; i++)
      if (tracks[i].has_rect) tracks[i].rect.predict(ego.dt, d, ego.dpsi, rc);
    for (int i = 0; i < nt; i++) {
      Track& tr = tracks[i];
      tr.kf.q_scale = (tr.hit_frames.has(frame - 1) || tr.hit_frames.has(frame)) ? P->Q_OBS : 1.0;
      tr.kf.predict(ego);
    }
  }
  t = t_;
  has_t = true;
  ego_v[0] = ego.speed;
  ego_v[1] = 0.0;
  yaw_rate = ego.yaw_rate;
}

// ---------------------------------------------------------------- per-track prediction (out-of-sequence steps)
double RectTracker::q_scale_of(const Track& tr) const {
  return (tr.hit_frames.has(frame - 1) || tr.hit_frames.has(frame)) ? P->Q_OBS : 1.0;
}

void RectTracker::predict_track(Track& tr, const EgoMotion& ego) {
  if (ego.dt <= 0) return;
  if (tr.has_rect) {
    const double d[2] = {ego.dx, ego.dy};
    RectKFConfigI rc{C->rect.fixed_size != 0, C->rect.no_dh != 0, C->rect.sig_scale, C->rect.size_anchor};
    tr.rect.predict(ego.dt, d, ego.dpsi, rc);
  }
  tr.kf.q_scale = q_scale_of(tr);
  tr.kf.predict(ego);
}

void RectTracker::unpredict_track(Track& tr, const EgoMotion& ego) {
  if (ego.dt <= 0) return;
  if (tr.has_rect) {
    const double d[2] = {ego.dx, ego.dy};
    RectKFConfigI rc{C->rect.fixed_size != 0, C->rect.no_dh != 0, C->rect.sig_scale, C->rect.size_anchor};
    tr.rect.unpredict(ego.dt, d, ego.dpsi, rc);
  }
  tr.kf.q_scale = q_scale_of(tr);
  tr.kf.unpredict(ego);
}

void KF::unpredict(const EgoMotion& ego) {
  const double dt = ego.dt;
  if (dt <= 0) return;
  const double c = std::cos(-ego.dpsi), s = std::sin(-ego.dpsi);
  Mat<2, 2> Rt;
  Rt.a[0][0] = c; Rt.a[0][1] = -s; Rt.a[1][0] = s; Rt.a[1][1] = c;
  Mat<2, 2> R = tr(Rt);
  const double a = std::exp(-dt / B_TAU);
  double v0_[2] = {x[2], x[3]}, v[2], p0[2] = {x[0], x[1]}, p[2];
  mv(R, v0_, v);
  mv(R, p0, p);
  p[0] = p[0] + ego.dx - v[0] * dt;
  p[1] = p[1] + ego.dy - v[1] * dt;
  const double xm[5] = {p[0], p[1], v[0], v[1], x[4] / a};
  Mat<5, 5> F = zeros<5, 5>();
  for (int i = 0; i < 2; i++)
    for (int j = 0; j < 2; j++) {
      F.a[i][j] = Rt.a[i][j];
      F.a[i][2 + j] = Rt.a[i][j] * dt;
      F.a[2 + i][2 + j] = Rt.a[i][j];
    }
  F.a[4][4] = a;
  Mat<5, 5> Fi;
  if (!inv(F, Fi)) return;
  Mat<5, 5> Pc;
  for (int i = 0; i < 5; i++)
    for (int j = 0; j < 5; j++) Pc.a[i][j] = P[i][j];
  Mat<5, 5> Pf = mm(mm(Fi, Pc), tr(Fi));
  KF tmp = *this;
  for (int i = 0; i < 5; i++) tmp.x[i] = xm[i];
  for (int i = 0; i < 5; i++)
    for (int j = 0; j < 5; j++) tmp.P[i][j] = Pf.a[i][j];
  tmp.predict(ego);
  Mat<5, 5> Pt, Q;
  for (int i = 0; i < 5; i++)
    for (int j = 0; j < 5; j++) Pt.a[i][j] = tmp.P[i][j];
  Q = Pt - mm(mm(F, Pf), tr(F));
  double out[5][5];
  retro_cov<5>(Fi, Pc, Pf, Q, out);
  for (int i = 0; i < 5; i++) x[i] = xm[i];
  for (int i = 0; i < 5; i++)
    for (int j = 0; j < 5; j++) P[i][j] = out[i][j];
}

double RectTracker::v0(double psi) const {
  double e = ego_v[0];
  return 0.5 * e * (C->v0_abs ? std::fabs(std::cos(psi)) : std::cos(psi));
}

void RectTracker::new_rect(Track& tr, const double s6[6], const double P6[6][6], double v0_) {
  tr.rect.init(s6, P6, v0_);
  tr.has_rect = true;
}

int RectTracker::n_confirm(const Track& tr) const {
  if (P->N_CONFIRM_VEH >= 0 && class_group(tr.cls()) == 0 && tr.max_score < P->N_CONFIRM_VEH_BELOW) return P->N_CONFIRM_VEH;
  return P->N_CONFIRM;
}

// ---------------------------------------------------------------- association costs

bool RectTracker::kp_d2(const Track& tr, const Meas& m, double& out) {
  if (!tr.has_rect || !m.has_cons || m.cons.n == 0) return false;
  const CamGeom& camd = geom;
  double x6[6];
  for (int i = 0; i < 6; i++) x6[i] = tr.rect.x[i];
  x6[5] = 0.0;
  double r0[NRMAX];
  int n = rf_residuals(x6, m.cons, camd.b, camd.h, nullptr, nullptr, nullptr, r0);
  if (n < 2) return false;
  double J[NRMAX][3];
  for (int k = 0; k < 3; k++) {
    double xk[6], rk[NRMAX];
    for (int i = 0; i < 6; i++) xk[i] = x6[i];
    xk[k] = x6[k] + 1e-3;
    rf_residuals(xk, m.cons, camd.b, camd.h, nullptr, nullptr, nullptr, rk);
    for (int i = 0; i < n; i++) J[i][k] = (rk[i] - r0[i]) / 1e-3;
  }
  double JP[NRMAX][3];
  for (int i = 0; i < n; i++)
    for (int c = 0; c < 3; c++) {
      double s = 0.0;
      for (int k = 0; k < 3; k++) s = std::fma(J[i][k], tr.rect.P[k][c], s);
      JP[i][c] = s;
    }
  double S[NRMAX * NRMAX], rhs[NRMAX];
  for (int i = 0; i < n; i++)
    for (int j = 0; j < n; j++) {
      double s = 0.0;
      for (int k = 0; k < 3; k++) s = std::fma(JP[i][k], J[j][k], s);
      S[i * n + j] = (i == j ? 1.0 : 0.0) + s;
    }
  for (int i = 0; i < n; i++) rhs[i] = r0[i];
  if (!lu_solve(n, S, 1, rhs)) return false;
  out = dot(r0, rhs, n) / n;
  return true;
}


}  // namespace pt
