// Ports of the Tracker / RectTracker classes (track/tracker.py, track/rect_tracker.py): association, update, end of
// frame, merging, published covariance.
#include <cstdio>
#include <cstdlib>
#include "internal.hpp"

namespace pt {

static int class_group(int c) {
  switch (c) {
    case 2: case 4: return 1;
    case 3: return 2;
    default: return 0;
  }
}

static inline void solve2(const double S[2][2], const double y[2], double out[2]) {
  double det = S[0][0] * S[1][1] - S[0][1] * S[1][0];
  out[0] = (S[1][1] * y[0] - S[0][1] * y[1]) / det;
  out[1] = (-S[1][0] * y[0] + S[0][0] * y[1]) / det;
}

// ---------------------------------------------------------------------------------------------- Tracker._cost
bool RectTracker::point_cost(const Track& trk, const Meas& m, double gate, double& out) {
  const KF& kf = trk.kf;
  if (trk.state == ST_COAST) gate = std::max(gate, P->GATE_COAST);
  bool same = kf.src == m.cam;
  double y[2];
  for (int k = 0; k < 2; k++) y[k] = (m.zv[k] - kf.x[k]) - (same ? m.hb[k] * kf.x[4] : 0.0);
  double S[2][2];
  for (int i = 0; i < 2; i++)
    for (int j = 0; j < 2; j++) S[i][j] = kf.P[i][j] + (same ? m.Rv[i][j] : m.Rtot[i][j]);
  if (dot(y, y, 2) > 2.0 * gate * (S[0][0] + S[1][1])) return false;
  if (same) {
    Mat<2, 5> H = zeros<2, 5>();
    H.a[0][0] = H.a[1][1] = 1.0;
    H.a[0][4] = m.hb[0];
    H.a[1][4] = m.hb[1];
    Mat<5, 5> Pm;
    for (int i = 0; i < 5; i++)
      for (int j = 0; j < 5; j++) Pm.a[i][j] = kf.P[i][j];
    Mat<2, 2> HPH = mm(mm(H, Pm), pt::tr(H));
    for (int i = 0; i < 2; i++)
      for (int j = 0; j < 2; j++) S[i][j] = HPH.a[i][j] + m.Rv[i][j];
  }
  double s2[2];
  solve2(S, y, s2);
  double d2 = dot(y, s2, 2);
  double iou = 0.0;
  const BoxRec* b = trk.box_for(m.cam);
  if (b && t - b->t < 0.5) {
    double pb[4];
    for (int k = 0; k < 4; k++) pb[k] = b->has_v ? b->box[k] + b->bv[k] * (t - b->t) : b->box[k];
    iou = box_iou(pb, m.box);
  }
  double sv = std::sqrt(kf.P[2][2] + kf.P[3][3]);
  double iou_w = P->IOU_W * (1.0 + std::min(2.0, sv / 2.0));
  if (d2 > gate && !(iou >= P->IOU_RESCUE && d2 < 2 * gate)) return false;
  double lim = acc_limit_lon(trk.cls());
  const double zero2[2] = {0.0, 0.0};
  if (trk.state != ST_TENT && kf.implied_accel(m.zv, m.Rtot, zero2, t - trk.t_update) > P->ACC_GATE * lim) return false;
  out = d2 + iou_w * (1.0 - iou) - (trk.state != ST_TENT ? 2.0 : 0.0);
  return true;
}

// ---------------------------------------------------------------------------------------------- RectTracker._cost
bool RectTracker::cost(const Track& trk, const Meas& m, double gate, double& out) {
  if (!C->assoc_rect || (m.cls != 0 && m.cls != 1)) return point_cost(trk, m, gate, out);
  double kd;
  if (!kp_d2(trk, m, kd)) return point_cost(trk, m, gate, out);
  const KF& kf = trk.kf;
  double y[2] = {m.zv[0] - trk.rect.x[0], m.zv[1] - trk.rect.x[1]};
  double rng = std::hypot(m.zv[0], m.zv[1]);
  if (std::hypot(y[0], y[1]) > std::max(C->pre_m, C->pre_rel * rng)) {
    stat_add(S_pregate_reject);
    return false;
  }
  double iou = 0.0;
  const BoxRec* b = trk.box_for(m.cam);
  if (b && t - b->t < 0.5) {
    double pb[4];
    for (int k = 0; k < 4; k++) pb[k] = b->has_v ? b->box[k] + b->bv[k] * (t - b->t) : b->box[k];
    iou = box_iou(pb, m.box);
  }
  double kp_gate = C->kp_gate * (trk.state == ST_COAST ? 1.5 : 1.0);
  if (kd > kp_gate && !(iou >= P->IOU_RESCUE && kd < 2 * kp_gate)) {
    stat_add(S_kp_reject);
    if (!C->kp_fallback) return false;
    double base;
    if (!point_cost(trk, m, gate, base)) return false;
    stat_add(S_kp_fallback);
    out = base + 20.0;
    return true;
  }
  double lim = acc_limit_lon(trk.cls());
  const double zero2[2] = {0.0, 0.0};
  if (trk.state != ST_TENT && kf.implied_accel(m.zv, m.Rtot, zero2, t - trk.t_update) > 3.0 * P->ACC_GATE * lim) {
    stat_add(S_acc_reject);
    return false;
  }
  double sv = std::sqrt(kf.P[2][2] + kf.P[3][3]);
  double iou_w = P->IOU_W * (1.0 + std::min(2.0, sv / 2.0));
  stat_add(S_kp_cost_used);
  out = C->kp_w * kd + iou_w * (1.0 - iou) - (trk.state != ST_TENT ? 2.0 : 0.0);
  return true;
}

// ---------------------------------------------------------------------------------------------- Tracker._greedy
bool RectTracker::class_ok(const Track& trk, int c) const {
  return class_group(trk.cls()) == class_group(c) || trk.votes.get(c) > 0.5;
}

// Greedy assignment on a cost matrix: all admissible (cost, track, detection) triples sorted lexicographically
// (cost, then track index, then detection index: Python tuple order), taken in that order when both are still free.
int RectTracker::greedy(Track* const* trs, int ntr, Meas* const* ms, int nm, double gate, Track** mt, Meas** mmeas, Meas** rest,
                        int* nrest) {
  pairs.clear();
  for (int i = 0; i < ntr; i++)
    for (int j = 0; j < nm; j++) {
      if (!class_ok(*trs[i], ms[j]->cls)) continue;
      double c;
      if (cost(*trs[i], *ms[j], gate, c)) pairs.push_back({c, i, j});
    }
  std::sort(pairs.begin(), pairs.end(), [](const Pair& a, const Pair& b) {
    if (a.c != b.c) return a.c < b.c;
    if (a.i != b.i) return a.i < b.i;
    return a.j < b.j;
  });
  bool ut[MAXT] = {false};
  bool um[PT_MAX_DETS] = {false};
  int n = 0;
  for (const Pair& p : pairs) {
    if (ut[p.i] || um[p.j]) continue;
    ut[p.i] = true;
    um[p.j] = true;
    mt[n] = trs[p.i];
    mmeas[n] = ms[p.j];
    n++;
  }
  int r = 0;
  for (int j = 0; j < nm; j++)
    if (!um[j]) rest[r++] = ms[j];
  *nrest = r;
  return n;
}

// ---------------------------------------------------------------------------------------------- Tracker.update
void RectTracker::tracker_update(Meas* meas, int nm, int cam) {
  Meas* work[PT_MAX_DETS];
  if (!P->BIAS_STATE) {  // residual plane error is per-frame noise or ignored: no per-track bias column
    scratch_meas.resize(static_cast<size_t>(nm));
    for (int i = 0; i < nm; i++) {
      scratch_meas[static_cast<size_t>(i)] = meas[i];
      Meas& m = scratch_meas[static_cast<size_t>(i)];
      m.hb[0] = m.hb[1] = 0.0;
      if (P->BIAS_AS_WHITE)
        for (int a = 0; a < 2; a++)
          for (int b = 0; b < 2; b++) m.Rv[a][b] = m.Rtot[a][b];
      work[i] = &m;
    }
  } else {
    for (int i = 0; i < nm; i++) work[i] = &meas[i];
  }
  Meas* hi[PT_MAX_DETS];
  Meas* lo[PT_MAX_DETS];
  int nhi = 0, nlo = 0;
  for (int i = 0; i < nm; i++) {
    if (work[i]->score >= P->HIGH) hi[nhi++] = work[i];
    if (P->LOW <= work[i]->score && work[i]->score < P->HIGH) lo[nlo++] = work[i];
  }
  Track* all[MAXT];
  for (int i = 0; i < nt; i++) all[i] = &tracks[i];
  Track* mt[PT_MAX_DETS];
  Meas* mm_[PT_MAX_DETS];
  Meas* rest_hi[PT_MAX_DETS];
  int n_rest_hi = 0;
  int nmatched = greedy(all, nt, hi, nhi, P->GATE_D2, mt, mm_, rest_hi, &n_rest_hi);
  bool used[MAXT] = {false};
  for (int k = 0; k < nmatched; k++) used[mt[k] - tracks] = true;
  Track* old[MAXT];
  int nold = 0;
  for (int i = 0; i < nt; i++)
    if (!used[i] && tracks[i].state != ST_TENT) old[nold++] = &tracks[i];
  Track* mt2[PT_MAX_DETS];
  Meas* mm2[PT_MAX_DETS];
  Meas* rest_lo[PT_MAX_DETS];
  int n_rest_lo = 0;
  int n2 = greedy(old, nold, lo, nlo, P->GATE_D2_LOW, mt2, mm2, rest_lo, &n_rest_lo);
  for (int k = 0; k < n2; k++) { mt[nmatched] = mt2[k]; mm_[nmatched] = mm2[k]; nmatched++; }
  const double sig_unused = 0.0;
  (void)sig_unused;
  for (int k = 0; k < nmatched; k++) {
    Track& trk = *mt[k];
    const Meas& m = *mm_[k];
    // cross-pod residual (S5 item 3; port of Tracker._xpod): statistics only
    if (trk.state != ST_TENT && trk.kf.src >= 0 && trk.kf.src < MAXC && m.cam >= 0 && m.cam < MAXC && cam_group[trk.kf.src] != cam_group[m.cam]) {
      const double xr = std::hypot(trk.kf.x[0], trk.kf.x[1]);
      if (xr >= 1e-6) {
        const int bin = xr < 5.0 ? 0 : (xr < 10.0 ? 1 : (xr < 15.0 ? 2 : (xr < 25.0 ? 3 : 4)));
        stat_add(static_cast<Stat>(S_xpod_n_0 + bin));
        const double sgn = cam_group[m.cam] > cam_group[trk.kf.src] ? 1.0 : -1.0;   // + = the higher-numbered pod reads farther out
        stat_add(static_cast<Stat>(S_xpod_r_0 + bin), sgn * ((m.zv[0] - trk.kf.x[0]) * trk.kf.x[0] + (m.zv[1] - trk.kf.x[1]) * trk.kf.x[1]) / xr);
      }
    }
    if (trk.kf.src != m.cam) {
      trk.kf.reset_bias();
      trk.kf.src = m.cam;
    }
    trk.kf.update(m.zv, m.Rv, m.hb, P->POS_FLOOR);
    for (int a = 0; a < 2; a++)
      for (int b = 0; b < 2; b++) trk.R_last[a][b] = m.Rv[a][b];
    trk.votes.add(m.cls, m.score);
    trk.hits += 1;
    trk.miss = 0;
    trk.t_update = t;
    BoxRec* ob = trk.box_for(cam);
    bool has_bv = false;
    double bv[4] = {0, 0, 0, 0};
    if (ob && 0.0 < t - ob->t && t - ob->t < 0.35) {
      for (int q = 0; q < 4; q++) bv[q] = (m.box[q] - ob->box[q]) / (t - ob->t);
      has_bv = true;
      if (ob->has_v) {  // constant weight per hit
        const double w = BOX_W;
        for (int q = 0; q < 4; q++) bv[q] = w * bv[q] + (1.0 - w) * ob->bv[q];
      }
    }
    BoxRec* dst = ob;
    if (!dst) {
      if (trk.nboxes < MAXC) dst = &trk.boxes[trk.nboxes++];
    }
    if (dst) {
      dst->cam = cam;
      dst->t = t;
      for (int q = 0; q < 4; q++) { dst->box[q] = m.box[q]; dst->bv[q] = bv[q]; }
      dst->has_v = has_bv;
    }
    trk.score = m.score;
    trk.n_meas += 1;
    trk.last_kind = m.kind;
    if (m.has_yaw_v) { trk.has_yaw = true; trk.yaw = m.yaw_v; }
    trk.p = 1.0 - (1.0 - trk.p) * (1.0 - P->P_HIT);
    trk.hit_frames.add(frame);
    trk.max_score = std::max(trk.max_score, m.score);
    if (trk.state == ST_TENT && trk.hit_frames.n >= n_confirm(trk)) trk.state = ST_CONF;
    else if (trk.state == ST_COAST) trk.state = ST_CONF;
  }
  // a detection inside the gate of a track that ANOTHER camera updated in this frame (and this image did not) is a
  // second view of it; tracks updated by this image are other objects
  for (int i = 0; i < nmatched; i++)
    for (int j = i + 1; j < nmatched; j++) distinct_add(mt[i]->id, mt[j]->id);
  Track* free_[MAXT];
  int nfree = 0;
  for (int i = 0; i < nt; i++) {
    bool in_upd = false;
    for (int k = 0; k < nmatched; k++)
      if (mt[k] == &tracks[i]) { in_upd = true; break; }
    if (!in_upd && tracks[i].hit_frames.has(frame)) free_[nfree++] = &tracks[i];
  }
  const double zero2[2] = {0.0, 0.0};
  for (int r = 0; r < n_rest_hi; r++) {
    const Meas& m = *rest_hi[r];
    bool dup = false;
    for (int f = 0; f < nfree; f++)
      if (free_[f]->kf.mahalanobis(m.zv, m.Rtot, zero2) < P->DUP_D2) { dup = true; break; }
    if (dup) continue;
    if (nt >= MAXT) { dropped_tracks++; continue; }
    Track& nw = tracks[nt];
    int nid;
    if (!id_queue.empty()) {
      nid = id_queue.front();
      id_queue.erase(id_queue.begin());
    } else {
      nid = next_id++;
    }
    created.push_back(nid);
    init_track(nw, nid, m);
    nw.hit_frames.add(frame);
    for (int k = 0; k < nmatched; k++) distinct_add(mt[k]->id, nw.id);
    nt++;
  }
  merge_tracks(cam);
}

void RectTracker::init_track(Track& trk, int tid, const Meas& m) {
  trk.id = tid;
  double v0[2] = {P->V0_EGO_FRAC * ego_v[0], P->V0_EGO_FRAC * ego_v[1]};
  trk.kf.init(m.zv, m.Rv, m.hb, m.cls, v0, P->SIG_V0);
  trk.kf.src = m.cam;
  trk.votes = Votes();
  trk.votes.add(m.cls, m.score);
  trk.state = ST_TENT;
  trk.hits = 1; trk.miss = 0; trk.age = 0;
  trk.t_update = t;
  trk.t_first = t;
  trk.p = P->P_INIT;
  trk.nboxes = 1;
  trk.boxes[0].cam = m.cam;
  trk.boxes[0].t = t;
  for (int q = 0; q < 4; q++) { trk.boxes[0].box[q] = m.box[q]; trk.boxes[0].bv[q] = 0.0; }
  trk.boxes[0].has_v = false;
  trk.score = m.score;
  trk.max_score = m.score;
  trk.has_yaw = false;
  trk.yaw = 0.0;
  trk.merge_t = MergeT();
  trk.tent_age = 0;
  trk.n_meas = 1;
  trk.last_kind = m.kind;
  trk.in_view = true;
  trk.occluded = false;
  trk.hit_frames = HitFrames();
  for (int a = 0; a < 2; a++)
    for (int b = 0; b < 2; b++) trk.R_last[a][b] = m.Rv[a][b];
  trk.has_rect = false;
  trk.tied = false;
  trk.is_long = false;
  trk.long_ext_n = 0;
  trk.st_n = 0;
  trk.t_merged = -INF;
  trk.standing = trk.st_has_locked = false;
  trk.st_passes = 0;
  trk.st_ratio = trk.st_locked = 0.0;
}

// ---------------------------------------------------------------------------------------------- "standing" (rect_tracker.py: stand_fit, set_standing)
namespace {
bool stand_fit(const Track::Place* p, int n, int cam, double t, double window, int min_n, double min_span, double& vx, double& vy, double& se) {
  const Track::Place* w[Track::ST_HIST_MAX];
  int k = 0;
  for (int i = 0; i < n; i++)
    if (p[i].cam == cam && t - p[i].t <= window + 1e-6) w[k++] = &p[i];
  if (k < min_n || w[k - 1]->t - w[0]->t < min_span - 1e-6) return false;
  double tm = 0, xm = 0, ym = 0;
  for (int i = 0; i < k; i++) { tm += w[i]->t; xm += w[i]->x; ym += w[i]->y; }
  tm /= k; xm /= k; ym /= k;
  double stt = 0, sx = 0, sy = 0;
  for (int i = 0; i < k; i++) stt += (w[i]->t - tm) * (w[i]->t - tm);
  if (!(stt > 0)) return false;
  for (int i = 0; i < k; i++) { sx += (w[i]->t - tm) * (w[i]->x - xm); sy += (w[i]->t - tm) * (w[i]->y - ym); }
  vx = sx / stt; vy = sy / stt;
  double rx = 0, ry = 0;
  for (int i = 0; i < k; i++) {
    const double a = w[i]->x - xm - vx * (w[i]->t - tm), b = w[i]->y - ym - vy * (w[i]->t - tm);
    rx += a * a; ry += b * b;
  }
  se = std::sqrt(std::max(rx, ry) / (k - 2) / stt);
  return true;
}
void set_standing(Track& trk) {
  KF& kf = trk.kf;
  kf.x[2] = kf.x[3] = 0.0;
  for (int k = 2; k < 4; k++)
    for (int j = 0; j < 5; j++) { kf.P[k][j] = 0.0; kf.P[j][k] = 0.0; }
  kf.P[2][2] = kf.P[3][3] = 0.25;
  if (trk.has_rect) {
    RectKF& r = trk.rect;
    r.x[6] = 0.0;
    for (int j = 0; j < 7; j++) { r.P[6][j] = 0.0; r.P[j][6] = 0.0; }
    r.P[6][6] = 0.25;
  }
}
// a track that stops being "standing" starts from the fitted velocity, not from zero with the small variance of a standing one
void let_go(Track& trk, double vx, double vy) {
  trk.kf.x[2] = vx;
  trk.kf.x[3] = vy;
  trk.kf.P[2][2] = trk.kf.P[3][3] = 4.0;
  if (trk.has_rect) {
    trk.rect.x[6] = vx * std::cos(trk.rect.x[2]) + vy * std::sin(trk.rect.x[2]);
    trk.rect.P[6][6] = 4.0;
  }
}
}  // namespace

void RectTracker::stand_predict(const EgoMotion& ego) {
  const double c = std::cos(ego.dpsi), s = std::sin(ego.dpsi);
  for (int i = 0; i < nt; i++) {
    Track& trk = tracks[i];
    if (trk.standing) set_standing(trk);
    for (int k = 0; k < trk.st_n; k++) {
      Track::Place& p = trk.st_hist[k];
      const double x = p.x - ego.dx, y = p.y - ego.dy;
      p.x = c * x + s * y;
      p.y = -s * x + c * y;
    }
  }
}

void RectTracker::stand(Track& trk, const Meas& m, int cam) {
  const pt_rect_tracker_config& Cc = *C;
  int k = 0;
  for (int i = 0; i < trk.st_n; i++)
    if (t - trk.st_hist[i].t <= Cc.st_window_s + 1e-6) trk.st_hist[k++] = trk.st_hist[i];
  if (k == Track::ST_HIST_MAX) {
    for (int i = 1; i < k; i++) trk.st_hist[i - 1] = trk.st_hist[i];
    k--;
  }
  trk.st_hist[k++] = Track::Place{t, cam, m.zv[0], m.zv[1]};
  trk.st_n = k;
  const double ve = ego_v[0];
  double vx, vy, se;
  if (trk.standing) {
    if (stand_fit(trk.st_hist, trk.st_n, cam, t, Cc.st_exit_window_s, Cc.st_exit_min_n, 0.5 * Cc.st_min_span_s, vx, vy, se) &&
        se <= Cc.st_se_max + Cc.st_tol_out) {
      const double base = trk.st_ratio * std::max(ve, 0.0);
      if (vx > base + Cc.st_tol_out || vx < -Cc.st_tol_out || std::fabs(vy) > Cc.st_tol_out) {
        trk.standing = false;
        trk.st_passes = 0;
        trk.st_locked = t + Cc.st_lockout_s;
        trk.st_has_locked = true;
        let_go(trk, vx, vy);
        stat_add(S_stand_exit);
      }
    }
    return;
  }
  bool ok = false;
  if (stand_fit(trk.st_hist, trk.st_n, cam, t, Cc.st_window_s, Cc.st_min_n, Cc.st_min_span_s, vx, vy, se) && ve >= Cc.st_v_ego &&
      (!trk.st_has_locked || t >= trk.st_locked))
    ok = se <= Cc.st_se_max && -Cc.st_tol_in <= vx && vx <= Cc.st_ratio_in * ve + Cc.st_tol_in && std::fabs(vy) <= Cc.st_tol_in;
  trk.st_passes = ok ? trk.st_passes + 1 : 0;
  if (trk.st_passes >= Cc.st_confirm_n) {
    trk.standing = true;
    trk.st_ratio = std::min(std::max(vx / ve, 0.0), Cc.st_ratio_in);
    stat_add(S_stand_enter);
  }
}

// ---------------------------------------------------------------------------------------------- K2: the tie at the first miss
// rect_tracker.rect_view / tie_fuse / RectTracker._tie.  Notation as there: a, A = the point filter, b, B = the rectangle's view of itself.
// The inverse of the tie, refused (false) when the matrix is singular to working precision: an exactly zero pivot (inv) OR a condition number
// (infinity norm) above TIE_COND_MAX.  An exactly singular input does not reliably give an exactly zero pivot: the rounding of the elimination
// differs by platform (on the comma, aarch64 with fused multiply-add, a duplicated row left a pivot of ~1e-17 and an "inverse" of ~1e17).
// Same rule as rect_tracker.tie_fuse.
static constexpr double TIE_COND_MAX = 1e12;
static double norm_inf(const Mat<4, 4>& M) {
  double best = 0.0;
  for (int i = 0; i < 4; i++) {
    double s = 0.0;
    for (int j = 0; j < 4; j++) s += std::fabs(M.a[i][j]);
    best = std::max(best, s);
  }
  return best;
}
static bool inv_tie(const Mat<4, 4>& M, Mat<4, 4>& Mi) {
  if (!inv(M, Mi)) return false;
  const double c = norm_inf(M) * norm_inf(Mi);
  return std::isfinite(c) && c <= TIE_COND_MAX;
}

bool tie_fuse(const KF& kf, const RectKF& r, double xc[4], double Pc[4][4]) {
  const double c = std::cos(r.x[2]), s = std::sin(r.x[2]);
  Mat<4, 4> A, B;
  double a[4], b[4];
  for (int i = 0; i < 4; i++) {
    a[i] = kf.x[i];
    for (int j = 0; j < 4; j++) A.a[i][j] = kf.P[i][j];
  }
  b[0] = r.x[0]; b[1] = r.x[1]; b[2] = r.x[6] * c; b[3] = r.x[6] * s;
  B = zeros<4, 4>();
  const double slack = 0.05 * 0.05;
  B.a[0][0] = r.P[0][0] + slack; B.a[0][1] = r.P[0][1]; B.a[1][0] = r.P[1][0]; B.a[1][1] = r.P[1][1] + slack;
  Mat<2, 2> Rm, D, M, Rt;
  Rm.a[0][0] = c; Rm.a[0][1] = -s; Rm.a[1][0] = s; Rm.a[1][1] = c;
  D = zeros<2, 2>();
  D.a[0][0] = r.P[6][6] + 0.25;
  D.a[1][1] = r.x[6] * r.x[6] * r.P[2][2] + 0.25;
  Rt = tr(Rm);
  M = mm(mm(Rm, D), Rt);
  for (int i = 0; i < 2; i++)
    for (int j = 0; j < 2; j++) B.a[2 + i][2 + j] = M.a[i][j];
  const double ta = A.a[0][0] + A.a[1][1], tb = B.a[0][0] + B.a[1][1];
  const double w = (ta + tb > 0) ? tb / (ta + tb) : 0.5;
  Mat<4, 4> Ai, Bi, Wa, Wb, Pi, Pf;
  if (!inv_tie(A, Ai) || !inv_tie(B, Bi)) return false;
  Wa = Ai * w;
  Wb = Bi * (1.0 - w);
  Pi = Wa + Wb;
  if (!inv_tie(Pi, Pf)) return false;
  double ya[4], yb[4], z[4], x[4];
  mv(Wa, a, ya);
  mv(Wb, b, yb);
  for (int i = 0; i < 4; i++) z[i] = ya[i] + yb[i];
  mv(Pf, z, x);
  for (int i = 0; i < 4; i++) {
    if (!std::isfinite(x[i])) return false;
    xc[i] = x[i];
    for (int j = 0; j < 4; j++) {
      if (!std::isfinite(Pf.a[i][j])) return false;
      Pc[i][j] = Pf.a[i][j];
    }
  }
  return true;
}

void RectTracker::tie(Track& trk) {
  double xc[4], Pc[4][4];
  if (!tie_fuse(trk.kf, trk.rect, xc, Pc)) return;
  RectKF& r = trk.rect;
  KF& kf = trk.kf;
  const double u[2] = {std::cos(r.x[2]), std::sin(r.x[2])};
  const double v = u[0] * xc[2] + u[1] * xc[3];
  r.x[0] = xc[0]; r.x[1] = xc[1]; r.x[6] = v;
  for (int k : {0, 1, 6})
    for (int j = 0; j < 7; j++) { r.P[k][j] = 0.0; r.P[j][k] = 0.0; }
  for (int i = 0; i < 2; i++)
    for (int j = 0; j < 2; j++) r.P[i][j] = Pc[i][j];
  double q = 0.0;      // u^T Pc[2:, 2:] u
  for (int i = 0; i < 2; i++) {
    double t1 = 0.0;
    for (int j = 0; j < 2; j++) t1 += u[j] * Pc[2 + j][2 + i];
    q += t1 * u[i];
  }
  r.P[6][6] = std::max(q, 1e-4);
  kf.x[0] = xc[0]; kf.x[1] = xc[1];
  kf.x[2] = v * u[0]; kf.x[3] = v * u[1];
  for (int k = 0; k < 4; k++)
    for (int j = 0; j < 5; j++) { kf.P[k][j] = 0.0; kf.P[j][k] = 0.0; }
  for (int i = 0; i < 4; i++)
    for (int j = 0; j < 4; j++) kf.P[i][j] = Pc[i][j];
  stat_add(S_rect_tie);
}

// ---------------------------------------------------------------------------------------------- merging
// Camera groups (docs/POD_TRACKER_TIMING.md D): a pair is examined only by an image of a group that last updated one of the two tracks.
void RectTracker::merge_tracks(int cam) {
  bool drop[MAXT] = {false};
  bool any = false;
  const int g = (cam >= 0 && cam < MAXC) ? cam_group[cam] : 0;
  auto group_of = [&](int src) { return (src >= 0 && src < MAXC) ? cam_group[src] : 0; };
  for (int i = 0; i < nt; i++)
    for (int j = i + 1; j < nt; j++) {
      Track &a = tracks[i], &b = tracks[j];
      if (drop[i] || drop[j] || distinct_has(a.id, b.id)) continue;
      if (g != group_of(a.kf.src) && g != group_of(b.kf.src)) continue;
      double y[4];
      for (int k = 0; k < 4; k++) y[k] = a.kf.x[k] - b.kf.x[k];
      if (y[0] * y[0] + y[1] * y[1] > 9.0 * (a.kf.P[0][0] + a.kf.P[1][1] + b.kf.P[0][0] + b.kf.P[1][1])) {
        a.merge_t.pop(b.id);
        continue;
      }
      double S[16], sy[4];
      for (int r = 0; r < 4; r++)
        for (int c = 0; c < 4; c++) S[r * 4 + c] = a.kf.P[r][c] + b.kf.P[r][c];
      for (int k = 0; k < 4; k++) sy[k] = y[k];
      double d2 = INF;
      if (lu_solve(4, S, 1, sy)) d2 = dot(y, sy, 4);
      if (d2 < P->MERGE_D2 * 2) {  // 4 dof
        double t0 = a.merge_t.first(b.id, t);
        if (t - t0 >= MERGE_HOLD_S) {
          bool ka_c = a.state != ST_TENT, kb_c = b.state != ST_TENT;
          double ka_t = -a.t_first, kb_t = -b.t_first;
          bool a_ge_b = (ka_c != kb_c) ? (ka_c > kb_c) : (ka_t >= kb_t);
          Track& keep = a_ge_b ? a : b;
          Track& gone = a_ge_b ? b : a;
          keep.hit_frames.unite(gone.hit_frames);
          keep.p = std::max(keep.p, gone.p);
          keep.t_merged = std::max(keep.t_merged, std::max(gone.t_merged, gone.t_update));
          drop[a_ge_b ? j : i] = true;
          any = true;
        }
      } else {
        a.merge_t.pop(b.id);
      }
    }
  if (any) {
    int m = 0;
    for (int i = 0; i < nt; i++)
      if (!drop[i]) {
        if (m != i) tracks[m] = tracks[i];
        m++;
      }
    stat_add(S_merged, static_cast<double>(nt - m));
    nt = m;
  }
}

// ---------------------------------------------------------------------------------------------- end of frame
// could the cameras that delivered a frame in this cycle have shown a track at p?  False only when p is in the view of a camera that
// delivered nothing in this cycle and in the view of none that did.
bool RectTracker::evidence(const double p[2]) const {
  if (!has_fov_cyc || !has_fov) return true;
  return fov_cyc(p) || !fov(p);
}

double RectTracker::tau(Track& trk, const int* confirmed, int nconf, int self_idx) {
  const double p[2] = {trk.kf.x[0], trk.kf.x[1]};
  double r = std::hypot(p[0], p[1]);
  bool in_view = has_fov ? fov(p) : true;
  bool unseen = in_view && !evidence(p);  // in the view of a camera that delivered nothing in this cycle: could not be observed
  bool occl = unseen;
  if (in_view && !unseen) {
    double b = std::atan2(p[1], p[0]);
    for (int k = 0; k < nconf; k++) {
      const Track& o = tracks[confirmed[k]];
      double ro = std::hypot(o.kf.x[0], o.kf.x[1]);
      if (confirmed[k] == self_idx || ro > r - 2.0) continue;
      double half = std::atan2(1.2, ro) + std::atan2(1.0, r);
      double db = std::fabs(pymod(std::atan2(o.kf.x[1], o.kf.x[0]) - b + PI, TWO_PI) - PI);
      if (db < half) { occl = true; break; }
    }
  }
  trk.in_view = in_view;
  trk.occluded = occl;
  if (!in_view) {
    return (P->BESIDE[0] <= p[0] && p[0] <= P->BESIDE[1] && std::fabs(p[1]) <= P->BESIDE[2]) ? P->TAU_BESIDE : P->TAU_OUTVIEW;
  }
  if (occl) return P->TAU_OCCLUDED;
  for (int k = 0; k < P->n_tau_inview; k++)
    if (r < P->TAU_INVIEW[k][0]) return P->TAU_INVIEW[k][1];
  return P->TAU_INVIEW[P->n_tau_inview - 1][1];
}

void RectTracker::end_frame(double dt_frame, double t_frame_start, bool has_bin, int bin) {
  if (!has_bin) frame += 1;
  auto hit = [&](const Track& k) { return has_bin ? k.hit_frames.has(bin) : k.t_update >= t_frame_start - 1e-6; };
  int confirmed[MAXT], nconf = 0;
  for (int i = 0; i < nt; i++)
    if (tracks[i].state == ST_CONF && hit(tracks[i])) confirmed[nconf++] = i;
  bool keep[MAXT];
  for (int i = 0; i < nt; i++) {
    Track& trk = tracks[i];
    keep[i] = false;
    trk.age += 1;
    // a tentative track is charged a miss / an age cycle only when the cycle could have shown it (see evidence())
    const double pk[2] = {trk.kf.x[0], trk.kf.x[1]};
    const bool evid = evidence(pk);
    if (evid) trk.tent_age += 1;
    if (!hit(trk)) {
      if (trk.state == ST_TENT) {
        if (evid) {
          trk.miss += 1;
          if (trk.miss >= P->TENT_MAX_MISS) continue;
        }
      } else {
        trk.miss += 1;
        trk.state = ST_COAST;
        trk.p *= std::exp(-dt_frame / tau(trk, confirmed, nconf, i));
      }
    }
    if (trk.state == ST_TENT && trk.tent_age > n_confirm(trk) + 3) continue;
    double r = std::hypot(trk.kf.x[0], trk.kf.x[1]);
    if (trk.p < P->P_DELETE) continue;
    if (r > P->MAX_RANGE) continue;
    if (trk.state == ST_COAST) {
      double Pa = trk.kf.P[0][0], Pb = trk.kf.P[0][1], Pd = trk.kf.P[1][1];
      double trc = Pa + Pd, det = Pa * Pd - Pb * Pb;
      double sig = std::sqrt(std::max(0.0, trc / 2 + std::sqrt(std::max(0.0, trc * trc / 4 - det))));
      if (sig > std::max(P->SIG_DELETE_ABS, P->SIG_DELETE_REL * r)) continue;
    }
    if (trk.hit_frames.n > 16 && trk.state != ST_TENT) trk.hit_frames.prune_below(frame - 8);
    keep[i] = true;
  }
  int m = 0;
  for (int i = 0; i < nt; i++)
    if (keep[i]) {
      if (m != i) tracks[m] = tracks[i];
      m++;
    }
  nt = m;
  // distinct pairs of tracks that are still alive
  size_t w = 0;
  for (size_t k = 0; k < distinct.size(); k++) {
    int a = static_cast<int>(distinct[k] >> 32), b = static_cast<int>(distinct[k] & 0xffffffffu);
    bool fa = false, fb = false;
    for (int i = 0; i < nt; i++) { fa = fa || tracks[i].id == a; fb = fb || tracks[i].id == b; }
    if (fa && fb) distinct[w++] = distinct[k];
  }
  distinct.resize(w);
  // K2: a coasting track with a rectangle that has not been tied yet is tied now (RectTracker.end_frame)
  for (int i = 0; i < nt; i++) {
    Track& trk = tracks[i];
    if (trk.state != ST_COAST) {
      trk.tied = false;
    } else if (!trk.tied && trk.has_rect) {
#ifdef PODTRACK_TEST_API
      if (test_no_tie) continue;      // test hook: the code of before K2 (old-fixture proof)
#endif
      tie(trk);
      trk.tied = true;
    }
  }
}

// ---------------------------------------------------------------------------------------------- published covariance
static constexpr double OUT_FLOOR_MAX_M = 100.0;   // tracker.py OUT_FLOOR_MAX_M: the most sighting noise (m) the published floor takes

void RectTracker::published_cov(const Track& trk, double P4[4][4]) const { published_cov_of(trk.kf, trk.R_last, P4); }

void RectTracker::published_cov_of(const KF& kf, const double R_last[2][2], double P4[4][4]) const {
  for (int i = 0; i < 4; i++)
    for (int j = 0; j < 4; j++) P4[i][j] = kf.P[i][j];
  double k = P->OUT_VEL_SCALE;
  for (int i = 2; i < 4; i++)
    for (int j = 0; j < 4; j++) P4[i][j] *= k;
  for (int i = 0; i < 4; i++)
    for (int j = 2; j < 4; j++) P4[i][j] *= k;
  double f = P->OUT_POS_FLOOR;
  if (f > 0) {
    double ev[2], V[4];
    eigh(2, &R_last[0][0], ev, V);
    for (int i = 0; i < 2; i++) {
      double u[2] = {V[0 * 2 + i], V[1 * 2 + i]};
      Mat<2, 2> P2;
      for (int a = 0; a < 2; a++)
        for (int b = 0; b < 2; b++) P2.a[a][b] = P4[a][b];
      double up[2];
      vm(u, P2, up);
      double need = std::min(f * f * ev[i], OUT_FLOOR_MAX_M * OUT_FLOOR_MAX_M) - dot(up, u, 2);
      if (need > 0) {
        for (int a = 0; a < 2; a++)
          for (int b = 0; b < 2; b++) P4[a][b] += need * (u[a] * u[b]);
      }
    }
  }
}

// ---------------------------------------------------------------------------------------------- RectTracker.update
static bool equal_box(const double a[4], const double b[4]) { return a[0] == b[0] && a[1] == b[1] && a[2] == b[2] && a[3] == b[3]; }

static bool all_finite(const double* a, int n) {
  for (int i = 0; i < n; i++)
    if (!std::isfinite(a[i])) return false;
  return true;
}

void RectTracker::dedup_new(Meas* meas, int nm, int cam) {
  bool drop[MAXT] = {false};
  bool any = false;
  RectKFConfigI rc{C->rect.fixed_size != 0, C->rect.no_dh != 0, C->rect.sig_scale, C->rect.size_anchor};
  for (int ni = 0; ni < nt; ni++) {
    Track& ntk = tracks[ni];
    if (!(ntk.state == ST_TENT && ntk.t_first == t && ntk.n_meas == 1 && ntk.kf.src == cam)) continue;
    const BoxRec* b = ntk.box_for(cam);
    const Meas* m = nullptr;
    if (b)
      for (int j = 0; j < nm; j++)
        if (equal_box(meas[j].box, b->box)) { m = &meas[j]; break; }
    if (!m || (m->cls != 0 && m->cls != 1)) continue;
    double rng = std::hypot(m->zv[0], m->zv[1]);
    int best = -1;
    double best_kd = 0.0;
    for (int ti = 0; ti < nt; ti++) {
      Track& trk = tracks[ti];
      if (ti == ni || !trk.has_rect || t - trk.t_update > 0.35) continue;
      const BoxRec* bb = trk.box_for(cam);
      if (bb && bb->t == t) continue;  // updated by this very image: a different object
      double dz[2] = {m->zv[0] - trk.rect.x[0], m->zv[1] - trk.rect.x[1]};
      if (std::hypot(dz[0], dz[1]) > std::max(C->pre_m, C->pre_rel * rng)) continue;
      double c_ = std::cos(trk.rect.x[2]), s_ = std::sin(trk.rect.x[2]);
      if (C->dedup_guard &&
          (std::fabs(c_ * dz[0] + s_ * dz[1]) > trk.rect.x[3] / 2 + 1.0 || std::fabs(-s_ * dz[0] + c_ * dz[1]) > trk.rect.x[4] / 2 + 1.0))
        continue;
      if (C->dedup_guard) {
        bool has_corner = false;
        if (m->has_cons)
          for (int q = 0; q < m->cons.n; q++) has_corner = has_corner || m->cons.c[q].typ == 0;
        if (!has_corner) continue;
      }
      double kd;
      if (kp_d2(trk, *m, kd) && kd < C->kp_gate && (best < 0 || kd < best_kd)) { best = ti; best_kd = kd; }
    }
    if (best >= 0) {
      tracks[best].rect.update(m->kpts, m->cls, geom, m->box, rc, C->line2 != 0);
      tracks[best].t_merged = t;
      drop[ni] = true;
      any = true;
      stat_add(S_dup_new_merged);
    }
  }
  if (any) {
    int k = 0;
    for (int i = 0; i < nt; i++)
      if (!drop[i]) {
        if (k != i) tracks[k] = tracks[i];
        k++;
      }
    nt = k;
  }
}

void RectTracker::update(Meas* meas, int nm, int cam) {
  const pt_rect_tracker_config& Cc = *C;
  const double sig_scale = Cc.rect.sig_scale;
  RectKFConfigI rc{Cc.rect.fixed_size != 0, Cc.rect.no_dh != 0, Cc.rect.sig_scale, Cc.rect.size_anchor};
  const CamGeom& camd = geom;
  if (Cc.assoc_rect) {
    for (int i = 0; i < nm; i++)
      if ((meas[i].cls == 0 || meas[i].cls == 1) && !meas[i].has_cons) {
        rf_prep(meas[i].kpts, camd, meas[i].box, sig_scale, meas[i].cons);
        meas[i].has_cons = true;
      }
  }
  tracker_update(meas, nm, cam);
  if (Cc.assoc_rect) dedup_new(meas, nm, cam);
  for (int ti = 0; ti < nt; ti++) {
    Track& trk = tracks[ti];
    const BoxRec* b = trk.box_for(cam);
    if (!b || b->t != t || trk.t_update != t) continue;
    const Meas* mp = nullptr;
    for (int j = 0; j < nm; j++)
      if (equal_box(meas[j].box, b->box)) { mp = &meas[j]; break; }
    if (!mp) continue;
    const Meas& m = *mp;
    bool cls_ok = Cc.line2 ? (m.cls == 0 || m.cls == 1 || m.cls == 2 || m.cls == 4) : (m.cls == 0 || m.cls == 1);
    if (!cls_ok) continue;
    if (Cc.standing && (m.cls == 0 || m.cls == 1) && (trk.cls() == 0 || trk.cls() == 1)) stand(trk, m, cam);
    bool has_r = trk.has_rect;
    if (m.cls == 2 || m.cls == 4) {
      // riders / parked two-wheelers: a LINE SEGMENT (front wheel contact kp0 = kp1, rear kp2 = kp3, centre kp4) = the
      // rectangle model with a narrow fixed width; heading from the front -> rear axis
      if (!has_r) {
        const double(*kp)[3] = m.kpts;
        int fr = -1, re = -1;
        for (int j = 0; j < 2 && fr < 0; j++)
          if (kp[j][2] >= 0.3) fr = j;
        for (int j = 2; j < 4 && re < 0; j++)
          if (kp[j][2] >= 0.3) re = j;
        if (fr < 0 || re < 0) continue;
        double pf[2], pr[2], J1[2][2];
        bool okf, okr;
        double qf[2] = {kp[fr][0], kp[fr][1]}, qr[2] = {kp[re][0], kp[re][1]};
        pix_to_plane_ok(camd, qf, okf, pf, J1);
        pix_to_plane_ok(camd, qr, okr, pr, J1);
        if (!okf || !okr || std::hypot(pf[0] - pr[0], pf[1] - pr[1]) < 0.3) continue;
        FitOpts fo;
        fo.has_init = true;
        fo.init[0] = 0.5 * (pf[0] + pr[0]);
        fo.init[1] = 0.5 * (pf[1] + pr[1]);
        fo.init[2] = std::atan2(pf[1] - pr[1], pf[0] - pr[0]);
        fo.fixed_size = false;
        fo.free_dh = false;
        fo.sig_scale = sig_scale;
        fo.line2 = Cc.line2 != 0;
        FitResult f;
        if (rf_fit(m.kpts, m.cls, camd, m.box, fo, f)) {
          Mat<6, 6> info, P6;
          for (int a = 0; a < 6; a++)
            for (int c = 0; c < 6; c++) info.a[a][c] = f.info[a][c];
          if (!inv<6>(info, P6)) continue;
          if (all_finite(&P6.a[0][0], 36) && rf_cov_ok(P6.a, f.s)) {  // else keep the point state, retry next detection
            new_rect(trk, f.s, P6.a, 0.0);
            stat_add(S_line_init);
          }
        }
        continue;
      }
    }
    if (has_r && Cc.assoc_rect) {
      double kd;
      if (kp_d2(trk, m, kd)) {
        stat_add(kd < 1 ? S_matched_kd_lt1 : (kd < 3 ? S_matched_kd_1_3 : (kd < 9 ? S_matched_kd_3_9 : S_matched_kd_ge9)));
        if (kd > 2 * Cc.kp_gate && Cc.kp_fallback) {
          trk.has_rect = false;
          has_r = false;
          stat_add(S_rect_reinit_kd);
        }
      }
    }
    bool slave = Cc.assoc_rect && Cc.slave;
    int cls_sz = (slave && (trk.cls() == 0 || trk.cls() == 1)) ? trk.cls() : m.cls;
    if (Cc.longveh && (m.cls == 0 || m.cls == 1)) {
      // TRACK-OWNED size class: a track becomes "long" for good when its 'large vehicle' votes reach long_share of its
      // vehicle votes, or one view shows the body running farther along the track's heading than a car is long
      double vl = trk.votes.get(1), vc = trk.votes.get(0);
      bool lng = trk.is_long;
      if (!lng && vl >= Cc.long_share * (vl + vc) && vl >= 0.45) {
        lng = true;
        stat_add(S_long_by_votes);
      }
      if (!lng && has_r) {
        Cons tmp;
        const Cons* cons;
        if (m.has_cons && m.cons.n > 0) cons = &m.cons;
        else { rf_prep(m.kpts, camd, m.box, sig_scale, tmp); cons = &tmp; }
        double f_[2] = {std::cos(trk.rect.x[2]), std::sin(trk.rect.x[2])};
        double smin = INF, smax = -INF;
        for (int q = 0; q < cons->n; q++) {
          double d[2] = {cons->c[q].g[0] - trk.rect.x[0], cons->c[q].g[1] - trk.rect.x[1]};
          double s_ = dot(d, f_, 2);
          smin = std::min(smin, s_);
          smax = std::max(smax, s_);
        }
        if (cons->n >= 2 && smax - smin > Cc.long_extent) {
          trk.long_ext_n += 1;
          if (trk.long_ext_n >= Cc.long_n) {
            lng = true;
            stat_add(S_long_by_extent);
          }
        }
      }
      if (lng && !trk.is_long) {
        trk.is_long = true;
        if (has_r) {  // re-open the size so the length can move to what is seen
          trk.rect.P[3][3] = std::max(trk.rect.P[3][3], 2.5 * 2.5);
          trk.rect.P[4][4] = std::max(trk.rect.P[4][4], 0.25 * 0.25);
        }
      }
      cls_sz = (trk.is_long || trk.cls() == 1) ? 1 : 0;
    }
    if (has_r) {
      trk.rect.update(m.kpts, cls_sz, camd, m.box, rc, Cc.line2 != 0);
      double rg_ = std::hypot(trk.kf.x[0], trk.kf.x[1]);
      double d = std::hypot(trk.rect.x[0] - trk.kf.x[0], trk.rect.x[1] - trk.kf.x[1]);
      bool bad = !all_finite(trk.rect.x, 7) || std::fabs(trk.rect.x[6]) > 70.0;
      if (!(slave && rg_ < 30.0)) bad = bad || d > std::max(2.0, 0.15 * rg_);
      if (bad) {
        trk.has_rect = false;
        has_r = false;
        stat_add(S_rect_reinit);
        stat_add(rg_ < 15 ? S_rect_reinit_lt15m : (rg_ < 30 ? S_rect_reinit_15_30m : S_rect_reinit_ge30m));
      }
    }
    if (has_r) {
      double rg_ = std::hypot(trk.kf.x[0], trk.kf.x[1]);
      stat_add(rg_ < 15 ? S_rect_update_lt15m : (rg_ < 30 ? S_rect_update_15_30m : S_rect_update_ge30m));
      if (slave && rg_ < 30.0) {
        // The rectangle IS the state inside 30 m: the point filter is overwritten from it (off in the record)
        KF& kf = trk.kf;
        const RectKF& r = trk.rect;
        double c_ = std::cos(r.x[2]), s_ = std::sin(r.x[2]);
        kf.x[0] = r.x[0]; kf.x[1] = r.x[1];
        for (int j = 0; j < 5; j++) { kf.P[0][j] = 0.0; kf.P[1][j] = 0.0; kf.P[j][0] = 0.0; kf.P[j][1] = 0.0; }
        for (int a = 0; a < 2; a++)
          for (int b = 0; b < 2; b++) kf.P[a][b] = r.P[a][b] + (a == b ? 0.05 * 0.05 : 0.0);
        kf.x[2] = r.x[6] * c_;
        kf.x[3] = r.x[6] * s_;
        Mat<2, 2> Rm, Dg = zeros<2, 2>();
        Rm.a[0][0] = c_; Rm.a[0][1] = -s_; Rm.a[1][0] = s_; Rm.a[1][1] = c_;
        Dg.a[0][0] = r.P[6][6] + 0.25;
        Dg.a[1][1] = r.x[6] * r.x[6] * r.P[2][2] + 0.25;
        for (int j = 0; j < 5; j++) { kf.P[2][j] = 0.0; kf.P[3][j] = 0.0; kf.P[j][2] = 0.0; kf.P[j][3] = 0.0; }
        Mat<2, 2> Pv = mm(mm(Rm, Dg), pt::tr(Rm));
        for (int a = 0; a < 2; a++)
          for (int b = 0; b < 2; b++) kf.P[2 + a][2 + b] = Pv.a[a][b];
        stat_add(S_slaved);
      }
    }
    if (!has_r) {
      FitOpts fo;
      fo.fixed_size = false;
      fo.free_dh = false;
      fo.sig_scale = sig_scale;
      fo.line2 = Cc.line2 != 0;
      FitResult f;
      if (rf_fit(m.kpts, cls_sz, camd, m.box, fo, f)) {
        Mat<6, 6> info, P6;
        for (int a = 0; a < 6; a++)
          for (int c = 0; c < 6; c++) info.a[a][c] = f.info[a][c];
        if (!inv<6>(info, P6)) continue;
        if (all_finite(&P6.a[0][0], 36) && rf_cov_ok(P6.a, f.s)) {  // else keep the point state, retry next detection
          new_rect(trk, f.s, P6.a, v0(f.s[2]));
          stat_add(S_rect_init);
        }
      }
    }
  }
  for (int i = 0; i < nt; i++)
    if (tracks[i].standing) set_standing(tracks[i]);
}

}  // namespace pt
