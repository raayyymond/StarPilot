// Port of the per-frame path of track/pod_tracker.py (docs/POD_TRACKER_LATENCY_ONE_STATE.md, T1-T3): frame / tick / out-of-sequence / the slow path
// on the 0.1 s grid / snapshot.  Every function names its Python counterpart; the arithmetic is the cycle path's, moved, not changed.
#include <cstdio>
#include <cstring>

#include "internal.hpp"

namespace pt {

namespace {
struct DetIn {
  double box[4];
  double score;
  int cls;
  double kpts[5][3];
};

void kp_box_local(const double kp[15], int width, int height, double box[4]) {
  double x1 = kp[0], x2 = kp[0], y1 = kp[1], y2 = kp[1];
  for (int i = 1; i < 5; i++) {
    x1 = std::min(x1, kp[i * 3]);
    x2 = std::max(x2, kp[i * 3]);
    y1 = std::min(y1, kp[i * 3 + 1]);
    y2 = std::max(y2, kp[i * 3 + 1]);
  }
  y1 = y1 - 0.6 * (x2 - x1);
  box[0] = std::max(0.0, x1);
  box[1] = std::max(0.0, y1);
  box[2] = std::min(width - 1.0, x2);
  box[3] = std::min(height - 1.0, y2);
}

const double NOMINAL_[4] = {1.68 + 3.3, 1.68, -1.68, -1.68 - 3.3};
const double E_NOM_[2] = {6.0, -6.0};
}  // namespace

void Core::timing_reset() {
  mode = 0;
  has_bin_closed = false;
  bin_closed = 0;
  pend.clear();
  sides_hit.clear();
  ring.clear();
  for (int i = 0; i < 2; i++) {
    zone_last[i] = ZoneLast();
    zone_last[i].reason[0] = 0;
    std::memset(&zone_last[i].z, 0, sizeof zone_last[i].z);
    lane_last_rect[i] = true;
    lane_last_occ[i] = false;
    unk_has[i] = false;
    unk_reason[i][0] = 0;
  }
  for (int i = 0; i < REF_COUNT; i++) refused_by[i] = 0;
  oos_frames = 0;
  last_close_frames = 0;
  lanes_late = 0;
}

// ---------------------------------------------------------------- _measurements (the body of the cycle path's per-frame block)
bool Core::prepare(const pt_camera_frame& f, const double T[12], CamGeom& g) {
  const pt_config& C = cfg;
  const pt_camera_calib& calib = cams[f.cam];
  static thread_local std::vector<DetIn> dets;
  dets.clear();
  for (int i = 0; i < f.n_det; i++) {
    const pt_detection& d = f.det[i];
    if (d.score < C.min_score) continue;
    if (static_cast<int>(dets.size()) >= PT_MAX_DETS) { dropped_dets++; continue; }
    DetIn di;
    if (d.has_box) for (int k = 0; k < 4; k++) di.box[k] = d.box[k];
    else kp_box_local(d.kp, calib.width, calib.height, di.box);
    di.score = d.score;
    di.cls = d.cls;
    for (int k = 0; k < 5; k++) for (int q = 0; q < 3; q++) di.kpts[k][q] = d.kp[k * 3 + q];
    dets.push_back(di);
  }
  double bscale = 1.0;
  if (C.plane_enabled) {
    CamGeom g0;
    cam_geom(calib, T, nullptr, nullptr, g0);
    CamPlaneEstimator& est = pe[f.cam];
    if (!pe_init[f.cam]) { est.init(calib.plane_n, calib.plane_h, g0.rt, g0.fw); pe_init[f.cam] = true; }
    est.predict(f.t);
    if (C.plane_imu && f.has_gravity) {
      std::vector<GravSample>& hist = ghist[f.cam];
      GravSample gs;
      gs.t = f.t;
      for (int k = 0; k < 3; k++) gs.g[k] = f.gravity_cam[k];
      hist.push_back(gs);
      size_t drop = 0;
      while (drop < hist.size() && hist[drop].t < f.t - C.imu_window_s) drop++;
      if (drop) hist.erase(hist.begin(), hist.begin() + static_cast<long>(drop));
      double mean[3];
      for (int k = 0; k < 3; k++) {
        double acc = 0.0;
        for (size_t i = 0; i < hist.size(); i++) acc += hist[i].g[k];
        mean[k] = acc / static_cast<double>(hist.size());
      }
      double om[2];
      imu_omega(gs.g, mean, g0.rt, g0.fw, om);
      if (f.has_noise) { om[0] += f.imu_omega_noise[0]; om[1] += f.imu_omega_noise[1]; }
      est.set_imu(om);
    }
    if (C.plane_scene) {
      for (const DetIn& d : dets) {
        if (d.cls > 1 || d.score < 0.5) continue;
        MeasureOut mo;
        if (measure(d.box, d.score, d.cls, d.kpts, g0, 0.3, false, true, mo) && mo.has_c_size && est.observe(mo.c_size)) {}
      }
    }
    double sig = C.plane_scene ? est.pitch_sigma() : PLANE_SIG0;
    double n3[3];
    est.normal(n3);
    double hc = est.height();
    cam_geom(calib, T, n3, &hc, g);
    bscale = sig / B_SIGMA;
  } else {
    cam_geom(calib, T, nullptr, nullptr, g);
  }
  meas_buf.clear();
  for (const DetIn& d : dets) {
    MeasureOut mo;
    if (!measure(d.box, d.score, d.cls, d.kpts, g, C.kconf, C.use_rect_img != 0, false, mo)) continue;
    Meas m = Meas();
    g.to_vehicle(mo.P3, mo.R, m.zv, m.Rv);
    if (mo.plane) {
      bias_col(m.zv, g.b, g.h, m.hb);
      m.hb[0] *= bscale;
      m.hb[1] *= bscale;
    } else {
      m.hb[0] = m.hb[1] = 0.0;
    }
    if (mo.has_yaw) {
      double th = mo.yaw;
      double d3[3];
      for (int k = 0; k < 3; k++) d3[k] = (-std::sin(th)) * g.rt[k] + std::cos(th) * g.fw[k];
      Mat<2, 3> Mm;
      for (int i = 0; i < 2; i++) for (int j = 0; j < 3; j++) Mm.a[i][j] = g.M[i][j];
      double dv[2];
      mv(Mm, d3, dv);
      m.has_yaw_v = true;
      m.yaw_v = std::atan2(dv[1], dv[0]);
    }
    const double B2 = B_SIGMA * B_SIGMA;
    for (int i = 0; i < 2; i++)
      for (int j = 0; j < 2; j++) m.Rtot[i][j] = m.Rv[i][j] + B2 * (m.hb[i] * m.hb[j]);
    m.score = d.score;
    m.cls = d.cls;
    for (int k = 0; k < 4; k++) m.box[k] = d.box[k];
    m.cam = f.cam;
    m.kind = mo.kind;
    for (int k = 0; k < 5; k++) for (int q = 0; q < 3; q++) m.kpts[k][q] = d.kpts[k][q];
    m.has_cons = false;
    meas_buf.push_back(m);
  }
  return true;
}

// ---------------------------------------------------------------- refusal rules (PodTracker._refusal)
int Core::timing_refusal(const pt_camera_frame& f, double now, bool has_now) const {
  if (f.cam < 0 || f.cam >= MAXC || !active[f.cam]) return REF_CAMERA;
  if (!ego.ready()) return REF_EGO;
  if (!std::isfinite(f.t) || (has_now && !std::isfinite(now))) return REF_TIME;
  if (has_now && f.t > now + CLOCK_BOUND_S) return REF_FUTURE;
  if (has_now && now - f.t > FRAME_AGE_MAX_S) return REF_AGE;
  for (int i = 0; i < nlast; i++)
    if (last[i].cam == f.cam && f.t <= last[i].t) return REF_NOT_NEWER;
  if (has_bin_closed && bin_of(f.t) <= bin_closed) return REF_CLOSED_BIN;
  return REF_NONE;
}

// ---------------------------------------------------------------- the ring of saved states (PodTracker._push_ring)
void Core::push_ring() {
  if (!has_t_prev) return;
  if (!ring.empty() && ring.back().t == t_prev && ring.back().seq == tracker.seq) return;
  RingEnt e;
  e.t = t_prev;
  e.seq = tracker.seq;
  e.snaps.reserve(static_cast<size_t>(tracker.nt));
  for (int i = 0; i < tracker.nt; i++) {
    const Track& k = tracker.tracks[i];
    TrackSnap s;
    s.id = k.id;
    for (int a = 0; a < 5; a++) {
      s.x[a] = k.kf.x[a];
      for (int b = 0; b < 5; b++) s.P[a][b] = k.kf.P[a][b];
    }
    s.q_scale = k.kf.q_scale;
    s.has_rect = k.has_rect;
    if (k.has_rect) {
      for (int a = 0; a < 7; a++) {
        s.rx[a] = k.rect.x[a];
        for (int b = 0; b < 7; b++) s.rP[a][b] = k.rect.P[a][b];
      }
    }
    e.snaps.push_back(s);
  }
  ring.push_back(std::move(e));
  while (!ring.empty() && ring.front().t < t_prev - RING_S) ring.pop_front();
}

static void load_snap(Track& k, const Core::TrackSnap& s) {
  for (int a = 0; a < 5; a++) {
    k.kf.x[a] = s.x[a];
    for (int b = 0; b < 5; b++) k.kf.P[a][b] = s.P[a][b];
  }
  k.kf.q_scale = s.q_scale;
  if (k.has_rect && s.has_rect) {
    for (int a = 0; a < 7; a++) {
      k.rect.x[a] = s.rx[a];
      for (int b = 0; b < 7; b++) k.rect.P[a][b] = s.rP[a][b];
    }
  }
}

static void save_snap(const Track& k, Core::TrackSnap& s) {
  s.id = k.id;
  for (int a = 0; a < 5; a++) {
    s.x[a] = k.kf.x[a];
    for (int b = 0; b < 5; b++) s.P[a][b] = k.kf.P[a][b];
  }
  s.q_scale = k.kf.q_scale;
  s.has_rect = k.has_rect;
  if (k.has_rect) {
    for (int a = 0; a < 7; a++) {
      s.rx[a] = k.rect.x[a];
      for (int b = 0; b < 7; b++) s.rP[a][b] = k.rect.P[a][b];
    }
  }
}

// ---------------------------------------------------------------- published records (PodTracker._records)
void Core::records(bool count) {
  RectTracker& tr = tracker;
  const pt_params& P = cfg.params;
  outs.clear();
  for (int ti = 0; ti < tr.nt; ti++) {
    Track& trk = tr.tracks[ti];
    if (trk.state == ST_TENT) continue;
    if (trk.state == ST_COAST && trk.p < P.P_OUTPUT) continue;
    double P4[4][4];
    tr.published_cov(trk, P4);
    OutRec rec;
    std::memset(&rec, 0, sizeof rec);
    rec.id = trk.id;
    rec.cls = trk.cls();
    for (int k = 0; k < 4; k++) rec.x[k] = trk.kf.x[k];
    rec.has_yaw = trk.has_yaw;
    rec.yaw = trk.yaw;
    rec.state = trk.state;
    rec.age = trk.age;
    rec.p_exist = round3(trk.p);
    bool withheld = false;
    if (trk.has_rect) {
      const double gate_d = std::hypot(trk.rect.x[0] - trk.kf.x[0], trk.rect.x[1] - trk.kf.x[1]);
      const double gate_thr = std::max(RECT_GATE_M, RECT_GATE_REL * std::hypot(trk.kf.x[0], trk.kf.x[1]));
      withheld = gate_d > gate_thr;
      if (withheld && count) tr.stat_add(S_rect_withheld);
    }
    const bool pub = trk.has_rect && !withheld;
    rec.has_rect = pub;
    if (pub) {
      for (int k = 0; k < 7; k++) rec.rect[k] = trk.rect.x[k];
      for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) rec.rect_P[i * 3 + j] = trk.rect.P[i][j];
    }
    for (int i = 0; i < 2; i++) for (int j = 0; j < 2; j++) rec.P2[i * 2 + j] = P4[i][j];
    rec.is_long = trk.is_long;
    if (static_cast<int>(outs.size()) >= PT_MAX_TRACKS) { dropped_other++; continue; }
    outs.push_back(rec);
  }
}

// ---------------------------------------------------------------- one side's verdict (SideZone.update + PodTracker._zone_eval / _remember)
void Core::zone_eval(int zi, double tz, pt_zone_out& Z, bool& changed) {
  const int sd = zi == 0 ? 1 : -1;
  const pt_zone_config& zc = cfg.zone;
  const int nouts = static_cast<int>(outs.size());
  double x0, x1, y0, y1;
  zone_bsz(zc, sd, x0, x1, y0, y1);
  double q = 1.0;
  std::memset(&Z, 0, sizeof Z);
  for (int i = 0; i < nouts; i++) {
    double po = p_overlap(outs[static_cast<size_t>(i)], x0, x1, y0, y1, zc.scale);
    if (po > 0) {
      const double pe = outs[static_cast<size_t>(i)].p_exist;
      q *= 1.0 - (std::isfinite(pe) ? std::min(1.0, pe) : 1.0) * po;
      Z.ids[Z.n_ids++] = outs[static_cast<size_t>(i)].id;
    }
  }
  const double p = 1.0 - q;
  const bool raw_on = p >= zc.p_on;
  SideZoneState& zs = zones[zi];
  if (raw_on) { zs.last_on_t = tz; zs.has_last_on = true; }
  const bool on = raw_on || (zs.has_last_on && tz - zs.last_on_t <= zc.hold_s + zc.hold_tol_s);
  const char* reason = unk_has[zi] ? unk_reason[zi] : nullptr;
  bool has_reason = reason != nullptr;
  if (!has_reason && tz - t_start < zc.warmup_s) { reason = "warmup"; has_reason = true; }
  Z.state = has_reason ? 2 : (on ? 0 : 1);
  Z.p_occupied = p;
  Z.raw_on = raw_on;
  Z.on_hold = on;
  Z.has_reason = has_reason;
  if (has_reason) {
    std::strncpy(Z.unknown_reason, reason, PT_REASON_LEN - 1);
    Z.unknown_reason[PT_REASON_LEN - 1] = 0;
  }
  Z.lane_mode_rect = lane_last_rect[zi];
  Z.lane_occupied = lane_last_occ[zi];
  Z.has_strip = 0;
  ZoneLast& zl = zone_last[zi];
  changed = !zl.has || zl.state != Z.state || zl.has_reason != (Z.has_reason != 0) ||
            (Z.has_reason && std::strncmp(zl.reason, Z.unknown_reason, PT_REASON_LEN) != 0);
  zl.has = true;
  zl.state = Z.state;
  zl.has_reason = Z.has_reason != 0;
  std::memcpy(zl.reason, Z.unknown_reason, PT_REASON_LEN);
  zl.z = Z;
}

void Core::snapshot_zones(double t, const OutRec*, int) {
  for (int zi = 0; zi < 2; zi++) {
    if (zone_last[zi].has) {
      out->zones[zi] = zone_last[zi].z;
    } else {
      bool ch;
      zone_eval(zi, t, out->zones[zi], ch);
    }
  }
}

// ---------------------------------------------------------------- PodTracker.frame
int Core::frame(const pt_camera_frame& f, double now, bool has_now, pt_frame_result* res) {
  if (mode == 1) {
    std::snprintf(err, sizeof err, "frame: this tracker runs per cycle (pt_step)");
    return PT_ERR_ARG;
  }
  mode = 2;
  std::memset(res, 0, sizeof *res);
  res->t = f.t;
  const int why = timing_refusal(f, now, has_now);
  if (why != REF_NONE) {
    refused_by[why]++;
    refused++;
    res->accepted = 0;
    res->reason = why;
    res->side = (f.cam >= 0 && f.cam < MAXC && active[f.cam]) ? side_of(f.cam) : 0;
    res->has_t_core = has_t_prev;
    res->t_core = has_t_prev ? t_prev : 0.0;
    return PT_OK;
  }
  const double m = f.t;
  const long long b = bin_of(m);
  const int zi = side_of(f.cam) == 1 ? 0 : 1;
  const pt_camera_calib& calib = cams[f.cam];
  if (!has_t_start) { t_start = m; has_t_start = true; }
  double T[12];
  for (int i = 0; i < 12; i++) T[i] = f.has_T ? f.T_cam_to_vehicle[i] : calib.T_cam_to_vehicle[i];
  const bool oos = has_t_prev && m < t_prev;
  CamGeom g;
  bool changed = false;
  pt_zone_out Z;
  if (!oos) {
    if (has_t_prev && m > t_prev) push_ring();
    prepare(f, T, g);
    EgoMotion ego_m = has_t_prev ? ego.motion(t_prev, m) : EgoMotion::zero();
    tracker.frame = static_cast<int>(b);
    tracker.predict(m, ego_m);
    tracker.geom = g;
    tracker.has_geom = true;
    tracker.update(meas_buf.data(), static_cast<int>(meas_buf.size()), f.cam);
    t_prev = m;
    has_t_prev = true;
    records(false);
    zone_eval(zi, m, Z, changed);
  } else {
    int nm = 0;
    frame_oos(f, calib, T, m, b, zi, g, Z, changed, nm);
  }
  int li = -1;
  for (int i = 0; i < nlast; i++) if (last[i].cam == f.cam) li = i;
  if (li < 0) { li = nlast++; last[li].cam = f.cam; }
  last[li].t = m;
  for (int i = 0; i < 12; i++) last[li].T[i] = T[i];
  PendFrame pf;
  pf.cam = f.cam;
  pf.t = m;
  for (int i = 0; i < 12; i++) pf.T[i] = T[i];
  pf.g = g;
  pf.n_lane = f.n_lane;
  for (int k = 0; k < f.n_lane; k++) {
    OwnedLane ol;
    ol.kind = f.lanes[k].kind;
    ol.score = f.lanes[k].score;
    ol.pts.assign(f.lanes[k].pts, f.lanes[k].pts + 2 * static_cast<size_t>(f.lanes[k].n_pts));
    pf.lines.push_back(std::move(ol));
  }
  pend[b].push_back(std::move(pf));
  sides_hit[b] |= (zi == 0 ? 1u : 2u);
  if (oos) oos_frames++;
  res->accepted = 1;
  res->reason = REF_NONE;
  res->side = zi == 0 ? 1 : -1;
  res->oos = oos;
  res->changed = changed;
  res->t_core = t_prev;
  res->has_t_core = 1;
  res->zone = Z;
  return PT_OK;
}

// ---------------------------------------------------------------- PodTracker._frame_oos
void Core::frame_oos(const pt_camera_frame& f, const pt_camera_calib&, const double T[12], double m, long long b, int zi, CamGeom& g, pt_zone_out& Z,
                     bool& changed, int& nmeas) {
  RectTracker& tr = tracker;
  const double t_core = t_prev;
  struct Scratch { int id; TrackSnap snap; double t_update; };
  std::vector<Scratch> scratch;
  scratch.reserve(static_cast<size_t>(tr.nt));
  for (int i = 0; i < tr.nt; i++) {
    Scratch s;
    s.id = tr.tracks[i].id;
    save_snap(tr.tracks[i], s.snap);
    s.t_update = tr.tracks[i].t_update;
    scratch.push_back(s);
  }
  const int seq0 = tr.seq;
  const bool saved_has_t = tr.has_t;
  const double saved_t = tr.t, saved_v0 = tr.ego_v[0], saved_v1 = tr.ego_v[1], saved_yr = tr.yaw_rate;
  const int saved_frame = tr.frame;
  const RingEnt* snap = nullptr;
  for (const RingEnt& e : ring)
    if (e.t <= m) snap = &e;
  const EgoMotion ego_back = ego.motion(m, t_core);
  tr.frame = static_cast<int>(b);
  const bool has_fwd = snap != nullptr && snap->t < m;
  EgoMotion ego_fwd = EgoMotion::zero();
  if (has_fwd) ego_fwd = ego.motion(snap->t, m);
  for (int i = 0; i < tr.nt; i++) {
    Track& k = tr.tracks[i];
    const TrackSnap* st = nullptr;
    if (snap)
      for (const TrackSnap& s : snap->snaps)
        if (s.id == k.id) { st = &s; break; }
    if (st != nullptr && k.seq <= snap->seq) {
      load_snap(k, *st);
      if (has_fwd) tr.predict_track(k, ego_fwd);
    } else {
      tr.unpredict_track(k, ego_back);
    }
  }
  const EgoMotion ego_u = has_fwd ? ego_fwd : EgoMotion::zero();
  prepare(f, T, g);
  nmeas = static_cast<int>(meas_buf.size());
  tr.t = m;
  tr.has_t = true;
  tr.ego_v[0] = ego_u.speed;
  tr.ego_v[1] = 0.0;
  tr.yaw_rate = ego_u.yaw_rate;
  tr.geom = g;
  tr.has_geom = true;
  tr.skip_merge = true;
  tr.update(meas_buf.data(), static_cast<int>(meas_buf.size()), f.cam);
  tr.skip_merge = false;
  records(false);
  zone_eval(zi, m, Z, changed);
  const EgoMotion ego_up = ego.motion(m, t_core);
  for (int i = 0; i < tr.nt; i++) {
    Track& k = tr.tracks[i];
    const Scratch* s = nullptr;
    for (const Scratch& c : scratch)
      if (c.id == k.id) { s = &c; break; }
    if (s == nullptr || k.seq > seq0) {
      tr.predict_track(k, ego_up);
      if (s != nullptr) k.t_update = std::max(s->t_update, k.t_update);
    } else {
      load_snap(k, s->snap);
    }
  }
  tr.has_t = saved_has_t;
  tr.t = saved_t;
  tr.ego_v[0] = saved_v0;
  tr.ego_v[1] = saved_v1;
  tr.yaw_rate = saved_yr;
  tr.frame = saved_frame;
}

// ---------------------------------------------------------------- lane + edge state of a closed bin (PodTracker._lane_state)
void Core::lane_state(double t, double Tend[3][3], double Tei[3][3], const std::vector<PendFrame>& recs, const pt_comma_lanes* comma, int nvc,
                      double dt_frame) {
  const pt_lane_config& L = cfg.lane;
  if (ego.ready()) {
    if (has_t_lane) {
      double Tl[3][3], Tli[3][3], D[3][3];
      ego.T(t_lane, Tl);
      inv3(Tl, Tli);
      mul3(Tli, Tend, D);
      double dx = D[0][2], dy = D[1][2], dpsi = std::atan2(D[1][0], D[0][0]);
      lm.predict(dx, dy, dpsi, dt_frame);
      if (has_em) em.predict(dx, dy, dpsi, dt_frame);
    }
    t_lane = t;
    has_t_lane = true;
  }
  if (comma != nullptr) {
    comma_consume(*comma, L, co);
    for (int k = 0; k < 4; k++)
      if (co.present[k]) lm.update(k, co.x[k].data(), co.y[k].data(), co.sg[k].data(), static_cast<int>(co.x[k].size()));
  }
  DF.clear();
  for (const PendFrame& pf : recs) {
    if (pf.n_lane < 0) continue;
    std::vector<pt_lane_line> ll(static_cast<size_t>(std::max(1, pf.n_lane)));
    for (int k = 0; k < pf.n_lane; k++) {
      ll[static_cast<size_t>(k)].kind = pf.lines[static_cast<size_t>(k)].kind;
      ll[static_cast<size_t>(k)].score = pf.lines[static_cast<size_t>(k)].score;
      ll[static_cast<size_t>(k)].n_pts = static_cast<int>(pf.lines[static_cast<size_t>(k)].pts.size() / 2);
      ll[static_cast<size_t>(k)].pts = pf.lines[static_cast<size_t>(k)].pts.data();
    }
    pt_camera_frame view;
    std::memset(&view, 0, sizeof view);
    view.cam = pf.cam;
    view.t = pf.t;
    view.n_lane = pf.n_lane;
    view.lanes = ll.data();
    double Tf[3][3], D_[3][3];
    ego.T(pf.t, Tf);
    mul3(Tei, Tf, D_);
    const pt_camera_calib& calib = cams[pf.cam];
    double ego_row = calib.has_ego_mask_row ? calib.ego_mask_row : 1e9;
    project_lines(view, pf.g, D_, ego_row, L, DF);
  }
  lane_meas(DF, lm, L, lmo);
  for (int k = 0; k < 4; k++)
    if (!lmo.xs[k].empty()) lm.update(k, lmo.xs[k].data(), lmo.ys[k].data(), lmo.sg[k].data(), static_cast<int>(lmo.xs[k].size()));
  if (has_em) {
    edge_meas(DF, em, lm, L, lmo);
    for (int k = 0; k < 2; k++)
      if (!lmo.xs[k].empty()) em.update(k, lmo.xs[k].data(), lmo.ys[k].data(), lmo.sg[k].data(), static_cast<int>(lmo.xs[k].size()));
  }
  lm.end_frame(views_cyc, nvc, L.r_max, L.band_top, dt_frame);
  if (has_em) em.end_frame(views_cyc, nvc, L.r_max, L.band_top, dt_frame);
  if (L.c1) lane_heading_update(tracker, lm, L, dt_frame);
}

// ---------------------------------------------------------------- PodTracker._close_bin
int Core::close_bin(long long b, const pt_comma_lanes* comma, pt_tick_result* res) {
  RectTracker& tr = tracker;
  const double E = static_cast<double>(b + 1) * BIN_S;
  std::vector<PendFrame> recs;
  auto it = pend.find(b);
  if (it != pend.end()) { recs = std::move(it->second); pend.erase(it); }
  unsigned hit_sides = 0;
  auto is = sides_hit.find(b);
  if (is != sides_hit.end()) { hit_sides = is->second; sides_hit.erase(is); }
  bin_closed = b;
  has_bin_closed = true;
  if (!has_t_prev || !ego.ready()) return PT_OK;
  if (E > t_prev) {
    tr.predict(E, ego.motion(t_prev, E));
    t_prev = E;
  }
  const double t = t_prev;
  const double dt_frame = cfg.has_frame_dt ? cfg.frame_dt : BIN_S;
  double Tend[3][3], Tei[3][3];
  ego.T(t, Tend);
  inv3(Tend, Tei);
  int nv = 0, nvc = 0;
  for (int i = 0; i < nlast; i++) {
    if (t - last[i].t <= cfg.view_max_age_s) {
      const pt_camera_calib& c = cams[last[i].cam];
      double Ti[3][3], D[3][3];
      ego.T(last[i].t, Ti);
      mul3(Tei, Ti, D);
      views[nv].at_cycle_end(c.K, last[i].T, D, c.plane_h, c.width, c.height, c.has_ego_mask_row != 0, c.ego_mask_row);
      bool delivered = false;
      for (const PendFrame& pf : recs) delivered = delivered || pf.cam == last[i].cam;
      if (delivered) views_cyc[nvc++] = views[nv];
      nv++;
    }
  }
  tr.fov.views = views;
  tr.fov.nv = nv;
  tr.has_fov = true;
  tr.fov_cyc.views = views_cyc;
  tr.fov_cyc.nv = nvc;
  tr.has_fov_cyc = true;
  tr.end_frame(dt_frame, t, true, static_cast<int>(b));
  lane_state(t, Tend, Tei, recs, comma, nvc, dt_frame);
  cycle += 1;
  t_cycle = t;
  has_t_cycle = true;
  last_close_frames = static_cast<int>(recs.size());
  records(true);
  for (int zi = 0; zi < 2; zi++) {
    LaneZone lz;
    lane_zone(lm, outs.data(), static_cast<int>(outs.size()), zi == 0 ? 1 : -1, cfg.zone, lz);
    lane_last_rect[zi] = lz.mode_rect;
    lane_last_occ[zi] = lz.occ;
  }
  for (int zi = 0; zi < 2; zi++) {
    if (hit_sides & (zi == 0 ? 1u : 2u)) continue;
    if (res != nullptr && res->n < 64 * 2) {
      const int k = res->n++;
      bool ch;
      zone_eval(zi, t, res->zone[k], ch);
      res->side[k] = zi == 0 ? 1 : -1;
      res->changed[k] = ch;
    } else {
      pt_zone_out Zs;
      bool ch;
      zone_eval(zi, t, Zs, ch);
    }
  }
  ring.clear();
  push_ring();
  return PT_OK;
}

void Core::restart_timing(long long b_last) {
  const pt_lane_config& L = cfg.lane;
  tracker.restart();
  lm.init(4, NOMINAL_, L.confirm, L.q_miss, true, L.spacing, L.carry_info != 0, L.lane_max_gap, L.lane_max_extrap);
  if (has_em) em.init(2, E_NOM_, L.confirm, L.q_miss, false, L.spacing, L.carry_info != 0, L.edge_max_gap, L.edge_max_extrap);
  zones[0] = SideZoneState();
  zones[1] = SideZoneState();
  nlast = 0;
  has_t_prev = has_t_lane = has_t_cycle = has_t_start = false;
  pend.clear();
  sides_hit.clear();
  ring.clear();
  zone_last[0].has = false;
  zone_last[1].has = false;
  bin_closed = b_last;
  has_bin_closed = true;
  tracker.stat_add(S_gap_restarts);
}

// ---------------------------------------------------------------- PodTracker.tick
int Core::tick(double now, const pt_comma_lanes* comma, pt_tick_result* res) {
  if (res != nullptr) std::memset(res, 0, sizeof *res);
  if (mode == 1) {
    std::snprintf(err, sizeof err, "tick: this tracker runs per cycle (pt_step)");
    return PT_ERR_ARG;
  }
  if (mode == 0 || !std::isfinite(now)) return PT_OK;
  const long long b_last = bin_of(now - SLOW_LAG_S) - 1;
  if (!has_bin_closed) {
    if (pend.empty()) return PT_OK;
    bin_closed = pend.begin()->first - 1;
    has_bin_closed = true;
  }
  if (b_last <= bin_closed) return PT_OK;
  if (b_last - bin_closed > std::llround(GAP_RESET_S / BIN_S)) {
    restart_timing(b_last);
    return PT_OK;
  }
  for (long long b = bin_closed + 1; b <= b_last; b++) close_bin(b, comma, res);
  return PT_OK;
}

int Core::attach_lanes(int cam, double t, int n_lane, const pt_lane_line* lanes) {
  auto it = pend.find(bin_of(t));
  if (it != pend.end())
    for (PendFrame& pf : it->second)
      if (pf.cam == cam && pf.t == t && pf.n_lane < 0 && n_lane >= 0) {
        pf.n_lane = n_lane;
        pf.lines.clear();
        for (int k = 0; k < n_lane; k++) {
          OwnedLane ol;
          ol.kind = lanes[k].kind;
          ol.score = lanes[k].score;
          ol.pts.assign(lanes[k].pts, lanes[k].pts + 2 * static_cast<size_t>(lanes[k].n_pts));
          pf.lines.push_back(std::move(ol));
        }
        return 1;
      }
  lanes_late++;
  return 0;
}

int Core::set_unknown(int side, const char* reason) {
  if (side != 1 && side != -1) return PT_ERR_ARG;
  const int zi = side == 1 ? 0 : 1;
  if (reason == nullptr) {
    unk_has[zi] = false;
    unk_reason[zi][0] = 0;
  } else {
    unk_has[zi] = true;
    std::strncpy(unk_reason[zi], reason, PT_REASON_LEN - 1);
    unk_reason[zi][PT_REASON_LEN - 1] = 0;
  }
  return PT_OK;
}

int Core::eval_side(int side, pt_zone_out* z, int* changed) {
  if (!has_t_prev) return 0;
  const int zi = side == 1 ? 0 : 1;
  records(false);
  bool ch;
  zone_eval(zi, t_prev, *z, ch);
  *changed = ch;
  return 1;
}

int Core::snapshot(const pt_output** o) {
  if (!has_t_prev) return 0;
  build_output(t_prev, t_prev - BIN_S, nullptr, nullptr, last_close_frames, 1);
  *o = out;
  return 1;
}

}  // namespace pt
