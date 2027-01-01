// Port of track/pod_tracker.py: one tracker cycle (PodTracker.step) and the output assembly.
#include <cstdio>
#include <cstring>

#include "internal.hpp"

namespace pt {

static const double NOMINAL[4] = {1.68 + 3.3, 1.68, -1.68, -1.68 - 3.3};  // L2 L1 R1 R2
static const double E_NOM[2] = {6.0, -6.0};                                // EL ER
static const double KNOWN_VAR = 0.3 * 0.3;

// Python's built-in sum() of floats (CPython >= 3.12: Neumaier compensated summation)
static double py_sum(const double* a, int n) {
  double f = 0.0, c = 0.0;
  for (int i = 0; i < n; i++) {
    double x = a[i];
    double t = f + x;
    if (std::fabs(f) >= std::fabs(x)) c += (f - t) + x;
    else c += (x - t) + f;
    f = t;
  }
  if (c != 0.0 && std::isfinite(c)) f += c;
  return f;
}

static void kp_box(const double kp[15], int width, int height, double box[4]) {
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

Core::Core() {
  std::memset(err, 0, sizeof err);
  for (int i = 0; i < MAXC; i++) pe_init[i] = false;
  out = new pt_output();
  std::memset(out, 0, sizeof *out);
  comp_out = new pt_comp_out();
  std::memset(comp_out, 0, sizeof *comp_out);
}
Core::~Core() { delete out; delete comp_out; }

bool Core::init(const pt_config* c, const pt_camera_calib* calib, int n) {
  cfg = *c;
  for (int i = 0; i < MAXC; i++) active[i] = i < n;
  for (int i = 0; i < n; i++) cams[i] = calib[i];
  tracker.init(&cfg.params, &cfg.rect);
  sync_groups();
  reset();
  return true;
}

void Core::sync_groups() {
  for (int i = 0; i < MAXC; i++) tracker.cam_group[i] = active[i] ? cams[i].group : 0;
}

void Core::reset() {
  const pt_lane_config& L = cfg.lane;
  tracker.reset();
  comp_clamped = 0;
  lm.init(4, NOMINAL, L.confirm, L.q_miss, true, L.spacing, L.carry_info != 0, L.lane_max_gap, L.lane_max_extrap);
  has_em = L.edges != 0;
  if (has_em) em.init(2, E_NOM, L.confirm, L.q_miss, false, L.spacing, L.carry_info != 0, L.edge_max_gap, L.edge_max_extrap);
  near.reset();
  box_votes.clear();
  zones[0] = SideZoneState();
  zones[1] = SideZoneState();
  out_zone[0] = SideZoneState();
  out_zone[1] = SideZoneState();
  ego.clear();
  for (int i = 0; i < MAXC; i++) { pe_init[i] = false; ghist[i].clear(); }
  nlast = 0;
  has_t_prev = has_t_lane = has_t_cycle = has_t_start = false;
  cycle = 0;
  refused = dropped_dets = dropped_other = 0;
  timing_reset();
}

// ---------------------------------------------------------------- live reconfiguration (PodTracker.set_camera / remove_camera)
int Core::find_camera(const char* name) const {
  for (int i = 0; i < MAXC; i++)
    if (active[i] && std::strncmp(cams[i].name, name, PT_NAME_LEN) == 0) return i;
  return -1;
}

// PodTracker._checked_calib: what pt_set_camera refuses with PT_ERR_ARG (nothing is changed)
int Core::check_calib(const pt_camera_calib* c) {
  auto bad = [&](const char* msg) { std::snprintf(err, sizeof err, "pt_set_camera: %s", msg); return PT_ERR_ARG; };
  if (!c) return bad("null calibration");
  if (!c->has_plane) return bad("call pt_calib_finish() first");
  if (std::memchr(c->name, 0, PT_NAME_LEN) == nullptr || c->name[0] == 0) return bad("camera name must be 1..31 bytes");
  for (int i = 0; i < 9; i++) if (!std::isfinite(c->K[i])) return bad("K not finite");
  for (int i = 0; i < 12; i++) if (!std::isfinite(c->T_cam_to_vehicle[i])) return bad("T_cam_to_vehicle not finite");
  for (int i = 0; i < 3; i++) if (!std::isfinite(c->plane_n[i])) return bad("plane_n not finite");
  if (!std::isfinite(c->plane_h)) return bad("plane_h not finite");
  if (c->has_ego_mask_row && !std::isfinite(c->ego_mask_row)) return bad("ego_mask_row not finite");
  if (std::isnan(c->trusted_range_m)) return bad("trusted_range_m is NaN");
  double dev = 0.0;                                    // max |R^T R - I|
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++) {
      double s = 0.0;
      for (int k = 0; k < 3; k++) s += c->T_cam_to_vehicle[k * 4 + i] * c->T_cam_to_vehicle[k * 4 + j];
      dev = std::max(dev, std::fabs(s - (i == j ? 1.0 : 0.0)));
    }
  if (dev > 1e-6) return bad("rotation part not orthonormal");
  if (!(c->width > 0 && c->height > 0)) return bad("image size must be positive");
  return PT_OK;
}

int Core::set_camera(const pt_camera_calib* c, int mode) {
  err[0] = 0;
  if (mode != PT_CAL_REFINE && mode != PT_CAL_RESEAT) {
    std::snprintf(err, sizeof err, "pt_set_camera: mode must be PT_CAL_REFINE or PT_CAL_RESEAT");
    return PT_ERR_ARG;
  }
  int rc = check_calib(c);
  if (rc != PT_OK) return rc;
  int slot = find_camera(c->name);
  if (slot < 0) {
    for (int i = 0; i < MAXC && slot < 0; i++) if (!active[i]) slot = i;
    if (slot < 0) {
      std::snprintf(err, sizeof err, "pt_set_camera: no free camera slot");
      return PT_ERR_FULL;
    }
    // ---- commit (nothing below can fail); a free slot holds no state (cleared by remove_camera / reset)
    cams[slot] = *c;
    active[slot] = true;
  } else {
    const pt_camera_calib& o = cams[slot];
    if (mode == PT_CAL_REFINE) {
      bool same = o.width == c->width && o.height == c->height;
      for (int i = 0; i < 9; i++) same = same && o.K[i] == c->K[i];
      if (!same) {
        std::snprintf(err, sizeof err, "pt_set_camera: a refinement must not change K or the image size");
        return PT_ERR_ARG;
      }
      if (pe_init[slot]) {
        double rt[3], fw[3];
        plane_basis(c->plane_n, rt, fw);
        pe[slot].rebase(c->plane_n, c->plane_h, rt, fw);
      }
    } else {
      drop_camera_state(slot);
    }
    cams[slot] = *c;
  }
  sync_groups();
  calib_seq++;
  return slot;
}

int Core::remove_camera(const char* name) {
  err[0] = 0;
  int slot = name ? find_camera(name) : -1;
  if (slot < 0) {
    std::snprintf(err, sizeof err, "pt_remove_camera: unknown camera");
    return PT_ERR_ARG;
  }
  drop_camera_state(slot);
  active[slot] = false;
  sync_groups();
  calib_seq++;
  return PT_OK;
}

// PodTracker._drop_camera_state: RESEAT rules 1-3 (tracks, boxes, plane filter, gravity history, last view)
void Core::drop_camera_state(int slot) {
  ring.clear();                      // the event log no longer matches the configuration: nothing before now can be replayed
  has_ring_floor = has_t_prev;
  ring_floor = t_prev;
  reseat_retired += tracker.retire_source(slot);
  pe_init[slot] = false;
  ghist[slot].clear();
  near.forget();
  for (int i = 0; i < nlast; i++)
    if (last[i].cam == slot) {
      for (int k = i; k + 1 < nlast; k++) last[k] = last[k + 1];
      nlast--;
      break;
    }
}

void Core::cam_geom(const pt_camera_calib& calib, const double T[12], const double* n, const double* h, CamGeom& g) const {
  g.init(calib.K, n ? n : calib.plane_n, h ? *h : calib.plane_h, calib.width, calib.height);
  const double M6[6] = {T[0], T[1], T[2], T[4], T[5], T[6]};
  const double b2[2] = {T[3], T[7]};
  g.set_vehicle(M6, b2);
}

struct DetIn {
  double box[4];
  double score;
  int cls;
  double kpts[5][3];
};

int Core::step(double t, const pt_measurements* meas, const pt_ego_sample* ego_s, int n_ego) {
  if (mode == 2) {
    std::snprintf(err, sizeof err, "step: this tracker runs per frame (pt_frame / pt_tick), not per cycle");
    return PT_ERR_ARG;
  }
  mode = 1;
  if (!std::isfinite(t) || (has_t_cycle && t <= t_cycle)) {  // F.2: refused, nothing changed
    std::snprintf(err, sizeof err, "step: time not after the previous cycle");
    return PT_ERR_ARG;
  }
  ego.add(ego_s, n_ego);
  if (!cfg.has_frame_dt && has_t_cycle) {  // E.3: the core slices a long step into the cycles it spans
    const double gap = t - t_cycle;
    if (gap > GAP_RESET_S) {
      restart(t);
    } else {
      const int k = static_cast<int>(std::floor(gap / CYCLE_REF_S + 0.5));
      double first = t;
      for (int i = 0; i < meas->n_frames; i++) first = std::min(first, meas->frames[i].t);
      const double t0 = t_cycle;
      pt_measurements empty = *meas;
      empty.n_frames = 0;
      empty.has_comma = 0;
      for (int i = 1; i < k; i++) {
        const double e = t0 + i * gap / k;
        if (e >= first) break;  // never step past a frame
        cycle_run(e, &empty);
        tracker.stat_add(S_gap_cycles);
      }
    }
  }
  cycle_run(t, meas);
  return PT_OK;
}

void Core::restart(double t) {
  const pt_lane_config& L = cfg.lane;
  tracker.restart();
  lm.init(4, NOMINAL, L.confirm, L.q_miss, true, L.spacing, L.carry_info != 0, L.lane_max_gap, L.lane_max_extrap);
  if (has_em) em.init(2, E_NOM, L.confirm, L.q_miss, false, L.spacing, L.carry_info != 0, L.edge_max_gap, L.edge_max_extrap);
  near.reset();
  box_votes.clear();
  zones[0] = SideZoneState();
  zones[1] = SideZoneState();
  out_zone[0] = SideZoneState();
  out_zone[1] = SideZoneState();
  nlast = 0;
  has_t_prev = has_t_lane = has_t_cycle = false;
  t_start = t;
  has_t_start = true;
  tracker.stat_add(S_gap_restarts);
}

void Core::cycle_run(double t, const pt_measurements* meas) {
  const pt_config& C = cfg;
  if (!has_t_start) { t_start = t; has_t_start = true; }
  const int nf = meas->n_frames;
  order.clear();
  for (int i = 0; i < nf; i++) order.push_back(i);
  std::stable_sort(order.begin(), order.end(), [&](int a, int b) { return meas->frames[a].t < meas->frames[b].t; });
  double t_start_local = nf > 0 ? meas->frames[order[0]].t : t;
  const bool t_c0_has = has_t_cycle;  // the previous cycle end: frames at or before it are refused
  const double t_c0 = t_cycle;
  done.clear();
  for (int oi = 0; oi < nf; oi++) {
    const pt_camera_frame& f = meas->frames[order[oi]];
    bool stale_cam = false;  // F.2: not after this camera's previous frame
    for (int i = 0; i < nlast; i++) if (f.cam >= 0 && last[i].cam == f.cam && f.t <= last[i].t) stale_cam = true;
    if (f.cam < 0 || f.cam >= MAXC || !active[f.cam] || !ego.ready() || (has_t_prev && f.t < t_prev) || (t_c0_has && f.t <= t_c0) ||
        f.t > t + 1e-6 || stale_cam) { refused++; continue; }
    const pt_camera_calib& calib = cams[f.cam];
    double T[12];
    for (int i = 0; i < 12; i++) T[i] = f.has_T ? f.T_cam_to_vehicle[i] : calib.T_cam_to_vehicle[i];
    // ---- _measurements
    static thread_local std::vector<DetIn> dets;
    dets.clear();
    for (int i = 0; i < f.n_det; i++) {
      const pt_detection& d = f.det[i];
      if (d.score < C.min_score) continue;
      if (static_cast<int>(dets.size()) >= PT_MAX_DETS) { dropped_dets++; continue; }
      DetIn di;
      if (d.has_box) for (int k = 0; k < 4; k++) di.box[k] = d.box[k];
      else kp_box(d.kp, calib.width, calib.height, di.box);
      di.score = d.score;
      di.cls = d.cls;
      for (int k = 0; k < 5; k++) for (int q = 0; q < 3; q++) di.kpts[k][q] = d.kp[k * 3 + q];
      dets.push_back(di);
    }
    double bscale = 1.0;
    CamGeom g;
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
    prune_box_votes(box_votes, f.t);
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
      add_box_vote(box_votes, f.t, m.cls, m.score, m.zv[0], m.zv[1]);
      meas_buf.push_back(m);
    }
    // ---- predict / update
    EgoMotion ego_m = has_t_prev ? ego.motion(t_prev, f.t) : EgoMotion::zero();
    tracker.predict(f.t, ego_m);
    tracker.geom = g;
    tracker.has_geom = true;
    tracker.update(meas_buf.data(), static_cast<int>(meas_buf.size()), f.cam);
    t_prev = f.t;
    has_t_prev = true;
    int li = -1;
    for (int i = 0; i < nlast; i++) if (last[i].cam == f.cam) li = i;
    if (li < 0) { li = nlast++; last[li].cam = f.cam; }
    last[li].t = f.t;
    for (int i = 0; i < 12; i++) last[li].T[i] = T[i];
    Done dn;
    dn.f = &f;
    dn.g = g;
    for (int i = 0; i < 12; i++) dn.T[i] = T[i];
    done.push_back(dn);
  }
  if (!ego.ready()) t_start_local = t;
  // ---------------- end of the cycle
  // the cycle ends at t: predict every track to t first (see the Python core)
  if (ego.ready() && has_t_prev && t > t_prev) {
    EgoMotion em_end = ego.motion(t_prev, t);
    tracker.predict(t, em_end);
    t_prev = t;
  }
  double dt_frame = C.has_frame_dt ? C.frame_dt : (has_t_cycle ? t - t_cycle : 0.1);
  double Tend[3][3], Tei[3][3];
  if (ego.ready()) ego.T(t, Tend);
  else for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) Tend[i][j] = i == j ? 1.0 : 0.0;
  inv3(Tend, Tei);
  int nv = 0, nvc = 0;
  for (int i = 0; i < nlast; i++) {
    if (t - last[i].t <= C.view_max_age_s) {
      const pt_camera_calib& c = cams[last[i].cam];
      double Ti[3][3], D[3][3];
      ego.T(last[i].t, Ti);
      mul3(Tei, Ti, D);
      views[nv].at_cycle_end(c.K, last[i].T, D, c.plane_h, c.width, c.height, c.has_ego_mask_row != 0, c.ego_mask_row);
      bool delivered = false;
      for (const Done& dn : done) delivered = delivered || dn.f->cam == last[i].cam;
      if (delivered) views_cyc[nvc++] = views[nv];
      nv++;
    }
  }
  tracker.fov.views = views;
  tracker.fov.nv = nv;
  tracker.has_fov = true;
  tracker.fov_cyc.views = views_cyc;
  tracker.fov_cyc.nv = nvc;
  tracker.has_fov_cyc = true;
  tracker.end_frame(dt_frame, t_start_local);
  // ---------------- lane + edge state
  const pt_lane_config& L = C.lane;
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
  if (meas->has_comma) {
    comma_consume(meas->comma, L, co);
    for (int k = 0; k < 4; k++)
      if (co.present[k]) lm.update(k, co.x[k].data(), co.y[k].data(), co.sg[k].data(), static_cast<int>(co.x[k].size()));
  }
  DF.clear();
  for (const Done& dn : done) {
    const pt_camera_frame& f = *dn.f;
    if (f.n_lane < 0) continue;
    double Tf[3][3], D_[3][3];
    ego.T(f.t, Tf);
    mul3(Tei, Tf, D_);
    const pt_camera_calib& calib = cams[f.cam];
    double ego_row = calib.has_ego_mask_row ? calib.ego_mask_row : 1e9;
    const size_t first_piece = DF.pieces.size();
    project_lines(f, dn.g, D_, ego_row, L, DF);
    if (ego.ready()) near_picture(f.t, f.cam, Tend, first_piece);
  }
  lane_meas(DF, lm, L, lmo);
  for (int k = 0; k < 4; k++)
    if (!lmo.xs[k].empty()) lm.update(k, lmo.xs[k].data(), lmo.ys[k].data(), lmo.sg[k].data(), static_cast<int>(lmo.xs[k].size()));
  if (has_em) {
    edge_meas(DF, em, lm, L, lmo);
    for (int k = 0; k < 2; k++)
      if (!lmo.xs[k].empty()) em.update(k, lmo.xs[k].data(), lmo.ys[k].data(), lmo.sg[k].data(), static_cast<int>(lmo.xs[k].size()));
  }
  lm.end_frame(views_cyc, nvc, L.r_max, L.band_top, dt_frame);   // cameras that delivered a frame in this cycle
  if (has_em) em.end_frame(views_cyc, nvc, L.r_max, L.band_top, dt_frame);
  if (L.c1) lane_heading_update(tracker, lm, L, dt_frame);
  near_evaluate(t, ego.ready() ? Tend : nullptr);
  cycle += 1;
  t_cycle = t;
  has_t_cycle = true;
  build_output(t, t_start_local, meas->unknown_left, meas->unknown_right, static_cast<int>(done.size()), 0);
}

// ---------------------------------------------------------------- output assembly (PodTracker._output)
static void copy_boundary(const MapR& m, int k, pt_boundary_out& o) {
  o.n = m.ns;
  for (int i = 0; i < m.ns; i++) { o.y[i] = m.y[k][i]; o.var[i] = m.var[k][i]; }
}

// mode 0: the cycle (step): zones evaluated, lane coupling computed, the publish-time gate counted.  mode 1: a snapshot of the per-frame path: the
// newest verdict of each side is copied (zone_last), the lane coupling is the one of the last close, nothing is counted (timing.cpp).
void Core::build_output(double t, double t_start_local, const char* unk_left, const char* unk_right, int n_frames, int mode) {
  const pt_config& C = cfg;
  const pt_params& P = C.params;
  pt_output& O = *out;
  RectTracker& tr = tracker;
  O.t = t;
  outs.clear();
  outs_core.clear();
  O.n_tracks = 0;
  health_ref_raise = 0;
  // delay compensation (T7, docs/POD_TRACKER_LATENCY_ONE_STATE.md 2.8): the tracks and zone states are published predicted by `lead` from the core's time.
  // Every record is built twice then: at the core's time (the lane state is there, and `comp` is the difference) and from the predicted copies.
  const bool has_ref = has_out_ref;
  double lead = 0.0;
  bool clamped = false;
  if (has_ref) lead = comp_lead(t, out_ref, clamped);
  has_out_ref = false;                                       // consumed by this output
  if (clamped) comp_clamped++;                               // outside the tracker's stats: a replay restores those (the counter must not go back)
  const bool comp_on = lead > 0.0;
  EgoMotion arc = EgoMotion::zero();
  if (comp_on) arc = EgoMotion::from_can_imu(tr.ego_v[0], tr.yaw_rate, lead);
  pt_comp_out& CO = *comp_out;
  std::memset(&CO, 0, sizeof CO);
  CO.has_ref = has_ref;
  CO.t_ref = has_ref ? t + lead : t;
  CO.lead_s = lead;
  struct Built {
    OutRec rec;
    double P4[4][4];
    double gate_d, gate_thr;
    bool withheld;
  };
  // the record of one track from the filters `kf` / `rect` (the track's own, or predicted copies); `count`: advance the counter of the publish-time gate P
  auto build = [&](const Track& trk, const KF& kf, const RectKF* rect, bool count, Built& b, int force = -1) {
    std::memset(&b.rec, 0, sizeof b.rec);
    tr.published_cov_of(kf, trk.R_last, b.P4);
    OutRec& rec = b.rec;
    rec.id = trk.id;
    rec.cls = trk.cls();
    for (int k = 0; k < 4; k++) rec.x[k] = kf.x[k];
    rec.has_yaw = trk.has_yaw;
    rec.yaw = trk.yaw;
    rec.state = trk.state;
    rec.t_seen = std::max(trk.t_update, trk.t_merged);
    rec.hidden = trk.occluded || !trk.in_view;
    rec.age = trk.age;
    rec.p_exist = round3(trk.p);
    // publish-time gate P (PodTracker._output): a rectangle farther than max(4 m, 0.3 x range) from its own track's point state is withheld
    b.gate_d = b.gate_thr = 0.0;
    b.withheld = false;
    if (rect) {
      b.gate_d = std::hypot(rect->x[0] - kf.x[0], rect->x[1] - kf.x[1]);
      b.gate_thr = std::max(RECT_GATE_M, RECT_GATE_REL * std::hypot(kf.x[0], kf.x[1]));
      b.withheld = b.gate_d > b.gate_thr;
      if (force >= 0) b.withheld = force != 0;   // `comp`: the core-time record is rebuilt with the published record's flag
#ifdef PODTRACK_TEST_API
      if (test_no_gate) b.withheld = false;      // test hook (pt_test_switch): P off
#endif
      if (b.withheld && count && mode == 0) tr.stat_add(S_rect_withheld);   // the per-frame records (mode != 0) are not counted
    }
    const bool pub = rect != nullptr && !b.withheld;
    rec.has_rect = pub;
    if (pub) {
      for (int k = 0; k < 7; k++) rec.rect[k] = rect->x[k];
      for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) rec.rect_P[i * 3 + j] = rect->P[i][j];
    }
    for (int i = 0; i < 2; i++) for (int j = 0; j < 2; j++) rec.P2[i * 2 + j] = b.P4[i][j];
    rec.is_long = trk.is_long;
  };
  static thread_local std::vector<PredState> pred;
  if (comp_on) pred.resize(static_cast<size_t>(tr.nt));
  for (int ti = 0; ti < tr.nt; ti++) {
    Track& trk = tr.tracks[ti];
    if (trk.state == ST_TENT) continue;
    if (trk.state == ST_COAST && trk.p < P.P_OUTPUT) continue;
    Built bc, bp, bf;
    build(trk, trk.kf, trk.has_rect ? &trk.rect : nullptr, !comp_on, bc);
    if (comp_on) {
      PredState& ps = pred[static_cast<size_t>(ti)];
      out_predict_track(tr, trk, arc, ps);
      build(trk, ps.kf, ps.has_rect ? &ps.rect : nullptr, true, bp);
      build(trk, trk.kf, trk.has_rect ? &trk.rect : nullptr, false, bf, bp.withheld ? 1 : 0);
    } else {
      bp = bc;
    }
    const OutRec& rec = bp.rec;
    const double (*P4)[4] = bp.P4;
    const bool withheld = bp.withheld;
    const bool pub = rec.has_rect;
    if (O.n_tracks >= PT_MAX_TRACKS) { dropped_other++; continue; }
    outs.push_back(rec);
    if (comp_on) outs_core.push_back(bc.rec);
    pt_track_out& to = O.tracks[O.n_tracks++];
    std::memset(&to, 0, sizeof to);
    double s[5];
    bool has;
    rect_state(rec, s, has);
    to.id = rec.id;
    to.cls = rec.cls;
    double vv[PT_MAX_CLASSES];
    for (int k = 0; k < trk.votes.n; k++) vv[k] = trk.votes.v[k];
    double tot = py_sum(vv, trk.votes.n);
    if (tot == 0.0) tot = 1.0;
    to.n_class_probs = trk.votes.n;
    for (int k = 0; k < trk.votes.n; k++) { to.class_ids[k] = trk.votes.cls[k]; to.class_probs[k] = trk.votes.v[k] / tot; }
    to.state = trk.state;
    to.p_exist = rec.p_exist;
    to.x = s[0]; to.y = s[1]; to.heading = s[2]; to.length = s[3]; to.width = s[4];
    to.has_rect_state = pub;
    to.rect_withheld = withheld;
    to.gate_d = bp.gate_d;
    to.gate_thr = bp.gate_thr;
    if (has) {
      to.speed = rec.rect[6];
      for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) to.cov[i * 3 + j] = rec.rect_P[i * 3 + j];
    } else {
      to.speed = std::hypot(rec.x[2], rec.x[3]);
      for (int i = 0; i < 2; i++) for (int j = 0; j < 2; j++) to.cov[i * 3 + j] = P4[i][j];
    }
    for (int k = 0; k < 4; k++) to.point[k] = rec.x[k];
    for (int i = 0; i < 4; i++) for (int j = 0; j < 4; j++) to.point_cov[i * 4 + j] = P4[i][j];
    double q[2];
    rect_gap(s, s[2], s[4], s[3], q);
    to.nearest[0] = q[0];
    to.nearest[1] = q[1];
    to.has_rect = has;
    to.is_long = trk.is_long;
    to.in_view = trk.in_view;
    to.occluded = trk.occluded;
    to.n_seen_by = 0;
    for (int b = 0; b < trk.nboxes; b++)
      if (trk.boxes[b].t >= t_start_local - 1e-6) to.seen_by[to.n_seen_by++] = trk.boxes[b].cam;
    to.age = trk.age;
    to.hits = trk.hits;
    to.miss = trk.miss;
    to.n_meas = trk.n_meas;
    to.has_yaw = trk.has_yaw;
    to.yaw = trk.yaw;
    to.t_update = 0.0;
    if (pub) {
      for (int k = 0; k < 7; k++) to.rect[k] = rec.rect[k];
      for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) to.rect_P[i * 3 + j] = rec.rect_P[i * 3 + j];
    }
    if (comp_on) {   // `comp`: what the prediction added to the published x, y, heading
      double sc[5];
      bool hc;
      rect_state(bf.rec, sc, hc);
      const int n = O.n_tracks - 1;
      CO.has_comp[n] = 1;
      CO.comp[n][0] = s[0] - sc[0];
      CO.comp[n][1] = s[1] - sc[1];
      CO.comp[n][2] = std::fmod(s[2] - sc[2] + M_PI, 2.0 * M_PI);
      if (CO.comp[n][2] < 0.0) CO.comp[n][2] += 2.0 * M_PI;
      CO.comp[n][2] -= M_PI;
    }
  }
  CO.n = O.n_tracks;
  O.n_alive = 0;
  for (int ti = 0; ti < tr.nt; ti++) {
    const Track& trk = tr.tracks[ti];
    pt_alive_out& a = O.alive[O.n_alive++];
    a.id = trk.id;
    a.state = trk.state;
    a.cls = trk.cls();
    a.p_exist = round3(trk.p);
    a.x = trk.kf.x[0];
    a.y = trk.kf.x[1];
  }
  const int nouts = static_cast<int>(outs.size());
  LaneZone lz[2];
  const OutRec* lane_outs = comp_on ? outs_core.data() : outs.data();      // the lane state is at the core's time
  for (int zi = 0; zi < (mode == 0 ? 2 : 0); zi++) lane_zone(lm, lane_outs, nouts, zi == 0 ? 1 : -1, C.zone, lz[zi]);
  const char* unk[2] = {unk_left, unk_right};
  // per-frame path (mode != 0) with a reference: both sides' verdicts are evaluated here on the predicted footprints, OUTPUT ONLY (out_zone, never zone_last)
  const bool out_only = mode != 0 && has_ref;
  if (out_only) for (int zi = 0; zi < 2; zi++) unk[zi] = unk_has[zi] ? unk_reason[zi] : nullptr;
  for (int zi = 0; zi < ((mode == 0 || out_only) ? 2 : 0); zi++) {
    int sd = zi == 0 ? 1 : -1;
    const pt_zone_config& zc = C.zone;
    pt_zone_out& Z = O.zones[zi];
    std::memset(&Z, 0, sizeof Z);
    SideZoneState& zs = out_only ? out_zone[zi] : zones[zi];
    double th = t;                       // the hold timer runs in reference time (2.8), monotone per side; without a reference it is `t`
    if (has_ref) {
      th = t + lead;
      if (zs.has_t_hold && th < zs.t_hold) th = zs.t_hold;
      zs.t_hold = th;
      zs.has_t_hold = true;
    }
    const int unseen = zone_rule(zc, sd, outs.data(), nouts, t, th, zs, Z);
    const char* reason = unk[zi];
    bool has_reason = reason != nullptr;
    if (!has_reason && t - t_start < zc.warmup_s) { reason = "warmup"; has_reason = true; }
    if (!has_reason && unseen && !Z.on_hold) { reason = unseen == 1 ? "hidden" : "occluded"; has_reason = true; }
    Z.guarded = !has_reason && !Z.on_hold && boxes_block(box_votes, t, zc, sd, C.box_guard_n);
    if (Z.guarded) { reason = "noEvidence"; has_reason = true; }
    Z.state = has_reason ? 2 : (Z.on_hold ? 0 : 1);
    Z.has_reason = has_reason;
    if (has_reason) {
      std::strncpy(Z.unknown_reason, reason, PT_REASON_LEN - 1);
      Z.unknown_reason[PT_REASON_LEN - 1] = 0;
    }
    Z.lane_mode_rect = out_only ? lane_last_rect[zi] : lz[zi].mode_rect;
    Z.lane_occupied = out_only ? lane_last_occ[zi] : lz[zi].occ;
    Z.has_strip = out_only ? 0 : lz[zi].has_strip;
    if (!out_only && lz[zi].has_strip)
      for (int i = 0; i < 4; i++) for (int j = 0; j < 3; j++) Z.strip[i][j] = lz[zi].strip[i][j];
  }
  if (mode != 0 && !out_only) snapshot_zones(t, outs.data(), nouts);
  O.n_stations = lm.ns;
  for (int i = 0; i < lm.ns; i++) O.stations[i] = lm.XS[i];
  O.n_lanes = 4;
  for (int k = 0; k < 4; k++) copy_boundary(lm, k, O.lanes[k]);
  O.n_edges = has_em ? 2 : 0;
  if (has_em) for (int k = 0; k < 2; k++) copy_boundary(em, k, O.edges[k]);
  // ---- health
  pt_health_out& H = O.health;
  std::memset(&H, 0, sizeof H);
  H.t = t;
  H.cycle = cycle;
  H.n_tracks_alive = tr.nt;
  H.n_tracks_published = nouts;
  H.n_frames = n_frames;
  H.n_camera_age = nlast;
  for (int i = 0; i < nlast; i++) { H.camera_age_cam[i] = last[i].cam; H.camera_age_s[i] = t - last[i].t; }
  H.ego_age_s = ego.age(t);
  H.warmup = (t - t_start) < C.zone.warmup_s;
  int ns = 0;
  int idx[S_COUNT];
  for (int i = 0; i < S_COUNT; i++) idx[i] = -1;
  for (int i = 0; i < S_COUNT; i++)
    if (tr.stat_seq[i] >= 0) idx[tr.stat_seq[i]] = i;
  for (int k = 0; k < S_COUNT && ns < PT_MAX_STATS; k++) {
    if (idx[k] < 0) continue;
    std::strncpy(H.stat_name[ns], STAT_NAMES[idx[k]], PT_NAME_LEN - 1);
    H.stat_value[ns] = tr.stat_val[idx[k]];
    ns++;
  }
  static const char* const LN[6] = {"updates", "rejects", "resets", "shifts", "expired", "dropped_tentative"};
  for (int k = 0; k < 6 && ns < PT_MAX_STATS; k++) {
    std::snprintf(H.stat_name[ns], PT_NAME_LEN, "lane_%s", LN[k]);
    H.stat_value[ns] = lm.stats[k];
    ns++;
  }
  const int bad[2] = {lm.bad_lines, has_em ? em.bad_lines : 0};
  static const char* const BAD[2] = {"lane_bad_lines", "edge_bad_lines"};
  for (int k = 0; k < 2 && ns < PT_MAX_STATS; k++) {
    if (bad[k] <= 0) continue;
    std::snprintf(H.stat_name[ns], PT_NAME_LEN, "%s", BAD[k]);
    H.stat_value[ns] = bad[k];
    ns++;
  }
  if (comp_clamped > 0 && ns < PT_MAX_STATS) {
    std::snprintf(H.stat_name[ns], PT_NAME_LEN, "comp_clamped");
    H.stat_value[ns] = static_cast<double>(comp_clamped);
    ns++;
  }
  if (refused > 0 && ns < PT_MAX_STATS) {
    std::snprintf(H.stat_name[ns], PT_NAME_LEN, "frames_refused");
    H.stat_value[ns] = refused;
    ns++;
  }
  H.n_stats = ns;
  H.ref_raise_cases = health_ref_raise;
  H.dropped_dets = dropped_dets;
  H.dropped_tracks = tr.dropped_tracks;
  H.dropped_other = dropped_other;
  H.calib_seq = calib_seq;
  H.reseat_retired = reseat_retired;
  (void)KNOWN_VAR;
}

}  // namespace pt
