// The C ABI of podtrack.h.  Nothing throws across it; every entry point catches and reports through the error text.
#include <cmath>
#include <cstdio>
#include <cstring>
#include <new>

#include "internal.hpp"

struct pt_tracker {
  pt::Core core;
};

static char g_create_error[256] = "";

static void set_err(char* dst, size_t n, const char* msg) {
  std::snprintf(dst, n, "%s", msg);
}

extern "C" {

PT_API void pt_config_default(pt_config* c) {
  if (!c) return;
  std::memset(c, 0, sizeof *c);
  pt_params& p = c->params;
  p.HIGH = 0.45; p.LOW = 0.15; p.GATE_D2 = 13.8; p.GATE_D2_LOW = 9.21; p.GATE_COAST = 13.8;
  p.BIAS_STATE = 0; p.BIAS_AS_WHITE = 0;
  p.V0_EGO_FRAC = 0.5; p.SIG_V0[0] = 14.0; p.SIG_V0[1] = 3.0;
  p.Q_OBS = 0.5; p.IOU_RESCUE = 0.5; p.IOU_W = 4.0; p.ACC_GATE = 1.5;
  p.N_CONFIRM = 3; p.N_CONFIRM_VEH = -1; p.N_CONFIRM_VEH_BELOW = 1.01;
  p.TENT_MAX_MISS = 2;
  p.P_INIT = 0.5; p.P_HIT = 0.6; p.P_DELETE = 0.15; p.P_OUTPUT = 0.3;
  p.n_tau_inview = 3;
  p.TAU_INVIEW[0][0] = 10.0; p.TAU_INVIEW[0][1] = 3.0;
  p.TAU_INVIEW[1][0] = 25.0; p.TAU_INVIEW[1][1] = 1.5;
  p.TAU_INVIEW[2][0] = 1e9;  p.TAU_INVIEW[2][1] = 0.8;
  p.TAU_OCCLUDED = 3.0; p.TAU_BESIDE = 6.0; p.TAU_OUTVIEW = 0.6;
  p.BESIDE[0] = -8.0; p.BESIDE[1] = 8.0; p.BESIDE[2] = 7.0;
  p.MAX_RANGE = 90.0; p.SIG_DELETE_ABS = 4.0; p.SIG_DELETE_REL = 0.25; p.DUP_D2 = 6.0; p.MERGE_D2 = 3.0;
  p.MERGE_N = 3; p.POS_FLOOR = 0.0; p.OUT_POS_FLOOR = 0.55; p.OUT_VEL_SCALE = 1.25;

  pt_rect_tracker_config& r = c->rect;
  r.v0_abs = 1; r.assoc_rect = 1; r.kp_gate = 9.0; r.kp_w = 1.0; r.line2 = 1; r.pre_m = 4.0; r.pre_rel = 0.3;
  r.slave = 0; r.kp_fallback = 0; r.longveh = 1; r.long_share = 0.25; r.long_extent = 5.8; r.long_n = 1; r.dedup_guard = 0;
  r.standing = 1; r.st_min_n = 8; r.st_confirm_n = 3; r.st_exit_min_n = 4;     // the defaults of rect_tracker.RectTrackerConfig
  r.st_v_ego = 4.0; r.st_window_s = 1.5; r.st_min_span_s = 0.6; r.st_se_max = 0.7; r.st_ratio_in = 0.25; r.st_tol_in = 1.0;
  r.st_exit_window_s = 0.8; r.st_tol_out = 1.5; r.st_lockout_s = 2.0;
  r.rect.fixed_size = 0; r.rect.no_dh = 1; r.rect.sig_scale = 3.0; r.rect.size_anchor = 0.3;

  pt_lane_config& l = c->lane;
  l.r_max = 20.0; l.sig0 = 0.12; l.sig_r = 0.03; l.gate = 0.8; l.edge_gate = 1.0; l.edge_min = 1.0; l.edge_max = 15.0;
  l.min_score = 0.0; l.band_top = 272.0; l.spacing = 1.0; l.carry_info = 1; l.confirm = 3; l.q_miss = 0.01;
  l.lane_max_gap = 8.0; l.lane_max_extrap = 2.0; l.edge_max_gap = 8.0; l.edge_max_extrap = 2.0; l.edges = 1; l.c1 = 0;
  l.c1_sig_deg = 4.0; l.c1_gate_deg = 10.0; l.c1_max_r = 25.0; l.comma_pmin = 0.5; l.comma_xmin = 3.0; l.comma_cam_x = 0.5;
  l.comma_p1 = 0.005;

  pt_zone_config& z = c->zone;
  z.ego_front = 2.6; z.ego_rear = -2.6; z.ego_half_width = 1.0; z.lat_min = 0.5; z.lat_max = 3.0; z.bsz_behind = 3.0;
  z.p_on = 0.3; z.hold_s = 0.3; z.hold_tol_s = 0.05; z.warmup_s = 0.5; z.scale = 1.0;
  z.unseen_in_s = 2.0; z.unseen_out_s = 0.3;     // the defaults of zone.py, where they are derived

  c->plane_enabled = 1; c->plane_imu = 1; c->plane_scene = 1;
  c->kconf = 0.3; c->use_rect_img = 1; c->min_score = 0.1; c->imu_window_s = 5.0;
  c->has_frame_dt = 1; c->frame_dt = 0.1; c->view_max_age_s = 0.35; c->box_guard_n = 3;
}

PT_API void pt_calib_finish(pt_camera_calib* c) {
  if (!c || c->has_plane) return;
  for (int j = 0; j < 3; j++) c->plane_n[j] = -c->T_cam_to_vehicle[8 + j];  // T[:, :3].T @ [0, 0, -1]
  c->plane_h = c->T_cam_to_vehicle[11];
  c->has_plane = 1;
}

PT_API pt_tracker* pt_create(const pt_config* cfg, const pt_camera_calib* calib, int n_calib) {
  g_create_error[0] = 0;
  if (!cfg || (!calib && n_calib > 0) || n_calib < 0 || n_calib > PT_MAX_CAMERAS) {
    set_err(g_create_error, sizeof g_create_error, "pt_create: bad argument (null pointer or camera count out of range)");
    return nullptr;
  }
  const pt_lane_config& L = cfg->lane;
  double st = L.spacing;
  if (!(st >= 0.25) || std::fabs(std::nearbyint(4.0 / st) * st - 4.0) > 1e-9) {
    set_err(g_create_error, sizeof g_create_error, "pt_create: lane spacing must be >= 0.25 m and divide 4 m");
    return nullptr;
  }
  if (cfg->params.n_tau_inview < 1 || cfg->params.n_tau_inview > 4) {
    set_err(g_create_error, sizeof g_create_error, "pt_create: n_tau_inview must be 1..4");
    return nullptr;
  }
  for (int i = 0; i < n_calib; i++) {
    if (!calib[i].has_plane) {
      set_err(g_create_error, sizeof g_create_error, "pt_create: call pt_calib_finish() on every calibration first");
      return nullptr;
    }
    for (int j = 0; j < i; j++)
      if (std::strncmp(calib[i].name, calib[j].name, PT_NAME_LEN) == 0) {
        set_err(g_create_error, sizeof g_create_error, "pt_create: duplicate camera name");
        return nullptr;
      }
  }
  try {
    pt_tracker* t = new pt_tracker();
    if (!t->core.init(cfg, calib, n_calib)) {
      set_err(g_create_error, sizeof g_create_error, "pt_create: initialisation failed (lane station grid)");
      delete t;
      return nullptr;
    }
    return t;
  } catch (const std::exception& e) {
    set_err(g_create_error, sizeof g_create_error, e.what());
  } catch (...) {
    set_err(g_create_error, sizeof g_create_error, "pt_create: unknown exception");
  }
  return nullptr;
}

PT_API void pt_destroy(pt_tracker* t) { delete t; }

PT_API int pt_reset(pt_tracker* t) {
  if (!t) return PT_ERR_ARG;
  try {
    t->core.reset();
    return PT_OK;
  } catch (...) {
    set_err(t->core.err, sizeof t->core.err, "pt_reset: exception");
    return PT_ERR_INTERNAL;
  }
}

PT_API int pt_set_camera(pt_tracker* t, const pt_camera_calib* calib, int mode) {
  if (!t) return PT_ERR_ARG;
  try {
    return t->core.set_camera(calib, mode);
  } catch (...) {
    set_err(t->core.err, sizeof t->core.err, "pt_set_camera: exception");
  }
  return PT_ERR_INTERNAL;
}

PT_API int pt_set_zone(pt_tracker* t, const pt_zone_config* zone) {
  if (!t || !zone) return PT_ERR_ARG;
  const double* v = reinterpret_cast<const double*>(zone);
  for (size_t i = 0; i < sizeof(pt_zone_config) / sizeof(double); i++)
    if (!std::isfinite(v[i])) {
      set_err(t->core.err, sizeof t->core.err, "pt_set_zone: non-finite value");
      return PT_ERR_ARG;
    }
  t->core.cfg.zone = *zone;  // the zone rule reads cfg.zone at every verdict (cycle, per-frame and replay): nothing else holds a copy
  return PT_OK;
}

PT_API int pt_remove_camera(pt_tracker* t, const char* name) {
  if (!t) return PT_ERR_ARG;
  try {
    return t->core.remove_camera(name);
  } catch (...) {
    set_err(t->core.err, sizeof t->core.err, "pt_remove_camera: exception");
  }
  return PT_ERR_INTERNAL;
}

PT_API int pt_step(pt_tracker* t, double time, const pt_measurements* meas, const pt_ego_sample* ego, int n_ego,
                   const pt_output** out) {
  if (!t) return PT_ERR_ARG;
  pt::Core& c = t->core;
  c.err[0] = 0;
  if (!meas || n_ego < 0 || (n_ego > 0 && !ego) || meas->n_frames < 0 || (meas->n_frames > 0 && !meas->frames)) {
    set_err(c.err, sizeof c.err, "pt_step: bad argument");
    return PT_ERR_ARG;
  }
  for (int i = 0; i < meas->n_frames; i++) {
    const pt_camera_frame& f = meas->frames[i];
    if (f.n_det < 0 || (f.n_det > 0 && !f.det) || (f.n_lane > 0 && !f.lanes)) {
      set_err(c.err, sizeof c.err, "pt_step: bad frame (detections / lanes)");
      return PT_ERR_ARG;
    }
    for (int k = 0; k < f.n_lane; k++)
      if (f.lanes[k].n_pts < 0 || (f.lanes[k].n_pts > 0 && !f.lanes[k].pts)) {
        set_err(c.err, sizeof c.err, "pt_step: bad lane line");
        return PT_ERR_ARG;
      }
  }
  if (meas->has_comma && (meas->comma.n_lines < 0 || meas->comma.n_lines > 4)) {
    set_err(c.err, sizeof c.err, "pt_step: comma lane report with more than 4 lines");
    return PT_ERR_RANGE;
  }
  try {
    int rc = c.step(time, meas, ego, n_ego);
    if (rc == PT_OK && out) *out = c.out;
    return rc;
  } catch (const std::exception& e) {
    set_err(c.err, sizeof c.err, e.what());
  } catch (...) {
    set_err(c.err, sizeof c.err, "pt_step: unknown exception");
  }
  return PT_ERR_INTERNAL;
}

PT_API const char* pt_version(void) { return "podtrack 2.0.0 (port of sidepod/track @2008bf0801, live reconfiguration)"; }
PT_API int pt_abi_version(void) { return PT_ABI_VERSION; }
PT_API const char* pt_last_error(const pt_tracker* t) { return t ? t->core.err : g_create_error; }

PT_API int pt_sizeof(int which) {
  switch (which) {
    case 0: return static_cast<int>(sizeof(pt_config));
    case 1: return static_cast<int>(sizeof(pt_camera_calib));
    case 2: return static_cast<int>(sizeof(pt_detection));
    case 3: return static_cast<int>(sizeof(pt_camera_frame));
    case 4: return static_cast<int>(sizeof(pt_ego_sample));
    case 5: return static_cast<int>(sizeof(pt_output));
    case 6: return static_cast<int>(sizeof(pt_lane_line));
    case 7: return static_cast<int>(sizeof(pt_comma_lanes));
    case 8: return static_cast<int>(sizeof(pt_measurements));
    case 9: return static_cast<int>(sizeof(pt_track_out));
    default: return -1;
  }
}

PT_API void pt_lane_station_names(char names[6][4]) {
  static const char* const n[6] = {"L2", "L1", "R1", "R2", "EL", "ER"};
  for (int i = 0; i < 6; i++) std::snprintf(names[i], 4, "%s", n[i]);
}

#ifdef PODTRACK_TEST_API
// test hook (not part of the device build): switch K2 (the tie of a coasting track) and P (the publish-time gate) off, i.e. the behaviour of before
// those packages; the old-fixture tests use it to prove that nothing else changed.
PT_API int pt_test_switch(pt_tracker* tr, int no_tie, int no_gate) {
  if (!tr) return 0;
  tr->core.tracker.test_no_tie = no_tie != 0;
  tr->core.test_no_gate = no_gate != 0;
  return 1;
}

// test hook (not part of the device build): set every station of one boundary (which 0 = lane map, 1 = edge map) to lateral position y, as a fault
// upstream of MapR would.  Returns 1 when the boundary exists.
PT_API int pt_test_poke_map(pt_tracker* tr, int which, int key, double y) {
  if (!tr || (which && !tr->core.has_em)) return 0;
  pt::MapR& m = which ? tr->core.em : tr->core.lm;
  if (key < 0 || key >= m.nkeys) return 0;
  for (int i = 0; i < m.ns; i++) m.y[key][i] = y;
  return 1;
}

// test hook (not part of the device build): move the rectangle centre of track `id` by (dx, dy) between two steps, i.e. plant a rectangle that
// runs away from its own track (what the publish-time gate P exists for).  Returns 1 when the track exists and owns a rectangle, else 0.
PT_API int pt_test_plant_rect(pt_tracker* tr, int id, double dx, double dy) {
  if (!tr) return 0;
  pt::RectTracker& rt = tr->core.tracker;
  for (int i = 0; i < rt.nt; i++)
    if (rt.tracks[i].id == id && rt.tracks[i].has_rect) {
      rt.tracks[i].rect.x[0] += dx;
      rt.tracks[i].rect.x[1] += dy;
      return 1;
    }
  return 0;
}

// test hook (not part of the device build): the hold timers of one side (+1 left, -1 right): the STORED zone state (stored != 0) or the output-only one
// of the per-frame path.  out[4] = has_last_on, last_on_t, has_t_hold, t_hold.  Returns 1.
PT_API int pt_test_zone_hold(pt_tracker* tr, int stored, int side, double* out) {
  if (!tr || !out) return 0;
  const pt::SideZoneState& z = (stored ? tr->core.zones : tr->core.out_zone)[side > 0 ? 0 : 1];
  out[0] = z.has_last_on ? 1.0 : 0.0;
  out[1] = z.last_on_t;
  out[2] = z.has_t_hold ? 1.0 : 0.0;
  out[3] = z.t_hold;
  return 1;
}

// test hook (not part of the device build): the "last seen" time in the record the zone was given for track `id` in the last step (its own newest
// detection or one taken over by a merge), -1 when the track was not published.
PT_API double pt_test_track_seen(pt_tracker* tr, int id) {
  if (!tr) return -1.0;
  for (const auto& o : tr->core.outs)
    if (o.id == id) return o.t_seen;
  return -1.0;
}
#endif

}  // extern "C"
