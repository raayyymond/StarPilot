/*
 * podtrack.h - C ABI of the side-pod BEV tracker core (C++17 port of openpilot/starpilot/sidepod/track, numpy-only
 * Python reference).  Plain C: POD structs, no ownership transfer, no exceptions, no openpilot dependency.
 *
 * Frames: vehicle frame x forward, y left, z up, origin at the rear-axle centre on the ground.  Camera frame: x right,
 * y down, z forward (pinhole, sensor pixels).  Times in seconds on one monotonic clock.  All floating point is double.
 *
 * Usage:
 *     pt_config cfg;  pt_config_default(&cfg);                 // defaults = Python TrackerConfig()
 *     pt_camera_calib cams[2] = {...};  pt_calib_finish(&cams[i]);
 *     pt_tracker* tr = pt_create(&cfg, cams, 2);
 *     const pt_output* out = NULL;
 *     int rc = pt_step(tr, t, &meas, ego, n_ego, &out);        // out is owned by tr, valid until the next pt_step /
 *                                                              // pt_reset / pt_destroy
 *     if (rc != PT_OK) puts(pt_last_error(tr));
 *     pt_destroy(tr);
 *
 * Threading: one tracker must not be used from two threads at once; distinct trackers are independent.  The library
 * keeps no global mutable state except the error text returned by pt_last_error(NULL) (creation failures).
 */
#ifndef PODTRACK_H
#define PODTRACK_H

#ifdef __cplusplus
extern "C" {
#endif

#if defined(__GNUC__)
#define PT_API __attribute__((visibility("default")))
#else
#define PT_API
#endif

#define PT_ABI_VERSION 7   /* 2: pt_set_camera / pt_remove_camera, trusted_range_m, calib_seq / reseat_retired;
                              3: pt_camera_calib.group (camera group = pod, duplicate-merge examination), pt_config.rect_consistency
                                 (rectangle start gate + either-state zone probability); docs/POD_TRACKER_TIMING.md D, G
                              4: pt_track_out.rect_withheld / gate_d / gate_thr (publish-time gate P); pt_config.rect_consistency REMOVED (the start gate and the
                                 either-state zone rule are gone: one published estimate, one zone footprint per track);
                                 docs/POD_TRACKER_LATENCY_ONE_STATE.md S1', S3
                              5: pt_set_zone (the per-car zone arrives after the core exists, design 8.3);
                              6: pt_zone_out.vanished_t;
                              7: pt_config.box_guard_n and pt_zone_out.guarded (the zone's raw-box guard, zone.boxes_block) */

/* ---- capacities (bounded containers; the Python reference has no hard caps, these are generous) ------------------- */
#define PT_MAX_CAMERAS 8        /* calibrated cameras in one tracker */
#define PT_MAX_TRACKS 128       /* alive tracks (tentative + confirmed + coasting); new tracks beyond are not started */
#define PT_MAX_DETS 256         /* detections of one camera frame (the surplus is ignored and counted) */
#define PT_MAX_STATIONS 256     /* lane stations: spacing >= 0.25 m over -20 .. +40 m */
#define PT_MAX_CLASSES 8        /* distinct class ids that can vote for one track */
#define PT_MAX_STATS 48         /* named counters in the health record */
#define PT_NAME_LEN 32
#define PT_REASON_LEN 96        /* unknown_reason text; longer text is truncated */

#define PT_OK 0
#define PT_ERR_ARG (-1)         /* null pointer, count out of range, unsupported configuration */
#define PT_ERR_RANGE (-2)       /* input larger than a capacity above */
#define PT_ERR_INTERNAL (-3)    /* exception caught at the API boundary */
#define PT_ERR_FULL (-4)        /* no free camera slot (pt_set_camera) */

typedef struct pt_tracker pt_tracker;

/* ---- configuration (= TrackerConfig of the Python package) ------------------------------------------------------ */
typedef struct {               /* tracker.Params */
  double HIGH, LOW, GATE_D2, GATE_D2_LOW, GATE_COAST;
  int BIAS_STATE, BIAS_AS_WHITE;
  double V0_EGO_FRAC, SIG_V0[2], Q_OBS, IOU_RESCUE, IOU_W, ACC_GATE;
  int N_CONFIRM;
  int N_CONFIRM_VEH;           /* -1: None */
  double N_CONFIRM_VEH_BELOW;
  int TENT_MAX_MISS;
  double P_INIT, P_HIT, P_DELETE, P_OUTPUT;
  int n_tau_inview;            /* 1..4 */
  double TAU_INVIEW[4][2];     /* (max range, tau) */
  double TAU_OCCLUDED, TAU_BESIDE, TAU_OUTVIEW;
  double BESIDE[3];            /* x min, x max, |y| max */
  double MAX_RANGE, SIG_DELETE_ABS, SIG_DELETE_REL, DUP_D2, MERGE_D2;
  int MERGE_N;
  double POS_FLOOR, OUT_POS_FLOOR, OUT_VEL_SCALE;
} pt_params;

typedef struct {               /* rect_kf.RectKFConfig */
  int fixed_size, no_dh;
  double sig_scale, size_anchor;
} pt_rect_kf_config;

typedef struct {               /* rect_tracker.RectTrackerConfig */
  int v0_abs;                  /* v0 == 'abs' (1) or 'old' (0) */
  int assoc_rect;              /* assoc == 'rect' (1) or 'point' (0) */
  double kp_gate, kp_w;
  int line2;
  double pre_m, pre_rel;
  int slave, kp_fallback, longveh;
  double long_share, long_extent;
  int long_n, dedup_guard;
  pt_rect_kf_config rect;
  /* "standing" (rect_tracker.RectTrackerConfig, where the fields are described) */
  int standing, st_min_n, st_confirm_n, st_exit_min_n;
  double st_v_ego, st_window_s, st_min_span_s, st_se_max, st_ratio_in, st_tol_in, st_exit_window_s, st_tol_out, st_lockout_s;
} pt_rect_tracker_config;

typedef struct {               /* lanes.LaneConfig */
  double r_max, sig0, sig_r, gate, edge_gate, edge_min, edge_max, min_score, band_top, spacing;
  int carry_info;              /* carry == 'info' (1) or 'linear' (0) */
  int confirm;
  double q_miss, lane_max_gap, lane_max_extrap, edge_max_gap, edge_max_extrap;
  int edges, c1;
  double c1_sig_deg, c1_gate_deg, c1_max_r, comma_pmin, comma_xmin, comma_cam_x, comma_p1;
} pt_lane_config;

typedef struct {               /* zone.ZoneConfig */
  double ego_front, ego_rear, ego_half_width, lat_min, lat_max, bsz_behind;
  double p_on, hold_s, hold_tol_s, warmup_s, scale;
  double unseen_in_s, unseen_out_s;   /* zone.UNSEEN_IN_S / UNSEEN_OUT_S: how long an undetected track may keep a side occupied */
} pt_zone_config;

typedef struct {               /* types.TrackerConfig */
  pt_params params;
  pt_rect_tracker_config rect;
  pt_lane_config lane;
  pt_zone_config zone;
  int plane_enabled;           /* plane_mode is a non-empty string */
  int plane_imu;               /* 'imu' in plane_mode */
  int plane_scene;             /* 'scene' in plane_mode */
  double kconf;
  int use_rect_img;
  double min_score;
  double imu_window_s;
  int has_frame_dt;            /* 0: frame_dt is None (real elapsed time) */
  double frame_dt;
  double view_max_age_s;
  int box_guard_n;             /* TrackerConfig.box_guard_n; 0: the guard is off */
} pt_config;

PT_API void pt_config_default(pt_config* cfg);

/* ---- calibration (= CameraCalib) -------------------------------------------------------------------------------- */
typedef struct {
  char name[PT_NAME_LEN];
  double K[9];                 /* row-major 3x3 */
  double T_cam_to_vehicle[12]; /* row-major 3x4 [R | t] */
  int width, height;
  int has_plane;               /* 0: plane_n / plane_h are derived from the extrinsics by pt_calib_finish() */
  int group;                   /* camera group = the pod the camera belongs to; default 0 (pt_calib_finish leaves it).  Only the duplicate-track
                                  merge looks at it: a pair is examined by images of a group that last updated one of the two tracks */
  double plane_n[3];
  double plane_h;
  int has_ego_mask_row;
  double ego_mask_row;
  double trusted_range_m;      /* <= 0 or +inf: no limit.  Stored with the calibration; no zone rule uses it yet */
} pt_camera_calib;

enum { PT_CAL_REFINE = 0, PT_CAL_RESEAT = 1 };

PT_API void pt_calib_finish(pt_camera_calib* c);

/* ---- measurements (= Measurements / CameraFrame / Detection / LaneLine / CommaLanes) ---------------------------- */
typedef struct {
  int cls;
  double score;
  double kp[15];               /* 5 keypoints x (x px, y px, visibility) : FL FR RR RL centre */
  int has_box;                 /* 0: derived from the keypoints (kp_box) */
  double box[4];
} pt_detection;

typedef struct {
  int kind;                    /* 0 lane, 1 road edge */
  double score;
  int n_pts;
  const double* pts;           /* n_pts x 2 sensor pixels, row-major */
} pt_lane_line;

typedef struct {
  int cam;                     /* index into the calibration array; < 0: unknown camera (frame refused) */
  double t;
  int n_det;
  const pt_detection* det;
  int n_lane;                  /* < 0: lanes is None (no lane processing for this frame); 0: empty list */
  const pt_lane_line* lanes;
  int has_gravity;
  double gravity_cam[3];
  int has_T;
  double T_cam_to_vehicle[12];
  int has_noise;
  double imu_omega_noise[2];
} pt_camera_frame;

typedef struct {
  int n_lines;                 /* <= 4: outer-left, inner-left, inner-right, outer-right */
  int n_pts[4];                /* points per line (x and y arrays have the same length) */
  const double* x[4];          /* model frame, x forward */
  const double* y[4];          /* model frame, y RIGHT */
  double prob[4];
  double std[4];
} pt_comma_lanes;

typedef struct {
  int n_frames;
  const pt_camera_frame* frames;
  int has_comma;
  pt_comma_lanes comma;
  const char* unknown_left;    /* NULL: None; otherwise the reason text */
  const char* unknown_right;
} pt_measurements;

typedef struct {               /* = EgoSample */
  double t, speed, yaw_rate;
  int has_accel;
  double accel;
  int has_gyro;
  double gyro[3];
  int has_pose;
  double pose[3];              /* x, y, yaw */
} pt_ego_sample;

/* ---- output (library-owned, bounded) ---------------------------------------------------------------------------- */
enum { PT_TENTATIVE = 0, PT_CONFIRMED = 1, PT_COASTING = 2 };

typedef struct {               /* = TrackOut (+ the research-format record used by the replay test) */
  int id, cls;
  int n_class_probs;
  int class_ids[PT_MAX_CLASSES];
  double class_probs[PT_MAX_CLASSES];
  int state;                   /* PT_CONFIRMED | PT_COASTING (published tracks only) */
  double p_exist;
  double x, y, heading, length, width, speed;
  double cov[9];               /* 3x3 row-major */
  double point[4];
  double point_cov[16];        /* 4x4 */
  double nearest[2];
  int has_rect, is_long, in_view, occluded;
  int n_seen_by;
  int seen_by[PT_MAX_CAMERAS]; /* camera indices, in the order the cameras first updated the track */
  int age, hits, miss, n_meas;
  int has_yaw;
  double yaw;
  double t_update;             /* always 0.0, as in the reference */
  int has_rect_state;          /* the PUBLISHED track has a rectangle (the track owns a rectangle filter and gate P did not withhold it) */
  double rect[7];
  double rect_P[9];            /* 3x3 */
  int rect_withheld;           /* publish-time gate P (docs/POD_TRACKER_LATENCY_ONE_STATE.md 6.1): the track owns a rectangle farther than
                                  gate_thr from its point state; it is published from the point state (has_rect = 0, has_rect_state = 0) */
  double gate_d, gate_thr;     /* the two numbers of that decision: distance rectangle centre - point state, max(4 m, 0.3 x range); 0 without a rectangle filter */
} pt_track_out;

typedef struct {               /* every alive track (also tentative): the reference's debug['alive'] */
  int id, state, cls;
  double p_exist, x, y;
} pt_alive_out;

typedef struct {
  int n;                       /* stations */
  double y[PT_MAX_STATIONS];
  double var[PT_MAX_STATIONS];
} pt_boundary_out;

typedef struct {
  int state;                   /* 0 occupied, 1 free, 2 unknown */
  double p_occupied;
  int raw_on, on_hold;
  int n_ids;
  int ids[PT_MAX_TRACKS];
  int has_reason;
  char unknown_reason[PT_REASON_LEN];
  int lane_mode_rect;          /* lane_mode == 'rect' (else 'lane') */
  int lane_occupied;
  int has_strip;               /* lane strip known (lane mode) */
  double strip[4][3];          /* (x, inner |y|, outer |y|) at the four zone stations */
  double vanished_t;           /* zone.SideZone.vanished_t: last sighting of a road user that vanished in the zone; <= 0: none */
  int guarded;                 /* SideZoneOut.guarded: the raw-box guard held back a `free` */
} pt_zone_out;

typedef struct {
  double t;
  int cycle, n_tracks_alive, n_tracks_published, n_frames;
  int n_camera_age;
  int camera_age_cam[PT_MAX_CAMERAS];
  double camera_age_s[PT_MAX_CAMERAS];
  double ego_age_s;            /* may be +inf */
  int warmup;
  int n_stats;
  char stat_name[PT_MAX_STATS][PT_NAME_LEN];
  double stat_value[PT_MAX_STATS];
  /* native-only diagnostics */
  int ref_raise_cases;         /* published point tracks for which the Python reference would raise AttributeError */
  int dropped_dets, dropped_tracks, dropped_other;
  /* live reconfiguration (kept by pt_reset) */
  int calib_seq;               /* successful pt_set_camera / pt_remove_camera calls */
  int reseat_retired;          /* tracks retired by RESEAT / removal (rule 1) */
} pt_health_out;

typedef struct {
  double t;
  int n_tracks;
  pt_track_out tracks[PT_MAX_TRACKS];
  int n_alive;
  pt_alive_out alive[PT_MAX_TRACKS];
  int n_stations;
  double stations[PT_MAX_STATIONS];
  int n_lanes;                 /* 4: L2 L1 R1 R2 */
  pt_boundary_out lanes[4];
  int n_edges;                 /* 2: EL ER, or 0 when edges are off */
  pt_boundary_out edges[2];
  pt_zone_out zones[2];        /* [0] left, [1] right */
  pt_health_out health;
} pt_output;

/* ---- lifecycle -------------------------------------------------------------------------------------------------- */
PT_API pt_tracker* pt_create(const pt_config* cfg, const pt_camera_calib* calib, int n_calib); /* NULL on error */
PT_API void pt_destroy(pt_tracker* tr);
PT_API int pt_reset(pt_tracker* tr);   /* power-on state, as PodTracker.reset(); the cameras and the health counters calib_seq /
                                          reseat_retired are kept */
PT_API int pt_step(pt_tracker* tr, double t, const pt_measurements* meas, const pt_ego_sample* ego, int n_ego,
                   const pt_output** out);

/* ---- live reconfiguration: legal after pt_create and between pt_step calls, same thread as pt_step ---------------- */
/* Add (unknown name; `mode` ignored, treated as RESEAT) or replace the calibration of the camera of this name.  Returns the
   camera's slot (>= 0), which is the `cam` index for pt_camera_frame and stays the same while the camera exists; < 0 on error:
     PT_ERR_ARG   null, pt_calib_finish not called, name empty or not NUL-terminated within PT_NAME_LEN, non-finite value
                  (trusted_range_m may be +inf), rotation part not orthonormal (1e-6), size <= 0, mode not 0 / 1,
                  REFINE that changes K / width / height
     PT_ERR_FULL  PT_MAX_CAMERAS cameras in use
   On any error the tracker is unchanged.  REFINE keeps every track and re-bases the camera's road-plane filter; RESEAT retires the
   tracks last updated by the camera and deletes its image boxes, plane filter, gravity history and last view. */
PT_API int pt_set_camera(pt_tracker* tr, const pt_camera_calib* calib, int mode);
/* Remove the camera: RESEAT rules, then free the slot (a later pt_set_camera may reuse it).  PT_ERR_ARG for an unknown name
   (tracker unchanged); returns PT_OK. */
PT_API int pt_remove_camera(pt_tracker* tr, const char* name);
/* Replace the zone rule's configuration (ZoneConfig: edges of the car in the vehicle frame, hold times) between pt_step calls.  Tracks, hold
   timers and warm-up are not touched.  PT_ERR_ARG for null or a non-finite value (tracker unchanged). */
PT_API int pt_set_zone(pt_tracker* tr, const pt_zone_config* zone);

PT_API const char* pt_version(void);
PT_API int pt_abi_version(void);
PT_API const char* pt_last_error(const pt_tracker* tr);  /* tr == NULL: error of the last failed pt_create */
/* sizeof() of the public structs, so a binding can check its layout */
/* which: 0 pt_config 1 pt_camera_calib 2 pt_detection 3 pt_camera_frame 4 pt_ego_sample 5 pt_output
   6 pt_lane_line 7 pt_comma_lanes 8 pt_measurements 9 pt_track_out; -1 for an unknown number.  ABI 2: pt_camera_calib (1) and
   pt_output (5) changed size; no new number. */
PT_API int pt_sizeof(int which);
PT_API void pt_lane_station_names(char names[6][4]); /* L2 L1 R1 R2 EL ER */

#ifdef __cplusplus
}
#endif
#endif
