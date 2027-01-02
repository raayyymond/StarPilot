/* podtrack_world.h: C interface of the native world tracker (port of track/world/, own-car outline filter and track/measure.py).
 *
 * ADDITIVE to podtrack.h: nothing there changes and PT_ABI_VERSION stays.  A binding probes pw_abi() and checks pw_sizeof(i) for every struct below.
 * All angles rad, lengths m, times s (one clock).  Vehicle frame: x forward, y left, rear axle = 0.  Not thread safe: one handle, one thread.
 * Every function returning int: PT_OK or a PT_ERR_* of podtrack.h; on PT_ERR_ARG / PT_ERR_RANGE nothing has changed; after PT_ERR_INTERNAL the caller
 * must call pw_reset() (the Python side does the same after an exception of the reference). */
#ifndef PODTRACK_WORLD_H
#define PODTRACK_WORLD_H
#include <stdint.h>
#include "podtrack.h"
#ifdef __cplusplus
extern "C" {
#endif

#define PW_ABI 2
#define PW_MAX_DETS 64        /* detections of one picture (the wire limit); more: PT_ERR_RANGE */
#define PW_MAX_LINES 64
#define PW_MAX_LINE_PTS 1024
#define PW_MAX_OUT 128        /* published tracks: at most 64 live ones plus held ones whose track is gone */
#define PW_MAX_POLY 16
#define PW_MAX_POLY_PTS 256

enum { PW_LEFT = 0, PW_RIGHT = 1 };                                  /* side index; sign = +1 / -1 */
enum { PW_FRONT = 0, PW_REAR = 1 };                                  /* view */
enum { PW_REFINE = 0, PW_RESEAT = 1 };
enum { PW_UNKNOWN = 0, PW_FREE = 1, PW_OCCUPIED = 2 };               /* the numbers of PodTracks.Zone.State */
enum { PW_CAUSE_NONE = 0, PW_CAUSE_VEHICLE, PW_CAUSE_HOLD, PW_CAUSE_NO_LANE, PW_CAUSE_NO_EVIDENCE, PW_CAUSE_WARMUP, PW_CAUSE_EXTERNAL };
/* which safety rule (track/world/rules.py) kept a zone that would read free at unknown: ZoneAnswer.block of the reference */
enum { PW_BLOCK_NONE = 0, PW_BLOCK_TENTATIVE, PW_BLOCK_MAYBE, PW_BLOCK_WEAK_BOX, PW_BLOCK_WITHHELD, PW_BLOCK_LARGE, PW_BLOCK_EXPIRED,
       PW_BLOCK_DWELL, PW_BLOCK_STALE, PW_BLOCK_BODY_CAP, PW_BLOCK_MISMATCH };
enum { PW_EDGE_NONE = 0, PW_EDGE_SLOT, PW_EDGE_NEAR };

typedef struct pw_tracker pw_tracker;

typedef struct { double fx, fy, cx, cy, k[4]; int width, height; } pw_lens;

typedef struct {
  int side, view;
  pw_lens lens;
  double R[9], p[3];                     /* camera -> vehicle rotation (row-major) and lens position: the mounting in force */
  int n_poly;                            /* body outline, sensor pixels; at least 1 polygon (no outline: do not add the camera) */
  int poly_n[PW_MAX_POLY];
  double poly[PW_MAX_POLY][PW_MAX_POLY_PTS][2];
  int has_handle;
  double handle_box[4], handle_max_width, handle_grow_px, handle_grow_radius;
} pw_camera;

typedef struct { int cls; double score, kx[5], ky[5], vis[5]; } pw_det;     /* sensor pixels, order FL FR RR RL centre */
typedef struct { int n; const double* xs; const double* ys; } pw_line;      /* sensor pixels, decoder order */

typedef struct {
  int kind;                              /* PW_EDGE_*; NONE = this picture brings no edge for the side (the old one ages) */
  int n;                                 /* SLOT: the stations of today's tracked edge */
  const double *xs, *ys, *var;           /* var may be NULL */
  const uint8_t* known;
  int valid, line_id;                    /* NEAR: a finished NearEdge */
  double dist, sigma, x_from, x_to, age;
} pw_edge;

typedef struct {
  double t;
  int has_now; double now;               /* arrival time on the clock of t */
  int side, view;
  double pose[3], speed, yaw_rate;       /* our (X, Y, psi) in the road-fixed frame at t */
  int n_dets; const pw_det* dets;
  int n_lines; const pw_line* lines;
  pw_edge edge[2];                       /* by side */
  int reason[2];                         /* by side: 0 = usable, else the caller's code, given back in pw_zone_out.reason */
} pw_picture;

typedef struct {
  int64_t id;
  int cls, coasting;                     /* coasting 0 = confirmed (seen by a camera within seen_by_s) */
  double x, y, heading, length, width, speed, p_exist;
  double cov[9];                         /* (x, y, heading) */
  double vcov[4];                        /* velocity, car axes */
  int seen_mask;                         /* bit side * 2 + view */
} pw_track_out;

typedef struct {
  int has, state, cause, reason, narrow;
  double share, probability;
  int n_ids; int64_t ids[PW_MAX_OUT];    /* ascending */
  int block;                             /* PW_BLOCK_*; other than NONE only with unknown / noEvidence */
} pw_zone_out;

typedef struct { double t, t_ref; int n; pw_track_out tracks[PW_MAX_OUT]; pw_zone_out zone[2]; } pw_out;

typedef struct {                         /* counters since pw_create or the last pw_reset (as the reference's reset()) */
  int64_t restart, refused_time, refused_future, refused_ahead, refused_late, reattached, start_inside_ego, duplicate_start, non_finite_dropped, capacity,
          bad_input;
} pw_stats;

PT_API int pw_abi(void);
PT_API int pw_sizeof(int which);         /* 0 pw_camera 1 pw_det 2 pw_line 3 pw_edge 4 pw_picture 5 pw_track_out 6 pw_zone_out 7 pw_out 8 pw_stats 9 pw_lens */
/* constants by position: the fields of WorldConfig then MeasureConfig, a tuple as name_0, name_1, ... (world_config.def) */
PT_API int pw_config_count(void);
PT_API const char* pw_config_name(int i);
PT_API double pw_config_default(int i);

/* the safety rules by position: the fields of rules.py ZoneRules (world_rules.def).  NaN = None; only the fields that may be None take it. */
PT_API int pw_rules_count(void);
PT_API const char* pw_rules_name(int i);
PT_API double pw_rules_default(int i);
/* pw_create with the safety rules: rules = pw_rules_count() values, or NULL = the defaults (the strict set, as pw_create).  NULL is returned for a set
   the native tracker does not have: inside_margin or box_clear_margin other than NaN. */
PT_API pw_tracker* pw_create_rules(const pt_zone_config* zone, int sides, const double* cfg, int n_cfg, const double* rules, int n_rules);
/* sides: bit 0 left, bit 1 right (sides that have a pod).  cfg: pw_config_count() values, or NULL = defaults; NULL is returned for values the
   native tracker cannot run (cells_along other than 11). */
PT_API pw_tracker* pw_create(const pt_zone_config* zone, int sides, const double* cfg, int n_cfg);
PT_API void pw_destroy(pw_tracker*);
PT_API int pw_reset(pw_tracker*);        /* tracks, zones, clock, counters, handle memory go; cameras, zone and the id counter stay */
PT_API int pw_set_zone(pw_tracker*, const pt_zone_config* zone);
PT_API int pw_set_camera(pw_tracker*, const pw_camera* cam, int mode);
PT_API int pw_remove_camera(pw_tracker*, int side, int view);
/* one picture.  PT_OK: accepted.  1: refused by the time guard (counted, state otherwise unchanged). */
PT_API int pw_frame(pw_tracker*, const pw_picture* pic);
/* the output at t_ref (clamped to [t, t + lead_max_s]) and our pose there; the tracker's state is NOT changed.  reason: 2 codes or NULL = those of the
   newest picture.  While no picture has been accepted, out->t and out->t_ref are NaN, n = 0 and no zone is answered.
   *out stays valid until the next call on this handle. */
PT_API int pw_publish(pw_tracker*, double t_ref, const double pose[3], const int* reason, const pw_out** out);
PT_API int pw_get_stats(pw_tracker*, pw_stats* out);

#ifdef __cplusplus
}
#endif
#endif
