/* podtrack_timing.h: the per-frame entry points of the tracker core (docs/POD_TRACKER_LATENCY_ONE_STATE.md, packages T1-T3).
 *
 * ADDITIVE to podtrack.h: nothing there is renumbered or removed and PT_ABI_VERSION is NOT changed; a binding probes pt_timing_abi() (and the
 * symbols) and checks pt_timing_sizeof().  Merging with a branch that bumps PT_ABI_VERSION is mechanical: this header, timing.cpp and capi_timing.cpp
 * are new files; podtrack.h is untouched.
 *
 * A tracker runs EITHER per cycle (pt_step) OR per frame (pt_add_ego / pt_frame / pt_tick); the first call fixes the mode, the other mode's calls
 * return PT_ERR_ARG until pt_reset.  Same thread as pt_step. */
#ifndef PODTRACK_TIMING_H
#define PODTRACK_TIMING_H
#include "podtrack.h"

#ifdef __cplusplus
extern "C" {
#endif

#define PT_TIMING_ABI 1

/* refusal reasons of pt_frame (pt_frame_result.reason) */
enum { PT_REF_NONE = 0, PT_REF_CAMERA, PT_REF_EGO, PT_REF_TIME, PT_REF_FUTURE, PT_REF_AGE, PT_REF_NOT_NEWER, PT_REF_CLOSED_BIN, PT_REF_RING, PT_REF_REPLAY, PT_REF_COUNT };
/* PT_REF_REPLAY: a late frame whose replay would apply more than the tracker's replay_max events again (pt_set_replay_max; default 4) */

typedef struct {
  int accepted;          /* 1: processed (the verdict of the frame's side was evaluated at the frame's own time), 0: refused (reason) */
  int reason;            /* PT_REF_* */
  int side;              /* +1 left, -1 right, 0 unknown camera */
  int oos;               /* applied out of sequence */
  int changed;           /* the side's (state, unknown reason) differs from its previous verdict */
  double t;              /* the frame's time */
  double t_core;         /* the tracker's time after the call (has_t_core == 0 before the first frame) */
  int has_t_core;
  pt_zone_out zone;      /* valid when accepted */
} pt_frame_result;

typedef struct {
  int n;                 /* sides evaluated by the slow path (a pod silent in a closed bin) */
  int side[2 * 64];      /* a tick may close several bins; at most 64 verdicts are kept (the newest per call are what matters) */
  int changed[2 * 64];
  pt_zone_out zone[2 * 64];
} pt_tick_result;

typedef struct {
  int has_t_core;
  double t_core;
  int cycle;             /* closed bins */
  int oos_frames;
  int refused_by[PT_REF_COUNT];
  int lanes_late;        /* lane parts that arrived after their bin was closed (or for no frame) */
  int has_bin_closed;
  long long bin_closed;
  /* replay (exact out-of-sequence handling): runs, frames and closes applied again, verdicts that differ from the one published before */
  int replay_runs, replay_frames, replay_closes, replay_free_to_occupied, replay_occupied_to_free, replay_other;
  int ring_events;       /* events in the log now */
  int snap_bytes;        /* sizeof one saved state (heap, one per event) */
  int replay_max;        /* the replay cost cap in events */
} pt_timing_state;

PT_API int pt_timing_abi(void);
PT_API int pt_timing_sizeof(int which);   /* 0 pt_frame_result 1 pt_tick_result 2 pt_timing_state */

PT_API int pt_add_ego(pt_tracker* tr, const pt_ego_sample* ego, int n_ego);
/* one camera frame on arrival; now / has_now: the arrival time on the frame's clock (the future and age tests; has_now == 0: no such test). */
PT_API int pt_frame(pt_tracker* tr, const pt_camera_frame* f, double now, int has_now, pt_frame_result* res);
/* the lane part of an earlier frame (cam, t) that arrived after its detections: attached while its bin is open.  Returns 1 attached, 0 not. */
PT_API int pt_attach_lanes(pt_tracker* tr, int cam, double t, int n_lane, const pt_lane_line* lanes);
/* the slow path up to `now` (comma may be NULL). */
PT_API int pt_tick(pt_tracker* tr, double now, const pt_comma_lanes* comma, pt_tick_result* res);
PT_API int pt_set_unknown(pt_tracker* tr, int side, const char* reason);   /* side +1 / -1; reason NULL clears */
PT_API int pt_eval_side(pt_tracker* tr, int side, pt_zone_out* z, int* changed);   /* 1 evaluated, 0 before the first frame */
PT_API int pt_snapshot(pt_tracker* tr, const pt_output** out);                   /* 1 filled, 0 before the first frame */
PT_API int pt_timing_get_state(pt_tracker* tr, pt_timing_state* st);
PT_API int pt_set_replay_max(pt_tracker* tr, int n_events);   /* the cap on events one replay may apply again; a later frame costing more is refused (PT_REF_REPLAY) */

#ifdef __cplusplus
}
#endif
#endif
