// The C ABI of podtrack_timing.h (the per-frame entry points).  Nothing throws across it.
#include <cstdio>
#include <cstring>

#include "internal.hpp"

struct pt_tracker {   // the same definition as capi.cpp
  pt::Core core;
};

static int fail(pt::Core& c, const char* msg, int rc) {
  std::snprintf(c.err, sizeof c.err, "%s", msg);
  return rc;
}

extern "C" {

PT_API int pt_timing_abi(void) { return PT_TIMING_ABI; }

PT_API int pt_timing_sizeof(int which) {
  switch (which) {
    case 0: return static_cast<int>(sizeof(pt_frame_result));
    case 1: return static_cast<int>(sizeof(pt_tick_result));
    case 2: return static_cast<int>(sizeof(pt_timing_state));
    default: return -1;
  }
}

PT_API int pt_add_ego(pt_tracker* t, const pt_ego_sample* ego, int n) {
  if (!t) return PT_ERR_ARG;
  pt::Core& c = t->core;
  if (n < 0 || (n > 0 && !ego)) return fail(c, "pt_add_ego: bad argument", PT_ERR_ARG);
  try {
    c.ego.add(ego, n);
    return PT_OK;
  } catch (...) {
    return fail(c, "pt_add_ego: exception", PT_ERR_INTERNAL);
  }
}

PT_API int pt_frame(pt_tracker* t, const pt_camera_frame* f, double now, int has_now, pt_frame_result* res) {
  if (!t) return PT_ERR_ARG;
  pt::Core& c = t->core;
  c.err[0] = 0;
  if (!f || !res || f->n_det < 0 || (f->n_det > 0 && !f->det) || (f->n_lane > 0 && !f->lanes)) return fail(c, "pt_frame: bad argument", PT_ERR_ARG);
  for (int k = 0; k < f->n_lane; k++)
    if (f->lanes[k].n_pts < 0 || (f->lanes[k].n_pts > 0 && !f->lanes[k].pts)) return fail(c, "pt_frame: bad lane line", PT_ERR_ARG);
  try {
    return c.frame(*f, now, has_now != 0, res);
  } catch (const std::exception& e) {
    return fail(c, e.what(), PT_ERR_INTERNAL);
  } catch (...) {
    return fail(c, "pt_frame: unknown exception", PT_ERR_INTERNAL);
  }
}

PT_API int pt_attach_lanes(pt_tracker* t, int cam, double ts, int n_lane, const pt_lane_line* lanes) {
  if (!t) return 0;
  pt::Core& c = t->core;
  if (n_lane < 0 || (n_lane > 0 && !lanes)) return 0;
  for (int k = 0; k < n_lane; k++)
    if (lanes[k].n_pts < 0 || (lanes[k].n_pts > 0 && !lanes[k].pts)) return 0;
  try {
    return c.attach_lanes(cam, ts, n_lane, lanes);
  } catch (...) {
    return 0;
  }
}

PT_API int pt_tick(pt_tracker* t, double now, const pt_comma_lanes* comma, pt_tick_result* res) {
  if (!t) return PT_ERR_ARG;
  pt::Core& c = t->core;
  c.err[0] = 0;
  if (comma && (comma->n_lines < 0 || comma->n_lines > 4)) return fail(c, "pt_tick: comma lane report with more than 4 lines", PT_ERR_RANGE);
  try {
    pt_tick_result dummy;
    return c.tick(now, comma, res ? res : &dummy);
  } catch (const std::exception& e) {
    return fail(c, e.what(), PT_ERR_INTERNAL);
  } catch (...) {
    return fail(c, "pt_tick: unknown exception", PT_ERR_INTERNAL);
  }
}

PT_API int pt_set_unknown(pt_tracker* t, int side, const char* reason) {
  if (!t) return PT_ERR_ARG;
  return t->core.set_unknown(side, reason);
}

PT_API int pt_eval_side(pt_tracker* t, int side, pt_zone_out* z, int* changed) {
  if (!t || !z || !changed || (side != 1 && side != -1)) return 0;
  try {
    return t->core.eval_side(side, z, changed);
  } catch (...) {
    return 0;
  }
}

PT_API int pt_snapshot(pt_tracker* t, const pt_output** out) {
  if (!t || !out) return 0;
  try {
    return t->core.snapshot(out);
  } catch (...) {
    return 0;
  }
}

PT_API int pt_timing_get_state(pt_tracker* t, pt_timing_state* st) {
  if (!t || !st) return PT_ERR_ARG;
  pt::Core& c = t->core;
  std::memset(st, 0, sizeof *st);
  st->has_t_core = c.has_t_prev;
  st->t_core = c.has_t_prev ? c.t_prev : 0.0;
  st->cycle = c.cycle;
  st->oos_frames = c.oos_frames;
  for (int i = 0; i < PT_REF_COUNT; i++) st->refused_by[i] = c.refused_by[i];
  st->lanes_late = c.lanes_late;
  st->has_bin_closed = c.has_bin_closed;
  st->bin_closed = c.bin_closed;
  st->replay_runs = c.replay_runs;
  st->replay_frames = c.replay_frames;
  st->replay_closes = c.replay_closes;
  st->replay_free_to_occupied = c.replay_f2o;
  st->replay_occupied_to_free = c.replay_o2f;
  st->replay_other = c.replay_other;
  st->ring_events = static_cast<int>(c.ring.size());
  st->snap_bytes = static_cast<int>(sizeof(pt::Core::CoreSnap));
  st->replay_max = c.replay_max;
  return PT_OK;
}

PT_API int pt_set_replay_max(pt_tracker* t, int n) {
  if (!t || n < 0) return PT_ERR_ARG;
  t->core.replay_max = n;
  return PT_OK;
}

}  // extern "C"
