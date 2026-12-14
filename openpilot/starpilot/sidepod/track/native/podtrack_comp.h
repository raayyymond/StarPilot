/* podtrack_comp.h: delay compensation of the published output (docs/POD_TRACKER_LATENCY_ONE_STATE.md 2.8, package T7).
 *
 * ADDITIVE to podtrack.h, like podtrack_timing.h: nothing there is renumbered or removed and PT_ABI_VERSION is NOT changed; a binding probes
 * pt_comp_abi() (and the symbols) and checks pt_comp_sizeof().  Merging with a branch that bumps PT_ABI_VERSION is mechanical: this header and
 * src/compensate.cpp are new files.
 *
 * pt_set_out_ref(tr, t_ref) names the reference time (seconds, the clock of pt_step) the NEXT output refers to; it is consumed by that output.  The
 * output (pt_output tracks, zones) is then the state predicted from the core's time t to t_ref (lead clamped to [0, 0.160] s, counted in the
 * health counter `comp_clamped`); the filters are not touched.  Without a call every output is bit-identical to the core without this feature. */
#ifndef PODTRACK_COMP_H
#define PODTRACK_COMP_H
#include "podtrack.h"

#ifdef __cplusplus
extern "C" {
#endif

#define PT_COMP_ABI 1

typedef struct {
  int has_ref;                   /* the output was made with a reference time */
  double t_ref;                  /* t + lead (== t when has_ref == 0) */
  double lead_s;                 /* the lead applied, 0 .. 0.160 */
  int n;                         /* published tracks (the same order as pt_output.tracks) */
  int has_comp[PT_MAX_TRACKS];   /* 1: the compensation moved this track (lead > 0) */
  double comp[PT_MAX_TRACKS][3]; /* (dx, dy, dpsi): published x, y, heading minus what the output would have been without compensation */
} pt_comp_out;

PT_API int pt_comp_abi(void);
PT_API int pt_comp_sizeof(void);   /* sizeof(pt_comp_out) */
PT_API int pt_set_out_ref(pt_tracker* tr, double t_ref);
PT_API int pt_clear_out_ref(pt_tracker* tr);                       /* no reference time for the next output */
PT_API int pt_get_comp(pt_tracker* tr, const pt_comp_out** out);   /* of the newest output */

#ifdef __cplusplus
}
#endif
#endif
