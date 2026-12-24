/* podtrack_near.h: the near-edge signal, the nearest road edge beside our car per side (track/nearedge.py, the reference).  INFORMATION ONLY: nothing
 * may act on it.
 *
 * It is the nearest place of the ONE edge we track: a nearer edge can go unseen, and a far value never proves that there is room.  A value can be
 * paint or a slab joint and not an edge at all, above all under 0.8 m.  sigma does not cover either error.
 *
 * ADDITIVE to podtrack.h, like podtrack_comp.h: nothing there is renumbered or removed and PT_ABI_VERSION is NOT changed; a binding probes
 * pt_near_abi() (and the symbols) and checks pt_near_sizeof().
 *
 * valid == 0 means NOT KNOWN: never "no edge", never "free".  dist / sigma / x_from / x_to / age / id are then 0. */
#ifndef PODTRACK_NEAR_H
#define PODTRACK_NEAR_H
#include "podtrack.h"

#ifdef __cplusplus
extern "C" {
#endif

#define PT_NEAR_ABI 1

/* reason: the order of nearedge.REASONS */
enum { PT_NEAR_NO_DATA = 0, PT_NEAR_NONE, PT_NEAR_NO_STATIONS, PT_NEAR_SPREAD, PT_NEAR_RANGE, PT_NEAR_HOLD, PT_NEAR_SUPPORT, PT_NEAR_BAD_VALUE,
       PT_NEAR_TOO_NEAR, PT_NEAR_TOO_FAR };
/* source: the order of nearedge.SOURCES */
enum { PT_NEAR_SRC_NONE = 0, PT_NEAR_SRC_TRACKED_EDGE, PT_NEAR_SRC_LINE_MAP };

typedef struct {
  int valid, reason, source, id;
  int pictures;                /* pictures of the last 3 s that support the stretch (0 when the shape tests already failed) */
  double dist;                 /* m from the body side to the nearest place of the tracked edge, > 0 */
  double sigma;                /* m, one standard deviation */
  double x_from, x_to;         /* stretch along the body, vehicle frame */
  double age;                  /* s since a camera last saw the edge there */
} pt_near_edge;

typedef struct {
  pt_near_edge side[2];        /* [0] left, [1] right */
} pt_near_out;

PT_API int pt_near_abi(void);
PT_API int pt_near_sizeof(void);   /* sizeof(pt_near_out) */
PT_API int pt_get_near(pt_tracker* tr, pt_near_out* out);   /* the newest values (at the time of the newest closed cycle / bin) */

#ifdef __cplusplus
}
#endif
#endif
