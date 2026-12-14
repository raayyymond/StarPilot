"""Delay compensation of the published output (docs/POD_TRACKER_LATENCY_ONE_STATE.md 2.8, package T7).

Owner: "Tracker should take into account its own delay."  What is published refers to a reference time `t_ref` ahead of the core's time `t_core`
(the time every filter is at): `t_ref = receive stamp of the triggering frame + T_PROC`.  Rules implemented here:

  * OUTPUT ONLY.  `predict_view` returns copies of the tracks' filters predicted from `t_core` by the lead with the ordinary `predict` of each filter
    (constant velocity; the car's own motion over the lead as a constant arc from the newest speed and yaw rate, `EgoMotion.from_can_imu`; the process
    noise of the lead added).  Nothing is written back: the filters, the existence probability, the bins and the slow path never see `t_ref`.
  * the lead is clamped to [0, COMP_MAX_S]; a clamp (either side) is counted (`comp_clamped`), never an exception.
  * existence is not predicted.

The native core does the same in `src/compensate.cpp` with the same arithmetic.
"""
import copy
import math

import numpy as np

from .kalman import EgoMotion

T_PROC_S = 0.010        # the tracker's own processing allowance in the reference time (Claude, not approved; its p99 budget, section 12)
COMP_MAX_S = 0.160      # FRAME_AGE_MAX (150 ms) + T_PROC (Claude, not approved)
CLAMP_EPS_S = 1e-9      # a lead within 1 ns of a bound is at the bound, not a clamp


def lead_of(t_core, t_ref):
  """-> (lead, clamped): lead = clamp(t_ref - t_core, 0, COMP_MAX_S); `clamped` when the raw lead was outside the range (or not a number).
  `t_ref` None: (0.0, False) - no compensation requested."""
  if t_ref is None:
    return 0.0, False
  raw = t_ref - t_core
  if not math.isfinite(raw):
    return 0.0, True
  if raw < -CLAMP_EPS_S:
    return 0.0, True
  if raw > COMP_MAX_S + CLAMP_EPS_S:
    return COMP_MAX_S, True
  return min(max(raw, 0.0), COMP_MAX_S), False       # within 1 ns of the bounds: the rounding of a difference of two large times is not a clamp


def ego_arc(tracker, lead):
  """the car's own motion over `lead`: a constant arc of the newest speed and yaw rate (what the last motion of the tracker gave)."""
  return EgoMotion.from_can_imu(float(tracker.ego_v[0]), float(tracker.yaw_rate), lead)


def predict_view(tracker, lead):
  """-> {track id: (kf, rect or None)}: copies of every track's point filter and rectangle filter predicted by `lead` (> 0).  The tracker is not touched
  (arrays are copied before the filters' own predict, which re-binds its state)."""
  ego = ego_arc(tracker, lead)
  d = np.array([ego.dx, ego.dy])
  out = {}
  for tr in tracker.tracks:
    kf = copy.copy(tr.kf)
    kf.x, kf.P = tr.kf.x.copy(), tr.kf.P.copy()
    kf.predict(ego)
    r = getattr(tr, 'rect', None)
    if r is not None:
      rc = copy.copy(r)
      rc.x, rc.P = r.x.copy(), r.P.copy()
      rc.predict(ego.dt, d, ego.dpsi)
      r = rc
    out[tr.id] = (kf, r)
  return out
