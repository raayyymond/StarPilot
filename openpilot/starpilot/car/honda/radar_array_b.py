"""Fork seam: the lead from vision and the radar's own track list (Array B). The CAN object feed is not used for it.

The CAN objects on the Accord are the camera's, not the radar's. Stopped behind a car on route 00000091--6e8bf2537b
(2026-12-05, bookmark at 205 s) the object on that car read 6.31 -> 7.00 -> 6.25 -> 7.44 m while the radar's own
track sat at 6.30 m, and later the feed held no object on the car (radar 4.2 m, vision 3.95 m) and three times gave
birth to one at 7.6-8.1 m for 0.3-0.9 s. Each was the lead from its first frame; each released the stop hold; the car
crept from 6.3 m to 3.3 m.

Here every radar track of the lead is an Array B slot from the logger's snapshot, at its range and Doppler speed,
and the lead is chosen as openpilot chooses it on any radar car (radard.get_lead): the track that best fits the vision
lead, the vision lead with none, the nearest in-path track below 4 m/s. The Honda policy's own selection is not used:
replayed on these tracks over the four drives of that day (56 min) it left 133 s moving without a radar lead and
flipped radar/vision 316 times, openpilot's 57 s and 239, and openpilot's with the `kept` rule below 36 s and 85
(range jumps over 3 m: 127, 181, 105; standstill upward steps: 43, 38, 20).

Two rules make the slots tracks, one keeps the lead on its track, and two hold it to vision:

  unread   A slot missing from the snapshot (its read is over 200 ms old) stays for COAST_S at its last speed.
  stepped  A range that is not where the last read and its speed put it (another class of the same object reads
           5.8 m further on until its flags are read, array_b_object_class.py) is not taken for STEP_S.
  kept     The lead's track stays the lead while it is still a track and vision agreed with it within KEEP_S, unless
           the new choice is a nearer track. openpilot chooses afresh each frame, and hopped between two returns.
  beside   Vision matches only a track beside it: within KEEP_DY_M, or 5% of the range, of where vision puts it
           sideways. radard's match has no sideways term: route 00000097 at 801.5 s (2026-12-06), in a turn, it put a
           vision lead 15 m out on a stopped return 11.6 m out and 7.6 m to the side, and the planner warned and braked.
  bounded  Under 20 m a radar lead is never further than vision's range plus 0.5 m (8 m) to 5 m (20 m), where
           radard's own 5 m gate takes over. Stopped behind a car on routes 97 and 98 the radar's track read 3-4 m
           beyond the rear bumper while vision was within 0.1 m of it, and radard's gates all took it; in 98 the car
           crept to 1.7 m. Only the range is bounded: the track and its Doppler speed stay.

The CAN tracks are still kept, as the feed gives them, for the adjacent-lane labels (radard reads them from
RadarD.tracks); nothing that reaches long control reads them.

Replayed on logged reads, undriven.
"""
from __future__ import annotations

import math
import time

import numpy as np

from openpilot.common.realtime import DT_MDL
from openpilot.starpilot.car.honda.array_b_read_order import TRACK_ID   # radarTrackId of slot 0; CAN objects use 0-63
from openpilot.starpilot.car.honda.radar import (XCP_ASSIST_KF_MAX_DT_S, XCP_ASSIST_KF_MIN_DT_S, XCP_ASSIST_MAX_STEP_DECEL_MPS2,
                                                 XCP_ASSIST_MAX_STEP_DV_CAP_MPS, XCP_ASSIST_MAX_STEP_DV_MPS, XCP_ASSIST_MIN_AGE,
                                                 BoschALeadPolicy, Track)
from openpilot.starpilot.car.honda.radar_camera_witness import RADAR_TO_CAMERA

COAST_S = 1.0
STEP_M = 3.0
STEP_S = 0.5
KEEP_S = 1.0
KEEP_DY_M = 2.0
BESIDE_FRACTION = 0.05
BOUND_SEEN_M = (8.0, 20.0)       # vision's range ...
BOUND_BEYOND_M = (0.5, 5.0)      # ... and how far beyond it a radar lead may read
REFUSED = 0x1020     # low confidence (not a class on a firmware array_b_object_class knows) or ghost


def usable(target: dict) -> bool:
  """A slot the lead may stand on: measured (or coasted by the radar, array_b_recorder.radar_coasted), placed
  sideways, old enough, and not flagged."""
  try:
    return bool(target.get("stage") == "measured" and target.get("lat_valid", True) and not target.get("ghost", False)
                and int(target.get("flags", 0)) & REFUSED == 0 and int(target.get("age", 0)) >= XCP_ASSIST_MIN_AGE
                and float(target["dRel_m"]) > 0.0 and math.isfinite(float(target["yRel_m"]))
                and math.isfinite(float(target["vRel_mps"])))
  except (KeyError, TypeError, ValueError):
    return False


def match_beside(v_ego: float, lead, tracks: dict[int, Track]):
  """radard's match among the tracks beside the vision lead (radar y is minus model y)."""
  from openpilot.selfdrive.controls.radard import match_vision_to_track
  gate = max(KEEP_DY_M, BESIDE_FRACTION * (float(lead.x[0]) - RADAR_TO_CAMERA))
  beside = {k: t for k, t in tracks.items() if abs(t.yRel + float(lead.y[0])) < gate}
  return match_vision_to_track(v_ego, lead, beside) if beside else None


def bounded(lead: dict, model_lead, probability: float) -> dict:
  """The radar lead's range, no further than vision's under 20 m allows. Its track and speed are left as they are."""
  seen = float(model_lead.x[0]) - RADAR_TO_CAMERA
  if lead.get('radar', False) and probability > .5 and seen < BOUND_SEEN_M[1]:
    lead['dRel'] = min(lead['dRel'], seen + float(np.interp(seen, BOUND_SEEN_M, BOUND_BEYOND_M)))
  return lead


class ArrayBLeadPolicy(BoschALeadPolicy):
  def __init__(self, **kwargs):
    super().__init__(**kwargs)
    self.array_tracks: dict[int, Track] = {}
    self.kept = [-1, -1]             # the track under each lead
    self.unagreed = [0, 0]           # cycles since vision last agreed with it

  def _snapshot(self, sm) -> tuple[dict | None, float]:
    """The logger's snapshot and its age in seconds, on the clock the parent reads it with."""
    stamps = getattr(sm, 'logMonoTime', None)
    now_ns = max(int(stamps.get('modelV2', 0) or 0), int(stamps.get('radarTracks', 0) or 0)) if isinstance(stamps, dict) else 0
    boot = now_ns > 0
    if not boot:
      now_ns = time.monotonic_ns()
    snapshot = self._read_xcp_snapshot(now_ns, used_boot_clock=boot)
    if snapshot is None:
      return None, 0.0
    written = int(snapshot.get("mono_ns", 0))
    if self._replay_xcp_snapshot is None and boot:
      written += int(snapshot.get("boot_offset_ns", 0) or 0)
    return snapshot, max(now_ns - written, 0) * 1e-9

  def update_tracks(self, sm, rr, radar):
    self.xcp_assist = False        # the CAN tracks as the feed gives them: no Array B speed is laid on them
    try:
      super().update_tracks(sm, rr, radar)
    finally:
      self.xcp_assist = True
    snapshot, snapshot_age = self._snapshot(sm)
    ego = float(radar.v_ego_hist[0])
    seen = set()
    for target in (snapshot.get("targets") or ()) if snapshot is not None else ():
      if not isinstance(target, dict) or not usable(target):
        continue
      identifier = TRACK_ID + int(target["slot"])
      key = (target["slot"], target.get("rtid", target.get("radar_track_id")))
      read_ns = int(target.get("kin_updated_ns") or 0)
      v_rel = float(target["vRel_mps"])
      v_lead = v_rel + ego
      d = float(target["dRel_m"]) + v_rel * (float(target.get("kin_age_ms", 0.0)) * 1e-3 + snapshot_age)
      track = self.array_tracks.get(identifier)
      if track is not None and track.xcp_slot_key == key and abs(d - track.dRel - track.vRel * DT_MDL) > STEP_M:
        track.step_cycles += 1
        if track.step_cycles * DT_MDL <= STEP_S:
          continue                   # left unseen: it coasts where its speed puts it
        track = None                 # it stayed there: this is where the object is
      if track is None or track.xcp_slot_key != key:
        track = self.array_tracks[identifier] = Track(identifier, v_lead, radar.kalman_params)
        track.xcp_slot_key, track.xcp_active, track.step_cycles = key, True, 0
        track.update(d, float(target["yRel_m"]), v_rel, v_lead, True, True)
      elif read_ns != track.xcp_last_kin_ts_ns:
        dt = (read_ns - track.xcp_last_kin_ts_ns) * 1e-9 if 0 < track.xcp_last_kin_ts_ns < read_ns else DT_MDL
        dt = max(XCP_ASSIST_KF_MIN_DT_S, min(XCP_ASSIST_KF_MAX_DT_S, dt))
        fall = max(XCP_ASSIST_MAX_STEP_DV_MPS, min(XCP_ASSIST_MAX_STEP_DV_CAP_MPS, XCP_ASSIST_MAX_STEP_DECEL_MPS2 * dt))
        state = track.xcp_var_kf.update(v_lead, dt, max_neg_step=fall)
        track.update(d, float(target["yRel_m"]), v_rel, v_lead, True, True, xcp_kf_state=state)
      else:
        track.update(d, float(target["yRel_m"]), track.xcp_v_lead - ego, track.xcp_v_lead, True, False)
        v_rel = track.vRel
      if read_ns != track.xcp_last_kin_ts_ns or track.cnt == 1:
        track.xcp_last_kin_ts_ns, track.xcp_v_lead = read_ns, v_lead
      track.step_cycles = track.xcp_hold_frames = track.direct_age = 0
      track.direct, track.last_direct_vrel = True, v_rel
      seen.add(identifier)
    for identifier, track in list(self.array_tracks.items()):
      if identifier in seen:
        continue
      track.xcp_hold_frames += 1
      if track.xcp_hold_frames * DT_MDL > COAST_S:
        del self.array_tracks[identifier]
        continue
      track.update(track.dRel + track.vRel * DT_MDL, track.yRel, track.xcp_v_lead - ego, track.xcp_v_lead, False, False)
      track.direct = False
      track.direct_age += 1

  @staticmethod
  def agrees(track: Track, lead, v_ego: float) -> bool:
    """The vision lead could be this track: radard's own bounds, and no further sideways than KEEP_DY_M."""
    seen = float(lead.x[0]) - RADAR_TO_CAMERA
    return (abs(track.dRel - seen) < max(0.25 * seen, 5.0) and abs(track.yRel + float(lead.y[0])) < KEEP_DY_M
            and (abs(track.vRel + v_ego - float(lead.v[0])) < 10 or v_ego + track.vRel > 3))

  def leads(self, sm, radar, model_v_ego):
    from openpilot.selfdrive.controls.radard import get_lead
    self.tracks = self.array_tracks            # update_tracks points it at the CAN tracks again next cycle
    model_leads = sm['modelV2'].leadsV3
    output = []
    for index in range(2):
      probability = float(radar.lead_prob_filters[index].x)
      lead = get_lead(radar.v_ego, radar.ready, self.array_tracks, model_leads[index], model_v_ego, probability,
                      low_speed_override=index == 0, match=match_beside)
      chosen = int(lead['radarTrackId']) if lead.get('present', False) and lead.get('radar', False) else -1
      held = self.array_tracks.get(self.kept[index])
      if held is not None:
        agreed = probability > .5 and self.agrees(held, model_leads[index], radar.v_ego)
        self.unagreed[index] = 0 if agreed else self.unagreed[index] + 1
        nearer = chosen >= 0 and lead['dRel'] < held.dRel
        if chosen != held.identifier and not nearer and radar.ready and self.unagreed[index] * DT_MDL <= KEEP_S:
          lead, chosen = held.get_RadarState(probability), held.identifier
      if chosen != self.kept[index]:
        self.kept[index], self.unagreed[index] = chosen, 0
      output.append(bounded(lead, model_leads[index], probability))
    return tuple(output)
