"""Fork seam: the lead from vision and the radar's own track list (Array B). The CAN object feed is not used for it.

The CAN objects on the Accord are the camera's, not the radar's. Stopped behind a car on route 00000091--6e8bf2537b
(2026-12-05, bookmark at 205 s) the object on that car read 6.31 -> 7.00 -> 6.25 -> 7.44 m while the radar's own
track sat at 6.30 m, and later the feed held no object on the car (radar 4.2 m, vision 3.95 m) and three times gave
birth to one at 7.6-8.1 m for 0.3-0.9 s. Each was the lead from its first frame; each released the stop hold; the car
crept from 6.3 m to 3.3 m.

Here every radar track of the lead policy is an Array B slot from the logger's snapshot, at its range and Doppler
speed, and the parent's association, keep, witness and low-speed rules run on those. With no slot on the vision lead
the lead is the vision lead's. Three rules stand where the CAN track used to be the reference:

  unread   A slot missing from the snapshot (its read is over 200 ms old) stays for COAST_S at its last speed. So a
           nearer reading is taken at once, and a further one only when the nearer has gone unseen that long.
  held     Below 4 m/s the lead's own track, while it is still there in the path, is not left for a further one. The
           parent leaves it as soon as the vision lead moves to the car beyond (same route, 264 s: stopped 7.4 m
           behind one car, vision went to the next at 12.6 m and back, three times in 5 s).
  stepped  A range that is not where the last read and its speed put it (another class of the same object reads
           5.8 m further on until its flags are read, array_b_object_class.py) is not taken for STEP_S.
  beyond   A track further than a sure vision lead (BEYOND_PROB) by more than BEYOND_M (or a quarter of its range)
           is not that lead. The parent takes anything within 5 m, which at 4 m is twice the range. Sure, because
           vision at the stoplight was at 1.0, and at 0.2-0.5 it read 6 m for the one car the radar had at 9.3 m
           (same route, 255-262 s).

The CAN tracks are still kept, as the feed gives them, for the adjacent-lane labels (radard reads them from
RadarD.tracks); nothing that reaches long control reads them.

Replayed, undriven: see the commit.
"""
from __future__ import annotations

import math
import time

from openpilot.common.realtime import DT_MDL
from openpilot.starpilot.car.honda.array_b_read_order import TRACK_ID   # radarTrackId of slot 0; CAN objects use 0-63
from openpilot.starpilot.car.honda.radar import (HONDA_BOSCH_A_LOW_SPEED_MIN_COUNT, XCP_ASSIST_KF_MAX_DT_S, XCP_ASSIST_KF_MIN_DT_S, XCP_ASSIST_MAX_STEP_DECEL_MPS2,
                                                 XCP_ASSIST_MAX_STEP_DV_CAP_MPS, XCP_ASSIST_MAX_STEP_DV_MPS, XCP_ASSIST_MIN_AGE,
                                                 BoschALeadPolicy, Track, get_RadarState_from_vision)
from openpilot.starpilot.car.honda.radar_camera_witness import RADAR_TO_CAMERA

COAST_S = 1.0
STEP_M = 3.0
STEP_S = 0.5
BEYOND_M = 3.0
BEYOND_SHARE = 0.25
BEYOND_PROB = 0.7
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


class ArrayBLeadPolicy(BoschALeadPolicy):
  def __init__(self, **kwargs):
    super().__init__(**kwargs)
    self.array_tracks: dict[int, Track] = {}
    self.vision_states = [type(self.vision_state)(prev_aLeadK=0.0) for _ in range(2)]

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

  def leads(self, sm, radar, model_v_ego):
    held = self.array_tracks.get(self.prev_lead_track_ids[0])
    self.tracks = self.array_tracks            # update_tracks points it at the CAN tracks again next cycle
    output = super().leads(sm, radar, model_v_ego)
    model_leads = sm['modelV2'].leadsV3
    threshold = float(getattr(self.starpilot_toggles, 'lead_detection_probability', 0.35))
    for index, lead in enumerate(output):
      probability = float(radar.lead_prob_filters[index].x)
      if not (lead.get('present', False) and lead.get('radar', False)) or probability <= max(threshold, BEYOND_PROB):
        continue
      seen_at = float(model_leads[index].x[0]) - RADAR_TO_CAMERA
      if float(lead['dRel']) - seen_at > max(BEYOND_M, BEYOND_SHARE * seen_at):
        output[index] = get_RadarState_from_vision(model_leads[index], self.v_ego, model_v_ego, probability,
                                                   self.vision_states[index])
        self.prev_lead_track_ids[index] = -1
        self._reset_preferred_stale_evidence(index)
    lead = output[0]
    if (held is not None and held.cnt >= HONDA_BOSCH_A_LOW_SPEED_MIN_COUNT and held.potential_low_speed_lead(self.v_ego)
        and lead.get('radarTrackId', -1) != held.identifier and (not lead.get('present', False) or held.dRel < lead['dRel'])):
      output[0] = held.get_RadarState(float(radar.lead_prob_filters[0].x))
      self.prev_lead_track_ids[0] = held.identifier
      self._reset_preferred_stale_evidence(0, held.identifier)
    return output
