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

Two rules make the slots tracks, one keeps the lead on its track, five hold it to vision, and one keeps far-class
slots from standing in for it:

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
  floored  Under 20 m, with vision sure of its lead, a radar lead that vision never vouched for (never within the
           margin below), or one no longer read, is never nearer than vision's nearest range of the last 0.5 s less
           max(2 m, 20%), unless its track came in from the side or vision itself came nearer: the cut-ins. On routes
           97-9c a slot born far but sitting on the car, and a slot coasting on a stale speed, read 3-6 m short with
           vision right; every reading that vision later came down to was exempt. A track vision agreed with keeps its
           range when vision moves on to the car beyond (route 00000091 at 264 s, `kept`).
  far      A slot in a far class (array_b_object_class) is no low-speed lead without vision: on routes 97-9c 27 of
           the 29 such leads were returns the car later drove through, one braking at -1.75 m/s^2 with long on.
  speed    Under SPEED_V_EGO_MPS, with vision sure of its lead, steady (its range within SPEED_STEADY_M over
           FLOOR_LOW_S) and under 20 m, a track the radar is not measuring (it coasts it, array_b_recorder.
           radar_coasted, or it is unread) whose speed is more than SPEED_DV_MPS from vision's lead and whose range
           is within SPEED_NEAR_M of vision's is not chosen for the lead, nor kept. On route 000000a3 (2026-12-10)
           a car pulling away from a stop braked the Accord twice: the lead's slot coasted at the speed it last had
           and closed to 3.4 m (-2.27 m/s^2), and a second return off the same car, coasting stopped, took the
           low-speed override at 4.8 m (-0.60). Vision read 1.4-3.8 m/s. A measured Doppler speed, a jumping
           vision range (route a3 at 68019 s: 7.5 to 17 m past a car at 6 m) or speed above SPEED_V_EGO_MPS leave
           radard's rules as they were.
  fell     A track that sat on vision's lead and then comes FELL_M nearer than it within FELL_S, while reading
           FELL_DV_MPS slower, has left the car: it is not chosen or kept for either lead until its speed is vision's
           again. Vision must be sure, under FELL_SEEN_M and unbroken (no step over FELL_VISION_STEP_M), and the track
           must not have come from the side. On route 000000a9 (2026-12-11, bookmark at 63465 s, 14 m/s) the radar's
           own measured track of a lead 26 m out, slowing at 1 m/s^2, swung to a 6 m/s^2 fall in 0.9 s and 6 m short;
           the radar then coasted it 0.3 s and dropped it, and `unread` carried it 1 s more to 12 m at -8.6 m/s
           closing. Vision held the car at 25 m and 12 m/s throughout. The planner asked -3.5 for 1 s; the car
           reached -4.9 m/s^2 and lost 8 m/s. A lead that really brakes takes vision's range down with it.

The CAN tracks are still kept, as the feed gives them, for the adjacent-lane labels (radard reads them from
RadarD.tracks); nothing that reaches long control reads them.

Replayed on logged reads, undriven.
"""
from __future__ import annotations

import math
import time
from collections import deque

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
FAR_CLASSES = 0x0300           # TVA-A170 classes that give range from further on (array_b_object_class)
FLOOR_SEEN_M = 20.0            # the floor holds under this vision range, as `bounded` does
FLOOR_PROB = 0.9               # and only with the model this sure of its lead
FLOOR_SHORT_M = 2.0            # a radar lead may read this much ...
FLOOR_SHORT_FRACTION = 0.20    # ... or this share of the range nearer than vision (radar sits ~1.5 m short of it)
FLOOR_LOW_S = 0.5              # vision's nearest range over this long: a vision range jumping out is never followed
CUT_IN_S = 1.0                 # how far back a cut-in is looked for
CUT_IN_DY_M = 1.5              # a track this far aside within CUT_IN_S came in from the side
CUT_IN_SEEN_M = 3.0            # vision's own range falling this much within CUT_IN_S: it sees the nearer car too
SPEED_DV_MPS = 1.0             # a track this far off vision's lead speed is not that lead (route a3: 1.3-3.9 m/s)
SPEED_V_EGO_MPS = 4.0          # radard's V_EGO_STATIONARY: where its low-speed override takes a stopped track
SPEED_STEADY_M = 2.0           # vision's range spread over FLOOR_LOW_S: more and it moved to another car
SPEED_NEAR_M = 3.0             # a coasting track this much nearer than vision is another car (route a3: 2.7 m at most)
FELL_S = 1.0                   # how far back a track's range is held against vision's
FELL_M = 1.5                   # nearer than vision by this much more than it was (route a9: 1.7 m 0.45 s in, 6 m at the end)
FELL_DV_MPS = 3.0              # and this much slower than vision's lead (route a9: 3.1 m/s at the same frame)
FELL_SEEN_M = 40.0             # vision's range holds to about a metre this far out
FELL_VISION_STEP_M = 1.5       # a vision range stepping more than this between frames moved to another car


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


class ArrayTrack(Track):
  """A slot's track: its class and where it stood sideways over the last CUT_IN_S."""

  def __init__(self, *args):
    super().__init__(*args)
    self.far_class = False
    self.coasted = False           # the radar is holding this slot's speed (array_b_recorder.radar_coasted)
    self.vouched = False           # vision, sure and under FLOOR_SEEN_M, once put it within the floor's margin
    self.gap: deque[float] = deque(maxlen=round(FELL_S / DT_MDL) + 1)   # its range less vision's, while vision is unbroken
    self.fell = False              # it left the car vision still sees (`fell`)
    self.sideways: deque[float] = deque(maxlen=round(CUT_IN_S / DT_MDL))

  def potential_low_speed_lead(self, v_ego: float):
    return not self.far_class and super().potential_low_speed_lead(v_ego)


def floor_margin(seen: float) -> float:
  return max(FLOOR_SHORT_M, FLOOR_SHORT_FRACTION * seen)


def floored(lead: dict, model_lead, nearest_seen: float, track: ArrayTrack | None, cut_in: bool) -> dict:
  """The radar lead's range, no nearer than vision's under 20 m allows. Its track and speed are left as they are."""
  if not (lead.get('radar', False) and float(model_lead.prob) > FLOOR_PROB and nearest_seen < FLOOR_SEEN_M):
    return lead
  if track is not None and abs(track.dRel - (float(model_lead.x[0]) - RADAR_TO_CAMERA)) <= floor_margin(nearest_seen):
    track.vouched = True
  trusted = track is not None and track.vouched and track.direct
  if not cut_in and not trusted:
    lead['dRel'] = max(lead['dRel'], nearest_seen - floor_margin(nearest_seen))
  return lead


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
    self.seen: deque[float | None] = deque(maxlen=round(CUT_IN_S / DT_MDL))   # vision's lead range, None when unsure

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
        track = self.array_tracks[identifier] = ArrayTrack(identifier, v_lead, radar.kalman_params)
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
      track.far_class = bool(int(target.get("flags", 0)) & FAR_CLASSES)
      track.coasted = bool(target.get("coasted", False))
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
    for track in self.array_tracks.values():
      track.sideways.append(track.yRel)

  @staticmethod
  def agrees(track: Track, lead, v_ego: float) -> bool:
    """The vision lead could be this track: radard's own bounds, and no further sideways than KEEP_DY_M."""
    seen = float(lead.x[0]) - RADAR_TO_CAMERA
    return (abs(track.dRel - seen) < max(0.25 * seen, 5.0) and abs(track.yRel + float(lead.y[0])) < KEEP_DY_M
            and (abs(track.vRel + v_ego - float(lead.v[0])) < 10 or v_ego + track.vRel > 3))

  def contradicted(self, vision, v_ego: float, model_v_ego: float) -> set[int]:
    """The `speed` rule: tracks vision, sure and near, says are not its lead by their speed."""
    seen = float(vision.x[0]) - RADAR_TO_CAMERA
    if not (v_ego < SPEED_V_EGO_MPS and float(vision.prob) > FLOOR_PROB and seen < FLOOR_SEEN_M):
      return set()
    recent = list(self.seen)[-round(FLOOR_LOW_S / DT_MDL):] + [seen]
    if None in recent or max(recent) - min(recent) > SPEED_STEADY_M:
      return set()
    vision_v = v_ego + float(vision.v[0]) - model_v_ego
    return {identifier for identifier, track in self.array_tracks.items()
            if (track.coasted or not track.direct) and abs(track.vLead - vision_v) > SPEED_DV_MPS and
            abs(track.dRel - seen) <= SPEED_NEAR_M}

  def fallen(self, vision, v_ego: float, model_v_ego: float) -> set[int]:
    """The `fell` rule: tracks that were on vision's lead and dropped away from it, nearer and slower."""
    seen = float(vision.x[0]) - RADAR_TO_CAMERA
    last = self.seen[-1] if self.seen else None
    sure = float(vision.prob) > FLOOR_PROB
    unbroken = sure and seen < FELL_SEEN_M and last is not None and abs(seen - last) <= FELL_VISION_STEP_M
    vision_v = v_ego + float(vision.v[0]) - model_v_ego
    for track in self.array_tracks.values():
      if not unbroken:
        track.gap.clear()
        track.fell = track.fell and sure
        continue
      track.gap.append(track.dRel - seen)
      if (len(track.gap) > round(FLOOR_LOW_S / DT_MDL) and abs(track.gap[0]) <= SPEED_NEAR_M and
          track.gap[-1] - track.gap[0] < -FELL_M and track.vLead < vision_v - FELL_DV_MPS and
          all(abs(y) <= CUT_IN_DY_M for y in track.sideways)):
        track.fell = True
      elif track.fell and abs(track.vLead - vision_v) <= SPEED_DV_MPS:
        track.fell = False
    return {identifier for identifier, track in self.array_tracks.items() if track.fell}

  def leads(self, sm, radar, model_v_ego):
    from openpilot.selfdrive.controls.radard import get_lead
    self.tracks = self.array_tracks            # update_tracks points it at the CAN tracks again next cycle
    model_leads = sm['modelV2'].leadsV3
    # Hidden from both leads: the planner brakes for either, and vision's two are the same car nearly always. Hidden
    # from the first only, the coasting slot of route 000000a3 at 68707 s stayed the second lead down to 2.8 m.
    hidden = self.fallen(model_leads[0], radar.v_ego, model_v_ego) | self.contradicted(model_leads[0], radar.v_ego, model_v_ego)
    tracks = {k: t for k, t in self.array_tracks.items() if k not in hidden} if hidden else self.array_tracks
    output = []
    for index in range(2):
      probability = float(radar.lead_prob_filters[index].x)
      lead = get_lead(radar.v_ego, radar.ready, tracks, model_leads[index], model_v_ego, probability,
                      low_speed_override=index == 0, match=match_beside)
      chosen = int(lead['radarTrackId']) if lead.get('present', False) and lead.get('radar', False) else -1
      held = tracks.get(self.kept[index])
      if held is not None:
        agreed = probability > .5 and self.agrees(held, model_leads[index], radar.v_ego)
        self.unagreed[index] = 0 if agreed else self.unagreed[index] + 1
        nearer = chosen >= 0 and lead['dRel'] < held.dRel
        if chosen != held.identifier and not nearer and radar.ready and self.unagreed[index] * DT_MDL <= KEEP_S:
          lead, chosen = held.get_RadarState(probability), held.identifier
      if chosen != self.kept[index]:
        self.kept[index], self.unagreed[index] = chosen, 0
      output.append(bounded(lead, model_leads[index], probability))
    vision = model_leads[0]
    seen = float(vision.x[0]) - RADAR_TO_CAMERA
    self.seen.append(seen if float(vision.prob) > .5 else None)
    nearest = min([s for s in list(self.seen)[-round(FLOOR_LOW_S / DT_MDL):] if s is not None] + [seen])
    track = self.array_tracks.get(int(output[0].get('radarTrackId', -1)))
    cut_in = (max((s for s in self.seen if s is not None), default=seen) - seen > CUT_IN_SEEN_M
              or (track is not None and any(abs(y) > CUT_IN_DY_M for y in track.sideways)))
    output[0] = floored(output[0], vision, nearest, track, cut_in)
    return tuple(output)
