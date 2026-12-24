"""Every constant of the reference tracker, named once, each with its source.  Vehicle frame x forward, y left; times in s, lengths in m,
angles in rad.

Sources: D = trk-design DESIGN.md / prototype 82fee73c40 (values chosen on our own drives, the same ones that score them);
R = trk-review REVIEW.md (required change); O = owner ruling; T = existing sidepod code; C = chosen by Claude here, not approved.
NOT re-tuned in this branch.  The review warns that calibration matters more than any of these numbers."""
from dataclasses import dataclass, fields


@dataclass
class WorldConfig:
  # ---- measurement (the noise and slow-error numbers are measure.MeasureConfig, trk-impl-12)
  cam_change_s: float = 0.5         # D: "takes over" = that camera has not updated the track for this long
  # ---- states
  q_stand: float = 0.03             # D: m / sqrt(s), standing place wanders with our odometry
  acc: float = 2.0                  # D: m/s^2 / sqrt(Hz), moving
  v0_along: float = 13.0            # D: start speed sigma along our direction (mean 0)
  v0_across: float = 3.0            # D: start speed sigma across our direction
  temper: float = 0.35              # D: exponent on the likelihood ratio standing : moving (errors are correlated)
  p_stand0: float = 0.75            # D: prior of standing for vehicles
  switch_rate: float = 0.02         # D: mode change probability per second
  gate: float = 14.0                # D: chi-square gate of association and outliers
  moving_below: float = 0.3         # D: p_stand under this: shown moving
  standing_above: float = 0.7       # D: p_stand over this: shown standing
  # ---- length as second range evidence (REVIEW 6 package 3 / 3.4)
  len_on: bool = True               # R: tried and measured (NOTES.md)
  len_sigma: float = 0.30           # C: sigma of ln(flat-road length / class length) at 0 m, before the per-picture correlation factor
  len_sigma_per_m: float = 0.015    # C: growth with distance
  len_max_r: float = 20.0           # C: no length evidence beyond this
  len_min_aspect: float = 0.4       # C: |sin(view angle to the length axis)| under this divides the sigma (end-on views say little)
  len_outlier: float = 3.0          # C: in sigmas; larger residuals are down-weighted
  # ---- start / end
  soft_s: float = 1.0               # D, trk-impl-12: a box partly on our body may feed a confirmed track only this long after its last clear box
  start: float = 0.45               # D: score to start a track
  low: float = 0.10                 # D: lowest score that may feed one
  start_zone: float = 0.20          # D: start score near the zone (vehicles)
  zone_margin: float = 1.5          # D: "near the zone"
  l0: float = -1.6                  # D: existence log-odds prior
  conf_l: float = 2.0               # D: existence to confirm
  conf_l_person: float = 4.0        # D
  n_conf: int = 3                   # D: sightings to confirm
  n_conf_weak: int = 4              # R (package 4): slower confirmation for weak boxes away from the zone
  n_conf_person: int = 8            # D
  l_max: float = 5.0                # D
  pd_corr: float = 0.35             # D: misses are correlated in time
  l_end: float = -0.5               # D: a confirmed track ends below this (not while the zone holds it, R)
  l_end_new: float = -3.0           # D
  new_age_s: float = 1.2            # D: an unconfirmed track lives at most this long
  new_unseen_s: float = 0.6         # D
  unseen_stand_s: float = 6.0       # D: standing, out of view
  unseen_move_s: float = 1.2        # D: moving
  max_range: float = 60.0           # D
  max_tracks: int = 64              # C: capacity; the weakest end first
  inside_y_extra: float = 0.67      # C (R package 4 / D prototype |y| < 1.6): no start for a centre within our half width + this ...
  inside_rear_extra: float = 0.4    # C: ... and from this far behind our rear edge to our front edge
  # ---- duplicates
  dup_across: float = 0.9           # D: two boxes of one picture on one vehicle: across the ray ...
  dup_log: float = 0.25             # D: ... and in log range
  near_across: float = 1.3          # D: no new track this near an existing one (across) ...
  near_log: float = 0.3             # D: ... and in log range
  re_across: float = 1.0            # D: re-attach a missed box
  re_log: float = 0.6               # D
  twin_across: float = 1.0          # D
  twin_log: float = 0.55            # D
  twin_n: int = 6                   # D
  excl_overlap: float = 0.2         # D: two vehicles cannot share road
  excl_new_s: float = 0.15          # D
  excl_s: float = 0.3               # D
  excl_seen_both_s: float = 1.0     # D: pair seen >= 5 times in one picture
  excl_full: float = 0.5            # D
  excl_full_s: float = 0.05         # D
  # ---- shape
  heading_keep: float = 0.985       # D: heading histogram forgetting
  heading_gain: float = 0.12        # D
  size_pull: float = 0.01           # D: permanent pull of length / width to the class value
  row_still_v: float = 0.5          # C (R package 5): we have "not moved" under this speed ...
  row_still_s: float = 3.0          # C: ... for this long
  row_dist: float = 10.0            # C: neighbours of a row within this distance
  row_min_n: int = 2                # C: standing neighbours needed
  row_weight: float = 4.0           # C: weight of the neighbours' heading in the histogram
  # ---- zone
  p_on: float = 0.3                 # T: zone.py rule of record
  zone_seen_s: float = 0.3          # D: a track updated this recently is "vehicle", older is "hold"
  rel_s: float = 0.3                # D: occupied this long after a vehicle is tracked elsewhere
  latch_s: float = 10.0             # R / brief: cap of "occupied until seen empty or tracked elsewhere"
  clear_share: float = 0.9          # D: share of the cells that must have been seen empty
  clear_window_s: float = 1.0       # D
  cell_bearing: float = 0.04        # D: rad, a ray this near a cell's bearing ...
  cell_behind: float = 0.3          # D: ... and this much farther sees through it
  cell_box_score: float = 0.45      # D: boxes used as "far thing seen"
  warmup_s: float = 0.5             # T
  unknown_blocks_auto: bool = True  # C (brief): `unknown` stops the START of an automatic lane change (never a driver-requested one)
  # ---- nearest edge beside us (REVIEW 4.2, O: the fixed 2.5 m rule is rejected)
  edge_no_lane: float = 2.1         # R: from our body side; car 1.9 m + 0.2 m
  edge_narrow: float = 3.3          # R: 2.1-3.3 = narrow: published, never blocks
  edge_min_n: int = 3               # R: stations
  edge_spread: float = 0.8          # R
  edge_gap_min: float = 0.2         # R
  edge_gap_max: float = 6.0         # R
  edge_hold_s: float = 0.5          # R: the conditions must have held this long
  edge_drop_s: float = 0.15         # C: a shorter drop-out does not restart the 0.5 s
  edge_x0: float = -2.0             # D (prototype stations 18..23): stretch beside us that is read
  edge_x1: float = 3.0              # D
  edge_abs_max: float = 25.0        # R (line-design section 0): |y| beyond this is not an edge
  # ---- noLane (REVIEW e2e-ref 2 / F5): OFF until the owner decides
  no_lane: bool = False             # O: a fixed distance is not to be a rule (owner); when True, only today's edge slot may raise noLane, never the line map
  edge_sigma_k: float = 2.0         # R: noLane needs distance + this many sigmas under edge_no_lane; cells this far behind an edge are not asked for
  edge_no_lane_steady_s: float = 1.0  # R: ... steady for this long
  # ---- time guard (REVIEW e2e-ref F2)
  future_s: float = 0.01            # T: types.CLOCK_BOUND_S, a picture later than the arrival time (when given) by more is refused
  jump_ahead_s: float = 2.0         # T: types.GAP_RESET_S, a picture this far ahead of the tracker is refused until a second one agrees
  jump_back_s: float = 0.5          # C: older pictures only, nothing accepted, for this long = the clock stepped back: restart
  lead_max_s: float = 0.16          # T: longest prediction of publish() (the compensation clamp of the product)
  # ---- association and existence (values of the prototype unless said otherwise)
  gain_scores: tuple = (0.15, 0.3, 0.45, 0.7)   # D: score steps ...
  gain_values: tuple = (0.15, 0.4, 0.8, 1.4, 2.0)   # D: ... and the log-odds one sighting adds in each step
  pair_across_max: float = 6.0      # D: m across the ray beyond which a centre box is not paired
  pair_p_floor: float = 0.03        # D: floor of a mode probability in the pairing cost
  pair_stand_min: float = 0.05      # D: standing guess takes part in the gate above this probability
  pair_conf_bonus: float = 2.0      # D: cost bonus of a confirmed track
  pair_weak_cost: float = 2.0       # D: cost penalty of a box below `start`
  re_var_range: float = 0.35        # D: re-attach: position sigma added along the ray, share of the range
  re_var_iso: float = 0.25          # D: re-attach: variance added in every direction, m^2
  vote_decay: float = 0.97          # D: class votes forgetting
  mode_dead: float = 0.02           # D: standing probability under this (and an outlier): the standing guess restarts at the moving one
  mode_logit_max: float = 6.0       # D: clamp of the standing / moving log odds
  d2_max: float = 40.0              # D: clamp of a squared innovation in the mode likelihood
  rate0: float = 0.6                # D: sighting rate of a new track ...
  rate_n0: float = 4.0              # D: ... counted as this many chances
  rate_n_max: float = 40.0          # D
  score_gain: float = 0.1           # D: running mean of the score
  pd_min: float = 0.05              # D: a camera with a smaller chance of seeing the track does not count a miss
  pd_rate_ref: float = 0.6          # D: detection chance at which the sighting rate counts fully
  miss_max: float = 0.93            # D: largest miss probability of one picture
  occl_nearer: float = 1.5          # D: a confirmed track this much nearer ...
  occl_half: float = 1.3            # D: ... within this half width of the direction hides a track
  len_l_min: float = 1.0            # C: flat-road lengths outside (min, max) are no evidence
  len_l_max: float = 15.0           # C
  len_asp_floor: float = 0.1        # C
  len_factor: float = 2.0           # C: per-picture correlation factor of the length evidence
  excl_dist: float = 8.0            # D: pairs farther apart are not compared
  excl_hits_max: int = 60           # D: sightings beyond this do not make a track more senior
  excl_together_n: int = 5          # D: pair seen this often in one picture = two real vehicles
  twin_apart: int = 4               # D: count taken back when both of a pair are seen in one picture
  twin_floor: int = -20             # D
  lost_sigma: float = 4.0           # D: an unseen track is lost when its position sigma passes max(this, lost_range * r)
  lost_range: float = 0.3           # D
  lost_after_s: float = 0.1         # D: ... and it has been unseen this long
  seen_by_s: float = 0.1001         # D: a camera counts as seeing a track this long
  inside_pub_y: float = 0.05        # D: a track centred this far inside our own car is not published
  head_sigma_deg: float = 10.0      # C: heading uncertainty handed to the zone
  recal_range: float = 0.1          # D: position sigma added on a calibration change, share of the range
  ray_box_step: float = 0.03        # D: rad between the "seen beyond" samples of one box
  # ---- shape (heading histogram, length, width)
  sh_r_min: float = 1.0             # D: smallest range used
  sh_corner_far: float = 8.0        # D: a corner is not placed farther than the centre by more than this
  sh_across: float = 0.35           # D: corner residual sigma across the ray
  sh_clip_across: float = 9.0       # D
  sh_clip_along: float = 6.0        # D
  sh_along0: float = 0.8            # D: sigma along the ray = this + sh_along_r * r
  sh_along_r: float = 0.06          # D
  sh_vel_min: float = 2.0           # D: the velocity gives a heading above this speed
  sh_vel_floor: float = 0.12        # D: rad
  sh_vel_k: float = 1.5             # D
  sh_vel_clip: float = 8.0          # D
  sh_prior_axis: float = 1.0        # D: pull towards our direction / square to it
  sh_prior_quad: float = 0.4        # D
  sh_quick_n: int = 8               # D: the heading follows at once for this many pictures ...
  sh_quick_rad: float = 0.6         # D: ... or for a jump this large
  sh_slow: float = 0.2              # D: else by this share
  sh_len0: float = 0.8              # D: size measurement sigma: (sh_len0 + sh_size_r r) / max(aspect, sh_asp) * sh_size_k
  sh_wid0: float = 0.5              # D
  sh_size_r: float = 0.05           # D
  sh_asp: float = 0.25              # D
  sh_size_k: float = 4.0            # D
  sh_size_q: float = 0.02           # D: share of the class sigma added per picture
  sh_size_step: float = 1.5         # D: largest size innovation
  sh_move_min: float = 1.0          # D: a person / two-wheeler faster than this is headed along its velocity
  row_shape_min: int = 3            # C: a neighbour needs this many shape pictures
  row_agree: float = 0.8            # C: resultant length of the neighbours' axes
  # ---- what a camera can see (views.py) and the edge adapter
  view_target_h: float = 0.4        # D: the point looked for is the middle of a car side
  view_max_deg: float = 88.0        # D
  view_margin_px: float = 20.0      # D
  view_deg1: float = 60.0           # D: detection chance view_pd1 up to view_deg1, view_pd2 up to view_deg2, else view_pd3
  view_deg2: float = 72.0           # D
  view_pd1: float = 0.75            # D
  view_pd2: float = 0.5             # D
  view_pd3: float = 0.2             # D
  view_near: float = 25.0           # D: full chance up to this range, falling over the same again
  view_far_floor: float = 0.15      # D
  ray_max_theta: float = 1.4        # D: rad from the lens axis, line points beyond are not used as "seen"
  ray_far: float = 99.0             # D: range of a ray at or above the horizon
  ray_min_down: float = 0.012       # D: a ray must point down at least this much to have a road point
  edge_sigma_floor: float = 0.05    # C: smallest edge sigma
  # ---- zone sample cells
  cells_along: int = 11             # D: 11 x 3 = 33 points
  cell_inset_rear: float = 0.4      # D
  cell_inset_front: float = 0.3     # D
  cell_gaps: tuple = (0.85, 1.65, 2.45)   # D: from our body side
  cell_edge_margin: float = 0.5     # D: an edge is taken this far beyond its known stretch
  # ---- timing
  late_s: float = 0.15              # T: FRAME_AGE_MAX_S, an older picture is refused
  th_edge: float = 1.15             # D: rad from the lens axis, a corner beyond this is not used for shape or length


SOURCE_LETTERS = ("D", "R", "O", "T", "C")


def sources():
  """field name -> the source comment of its line (the test checks that every constant has one)."""
  import inspect
  out = {}
  for line in inspect.getsource(WorldConfig).splitlines():
    name = line.strip().split(":")[0]
    if name in {f.name for f in fields(WorldConfig)} and "#" in line:
      out[name] = line.split("#", 1)[1].strip()
  return out
