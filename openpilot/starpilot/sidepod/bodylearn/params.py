"""Every number of the own-body outline learner.  All of them were chosen on development drives, frozen; judged once on a new drive.  A
test that does not pass is not a reason to change one.  Picture space is the sensor in cells of 4 x 4 pixels; its size comes from the camera
model (1920 x 1080: 480 x 270 cells)."""
from dataclasses import dataclass

SCALE = 4                             # sensor pixels per cell


@dataclass(frozen=True)
class Params:
  # picture gate: chosen on development drives, frozen; judged once on a new drive
  speed_min: float = 3.0              # m/s: a picture counts only above this speed
  stop_speed: float = 1.0             # m/s: below this it is a stop, and a new stretch begins after it
  step_m: float = 8.0                 # road between two pictures while learning
  step_learned_m: float = 30.0        # ... once learned
  fast_m: float = 1000.0              # after start-up or a knock the learning spacing holds for this long
  step_s: float = 0.9                 # time between two pictures
  max_step_s: float = 2.0             # one time step counts as at most this long
  stretch_m: float = 400.0            # a stretch ends after this much road
  # evidence
  block: int = 20                     # pictures per judgement
  max_pictures: int = 300             # evidence cap: old pictures fade
  noise: float = 1.0                  # noise floor, times the middle gradient of the open-road side
  noise_min: float = 1e-3
  road_out_deg: float = 5.0           # open-road side: more than this outside the body plane ...
  road_below_deg: float = 5.0         # ... and this far below the horizon
  edge_from: float = 0.12
  edge_full: float = 0.50
  coherence_from: float = 0.30
  coherence_full: float = 0.60
  coherence_eps: float = 0.02
  # search
  search_deg: float = 1.0             # outside the body plane at most, every row
  wide_deg: float = 6.0               # the wide search of the front check
  up_deg: float = 5.0                 # the "above" region starts this far above the horizon
  rim_px: float = 890.0               # farther than this from the optical centre is the lens rim
  road_row: int = 60                  # road rows are below the horizon and below this row
  horizontal_cost: float = 0.55
  prior_out: float = 0.10
  prior_in: float = 0.004
  prior_in_max: float = 0.25
  prior_up: float = 0.004
  prior_steep: float = 0.03
  steep_deg: float = 15.0
  cap_up_deg: float = 30.0
  left_weight: float = 0.3
  left_edge_up: float = 0.6
  left_edge_road: float = 0.25
  # learned
  need_pictures: int = 60
  need_metres: float = 1000.0
  need_stretches: int = 3
  half_p90_px: float = 16.0
  half_max_px: float = 48.0
  half_max_below_deg: float = 2.0     # the largest half difference is taken this far below the horizon
  support: float = 0.35               # still edge visible along the line
  dark_support: float = 0.35          # a block that shows less than this is dark and counts neither way
  front_fit_min_deg: float = -3.0     # front camera: the free line against the body plane
  front_fit_max_deg: float = 1.0
  max_share: float = 0.45
  max_bump_deg: float = 2.0
  bump_rows: int = 12
  hold: int = 2                       # good judgements in a row
  # losing it
  bad_blocks: int = 3
  off_blocks: int = 3
  off_support: float = 0.40
  off_p90_px: float = 24.0
  off_ratio: float = 0.5
  give_up_m: float = 10000.0
  # use: the gate on the stated angle uncertainty (one standard deviation).  It is separate from the cutting limits below, which have shrunk
  # to nothing outward at 1 degree of error whatever the gate lets through
  gate_roll_std_deg: float = 1.5      # the calibration's published roll error is never below about 1 degree
  gate_yaw_std_deg: float = 1.0       # PLACEHOLDER: to be set from logged live values
  gate_pitch_std_deg: float = 1.5
  error_step_deg: float = 0.1         # the cut takes the stated error rounded up to this, so that a mask is not rebuilt for every message
  max_turn_deg: float = 1.0           # current angles against those learned with
  # cut
  margin_px: float = 12.0             # around the learned line, inside the limits
  limit_deg: float = 1.0              # outside the body plane, less the stated angle error
  limit_m: float = 0.10               # outside our side on the road, less the range times sin(stated angle error)
  horizon_deg: float = 2.0            # nearer the horizon than this nothing outside the plane is cut


PARAMS = Params()
