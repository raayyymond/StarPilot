"""The named numbers of the own-body outline learner.  They were chosen on development drives, frozen; judged once on a new drive.  A test
that does not pass is not a reason to change one.  Some small constants of the method stay as literals in `learner.py`: the ramp of the
steeply-down weight (over 20 degrees), the power of the along-the-plane factor for road edges (8), the 3-cell lag of the outer-edge
penalty, the +-2 cells around a line when its old edge is looked up and the every-7th-cell sample of the noise floor.

Picture space is the sensor in cells of 4 x 4 pixels; its size comes from the camera model (1920 x 1080: 480 x 270 cells)."""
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
  # search (the weights from horizontal_cost on are the method's own; the design does not list them as parameters)
  search_deg: float = 1.0             # outside the body plane at most, every row
  wide_deg: float = 6.0               # the wide search of the front check
  up_deg: float = 5.0                 # the "above" region starts this far above the horizon
  # farther off the optical axis than this is the lens rim, taken from the lens model, so it follows the camera.  The value is what the
  # development learner's fixed radius in pixels amounts to with the pod lens
  rim_deg: float = 78.3
  # the rows the learner JUDGES are below the horizon (from the angles) and below this row of cells.  Kept as in the development learner; it
  # is not derived from the camera model and it is not the horizon: in the middle column that lies near row (cy - fy * pitch) / 4 (pitch
  # down in radians, distortion left out), and roll or a steeper pod shows road above row 60.  The refusal of a stored outline does not use it
  road_row: int = 60
  horizontal_cost: float = 0.55
  prior_out: float = 0.10
  prior_in: float = 0.004
  prior_in_max: float = 0.25
  prior_up: float = 0.004
  prior_steep: float = 0.03
  steep_deg: float = 15.0
  cap_up_deg: float = 30.0
  # THE HORIZON.  The horizon of the world is a strong still line in every picture.  It is not our car: an edge running along it, this near the
  # told horizon (the true one lies within the stated angle errors of it), is no evidence.  Without this the path slides along it back to the
  # told body plane, and a mounting whose angles are off learns a line far outward
  horizon_band_deg: float = 3.0
  horizon_parallel: float = 0.9       # cosine between the edge's normal and the horizon's: above it the edge runs along the horizon
  # and the backstop, on the finished line: in the road rows this near the horizon it may lie at most `horizon_bulge_deg` farther outside the
  # body plane than anywhere in the rows below them
  horizon_rows_deg: float = 2.0
  horizon_below_deg: float = 12.0     # the rows it is compared with end this far below the horizon
  horizon_bulge_deg: float = 1.0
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
  # front camera: the free line against the body plane.  The window has to hold the body's own place PLUS the error the told angles may have
  # (the three ceilings together move the edge by about 3 degrees), or a nominal mounting within the calibration's allowance can never learn.
  # Widened from -3 .. 1 from made-up scenes (the inward side, which claims less, by more).  Not yet judged on real footage
  front_fit_min_deg: float = -4.5
  front_fit_max_deg: float = 1.4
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
  give_up_m: float = 20000.0
  # use: the gate on the stated angle uncertainty (one standard deviation).  It is separate from the cutting limits below, which have shrunk
  # to nothing outward at 1 degree of error whatever the gate lets through
  # fixed ceilings, read only from here (the tests too), so that they can be widened without touching logic.  They leave room of at least
  # a fifth above what `podcal.fusion` states without the gravity source and lane pairs, also with a lens file that states about 1 degree.
  # A lens file that states much more closes them for good; this library does not check that (it does not know the file)
  gate_roll_std_deg: float = 2.25     # the calibration's published roll error is never below about 1 degree
  gate_yaw_std_deg: float = 2.0
  gate_pitch_std_deg: float = 2.25
  ceiling_margin: float = 1.2         # each ceiling at least this many times the calibrator's floor (`record.ceiling_margin_ok`)
  error_step_deg: float = 0.1         # the cut takes the stated error rounded up to this, so that a mask is not rebuilt for every message
  max_turn_deg: float = 1.0           # current angles against those learned with
  max_outside_deg: float = 2.0        # a stored outline with a road row farther outside the body plane is refused (1.0 search + 1.0 turn)
  # cut
  margin_px: float = 12.0             # around the learned line, inside the limits
  limit_deg: float = 1.0              # outside the body plane, less the stated angle error
  limit_m: float = 0.10               # outside our side on the road, less the range times sin(stated angle error)
  horizon_deg: float = 2.0            # nearer the horizon than this nothing outside the plane is cut


PARAMS = Params()
