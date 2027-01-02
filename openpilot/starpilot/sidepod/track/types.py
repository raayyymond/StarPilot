"""Inputs, calibration and outputs of `PodTracker` (design: POD_LINK_DESIGN.md 7.4, payloads 3.4).

Frames: vehicle frame, x forward, y left, z up, origin at the rear-axle centre on the ground (research: the lidar
roof centre; every distance in the zone geometry and the nearest-point output is measured from the origin of THIS
frame, so the calibration must be given in it).  Camera frame: x right, y down, z forward (pinhole, sensor pixels).
Times are seconds on one monotonic clock (the comma clock in the daemon).
"""
from dataclasses import dataclass, field

import numpy as np

from .ego import EgoSample  # noqa: F401  (re-exported)
from .lanes import LaneConfig
from .rect_tracker import RectTrackerConfig
from .tracker import Params
from .zone import ZoneConfig

CLS_NAMES = {0: 'car', 1: 'large_vehicle', 2: 'rider', 3: 'pedestrian', 4: 'parked_two_wheeler'}
KIND_LANE, KIND_EDGE = 0, 1


# ======================================================================== configuration
# Where each default comes from (npu/results/bevtrack/RESEARCH_LOG.md; "E" = experiment entry, "D" = decision entry):
#   params          tracker.Params defaults as in the run of record (summary at the top of the log; N_CONFIRM = 3 hits, existence decay)
#   rect            rect_track.RECT_CFG (E9: rectangle filter; fixed_size False, no_dh True, sig_scale 3.0, size_anchor 0.3)
#   rect (tracker)  joint_run.TRK_CFG = tracker "lv": v0 'abs' (E22), assoc 'rect' (E23), line2 (E26), longveh (E28), slave False,
#                   kp_fallback False; cache / detections: int8 detector, cache i8_y_d1_privshort (E35)
#   plane_mode      'imu+scene' (E37 / E39: IMU prior + cars as scene observations); kconf 0.3, min_score 0.1 = pandaset_io.Seq.batches.
#                   Research data only (its IMU input was emulated, without accelerations): podtrackd runs 'calib' (POD_PLANE_MODE)
#   lane            lane_sys.REAL + MapR(confirm 3, q_miss 0.01, spacing 1 m, carry 'info') + comma + coupling 1 = run `i_b640_comma` (E44-E46)
#   zone            zone_prob.py rule `h3p1>=0.3` (E34), unknown first 0.5 s (E29 / D6); geometry = zone.ZoneConfig (placeholder)
#   frame_dt        lane_sys_run: end_frame(0.1, ...): the research cycle is one PandaSet frame = 10 Hz
CYCLE_REF_S = 0.1     # the cycle of the product (10 Hz): per-cycle counters, the existence decay and the lane ageing are defined on this grid
GAP_RESET_S = 2.0     # a step this long after the previous cycle restarts the tracker (docs/POD_TRACKER_TIMING.md E.3)
# per-frame timing (docs/POD_TRACKER_LATENCY_ONE_STATE.md 2; every value is "Claude, not approved", section 12; the native core has the same numbers in internal.hpp)
BIN_S = 0.1           # the grid of the per-0.1 s bookkeeping (hits, misses, decay, deletion, lanes): bin k = measurement times [k BIN_S, (k + 1) BIN_S)
FRAME_AGE_MAX_S = 0.150   # a frame older than this (photon time to arrival) is refused
CLOCK_BOUND_S = 0.010     # a frame whose photon time is later than its arrival by more than this is refused (a clock step forward)
SLOW_LAG_S = 0.150        # a bin is closed this long after its end (= FRAME_AGE_MAX_S: no frame of the bin can still arrive)
REFUSAL_REASONS = ('camera', 'ego', 'time', 'future', 'age', 'not_newer', 'closed_bin')   # why `frame()` refused a frame (counted per reason)


@dataclass
class TrackerConfig:
  """Defaults = the configuration of record (RESEARCH_LOG: tracker `lv` of milestone 4, joint estimator of E39 / E44,
  lane run `i_b640_comma` of E45: int8 detections + `--pod real --comma --c1`, zone rule E34 / D6; the one difference: `LaneConfig.c1` is off here).  Where each default
  comes from is stated in the dataclass docstrings of the pieces; nothing is retuned."""
  params: Params = field(default_factory=Params)              # track/tracker.py Params as run (defaults)
  rect: RectTrackerConfig = field(default_factory=RectTrackerConfig)   # rtracker2 CFG of `lv`
  lane: LaneConfig = field(default_factory=LaneConfig)        # lane_sys REAL + run settings
  zone: ZoneConfig = field(default_factory=ZoneConfig)        # zone_prob rule `h3p1>=0.3`, 0.5 s unknown
  # sys_test2 / joint_run: Seq.batches(plane_mode='imu+scene', kconf=0.3, use_rect_img=True, min_score=0.1)
  plane_mode: str | None = 'imu+scene'   # None: fixed calibration plane; 'imu', 'scene', 'imu+scene' (online road plane);
  # 'calib' (no 'imu' / 'scene'): the plane filter without inputs = the calibration plane, but a calibration refinement still keeps the tracks
  kconf: float = 0.3
  use_rect_img: bool = True
  min_score: float = 0.1
  imu_window_s: float = 5.0              # pandaset_io.IMU_WINDOW: trailing mean of the gravity direction
  # lane_sys_run: end_frame(0.1, t_start): the existence decay uses a FIXED 0.1 s per cycle (the PandaSet frame
  # period).  None = the real elapsed time since the previous cycle.  The frame-count parameters of Params
  # (N_CONFIRM, TENT_MAX_MISS, the Q_OBS lag, the zone hold's frames) were tuned at 10 Hz cycles.
  frame_dt: float | None = 0.1
  # a camera whose newest image is older than this is not counted as "in view" (research: every camera delivers each frame)
  view_max_age_s: float = 0.35
  # guard of the zone: this many vehicle boxes that reach into a side's zone within zone.BOX_GUARD_WINDOW_S keep it from reading `free`,
  # whatever the tracks say (zone.boxes_block).  0: off.
  box_guard_n: int = 3


# ======================================================================== calibration
@dataclass
class CameraCalib:
  """One camera of one pod.  K: pinhole intrinsics in the pixels of the detector / lane model's input image (the
  research tracker has no lens model; a fisheye sensor image must be rectified to such a pinhole view first, not part
  of the extraction).  T_cam_to_vehicle: 3x4 [R | t], camera axes (x right, y down, z forward) -> vehicle frame.
  plane_n / plane_h: the calibration road plane in the camera frame (n . p = h, n pointing down); default derived from
  the extrinsics (vehicle ground z = 0).  ego_mask_row: rows of the lane image from here down show the car body.
  trusted_range_m: range up to which this camera's calibration is trusted (stored only; POD_TRACKER_HANDOVER.md 5.1)."""
  name: str
  K: np.ndarray
  T_cam_to_vehicle: np.ndarray
  width: int = 1280
  height: int = 720
  plane_n: np.ndarray | None = None
  plane_h: float | None = None
  ego_mask_row: float | None = None
  trusted_range_m: float | None = None     # None, <= 0 or +inf: no limit.  Stored with the calibration; the zone rule that uses it is not in the core yet
  group: int = 0                           # camera group = the pod the camera belongs to (one clock, one stagger pattern); research / replay: all 0.
                                           # Only the duplicate-track merge looks at it (docs/POD_TRACKER_TIMING.md D); podtrackd: left pod 0, right pod 1

  def __post_init__(self):
    self.K = np.asarray(self.K, float).reshape(3, 3)
    self.T_cam_to_vehicle = np.asarray(self.T_cam_to_vehicle, float).reshape(3, 4)
    if self.plane_n is None:
      self.plane_n = self.T_cam_to_vehicle[:, :3].T @ np.array([0.0, 0.0, -1.0])
    if self.plane_h is None:
      self.plane_h = float(self.T_cam_to_vehicle[2, 3])
    self.plane_n = np.asarray(self.plane_n, float)


# ======================================================================== measurements
@dataclass
class Detection:
  """One DET record: class (0 car, 1 large vehicle, 2 rider, 3 pedestrian, 4 parked two-wheeler), score, 5 keypoints
  (x, y sensor px, visibility 0-1): 4 footprint corners FL FR RR RL + centre.  box (x1, y1, x2, y2): None = derived
  from the keypoints as the comma does (`kp_box`)."""
  cls: int
  score: float
  kp: np.ndarray
  box: tuple | None = None
  own: int = 0              # ownmask.CLEAR (0) or ownmask.PARTIAL (1: may only feed a confirmed track); boxes of our own car never get here


@dataclass
class LaneLine:
  """One LANE line: kind 0 lane / 1 road edge, score, points in sensor pixels in the decoder's order."""
  kind: int
  score: float
  pts: np.ndarray


@dataclass
class CameraFrame:
  """Everything of one camera image: detections, lane lines, and the geometry of that image time.
  t: measurement time (mid-exposure).  gravity_cam: unit gravity ('down') direction in the camera frame from the pod
  IMU at t (None: no attitude input, the online road plane runs without its IMU prior).  T_cam_to_vehicle: extrinsics
  of this image when they are not the static calibration (e.g. a mount measured per frame; the PandaSet replay).
  imu_omega_noise: additive (pitch, roll) noise in rad on the IMU prior; a TEST HOOK that carries the PandaSet
  replay's emulated IMU noise, always None in the product."""
  cam: str
  t: float
  detections: list = field(default_factory=list)
  lanes: list = field(default_factory=list)
  gravity_cam: np.ndarray | None = None
  T_cam_to_vehicle: np.ndarray | None = None
  imu_omega_noise: np.ndarray | None = None


@dataclass
class CommaLanes:
  """openpilot modelV2 lane report: four lines outer-left, inner-left, inner-right, outer-right; each line = dict(x, y)
  arrays in the model frame (x forward, y RIGHT), a probability and one std per line."""
  lane_lines: list
  probs: list
  stds: list


@dataclass
class Measurements:
  frames: list = field(default_factory=list)       # CameraFrame, any order (sorted by time inside)
  comma_lanes: CommaLanes | None = None
  unknown: dict = field(default_factory=dict)      # side ('left' / 'right') -> reason string: that pod is not usable


# ======================================================================== outputs
@dataclass
class TrackOut:
  id: int
  cls: int
  class_probs: dict          # class id -> share of the score-weighted class votes
  state: str                 # 'confirmed' | 'coasting'
  p_exist: float
  x: float                   # footprint centre in the vehicle frame (rectangle state; point state when has_rect is False)
  y: float
  heading: float             # rad
  length: float
  width: float
  speed: float               # m/s along the heading (rectangle state); |velocity of the point filter| without one
  cov: np.ndarray            # 3x3 (x, y, heading) of the rectangle filter; (x, y) of the published point filter otherwise
  point: np.ndarray          # point filter (x, y, vx, vy), absolute velocity in the vehicle axes
  point_cov: np.ndarray      # 4x4 published covariance of the point filter
  nearest: tuple             # nearest point of the rectangle to the vehicle-frame origin (x, y)
  has_rect: bool
  long: bool                 # track-owned "long vehicle" size class
  in_view: bool
  occluded: bool
  seen_by: tuple             # cameras that updated the track in this cycle
  age: int
  hits: int
  miss: int
  n_meas: int
  yaw: float | None          # heading of the last single-frame measurement, or None
  rect_withheld: bool = False   # publish-time gate P: the track owns a rectangle that lies too far from its point state to be published; has_rect is False,
                                # x / y / heading / size / speed / cov are those of the point state (docs/POD_TRACKER_LATENCY_ONE_STATE.md 6.1)
  comp: tuple | None = None     # delay compensation (2.8): (dx, dy, dpsi) = what the prediction to the reference time added to the published x, y, heading;
                                # None without compensation.  Published x - dx etc. is the uncompensated output (exactly)


@dataclass
class LaneBoundaryOut:
  key: str                   # 'L2' 'L1' 'R1' 'R2' (lane boundaries, left / right, first / second) or 'EL' 'ER' (road edges)
  x: np.ndarray              # stations (m), vehicle frame
  y: np.ndarray              # lateral position (m, left positive)
  var: np.ndarray            # variance (m^2); `known` = var < 0.3^2
  known: np.ndarray          # bool


@dataclass
class SideZoneOut:
  side: str                  # 'left' | 'right'
  state: str                 # 'occupied' | 'free' | 'unknown'
  p_occupied: float
  raw_on: bool               # P >= threshold in this cycle, before the hold
  occupying_ids: tuple       # published tracks that can overlap the zone
  unknown_reason: str | None
  lane_mode: str             # 'lane' (adjacent-lane strip from the lane state) | 'rect' (fixed rectangle fallback)
  lane_occupied: bool        # coupling 4: "adjacent lane not available"
  vanished_t: float | None = None   # track/zone.py SideZone.vanished_t: the last sighting of a road user that vanished in the zone
  guarded: bool = False             # a guard held back what was `free`: whoever has its own reason to withhold `free` gives that one instead


@dataclass
class Health:
  t: float
  cycle: int
  n_tracks_alive: int
  n_tracks_published: int
  n_frames: int              # camera frames consumed in this cycle
  camera_age_s: dict         # camera -> seconds since its last frame
  ego_age_s: float           # seconds since the newest ego sample
  warmup: bool
  stats: dict                # counters of the rectangle tracker / lane states (diagnostics)
  calib_seq: int = 0         # successful set_camera / remove_camera calls so far (kept by reset())
  reseat_retired: int = 0    # tracks retired by RESEAT / camera removal so far


@dataclass
class FrameResult:
  """what `frame()` did with one camera frame (per-frame timing).  accepted False: `reason` is one of REFUSAL_REASONS and nothing changed.
  oos: the frame was older than the tracker's time and was applied out of sequence.  zone: the verdict of the frame's own side, recomputed
  at the frame's time (None when refused); changed: its (state, reason) differs from that side's previous verdict (the daemon publishes at once)."""
  accepted: bool
  reason: str | None = None
  side: str | None = None
  oos: bool = False
  t: float = 0.0
  t_core: float | None = None
  zone: SideZoneOut | None = None
  changed: bool = False


@dataclass
class TrackerOutput:
  t: float
  tracks: list
  lanes: list                # LaneBoundaryOut x 4
  edges: list                # LaneBoundaryOut x 2
  zones: dict                # 'left' | 'right' -> SideZoneOut
  health: Health
  debug: dict = field(default_factory=dict)    # research-format records (outs / alive / lane snapshots) for the replay test
  t_ref: float | None = None   # delay compensation (2.8): the reference time the tracks and zone states refer to (None: `t`, uncompensated)
  lead_s: float = 0.0          # the lead applied = clamp(t_ref - t, 0, COMP_MAX_S)
  near: dict = field(default_factory=dict)     # 'left' | 'right' -> nearedge.NearEdgeOut at time `t` (information only, never predicted)
