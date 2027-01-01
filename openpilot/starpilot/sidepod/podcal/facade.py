"""The facade `podcalibd` drives: one `PodCalibrator` per pod serial.

Feed methods take timestamps in SECONDS on one monotonic clock (the comma's); no wall clock is read.  `step(t)` returns a `msg.Pod`
(the design's `podCalibration.Pod`, field by field).  Garbage (NaN, wrong shapes, timestamps going backwards) is rejected and counted
in `stats`.  Memory is bounded: fixed-size rings, short deques.

Cameras: every `physical` taken or published here is the WIRE camera (the sensor / stream index of the link).  Inside, the calibrator thinks
in BODY SLOTS (frames.py: slot 0 at yaw 45 deg of the pod body, slot 1 at 135 deg); `flip` says which wire camera sits in which slot
(slot = wire ^ flip) and is applied at this boundary only.  `lenses` are the two real lenses by wire camera (None: `lens`, the built-in
design lens, for both).  `basis` is the checksum of the assumptions in use (podcal/record.py), stored with what is learned under them.

Typical use per pod:
  feed_comma_calibration(rpy_calib | None, calibrated)  at 4 Hz       feed_car(...)                       at 100 Hz
  feed_comma_imu(t, accel_sensord, gyro_sensord)        at 104 Hz      feed_comma_lanes(...)               at 20 Hz
  feed_pod_imu(t, accel, gyro)                          at the pod's rate
  feed_pod_lanes(t, physical, lines, declared_role=None) per camera frame; `physical` is the sensor index of the link, never a role
  feed_object(t, physical, expanding)                   per tracked object (counted only: objects confirm nothing)
  set_applied_side(t, side | None)                      the side the pod reports as applied (`pl_config_state.effective.side`)
  connect(t) at every link-up, disconnect(t), step(t) at 4 Hz, export() / restore() around Params.
Comma IMU numbers are the raw `sensord` message values (see frames.py: they are not the device frame).

Clock (design 8.1 item 5): one monotonic clock in seconds; only `step` advances it.  A feed stamped more than 2 s ahead of it is
rejected (`clockJump`), one more than 5 s behind it is rejected (`staleFeed`); a step that jumps back by more than 5 s re-anchors every
timer and the range limiter without letting anything rise.
"""
from collections import deque
import math

import numpy as np

from . import budget, frames, lane_direction as ld, lane_range, limits, mount, rot, side as sd
from .fusion import NEED, Fusion
from .imu_align import (A1_MIN_SPEED, A2_CLOSE, COMMA_POS_V, QUIET_RATE, A1Gate, Aligner, Gravity, GravityRoll, GyroBlock, HeadingBinner, HeadingBlock,
                        TiltTracker, wrap)
from .lens import Lens
from .msg import MOUNT_FULL, MOUNT_INVALID, MOUNT_REDUCED, Camera, LaneMount, Pod, Reason, Req, Requirement, SideSource, Source, Status
from .store import PodRecord

D = math.pi / 180.0
TILT_APPLY_DEG, TILT_MOVED_DEG, TILT_HOLD_S = 0.2, 3.0, 2.0     # applied above 0.2 deg held 2 s; M2: above 3.0 deg held 2 s
SLEW_DEG = 0.2                       # [4.5 F1] the published rotation turns at most this much per message while `calibrated` with no mount event (7.3)
LINK_TILT_MOVED_DEG = 1.5            # M1: gravity change at rest against the stored reference after a counted link-up
LINK_GAP_S = 3.0                     # M1: a link outage longer than this, or one that contained a standstill
HANDLING_MOVED_DEG, HANDLING_WINDOW_S, BIN_S = 5.0, 2.0, 0.1       # M3
HANDLING_MAX_SPEED = 2.0             # m/s: M3 runs while the car moves at walking pace or less (the SPEED, not the standstill flag)
S1_OPEN_DEG, S1_QUIET_DPS, S1_QUIET_S, S1_HOLD_S, S1_AFTER_M3_S = 1.0, 0.3, 1.0, 2.5, 10.0   # S1 (design 7.3): never an event, nothing on screen
S1_REST_SPEED, S1_REST_S, S1_COMMA_DPS, S1_WINDOW_S = 0.3, 1.0, 1.0, 2.0
# Knock watches.  While driving, the exact check (A3, `TiltTracker`) needs a constant speed and a straight road, so a knock could stay unread for half a
# minute or more, and a turn about the vertical is not in gravity at all.  Three watches only ever LOWER the range: they never put it above the
# unwatched range without a new measurement, correct no angle, raise no event and change no status.  W1: the gyros (sees every axis, within a second).
# W2: gravity without the constant-speed rule (holds the range down until the exact check has read the knock).  W3: no W2 window for too long, so no
# claim.  W1 also marks the rings stale once it has closed (as S1 does; for both a measured disagreement of the sources stays), so the rings are learned
# again: the published angles and the stored record's rotation CAN differ from those without the watches after W1 opened; status, "Pod moved" and the
# mount bands do not.  The range may return at once after a W1 / W2 dip, and it may be 0 under W3 (the one exception to "the range never returns to
# zero").
W1_OPEN_DEG, W1_BINS, W1_HOLD_S = 2.0, 10, 2.5  # W1: the pod's turn over the comma's in 1 s of gyro, at every speed (ordinary driving: at most 1.2 deg)
W2_DEG = 1.0                                     # W2: the gravity change against the reference, read while the car also speeds up or brakes
W3_STALE_S, W3_MOVING_SPEED = 30.0, 1.0          # W3: this long on the move without a W2 window and the range is 0 until the next one
COARSE_MIN_SPEED, COARSE_CURV, COARSE_CHI_DEG, COARSE_SUBS, VISION_AGREE_DEG = 2.0, 0.005, 5.0, 5, 12.0   # the coarse lane block of 6.4 (b)
PEER_SAME_DEG = 0.3                  # both pods show the same tilt change: the comma moved
HEADING_AGREE_DEG = 20.0             # A1 against A2 for sideConfirmed
# The comma's lane lines and a pod picture are compared by the time their PICTURES were taken (a pod picture arrives later than the comma
# publishes, so publish times never match).  A short history is kept and the line nearest in time is used, at most this far away.
COMMA_LANE_MAX_GAP_S = 0.1
COMMA_LANE_HISTORY = 20              # 1 s of the comma's lane lines at 20 Hz
# The lane blocks' use of the comma's lines (the car's heading in the lane: gate and correction; with it, sub-blocks half as long).  Off: it
# had never run on a real drive (its lines were never matched), and switching it on changes calibration results, so that is its own
# decision.  The left / right check from lane lines uses the matched lines either way.
LANE_BLOCKS_USE_COMMA = False
# A contradiction by the lane check once the motion sensors have confirmed the side.  Off: it is counted and reported (`lane_disagrees`,
# stats "laneContradiction") and changes nothing, because real lane lines can be wrong for long stretches and this has not been judged on real
# footage.  On: it latches and invalidates the pod until the next counted link-up.  Without the motion sensors' confirmation it always blocks.
LANE_CONTRADICTION_INVALIDATES = False
CHECK_MIN_SPEED = 5.0
MOVING_SPEED = 0.3
LANE_MAX_DV = 0.6                    # m/s over 2 s (0.3 m/s^2): lane frames in harder acceleration are not used
STEADY_LAT = 0.2                    # m/s^2: speed x turn rate (centripetal) that still counts as steady
STEADY_DV = 0.3                     # m/s: speed spread over 2 s that still counts as steady for the gravity direction
SUSPECT_RANGE_CAP_M = 5.0
DISTURBED_TILT_DEG = 0.5             # `disturbed`: a tilt seen and not applied counts above this (smaller ones are within the stated error)
IMU_DEAD_S = 1.0
LANE_WHY_S = 5.0
CLOCK_AHEAD_S, CLOCK_BACK_S = 2.0, 5.0
MAX_SPEED, MAX_STEER_DEG = 100.0, 2000.0         # m/s, deg: beyond this a carState value is garbage
MAX_ACCEL, MAX_GYRO = 200.0, 35.0                # m/s^2, rad/s
RATE_MAX_AGE_S = 0.2                             # a `deviceMotion` rate older than this is not used (design 3.0)
BIAS_AFTER_REST_S, BIAS_MIN_BINS, BIAS_BINS = 1.0, 20, 200   # gyro bias: per-axis MEDIAN of the rest bins of the last 20 s, from 1 s after the rest began, valid from 2 s
ROLE_MISMATCH_FRAMES, ROLE_OK_FRAMES, APPLIED_WAIT_S = 100, 40, 10.0
G_MIN_SPEED = 6.7                                # m/s: the gravity roll only above this (design 3.4)

SIDE_DECISION_NEED = 24              # (m/s^2)^2 of A2 excitation in the open block: about one firm start or stop
REFINE_A1_NEED = 10                  # A1 mini-blocks for the refinement row
WAITING_REASON = {Req.sideDecision: Reason.needAcceleration, Req.headingEvents: Reason.needAcceleration, Req.rotation: Reason.needTurns,
                  Req.commaReady: Reason.commaNotCalibrated}
GATE_REASONS = {"speed", "curvature", "vertical", "blinker", "heading", "spacing", "block_geometry", "block_residual"}


class PodCalibrator:
  def __init__(self, serial, slot=0, car=None, lens=None, preference="auto", factory_source="design",
               factory_crc=0, body_from_imu=None, lever_enabled=True, lenses=None, flip=0, basis=0, optics_sigma_deg=None,
               body_from_cameras=None, angles_refused=False):
    # measured camera angles by BODY SLOT (None: the drawing's), and whether the pod's file states some that are not used
    self.body_from_cameras = None if body_from_cameras is None else tuple(np.asarray(r, float) for r in body_from_cameras)
    self.angles_refused = bool(angles_refused)
    self.lenses = None if lenses is None else tuple(lenses)     # by wire camera
    self.flip, self.basis = int(flip) & 1, int(basis)
    self.optics_sigma_deg = None if optics_sigma_deg is None else float(optics_sigma_deg)
    self.lever_enabled = bool(lever_enabled)           # test-only: False switches form 2 of the side check off (the form-1-alone Monte-Carlo set)
    self.serial, self.slot = serial, slot
    self.car = car if car is not None else _generic_car()
    self.lens = lens or Lens()
    self.preference = preference
    self.factory_source, self.factory_crc = factory_source, factory_crc     # source None = no record at all
    self.body_from_imu = body_from_imu
    self.override = None
    self.height_suspect = False
    self.synced = True
    self.reset_generation = ""
    self.stats = {}
    self.connected = True
    self.peer_side, self.peer_tilt = None, None
    self.mount_events_total = 0
    self.down_t, self.down_standstill = None, False
    self.clock = None                              # newest step time: the library's clock
    self.applied_side, self.applied_known = None, False
    self.moved_log = []                            # (t, trigger) of every "moved" event: M1 / M2 / M3 only (kept across resets)
    self.tilt_log_max = 0.0                        # largest A3 tilt change seen (published as tiltMaxDeg)
    self.disturbance_log = []                      # S1: [(t, phi_deg)] of the closed disturbances (published as `disturbances` = len)
    self.w1_log = []                               # W1: [(t, deg)] of the openings (each also counts in `disturbances`)
    self.s1_win = deque(maxlen=40)                 # (t, w_rel * 0.1 s) per bin while the car is at rest
    self.s1_open, self.s1_sum, self.s1_phi, self.s1_quiet_t, self.s1_until = False, np.zeros(3), 0.0, None, -1e9
    self.s1_max_deg = 0.0                          # the largest 2 s window sum seen at rest
    self.handling_max_deg = 0.0                    # largest 2 s integral of the pod-over-comma rotation seen (published as handlingMaxDeg)
    self.m3_last_t = -1e9
    self.m3_episode = False                        # [4.3 D9] a handling episode is open: the car has not exceeded 2.0 m/s since the last M3 trigger
    self.m1_reading_deg = None                     # [4.3] the gravity change read at the last counted link-up (None: none / skipped); published as m1ReadingDeg
    self.turn_log = []                             # [4.3] turns applied by S2 or the direction step, [(t, yaw deg, kind)]: empty while neither is built (published as turnsApplied)
    self.rest_turn_max = 0.0                       # [4.3] S2's largest reading over its threshold (published as restTurnMax)
    self.lane_model_id = None                      # of the pod's lane messages; None: none seen.  The pod's, not learned: a redo keeps it
    self._full_reset()

  # ================================================================== state
  def _full_reset(self):
    self.al = Aligner(self.body_from_imu)
    self.fusion = Fusion(design_lens=self.factory_source == "design", optics_sigma_deg=self.optics_sigma_deg)
    self.gyro_block, self.heading_block, self.hbinner = GyroBlock(), HeadingBlock(), HeadingBinner()
    self.tilt, self.gravity = TiltTracker(), Gravity()
    self.decider, self.check, self.lever = sd.SideDecider(), sd.SideCheck(), sd.LeverFitFast()
    self.a1_gate, self.gravity_roll = A1Gate(), GravityRoll()
    self.rest, self.rest_t = deque(maxlen=6), -1e9         # DP4: heading bins at rest (pod a_b, comma a_w)
    self.dec_block, self.dec_centre = HeadingBlock(), None  # DP4: the side-decision block (open until decided)
    self.lanes = ld.PodLanes(self.lens)
    self.acc = self.lanes.cam                       # role -> CameraLanes
    self.coarse = {0: ld.CameraLanes(self.lens), 1: ld.CameraLanes(self.lens)}    # [4.2] the coarse block of 6.4 (b): feeds nothing but (b)
    self.a2_recent = deque(maxlen=5)                # [4.2] rotations of the last 5 CLOSED A2 blocks (6.4 a is judged on their medoid)
    self.vision_block_bad = False                   # [4.2] the latest block that counts for (b) lies more than 12 deg from the expected direction
    self.a_agree = False
    self.range_noresid = {}
    self.r_pub, self.prev_out = None, None          # [4.5 F1] the published rotation and (status, mountEvents) of the previous message
    self.a_held = False                             # [4.4 E3] 6.4 (a) is held once the pod is `calibrated`: set in the step that reads `calibrated`, cleared with a2_recent
    self.pair_deltas = deque(maxlen=50)             # (delta_az, delta_el) of the pair blocks: the lane model's range bias, in the stats
    self.window_clip = 0                            # mount.LANE_CLIPPED / DET_CLIPPED of the last step, both cameras together
    self.lane_range = lane_range.LaneRange()        # `Pod.laneMount` with its hysteresis
    self.lane_step_delta = None                     # deg (roll, pitch, yaw): the attitude with the lanes minus without, None: no lanes used
    self.bands = {r: mount.BandState() for r in self.acc}
    self.steer = {r: mount.WindowSteer() for r in self.acc}
    self.limiter = {r: budget.RangeLimiter() for r in self.acc}
    self.r_vw = frames.vehicle_from_device((0.0, 0.0, 0.0))
    self.comma_ready = getattr(self, "comma_ready", False)
    self.v, self.standstill, self.gear_forward, self.steer_deg = 0.0, True, True, 0.0
    self.v_hist = deque(maxlen=80)
    self.blinker_t = -1e9
    self.yaw_rate, self.pitch_rates = 0.0, deque(maxlen=20)
    self.pitch_rate_2s = 0.0                        # the 2 s mean pitch rate the lane gate uses (bias-free)
    self.dm = deque(maxlen=40)                      # (t, w_device) of `deviceMotion.angularVelocityDevice` while valid, 20 Hz
    self.rest_since = None
    self.bias_c, self.bias_p = deque(maxlen=BIAS_BINS), deque(maxlen=BIAS_BINS)      # rest bins of the comma gyro (device frame) and of the pod gyro (B)
    self.comma_lanes = deque(maxlen=COMMA_LANE_HISTORY)      # (picture time, y_left, p_left, y_right, p_right, chi)
    self._lane_new = 0                              # lane contradictions begun and not yet taken (`take_lane_contradictions`)
    self.last_pod_imu_t = None
    self.fresh_blocks, self.lines_seen_since_link = 0, False
    self.rm_bad, self.rm_good, self.role_mismatch = 0, 0, False
    self.side_pub_t, self.side_pub = None, None
    self.last_fit, self.tilt_deg = None, 0.0
    self.psi_a1 = None
    self.est, self.est_dirty = None, True
    self.tilt_since, self.tilt_max, self.tilt_big_since = None, 0.0, None
    self.range_side = None
    self.handling = deque(maxlen=40)                # (t, excess rotation of the pod over the comma, rad) per 0.1 s bin at standstill
    self.rest_bins = 0                              # consecutive 0.5 s heading bins with the car at rest (M1 reads its window only from rest)
    self.link_pending, self.prev_side, self.prev_side_event = False, None, False
    self._watch_reset()
    self.apply_tilt_now = False
    self.comma_moved = False
    self.recal, self.mount_changed, self.not_mounted = False, False, False
    self.lane_why = (-1e9, "")
    self.lines_seen_t = -1e9
    self.redo_pending = False
    self.status, self.status_since = Status.uncalibrated, 0.0
    self.side_confirmed = False
    self.flipped = 0
    self._event_flag = False

  def set_lane_model(self, model_id):
    """the model id of the pod's lane messages"""
    self.lane_model_id = int(model_id)

  def _lane_mount(self, est, side, status):
    """`Pod.laneMount`, and what the lane step changes on the motion sensors' attitude (for the log)"""
    self.lane_step_delta = None
    if side is None:
      return LaneMount.notJudged
    nominal = frames.vehicle_from_body_nominal(side)     # of the unit: the two cameras are one rigid body, so one answer
    if est.r_vb is not None and est.r_vb_motion is not None and est.b_pitch:
      a, b = mount.attitude_error_deg(est.r_vb, nominal), mount.attitude_error_deg(est.r_vb_motion, nominal)
      self.lane_step_delta = tuple(x - y for x, y in zip(a, b, strict=True))
    if status != Status.calibrated:
      return LaneMount.notJudged
    if est.r_vb_motion is None or est.sigma_motion is None:
      return LaneMount.outside                       # a calibrated pod always has them; if not, nothing shows that it is inside
    return self.lane_range.judge(self.lane_model_id, side, mount.attitude_error_deg(est.r_vb_motion, nominal),
                                 tuple(math.degrees(float(s)) for s in est.sigma_motion))

  @property
  def disturbed(self):
    """a knock or disturbance is open: S1, W1 or W2 (while its angle is in the sigmas), W3 stale, or a tilt seen and not applied"""
    return bool(self.s1_open or self.fusion.s1_phi > 0 or self.w1_open or self.w1_phi > 0 or self.w2_phi > 0 or self.w3_s >= W3_STALE_S
                or self.fusion.pending_tilt > math.radians(DISTURBED_TILT_DEG))

  def redo(self, generation):
    """'Redo calibration': deletes this pod's state (the caller deletes the stored entry); works while driving"""
    self._full_reset()
    self.reset_generation, self.redo_pending = str(generation), True

  def connect(self, t):
    """link-up.  It COUNTS when the link was down for more than 3 s or the car stood still at any moment of the outage (a shorter outage in
    motion is a data gap and resets nothing).  At a counted link-up (design 7.3, revision 4.1): the range ceiling restarts at 0 and the side
    is decided and confirmed again; the gravity change at rest against the stored reference is "moved" above 1.5 deg (M1), else nothing
    is carried over; a fresh A1 heading is the calibration (no stored heading, no comparison, no event)."""
    if not _finite(t):
      self._count("garbage")
      return
    if self.down_t is None:                            # a link-up without a recorded link-down: no outage, the car's own state decides
      outage, stood = 0.0, bool(self.standstill)
    else:
      outage, stood = t - self.down_t, self.down_standstill
    if outage <= LINK_GAP_S and not stood and self._estimate().r_wb is not None:
      self.connected, self.down_t = True, None         # a data gap in motion: a pod cannot be re-placed on a moving car; nothing resets
      self._count("shortOutage")
      return
    had = self._estimate().r_wb is not None and self.tilt.ref is not None
    self.m1_reading_deg = None                         # this link-up has not been read yet
    self.down_t, self.down_standstill = None, False
    self.connected = True
    self.link_pending = bool(had)                     # the first gravity reading after this link-up is compared with the stored reference
    self._relearn(True)
    self.recal = self.recal or bool(had)

  def _relearn(self, side_event):
    """everything this pod learned from its sensors is dropped: A1, A2, B, G, the side and its checks; the range ceiling restarts at 0"""
    self.prev_side, self.prev_side_event = self.decider.side, side_event
    mevents = self.fusion.mount_events
    self.al = Aligner(self.body_from_imu)
    self.gyro_block, self.heading_block, self.hbinner = GyroBlock(), HeadingBlock(), HeadingBinner()
    self.decider, self.check, self.lever = sd.SideDecider(), sd.SideCheck(), sd.LeverFitFast()
    self.a1_gate, self.gravity_roll = A1Gate(), GravityRoll()
    self.dec_block, self.dec_centre = HeadingBlock(), None
    self.rest, self.rest_t = deque(maxlen=6), -1e9
    self.side_confirmed = False
    self.tilt.win = []
    self.psi_a1 = None
    for a in self.acc.values():
      a.reset()
    for a in self.coarse.values():
      a.reset()
    self.a2_recent.clear()
    self.a_held = False
    for b in self.bands.values():                     # learned anew: not settled again until `calibrated`
      b.reset()
    self.lane_range.reset()
    self.lane_step_delta = None
    self.r_pub, self.prev_out = None, None
    self.vision_block_bad = False
    for s_ in self.steer.values():
      s_.reset()
    self.fusion.reset()
    self.fusion.mount_events = mevents
    self.apply_tilt_now, self.tilt_since, self.tilt_big_since = False, None, None
    self.fusion.pending_tilt = 0.0
    self._watch_reset()
    for lim in self.limiter.values():
      lim.restart()                                   # a link-up that counts restarts the range ceiling (design 2.2)
    self.fresh_blocks, self.lines_seen_since_link = 0, False
    self.rm_bad = self.rm_good = 0
    self.role_mismatch = False
    self.est, self.est_dirty = None, True

  def disconnect(self, t=None):
    """link down.  The time and whether the car stood still are kept for the link-up rule of 7.3 (M1)"""
    if self.connected:
      self.down_t = float(t) if _finite(t) else (self.clock if self.clock is not None else 0.0)
      self.down_standstill = bool(self.standstill)
    self.connected = False

  def set_peer(self, side=None, tilt_change_deg=None):
    """the other pod's side (conflict check) and its current tilt change as a V-frame (x, y) vector in deg (comma-moved check)"""
    self.peer_side, self.peer_tilt = side, tilt_change_deg

  def set_override(self, height_m, height_std_m, x_m, y_m, xy_std_m):
    """developer-only mount override (design 8.4); published as positionSource = override"""
    vals = (height_m, height_std_m, x_m, y_m, xy_std_m)
    if all(isinstance(v, (int, float)) and math.isfinite(v) for v in vals) and height_std_m > 0 and xy_std_m > 0:
      self.override = tuple(float(v) for v in vals)
    else:
      self._count("badOverride")

  def clear_override(self):
    self.override = None

  def _lens(self, slot):
    """the lens of the camera in body slot `slot`"""
    return self.lens if self.lenses is None else self.lenses[slot ^ self.flip]

  def set_factory(self, source, crc=0):
    # something learned: an estimate, or a gravity reference still to be compared (a restored calibration, a link-up with no fit yet)
    changed = self.factory_crc != crc and (self._estimate().r_wb is not None or self.tilt.ref is not None)
    self.factory_source, self.factory_crc = source, crc
    self.fusion.design_lens = source == "design"
    if changed:                                         # another factory record: what was learned with the old one is void (M1)
      self._moved(self.clock if self.clock is not None else 0.0, "M1factory")

  def set_height_suspect(self, flag):
    self.height_suspect = bool(flag)

  def set_synced(self, flag):
    self.synced = bool(flag)

  def _count(self, key):
    self.stats[key] = self.stats.get(key, 0) + 1

  def _accept(self, t):
    """the clock rules of design 8.1 item 5: finite, not more than 2 s ahead of the newest step, not more than 5 s behind it"""
    if not _finite(t):
      self._count("garbage")
      return False
    if self.clock is not None:
      if t > self.clock + CLOCK_AHEAD_S:
        self._count("clockJump")
        return False
      if t < self.clock - CLOCK_BACK_S:
        self._count("staleFeed")
        return False
    return True

  def set_applied_side(self, t, side):
    """the side the pod reports as applied (`pl_config_state.effective.side`: 'left' / 'right' / None for 0)"""
    if side not in (frames.LEFT, frames.RIGHT, None):
      self._count("garbage")
      return
    self.applied_side, self.applied_known = side, True

  # ================================================================== inputs
  def feed_comma_calibration(self, rpy_calib, calibrated):
    """`extrinsicsCalibration`: rpyCalib (roll, pitch, yaw) and whether it is valid.  Not valid: rpy 0 and commaReady is unmet."""
    ok = bool(calibrated) and rpy_calib is not None and len(rpy_calib) == 3 and all(isinstance(x, (int, float)) and math.isfinite(x) for x in rpy_calib)
    if calibrated and not ok:
      self._count("badCalibration")
    self.comma_ready = ok
    self.r_vw = frames.vehicle_from_device(tuple(rpy_calib) if ok else (0.0, 0.0, 0.0))
    self.est_dirty = True

  def feed_car(self, t, v_ego, standstill, gear_forward, steering_angle_deg, blinker):
    """`carState`: v_ego (m/s, >= 0), standstill, forward gear (drive, not reverse / park), steering angle, any blinker on"""
    if not _finite(t, v_ego, steering_angle_deg):
      self._count("garbage")
      return
    if abs(v_ego) > MAX_SPEED or abs(steering_angle_deg) > MAX_STEER_DEG:
      self._count("absurd")
      return
    if not self._accept(t):
      return
    self.v, self.standstill, self.gear_forward, self.steer_deg = abs(float(v_ego)), bool(standstill), bool(gear_forward), float(steering_angle_deg)
    if not self.connected and (self.standstill or self.v < MOVING_SPEED):
      self.down_standstill = True                     # the car stood still during the outage: the pod could have been re-placed
    self.v_hist.append((t, self.v))
    if self.connected and self.v > W3_MOVING_SPEED and self.w3_t is not None:
      self.w3_s += min(max(t - self.w3_t, 0.0), 0.5)  # W3 is counted here, not per bin: it must run when the bins stop coming
    self.w3_t = t
    if blinker:
      self.blinker_t = t

  def _steady(self, t, dv=STEADY_DV):
    """speed constant to `dv` m/s over the last 2 s: no linear acceleration leaks into the gravity direction (A3) or the squat (B)"""
    vs = [v for tt, v in self.v_hist if t - 2.0 <= tt <= t + 0.5]
    return len(vs) >= 10 and max(vs) - min(vs) < dv

  def feed_comma_lanes(self, t, y_left, p_left, y_right, p_right, heading_in_lane):
    """`modelV2` lane lines: lateral offsets (m, V frame; left positive), line probabilities, heading of the car against the lane (rad,
    positive = the car points left of the lane); t = when the picture they come from was taken"""
    if not _finite(t, y_left, p_left, y_right, p_right, heading_in_lane):
      self._count("garbage")
      return
    if abs(y_left) > 100.0 or abs(y_right) > 100.0 or abs(heading_in_lane) > 1.5 or not (0.0 <= p_left <= 1.0 and 0.0 <= p_right <= 1.0):
      self._count("absurd")
      return
    if not self._accept(t):
      return
    self.comma_lanes.append((t, y_left, p_left, y_right, p_right, heading_in_lane))

  def _comma_at(self, t):
    """the comma's lane lines of the picture taken nearest to `t`, or None when none is within COMMA_LANE_MAX_GAP_S"""
    cl = min(self.comma_lanes, key=lambda c: abs(c[0] - t), default=None)
    if cl is None or abs(cl[0] - t) > COMMA_LANE_MAX_GAP_S:
      self._count("noCommaLane")
      return None
    return cl

  def _imu_ok(self, t, accel, gyro):
    """False (counted) for a stamp outside the clock rules or an absurd magnitude; shapes and NaN are handled by the aligner"""
    if not self._accept(t):
      return False
    try:
      a, g = np.asarray(accel, float), np.asarray(gyro, float)
      if a.shape == (3,) and g.shape == (3,) and np.isfinite(a).all() and np.isfinite(g).all() \
         and (float(np.linalg.norm(a)) > MAX_ACCEL or float(np.linalg.norm(g)) > MAX_GYRO):
        self._count("absurd")
        return False
    except (TypeError, ValueError):
      pass
    return True

  def feed_comma_imu(self, t, accel_sensord, gyro_sensord):
    if not self._imu_ok(t, accel_sensord, gyro_sensord):
      return
    self.al.feed_comma(t, accel_sensord, gyro_sensord)
    self._drain(t)

  def feed_comma_rate(self, t, w_device, valid):
    """`deviceMotion.angularVelocityDevice` (rad/s, device frame) at 20 Hz, bias-free: the lane frame gates use it while it is valid and younger
    than 0.2 s; otherwise the comma gyro minus the bias learned at rest (design 3.0, 3.3)"""
    try:
      w = np.asarray(w_device, float)
    except (TypeError, ValueError):
      w = np.full(1, np.nan)
    if w.shape != (3,) or not _finite(t) or not np.isfinite(w).all():
      self._count("garbage")
      return
    if float(np.linalg.norm(w)) > MAX_GYRO:
      self._count("absurd")
      return
    if not self._accept(t):
      return
    if not valid:
      self.dm.clear()
      return
    if self.dm and t < self.dm[-1][0]:
      self.dm.clear()
    self.dm.append((t, w))

  def _rest_bias(self, store):
    return np.median(np.array(store), axis=0) if len(store) >= BIAS_MIN_BINS else np.zeros(3)

  def feed_pod_imu(self, t, accel, gyro):
    if not self._imu_ok(t, accel, gyro):
      return
    self.al.feed_pod(t, accel, gyro)
    self.last_pod_imu_t = t
    self._drain(t)

  def feed_object(self, t, physical, expanding):
    """one tracked object seen by PHYSICAL camera `physical`: does it expand (True) or contract?  Counted only (design 6.4: tracked
    objects neither confirm nor contradict a side); the counts are judged on first-drive data."""
    if physical not in (0, 1) or not _finite(t):
      self._count("garbage")
      return
    if not self._accept(t):
      return
    self._count("objects")
    side = self.decider.side
    if side is None or not (self.gear_forward and self.v > CHECK_MIN_SPEED):
      return
    role = frames.role_of_physical(side, physical ^ self.flip)
    self._count(("objFwd" if role == frames.ROLE_FORWARD else "objRear") + ("Expand" if expanding else "Contract"))

  # ================================================================== binning -> blocks
  def _drain(self, t):
    if not _finite(t):
      return
    for b in self.al.pop():
      self._on_bin(b)

  def _on_bin(self, b):
    at_rest = self.standstill and self.v < MOVING_SPEED
    if not at_rest:
      self.rest_since = None
    else:
      if self.rest_since is None:
        self.rest_since = b.t
      if b.t - self.rest_since >= BIAS_AFTER_REST_S and float(np.linalg.norm(b.g_w)) < QUIET_RATE:      # the stop jerk of the first second is left out
        self.bias_c.append(np.array(b.g_w, float))
        if self.connected:
          self.bias_p.append(np.array(b.g_b, float))
    if self.dm and b.t - self.dm[-1][0] <= RATE_MAX_AGE_S:        # lane gates: the bias-free rate of the comma (design 3.0)
      gv = self.r_vw @ self.dm[-1][1]
      self.yaw_rate = float(gv[2])
      recent = [(self.r_vw @ w)[1] for tt, w in self.dm if b.t - 2.0 <= tt <= b.t + 0.05]
      self.pitch_rate_2s = float(np.mean(recent)) if recent else float((self.r_vw @ self.dm[-1][1])[1])
    else:                                                          # fallback: the raw gyro minus the bias learned at rest
      gv = self.r_vw @ (b.g_w - self._rest_bias(self.bias_c))
      self.yaw_rate = float(gv[2])
      self.pitch_rates.append(float(gv[1]))
      self.pitch_rate_2s = float(np.mean(self.pitch_rates))
    self._handling(b)
    self._disturbance(b)
    if self.v > A1_MIN_SPEED and self.connected and self.lever_enabled:   # DP4: form 2 on 0.1 s bins, from the link-up
      self.lever.add_bin(b.t, b.g_w, b.a_b, b.a_w)
      lever_side = self.decider.side
      if lever_side is None and self.fusion.a1.count >= NEED["a1"]:
        est = self._estimate()                           # DP4: A1 alone gives the full rotation (heading over 360 deg): form 2 may
        lever_side = sd.sector(self.psi_a1) if self.psi_a1 is not None else None     # CONTRADICT before A2 has decided the side
      if lever_side is not None:
        est = self._estimate()
        self.lever.evaluate(lever_side, est.r_wb, self.r_vw, b.t)
    if self.v > A1_MIN_SPEED and self.connected:
      if not self.gyro_block.add(b.g_b, b.g_w):
        self._count("a1Dropped")
      elif self.gyro_block.ready:
        r, observed, residual = self.gyro_block.solve()
        self.gyro_block = GyroBlock()
        if not observed:
          self._count("a1Unobserved")
        elif not self.a1_gate.accept(residual):
          self._count("a1Residual")                       # an episode: the pod-against-comma gyro mismatch is far above its norm
        else:
          self._block_result(self.fusion.add_a1(r), "a1", b.t)
    hb = self.hbinner.add(b, self.v)
    if hb is not None:
      self._on_heading_bin(hb, b.t)

  def _s1_reset(self, t):
    """the window is emptied (the car moved, the gate closed); an open disturbance ends with its largest angle as phi"""
    if self.s1_open:
      self.disturbance_log.append((t, math.degrees(self.s1_phi)))
      self.fusion.disturb(self.s1_phi, keep_step=True)
      self.s1_until = t + S1_HOLD_S
      self.est_dirty = True
    self.s1_open, self.s1_sum, self.s1_quiet_t = False, np.zeros(3), None
    self.s1_win.clear()

  def _watch_reset(self):
    self.w1_win = deque(maxlen=W1_BINS)             # (t, w_rel * 0.1 s) per bin
    self.w1_open, self.w1_cur, self.w1_phi, self.w1_t = False, 0.0, 0.0, -1e9
    self.w2, self.w2_phi = TiltTracker(), 0.0
    self.w3_s, self.w3_t = 0.0, None                # seconds on the move since the last W2 window

  def _watch_apply(self):
    """the sigmas carry what the watches see now"""
    phi = max(self.w1_phi, self.w2_phi)
    if self.fusion.watch_phi != phi:
      self.fusion.watch_phi = phi
      self.est_dirty = True

  def _gravity_watch(self, hb):
    """W2: the exact check's comparison, against the same reference, without its rule of a constant speed (pod and comma feel the same
    acceleration).  Noisier, so it corrects nothing: a change above `W2_DEG` is carried by the sigmas while it is seen"""
    if not self.connected:
      self.w2.win = []                              # no window across a data gap
      return
    self.w2.add_bin(hb, True)
    if self.w2.have_window:
      self.w3_s = 0.0
    if self.link_pending or self.tilt.ref is None:
      self.w2_phi = 0.0
    else:
      self.w2.ref = self.tilt.ref
      q = self.w2.change()
      if q is not None:                             # no window (a curve, a bump): what was seen last stands
        a = rot.angle(q)
        self.w2_phi = a if a > math.radians(W2_DEG) else 0.0
    self._watch_apply()

  def _gyro_watch(self, b):
    """W1: S1's signal (pod rate - pod rest bias, minus the comma's turned into the pod) summed as a vector over the last 1 s, moving or not.
    Above `W1_OPEN_DEG` the largest sum is carried by every sigma from the next message; when the sum is back below it the rings go stale, as
    after S1.  The angle stays in the sigmas for at least `W1_HOLD_S` more and until the gravity watch has a window made after the turn"""
    if self.w1_phi > 0 and not self.w1_open and b.t - self.w1_t >= W1_HOLD_S and self.w2.have_window:
      self.w1_phi = 0.0
    if self.w1_win and b.t - self.w1_win[-1][0] > 1.5 * BIN_S:
      self.w1_win.clear()                           # a gap: the sum is over 1 s of bins, not over what is left of them
    ready = self.connected and len(self.bias_p) >= BIAS_MIN_BINS and len(self.bias_c) >= BIAS_MIN_BINS and self.fusion.a1.count >= NEED["a1"]
    est = self._estimate() if ready else None
    if ready and est.r_wb is not None and est.source == "a1":
      w_rel = (b.g_b - self._rest_bias(self.bias_p)) - est.r_wb.T @ (b.g_w - self._rest_bias(self.bias_c))
      self.w1_win.append((b.t, w_rel * BIN_S))
      turn = float(np.linalg.norm(np.sum([x for _, x in self.w1_win], axis=0)))
      if turn > math.radians(W1_OPEN_DEG):
        if not self.w1_open:
          self.w1_open, self.w1_cur = True, 0.0
          self.w1_log.append((b.t, math.degrees(turn)))
          if not self.s1_open:
            self._count("disturbances")
        self.w1_cur = max(self.w1_cur, turn)
        self.w1_phi, self.w1_t = max(self.w1_phi, self.w1_cur), b.t
      elif self.w1_open:
        self.w1_open, self.w1_t = False, b.t
        self.fusion.disturb(self.w1_cur, keep_step=True)
        self.w2.win = []                              # the gravity watch starts again: only bins after the turn
        self.est_dirty = True
    else:
      self.w1_win.clear()
    self._watch_apply()

  def _disturbance(self, b):
    """S1 (design 7.3, 4.2): the pod turned by itself while the car stands.  Never an event, nothing on screen: every sigma carries the angle
    and the rings go stale.  Signal = (pod rate - pod bias) - R_BW (comma rate - comma bias), summed as a VECTOR over 2 s; the car must have
    been at rest for 1 s (the stop jerk is not read) and the comma's own rate must be under 1 deg/s"""
    self._gyro_watch(b)
    if self.s1_until > -1e8 and b.t >= self.s1_until and self.fusion.s1_phi > 0 and not self.s1_open:
      self.fusion.s1_phi, self.s1_phi = 0.0, 0.0
      self.est_dirty = True
    gate = self.connected and self.v < S1_REST_SPEED and self.standstill and self.rest_since is not None and b.t - self.rest_since >= S1_REST_S \
        and len(self.bias_p) >= BIAS_MIN_BINS and len(self.bias_c) >= BIAS_MIN_BINS and b.t - self.m3_last_t > S1_AFTER_M3_S
    est = self._estimate() if gate else None
    if gate and est.r_wb is not None and est.source == "a1":      # R4c-patch P2: design 7.3, R_BW from a valid A1 (not the preliminary estimate)
      wc = self.dm[-1][1] if (self.dm and b.t - self.dm[-1][0] <= RATE_MAX_AGE_S) else (b.g_w - self._rest_bias(self.bias_c))
      gate = float(np.linalg.norm(wc)) < math.radians(S1_COMMA_DPS)
    else:
      gate = False
    if not gate:
      self._s1_reset(b.t)
      return
    w_rel = (b.g_b - self._rest_bias(self.bias_p)) - est.r_wb.T @ (b.g_w - self._rest_bias(self.bias_c))
    self.s1_win.append((b.t, w_rel * BIN_S))
    while self.s1_win and b.t - self.s1_win[0][0] > S1_WINDOW_S + 1e-6:
      self.s1_win.popleft()
    win_deg = math.degrees(float(np.linalg.norm(np.sum([x for _, x in self.s1_win], axis=0))))
    if len(self.s1_win) >= 15:
      self.s1_max_deg = max(self.s1_max_deg, win_deg)
    if not self.s1_open:
      if win_deg > S1_OPEN_DEG:
        self.s1_open, self.s1_quiet_t, self.s1_phi = True, None, 0.0
        self.s1_sum = np.sum([x for _, x in self.s1_win], axis=0)
        self._count("disturbances")
      else:
        return
    else:
      self.s1_sum = self.s1_sum + w_rel * BIN_S
    self.s1_phi = max(self.s1_phi, float(np.linalg.norm(self.s1_sum)))
    self.fusion.s1_phi = self.s1_phi
    self.s1_until = b.t + S1_HOLD_S
    self.est_dirty = True
    if float(np.linalg.norm(w_rel)) < math.radians(S1_QUIET_DPS):
      self.s1_quiet_t = b.t if self.s1_quiet_t is None else self.s1_quiet_t
      if b.t - self.s1_quiet_t >= S1_QUIET_S:
        self._s1_reset(b.t)
    else:
      self.s1_quiet_t = None

  def _handling(self, b):
    """M3 (design 7.3): while the car moves at 2.0 m/s or less the pod's gyro, integrated against the comma's, turns by more than 5 deg within
    2 s: the pod is being handled (a door slam is a shock of under 0.5 deg).  Rotation-invariant: only the excess of the pod's rate NORM over
    the comma's counts.  One handling is one event [4.3 D9]: a trigger while the car has not exceeded 2.0 m/s since the previous one (a wash that
    creeps, a hand on the pod for a minute) drops what was learned in between without a new event"""
    if self.v > HANDLING_MAX_SPEED:
      self.m3_episode = False                           # the car has driven off: the next handling is a new event
    if not self.connected or self.v > HANDLING_MAX_SPEED:
      self.handling.clear()
      return
    self.handling.append((b.t, max(0.0, float(np.linalg.norm(b.g_b)) - float(np.linalg.norm(b.g_w))) * BIN_S))
    while self.handling and b.t - self.handling[0][0] > HANDLING_WINDOW_S:
      self.handling.popleft()
    tot = sum(x for _, x in self.handling)
    if len(self.handling) >= 10:
      self.handling_max_deg = max(self.handling_max_deg, tot / D)
    if tot > HANDLING_MOVED_DEG * D:
      self.handling.clear()
      if self.m3_episode:
        self.m3_last_t = b.t
        mevents = self.fusion.mount_events
        self._relearn(False)                              # the same handling: what was learned meanwhile is dropped, nothing is counted
        self.fusion.mount_events = mevents
        self.tilt.ref = None
        self.est_dirty = True
        return
      self.m3_last_t = b.t
      self.m3_episode = True
      self._moved(b.t, "M3")

  def _lever(self):
    """pod position minus comma position in V (prior; the y part only once the side is known)"""
    s = {frames.LEFT: 1.0, frames.RIGHT: -1.0}.get(self.decider.side, 0.0)
    pos = self._position()[0]
    return np.array([pos[0] - COMMA_POS_V[0], s * abs(pos[1]) - COMMA_POS_V[1], pos[2] - COMMA_POS_V[2]])

  def _lever_bin(self, hb):
    """form 2 of the side check: one 0.5 s bin of the lever-arm fit, with the pod's rotation from the evidence so far (A1 / A2 blocks:
    the pod's specific force is turned into V with it, so a half turn in either chain shows in the sign of r)"""
    side = self.decider.side
    if side is None or not self.connected:
      return
    est = self._estimate()
    if est.r_wb is None or (est.source == "prelim" and self.fusion.a2.count < 1):
      return
    r_vw = self.r_vw
    self.lever.add(r_vw @ hb.dw_w, r_vw @ hb.w_w, (r_vw @ est.r_wb) @ hb.a_b, r_vw @ hb.a_w)
    self.lever.evaluate(side)

  def _on_heading_bin(self, hb, t):
    steady = self._steady(t) and self.v * abs(float((self.r_vw @ hb.w_w)[2])) < STEADY_LAT     # DP4 F4: centripetal = v x yaw rate
    self.tilt.add_bin(hb, steady)
    self.gravity.add_bin(hb, self.r_vw, steady or (self.standstill and self._steady(t)))
    self._tilt_step(t)
    self._gravity_watch(hb)
    if self.connected and self.v > G_MIN_SPEED and steady:
      self.gravity_roll.add_bin(hb.a_b, self.v * 0.5)      # steady straight driving only, never at a standstill
    at_rest = self.connected and (self.standstill or self.v < MOVING_SPEED)
    self.rest_bins = self.rest_bins + 1 if at_rest else 0
    if at_rest and float(np.linalg.norm(hb.w_w)) < QUIET_RATE and float(np.linalg.norm(hb.dw_w)) < 0.3:
      self.rest.append((hb.a_b, hb.a_w))
      self.rest_t = t
    if self.v > MOVING_SPEED and self.connected:
      self.heading_block.add(hb)
    lever = self._lever()
    fit = self.heading_block.fit(self.r_vw, lever, self.gravity.vectors())
    if self.decider.side is None:                         # DP4: decide on a block that stays open, referenced to rest when there was one
      if at_rest and self.dec_centre is None:
        self.dec_block = HeadingBlock()
      if self.v > MOVING_SPEED and self.connected:
        if not self.dec_block.bins:
          self.dec_centre = None
          if len(self.rest) >= 3 and t - self.rest_t < 2.0:
            self.dec_centre = (np.mean([r[0] for r in self.rest], 0), np.mean([r[1] for r in self.rest], 0))
        self.dec_block.add(hb)                               # [4.4 E4] no gate on the yaw rate (6.2)
      fd = self.dec_block.fit(self.r_vw, lever, self.gravity.vectors(), centre=self.dec_centre)
      if fd is not None:
        self.last_fit = fd
        self.tilt_deg = fd.tilt_deg
        self.decider.update(fd)
      if fit is None:
        return
    else:
      self.last_fit = fit
      if fit is None:
        return
      self.tilt_deg = fit.tilt_deg
    if fit.excitation >= A2_CLOSE:
      self.heading_block = HeadingBlock()
      ev = self.decider.on_block(fit.psi, self.psi_a1, fit.sigma)
      if ev == "flip":
        self._flip(fit.psi)
        return
      if ev == "dead":
        self.not_mounted = True
      elif ev is None and fit.sigma < sd.SIGMA_MAX:
        self.not_mounted = False
      self.a2_recent.append(fit.r_wb)                  # [4.2] every CLOSED block, whether or not the fusion's ring accepts it
      self._block_result(self.fusion.add_a2(fit.r_wb, self.r_vw), "a2", t)

  def _flip(self, psi):
    """both A1 and A2 put the heading in the other sector over a full block: everything for this pod resets, the side is re-decided"""
    self.flipped += 1
    mevents = self.fusion.mount_events
    keep_comma = self.comma_ready
    self._full_reset()
    self.comma_ready = keep_comma
    self.fusion.mount_events = mevents              # a side flip is not a moved event: mountEvents counts M1-M3 only
    self.decider.candidate, self.decider.streak, self.decider.side = sd.sector(psi), 2, sd.sector(psi)
    self.recal = True
    self._count("sideFlips")

  def _block_result(self, res, kind, t=0.0):
    """what the fusion said about a block.  Disagreement between a source and its ring never raises an event: it only inflates a sigma
    (fusion.estimate) and is counted here"""
    self.est_dirty = True
    if res in ("outlier", "disagree", "recentre"):
      self._count(kind + res.capitalize())

  def _moved(self, t, kind):
    """A "moved" event: exactly the physical triggers of design 7.3 - M1 (a counted link-up with a gravity change above 1.5 deg 'M1tilt',
    another side 'M1side' or another factory record 'M1factory'), M2 (tilt > 3.0 deg held 2 s), M3 (handling at standstill).  Everything
    else never gets here.  What was learned is dropped (the tracker is re-created, 8.3); `mount_changed` is set here and nowhere else and
    clears when the status is calibrated again."""
    self.moved_log.append((float(t), kind))
    mevents = self.fusion.mount_events + 1
    self._relearn(False)                                # a side that changes after a handling is not a second event
    self.fusion.mount_events = mevents
    self.tilt.ref = None                                # re-referenced from the fresh estimate
    self.mount_changed, self.recal = True, True
    self.link_pending = False
    self._event_flag = True
    self.est_dirty = True

  # ------------------------------------------------------------------ A3
  def _tilt_step(self, t):
    if self.tilt.ref is None:
      est = self._estimate()
      if est.r_wb is not None and est.source != "prelim":
        self.tilt.set_reference(est.r_wb)
      return
    q = self.tilt.change()
    if q is None:
      return
    ang = math.degrees(rot.angle(q))
    if self.link_pending:                              # M1 (design 7.3, 4.2): the gravity change at REST after a counted link-up, above 1.5 deg
      if self.rest_bins >= TiltTracker.WINDOW:         # the window was taken with the car at rest (noise 0.1 deg; driving reads up to 1.78 deg with no change)
        self.link_pending = False
        self.m1_reading_deg = float(ang)
        if ang > LINK_TILT_MOVED_DEG:
          self.tilt_log_max = max(self.tilt_log_max, ang)
          self._moved(t, "M1tilt")
        else:
          self.tilt.ref = None
      elif self.fusion.a1.count >= NEED["a1"]:         # the car did not stand before A1 was fresh: M1 is skipped for this link-up, no event
        self.link_pending = False
        self.tilt.ref = None
        self._count("m1Skipped")
      return
    self.tilt_log_max = max(self.tilt_log_max, ang)         # published as tiltMaxDeg: must stay under 1.8 deg on every real drive
    if ang > TILT_MOVED_DEG:                            # M2 needs it held 2 s
      if self.tilt_big_since is None:
        self.tilt_big_since = t
    else:
      self.tilt_big_since = None
    thresh = 0.05 if self.apply_tilt_now else TILT_APPLY_DEG
    if ang <= thresh:
      self.tilt_since, self.tilt_max, self.comma_moved = None, 0.0, False
      if self.fusion.pending_tilt:
        self.fusion.pending_tilt = 0.0
        self.est_dirty = True
      return
    if self.tilt_since is None:
      self.tilt_since, self.tilt_max = t, 0.0
    self.tilt_max = max(self.tilt_max, ang)
    if not self.apply_tilt_now:                          # DP4 F4: seen, not yet applied: sigma carries it now
      qn = self.tilt.change_newest()                      # [4.2] p = max(2 s window mean, the change of the NEWEST 0.5 s bin)
      p = max(ang, math.degrees(rot.angle(qn)) if qn is not None else 0.0) * D
      if self.fusion.pending_tilt != p:
        self.fusion.pending_tilt = p
        self.est_dirty = True
    if t - self.tilt_since < (0.0 if self.apply_tilt_now else TILT_HOLD_S):
      return
    if ang > TILT_MOVED_DEG and t - self.tilt_big_since < TILT_HOLD_S:
      return                                           # above 3.0 deg: wait until it has been held 2 s (M2) before anything is applied
    v = (self.r_vw @ rot.to_rotvec(q))[:2]
    if self.peer_tilt is not None and math.degrees(float(np.linalg.norm(v))) > TILT_APPLY_DEG \
       and float(np.linalg.norm(np.degrees(v) - np.asarray(self.peer_tilt, float))) < PEER_SAME_DEG:
      self.comma_moved = True                        # both pods moved the same way against the comma: the comma moved; hold
      return
    self.comma_moved = False
    est = self._estimate()
    self._turn_lane_references(q)
    r0 = self.fusion._r_wb0()[0]
    if r0 is not None:                                   # [4.2] G's vectors are in B: they turn with the pod, as the rings do
      self.gravity_roll.rotate(r0.T @ q.T @ r0)
    self.fusion.apply_tilt(q)
    self._count("tiltApplied")
    self.fusion.pending_tilt = 0.0
    self.est_dirty = True
    self.apply_tilt_now, self.tilt_since = False, None
    big = self.tilt_big_since is not None and t - self.tilt_big_since >= TILT_HOLD_S
    if big:                                             # M2
      self.tilt_big_since = None
      self._moved(t, "M2")
    est = self._estimate()
    if est.r_wb is not None and self.tilt.ref is not None:
      self.tilt.rebase(est.r_wb)

  @property
  def tilt_change_deg(self):
    """the pod's present tilt change against the comma as a V-frame (x, y) vector in deg, for the other pod's `set_peer`"""
    q = self.tilt.change() if self.tilt.ref is not None else None
    return None if q is None else tuple(np.degrees((self.r_vw @ rot.to_rotvec(q))[:2]))

  # ================================================================== lane frames
  def feed_pod_lanes(self, t, physical, lines, declared_role=None):
    """one frame of the lane model of PHYSICAL camera `physical` (the sensor / stream index of the link): `lines` = [LaneLine] (sensor
    pixels).  The library's role of the camera is derived from its own side decision; `declared_role` (what the pod wrote into the
    message) is a claim that is only checked (design 8.1 item 3): `roleMismatch` after 100 frames in a row that disagree."""
    if not _finite(t) or physical not in (0, 1) or not isinstance(lines, (list, tuple)) \
       or (declared_role is not None and declared_role not in (frames.ROLE_FORWARD, frames.ROLE_REAR)):
      self._count("garbage")
      return
    if not self._accept(t):
      return
    side = self.decider.side
    if side is None or not self.connected:
      self._count("noSide")
      return
    slot = physical ^ self.flip
    role = frames.role_of_physical(side, slot)
    lens = self._lens(slot)                                  # the side, hence the role of a lens, is known only here
    acc = self.acc[role]
    acc.lens = self.coarse[role].lens = lens
    self._check_declared_role(side, role, declared_role)
    if lines:
      self.lines_seen_t = t
      self.lines_seen_since_link = True
    cl = self._comma_at(t)
    have_comma = cl is not None and LANE_BLOCKS_USE_COMMA
    chi = cl[5] if have_comma else 0.0
    blinker_clear = 0.0 if t - self.blinker_t < 0 else t - self.blinker_t
    why = ld.gate_reason(self.v, self.yaw_rate, self.pitch_rate_2s, blinker_clear, chi)
    if why == "heading" and not have_comma:
      why = None
    if why is None and not self.gear_forward:
      why = "gear"
    if why is None and not self._steady(t, LANE_MAX_DV):           # not in the design's gate list: the car squats ~0.5 deg per m/s^2
      why = "accel"
    acc.sub_frames = ld.SUB_FRAMES * (1 if have_comma else 2)          # no comma lane lines: doubled sub-blocks (design 6.4 / 3.3)
    est = self._estimate()
    pos = self._position()[0]
    r_bc = self._r_bc(slot)
    r_vb = est.r_vb if est.r_vb is not None else self.r_vw @ rot.project(self.r_vw.T @ frames.vehicle_from_body_nominal(side))
    r_vc = r_vb @ r_bc                                   # only the side check's near-line offset uses an attitude; B never does
    if why is not None:
      acc.reject(why)
      self.lane_why = (t, why)
      self._coarse_frame(t, side, role, slot, lines, chi, have_comma, est)
    else:
      res, events = self.lanes.add_frame(role, lines, chi)
      if res is not None:
        self.lane_why = (t, res)
      for ev in events:
        self._on_lane_block(t, side, ev, est)
      if acc.step_candidate and self.fusion.knock > 0:
        # T2 keeps rejecting a direction the camera does not have any more, and the fusion has other evidence that the pod itself turned
        # (a tilt was applied and its yaw inflation is still open): what T2 rejects is the new normal.  A taper alone never gets here.
        acc.accept_step()
        self._count("laneStep")
    # side check, form 1: the camera the DECIDED side makes the forward one, every frame, whatever the pod calls it
    if role == frames.ROLE_FORWARD:
      self._side_check_frame(t, side, lines, r_vc, pos, cl, lens)

  def _r_bc(self, slot):
    """body from camera of body slot 0 / 1: the pod's measured angle, else the drawing's.  The one place the calibrator takes it from."""
    return frames.body_from_camera(slot) if self.body_from_cameras is None else self.body_from_cameras[slot]

  def _block_direction_deg(self, d_cam, slot, est):
    """angle in deg between a lane block's direction (camera frame; its sign is unknown) and the car's x axis, with the CURRENT rotation;
    None while the rotation is not A1's"""
    if est.source != "a1" or est.r_vb is None:
      return None
    mv = (est.r_vb @ self._r_bc(slot)) @ d_cam
    return math.degrees(math.acos(max(-1.0, min(1.0, abs(float(mv[0]))))))

  def _coarse_frame(self, t, side, role, slot, lines, chi, have_comma, est):
    """[4.2] the COARSE lane block of 6.4 (b): frames the fine gates refuse (stop-and-go: under 6.7 m/s) but a stop-and-go drive still delivers,
    5 accepted sub-blocks of EITHER camera; only while no block exists since this link-up; its direction must lie within 12 deg of the
    expected one.  It feeds nothing but (b): never the fusion"""
    if self.fresh_blocks > 0 or est.source != "a1" or not self.gear_forward or self.v <= COARSE_MIN_SPEED \
       or abs(self.yaw_rate) / self.v >= COARSE_CURV or (have_comma and abs(chi) >= COARSE_CHI_DEG * D):
      return
    cc = self.coarse[role]
    cc.sub_frames = self.acc[role].sub_frames
    cc.add_frame(lines, chi)
    if len(cc.pending) < COARSE_SUBS:
      return
    out = cc.close_pending()
    if out is None:
      return
    ang = self._block_direction_deg(out[0], slot, est)
    if ang is None:
      return
    if ang <= VISION_AGREE_DEG:
      self.fresh_blocks += 1
      self.vision_block_bad = False
      self._count("coarseBlock")
    else:
      self.vision_block_bad = True
      self._count("coarseDisagree")

  def _turn_lane_references(self, q_w):
    """an applied tilt change turns the road direction seen by each camera (T2's reference, design 3.3)"""
    r0, side = self.fusion._r_wb0()[0], self.decider.side
    if r0 is None or side is None:
      return
    m_b = r0.T @ q_w.T @ r0
    for role, cam in self.acc.items():
      r_bc = self._r_bc(frames.physical_of_role(side, role))
      cam.rotate_reference(r_bc.T @ m_b @ r_bc)

  def _on_lane_block(self, t, side, ev, est):
    """a pair block (both cameras) or a single block: T3 on the pair, then the pod direction goes to the fusion"""
    if ev[0] == "single":
      self.fresh_blocks += 1                              # checks only (6.4 b, 7.3); no estimate from one camera
      ang = self._block_direction_deg(ev[2], frames.physical_of_role(side, ev[1]), est)
      if ang is not None:
        self.vision_block_bad = ang > VISION_AGREE_DEG    # [4.2] the 12 deg test is applied to EVERY block that counts for (b)
      self.fusion.add_single()
      return
    _, d_f, d_r, chi = ev
    d_fb = self._r_bc(frames.physical_of_role(side, frames.ROLE_FORWARD)) @ d_f
    d_rb = self._r_bc(frames.physical_of_role(side, frames.ROLE_REAR)) @ d_r
    up = est.r_vb.T @ np.array([0.0, 0.0, 1.0]) if est.r_vb is not None else frames.vehicle_from_body_nominal(side).T @ np.array([0.0, 0.0, 1.0])
    m, d_az, d_el = ld.pair_direction(d_fb, d_rb, up)
    self.pair_deltas.append((d_az, d_el))
    if not ld.pair_ok(d_az, d_el):
      self._count("pairRejected")
      self.lane_why = (t, "pairRejected")
      return
    self.fresh_blocks += 1
    angs = [self._block_direction_deg(d_f, frames.physical_of_role(side, frames.ROLE_FORWARD), est),
            self._block_direction_deg(d_r, frames.physical_of_role(side, frames.ROLE_REAR), est)]
    if all(a is not None for a in angs):
      self.vision_block_bad = max(angs) > VISION_AGREE_DEG
    self._block_result(self.fusion.add_pair(m, chi, self.r_vw), "b")

  def _check_declared_role(self, side, role, declared):
    """design 8.1 item 3: the declared role is a claim.  Counted only while the pod's applied side equals the decided side (during the
    hand-over only the physical index matters)"""
    if declared is None or not self.applied_known or self.applied_side != side:
      self.rm_bad = 0
      return
    if declared != role:
      self.rm_bad += 1
      self.rm_good = 0
      if self.rm_bad >= ROLE_MISMATCH_FRAMES:
        self.role_mismatch = True
    else:
      self.rm_bad = 0
      self.rm_good += 1
      if self.rm_good >= ROLE_OK_FRAMES:
        self.role_mismatch = False

  def _side_check_frame(self, t, side, lines, r_vc, pos, cl, lens):
    """`cl`: the comma's lane lines of the same moment (`_comma_at`) or None"""
    pod = comma = None
    if cl is not None and self.gear_forward and self.v > CHECK_MIN_SPEED and t - self.blinker_t > 1.0:
      sign = 1.0 if side == frames.LEFT else -1.0
      y_c, p_c = (cl[1], cl[2]) if side == frames.LEFT else (cl[3], cl[4])
      if p_c >= 0.5 and abs(y_c) <= ld.NEAR_LINE_MAX_SIDE_M:
        pod = ld.near_line_offset(lens, lines, r_vc, sign * abs(pos[1]), pos[2])
        comma = y_c
        if pod is not None and (pod * sign < 0.2):          # the nearest line must be on the pod's own side
          pod = None
    before = self.check.contradictions
    self.check.feed(t, pod, comma if pod is not None else None)
    if self.check.contradictions > before:
      self._count("laneContradiction")
      self._lane_new += 1

  @property
  def lane_disagrees(self):
    """the lane check says the other side at present (whether or not that invalidates the pod)"""
    return self.check.against

  def take_lane_contradictions(self):
    """-> how many lane contradictions began since the last call (for the caller's log)"""
    n, self._lane_new = self._lane_new, 0
    return n

  # ================================================================== outputs
  def _position(self):
    """-> ((x, y, z), (sx, sy, sz), Source): the pod's position in V in use (y of the left pod positive; the right pod mirrored when its side is known)"""
    c = self.car
    s = -1.0 if self.decider.side == frames.RIGHT else 1.0
    if self.override is not None:
      h, hs, x, y, xys = self.override
      return (x, s * abs(y), h), (xys, xys, hs), Source.override
    return (c.x_m, s * c.y_half_m, c.height_m), (c.x_std_m, c.y_std_m, c.height_std_m), Source.prior

  def _estimate(self):
    if self.est is None or self.est_dirty:
      self.est = self.fusion.estimate(self.r_vw, self.last_fit.r_wb if self.last_fit is not None else None, self.gravity_roll.vector())
      self.est_dirty = False
      if self.fusion.a1.count >= NEED["a1"]:
        self.psi_a1 = rot.to_euler(self.r_vw @ rot.chordal_mean(self.fusion.a1.items))[2]
    return self.est

  def _published_side(self):
    pref = self.preference if self.preference in frames.SIDES else None
    if pref is not None:
      return pref, SideSource.manual
    if self.decider.side is not None:
      return self.decider.side, SideSource.detected
    return None, SideSource.none

  def _advance_clock(self, t):
    """only `step` moves the clock.  A step slightly behind is ignored (the clock stays); one more than 5 s behind re-anchors every
    timer and the range limiter at the new time without letting anything rise.  -> the time to use"""
    if not _finite(t):
      self._count("garbage")
      return self.clock if self.clock is not None else 0.0
    if self.clock is None or t >= self.clock:
      self.clock = t
    elif self.clock - t <= CLOCK_BACK_S:
      self._count("timeBackwards")
      return self.clock
    else:
      self._count("clockReanchor")
      self.clock = t
      self._reanchor(t)
    return self.clock

  def _reanchor(self, t):
    for lim in self.limiter.values():
      lim.reanchor(t)
    for s in self.steer.values():
      s.pending_since = None
      s.last_sent = None if s.last_sent is None else t
    self.al.reset_clock()
    self.v_hist.clear()
    self.blinker_t = -1e9
    self.comma_lanes.clear()
    self.lane_why, self.lines_seen_t = (-1e9, ""), -1e9
    self.last_pod_imu_t = None
    self.tilt_since = None
    self.tilt.win = []
    self.hbinner = HeadingBinner()
    self.side_pub_t = None

  def step(self, t):
    """-> msg.Pod"""
    t = self._advance_clock(t)
    self._drain(t)
    if self.prev_side is not None and self.decider.side is not None:         # the side was decided again after a link-up / a handling
      was, self.prev_side = self.prev_side, None
      if was != self.decider.side:
        if self.prev_side_event:
          self._moved(t, "M1side")                    # M1: another side
        else:
          self.fusion.reset()                         # already a moved event (M2 / M3): what was learned on the other side is void
          self.tilt.ref = None
          self._count("sideChangedAfterHandling")
    self.est_dirty = True
    est = self._estimate()
    detected = self.decider.side
    side, side_source = self._published_side()
    counts = self.fusion.counts()
    reasons = set()

    # ---- side, confirmation, conflicts
    bad = sd.mount_reason(self.last_fit.tilt_deg) if self.last_fit is not None and self.last_fit.grav_ok else None   # DP4
    if self.not_mounted and bad is None:
      bad = Reason.notMounted
    invalid = set()
    if bad == Reason.upsideDown:
      invalid.add(Reason.upsideDown)
    lane_blocks = self.check.contradicted_any and (LANE_CONTRADICTION_INVALIDATES or not self.lever.passed)
    contradicted = lane_blocks or self.lever.contradicted
    if contradicted:
      invalid.add(Reason.sideContradicted)
    c = sd.conflict_reason(detected, self.peer_side, self.preference)
    if c is not None:
      invalid.add(c)
    if est.vision_disagrees or self.vision_block_bad:
      invalid.add(Reason.visionDisagrees)
    if detected != self.side_pub:                                    # the published side changed: when the pod must have it applied
      self.side_pub, self.side_pub_t = detected, t
    not_applied = bool(self.applied_known and detected is not None and self.applied_side != detected and self.side_pub_t is not None
                       and t - self.side_pub_t > APPLIED_WAIT_S)       # told, but not applied 10 s later
    if self.role_mismatch or not_applied:
      invalid.add(Reason.roleMismatch)
    # [4.2] 6.4 (a) is judged on the MEDOID of the last 5 closed A2 blocks (the ring's first block is accepted unseen and defines its centre)
    a_agree = self.psi_a1 is not None and len(self.a2_recent) >= 1 and abs(wrap(self.psi_a1 - self._a2_medoid())) <= HEADING_AGREE_DEG * D
    a_agree = a_agree or self.a_held                      # [4.4 E3] (a) is a gross check of the gyro chain against the accelerometer chain: judged until `calibrated`, then held
    self.a_agree = a_agree
    self.side_confirmed = sd.confirmation(detected, a_agree, self.check.confirmed, self.lever.passed, self.fresh_blocks, self.lines_seen_since_link,
                                          est.vision_disagrees or self.vision_block_bad, contradicted, bad) and not invalid
    if self.not_mounted or bad == Reason.notMounted:
      reasons.add(Reason.notMounted)
    reasons |= invalid

    # ---- mount bands, window steering, trusted range per camera
    pos, pos_std, pos_src = self._position()
    cams, bands, wanted_reasons = [], [], set()
    mount_event = self._event_flag
    self._event_flag = False
    self.window_clip = 0
    # a preliminary estimate (no A1 rotation yet, or one block of it: sigma 5 deg) is judged by its roll alone, else a lean well inside the
    # limit reads "rolled" at every start; the range is 0 in that phase
    measured = est.source == "a1" and counts["a1"] >= NEED["a1"]
    roll_sigma = math.degrees(float(est.bare_sigma[0])) if measured else 0.0
    for role in (frames.ROLE_FORWARD, frames.ROLE_REAR):
      slot = frames.physical_of_role(side, role) if side else role
      r_bc = self._r_bc(slot)
      band, dx, dy, ddy, rng = MOUNT_FULL, 0, 0, 0, 0.0
      if est.r_vb is not None and side is not None:
        r_vc = est.r_vb @ r_bc
        r_design = frames.nominal_vehicle_from_camera(side, slot)
        band, br = self.bands[role].update(mount.attitude_error_deg(r_vc, r_design), side, roll_sigma)
        wanted_reasons.update(br)
        wx, wy, wd, limited = mount.wanted_window(self._lens(slot), r_vc, r_design, role)
        self.window_clip |= int(limited)
        if limited & mount.LANE_CLIPPED and band == MOUNT_FULL:     # a clipped detector window alone lowers nothing: counted only
          band = MOUNT_REDUCED
        dx, dy, ddy = self.steer[role].update(t, (wx, wy, wd), mount_event)
      bands.append(band)
      cams.append([role, slot, band, dx, dy, ddy])
    reasons |= wanted_reasons

    # ---- requirements, progress, waiting
    f1, f2 = self.check.progress(), self.lever.progress                        # the better of form 1 (samples) and form 2 (sigmas)
    sc_have, sc_need = f1 if f1[0] / f1[1] >= f2[0] / f2[1] else f2
    rot_have = counts["a1"]
    exc = self.last_fit.excitation if self.last_fit is not None and math.isfinite(self.last_fit.excitation) else 0.0
    sd_have = SIDE_DECISION_NEED if detected is not None else int(max(0.0, min(exc, SIDE_DECISION_NEED - 1)))
    # status rows (design 7.2): `calibrated` <=> all met (with the side confirmed and no invalid reason) <=> progress 100
    # [4.2] every condition of `sideConfirmed` is a row: (a) is `headingEvents`, (b) is `laneBlock` (6.4 b: counted in accepted sub-blocks toward
    # the first block, fine or coarse, at most 4 until a block agrees; waived as in 6.4), (c) is `sideCheck`
    waived = self.lever.passed and not self.lines_seen_since_link
    if self.fresh_blocks >= 1 or waived:
      lb_have = ld.PAIR_SUBS
    else:
      fine = min(len(self.acc[0].pending), len(self.acc[1].pending))
      coarse = max(len(self.coarse[0].pending), len(self.coarse[1].pending))
      lb_have = min(ld.PAIR_SUBS - 1, max(fine, coarse))
    reqs = [Requirement(Req.sideDecision, sd_have, SIDE_DECISION_NEED), Requirement(Req.headingEvents, int(self.a_agree), 1),
            Requirement(Req.rotation, rot_have, NEED["a1"]), Requirement(Req.sideCheck, sc_have, sc_need),
            Requirement(Req.commaReady, int(self.comma_ready), 1), Requirement(Req.laneBlock, lb_have, ld.PAIR_SUBS)]
    waiting = [r.kind for r in reqs if r.have < r.need]
    core_ok = not waiting
    # refinement rows: how far from the best accuracy and range (a "moved" event clears lane pairs: refinement falls, progress does not)
    refs = [Requirement(Req.lanePairs, counts["pairs"], NEED["b"], 1),
            Requirement(Req.laneFront, len(self.acc[frames.ROLE_FORWARD].pending), ld.PAIR_SUBS, 1),
            Requirement(Req.laneRear, len(self.acc[frames.ROLE_REAR].pending), ld.PAIR_SUBS, 1),
            Requirement(Req.gravityRoll, self.gravity_roll.count, GravityRoll.NEED, 1),
            Requirement(Req.rotation, counts["a1"], REFINE_A1_NEED, 1)]
    refinement = int(min(min(r.have, r.need) / r.need for r in refs) * 100)
    reqs = reqs + refs
    reasons |= self._waiting_reasons(t, waiting + [r.kind for r in refs if r.kind == Req.lanePairs and r.have < r.need])
    if self.factory_source is None:
      reasons.add(Reason.noFactoryRecord)
    if self.redo_pending:
      reasons.add(Reason.redoRequested)
    if self.height_suspect:
      reasons.add(Reason.heightSuspect)
    imu_dead = self.last_pod_imu_t is None or t - self.last_pod_imu_t > IMU_DEAD_S
    if imu_dead and self.connected and self.last_pod_imu_t is not None:
      reasons.add(Reason.imuDead)
    if not self.synced:
      reasons.add(Reason.unsynced)
    if self.comma_moved:
      reasons.add(Reason.commaNotCalibrated)
    if self.mount_changed:                          # set by M1-M3 only; cleared when the status is calibrated again
      reasons.add(Reason.mountChanged)
    if est.sources_disagree:
      reasons.add(Reason.sourcesDisagree)

    # ---- status
    if invalid or MOUNT_INVALID in bands:
      status = Status.invalid
    elif not self.connected or self.not_mounted or (detected is None and counts["a1"] == 0 and counts["a2"] == 0 and est.r_wb is None and not self.recal):
      status = Status.uncalibrated                        # [4.6 G2] a re-plugged (or restored) pod with no evidence yet reads `recalibrating`: self.recal is set at the link-up
    elif self.side_confirmed and core_ok and est.source == "a1":
      status = Status.calibrated
      self.a_held = True
      self.recal = self.mount_changed = False
      self.redo_pending = False
    elif self.recal:
      status = Status.recalibrating
    else:
      status = Status.calibrating
    if status != self.status:
      self.status, self.status_since = status, t
    if status == Status.calibrated:                       # this evaluation is the one the 0.5 deg of the bands counts from
      for b in self.bands.values():
        b.settle()
    if status != Status.calibrating:
      reasons.discard(Reason.none)
    if status == Status.calibrated:                       # both clear exactly when the status is calibrated (this very message)
      reasons.discard(Reason.mountChanged)
      reasons.discard(Reason.redoRequested)
    # progress is the minimum over the status rows; 100 <=> calibrated, in every state (a full set of rows with the pod invalid is 99)
    progress = 100 if status == Status.calibrated else min(99, int(min(min(r.have, r.need) / r.need for r in reqs if r.group == 0) * 100))

    # ---- [4.5 F1] the published rotation: slewed while `calibrated` with no mount event, else the estimate itself
    r_est = est.r_vb
    mev_out = self.fusion.mount_events
    if r_est is None:
      self.r_pub = None
    elif status == Status.calibrated and self.prev_out == (Status.calibrated, mev_out) and self.r_pub is not None:
      delta = r_est @ self.r_pub.T                        # the residual, in V
      a = rot.angle(delta)
      if a <= SLEW_DEG * D:
        self.r_pub = r_est
      else:
        self.r_pub = rot.from_rotvec(rot.to_rotvec(delta) * (SLEW_DEG * D / a)) @ self.r_pub
    else:
      self.r_pub = r_est
    self.prev_out = (status, mev_out)
    resid = np.abs(rot.to_rotvec(r_est @ self.r_pub.T)) if r_est is not None else np.zeros(3)      # roll, pitch, yaw parts in V
    sigma_est = np.hypot(est.sigma, resid) if r_est is not None else est.sigma
    sigma_rss_est = np.hypot(est.sigma_rss, resid) if (r_est is not None and est.sigma_rss is not None) else est.sigma_rss
    sigma_rss_nr = est.sigma_rss if est.sigma_rss is not None else est.sigma      # the same without the residual (the unslewed library's value; harness only)

    # ---- trusted range: min(computed, ceiling) while calibrated and confirmed, else 0 (design 2.2)
    sig = dict(roll=float(sigma_est[0]), pitch=float(sigma_est[1]), yaw=float(sigma_est[2]), height=pos_std[2], x=pos_std[0], y=pos_std[1])
    sig_r = dict(sig, roll=float(sigma_rss_est[0]), pitch=float(sigma_rss_est[1]), yaw=float(sigma_rss_est[2])) if sigma_rss_est is not None else sig
    bias = dict(roll=float(est.bias[0]), pitch=float(est.bias[1]), yaw=float(est.bias[2])) if est.bias is not None else None
    base_range = budget.trusted_range(sig_r, bias) if (est.r_vb is not None and side is not None) else 0.0
    sig_nr = dict(sig, roll=float(est.sigma[0]), pitch=float(est.sigma[1]), yaw=float(est.sigma[2]))                # [4.6 G3] without the slew residual
    sig_nr = dict(sig_nr, roll=float(sigma_rss_nr[0]), pitch=float(sigma_rss_nr[1]), yaw=float(sigma_rss_nr[2]))
    base_range_nr = budget.trusted_range(sig_nr, bias) if (est.r_vb is not None and side is not None) else 0.0
    # the ceiling (a rise limiter) is judged against the sigma WITHOUT the transient of a tilt that is seen and not applied yet: the dip of the
    # published range between detection and application is allowed (design 7.3), a slow recovery after it is not
    sig_s = dict(sig, roll=float(est.sigma_settled_rss[0]), pitch=float(est.sigma_settled_rss[1]), yaw=float(est.sigma_settled_rss[2])) if est.sigma_settled_rss is not None else sig
    bias_s = dict(roll=float(est.bias_settled[0]), pitch=float(est.bias_settled[1]), yaw=float(est.bias_settled[2])) if est.bias_settled is not None else None
    ceil_range = budget.trusted_range(sig_s, bias_s) if (est.r_vb is not None and side is not None) else 0.0
    base_range, base_range_nr, ceil_range = (min(v, limits.TRUSTED_RANGE_CEILING_M) for v in (base_range, base_range_nr, ceil_range))
    has_attitude = est.source == "a1" and side is not None
    # no attitude evidence, or the side unknown (the nominal mount of the wrong side is 180 deg off): the honest sigma is "anything"
    sigma_pub = sigma_est if (est.r_vb is not None and side is not None) else np.full(3, math.pi)
    if detected != self.range_side:                      # a side change restarts the ceiling; the first decision only arms it
      if self.range_side is not None and detected is not None:
        for lim in self.limiter.values():
          lim.restart()
      self.range_side = detected
    out_cams = []
    self.range_noresid = {}                              # [4.6 G3] per camera role: the range this message would carry without the slew residual (not in the message)
    for role, slot, band, dx, dy, ddy in cams:
      comp, comp_c = base_range, ceil_range
      comp_nr = base_range_nr
      # a reduced band alone costs no range (the sigmas say how good the angles are).  Reduced AND a clipped crop window (lane or
      # detector) of either camera: the models may not see all of the target: capped.  So is a full band above CLIPPED_YAW_CAP_DEG.  Field coverage of the zone is judged where the zone is known (`calsnap.build`
      # withholds the whole side when it fails, whatever the range).
      if self.window_clip and (band == MOUNT_REDUCED or self.bands[role].wide_yaw):
        comp, comp_c, comp_nr = min(comp, mount.CLIPPED_RANGE_CAP_M), min(comp_c, mount.CLIPPED_RANGE_CAP_M), min(comp_nr, mount.CLIPPED_RANGE_CAP_M)
      if self.height_suspect:
        comp, comp_c, comp_nr = min(comp, SUSPECT_RANGE_CAP_M), min(comp_c, SUSPECT_RANGE_CAP_M), min(comp_nr, SUSPECT_RANGE_CAP_M)
      ceiling = self.limiter[role].update(t, comp_c if has_attitude else None, armed=detected is not None)
      open_ = (status == Status.calibrated and self.side_confirmed and self.connected and self.factory_source is not None
               and not imu_dead and self.synced and not self.comma_moved and band != MOUNT_INVALID)
      seen = open_ and self.w3_s < W3_STALE_S      # W3: no evidence for too long.  The ceiling is not touched: the range returns at once
      rng = min(ceiling, comp) if seen else 0.0
      self.range_noresid[role] = min(ceiling, comp_nr) if seen else 0.0
      r_vc = (self.r_pub @ self._r_bc(slot)) if self.r_pub is not None else np.eye(3)
      acc = self.acc[role]
      out_cams.append(Camera(role, slot ^ self.flip, tuple(float(x) for x in r_vc.ravel()), tuple(float(sigma_pub[i]) for i in range(3)), float(rng),
                             band, dx, dy, ddy, acc.used, acc.rejected))
    rpy = rot.to_euler(self.r_pub) if self.r_pub is not None else (0.0, 0.0, 0.0)
    if not reasons and status == Status.calibrating:
      reasons.add(Reason.none)
    return Pod(self.serial, self.slot, self.connected, status, progress, sorted(reasons), side or "unknown", side_source, self.side_confirmed,
               tuple(float(x) for x in rpy), tuple(float(x) for x in sigma_pub), tuple(float(x) for x in pos), tuple(float(x) for x in pos_std),
               pos_src, int(self.factory_crc), self.factory_source or "", out_cams, reqs, waiting, self.fusion.mount_events,
               int(round(self.status_since * 1e9)), refinement, float(self.tilt_log_max), float(self.handling_max_deg), int(self.stats.get("disturbances", 0)),
               float("nan") if self.m1_reading_deg is None else float(self.m1_reading_deg), len(self.turn_log), float(self.rest_turn_max),
               self._lane_mount(est, side, status), self.body_from_cameras is not None,
               self.angles_refused)

  def _a2_medoid(self):
    """the yaw (rad, in V) of the closed A2 block with the smallest summed distance to the others: an outlier first block cannot be the centre"""
    ys = [rot.to_euler(self.r_vw @ r)[2] for r in self.a2_recent]
    return min(ys, key=lambda y: sum(abs(wrap(y - z)) for z in ys))

  def _a2_yaw(self):
    ys = np.array([rot.to_euler(self.r_vw @ r)[2] for r in self.fusion.a2.items])
    return math.atan2(np.sin(ys).mean(), np.cos(ys).mean()) if len(ys) else 0.0

  def _waiting_reasons(self, t, waiting):
    out = set()
    for w in waiting:
      if w in WAITING_REASON:
        out.add(WAITING_REASON[w])
    lane_wait = {Req.lanePairs, Req.sideCheck, Req.laneBlock} & set(waiting)
    if lane_wait:
      recent = t - self.lane_why[0] <= LANE_WHY_S
      seen = t - self.lines_seen_t <= LANE_WHY_S               # frames WITH lane lines (an unmarked road sends frames without any)
      if not seen:
        out.add(Reason.needLaneLines)
      elif recent and self.lane_why[1] in GATE_REASONS | {"gear", "noSide"}:
        out.add(Reason.needStraightRoad)
      elif recent:
        out.add(Reason.needLaneLines)
      if Req.sideCheck in waiting and self.check.wants_wander:
        out.add(Reason.needLaneWander)
    return out

  # ================================================================== persistence
  def export(self):
    """-> store.PodRecord of what persists, or None until there is something worth storing"""
    est = self._estimate()
    if est.r_wb is None or est.source != "a1" or self.tilt.ref is None:
      return None
    r_ref, g_ref, _, e_ref = self.tilt.ref
    c = self.fusion.counts()
    return PodRecord(self.serial, int(self.factory_crc), tuple(float(x) for x in g_ref), tuple(float(x) for x in e_ref),
                     tuple(float(x) for x in est.r_wb.ravel()), tuple(float(x) for x in est.bare_sigma), c["a1"], c["a2"], self.basis)

  def restore(self, rec):
    """a stored record at start-up: voided (False) when the factory record it was learned with is not the one in use, or when it was
    learned under other assumptions about the pod (`basis`)"""
    if rec is None or rec.serial != self.serial or rec.factory_crc != self.factory_crc or rec.basis != self.basis:
      return False
    r = np.array(rec.r_wb).reshape(3, 3)
    self.tilt.load_reference(r, rec.g_ref_b, rec.e_ref)      # only the gravity reference is carried over: it is compared at the first link-up reading
    self.link_pending, self.recal = True, True
    self.est_dirty = True
    return True


def _finite(*xs):
  return all(isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x) for x in xs)


def _generic_car():
  from . import car as car_mod
  return car_mod.priors(car_mod.load(), "", 2.7)
