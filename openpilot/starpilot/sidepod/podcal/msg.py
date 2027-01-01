"""Plain-Python mirror of the `podCalibration` message (design 8.2), field by field, with the enum numbers of the schema.
The daemon copies these into the capnp message; nothing here imports cereal."""
from dataclasses import dataclass, field
from enum import IntEnum


class Status(IntEnum):
  uncalibrated = 0
  calibrating = 1
  calibrated = 2
  recalibrating = 3
  invalid = 4


class SideSource(IntEnum):
  none = 0
  detected = 1
  manual = 2


class Source(IntEnum):
  prior = 0
  override = 1


class Req(IntEnum):
  headingEvents = 0
  rotation = 1
  laneFront = 2
  laneRear = 3
  sideCheck = 4
  commaReady = 5
  lanePairs = 6
  sideDecision = 7
  gravityRoll = 8
  laneBlock = 9                      # [4.2] design 6.4 (b): one lane block since this link-up (a status row; was hidden)


class Reason(IntEnum):
  none = 0
  needAcceleration = 1
  needTurns = 2
  needStraightRoad = 3
  needLaneLines = 4
  needLaneWander = 5
  commaNotCalibrated = 6
  noFactoryRecord = 7
  mountChanged = 8
  notMounted = 9
  upsideDown = 10
  tiltedUp = 11
  tiltedDown = 12
  rolled = 13
  turnedForward = 14
  turnedRearward = 15
  sideConflict = 16
  sideMismatch = 17
  sideContradicted = 18
  visionDisagrees = 19
  heightSuspect = 20
  imuDead = 21
  unsynced = 22
  redoRequested = 23
  roleMismatch = 24
  sourcesDisagree = 25


class OutlineState(IntEnum):
  off = 0
  learning = 1
  learned = 2
  rejected = 3
  gaveUp = 4


class LaneMount(IntEnum):
  notJudged = 0
  inRange = 1
  outside = 2


MOUNT_FULL, MOUNT_REDUCED, MOUNT_INVALID = 0, 1, 2


@dataclass
class Requirement:
  kind: Req
  have: int
  need: int
  group: int = 0                     # 0 status rows (progress), 1 refinement rows (refinement)


@dataclass
class Camera:
  role: int                          # 0 forward, 1 rear
  physical: int
  vehicleFromCamera: tuple           # 9 numbers, row-major
  rpyStd: tuple                      # rad
  trustedRangeM: float
  mountBand: int                     # 0 full, 1 reduced, 2 invalid
  laneWindowDx: int                  # sensor px, wanted
  laneWindowDy: int
  detWindowDy: int
  framesUsed: int
  framesRejected: int
  outlineState: OutlineState = OutlineState.off
  outlineProgress: int = 0           # 0-100; 100 only when learned
  outlineId: int = 0                 # checksum of the accepted outline; 0 = use none
  # WHAT AN ID MEANS: this line was learned from pictures for this pod, seat and camera; it passes the checks for the angles and errors in the
  # same message; the learner is alive in this boot, and a picture has loaded since it started and within the last 10 minutes of asking.
  # USE IT ONLY to cut lane / road-edge points through `LineCut`, after validating with the consumer's own camera model and comparing the id.
  # IT DOES NOT MEAN that our whole body is inside the line, NOR that a detection outside the line is not our own car.


@dataclass
class Pod:
  serial: str
  slot: int
  connected: bool
  status: Status
  progress: int                      # min have / need over the requirements, percent
  reasons: list                      # Reason
  side: str                          # "left" / "right" / "unknown"
  sideSource: SideSource
  sideConfirmed: bool
  rpy: tuple                         # pod body -> vehicle, rad: roll, pitch, yaw
  rpyStd: tuple
  position: tuple                    # x, y, z (height) in use, m, vehicle frame
  positionStd: tuple
  positionSource: Source
  factoryCrc: int
  factorySource: str
  cameras: list                      # Camera
  requirements: list                 # Requirement
  waitingFor: list                   # Req
  mountEvents: int                   # "moved" events (M1-M3) only
  sinceNs: int                       # input-clock time at which the current status began, ns
  refinement: int = 0                # min have / need over the refinement rows, percent: how far from the best accuracy and range
  tiltMaxDeg: float = 0.0            # largest A3 tilt change seen this drive (must stay under 2.0 deg)
  handlingMaxDeg: float = 0.0        # [4.2] largest 2 s integral of the pod against the comma (M3 fires at 5.0; no handling: under 2.5)
  disturbances: int = 0              # [4.2] S1 openings: never events
  m1ReadingDeg: float = float("nan")  # [4.3] gravity change read at the last counted link-up (NaN: none / skipped)
  turnsApplied: int = 0              # [4.3] turns applied by S2 or the direction step (never events)
  restTurnMax: float = 0.0           # [4.3] largest S2 reading this drive divided by its threshold (no turn: under 0.7)
  laneMount: LaneMount = LaneMount.notJudged     # judged whenever calibrated, else notJudged (`lane_range.py`)
  cameraAnglesMeasured: bool = False             # the measured camera angles of the pod's file are in use
  cameraAnglesRefused: bool = False              # the file holds measured camera angles that are not used; never both


@dataclass
class PodCalibration:
  version: int = 2
  resetGeneration: str = ""
  commaCalibrated: bool = False
  pods: list = field(default_factory=list)
