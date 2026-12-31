"""Calibration snapshots for podtrackd (docs/POD_TRACKER_HANDOVER.md 4.2, 4.3, 5.4): pure functions, no state, no core calls.

A snapshot says, per camera name (`l0 l1 r0 r1`), the calibration the tracker core SHOULD hold: lens model and image size from the pod's
file (the factory lens record; the file path of `calibration.py`), mounting from the newest `podCalibration` message of that pod when
there is one (else from the file), the trusted range, and whether the camera may be fed at all.  The daemon applies the difference between
two snapshots to the one core (`set_camera` / `remove_camera`) between two steps.

Rules fixed here (every number is the design's):
  * a pod whose file carries a `podRecord` block (used or refused) is one `podcalibd` has to vouch for: until a `podCalibration` record of
    that pod has arrived its file's mounting is NOT usable (without the block the file is used as it is, with no range limit);
  * a pod is USABLE (fed to the core, counted by the zones, allowed to feed the lane-change hook) only when its status is `calibrated`, its
    side is confirmed, the side of the message is the side it is used on, and no camera of it has mountBand `invalid`;
  * an update of a camera in the core is REFINE (all kept, plane filter re-based) unless: it is new, the seat changed (serial, side, or the
    mount-event counter when both sides of the comparison have one), the lens or image size changed, the rotation turned by more than
    REFINE_MAX_DEG or the position moved by more than REFINE_MAX_M against the one applied; those are RESEAT.  A RESEAT that no mount event
    announced is counted as `calibJumpUnannounced` by the daemon;
  * a pod without a usable calibration is `uncalibrated`; so is one whose two camera fields do not cover the zone (uncovered ground
    larger than COVERAGE_MAX_UNCOVERED_M2: a car cannot hide in less);
  * the zone reach of a camera is the largest ground distance from it to the part of the zone it covers (forward-role camera: the part
    ahead of it, rear-role: behind it); `trustedRangeM` below the reach withholds `free` (never `occupied` from a track inside the range).
"""
import dataclasses
from dataclasses import dataclass
import math

import numpy as np

from openpilot.starpilot.sidepod.calibration import MIN_LATERAL_M, camera_name
from openpilot.starpilot.sidepod.track import CameraCalib

SIDES = ("left", "right")
REFINE_MAX_DEG = 1.0
REFINE_MAX_M = 0.05
COVERAGE_STEP_M = 0.25
COVERAGE_MAX_UNCOVERED_M2 = 1.0
SIDE_YAW_TOLERANCE_DEG = 30.0
STATUSES = ("uncalibrated", "calibrating", "calibrated", "recalibrating", "invalid")
MAX_RANGE_M = 1000.0


@dataclass(frozen=True)
class PodRec:
  """one pod of a `podCalibration` message, validated."""
  serial: str
  status: str
  side: str                  # 'left' / 'right' / 'unassigned'
  side_confirmed: bool
  mount_events: int
  position: tuple            # x, y, z (m, vehicle frame)
  cams: dict                 # wire camera -> (rotation, 9 numbers row-major, trusted range m, mount band)
  rx_ns: int                 # arrival of the message (boot clock)
  lane_ok: bool = True       # False: the pod's lane lines are not used (`laneMount`: outside its lane model's mounting range)


def parse_pod(p, now_ns, enum_name):
  """-> PodRec, or None when this pod's record is malformed (nothing is guessed, the previous record of the pod stays)."""
  try:
    serial, status, side = str(p.serial), enum_name(p.status), enum_name(p.side)
    if not 1 <= len(serial) <= 64 or status not in STATUSES or side not in ("unassigned", "left", "right"):
      return None
    pos = tuple(float(v) for v in p.position)
    if len(pos) != 3 or not all(math.isfinite(v) and abs(v) <= 20.0 for v in pos):
      return None
    cams = {}
    for c in p.cameras:
      phys = int(c.physical)
      R = np.array([float(v) for v in c.vehicleFromCamera], float)
      rng, band = float(c.trustedRangeM), int(c.mountBand)
      if phys not in (0, 1) or phys in cams or R.shape != (9,) or not np.all(np.isfinite(R)) or not math.isfinite(rng) or not 0.0 <= rng <= MAX_RANGE_M:
        return None
      M = R.reshape(3, 3)
      if float(np.abs(M.T @ M - np.eye(3)).max()) > 1e-3 or abs(float(np.linalg.det(M)) - 1.0) > 1e-3:
        return None
      cams[phys] = (tuple(R), rng, band)
    # `notJudged` (not calibrated, or a message older than the field) changes nothing; anything else that is not `inRange`, a value of a newer
    # writer too, reads as outside
    lane_ok = enum_name(p.laneMount) in ("notJudged", "inRange")
    return PodRec(serial, status, side, bool(p.sideConfirmed), int(p.mountEvents), pos, cams, int(now_ns), lane_ok)
  except Exception:
    return None


@dataclass(frozen=True, eq=False)
class CamSpec:
  name: str
  side: str
  cam: int
  calib: CameraCalib
  model: object              # the lens model (CameraModel of the file): kept across updates
  seat: tuple                # (serial, side, mount events or None): a change is a RESEAT
  lens: tuple                # (image size, lens numbers, virtual focal length): a change is a RESEAT
  trusted: float | None      # None: no limit
  usable: bool
  forward: bool              # forward-role camera (its optical axis points ahead)
  xy: tuple
  reach_m: float
  key: tuple                 # everything that makes two specs of a camera different (not `lane_ok`: that never touches a camera)
  lane_ok: bool = True       # False: podtrackd gives the tracker no lane information from this camera

  def same(self, other):
    return self.key == other.key


@dataclass(frozen=True, eq=False)
class CalSnap:
  seq: int
  cams: dict                 # name -> CamSpec
  side: dict                 # side -> reason a side is unknown by its calibration (None: fine); only sides that have a pod
  cov_fail: frozenset        # sides whose camera fields do not cover the zone
  msg_ns: int                # arrival time of the message / file read that produced it
  key: tuple = ()
  zone: object = None        # the ego car's ZoneConfig the reaches and the coverage were computed with (one zone for the whole snapshot)


def _lens_key(m):
  l = m.lens
  return (m.width, m.height, l.fx, l.fy, l.cx, l.cy, tuple(l.k), l.max_field_deg, m.hfov_deg, m.virtual_f)


def rotation_deg(Ra, Rb):
  c = (float(np.trace(Ra.T @ Rb)) - 1.0) / 2.0
  return math.degrees(math.acos(min(1.0, max(-1.0, c))))


def geometry_ok(side, R, pos):
  """the mounting of a camera belongs to `side`: lateral position on that side and yaw within SIDE_YAW_TOLERANCE_DEG of +-45 / +-135 deg
  (left positive).  Role-agnostic: the wire numbering of the right pod is the business of the pod calibration."""
  sign = 1.0 if side == "left" else -1.0
  if sign * pos[1] < MIN_LATERAL_M:
    return False
  M = np.asarray(R, float).reshape(3, 3) @ np.array([[0, -1.0, 0], [0, 0, -1.0], [1.0, 0, 0]])     # R R0^T = Rz Ry Rx (R0 = [[0,0,1],[-1,0,0],[0,-1,0]])
  yaw = math.degrees(math.atan2(M[1, 0], M[0, 0]))
  return any(abs((yaw - sign * w + 180.0) % 360.0 - 180.0) <= SIDE_YAW_TOLERANCE_DEG for w in (45.0, 135.0))


def _zone_rect(zone_cfg, side):
  x0, x1, (y0, y1) = zone_cfg.bsz(1 if side == "left" else -1)
  return x0, x1, min(y0, y1), max(y0, y1)


def _reach(rect, forward, xy):
  x0, x1, y0, y1 = rect
  lo, hi = (max(x0, xy[0]), x1) if forward else (x0, min(x1, xy[0]))
  if lo > hi:
    return 0.0
  return max(math.hypot(x - xy[0], y - xy[1]) for x in (lo, hi) for y in (y0, y1))


def _covers(spec, pts):
  """boolean per ground point: inside the lens field limit and the virtual image of the camera (the test of `CameraModel.to_virtual`)."""
  T = spec.calib.T_cam_to_vehicle
  pc = (pts - T[:, 3]) @ T[:, :3]                         # R^T (p - t), row-wise
  m = spec.model
  z = pc[:, 2]
  with np.errstate(divide="ignore", invalid="ignore"):
    th = np.arctan2(np.hypot(pc[:, 0], pc[:, 1]), z)
    u, v = m.virtual_f * pc[:, 0] / z + m.width / 2.0, m.virtual_f * pc[:, 1] / z + m.height / 2.0
    ok = (z > 1e-6) & (th <= math.radians(m.lens.max_field_deg)) & (u >= 0) & (u <= m.width - 1.0) & (v >= 0) & (v <= m.height - 1.0)
  return ok


def uncovered_m2(rect, specs):
  x0, x1, y0, y1 = rect
  xs = np.arange(x0, x1 + 1e-9, COVERAGE_STEP_M)
  ys = np.arange(y0, y1 + 1e-9, COVERAGE_STEP_M)
  pts = np.array([(x, y, 0.0) for x in xs for y in ys])
  seen = np.zeros(len(pts), bool)
  for s in specs:
    seen |= _covers(s, pts)
  return float((~seen).sum()) * COVERAGE_STEP_M ** 2


def build(prev, cals, pcal, zone_cfg, msg_ns):
  """-> the snapshot for `cals` (effective side -> (serial, PodCalibration of the file)) and `pcal` (serial -> PodRec); `prev` itself when
  nothing differs (the sequence number counts real changes only)."""
  cams, side_state, cov_fail = {}, {}, set()
  for side, (serial, cal) in cals.items():
    if cal is None:
      continue
    rec = pcal.get(serial)
    rect = _zone_rect(zone_cfg, side)
    why = None
    specs = []
    # The wait for a live record covers RECORD files only (a `podRecord` block, used or refused): those are made for `podcalibd`, which
    # checks them against the pod. A file without the block is still used as it is with no live message, with no range limit, so its
    # side can read `free` although nothing has checked the mounting. Left so on purpose: offline replays and tools feed such files
    # without `podcalibd`; changing it is a separate decision.
    waits = getattr(cal, "pod_record", None) is not None or bool(getattr(cal, "pod_record_error", ""))
    for cam, model in cal.cameras.items():
      name = camera_name(side, cam)
      file_calib = None
      if rec is None:      # the file as it is: the model builds its own calibration (the replay tests give it another one)
        file_calib = model.calib(name)
        R, pos, seat = file_calib.T_cam_to_vehicle[:, :3], tuple(file_calib.T_cam_to_vehicle[:, 3]), (serial, side, None)
        trusted, usable = (0.0, False) if waits else (None, True)
      else:
        entry = rec.cams.get(cam)
        seat = (serial, side, rec.mount_events)
        pos = rec.position
        if entry is None:
          R, trusted, usable = model.rotation(), 0.0, False
        else:
          R, trusted = np.array(entry[0], float).reshape(3, 3), entry[1]
          usable = rec.status == "calibrated" and rec.side_confirmed and rec.side == side and entry[2] != 2
          if usable and not geometry_ok(side, R, pos):
            usable = False
      calib = file_calib if file_calib is not None else CameraCalib(
        name, model.virtual_K(), np.c_[R, np.array(pos, float)], model.width, model.height,
        trusted_range_m=trusted if (trusted is not None and trusted > 0.0) else None, group=0 if side == "left" else 1)
      calib.group = 0 if side == "left" else 1
      fwd = bool(R[0, 2] > 0.0)
      xy = (float(pos[0]), float(pos[1]))
      lens = _lens_key(model)
      key = (name, seat, lens, trusted, usable, calib.T_cam_to_vehicle.tobytes(), calib.K.tobytes())
      spec = CamSpec(name, side, cam, calib, model, seat, lens, trusted, usable, fwd, xy, _reach(rect, fwd, xy), key,
                     rec is None or rec.lane_ok)
      cams[name] = spec
      specs.append(spec)
      if not usable:
        why = "uncalibrated"
    if len(specs) >= 2 and uncovered_m2(rect, specs) > COVERAGE_MAX_UNCOVERED_M2:     # a pod declared with one camera keeps the old rule: the core decides what it covers
      cov_fail.add(side)
      why = "uncalibrated"
    side_state[side] = why
  zone = dataclasses.replace(zone_cfg)
  key = (tuple(s.key for s in cams.values()), tuple(sorted(side_state.items(), key=lambda kv: kv[0])), tuple(sorted(cov_fail)), dataclasses.astuple(zone),
         tuple(s.lane_ok for s in cams.values()))
  if prev is not None and prev.key == key:
    return prev
  return CalSnap((prev.seq if prev else 0) + 1, cams, side_state, frozenset(cov_fail), int(msg_ns), key, zone)


def classify(cur, new):
  """-> (mode, unannounced): 'add' (not in the core), 'refine' or 'reseat'; `unannounced`: a reseat only because of the size of the step."""
  if cur is None:
    return "add", False
  if cur.seat[:2] != new.seat[:2] or (cur.seat[2] is not None and new.seat[2] is not None and cur.seat[2] != new.seat[2]) or cur.lens != new.lens:
    return "reseat", False
  Tc, Tn = cur.calib.T_cam_to_vehicle, new.calib.T_cam_to_vehicle
  if rotation_deg(Tc[:, :3], Tn[:, :3]) > REFINE_MAX_DEG or float(np.linalg.norm(Tc[:, 3] - Tn[:, 3])) > REFINE_MAX_M:
    return "reseat", True
  return "refine", False
