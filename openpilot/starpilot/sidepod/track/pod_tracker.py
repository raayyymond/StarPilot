"""`PodTracker`: the research estimator behind one small interface.

    tracker = PodTracker(TrackerConfig(), [CameraCalib(...), ...])
    out = tracker.step(t, Measurements(frames=[CameraFrame(...), ...], comma_lanes=CommaLanes(...)), ego_samples)

One call = one tracker cycle (research: one "frame" of all cameras, `end_frame` once).  Inside, in the order of the
research loop (npu/bevtrack/lane_sys_run.py `run_one`, `--pod real --comma --c1`; sys_test2 / joint_run for the tracker
part).  One difference: coupling 1 (c1) is off by default here (LaneConfig.c1):

  per camera image, in time order:  online road plane of that camera (IMU prior + cars as scene observations, baseline_eval
      Seq.plane_update) -> single-detection measurements (measurement.measure) -> RectTracker.predict / update
  once per cycle:  RectTracker.end_frame (existence decay, deletion)
  lane + edge state: predict with the ego motion of the cycle, comma lane report, pod lane lines (image -> ground through the
      online plane -> candidates -> association), pod-visibility miss ageing, coupling 1 (lane direction -> rectangle heading, off by default)
  outputs: tracks, lane / edge boundaries at fixed stations, per-side zone state with probability and an explicit unknown.

Not carried over from the research (see README of the work package): lane -> road-plane coupling 2 and cars -> lane
coupling 3 (both off in the configuration of record, E39 / E46), the lidar-truth stand-ins, and any lens model other
than the pinhole `K` the research code uses.
"""
# ruff: noqa: C408  (dict(...) calls kept as in the research code)
import copy
import dataclasses
import math
from collections import defaultdict, deque
from dataclasses import replace

import numpy as np

from . import compensate as CP
from . import measurement as MM
from . import plane_state as PSE
from .ego import EgoTrack
from .geometry import rect_gap, rect_state
from .kalman import EgoMotion, bias_col
from .lanes import (EKEYS, E_NOM, KEYS, NOMINAL, DetFrame, LaneMapState, MapR, comma_consume, edge_meas, lane_heading_update, lane_meas,
                    lane_zone, project_lines)
from .measurement import CamGeom, plane_basis
from .nearedge import NearEdges
from .rect_tracker import RectTracker
from .tracker import CONFIRMED, TENTATIVE
from .types import (BIN_S, CLOCK_BOUND_S, CYCLE_REF_S, FRAME_AGE_MAX_S, GAP_RESET_S, SLOW_LAG_S, CameraCalib, CameraFrame, FrameResult, Health,
                    LaneBoundaryOut, Measurements, SideZoneOut, TrackerConfig, TrackerOutput, TrackOut)
from .views import CamView, make_fov_fn, make_vis_fn
from .zone import BOX_GUARD_CLASSES, BOX_GUARD_SCORE, BOX_GUARD_WINDOW_S, SideZone, boxes_block

MAX_CAMERAS = 8                    # PT_MAX_CAMERAS of the native core: set_camera refuses a ninth camera
REPLAY_MAX_EVENTS = 4              # a late frame whose replay would apply more than this many events again (frames and bin closes after it) is REFUSED ('replay_cost'):
# NOT APPROVED BY THE OWNER.  4 x 9.5 ms (the measured cost of one frame on the device's cycle path) <= 40 ms; a camera that keeps being refused goes stale.
RING_S = 0.25                      # replay: how far back the event log and its saved states reach (FRAME_AGE_MAX_S plus the queue wait, with margin)
RECT_GATE_M, RECT_GATE_REL = 4.0, 0.3    # publish-time gate P: the association pre-gate of record (RectTrackerConfig.pre_m / pre_rel), not tuned


class CameraSlotsFull(ValueError):
  """set_camera: no free camera slot (PT_ERR_FULL)."""


SIDES = {1: 'left', -1: 'right'}
KNOWN_VAR = 0.3 ** 2


def kp_box(kp, width=1280, height=720):
  """box of a detection from its keypoints (what the comma does with a DET record, the int8 detector having no box
  head): the keypoints' bounding box, extended upwards by 0.6 x its width, clipped to the image (bevtrack sys_test2 init,
  `kpbox`; bevtrack/i8_dense_dets.py)."""
  k = np.asarray(kp, float)
  x1, x2, y2 = float(k[:, 0].min()), float(k[:, 0].max()), float(k[:, 1].max())
  y1 = float(k[:, 1].min()) - 0.6 * (x2 - x1)
  return [max(0.0, x1), max(0.0, y1), min(width - 1.0, x2), min(height - 1.0, y2)]


class PodTracker:
  """cameras of any number of pods in one estimator (research: five cameras of one rig)."""

  def __init__(self, config=None, calib=()):
    self.cfg = config or TrackerConfig()
    self.cams = {c.name: c for c in calib}
    self.slots = {n: i for i, n in enumerate(self.cams)}     # camera name -> slot (stable while the camera exists)
    self.replay_max_events = REPLAY_MAX_EVENTS    # settable per tracker (tests, tools); not touched by reset()
    self.calib_seq = 0               # successful set_camera / remove_camera calls (health; kept by reset)
    self.reseat_retired = 0          # tracks retired by RESEAT / removal (health)
    self._out_ref = None             # reference time of the next output (set_out_ref), consumed by it
    self.reset()

  # ---------------------------------------------------------------- state
  def reset(self):
    """power-on / restart: forget every track, lane state and the road planes; the zone is `unknown` for warmup_s."""
    cfg = self.cfg
    L = cfg.lane
    self.tracker = RectTracker(cfg.params, cfg.rect)
    self._sync_groups()
    self._new_maps()
    self.ego = EgoTrack()
    self.pe, self.ghist = {}, {}
    self.last_frame = {}             # camera -> (time, T_cam_to_vehicle) of its newest image
    self.t_prev = None               # time of the newest camera batch given to the tracker
    self.t_lane = None               # time of the lane state
    self.t_cycle = None
    self.t_start = None
    self.cycle = 0
    self.st = defaultdict(float)
    self.comp_clamped = 0            # delay compensation: outputs whose lead was clamped (output-only counter, never captured or restored by a replay)
    # ---- per-frame timing state (frame / tick / snapshot; docs/POD_TRACKER_LATENCY_ONE_STATE.md 2)
    self._mode = None                # None until the first call: 'cycle' (step / begin_cycle) or 'timing' (frame); the two are not mixed
    self._cy = None                  # the open cycle of the cycle path: dict(t, t_c0, done, first)
    self.bin_closed = None           # newest bin whose bookkeeping was closed (timing)
    self.pend = {}                   # bin -> [(frame, geometry, calibration, extrinsics)] not yet closed (their lane outputs wait for the close)
    self.ring = deque()              # the event log of the last RING_S: frames and bin closes in the order they were applied, each with the state before it
    self.ring_floor = None           # a frame at or before this time cannot be replayed any more (its events left the log): refused 'ring'
    self.replay = defaultdict(int)   # replays: runs, events replayed, verdicts that differ from the one published before (by direction)
    self.unknown = {}                # side name -> reason: the daemon's external `unknown` (timing)
    self.refused_by = defaultdict(int)   # reason -> frames refused by frame()
    self.oos_frames = 0              # frames applied out of sequence
    self.zone_last = {}              # side name -> SideZoneOut of the newest verdict (timing)
    self.lane_last = {sd: dict(mode='rect', occ=False) for sd in SIDES}   # lane_zone of the newest close (the fast path reads it, never computes it)
    self.sides_hit = {}              # bin -> set of sides that got an accepted frame
    self.last_close_frames = 0

  def _new_maps(self):
    """lane and edge maps (unknown) and zone states (hold timers cleared)."""
    cfg = self.cfg
    L = cfg.lane
    self.lm = MapR(KEYS, NOMINAL, L.confirm, L.q_miss, lane_change=True, spacing=L.spacing, carry=L.carry,
                   max_gap=L.lane_max_gap, max_extrap=L.lane_max_extrap)
    self.em = MapR(EKEYS, E_NOM, L.confirm, L.q_miss, spacing=L.spacing, carry=L.carry,
                   max_gap=L.edge_max_gap, max_extrap=L.edge_max_extrap) if L.edges else None
    self.near = NearEdges()            # the near-edge signal beside us (information only; nearedge.py)
    self.zones = {sd: SideZone(sd, cfg.zone) for sd in SIDES}
    self._t_hold = dict.fromkeys(SIDES)       # per side: the newest hold time (reference time) given to the zone, monotone
    self._out_zone = {sd: SideZone(sd, cfg.zone) for sd in SIDES}   # the per-frame path's output-only hold timers (never captured, never replayed)
    self.box_votes = []                # (time, x, y) of the vehicle boxes the zone guard counts (zone.boxes_block)

  def _restart(self, t):
    """docs/POD_TRACKER_TIMING.md E.3: a step more than GAP_RESET_S after the previous cycle.  Every track is retired (reason 'gap', ids are
    never reused), the lane and edge maps are unknown, the zone hold timers are cleared, the camera views are dropped and t_start = t (the
    warm-up runs again); cameras, calibrations, plane filters and the ego history stay."""
    self.tracker.restart('gap')
    self._new_maps()
    self.last_frame = {}
    self.t_prev = None
    self.t_lane = None
    self.t_cycle = None
    self.t_start = t
    self.tracker.stats['gap_restarts'] += 1

  def _sync_groups(self):
    self.tracker.groups = {n: int(c.group) for n, c in self.cams.items()}

  # ---------------------------------------------------------------- live reconfiguration (POD_TRACKER_HANDOVER.md 3.2, 4.1, 5)
  @staticmethod
  def _checked_calib(calib):
    """validated private copy of a calibration; ValueError (nothing changed) for what pt_set_camera refuses with PT_ERR_ARG."""
    if not isinstance(calib, CameraCalib):
      raise ValueError('set_camera: calibration missing')
    nb = len(calib.name.encode()) if isinstance(calib.name, str) else 0
    if not 1 <= nb < 32:
      raise ValueError('set_camera: camera name must be 1..31 bytes')
    c = replace(calib, K=np.array(calib.K, float), T_cam_to_vehicle=np.array(calib.T_cam_to_vehicle, float),
                plane_n=np.array(calib.plane_n, float))
    for what, v in (('K', c.K), ('T_cam_to_vehicle', c.T_cam_to_vehicle), ('plane_n', c.plane_n), ('plane_h', c.plane_h)):
      if not np.all(np.isfinite(v)):
        raise ValueError(f'set_camera: {what} not finite')
    if c.ego_mask_row is not None and not math.isfinite(c.ego_mask_row):
      raise ValueError('set_camera: ego_mask_row not finite')
    if c.trusted_range_m is not None and math.isnan(c.trusted_range_m):
      raise ValueError('set_camera: trusted_range_m is NaN')
    R = c.T_cam_to_vehicle[:, :3]
    if float(np.abs(R.T @ R - np.eye(3)).max()) > 1e-6:
      raise ValueError('set_camera: rotation part not orthonormal')
    if not (int(c.width) > 0 and int(c.height) > 0):
      raise ValueError('set_camera: image size must be positive')
    return c

  def set_camera(self, calib, mode='refine'):
    """Add a camera (unknown name; `mode` ignored, treated as 'reseat') or replace the calibration of the camera of this name,
    between two steps.  'refine': the pod did not move: all tracks kept, the camera's plane filter re-based (4.1), K / image size
    must not change.  'reseat': the pod moved: tracks last updated by the camera are retired, its boxes / plane filter / gravity
    history / last view deleted (3.2).  -> the camera's slot (stable while it exists).  Raises ValueError (`CameraSlotsFull` when
    all slots are in use) with the tracker unchanged."""
    if mode not in ('refine', 'reseat'):
      raise ValueError("set_camera: mode must be 'refine' or 'reseat'")
    c = self._checked_calib(calib)
    old = self.cams.get(c.name)
    if old is None:
      if len(self.slots) >= MAX_CAMERAS:
        raise CameraSlotsFull('set_camera: no free camera slot')
      slot = next(i for i in range(MAX_CAMERAS) if i not in self.slots.values())
    else:
      if mode == 'refine' and (not np.array_equal(old.K, c.K) or old.width != c.width or old.height != c.height):
        raise ValueError('set_camera: a refinement must not change K or the image size')
      slot = self.slots[c.name]
    # ---- commit (nothing below can fail)
    if old is None:
      self.slots[c.name] = slot
    elif mode == 'reseat':
      self._drop_camera_state(c.name)
    elif c.name in self.pe:
      rt, fw = plane_basis(c.plane_n)
      self.pe[c.name].rebase(c.plane_n, c.plane_h, rt, fw)
    self.cams[c.name] = c
    self._sync_groups()
    self.calib_seq += 1
    return slot

  def remove_camera(self, name):
    """Remove a camera: RESEAT rules (3.2, 1-3), then free its slot.  ValueError (tracker unchanged) for an unknown name."""
    if name not in self.cams:
      raise ValueError(f'remove_camera: unknown camera {name!r}')
    self._drop_camera_state(name)
    del self.cams[name]
    del self.slots[name]
    self._sync_groups()
    self.calib_seq += 1

  def _drop_camera_state(self, name):
    self.reseat_retired += self.tracker.retire_source(name)
    self.pe.pop(name, None)
    self.ghist.pop(name, None)
    self.last_frame.pop(name, None)
    self.near.forget()
    self._drop_log()

  def _drop_log(self):
    """the event log no longer matches the configuration (a camera was reseated or removed): nothing before now can be replayed."""
    self.ring.clear()
    self.ring_floor = self.t_prev

  # ---------------------------------------------------------------- measurements of one image
  def _cam_geom(self, calib, T, n=None, h=None):
    g = CamGeom(calib.K, calib.plane_n if n is None else n, calib.plane_h if h is None else h, calib.width, calib.height)
    g.set_vehicle(T[:2, :3], T[:2, 3])
    return g

  def _plane_update(self, f, calib, g0, dets):
    """baseline_eval.Seq.plane_update (JSeq without lane observations): online normal / height of this camera's road
    plane from the IMU prior and the tracked scene.  -> (normal, pitch sigma, height)."""
    cfg = self.cfg
    mode = cfg.plane_mode
    if f.cam not in self.pe:
      self.pe[f.cam] = PSE.CamPlaneEstimator(calib.plane_n, calib.plane_h, g0.rt, g0.fw)
    est = self.pe[f.cam]
    est.predict(f.t)
    if 'imu' in mode and f.gravity_cam is not None:
      gc = np.asarray(f.gravity_cam, float)
      hist = self.ghist.setdefault(f.cam, [])
      hist.append((f.t, gc))
      while hist and hist[0][0] < f.t - cfg.imu_window_s:
        hist.pop(0)
      om = PSE.imu_omega(gc, np.mean([h_[1] for h_ in hist], 0), g0.rt, g0.fw)
      est.set_imu(om if f.imu_omega_noise is None else om + np.asarray(f.imu_omega_noise, float))
    nobs = 0
    if 'scene' in mode:
      for det in dets:
        if det['cls'] > 1 or det['score'] < 0.5:
          continue
        m = MM.measure(det, g0, 0.3, False, want_size=True)
        if m is not None and m.get('c_size') is not None and est.observe(m['c_size']):
          nobs += 1
    self.st['plane_scene_obs'] += nobs
    sig = est.pitch_sigma() if 'scene' in mode else PSE.SIG[0]
    return est.normal(), sig, est.height()

  def _measurements(self, f, calib, T):
    """pandaset_io.Seq.batches for one camera image: -> (CamGeom of the image, measurement dicts)."""
    cfg = self.cfg
    W, H = calib.width, calib.height
    dets = []
    for d in f.detections:
      if d.score < cfg.min_score:
        continue
      box = list(d.box) if d.box is not None else kp_box(d.kp, W, H)
      dets.append(dict(box=box, score=d.score, cls=int(d.cls), kpts=np.asarray(d.kp, float).reshape(5, 3)))
    bscale = 1.0
    if cfg.plane_mode:
      g0 = self._cam_geom(calib, T)
      n, sig, hc = self._plane_update(f, calib, g0, dets)
      g = self._cam_geom(calib, T, n, hc)
      bscale = sig / MM.B_SIGMA
    else:
      g = self._cam_geom(calib, T)
    meas = []
    for det in dets:
      m = MM.measure(det, g, cfg.kconf, cfg.use_rect_img)
      if m is None:
        continue
      zv, Rv = g.to_vehicle(m['P3'], m['R'])
      hb = bias_col(zv, g.b, g.h) * bscale if m['plane'] else np.zeros(2)
      yv = None
      if m['yaw'] is not None:
        th = m['yaw']
        d3 = -math.sin(th) * g.rt + math.cos(th) * g.fw
        dv = g.M @ d3
        yv = math.atan2(dv[1], dv[0])
      meas.append(dict(zv=zv, Rv=Rv, hb=hb, Rtot=Rv + MM.B_SIGMA ** 2 * np.outer(hb, hb), score=det['score'], cls=det['cls'], box=det['box'],
                       cam=f.cam, kind=m['kind'], yaw_v=yv, z_cam=m['z'], R_cam=m['R'], kpts=det['kpts']))
    meas = MM.select_meas(meas)
    self.box_votes = [v for v in self.box_votes if v[0] > f.t - 2 * BOX_GUARD_WINDOW_S]
    self.box_votes += [(f.t, float(m['zv'][0]), float(m['zv'][1])) for m in meas
                       if m['score'] >= BOX_GUARD_SCORE and m['cls'] in BOX_GUARD_CLASSES]
    return g, meas

  # ---------------------------------------------------------------- one cycle (the cycle path: replay, tests, and the daemon's windows)
  def add_ego(self, samples):
    """new ego samples (the per-frame path gets them as they arrive; `step` adds its own)."""
    self.ego.add(samples)

  def step(self, t, meas, ego):
    """One tracker cycle ending at time t.  meas: `Measurements` (the camera frames not yet consumed; every frame time
    <= t); ego: new `EgoSample`s since the last call (must cover the frame times and t).  -> `TrackerOutput`.
    ValueError (nothing changed) when t is not finite or not after the previous cycle (docs/POD_TRACKER_TIMING.md F.2).
    A step that follows the previous cycle by more than one cycle (product: `frame_dt` None) is run as the cycles it spans, without
    measurements, up to its own (E.3); beyond GAP_RESET_S the tracker restarts.
    = `begin_cycle`, `frame` for every frame in time order, `close_cycle` (T1 of docs/POD_TRACKER_LATENCY_ONE_STATE.md)."""
    if self._mode == 'timing':
      raise RuntimeError('step: this tracker runs per frame (frame / tick), not per cycle')
    if not math.isfinite(t) or (self.t_cycle is not None and t <= self.t_cycle):
      raise ValueError('step: time not after the previous cycle')
    self.ego.add(ego)
    if self.cfg.frame_dt is None and self.t_cycle is not None:
      gap = t - self.t_cycle
      if gap > GAP_RESET_S:
        self._restart(t)
      else:
        k = math.floor(gap / CYCLE_REF_S + 0.5)         # 1 in normal operation
        first = min((f.t for f in meas.frames), default=t)
        t0 = self.t_cycle
        for i in range(1, k):
          e = t0 + i * gap / k
          if e >= first:
            break                                       # never step past a frame
          self._cycle(e, Measurements([], None, meas.unknown))
          self.tracker.stats['gap_cycles'] += 1
    return self._cycle(t, meas)

  def _cycle(self, t, meas):
    """the body of one cycle ending at t (the ego samples are already added)."""
    self.begin_cycle(t)
    for f in sorted(meas.frames, key=lambda f: f.t):
      self._cyc_frame(f)
    return self.close_cycle(t, meas.comma_lanes, meas.unknown)

  def begin_cycle(self, t):
    """open a cycle that will end at t: the frames of the cycle follow through `frame(f)` in time order, then `close_cycle(t)`."""
    if self._mode == 'timing':
      raise RuntimeError('begin_cycle: this tracker runs per frame (frame / tick), not per cycle')
    if self._cy is not None:
      raise RuntimeError('begin_cycle: the previous cycle is not closed')
    self._mode = 'cycle'
    if self.t_start is None:
      self.t_start = t
    self._cy = dict(t=t, t_c0=self.t_cycle, done=[], first=None)

  def _cyc_frame(self, f):
    """one frame of the open cycle (the body of the research loop: plane, measurements, predict, update); a refused frame is counted."""
    cy = self._cy
    if cy is None:
      raise RuntimeError('frame: no open cycle (begin_cycle first)')
    st = self.st
    t, t_c0 = cy['t'], cy['t_c0']
    cy['first'] = f.t if cy['first'] is None else min(cy['first'], f.t)
    calib = self.cams.get(f.cam)
    last = self.last_frame.get(f.cam)
    if (calib is None or not self.ego.ready() or (self.t_prev is not None and f.t < self.t_prev)
            or (t_c0 is not None and f.t <= t_c0) or f.t > t + 1e-6 or (last is not None and f.t <= last[0])):
      st['frames_refused'] += 1       # unknown camera, no ego motion yet, older than (or at) the previous cycle end, after this cycle's end,
      return                          # or not after this camera's previous frame (F.2)
    T = calib.T_cam_to_vehicle if f.T_cam_to_vehicle is None else np.asarray(f.T_cam_to_vehicle, float).reshape(3, 4)
    g, ml = self._measurements(f, calib, T)
    ego_m = self.ego.motion(self.t_prev, f.t) if self.t_prev is not None else EgoMotion(0, 0, 0, 0)
    self.tracker.predict(f.t, ego_m)
    self.tracker.geom = g
    self.tracker.update(ml, f.cam)
    self.t_prev = f.t
    self.last_frame[f.cam] = (f.t, T)
    st['detections_in'] += len(ml)
    cy['done'].append((f, g, calib, T))

  def close_cycle(self, t, comma_lanes=None, unknown=None):
    """end of the open cycle: existence, deletion, lane and edge state, the zones of both sides.  -> `TrackerOutput`."""
    cy = self._cy
    if cy is None or cy['t'] != t:
      raise RuntimeError('close_cycle: not the open cycle')
    cfg = self.cfg
    done = cy['done']
    t_start = cy['first'] if cy['first'] is not None else t
    self._cy = None
    if not self.ego.ready():
      t_start = t
    # ---------------- end of the cycle
    # the cycle ends at t: predict every track to t first (the process noise is additive in elapsed time, so this changes nothing when the
    # last frame is at t, as in the research, and makes a cycle without frames, or one ending after its last frame, age its tracks)
    if self.ego.ready() and self.t_prev is not None and t > self.t_prev:
      self.tracker.predict(t, self.ego.motion(self.t_prev, t))
      self.t_prev = t
    dt_frame = cfg.frame_dt if cfg.frame_dt is not None else (t - self.t_cycle if self.t_cycle is not None else 0.1)
    Tend = self.ego.T(t) if self.ego.ready() else np.eye(3)
    Tei = np.linalg.inv(Tend)
    views_cyc = self._set_views(t, Tei, {f.cam for f, *_ in done})
    self.tracker.end_frame(dt_frame, t_start)
    self._lane_state(t, Tend, Tei, done, comma_lanes, views_cyc, dt_frame)
    # ---------------- outputs
    self.cycle += 1
    self.t_cycle = t
    return self._output(t, t_start, {} if unknown is None else unknown, len(done))

  def _set_views(self, t, Tei, delivered):
    """the camera views of the tracker's existence rules at time t (frame of the tracks): -> the views of the cameras in `delivered`."""
    cfg = self.cfg
    views_all, views_cyc = [], []
    for cam, (tf, T) in self.last_frame.items():
      if t - tf <= cfg.view_max_age_s:
        c = self.cams[cam]
        v = CamView.at_cycle_end(c.K, T, Tei @ self.ego.T(tf), c.plane_h, c.width, c.height, c.ego_mask_row)
        views_all.append(v)
        if cam in delivered:
          views_cyc.append(v)
    self.tracker.fov_fn = make_fov_fn(views_all)
    self.tracker.fov_cycle_fn = make_fov_fn(views_cyc)
    return views_cyc

  def _lane_state(self, t, Tend, Tei, done, comma_lanes, views_cyc, dt_frame):
    """lane + edge state of a cycle (or a closed bin) ending at t: motion of the maps, the comma report, the pod lane lines of the frames in
    `done`, the miss ageing of the stations, coupling 1."""
    cfg = self.cfg
    st = self.st
    L = cfg.lane
    if self.ego.ready():
      if self.t_lane is not None:
        D = np.linalg.inv(self.ego.T(self.t_lane)) @ Tend
        mv = (float(D[0, 2]), float(D[1, 2]), math.atan2(D[1, 0], D[0, 0]))
        self.lm.predict(*mv, dt=dt_frame)
        if self.em is not None:
          self.em.predict(*mv, dt=dt_frame)
      self.t_lane = t
    if comma_lanes is not None:
      msg = dict(laneLines=comma_lanes.lane_lines, laneLineProbs=comma_lanes.probs, laneLineStds=comma_lanes.stds)
      for key, (xs, ys, sg) in comma_consume(msg, L).items():
        st['comma_station_updates'] += self.lm.update(key, xs, ys, sg)
    DF = DetFrame(L)
    Tn = Tend if self.ego.ready() else None
    for f, g, calib, _T in done:
      if f.lanes is None:
        continue
      D_ = Tei @ self.ego.T(f.t)
      pieces = {'lane': [(ln.pts, ln.score) for ln in f.lanes if ln.kind == 0], 'edge': [(ln.pts, ln.score) for ln in f.lanes if ln.kind == 1]}
      ego_row = 1e9 if calib.ego_mask_row is None else calib.ego_mask_row
      edge_pts = []
      for kind, Ls in project_lines(pieces, g, D_, ego_row, L).items():
        for X in Ls:
          DF.add(kind, X)
          if kind == 'edge':
            edge_pts.append(X[:, :2])
      if Tn is not None:                  # the near-edge signal counts which pictures themselves showed an edge
        P = np.concatenate(edge_pts) if edge_pts else np.zeros((0, 2))
        try:                      # information only: never stops the step
          self.near.add_picture(f.t, self.side_of(calib), P @ Tn[:2, :2].T + Tn[:2, 2])
        except Exception:
          self.near.fail()
    for key, (xs, ys, sg) in lane_meas(DF, self.lm, st, L).items():
      st['pod_station_updates'] += self.lm.update(key, xs, ys, sg)
    if self.em is not None:
      for key, (xs, ys, sg) in edge_meas(DF, self.em, self.lm, st, L).items():
        st['edge_station_updates'] += self.em.update(key, xs, ys, sg)
    vis = make_vis_fn(views_cyc, L.r_max, L.band_top)       # the cameras that delivered a frame in this cycle: no ageing from a camera that said nothing
    self.lm.end_frame(vis, dt_frame)
    if self.em is not None:
      self.em.end_frame(vis, dt_frame)
    if L.c1:
      lane_heading_update(self.tracker, self.lm.coarse(), st, L.c1_sig_deg, L.c1_gate_deg, L.c1_max_r, dt_frame)
    try:
      self.near.evaluate(t, Tn, self.em, cfg.zone, self._lens_heights())
    except Exception:
      self.near.fail()

  def _lens_heights(self):
    """{side +1 / -1: mean height (m) of that side's cameras above the ground}."""
    h = {}
    for c in self.cams.values():
      h.setdefault(self.side_of(c), []).append(float(c.T_cam_to_vehicle[2, 3]))
    return {sd: sum(v) / len(v) for sd, v in h.items()}

  # ---------------------------------------------------------------- per-frame timing (docs/POD_TRACKER_LATENCY_ONE_STATE.md 2)
  @staticmethod
  def bin_of(t):
    """the 0.1 s bin of a measurement time (the same expression in the native core)."""
    return int(math.floor(t * 10.0 + 1e-9))

  @staticmethod
  def side_of(calib):
    """+1 left / -1 right: the side of the camera's pod, from the calibration's camera group (podtrackd: left pod 0, right pod 1; a core
    built with all groups 0 sees one pod = the left side)."""
    return -1 if calib.group == 1 else 1

  def attach_lanes(self, cam, t, lanes):
    """the lane part of a frame that arrived after its detections: attached to the frame while its bin is open (the slow path then uses it), else
    refused.  Never changes a verdict (lanes are slow path only).  -> True when attached."""
    for rec in self.pend.get(self.bin_of(t), ()):
      f = rec[0]
      if f.cam == cam and f.t == t and f.lanes is None:
        f.lanes = lanes
        return True
    self.refused_by['lanes_late'] = self.refused_by.get('lanes_late', 0) + 1
    return False

  def set_unknown(self, side, reason):
    """the daemon's external reason why `side` ('left' / 'right') is unknown (None: none).  Read at the next evaluation of that side."""
    if reason is None:
      self.unknown.pop(side, None)
    else:
      self.unknown[side] = str(reason)

  def _refusal(self, f, calib, now):
    if calib is None:
      return 'camera'
    if not self.ego.ready():
      return 'ego'
    if not math.isfinite(f.t) or (now is not None and not math.isfinite(now)):
      return 'time'
    if now is not None and f.t > now + CLOCK_BOUND_S:
      return 'future'
    if now is not None and now - f.t > FRAME_AGE_MAX_S:
      return 'age'
    last = self.last_frame.get(f.cam)
    if last is not None and f.t <= last[0]:
      return 'not_newer'
    if self.bin_closed is not None and self.bin_of(f.t) <= self.bin_closed:
      return 'closed_bin'
    if self.ring_floor is not None and self.t_prev is not None and f.t < self.t_prev and f.t <= self.ring_floor:
      return 'ring'
    if self.t_prev is not None and f.t < self.t_prev and self._replay_cost(f.t) > self.replay_max_events:
      return 'replay_cost'
    return None

  def _replay_cost(self, m):
    """the number of events (frames and bin closes) a replay of a frame at time `m` applies again: everything in the log from the first frame after `m`."""
    k = next((i for i, e in enumerate(self.ring) if e['kind'] == 'f' and e['t'] > m), len(self.ring))
    return len(self.ring) - k

  def _refuse(self, reason, f):
    self.refused_by[reason] += 1
    self.st['frames_refused'] += 1
    calib = self.cams.get(f.cam)
    return FrameResult(False, reason, None if calib is None else SIDES[self.side_of(calib)], False, float(f.t) if math.isfinite(f.t) else 0.0, self.t_prev)

  def _guarded(self, sd, t, z):
    """the raw-box guard on a verdict `z` of side `sd` at time `t`: it only ever turns `free` into `unknown`."""
    if z['state'] == 'free' and boxes_block(self.box_votes, t, self.cfg.zone, sd, self.cfg.box_guard_n):
      return dict(z, state='unknown', unknown_reason='noEvidence', guarded=True)
    return z

  def _zone_eval(self, sd, tz, outs):
    """the verdict of side `sd` (+1 / -1) at time tz from the published records `outs` -> SideZoneOut; recorded as the side's newest verdict."""
    name = SIDES[sd]
    z = self._guarded(sd, tz, self.zones[sd].update(tz, self.t_start, outs, self.unknown.get(name)))
    lz = self.lane_last[sd]
    zo = SideZoneOut(side=name, state=z['state'], p_occupied=z['p'], raw_on=z['raw_on'], occupying_ids=tuple(z['ids']),
                     unknown_reason=z['unknown_reason'], lane_mode=lz['mode'], lane_occupied=bool(lz['occ']), vanished_t=z['vanished_t'], guarded=z.get('guarded', False))
    return zo

  def _remember(self, zo):
    prev = self.zone_last.get(zo.side)
    self.zone_last[zo.side] = zo
    return prev is None or (prev.state, prev.unknown_reason) != (zo.state, zo.unknown_reason)

  # ---- EXACT out-of-sequence handling by replay.  METHOD CHOSEN BY THE ORCHESTRATOR (not the designer's text, not approved by the owner): a frame
  # older than the tracker's time restores the whole state saved before the first event after its time, is applied there, and every later event (frames
  # and bin closes, with their inputs) is applied again in the order of the log.  The result is what in-order processing of the same frames gives;
  # there is no retrodiction and no touched / untouched distinction.
  _STATE = ('tracker', 'lm', 'em', 'zones', 'pe', 'ghist', 'last_frame', 't_prev', 't_lane', 't_cycle', 't_start', 'cycle', 'st', 'bin_closed',
            'lane_last', 'zone_last', 'last_close_frames', 'near', 'box_votes')

  def _capture(self):
    """the state every event can change (the log keeps one before each event)."""
    d = {k: copy.deepcopy(getattr(self, k)) for k in self._STATE if k not in ('last_frame', 'zone_last')}
    d['last_frame'] = dict(self.last_frame)
    d['zone_last'] = dict(self.zone_last)
    return d

  def _restore(self, d):
    for k, v in d.items():
      setattr(self, k, v)
    for z in self.zones.values():       # a captured state carries the zone rule of its time: the rule in force is the tracker's
      z.cfg = self.cfg.zone

  def set_zone(self, zone):
    """the zone rule's configuration (ZoneConfig: the ego car's edges in the vehicle frame, hold times), between two steps.  Tracks, hold
    timers and the warm-up are not touched; the per-frame replay restores states with the rule in force (`_restore`)."""
    vals = dataclasses.astuple(zone)
    if not all(isinstance(v, (int, float)) and math.isfinite(v) for v in vals):
      raise ValueError('set_zone: non-finite value')
    self.cfg.zone = dataclasses.replace(zone)
    for z in list(self.zones.values()) + list(self._out_zone.values()):
      z.cfg = self.cfg.zone

  def _prune(self):
    while self.ring and self.ring[0]['t'] < self.t_prev - RING_S:
      e = self.ring.popleft()
      self.ring_floor = e['t'] if self.ring_floor is None else max(self.ring_floor, e['t'])

  def _apply(self, f, calib, T, m, b, sd):
    """apply one frame to the tracker state (the body of the in-order path) -> (geometry, measurements, verdict of its side at m)."""
    tr = self.tracker
    if self.t_start is None:
      self.t_start = m
    g, ml = self._measurements(f, calib, T)
    ego_m = self.ego.motion(self.t_prev, m) if self.t_prev is not None else EgoMotion(0, 0, 0, 0)
    tr.frame = b
    tr.created = []
    tr.predict(m, ego_m)
    tr.geom = g
    tr.update(ml, f.cam)
    self.t_prev = m
    self.last_frame[f.cam] = (m, T)
    self.st['detections_in'] += len(ml)
    outs, _ = self._records(False)
    zo = self._zone_eval(sd, m, outs)
    return g, ml, zo

  def _log_frame(self, f, calib, T, m, b, sd, snap):
    g, ml, zo = self._apply(f, calib, T, m, b, sd)
    zl = self.zone_last.get(zo.side)
    self.zone_last[zo.side] = zo
    ev = dict(kind='f', t=m, f=f, calib=calib, T=T, b=b, sd=sd, snap=snap, ids=list(self.tracker.created), verdict=(zo.state, zo.unknown_reason))
    self.ring.append(ev)
    return g, ml, zo, ev, zl

  def frame(self, f, now=None):
    """One camera frame, on arrival.  `now`: the time of arrival on the frame's clock (the age and future tests; None: no such test, replay).
    Refused (counted per reason, nothing changed) when: unknown camera, no ego motion, time not finite, later than `now` + CLOCK_BOUND_S, older than
    FRAME_AGE_MAX_S, not newer than this camera's previous frame, its 0.1 s bin is already closed, or older than the event log ('ring').  Otherwise: in
    order (time >= the tracker's): the tracks are predicted to the frame, associated, updated, started; older than the tracker's time: the state before
    the first later event is restored, the frame applied and every later event applied again in time order (EXACT, see `_capture`).
    The zone of the frame's own side is evaluated at the frame's own time.  -> `FrameResult`.
    Inside a cycle (`begin_cycle`) the frame is a frame of that cycle (the cycle path)."""
    if self._cy is not None:
      self._cyc_frame(f)
      return None
    if self._mode == 'cycle':
      raise RuntimeError('frame: no open cycle (begin_cycle first); this tracker runs per cycle')
    self._mode = 'timing'
    calib = self.cams.get(f.cam)
    why = self._refusal(f, calib, now)
    if why is not None:
      return self._refuse(why, f)
    m = float(f.t)
    b = self.bin_of(m)
    sd = self.side_of(calib)
    T = calib.T_cam_to_vehicle if f.T_cam_to_vehicle is None else np.asarray(f.T_cam_to_vehicle, float).reshape(3, 4)
    oos = self.t_prev is not None and m < self.t_prev
    before = dict(self.zone_last)
    if not oos:
      g, ml, zo, ev, zl = self._log_frame(f, calib, T, m, b, sd, self._capture())
      changed = zl is None or (zl.state, zl.unknown_reason) != (zo.state, zo.unknown_reason)
      self._prune()
    else:
      g, zo = self._replay(f, calib, T, m, b, sd)
      changed = any(k not in before or (before[k].state, before[k].unknown_reason) != (v.state, v.unknown_reason) for k, v in self.zone_last.items())
      self.oos_frames += 1
    pend = self.pend.setdefault(b, [])
    i = len(pend)
    while i > 0 and pend[i - 1][0].t > f.t:      # time order inside the bin (a late frame goes before the newer ones): the lane input order is the strict one
      i -= 1
    pend.insert(i, (f, g, calib, T))
    self.sides_hit.setdefault(b, set()).add(sd)
    return FrameResult(True, None, SIDES[sd], oos, m, self.t_prev, zo, changed)

  def _replay(self, f, calib, T, m, b, sd):
    """a frame older than the tracker's time: restore, apply it, apply every later event again.  A track started in the replayed stretch keeps the
    id it was published with; a track the late frame starts gets a fresh one.  Returns (geometry, verdict of the late frame's side at its time)."""
    tr0 = self.tracker
    live_next = tr0._next_id
    log = list(self.ring)
    k = next(i for i, e in enumerate(log) if e['kind'] == 'f' and e['t'] > m)
    later = log[k:]
    for _ in range(len(log) - k):
      self.ring.pop()
    self._restore(later[0]['snap'])
    tr = self.tracker
    tr._next_id = live_next
    tr.id_queue = []
    g, ml, zo, ev, _ = self._log_frame(f, calib, T, m, b, sd, self._capture())
    rp = self.replay
    rp['runs'] += 1
    for e in later:
      snap = self._capture()
      if e['kind'] == 'f':
        tr.id_queue = list(e['ids'])
        _, _, z2, ev2, _ = self._log_frame(e['f'], e['calib'], e['T'], e['t'], e['b'], e['sd'], snap)
        old, new = e['verdict'][0], z2.state
        rp['frames'] += 1
        if old != new:
          rp[f'{old}_to_{new}'] += 1
      else:
        self._close_apply(e['b'], e['recs'], e['hit'], e['comma'], snap)
        rp['closes'] += 1
      tr.id_queue = []
    return g, zo

  def eval_side(self, side):
    """re-evaluate `side` ('left' / 'right') at the tracker's time without a frame (its unknown reason changed, or its pod is silent).
    -> (SideZoneOut, changed) or None before the first frame."""
    if self.t_prev is None:
      return None
    sd = 1 if side == 'left' else -1
    outs, _ = self._records(False)
    zo = self._zone_eval(sd, self.t_prev, outs)
    return zo, self._remember(zo)

  def tick(self, now, comma_lanes=None):
    """close every 0.1 s bin whose end lies SLOW_LAG_S in the past: misses, existence decay, tentative age, deletion, K2, the lane and edge state
    of its frames, the verdict of a side that got no frame in it.  The caller has processed every frame that arrived before `now` first (2.3a).
    A gap longer than GAP_RESET_S restarts the tracker.  -> list of (side, SideZoneOut, changed) for the sides evaluated here."""
    if self._mode == 'cycle':
      raise RuntimeError('tick: this tracker runs per cycle')
    out = []
    if self._mode is None or not math.isfinite(now):
      return out
    b_last = self.bin_of(now - SLOW_LAG_S) - 1       # newest bin with (b + 1) BIN_S + SLOW_LAG_S <= now
    if self.bin_closed is None:
      if not self.pend:
        return out
      self.bin_closed = min(self.pend) - 1
    if b_last <= self.bin_closed:
      return out
    if b_last - self.bin_closed > round(GAP_RESET_S / BIN_S):
      self._restart_timing(b_last)
      return out
    for b in range(self.bin_closed + 1, b_last + 1):
      out += self._close_bin(b, comma_lanes)
    return out

  def _restart_timing(self, b_last):
    """docs/POD_TRACKER_TIMING.md E.3 for the per-frame path: nothing was closed for more than GAP_RESET_S: every track is retired, the maps and the
    zone hold timers are cleared, the warm-up runs again from the next frame."""
    self.tracker.restart('gap')
    self._new_maps()
    self.last_frame = {}
    self.t_prev = None
    self.t_lane = None
    self.t_cycle = None
    self.t_start = None
    self.pend = {}
    self.sides_hit = {}
    self.ring.clear()
    self.ring_floor = None
    self.zone_last = {}
    self.bin_closed = b_last
    self.tracker.stats['gap_restarts'] += 1

  def _close_bin(self, b, comma_lanes):
    recs = self.pend.pop(b, [])
    hit_sides = self.sides_hit.pop(b, set())
    if self.t_prev is None or not self.ego.ready():
      self.bin_closed = b
      return []
    return self._close_apply(b, recs, hit_sides, comma_lanes, self._capture())

  def _close_apply(self, b, recs, hit_sides, comma_lanes, snap):
    cfg = self.cfg
    tr = self.tracker
    E = (b + 1) * BIN_S
    self.ring.append(dict(kind='c', t=E, b=b, recs=recs, hit=hit_sides, comma=comma_lanes, snap=snap))
    self.bin_closed = b
    if E > self.t_prev:                                  # nothing newer than the bin's end arrived: the tracks are brought to it (they age)
      tr.predict(E, self.ego.motion(self.t_prev, E))
      self.t_prev = E
    t = self.t_prev
    dt_frame = cfg.frame_dt if cfg.frame_dt is not None else BIN_S
    Tend = self.ego.T(t)
    Tei = np.linalg.inv(Tend)
    views_cyc = self._set_views(t, Tei, {f.cam for f, *_ in recs})
    tr.end_frame(dt_frame, t, bin=b)
    self._lane_state(t, Tend, Tei, recs, comma_lanes, views_cyc, dt_frame)
    self.cycle += 1
    self.t_cycle = t
    self.last_close_frames = len(recs)
    outs, _ = self._records(True)
    snap_l = self.lm.snapshot()
    for sd in SIDES:
      lz = lane_zone(snap_l, outs, sd, cfg.zone)
      self.lane_last[sd] = dict(mode=lz['mode'], occ=bool(lz['occ']))
    res = []
    for sd, name in SIDES.items():
      if sd in hit_sides:
        continue
      zo = self._zone_eval(sd, t, outs)                  # that pod delivered nothing in this bin: its hold timer and its coasting tracks move on
      res.append((name, zo, self._remember(zo)))
    self._prune()
    return res

  def snapshot(self, debug=True):
    """the full published state at the tracker's time (the time of the newest frame): tracks, lane and edge boundaries, the newest verdict of
    each side.  Built on demand (publication); nothing is recomputed for the zones.  None before the first frame."""
    if self.t_prev is None:
      return None
    t = self.t_prev
    return self._output(t, t - BIN_S, self.unknown, self.last_close_frames, zsides=(), lanes_fresh=False)

  # ---------------------------------------------------------------- output assembly
  def set_out_ref(self, t_ref):
    """Delay compensation (docs/POD_TRACKER_LATENCY_ONE_STATE.md 2.8): the reference time (seconds, the clock of `step`) the NEXT output refers to; it is
    consumed by that output.  None / never called: no compensation (the output is bit-identical to a core without this feature)."""
    self._out_ref = None if t_ref is None else float(t_ref)

  def out_predict(self, t_ref):
    """The published state of every track predicted to `t_ref` (lead clamped to [0, COMP_MAX_S] from the core's time `self.tracker.t`): copies of both
    filters and the lead.  -> (lead, clamped, {track id: (point KF copy, rectangle copy or None)}).  Writes nothing."""
    lead, clamped = CP.lead_of(self.tracker.t, t_ref)
    return lead, clamped, (CP.predict_view(self.tracker, lead) if lead > 0.0 else {})

  def _records(self, count=True, force=None):
    """published-track records of the tracker as it is -> (outs, items); `count`: the publish-time gate's counter runs; `force`: {track id: rectangle
    withheld} overrides the gate's decision (delay compensation: the core-time record `comp` is measured against)."""
    tr = self.tracker
    byid = {t_.id: t_ for t_ in tr.tracks}
    outs, items = [], []
    for o in tr.outputs():
      t_ = byid[o['id']]
      r = getattr(t_, 'rect', None)
      gate, withheld = None, False
      if r is not None:
        # S1' (publish-time gate P, docs/POD_TRACKER_LATENCY_ONE_STATE.md 6.1): a rectangle farther than max(RECT_GATE_M, RECT_GATE_REL x range)
        # from its own track's point state is not published and not read by the zone; the track is published from its point state (class-size
        # footprint) and flagged `rect_withheld`.  Nothing in the tracker is touched.
        pk = t_.kf.x
        gate = (float(math.hypot(r.x[0] - pk[0], r.x[1] - pk[1])), max(RECT_GATE_M, RECT_GATE_REL * float(math.hypot(pk[0], pk[1]))))
        withheld = gate[0] > gate[1]
        if force is not None:
          withheld = force.get(o['id'], withheld)
        if withheld and count:
          tr.stats['rect_withheld'] += 1
      pub = r is not None and not withheld
      rec = dict(id=o['id'], cls=o['cls'], x=o['x'], yaw=o['yaw'], state=o['state'], age=o['age'], p_exist=o['p_exist'],
                 rect=r.x.copy() if pub else None, rect_P=r.P[:3, :3].copy() if pub else None, rect_withheld=withheld, gate=gate,
                 P2=np.asarray(o['P'])[:2, :2].copy(), long=bool(getattr(t_, 'long', False)),
                 t_seen=float(max(t_.t_update, t_.t_merged)), hidden=bool(o['occluded'] or not o['in_view']))
      outs.append(rec)
      items.append((rec, o, t_, r, withheld))
    return outs, items

  def _tracks_of(self, items, t_start):
    """the published `TrackOut` of the records `items` of `_records`."""
    tracks = []
    for rec, o, t_, r, withheld in items:
      s, has = rect_state(rec)
      votes = t_.cls_votes
      tot = sum(votes.values()) or 1.0
      if has:
        cov, speed = rec['rect_P'], float(r.x[6])
      else:
        cov, speed = np.pad(rec['P2'], ((0, 1), (0, 1))), float(math.hypot(*o['x'][2:4]))
      tracks.append(TrackOut(
        id=o['id'], cls=o['cls'], class_probs={c: v / tot for c, v in votes.items()}, state=o['state'], p_exist=o['p_exist'],
        x=float(s[0]), y=float(s[1]), heading=float(s[2]), length=float(s[3]), width=float(s[4]), speed=speed, cov=cov,
        point=o['x'], point_cov=o['P'], nearest=tuple(float(v) for v in rect_gap(s[:2], s[2], s[4], s[3])[1]), has_rect=has,
        long=rec['long'], rect_withheld=withheld, in_view=o['in_view'], occluded=o['occluded'],
        seen_by=tuple(c for c, b in t_.boxes.items() if b[0] >= t_start - 1e-6), age=o['age'], hits=o['hits'], miss=o['miss'],
        n_meas=o['n_meas'], yaw=o['yaw']))
    return tracks

  def _output(self, t, t_start, unknown, n_frames, zsides=(1, -1), tz=None, lanes_fresh=True):
    """the published state.  zsides: the sides whose verdict is evaluated now at time `tz` (default t); the others keep their newest one (per-frame
    path); lanes_fresh: the lane-zone coupling is evaluated now (else the newest one is read).
    Delay compensation (set_out_ref, docs/POD_TRACKER_LATENCY_ONE_STATE.md 2.8): the tracks are published predicted to the reference time on COPIES;
    nothing predicted is stored.  On the cycle path the zone state (hold timer, in reference time) is the cycle's own; on the per-frame path
    (zsides = ()) the verdicts are evaluated output-only by `self._out_zone`, a state no replay or restore touches."""
    cfg = self.cfg
    tr = self.tracker
    ref, self._out_ref = self._out_ref, None
    lead, clamped = CP.lead_of(t, ref)
    if clamped:
      self.comp_clamped += 1       # kept OUTSIDE the tracker's stats: a replay restores those, and a counter that goes back is read as a rebuilt core
    if lead > 0.0:
      outs_c, _ = self._records(False)       # at the core's time: the lane state is there too, and `comp` is the difference
      view = CP.predict_view(tr, lead)
      real = tr.tracks
      clones = []
      for t_ in real:
        c = copy.copy(t_)
        c.kf, r = view[t_.id]
        if r is not None:
          c.rect = r
        clones.append(c)
      tr.tracks = clones
      try:
        outs, items = self._records(lanes_fresh)       # the publish-time gate's counter runs once per cycle / closed bin, not per publication
        tracks = self._tracks_of(items, t_start)
      finally:
        tr.tracks = real
      # `comp` = published minus core time of the SAME source: the core-time record is rebuilt with the published record's rectangle-withheld flag
      # (a rectangle the gate withholds at one time and not at the other must not turn the difference into rectangle-minus-point)
      _, items_f = self._records(False, force={tk.id: tk.rect_withheld for tk in tracks})
      core = {tk.id: tk for tk in self._tracks_of(items_f, t_start)}
      for tk in tracks:
        c = core.get(tk.id)
        if c is not None:
          tk.comp = (float(tk.x - c.x), float(tk.y - c.y), float((tk.heading - c.heading + math.pi) % (2 * math.pi) - math.pi))
    else:
      outs, items = self._records(lanes_fresh)          # the publish-time gate's counter runs once per cycle / closed bin, not per publication
      outs_c = outs
      tracks = self._tracks_of(items, t_start)
    tz = t if tz is None else tz
    alive = [(t_.id, t_.state, round(t_.p, 3), float(t_.kf.x[0]), float(t_.kf.x[1]), t_.cls) for t_ in tr.tracks]
    snap = self.lm.snapshot()
    esnap = self.em.snapshot() if self.em is not None else None
    lz = {sd: lane_zone(snap, outs_c, sd, cfg.zone) for sd in SIDES} if lanes_fresh else {}
    if lanes_fresh:
      for sd in SIDES:
        self.lane_last[sd] = dict(mode=lz[sd]['mode'], occ=bool(lz[sd]['occ']))
    zones, zraw = {}, {}
    for sd, name in SIDES.items():
      th = None
      if ref is not None:                 # the hold timer runs in reference time, monotone per side (a reference that steps back does not shorten a hold)
        th = t + lead
        if self._t_hold[sd] is not None and th < self._t_hold[sd]:
          th = self._t_hold[sd]
        self._t_hold[sd] = th
      if sd in zsides or name not in self.zone_last or ref is not None:
        lm_ = lz[sd]['mode'] if lanes_fresh else self.lane_last[sd]['mode']
        lo_ = bool(lz[sd]['occ']) if lanes_fresh else self.lane_last[sd]['occ']
        out_only = ref is not None and sd not in zsides
        z = self._guarded(sd, tz, (self._out_zone[sd] if out_only else self.zones[sd]).update(tz, self.t_start, outs, unknown.get(name), t_hold=th))
        zraw[sd] = z
        zones[name] = SideZoneOut(side=name, state=z['state'], p_occupied=z['p'], raw_on=z['raw_on'], occupying_ids=tuple(z['ids']),
                                  unknown_reason=z['unknown_reason'], lane_mode=lm_, lane_occupied=lo_,
                                  vanished_t=z['vanished_t'], guarded=z.get('guarded', False))
        if not out_only:
          self.zone_last[name] = zones[name]
      else:
        zones[name] = self.zone_last[name]
    lanes = [self._boundary(self.lm, k) for k in KEYS]
    edges = [self._boundary(self.em, k) for k in EKEYS] if self.em is not None else []
    stats = {k: float(v) for k, v in tr.stats.items()}
    for k, v in self.lm.stats.items():
      stats['lane_' + k] = float(v)
    for name, m in (('lane_bad_lines', self.lm), ('edge_bad_lines', self.em)):
      if m is not None and m.bad_lines:
        stats[name] = float(m.bad_lines)      # absent while zero
    if self.comp_clamped:
      stats['comp_clamped'] = float(self.comp_clamped)
    if self.st.get('frames_refused'):
      stats['frames_refused'] = float(self.st['frames_refused'])      # since the last reset; absent while zero
    health = Health(t=t, cycle=self.cycle, n_tracks_alive=len(tr.tracks), n_tracks_published=len(outs), n_frames=n_frames,
                    camera_age_s={c: t - tf for c, (tf, _) in self.last_frame.items()}, ego_age_s=self.ego.age(t),
                    warmup=t - self.t_start < cfg.zone.warmup_s, stats=stats, calib_seq=self.calib_seq,
                    reseat_retired=self.reseat_retired)
    dbg = dict(outs=outs, alive=alive, lane=snap, edge=esnap, lzone=lz, zone=zraw)
    if lead > 0.0:
      dbg['outs_core'] = outs_c
    return TrackerOutput(t=t, tracks=tracks, lanes=lanes, edges=edges, zones=zones, health=health, debug=dbg,
                         t_ref=None if ref is None else t + lead, lead_s=lead, near={k: replace(v) for k, v in self.near.out.items()})

  @staticmethod
  def _boundary(state, key):
    return LaneBoundaryOut(key=key, x=state.XS.copy(), y=state.y[key].copy(), var=state.var[key].copy(), known=state.var[key] < KNOWN_VAR)


__all__ = ['CONFIRMED', 'TENTATIVE', 'CameraCalib', 'CameraFrame', 'LaneMapState', 'PodTracker', 'kp_box']
