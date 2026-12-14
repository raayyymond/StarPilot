"""`PodTracker`: the research estimator behind one small interface.

    tracker = PodTracker(TrackerConfig(), [CameraCalib(...), ...])
    out = tracker.step(t, Measurements(frames=[CameraFrame(...), ...], comma_lanes=CommaLanes(...)), ego_samples)

One call = one tracker cycle (research: one "frame" of all cameras, `end_frame` once).  Inside, in the order of the
research loop (npu/bevtrack/lane_sys_run.py `run_one`, `--pod real --comma --c1`; sys_test2 / joint_run for the tracker
part):

  per camera image, in time order:  online road plane of that camera (IMU prior + cars as scene observations, baseline_eval
      Seq.plane_update) -> single-detection measurements (measurement.measure) -> RectTracker.predict / update
  once per cycle:  RectTracker.end_frame (existence decay, deletion)
  lane + edge state: predict with the ego motion of the cycle, comma lane report, pod lane lines (image -> ground through the
      online plane -> candidates -> association), pod-visibility miss ageing, coupling 1 (lane direction -> rectangle heading)
  outputs: tracks, lane / edge boundaries at fixed stations, per-side zone state with probability and an explicit unknown.

Not carried over from the research (see README of the work package): lane -> road-plane coupling 2 and cars -> lane
coupling 3 (both off in the configuration of record, E39 / E46), the lidar-truth stand-ins, and any lens model other
than the pinhole `K` the research code uses.
"""
# ruff: noqa: C408  (dict(...) calls kept as in the research code)
import copy
import math
from collections import defaultdict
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
from .rect_tracker import RectTracker
from .tracker import CONFIRMED, TENTATIVE
from .types import (CYCLE_REF_S, GAP_RESET_S, CameraCalib, CameraFrame, Health, LaneBoundaryOut, Measurements, SideZoneOut, TrackerConfig,
                    TrackerOutput, TrackOut)
from .views import CamView, make_fov_fn, make_vis_fn
from .zone import SideZone

MAX_CAMERAS = 8                    # PT_MAX_CAMERAS of the native core: set_camera refuses a ninth camera
RECT_GATE_M, RECT_GATE_REL = 4.0, 0.3     # publish-time gate P: the association pre-gate of record (RectTrackerConfig.pre_m / pre_rel), not tuned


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

  def _new_maps(self):
    """lane and edge maps (unknown) and zone states (hold timers cleared)."""
    cfg = self.cfg
    L = cfg.lane
    self.lm = MapR(KEYS, NOMINAL, L.confirm, L.q_miss, lane_change=True, spacing=L.spacing, carry=L.carry,
                   max_gap=L.lane_max_gap, max_extrap=L.lane_max_extrap)
    self.em = MapR(EKEYS, E_NOM, L.confirm, L.q_miss, spacing=L.spacing, carry=L.carry,
                   max_gap=L.edge_max_gap, max_extrap=L.edge_max_extrap) if L.edges else None
    self.zones = {sd: SideZone(sd, cfg.zone) for sd in SIDES}
    self._t_hold = dict.fromkeys(SIDES)       # per side: the newest hold time (reference time) given to the zone, monotone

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
    return g, MM.select_meas(meas)

  # ---------------------------------------------------------------- one cycle
  def step(self, t, meas, ego):
    """One tracker cycle ending at time t.  meas: `Measurements` (the camera frames not yet consumed; every frame time
    <= t); ego: new `EgoSample`s since the last call (must cover the frame times and t).  -> `TrackerOutput`.
    ValueError (nothing changed) when t is not finite or not after the previous cycle (docs/POD_TRACKER_TIMING.md F.2).
    A step that follows the previous cycle by more than one cycle (product: `frame_dt` None) is run as the cycles it spans, without
    measurements, up to its own (E.3); beyond GAP_RESET_S the tracker restarts."""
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
    cfg = self.cfg
    st = self.st
    if self.t_start is None:
      self.t_start = t
    frames = sorted(meas.frames, key=lambda f: f.t)
    t_start = frames[0].t if frames else t
    t_c0 = self.t_cycle
    done = []                                           # (frame, geometry, calibration, extrinsics) of this cycle
    for f in frames:
      calib = self.cams.get(f.cam)
      last = self.last_frame.get(f.cam)
      if (calib is None or not self.ego.ready() or (self.t_prev is not None and f.t < self.t_prev)
              or (t_c0 is not None and f.t <= t_c0) or f.t > t + 1e-6 or (last is not None and f.t <= last[0])):
        st['frames_refused'] += 1       # unknown camera, no ego motion yet, older than (or at) the previous cycle end, after this cycle's end,
        continue                        # or not after this camera's previous frame (F.2)
      T = calib.T_cam_to_vehicle if f.T_cam_to_vehicle is None else np.asarray(f.T_cam_to_vehicle, float).reshape(3, 4)
      g, ml = self._measurements(f, calib, T)
      ego_m = self.ego.motion(self.t_prev, f.t) if self.t_prev is not None else EgoMotion(0, 0, 0, 0)
      self.tracker.predict(f.t, ego_m)
      self.tracker.geom = g
      self.tracker.update(ml, f.cam)
      self.t_prev = f.t
      self.last_frame[f.cam] = (f.t, T)
      st['detections_in'] += len(ml)
      done.append((f, g, calib, T))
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
    delivered = {f.cam for f, *_ in done}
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
    self.tracker.end_frame(dt_frame, t_start)
    # ---------------- lane + edge state
    L = cfg.lane
    if self.ego.ready():
      if self.t_lane is not None:
        D = np.linalg.inv(self.ego.T(self.t_lane)) @ Tend
        mv = (float(D[0, 2]), float(D[1, 2]), math.atan2(D[1, 0], D[0, 0]))
        self.lm.predict(*mv, dt=dt_frame)
        if self.em is not None:
          self.em.predict(*mv, dt=dt_frame)
      self.t_lane = t
    if meas.comma_lanes is not None:
      msg = dict(laneLines=meas.comma_lanes.lane_lines, laneLineProbs=meas.comma_lanes.probs, laneLineStds=meas.comma_lanes.stds)
      for key, (xs, ys, sg) in comma_consume(msg, L).items():
        st['comma_station_updates'] += self.lm.update(key, xs, ys, sg)
    DF = DetFrame(L)
    for f, g, calib, _T in done:
      if f.lanes is None:
        continue
      D_ = Tei @ self.ego.T(f.t)
      pieces = {'lane': [(ln.pts, ln.score) for ln in f.lanes if ln.kind == 0], 'edge': [(ln.pts, ln.score) for ln in f.lanes if ln.kind == 1]}
      ego_row = 1e9 if calib.ego_mask_row is None else calib.ego_mask_row
      for kind, Ls in project_lines(pieces, g, D_, ego_row, L).items():
        for X in Ls:
          DF.add(kind, X)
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
    # ---------------- outputs
    self.cycle += 1
    self.t_cycle = t
    return self._output(t, t_start, meas, len(done))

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

  def _output(self, t, t_start, meas, n_frames):
    cfg = self.cfg
    tr = self.tracker
    ref, self._out_ref = self._out_ref, None
    lead, clamped = CP.lead_of(t, ref)
    if clamped:
      tr.stats['comp_clamped'] += 1
    if lead > 0.0:
      outs_c, tracks_c = self._build_tracks(t_start, count=False)       # at the core's time: the lane state is there too, and `comp` is the difference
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
        outs, tracks = self._build_tracks(t_start, count=True)
      finally:
        tr.tracks = real
      # `comp` = published minus core time of the SAME source: the core-time record is rebuilt with the published record's rectangle-withheld flag
      # (a rectangle the gate withholds at one time and not at the other must not turn the difference into rectangle-minus-point)
      _, tracks_f = self._build_tracks(t_start, count=False, force={tk.id: tk.rect_withheld for tk in tracks})
      core = {tk.id: tk for tk in tracks_f}
      for tk in tracks:
        c = core.get(tk.id)
        if c is not None:
          tk.comp = (float(tk.x - c.x), float(tk.y - c.y), float((tk.heading - c.heading + math.pi) % (2 * math.pi) - math.pi))
    else:
      outs, tracks = self._build_tracks(t_start, count=True)
      outs_c = outs
    alive = [(t_.id, t_.state, round(t_.p, 3), float(t_.kf.x[0]), float(t_.kf.x[1]), t_.cls) for t_ in tr.tracks]
    snap = self.lm.snapshot()
    esnap = self.em.snapshot() if self.em is not None else None
    lz = {sd: lane_zone(snap, outs_c, sd, cfg.zone) for sd in SIDES}
    zones, zraw = {}, {}
    for sd, name in SIDES.items():
      th = None
      if ref is not None:                 # the hold timer runs in reference time, monotone per side (a reference that steps back does not shorten a hold)
        th = t + lead
        if self._t_hold[sd] is not None and th < self._t_hold[sd]:
          th = self._t_hold[sd]
        self._t_hold[sd] = th
      z = self.zones[sd].update(t, self.t_start, outs, meas.unknown.get(name), t_hold=th)
      zraw[sd] = z
      zones[name] = SideZoneOut(side=name, state=z['state'], p_occupied=z['p'], raw_on=z['raw_on'], occupying_ids=tuple(z['ids']),
                                unknown_reason=z['unknown_reason'], lane_mode=lz[sd]['mode'], lane_occupied=bool(lz[sd]['occ']))
    lanes = [self._boundary(self.lm, k) for k in KEYS]
    edges = [self._boundary(self.em, k) for k in EKEYS] if self.em is not None else []
    stats = {k: float(v) for k, v in tr.stats.items()}
    for k, v in self.lm.stats.items():
      stats['lane_' + k] = float(v)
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
                         t_ref=None if ref is None else t + lead, lead_s=lead)

  def _build_tracks(self, t_start, count, force=None):
    """the published records of the tracker's CURRENT track list -> (outs, tracks); `count`: the publish-time gate P's counter is advanced (the
    published build only, not the core-time build that `comp` is measured against)."""
    tr = self.tracker
    byid = {t_.id: t_ for t_ in tr.tracks}
    outs, tracks = [], []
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
                 P2=np.asarray(o['P'])[:2, :2].copy(), long=bool(getattr(t_, 'long', False)))
      outs.append(rec)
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
    return outs, tracks

  @staticmethod
  def _boundary(state, key):
    return LaneBoundaryOut(key=key, x=state.XS.copy(), y=state.y[key].copy(), var=state.var[key].copy(), known=state.var[key] < KNOWN_VAR)


__all__ = ['CONFIRMED', 'TENTATIVE', 'CameraCalib', 'CameraFrame', 'LaneMapState', 'PodTracker', 'kp_box']
