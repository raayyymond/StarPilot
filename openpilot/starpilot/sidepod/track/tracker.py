"""Multi-object tracker on the driving plane with object permanence.  Extracted from npu/track/tracker.py (the only
change: the track id counter is per tracker instance, not a class attribute shared by the process).

Per measurement batch (one camera image at its own timestamp):
  1. predict every track to the batch time with the ego motion (kalman.KF.predict)
  2. association, ByteTrack-style two passes, greedy on a cost matrix:
       pass 1: detections with score >= HIGH against all tracks
       pass 2: detections with LOW <= score < HIGH against the confirmed / coasting tracks left over (never start tracks)
     gate: Mahalanobis d2 on the plane (chi2 2 dof) AND the implied acceleration below ACC_GATE x the class limit
     AND compatible class; cost = d2 + IOU_W * (1 - IoU) with the track's last box in this camera.
  3. update matched tracks; unmatched high-score detections start tentative tracks (unless they fall inside the gate
     of an existing track: then they are a second view of it)
  4. bookkeeping: tentative -> confirmed after N_CONFIRM hits; confirmed tracks that miss are COASTING: they keep
     moving with the motion model, their covariance grows and their existence probability decays with a time
     constant that depends on range and on whether the track is in view / occluded / beside the car between the
     camera views.  Deleted only when existence < P_DELETE, the position sigma explodes, or it leaves the plausible
     zone.
"""
# ruff: noqa: C408  (dict(...) calls kept as in the research code)
import math
from bisect import bisect_right

import numpy as np

from .kalman import ACC_LIMITS, KF, solve2

TENTATIVE, CONFIRMED, COASTING = 'tentative', 'confirmed', 'coasting'
XPOD_EDGES_M = (5.0, 10.0, 15.0, 25.0)       # range bins of the cross-pod residual: [0,5) [5,10) [10,15) [15,25) [25,inf) m
CLASS_GROUP = {0: 'veh', 1: 'veh', 2: 'two', 4: 'two', 3: 'ped'}
MAX_TRACKS = 128                   # PT_MAX_TRACKS of the native core (podtrack.h): alive tracks; a start beyond it is refused and counted
BOX_W = 0.5                        # image-box velocity smoothing: weight of the new value at every hit of the same camera (constant, docs/POD_TRACKER_TIMING.md B)


class Params:
  HIGH = 0.45            # first-pass / track-start score
  LOW = 0.15             # second pass (existing tracks only)
  GATE_D2 = 13.8         # chi2 2 dof 99.9 %
  GATE_D2_LOW = 9.21     # 99 % for low-score detections
  GATE_COAST = 13.8      # gate for coasting tracks (re-acquisition), both passes
  BIAS_STATE = False     # per-track plane-bias state (False: drop it, e.g. with the shared online plane)
  BIAS_AS_WHITE = False  # without the bias state: add the residual plane error to R (True) or ignore it
  V0_EGO_FRAC = 0.5      # prior absolute velocity of a new track = this x the ego velocity ...
  SIG_V0 = (14.0, 3.0)   # ... with this std (along x, along y), m/s
  Q_OBS = 0.5            # process-noise scale while the track was updated in the previous frame (velocity lag)
  IOU_RESCUE = 0.5       # IoU that admits a pair up to 2x the plane gate
  IOU_W = 4.0
  ACC_GATE = 1.5         # x class acceleration limit
  N_CONFIRM = 3          # hits in distinct frames
  N_CONFIRM_VEH = None   # vehicle tracks: hits needed instead of N_CONFIRM ...
  N_CONFIRM_VEH_BELOW = 1.01   # ... only while the track's best score is below this
  TENT_MAX_MISS = 2
  P_INIT = 0.5
  P_HIT = 0.6            # existence on a hit: p <- 1 - (1 - p) * (1 - P_HIT)
  P_DELETE = 0.15
  P_OUTPUT = 0.3         # existence needed to publish a coasting track
  # existence decay time constants (s) while missed
  TAU_INVIEW = ((10.0, 3.0), (25.0, 1.5), (1e9, 0.8))     # (max range, tau) in view and not occluded
  TAU_OCCLUDED = 3.0
  TAU_BESIDE = 6.0       # in the near zone beside the car, out of every camera view
  TAU_OUTVIEW = 0.6      # elsewhere out of view
  BESIDE = (-8.0, 8.0, 7.0)   # x min, x max, |y| max of the zone beside the car (vehicle frame)
  MAX_RANGE = 90.0
  SIG_DELETE_ABS = 4.0   # m: position sigma (major axis) that deletes a coasting track ...
  SIG_DELETE_REL = 0.25  # ... or this fraction of the range, whichever is larger
  DUP_D2 = 6.0           # unmatched detection inside this gate of a track = duplicate view, no new track
  MERGE_D2 = 3.0         # two tracks this close (position + velocity) for MERGE_HOLD_S seconds are merged
  MERGE_N = 3            # research: ... for this many consecutive batches.  Kept for the C ABI; no longer used (a batch count depends on how
                         # many camera frames arrive, docs/POD_TRACKER_NOISE.md S6): the research 3 batches span >= 37.3 ms, 2 span <= 21.6 ms
  MERGE_HOLD_S = 0.030   # agreement without a break that merges two tracks (s)
  POS_FLOOR = 0.0        # filter-internal position sigma floor
  # published covariance (the filter's own covariance stays tight for association, which keeps identities; the
  # published one adds what the white-noise model misses):
  OUT_POS_FLOOR = 0.55   # published position sigma >= this fraction of the last per-frame measurement sigma
  OUT_VEL_SCALE = 1.25   # published velocity sigma = this x the filter's


# The floor above reads ONE picture's noise: a box whose ground point is near the horizon has hundreds of metres of it, which the filter rightly ignores.
# The floor takes no more than this, so that one such box cannot push the published variance over the sanity limit (zone.POS_VAR_MAX).
OUT_FLOOR_MAX_M = 100.0


def box_iou(a, b):
  x1, y1 = max(a[0], b[0]), max(a[1], b[1])
  x2, y2 = min(a[2], b[2]), min(a[3], b[3])
  i = max(0.0, x2 - x1) * max(0.0, y2 - y1)
  u = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - i
  return i / u if u > 0 else 0.0


class Track:
  def __init__(self, tid, m, t, ego_v, P):
    self.id = tid
    # prior absolute velocity: the ego velocity (traffic moves with you), wide along x (parked .. overtaking)
    self.kf = KF(m['zv'], m['Rv'], m['hb'], m['cls'], v0=P.V0_EGO_FRAC * np.array(ego_v), sig_v0=P.SIG_V0)
    self.kf.src = m['cam']
    self.cls_votes = {}
    self.vote(m['cls'], m['score'])
    self.state = TENTATIVE
    self.hits, self.miss, self.age = 1, 0, 0
    self.t_update = t
    self.t_merged = -math.inf   # newest sighting taken over from a track merged into this one (the zone's "last seen")
    self.t_first = t
    self.p = P.P_INIT
    self.boxes = {m['cam']: (t, list(m['box']), None)}   # per camera: (time, box, box velocity px/s)
    self.score = m['score']
    self.max_score = m['score']
    self.yaw = None
    self.merge_t = {}        # other track id -> time since which the pair agrees without a break
    self.tent_age = 0        # cycles in which the track's age counted (see end_frame)
    self.n_meas = 1
    self.last_kind = m['kind']
    self.flags = dict(in_view=True, occluded=False)
    self.hit_frames = set()
    self.R_last = m['Rv']

  def vote(self, c, s):
    self.cls_votes[c] = self.cls_votes.get(c, 0.0) + s

  @property
  def cls(self):
    return max(self.cls_votes, key=self.cls_votes.get)

  def sig_major(self):
    P = self.kf.P[:2, :2]
    tr, det = P[0, 0] + P[1, 1], P[0, 0] * P[1, 1] - P[0, 1] ** 2
    return math.sqrt(max(0.0, tr / 2 + math.sqrt(max(0.0, tr * tr / 4 - det))))


class Tracker:
  def __init__(self, params=None, fov_fn=None):
    """fov_fn(p_vehicle (2,)) -> bool: is the point in any camera view (used for the existence decay)."""
    self.P = params or Params()
    self.tracks = []
    self.t = None
    self.fov_fn = fov_fn
    self.fov_cycle_fn = None   # fov of the cameras that delivered a frame in this cycle (None: every camera did)
    self.ego_v, self.yaw_rate = np.zeros(2), 0.0
    self.frame = 0
    self.deleted = []       # (track id, time, reason, state, x, y, p_exist, n_meas): diagnostics
    self.distinct = set()   # track id pairs updated from the same image: never merged
    self.groups = {}        # camera name -> camera group (pod); a camera without an entry is in group 0 (docs/POD_TRACKER_TIMING.md D)
    self._next_id = 1
    self.id_queue = []      # replay (per-frame path): the ids the replayed frame gave its new tracks the first time, in creation order
    self.created = []       # ids of the tracks started since the caller cleared it
    self.dropped_tracks = 0  # starts refused because MAX_TRACKS tracks were alive (native `dropped_tracks`)

  def restart(self, reason):
    """every track retired (logged with `reason`; ids are never reused), the filter clock and the per-cycle state cleared; statistics, the
    id counter, groups and the diagnostics log stay."""
    for tr in self.tracks:
      self._log_del(tr, reason)
    self.tracks = []
    self.t = None
    self.ego_v, self.yaw_rate = np.zeros(2), 0.0
    self.frame = 0
    self.distinct = set()

  # ---------------------------------------------------------------- prediction
  def predict(self, t, ego):
    """ego: kalman.EgoMotion from self.t to t (dt may be 0)."""
    if self.t is not None and ego.dt > 0:
      for tr in self.tracks:
        tr.kf.q_scale = self.P.Q_OBS if (self.frame - 1 in tr.hit_frames or self.frame in tr.hit_frames) else 1.0
        tr.kf.predict(ego)
    self.t = t
    self.ego_v, self.yaw_rate = ego.velocity()

  # ---------------------------------------------------------------- association
  def _class_ok(self, tr, c):
    return CLASS_GROUP.get(tr.cls, 'veh') == CLASS_GROUP.get(c, 'veh') or tr.cls_votes.get(c, 0) > 0.5

  def _cost(self, tr, m, gate):
    kf = tr.kf
    if tr.state == COASTING:   # re-acquisition after a gap: the coasted prediction is less certain than P says
      gate = max(gate, self.P.GATE_COAST)
    same = kf.src == m['cam']
    y = m['zv'] - kf.x[:2] - (m['hb'] * kf.x[4] if same else 0.0)
    S = kf.P[:2, :2] + (m['Rv'] if same else m['Rtot'])
    if y @ y > 2.0 * gate * (S[0, 0] + S[1, 1]):   # cheap pre-gate: d2 >= |y|^2 / trace(S)
      return None
    if same:   # the bias column couples the innovation with the bias state
      H = np.zeros((2, 5))
      H[0, 0] = H[1, 1] = 1.0
      H[:, 4] = m['hb']
      S = H @ kf.P @ H.T + m['Rv']
    d2 = float(y @ solve2(S, y))
    iou = 0.0
    b = tr.boxes.get(m['cam'])
    if b is not None and self.t - b[0] < 0.5:
      pb = b[1] if b[2] is None else [b[1][k] + b[2][k] * (self.t - b[0]) for k in range(4)]
      iou = box_iou(pb, m['box'])
    # young tracks (velocity still uncertain) lean on image overlap: the plane prediction can be off by metres
    sv = math.sqrt(kf.P[2, 2] + kf.P[3, 3])
    iou_w = self.P.IOU_W * (1.0 + min(2.0, sv / 2.0))
    if d2 > gate and not (iou >= self.P.IOU_RESCUE and d2 < 2 * gate):
      return None
    lim = ACC_LIMITS.get(tr.cls, (4.0, 3.0))[0]
    if tr.state != TENTATIVE and kf.implied_accel(m['zv'], m['Rtot'], np.zeros(2), self.t - tr.t_update) > self.P.ACC_GATE * lim:
      return None
    return d2 + iou_w * (1.0 - iou) - (2.0 if tr.state != TENTATIVE else 0.0)

  def _greedy(self, tracks, meas, gate):
    pairs = []
    for i, tr in enumerate(tracks):
      for j, m in enumerate(meas):
        if not self._class_ok(tr, m['cls']):
          continue
        c = self._cost(tr, m, gate)
        if c is not None:
          pairs.append((c, i, j))
    pairs.sort()
    ut, um, out = set(), set(), []
    for _c, i, j in pairs:
      if i in ut or j in um:
        continue
      ut.add(i)
      um.add(j)
      out.append((tracks[i], meas[j]))
    return out, [m for j, m in enumerate(meas) if j not in um]

  def _xpod(self, tr, m):
    """cross-pod residual (S5 item 3, docs/POD_TRACKER_LATENCY_ONE_STATE.md 7.6): the innovation of a measurement of one pod on an established track last
    updated by the OTHER pod, per range bin of the track, counted as `xpod_n_<bin>` (updates) and `xpod_r_<bin>` (sum of the component along the line of
    sight from the vehicle origin, m, counted + when the measuring pod has the higher group number than the pod that updated the track and - in the
    other direction, so the two directions add instead of cancelling: the mean is the radial offset between the two pods).  A persistent non-zero mean is the calibration difference of the two pods.  Statistics only: nothing is changed."""
    g_new, g_old = self.groups.get(m['cam'], 0), self.groups.get(tr.kf.src, 0)
    if getattr(self, 'stats', None) is None or tr.state == TENTATIVE or g_new == g_old:
      return
    x = tr.kf.x[:2]
    r = math.hypot(float(x[0]), float(x[1]))
    if r < 1e-6:
      return
    b = bisect_right(XPOD_EDGES_M, r)
    self.stats[f'xpod_n_{b}'] += 1
    self.stats[f'xpod_r_{b}'] += (1.0 if g_new > g_old else -1.0) * float((m['zv'] - x) @ x) / r      # signed: + = the higher-numbered pod reads farther out

  # ---------------------------------------------------------------- one measurement batch
  def update(self, meas, cam):
    """meas: list of dict(zv (2,), Rv (2,2) vehicle frame, score, cls, box, cam, kind, yaw_v or None)."""
    P = self.P
    if not P.BIAS_STATE:   # no per-track plane bias: the residual plane error is per-frame noise or ignored
      z2 = np.zeros(2)
      meas = [dict(m, hb=z2, Rv=m['Rtot'] if P.BIAS_AS_WHITE else m['Rv']) for m in meas]
    hi = [m for m in meas if m['score'] >= P.HIGH]
    lo = [m for m in meas if P.LOW <= m['score'] < P.HIGH]
    matched, rest_hi = self._greedy(self.tracks, hi, P.GATE_D2)
    used = {id(tr) for tr, _ in matched}
    old = [tr for tr in self.tracks if id(tr) not in used and tr.state != TENTATIVE]
    m2, _ = self._greedy(old, lo, P.GATE_D2_LOW)
    matched += m2
    for tr, m in matched:
      self._xpod(tr, m)
      if tr.kf.src != m['cam']:
        tr.kf.reset_bias()
        tr.kf.src = m['cam']
      tr.kf.update(m['zv'], m['Rv'], m['hb'], floor=P.POS_FLOOR)
      tr.R_last = m['Rv']
      tr.vote(m['cls'], m['score'])
      tr.hits += 1
      tr.miss = 0
      tr.t_update = self.t
      ob = tr.boxes.get(cam)
      bv = None
      if ob is not None and 0.0 < self.t - ob[0] < 0.35:
        bv = [(m['box'][k] - ob[1][k]) / (self.t - ob[0]) for k in range(4)]
        if ob[2] is not None:      # constant weight per hit
          w = BOX_W
          bv = [w * bv[k] + (1.0 - w) * ob[2][k] for k in range(4)]
      tr.boxes[cam] = (self.t, list(m['box']), bv)
      tr.score = m['score']
      tr.n_meas += 1
      tr.last_kind = m['kind']
      if m.get('yaw_v') is not None:
        tr.yaw = m['yaw_v']
      tr.p = 1.0 - (1.0 - tr.p) * (1.0 - P.P_HIT)
      tr.hit_frames.add(self.frame)
      tr.max_score = max(tr.max_score, m['score'])
      if tr.state == TENTATIVE and len(tr.hit_frames) >= self._n_confirm(tr):
        tr.state = CONFIRMED
      elif tr.state == COASTING:
        tr.state = CONFIRMED
    # a detection inside the gate of a track that ANOTHER camera updated in this frame (and this image did not)
    # is a second view of it; tracks updated by this image are other objects (the detector's NMS separated them)
    upd = [tr for tr, _ in matched]
    for i in range(len(upd)):
      for j in range(i + 1, len(upd)):
        self.distinct.add((min(upd[i].id, upd[j].id), max(upd[i].id, upd[j].id)))
    free = [tr for tr in self.tracks if id(tr) not in {id(t) for t in upd} and self.frame in tr.hit_frames]
    for m in rest_hi:
      if any(tr.kf.mahalanobis(m['zv'], m['Rtot'], np.zeros(2)) < P.DUP_D2 for tr in free):
        continue
      if len(self.tracks) >= MAX_TRACKS:      # the native core's fixed track table is full: no start, no id used (rect_tracker.cpp tracker_update)
        self.dropped_tracks += 1
        continue
      if self.id_queue:
        nid = self.id_queue.pop(0)
      else:
        nid = self._next_id
        self._next_id += 1
      self.created.append(nid)
      nt = Track(nid, m, self.t, self.ego_v, P)
      nt.hit_frames.add(self.frame)
      for t in upd:
        self.distinct.add((t.id, nt.id))
      self.tracks.append(nt)
    self._merge(cam)

  def end_frame(self, dt_frame, t_frame_start, bin=None):
    """called once per frame after all camera batches: misses, existence decay, deletion.
    bin (per-frame timing, docs/POD_TRACKER_LATENCY_ONE_STATE.md 2.1): the number of the 0.1 s bin of measurement time that is closed; "hit in this
    cycle" is then "the bin is in hit_frames" (the frames entered their hits in the bin of their own time) and `frame` is the number of the newest
    bin that got a hit (set by the caller), not a cycle count.  None: the cycle path, unchanged."""
    P = self.P
    if bin is None:
      self.frame += 1

    def hit(tr):
      return tr.t_update >= t_frame_start - 1e-6 if bin is None else bin in tr.hit_frames
    keep = []
    confirmed = [tr for tr in self.tracks if tr.state == CONFIRMED and hit(tr)]
    for tr in self.tracks:
      tr.age += 1
      # a tentative track is charged a miss / an age cycle only when the cycle could have shown it: not when it lies in the view of a camera
      # that delivered no frame in this cycle (and of no camera that did).  Every camera delivering (research): always.
      evid = self._evidence(tr.kf.x[:2])
      if evid:
        tr.tent_age += 1
      if not hit(tr):
        if tr.state == TENTATIVE:
          if evid:
            tr.miss += 1
            if tr.miss >= P.TENT_MAX_MISS:
              self._log_del(tr, 'tentative_miss')
              continue
        else:
          tr.miss += 1
          tr.state = COASTING
          tr.p *= math.exp(-dt_frame / self._tau(tr, confirmed))
      if tr.state == TENTATIVE and tr.tent_age > self._n_confirm(tr) + 3:
        self._log_del(tr, 'tentative_age')
        continue
      p = tr.kf.x[:2]
      r = math.hypot(*p)
      if tr.p < P.P_DELETE:
        self._log_del(tr, 'existence')
        continue
      if r > P.MAX_RANGE:
        self._log_del(tr, 'range')
        continue
      if tr.state == COASTING and tr.sig_major() > max(P.SIG_DELETE_ABS, P.SIG_DELETE_REL * r):
        self._log_del(tr, 'sigma')
        continue
      if len(tr.hit_frames) > 16 and tr.state != TENTATIVE:
        # long-lived track: only the last frames matter (q_scale looks at frame - 1 and frame; the hit count is used
        # for tentative tracks, which are at most N_CONFIRM + 3 frames old).  Bounds memory for a daemon.
        tr.hit_frames = {f for f in tr.hit_frames if f >= self.frame - 8}
      keep.append(tr)
    self.tracks = keep
    alive = {tr.id for tr in self.tracks}
    self.distinct = {d for d in self.distinct if d[0] in alive and d[1] in alive}

  def retire_source(self, cam):
    """RESEAT / removal of camera `cam` (POD_TRACKER_HANDOVER.md 3.2, rules 1 and 2): tracks whose last update came from it are
    deleted (reason 'reseat'; ids are never reused); the image-box entry of `cam` is deleted on every other track.  -> number retired."""
    keep, n = [], 0
    for tr in self.tracks:
      if tr.kf.src == cam:
        self._log_del(tr, 'reseat')
        n += 1
      else:
        tr.boxes.pop(cam, None)
        keep.append(tr)
    self.tracks = keep
    return n

  def _n_confirm(self, tr):
    """hits needed to confirm: N_CONFIRM, or N_CONFIRM_VEH for a vehicle track whose best score is below
    N_CONFIRM_VEH_BELOW (off while None)."""
    P = self.P
    if P.N_CONFIRM_VEH is not None and CLASS_GROUP.get(tr.cls, 'veh') == 'veh' and tr.max_score < P.N_CONFIRM_VEH_BELOW:
      return P.N_CONFIRM_VEH
    return P.N_CONFIRM

  def _log_del(self, tr, reason):
    self.deleted.append((tr.id, self.t, reason, tr.state, float(tr.kf.x[0]), float(tr.kf.x[1]), tr.p, tr.n_meas, dict(tr.flags)))
    if len(self.deleted) > 4096:       # diagnostics only: bounded for a daemon that runs for hours
      del self.deleted[:2048]

  def _evidence(self, p):
    """could the cameras that delivered a frame in this cycle have shown a track at p?  False only when p is in the view of a camera that
    delivered nothing in this cycle (frame lost, link hold) and in the view of none that did."""
    if self.fov_cycle_fn is None or self.fov_fn is None:
      return True
    return bool(self.fov_cycle_fn(p)) or not self.fov_fn(p)

  def _tau(self, tr, confirmed):
    P = self.P
    p = tr.kf.x[:2]
    r = math.hypot(*p)
    in_view = self.fov_fn(p) if self.fov_fn else True
    unseen = in_view and not self._evidence(p)      # in the view of a camera that delivered nothing in this cycle: could not be observed
    occl = unseen
    if in_view and not unseen:
      b = math.atan2(p[1], p[0])
      for o in confirmed:
        q = o.kf.x[:2]
        ro = math.hypot(*q)
        if o is tr or ro > r - 2.0:
          continue
        half = math.atan2(1.2, ro) + math.atan2(1.0, r)
        db = abs((math.atan2(q[1], q[0]) - b + math.pi) % (2 * math.pi) - math.pi)
        if db < half:
          occl = True
          break
    tr.flags = dict(in_view=in_view, occluded=occl)
    bx0, bx1, by = P.BESIDE
    if not in_view:
      return P.TAU_BESIDE if (bx0 <= p[0] <= bx1 and abs(p[1]) <= by) else P.TAU_OUTVIEW
    if occl:
      return P.TAU_OCCLUDED
    for rmax, tau in P.TAU_INVIEW:
      if r < rmax:
        return tau
    return P.TAU_INVIEW[-1][1]

  def _merge(self, cam=None):
    """Two tracks that were never updated from the same image and agree in position and velocity for MERGE_HOLD_S seconds without a break
    are one object seen twice (e.g. started from two cameras): keep the confirmed / older.  (Research: 3 consecutive batches.)
    Camera groups (docs/POD_TRACKER_TIMING.md D): a pair is examined only by an image of a group that last updated one of the two tracks (`kf.src`);
    an image of a pod that observes neither can neither start, complete nor break a hold.  One group (research, replay): every image examines every pair."""
    ts = self.tracks
    drop = set()
    g = self.groups.get(cam, 0)
    for i in range(len(ts)):
      for j in range(i + 1, len(ts)):
        a, b = ts[i], ts[j]
        if id(a) in drop or id(b) in drop or (min(a.id, b.id), max(a.id, b.id)) in self.distinct:
          continue
        if g != self.groups.get(a.kf.src, 0) and g != self.groups.get(b.kf.src, 0):
          continue
        y = a.kf.x[:4] - b.kf.x[:4]
        if y[0] * y[0] + y[1] * y[1] > 9.0 * (a.kf.P[0, 0] + a.kf.P[1, 1] + b.kf.P[0, 0] + b.kf.P[1, 1]):
          a.merge_t.pop(b.id, None)
          continue
        S = a.kf.P[:4, :4] + b.kf.P[:4, :4]
        d2 = float(y @ np.linalg.solve(S, y))
        if d2 < self.P.MERGE_D2 * 2:  # 4 dof
          t0 = a.merge_t.setdefault(b.id, self.t)
          if self.t - t0 >= self.P.MERGE_HOLD_S:
            ka = (a.state != TENTATIVE, -a.t_first)
            kb = (b.state != TENTATIVE, -b.t_first)
            keep, gone = (a, b) if ka >= kb else (b, a)
            keep.hit_frames |= gone.hit_frames
            keep.p = max(keep.p, gone.p)
            keep.t_merged = max(keep.t_merged, gone.t_merged, gone.t_update)
            drop.add(id(gone))
            self._log_del(gone, f'merged_into_{keep.id}')
        else:
          a.merge_t.pop(b.id, None)
    if drop:
      self.tracks = [t for t in self.tracks if id(t) not in drop]

  # ---------------------------------------------------------------- output
  def published_cov(self, tr):
    P4 = tr.kf.P[:4, :4].copy()
    k = self.P.OUT_VEL_SCALE
    P4[2:, :] *= k
    P4[:, 2:] *= k
    f = self.P.OUT_POS_FLOOR
    if f > 0:
      ev, V = np.linalg.eigh(tr.R_last)
      for i in range(2):
        u = V[:, i]
        need = min(f * f * ev[i], OUT_FLOOR_MAX_M ** 2) - u @ P4[:2, :2] @ u
        if need > 0:
          P4[:2, :2] += need * np.outer(u, u)
    return P4

  def outputs(self, include_tentative=False):
    out = []
    for tr in self.tracks:
      if tr.state == TENTATIVE and not include_tentative:
        continue
      if tr.state == COASTING and tr.p < self.P.P_OUTPUT:
        continue
      kf = tr.kf
      P4 = self.published_cov(tr)
      r, sr, rd, srd, ttc, sttc = kf.range_rate(self.ego_v, self.yaw_rate, P4=P4)
      out.append(dict(id=tr.id, state=tr.state, cls=tr.cls, p_exist=round(tr.p, 3),
                      x=kf.x[:4].copy(), P=P4, P_filter=kf.P[:4, :4].copy(), bias=float(kf.x[4]), v_rel=kf.relative(self.ego_v, self.yaw_rate),
                      range=r, sig_range=sr, range_rate=rd, sig_range_rate=srd, ttc=ttc, sig_ttc=sttc,
                      yaw=tr.yaw, age=tr.age, hits=tr.hits, miss=tr.miss, n_meas=tr.n_meas,
                      in_view=tr.flags['in_view'], occluded=tr.flags['occluded']))
    return out
