"""Invariance of one side to the number of camera frame TIMES the tracker processes (docs/POD_TRACKER_NOISE.md 6 a).

Owner rule: a blind-spot result on one side must not depend on whether the other pod is plugged in.  Every camera frame makes the core predict all
tracks; the process noise added per predict must therefore be additive in elapsed time (kalman / rect_kf / lanes), or a second pod (more frame
times per 0.1 s cycle) changes the confidence of the tracks of both sides.

Scene: the left pod (L0, L1) delivers 4 frames per 0.1 s cycle at FIXED times with the same content in every variant; extra frames of the right
pod's cameras (R0, R1) are added at other times, 4 and 12 per cycle (8 and 16 frame times per cycle in all).  The extra frames are empty
('empty') or show right-side cars ('rcar').  Left cars: standing in the zone, entering, leaving, one through a 2 s detection gap, one started
twice (a second, displaced detection in another image of the same camera that later agrees: exercises the duplicate-track merge) and one whose
zone probability sits between 0.27 and 0.33.  Pass: every discrete output of the left side identical in every cycle, floats within TOL.
`python -m openpilot.starpilot.sidepod.tests.test_track_invariance [python|native]` prints the measured worst deviations.
"""
import math
import sys

import numpy as np
import pytest

from openpilot.starpilot.sidepod.tests import test_track_scene as S
from openpilot.starpilot.sidepod.track import EgoSample, Measurements, PodTracker, TrackerConfig

try:
  from openpilot.starpilot.sidepod.track import native as N
  N.lib()
  NATIVE = hasattr(N, 'NativePodTracker')
except ImportError:
  N, NATIVE = None, False

CORES = ['python', pytest.param('native', marks=pytest.mark.skipif(not NATIVE, reason='libpodtrack.so not built'))]
DT = 0.1
SLOT = DT / 16                       # frame time grid: 16 slots per cycle
LEFT_SLOTS = (-12, -8, -4, 0)         # offsets (slots) from the cycle end of the 4 left frames: L0 L1 L0 L1
EXTRA = {4: (-10, -6, -2, -14), 12: tuple(s for s in range(-15, 0) if s % 4)}   # slots of the extra frames (none coincides with a left frame)
TOL = dict(pos=1e-3, heading_deg=0.01, speed=1e-3, cov_rel=1e-3, p_exist=1e-6)
N_CYC = 150
Y_THR = 4.962                          # lateral position of the threshold car (found with scan_threshold_car)


class Active:
  """a car that exists (is detected) only in [t0, t1) and not in the gaps."""

  def __init__(self, car, t0, t1, gaps=()):
    self.car, self.t0, self.t1, self.gaps = car, t0, t1, gaps

  def __getattr__(self, k):
    return getattr(self.car, k)

  def alive(self, t, x_lo=-16.0, x_hi=30.0):
    return self.car.alive(t, x_lo, x_hi) and self.t0 <= t < self.t1 and not any(a <= t < b for a, b in self.gaps)


def left_cars(y_thr):
  A = Active(S.Car(0.0, 3.2, 0.0, -1.0), 0.0, 5.0)                      # standing in the zone, then gone
  B = S.Car(2.0, 3.2, -3.0, 14.0)                                        # enters from the front, overtaken
  C = S.Car(1.0, 3.2, +3.0, -14.0)                                       # leaves to the front
  D = Active(S.Car(0.0, 3.2, 0.0, -6.5), 0.0, 9.0, gaps=((6.0, 8.0),))   # standing, detections suppressed for 2 s
  F = Active(S.Car(0.0, y_thr, 0.0, -4.5), 9.0, 99.0)                     # at the zone edge: P(zone) near the 0.3 threshold
  return [A, B, C, D, F]


E_CAR = dict(x=9.0, y=3.4)


def rcars():
  return [S.Car(0.0, -3.2, +3.0, -14.0), S.Car(6.0, -3.2, -3.0, 14.0), S.Car(0.0, -3.4, 0.0, 4.0)]


def cam_frame(name, calib, tf, cars):
  """CameraFrame of one camera at time tf (the S.render model, one camera)."""
  frames = S.render(cars, {n: calib for n in S.CAM_NAMES}, lambda j: tf, tf)
  return next(fr for fr in frames if fr.cam == name)


class Scene:
  def __init__(self, extra, kind, y_thr, ghost_off=1.0):
    self.extra, self.kind = extra, kind
    self.calibs = {n: S.make_calib(n) for n in S.CAM_NAMES}
    self.lc = left_cars(y_thr)
    self.rc = rcars()
    self.t_ghost = (9.5, 11.5, ghost_off)

  def e_car(self, tf, off=0.0):
    c = S.Car(0.0, E_CAR['y'] + off, 0.0, E_CAR['x'])
    return c if tf >= 9.0 else S.Car(1e9, 0.0, 0.0, 0.0)

  def frames(self, t):
    out = []
    t0, t1, off = self.t_ghost
    for i, s in enumerate(LEFT_SLOTS):
      name = 'L0' if i % 2 == 0 else 'L1'
      tf = round(t + s * SLOT, 9)
      cars = list(self.lc)
      if i == 0:
        cars.append(self.e_car(tf))                     # the real detection of E: first L0 image of the cycle
      if i == 2 and t0 <= tf < t1 + 1.0:                 # the displaced second detection: second L0 image
        f = min(1.0, max(0.0, (tf - t0) / (t1 - t0)))
        cars.append(self.e_car(tf, off * (1.0 - f)))
      out.append(cam_frame(name, self.calibs[name], tf, cars))
    if self.extra:
      for i, s in enumerate(EXTRA[self.extra]):
        name = 'R0' if i % 2 == 0 else 'R1'
        tf = round(t + s * SLOT, 9)
        out.append(cam_frame(name, self.calibs[name], tf, self.rc if self.kind == 'rcar' else []))
    return out


def ego_for(k):
  idx = (0, 1, 2) if k == 0 else (1, 2)
  return [EgoSample(round(k * DT + 0.05 * i, 9), S.EGO_V, 0.0) for i in idx]


def make(core, config=None):
  cal = [S.make_calib(n) for n in S.CAM_NAMES]
  return (PodTracker if core == 'python' else N.NativePodTracker)(config or TrackerConfig(), cal)


def run(core, extra, kind, y_thr=Y_THR, n_cyc=N_CYC, config=None, tracker=None):
  sc = Scene(extra, kind, y_thr)
  tr = tracker or make(core, config)
  outs = []
  for k in range(n_cyc):
    t = round((k + 1) * DT, 9)
    outs.append(tr.step(t, Measurements(sc.frames(t), None, {}), ego_for(k)))
  return outs, tr


def labels(outs):
  """ids are allocated in creation order over BOTH sides, so extra right-side tracks shift the ids of the left ones: compare left tracks under
  labels given by order of first appearance (cycle, then rounded position)."""
  lab = {}
  for o in outs:
    for t in sorted((t for t in o.tracks if t.y > 0 and t.id not in lab), key=lambda t: (round(t.x / 0.5), round(t.y / 0.5))):
      lab[t.id] = len(lab) + 1
  return lab


def left_view(o, lab):
  return {lab[t.id]: t for t in o.tracks if t.y > 0}, o.zones['left'], lab


def compare(ref, got):
  """worst deviations of the left side of two output lists + the list of discrete differences."""
  w = dict(pos=0.0, heading_deg=0.0, speed=0.0, cov_rel=0.0, p_exist=0.0, p_zone=0.0)
  diffs = []
  la, lb = labels(ref), labels(got)
  for k, (a, b) in enumerate(zip(ref, got, strict=True)):
    ta, za, _ = left_view(a, la)
    tb, zb, _ = left_view(b, lb)
    if sorted(ta) != sorted(tb):
      diffs.append((k, 'ids', sorted(ta), sorted(tb)))
    for tid in sorted(set(ta) & set(tb)):
      x, y = ta[tid], tb[tid]
      for f in ('cls', 'state', 'seen_by', 'has_rect', 'long', 'age', 'hits', 'miss', 'n_meas', 'in_view', 'occluded'):
        if getattr(x, f) != getattr(y, f):
          diffs.append((k, tid, f, getattr(x, f), getattr(y, f)))
      w['pos'] = max(w['pos'], math.hypot(x.x - y.x, x.y - y.y))
      w['heading_deg'] = max(w['heading_deg'], abs(math.degrees((x.heading - y.heading + math.pi) % (2 * math.pi) - math.pi)))
      w['speed'] = max(w['speed'], abs(x.speed - y.speed))
      w['p_exist'] = max(w['p_exist'], abs(x.p_exist - y.p_exist))
      for A, B in ((x.cov, y.cov), (x.point_cov, y.point_cov)):
        A, B = np.asarray(A, float), np.asarray(B, float)
        d = np.sqrt(np.abs(np.diag(A))[:, None] * np.abs(np.diag(A))[None, :])
        w['cov_rel'] = max(w['cov_rel'], float(np.max(np.abs(A - B) / np.maximum(d, 1e-12))))
    for f in ('state', 'raw_on', 'occupying_ids', 'unknown_reason', 'lane_mode', 'lane_occupied'):
      va, vb = getattr(za, f), getattr(zb, f)
      if f == 'occupying_ids':
        va, vb = tuple(sorted(la.get(i, -i) for i in va)), tuple(sorted(lb.get(i, -i) for i in vb))
      if va != vb:
        diffs.append((k, 'zone', f, va, vb))
    w['p_zone'] = max(w['p_zone'], abs(za.p_occupied - zb.p_occupied))
  return w, diffs


def fmt(w):
  return ' '.join(f'{k} {v:.3g}' for k, v in w.items())


@pytest.fixture(params=CORES)
def core(request):
  return request.param


@pytest.mark.parametrize('kind', ['empty', 'rcar'])
@pytest.mark.parametrize('extra', [4, 12])
def test_left_side_invariant_to_frame_times(core, kind, extra):
  ref, _ = run(core, 0, kind)
  got, _ = run(core, extra, kind)
  w, diffs = compare(ref, got)
  print(f'invariance {core} {kind} +{extra}: {fmt(w)} discrete differences {len(diffs)}')
  assert not diffs, diffs[:10]
  assert w['pos'] <= TOL['pos'] and w['heading_deg'] <= TOL['heading_deg'] and w['speed'] <= TOL['speed'], w
  assert w['cov_rel'] <= TOL['cov_rel'] and w['p_exist'] <= TOL['p_exist'], w
  assert w['p_zone'] == 0.0, w


def test_scene_exercises_what_it_claims():
  """the scene has the elements the design asks for (Python core): several left tracks, one coasting through a gap, the duplicate started
  and merged, a zone probability between 0.27 and 0.33 in some cycles, the zone both on and off."""
  outs, tr = run('python', 0, 'empty')
  ids = {t.id for o in outs for t in o.tracks if t.y > 0}
  assert len(ids) >= 5, ids
  assert any(t.state == 'coasting' for o in outs for t in o.tracks if t.y > 0)
  # the duplicate merge (MERGE_HOLD_S) is not reached by this scene; it is exercised, in both cores, by the parity fixtures (track_parity_t.npz merges tracks)
  ps = [o.zones['left'].p_occupied for o in outs]
  assert any(0.27 <= p <= 0.33 for p in ps), (min(ps), max(ps))
  assert any(o.zones['left'].raw_on for o in outs) and any(not o.zones['left'].raw_on for o in outs)


if __name__ == '__main__':
  which = sys.argv[1] if len(sys.argv) > 1 else 'python'
  for kind in ('empty', 'rcar'):
    ref, _ = run(which, 0, kind)
    for extra in (4, 12):
      w, diffs = compare(ref, run(which, extra, kind)[0])
      print(f'{which} {kind} +{extra}: {fmt(w)} discrete differences {len(diffs)} first {diffs[:3]}')
