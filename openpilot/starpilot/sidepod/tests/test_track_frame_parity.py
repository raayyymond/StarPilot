"""Python core vs native core on the per-frame path (docs/POD_TRACKER_LATENCY_ONE_STATE.md T1-T3): one event log per ordering, both cores run it
through add_ego / frame / tick / snapshot; every discrete output must be identical (accepted, refusal reason, side, out-of-sequence, changed,
verdict state, unknown reason, occupying ids, track ids / states / classes) and the floats within TOL.

The event log is generated here (deterministic) and is NEW: no existing fixture or golden is touched.  Orderings: strict time order, per-camera
ordered jitter (the other pod's frames interleave), a late burst (a pod's frames held and delivered together), future-stamped frames, a silent
camera, and a car seen by both pods' rear cameras.  `python -m ...test_track_frame_parity` prints the measured worst float deviation."""
import random
import sys
from dataclasses import replace

import numpy as np
import pytest

from openpilot.starpilot.sidepod.tests import test_track_invariance as I
from openpilot.starpilot.sidepod.tests import test_track_scene as S
from openpilot.starpilot.sidepod.track import PodTracker, TrackerConfig

try:
  from openpilot.starpilot.sidepod.track import native as N
  NATIVE = N.NativePodTracker.has_timing()
except ImportError:
  N, NATIVE = None, False

pytestmark = [pytest.mark.skipif(not NATIVE, reason='libpodtrack.so with the per-frame entry points not built'), pytest.mark.python_reference]
RTOL, ATOL = 1e-6, 1e-7
N_CYC = 70
CALS = None


def calibs():
  return [replace(S.make_calib(n), group=1 if S.SIDE_OF[n] == 'right' else 0) for n in S.CAM_NAMES]


def make(core):
  return (PodTracker if core == 'python' else N.NativePodTracker)(TrackerConfig(), calibs())


def frames(n_cyc=N_CYC, shared_car=True):
  sc = I.Scene(12, 'rcar', I.Y_THR)
  if shared_car:
    car = S.Car(2.0, 0.3, -0.8, -9.0)             # behind the car, between the lanes: in view of both pods' rear cameras
    sc.lc.append(car)
    sc.rc.append(car)
  out = []
  for k in range(n_cyc):
    out += sc.frames(round((k + 1) * 0.1, 9))
  return sorted(out, key=lambda f: f.t)


def per_camera_monotonic(ev):
  last, out = {}, []
  for a, f in sorted(ev, key=lambda e: (e[1].t, e[0])):          # one link per camera: its frames arrive in time order
    a = max(a, last.get(f.cam, 0.0) + 1e-4)
    last[f.cam] = a
    out.append((a, f))
  return sorted(out, key=lambda e: (e[0], e[1].t))


def ordering(name, fr):
  rnd = random.Random(5)
  if name == 'strict':
    return [(f.t + 0.02, f) for f in fr]
  if name == 'jitter':
    return per_camera_monotonic([(f.t + rnd.uniform(0.0, 0.09), f) for f in fr])
  if name == 'burst':                                  # left pod's frames of [3.0, 3.1) held and delivered together at 3.14 (< 150 ms old)
    return per_camera_monotonic([((3.14 if S.SIDE_OF[f.cam] == 'left' and 3.0 <= f.t < 3.1 else f.t + 0.02), f) for f in fr])
  if name == 'future':                                 # frames stamped after their arrival: refused 'future' (some inside the clock bound)
    return [((f.t - 0.5 if i % 17 == 5 else (f.t - 0.004 if i % 17 == 9 else f.t + 0.02)), f) for i, f in enumerate(fr)]
  if name == 'silent':                                 # camera L1 delivers nothing between 4 s and 5.2 s
    return [(f.t + 0.02, f) for f in fr if not (f.cam == 'L1' and 4.0 <= f.t < 5.2)]
  raise KeyError(name)


ORDERS = ('strict', 'jitter', 'burst', 'future', 'silent')


def run(core, order):
  tr = make(core)
  for k in range(N_CYC):
    tr.add_ego(I.ego_for(k))
  log = []
  worst = dict(tracks=0.0, lanes=0.0)
  next_snap = 1.0
  for a, f in ordering(order, frames()):
    r = tr.frame(f, a)
    z = r.zone
    log.append(('f', f.cam, round(f.t, 6), r.accepted, r.reason, r.side, r.oos, r.changed,
                None if z is None else (z.state, z.unknown_reason, z.occupying_ids, z.lane_mode, z.lane_occupied), None if z is None else z.p_occupied))
    for side, zo, ch in tr.tick(a):
      log.append(('t', round(a, 6), side, ch, zo.state, zo.unknown_reason, zo.occupying_ids, zo.lane_mode, zo.lane_occupied, zo.p_occupied))
    if a >= next_snap:
      next_snap += 1.0
      o = tr.snapshot()
      log.append(('s', round(a, 6), tuple((t.id, t.state, t.cls, t.age, t.has_rect, t.seen_by) for t in o.tracks),
                  tuple((t.id, t.p_exist, t.x, t.y, t.heading, t.speed, tuple(t.point)) for t in o.tracks),
                  tuple((b.key, tuple(b.known)) for b in o.lanes), tuple(np.concatenate([b.y for b in o.lanes] or [np.zeros(0)])),
                  {k: (v.state, v.unknown_reason) for k, v in o.zones.items()}))
  return tr, log


def close(a, b):
  return np.allclose(np.asarray(a, float), np.asarray(b, float), rtol=RTOL, atol=ATOL, equal_nan=True)


def compare(la, lb):
  """-> (discrete differences, worst float relative deviation)."""
  diffs, worst = 0, 0.0
  assert len(la) == len(lb)
  for ea, eb in zip(la, lb, strict=True):
    assert ea[0] == eb[0]
    if ea[0] == 'f':
      diffs += ea[:9] != eb[:9]
      pa, pb = ea[9], eb[9]
    elif ea[0] == 't':
      diffs += ea[:9] != eb[:9]
      pa, pb = ea[9], eb[9]
    else:
      diffs += ea[2] != eb[2] or ea[4] != eb[4] or ea[6] != eb[6]
      fa, fb = np.array([v for t in ea[3] for v in (t[1], t[2], t[3], t[4], t[5], *t[6])]), np.array([v for t in eb[3] for v in (t[1], t[2], t[3], t[4], t[5], *t[6])])
      if fa.shape != fb.shape:
        diffs += 1
        continue
      worst = max(worst, float((np.abs(fa - fb) / np.maximum(np.abs(fb), 1.0)).max(initial=0.0)))
      assert close(fa, fb), (ea[1], np.abs(fa - fb).max())
      ya, yb = np.array(ea[5]), np.array(eb[5])
      assert close(ya, yb)
      pa = pb = None
    if pa is not None or pb is not None:
      assert (pa is None) == (pb is None)
      if pa is not None:
        worst = max(worst, abs(pa - pb))
        assert abs(pa - pb) <= 1e-6, (ea, eb)
  return diffs, worst


@pytest.mark.parametrize('order', ORDERS)
def test_cores_agree_on_the_frame_path(order):
  tp, lp = run('python', order)
  tn, ln = run('native', order)
  diffs, worst = compare(lp, ln)
  print(f'PARITY {order}: {len(lp)} events, discrete differences {diffs}, worst float deviation {worst:.2e}; refused py {dict(tp.refused_by)} native {dict(tn.refused_by)}, '
        f'oos py {tp.oos_frames} native {tn.oos_frames}')
  assert diffs == 0
  assert dict(tp.refused_by) == {k: v for k, v in tn.refused_by.items() if k != 'lanes_late'} or all(
    tp.refused_by.get(k, 0) == v for k, v in tn.refused_by.items() if k != 'lanes_late')
  assert tp.oos_frames == tn.oos_frames


def test_the_orderings_exercise_what_they_claim():
  tp, _ = run('python', 'jitter')
  assert tp.oos_frames > 50
  tf, _ = run('python', 'future')
  assert tf.refused_by['future'] > 5
  ts, lg = run('python', 'silent')
  assert ts.refused_by['closed_bin'] == 0


if __name__ == '__main__':
  for o in ORDERS:
    print(o, compare(run('python', o)[1], run('native', o)[1]), file=sys.stdout)
