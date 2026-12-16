"""Frame rate and noise colour (docs/POD_TRACKER_NOISE.md, test (d)): a car travelling with the ego is seen by the two cameras of one pod at 20, 40 and 80 fps per
camera (2, 4, 8 frames per camera per 0.1 s cycle) with keypoint noise that is white or correlated (AR(1), 0.3 s).  The covariance must neither collapse nor explode
(steady-state sigmas of position / heading / speed within 3x of each other across the rates), and the normalised statistics must be sane:
  NEES  = (estimate - truth)^T P^-1 (estimate - truth) of the published rectangle position (2 dof, mean 2 when consistent), from the published covariance;
  NIS   = the squared Mahalanobis distance of the point-filter innovations (2 dof, mean 2), Python core only (the native core has no hook).
`python -m openpilot.starpilot.sidepod.tests.test_track_rates [python|native] [seconds]` prints the table for the 6 variants.  The pytest cases run 12 s.
Measurement weights are NOT changed anywhere: the table reports what the filter does with them."""
import math
import sys

import numpy as np
import pytest

from openpilot.starpilot.sidepod.tests import test_track_scene as S
from openpilot.starpilot.sidepod.track import EgoSample, Measurements, PodTracker, TrackerConfig
from openpilot.starpilot.sidepod.track import kalman as K
from openpilot.starpilot.sidepod.track.types import CameraFrame, Detection

try:
  from openpilot.starpilot.sidepod.track import native as N
  N.lib()
  NATIVE = hasattr(N, 'NativePodTracker')
except ImportError:
  N, NATIVE = None, False

CORES = ['python', pytest.param('native', marks=pytest.mark.skipif(not NATIVE, reason='libpodtrack.so not built'))]
DT = 0.1
SIG_PX = 1.0                      # keypoint noise (px)
TAU_CORR = 0.3                    # correlation time (s) of the coloured noise
CAR = dict(x=-1.0, y=3.2)
CALIBS = {m: S.make_calib(m) for m in S.CAM_NAMES}


class Noise:
  """per (camera, keypoint coordinate) noise: white, or AR(1) in time with the correlation time TAU_CORR (stationary sigma SIG_PX)."""

  def __init__(self, colour, seed):
    self.rng, self.colour, self.state, self.t = np.random.default_rng(seed), colour, {}, {}

  def sample(self, cam, t):
    if self.colour == 'white':
      return self.rng.normal(0.0, SIG_PX, 10)
    prev, tp = self.state.get(cam), self.t.get(cam)
    if prev is None:
      v = self.rng.normal(0.0, SIG_PX, 10)
    else:
      a = math.exp(-(t - tp) / TAU_CORR)
      v = a * prev + math.sqrt(1.0 - a * a) * self.rng.normal(0.0, SIG_PX, 10)
    self.state[cam], self.t[cam] = v, t
    return v


def frames(k, fps, noise):
  """the frames of cycle k (window ((k) DT, (k+1) DT]) of the two left cameras at `fps` per camera, L1 half a period after L0."""
  n = int(round(fps * DT))
  out, car = [], S.Car(0.0, CAR['y'], 0.0, CAR['x'])
  for i in range(n):
    for j, nm in enumerate(('L0', 'L1')):
      tf = round(k * DT + (i + 1) * DT / n - j * DT / (2 * n), 9)
      fr = next(f for f in S.render([car], CALIBS, lambda _j, tf=tf: tf, tf) if f.cam == nm)
      dets = []
      for d in fr.detections:
        kp = d.kp.copy()
        e = noise.sample(nm, tf)
        kp[:, 0] += e[0:5]
        kp[:, 1] += e[5:10]
        dets.append(Detection(d.cls, d.score, kp, d.box))
      out.append(CameraFrame(nm, tf, dets, None, fr.gravity_cam))
  return out


def run(core, fps, colour, seconds, seed=1):
  cal = [S.make_calib(n) for n in ('L0', 'L1')]
  tr = (PodTracker if core == 'python' else N.NativePodTracker)(TrackerConfig(frame_dt=None), cal)
  noise = Noise(colour, seed)
  nis = []
  if core == 'python':
    orig = K.KF.update

    def hook(self, z, R, hb, robust_d2=9.21, floor=0.0):
      d2 = orig(self, z, R, hb, robust_d2, floor)
      if robust_d2 == 9.21:
        nis.append(d2)
      return d2
    K.KF.update = hook
  rows = []
  try:
    for k in range(int(seconds / DT)):
      t = round((k + 1) * DT, 9)
      ego = [EgoSample(round(k * DT + 0.05 * i, 9), S.EGO_V, 0.0) for i in ((0, 1, 2) if k == 0 else (1, 2))]
      out = tr.step(t, Measurements(frames(k, fps, noise), None, {}), ego)
      for o in out.tracks:
        if o.has_rect and o.state == 'confirmed' and abs(o.y - CAR['y']) < 1.0:
          e = np.array([o.x - CAR['x'], o.y - CAR['y']])
          P = o.cov[:2, :2]
          rows.append((t, math.sqrt(P[0, 0]), math.sqrt(P[1, 1]), math.degrees(math.sqrt(o.cov[2, 2])), math.sqrt(max(np.trace(o.point_cov[2:4, 2:4]) / 2, 0.0)),
                       float(e @ np.linalg.solve(P, e)), float(np.hypot(*e)), abs(math.degrees(o.heading)), abs(o.speed - S.EGO_V)))
  finally:
    if core == 'python':
      K.KF.update = orig
  return np.array(rows), np.array(nis)


def summary(rows, nis, t_from):
  r = rows[rows[:, 0] >= t_from]
  return dict(n=len(r), sx=r[:, 1].mean(), sy=r[:, 2].mean(), shead=r[:, 3].mean(), sv=r[:, 4].mean(), nees=r[:, 5].mean(), err=np.sqrt((r[:, 6] ** 2).mean()),
              herr=np.sqrt((r[:, 7] ** 2).mean()), verr=np.sqrt((r[:, 8] ** 2).mean()), nis=float(np.mean(nis[len(nis) // 4:])) if len(nis) else float('nan'))


@pytest.mark.parametrize('colour', ['white', 'corr'])
@pytest.mark.parametrize('core', CORES)
def test_covariance_neither_collapses_nor_explodes_across_rates(core, colour):
  res = {fps: summary(*run(core, fps, colour, 12.0), 6.0) for fps in (20, 40, 80)}
  for fps, s in res.items():
    assert s['n'] > 30, (fps, s)
    assert 0.005 < s['sx'] < 3.0 and 0.005 < s['sy'] < 3.0 and 0.01 < s['shead'] < 30.0, (fps, s)           # not collapsed, not exploded
  for key in ('sx', 'sy', 'shead', 'sv'):
    v = [res[f][key] for f in (20, 40, 80)]
    assert max(v) / min(v) < 3.0, (key, v)


def main(core, seconds):
  print(f'core {core}, {seconds:.0f} s, keypoint noise {SIG_PX} px; sigmas = mean published sigma after 10 s; err = rms error to the truth')
  print('fps colour |   sx    sy  heading(deg)  speed | NEES(2)  NIS(2) | err_pos  err_head  err_speed')
  for colour in ('white', 'corr'):
    for fps in (20, 40, 80):
      s = summary(*run(core, fps, colour, seconds), 10.0)
      print(f'{fps:3d}  {colour:5s} | {s["sx"]:.3f} {s["sy"]:.3f} {s["shead"]:8.3f}  {s["sv"]:.3f} | {s["nees"]:6.2f} {s["nis"]:7.2f} | {s["err"]:.3f}  {s["herr"]:.3f}  {s["verr"]:.3f}', flush=True)


if __name__ == '__main__':
  main(sys.argv[1] if len(sys.argv) > 1 else 'python', float(sys.argv[2]) if len(sys.argv) > 2 else 60.0)


from pytest import mark as _mark  # noqa: E402

pytestmark = _mark.montecarlo
