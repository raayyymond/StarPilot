"""The "standing" state (rect_tracker.RectTrackerConfig): a vehicle that does not move over ground gets ground speed 0; a moving or a starting one
does not (rv_review_experiments/drift-debug/REPORT.md D).  It changes the motion state only: the zone still counts the car."""
# ruff: noqa: C408
import numpy as np
import pytest

from openpilot.starpilot.sidepod.tests import test_track_scene as S
from openpilot.starpilot.sidepod.tests.test_zone_hold import CORES
from openpilot.starpilot.sidepod.track import EgoSample


class Mover(S.Car):
  """a car of ground speed v0 that from t_go on accelerates with `acc` (we drive at S.EGO_V)."""
  def __init__(self, x0, v0, acc=0.0, t_go=0.0, y=3.0):
    super().__init__(0.0, y, v0 - S.EGO_V, x0)
    self.acc, self.t_go = acc, t_go

  def rel_x(self, t):
    return super().rel_x(t) + 0.5 * self.acc * max(0.0, t - self.t_go) ** 2


def drive(core, car, n):
  calibs = {name: S.make_calib(name) for name in S.CAM_NAMES}
  d = S.Drive(core, calibs, cars=[car])
  outs = d.run(n)
  rows = []
  for o in outs:
    near = [t for t in o.tracks if t.state != 'tentative' and abs(t.y - 3.0) < 1.5]
    rows.append((max(near, key=lambda t: t.p_exist) if near else None, o.zones['left'].state, dict(o.health.stats)))
  return rows


def speeds(rows):
  return [float(t.speed) for t, _, _ in rows if t is not None]


@pytest.mark.parametrize('core', list(CORES))
def test_a_parked_car_we_pass_gets_speed_zero_and_stays_in_the_zone(core):
  car = Mover(24.0, 0.0)
  rows = drive(CORES[core], car, 30)
  assert rows[-1][2].get('stand_enter', 0) >= 1
  assert speeds(rows)[-1] == 0.0
  beside = [s for k, (_, s, _) in enumerate(rows) if -1.0 <= car.rel_x((k + 1) * S.DT) <= 3.0]
  assert beside and all(s == 'occupied' for s in beside), beside


@pytest.mark.parametrize('core', list(CORES))
@pytest.mark.parametrize('v', [6.0, 10.0, 15.0])
def test_a_moving_car_is_never_standing(core, v):
  rows = drive(CORES[core], Mover(20.0 if v < S.EGO_V else 4.0, v), 25)
  assert rows[-1][2].get('stand_enter', 0) == 0
  assert abs(speeds(rows)[-1] - v) < 2.0


@pytest.mark.parametrize('core', list(CORES))
def test_a_car_that_starts_from_rest_is_let_go(core):
  car = Mover(28.0, 0.0, acc=4.0, t_go=1.4)
  rows = drive(CORES[core], car, 50)
  assert any(t is not None and t.speed == 0.0 for t, _, _ in rows[:16]), speeds(rows)
  assert rows[-1][2].get('stand_exit', 0) >= 1
  k, last = [(k, t) for k, (t, _, _) in enumerate(rows) if t is not None and t.miss == 0][-1]     # the last time it was detected
  true_v = 4.0 * ((k + 1) * S.DT - 1.4)
  assert true_v > 4.0 and last.speed > 0.6 * true_v, (last.speed, true_v, speeds(rows))


@pytest.mark.skipif(len(CORES) < 2, reason='no native core')
@pytest.mark.parametrize('acc', [0.0, 4.0])
def test_both_cores_agree(acc):
  a, b = (drive(CORES[c], Mover(28.0, 0.0, acc=acc, t_go=1.4), 40) for c in ('python', 'native'))
  assert [s for _, s, _ in a] == [s for _, s, _ in b]
  np.testing.assert_allclose(speeds(a), speeds(b), atol=1e-5)


# ---------------------------------------------------------------- the two safeguards of the entry condition (review of 6d2469b165, finding 5)
@pytest.mark.parametrize('core', list(CORES))
@pytest.mark.parametrize('v_ego,v_side,standing', [(10.0, 0.0, True), (3.0, 0.0, False), (10.0, 1.6, False), (10.0, -1.6, False)])
def test_the_speed_gate_and_the_sideways_limit(core, v_ego, v_side, standing):
  from openpilot.starpilot.sidepod.track.rect_tracker import RectTrackerConfig
  C = RectTrackerConfig()
  assert (C.st_v_ego, C.st_tol_in) == (4.0, 1.0)
  calibs = {name: S.make_calib(name) for name in S.CAM_NAMES}

  class Side(S.Car):
    def __init__(self):
      super().__init__(0.0, 2.4, -v_ego, 26.0)

    def alive(self, t, x_lo=-16.0, x_hi=30.0):
      self.y = 2.4 + (v_side * t if v_side > 0 else 2.4 + v_side * t if v_side < 0 else 0.0)
      return super().alive(t, x_lo, x_hi)
  d = S.Drive(CORES[core], calibs, cars=[Side()])
  n = int(36.0 / v_ego / S.DT)
  saved = S.ego_samples
  S.ego_samples = lambda k: [EgoSample(e.t, v_ego, 0.0) for e in saved(k)]
  try:
    outs = d.run(n)
  finally:
    S.ego_samples = saved
  assert (max(o.health.stats.get('stand_enter', 0) for o in outs) >= 1) == standing
