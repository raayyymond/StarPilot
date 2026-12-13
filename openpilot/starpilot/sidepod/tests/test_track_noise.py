"""Time-additive process noise (docs/POD_TRACKER_NOISE.md): the leaf rules.  The scene-level proof (the other side does not change when the frames per
cycle change) is test_track_invariance.py; here: the rates, the exact discretisation, the elapsed-time counters."""
import math

import numpy as np
import pytest

from openpilot.starpilot.sidepod.track import kalman as K
from openpilot.starpilot.sidepod.track import lanes as L
from openpilot.starpilot.sidepod.track import rect_kf as RK
from openpilot.starpilot.sidepod.track import tracker as TK
from openpilot.starpilot.sidepod.track.kalman import KF, NOISE_REF_S, EgoMotion


def still(dt):
  return EgoMotion(dt, 0.0, 0.0, 0.0, speed=0.0, yaw_rate=0.0)


def make_kf(v=(8.0, 1.0)):
  kf = KF(np.array([20.0, 5.0]), np.eye(2), np.array([0.3, 0.1]), 1, v0=np.array(v), sig_v0=(1.0, 1.0))
  kf.P[2:4, 2:4] = np.eye(2) * 0.5       # known velocity: the anisotropic acceleration rule applies
  return kf


@pytest.mark.parametrize('parts', [(0.1,), (0.05, 0.05), (0.02, 0.02, 0.02, 0.02, 0.02), (0.013, 0.037, 0.05)])
def test_kf_noise_is_additive_in_elapsed_time(parts):
  """Q(a + b) = F(b) Q(a) F(b)^T + Q(b): any split of 0.1 s gives the covariance of one step of 0.1 s (1e-3 relative: the heading of the velocity moves
  by v dt over the sub-steps, which the anisotropic rule and the ego-yaw Jacobian see)."""
  one = make_kf()
  one.predict(still(0.1))
  split = make_kf()
  for dt in parts:
    split.predict(still(dt))
  assert np.allclose(one.x, split.x, atol=1e-9, rtol=1e-9)
  assert np.max(np.abs(one.P - split.P) / np.maximum(np.abs(one.P), 1.0)) < 1e-3


def test_kf_noise_rate_is_the_research_rate():
  """at the research arrangement (about 50 sub-steps a second, K0 = sum dt^2 / sum dt = 20.07 ms) the velocity variance added per second equals the
  old per-step rule: Sa dt^2 per step of dt, i.e. Sa K0 per second."""
  assert NOISE_REF_S == pytest.approx(0.02007)
  kf = make_kf()
  P0 = kf.P.copy()
  kf.q_scale = 1.0
  slon, slat, _ = kf.acc_sigma()
  kf.predict(still(0.1))
  # velocity block after 0.1 s without measurement: P0 + Sa * K0 * dt (+ the ego terms act on the position block only)
  Sa = np.diag([slon ** 2, slat ** 2])
  h = math.atan2(1.0, 8.0)
  R = K.rot(h)
  Sa = R @ Sa @ R.T
  assert np.allclose(kf.P[2:4, 2:4], P0[2:4, 2:4] + Sa * NOISE_REF_S * 0.1, rtol=2e-3, atol=2e-5)


def test_ego_noise_is_a_rate():
  e = EgoMotion(0.05, 0.5, 0.0, 0.0, speed=10.0, yaw_rate=0.0, sig_speed=0.1, sig_yaw_rate=math.radians(0.3))
  assert e.q_d == pytest.approx(max(0.1, 0.1) ** 2 * NOISE_REF_S)          # 1 % of 10 m/s is 0.1 m/s
  assert e.q_e == pytest.approx(math.radians(0.3) ** 2 * NOISE_REF_S)
  e2 = EgoMotion(0.01, 0.1, 0.0, 0.0, speed=10.0, yaw_rate=0.0, sig_speed=0.1, sig_yaw_rate=math.radians(0.3))
  assert e2.q_d == e.q_d and e2.q_e == e.q_e                              # independent of the step


def make_rect(v0=8.0):
  P6 = np.diag([0.05, 0.05, 0.01, 0.02, 0.02, 0.02])
  return RK.RectKF(np.array([-12.0, 3.0, 0.2, 4.5, 1.9, 0.1]), P6, v0)


@pytest.mark.parametrize('parts', [(0.05, 0.05), (0.02, 0.02, 0.02, 0.02, 0.02), (0.013, 0.037, 0.05)])
def test_rect_kf_noise_is_additive_in_elapsed_time(parts):
  one = make_rect()
  one.predict(0.1, np.zeros(2), 0.0)
  split = make_rect()
  for dt in parts:
    split.predict(dt, np.zeros(2), 0.0)
  assert np.max(np.abs(one.P - split.P) / np.maximum(np.abs(one.P), 1e-3)) < 2e-3
  assert np.allclose(one.x, split.x, atol=1e-9)


def test_rect_kf_heading_and_speed_rates():
  r = make_rect()
  P0 = r.P.copy()
  r.predict(0.1, np.zeros(2), 0.0)
  sw = min(0.25, 0.02 + 0.02 * 8.0)
  assert r.P[2, 2] - P0[2, 2] == pytest.approx(sw * sw * NOISE_REF_S * 0.1, rel=1e-6)
  assert r.P[6, 6] - P0[6, 6] == pytest.approx(RK.SIG_A * RK.SIG_A * NOISE_REF_S * 0.1, rel=1e-6)


def test_box_velocity_weight_is_half_at_the_research_step():
  assert 1.0 - math.exp(-0.1 / TK.BOX_TAU_S) == pytest.approx(0.5)
  assert 1.0 - math.exp(-0.02 / TK.BOX_TAU_S) < 0.15
  assert TK.Params.MERGE_HOLD_S == pytest.approx(0.030)


def test_lane_noise_scales_with_elapsed_time():
  m1, m2, m3 = (L.MapR(L.KEYS, L.NOMINAL) for _ in range(3))
  m1.predict(0.0, 0.0, 0.0, dt=0.1)
  m2.predict(0.0, 0.0, 0.0, dt=0.05)
  m2.predict(0.0, 0.0, 0.0, dt=0.05)
  for k in L.KEYS:
    assert np.allclose(m1.var[k], m2.var[k], rtol=1e-9)
  # the old per-cycle behaviour is the default at the research cycle
  m3.predict(0.0, 0.0, 0.0)
  for k in L.KEYS:
    assert np.allclose(m1.var[k], m3.var[k], rtol=1e-12)
