"""A small synthetic rig for the facade (no simulator): constant gravity on both IMUs and gyro signals given as functions of time.  Used by
the R4c unit tests (M3 by speed, S1, the gate rates).  The pod is level (B = V) and the comma upright, so the rotation is the identity and
the tests only look at what the signals say."""
import numpy as np

from openpilot.starpilot.sidepod.podcal import frames
from openpilot.starpilot.sidepod.podcal.facade import PodCalibrator

G = 9.80665
HZ = 104.0
DEG = np.pi / 180.0


def sensord(v_device):
  """device-frame vector -> the sensord numbers the comma IMU feed takes"""
  return frames.DEVICE_FROM_SENSORD.T @ np.asarray(v_device, float)


class Rig:
  def __init__(self, cal=None, t0=0.0, seed=1):
    self.cal = cal or PodCalibrator("P0", factory_source="jig", factory_crc=1)
    self.t = t0
    self.k = 0
    self.rng = np.random.default_rng(seed)
    self.cal.feed_comma_calibration((0.0, 0.0, 0.0), True)

  def run(self, secs, v=0.0, standstill=None, pod_w=None, comma_w=None, rate=None, noise_dps=0.0, car_hz=20.0, step_hz=4.0, blinker=False):
    """feed `secs` seconds.  pod_w(t) / comma_w(t): gyro rates (rad/s, 3-vectors in B / in the device frame); rate(t) -> (w_device (3,), valid)
    feeds `feed_comma_rate` at 20 Hz when the library has it"""
    cal = self.cal
    standstill = (v < 0.05) if standstill is None else standstill
    n = int(round(secs * HZ))
    next_car = next_rate = next_step = self.t
    a_pod = np.array([0.0, 0.0, G])
    a_comma = sensord([0.0, 0.0, G])
    for _ in range(n):
      t = self.t
      if t >= next_car:
        cal.feed_car(t, v, standstill, True, 0.0, blinker)
        next_car += 1.0 / car_hz
      if rate is not None and t >= next_rate and hasattr(cal, "feed_comma_rate"):
        w, valid = rate(t)
        cal.feed_comma_rate(t, w, valid)
        next_rate += 0.05
      wc = np.zeros(3) if comma_w is None else np.asarray(comma_w(t), float)
      wp = np.zeros(3) if pod_w is None else np.asarray(pod_w(t), float)
      if noise_dps:
        wc = wc + self.rng.normal(0, noise_dps * DEG, 3)
        wp = wp + self.rng.normal(0, noise_dps * DEG, 3)
      cal.feed_comma_imu(t, a_comma, sensord(wc))
      cal.feed_pod_imu(t, a_pod, wp)
      if t >= next_step:
        cal.step(t)
        next_step += 1.0 / step_hz
      self.t += 1.0 / HZ
    return cal
