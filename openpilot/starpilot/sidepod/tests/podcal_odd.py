"""A made-up pod that differs from the calibrator's built-in assumptions in all three ways: the motion-sensor chip axes are not the pod
body axes, the camera wired as 0 sits in body slot 1, and the two lenses are unlike each other and unlike the built-in one.  Every number
here is invented for the tests; none describes a real unit."""
from openpilot.starpilot.sidepod.tests import podcal_sim as ps

AXES = (0.0, 0.0, -1.0,
        1.0, 0.0, 0.0,
        0.0, -1.0, 0.0)              # chip vector -> pod body vector
FLIP = 1
LENSES = ({"f": 700.0, "cx": 800.0, "cy": 500.0, "k1": 0.012, "k2": 0.0, "w": 1600, "h": 1000},
          {"f": 730.0, "cx": 800.0, "cy": 500.0, "k1": -0.015, "k2": 0.0, "w": 1600, "h": 1000})      # by WIRE camera
CAL_FIELD_DEG = 67.0
DEV_DEG = (1.0, 2.0, 3.0)
DRIVE_S = 80.0                       # a pod with nothing special calibrates after about 35 s of this drive


def spec(side="left", serial="P0", **kw):
  fields = {"dev_deg": DEV_DEG, "imu_axes": AXES, "flip": FLIP, "lenses": LENSES}
  fields.update(kw)
  return ps.PodSpec(serial, side, **fields)


def scenario(side="left", pod=None, duration_s=DRIVE_S, seed=3):
  return ps.Scenario(profile="town", duration_s=duration_s, seed=seed, pods=(pod if pod is not None else spec(side),))
