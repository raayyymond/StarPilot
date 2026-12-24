"""measure.py: a box -> direction + log range with a slow per-car range error."""
import math

import numpy as np
import pytest

from openpilot.starpilot.sidepod import calibration
from openpilot.starpilot.sidepod.tests.test_ownmask import document, mirrored
from openpilot.starpilot.sidepod.track import measure as ME

VIS = [1.0] * 5


def cam(i=1, side="left", pitch=0.0, roll=0.0):
  doc = document() if side == "left" else mirrored(document())
  for c in doc["cameras"]:
    c["extrinsics"]["pitchDownDeg"] += pitch
    c["extrinsics"]["rollDeg"] += roll
  return calibration.parse(doc).cameras[i]


def project(model, x, y, z=0.0):
  d = model.rotation().T @ (np.array([x, y, z]) - np.array(model.position))
  return model.ray_to_pixel(d / np.linalg.norm(d))


def keypoints(model, x, y, heading=0.0, length=4.6, width=1.85):
  c, s = math.cos(heading), math.sin(heading)
  pts = [(x + c * a * length - s * b * width, y + s * a * length + c * b * width) for a, b in ME.CORNERS] + [(x, y)]
  uv = [project(model, *p) for p in pts]
  return [float(u) for u, _ in uv], [float(v) for _, v in uv]


def measure(model, x, y, heading=0.0):
  return ME.measure(model, 0, 0.8, *keypoints(model, x, y, heading), VIS)


@pytest.mark.parametrize(("side", "i", "x"), [("left", 1, -6.0), ("left", 0, 8.0), ("right", 1, -6.0), ("right", 0, 8.0)])
def test_direction_and_range_are_exact_for_a_perfect_box(side, i, x):
  sign = 1.0 if side == "left" else -1.0
  m = cam(i, side)
  b = measure(m, x, sign * 3.5)
  ox, oy = m.position[:2]
  assert b.az == pytest.approx(math.atan2(sign * 3.5 - oy, x - ox), abs=1e-6)
  assert b.R == pytest.approx(math.hypot(x - ox, sign * 3.5 - oy), rel=1e-5)
  xy, white, bias = ME.xy_cov(b)
  assert xy == pytest.approx([x, sign * 3.5], abs=1e-4)
  u = (xy - b.origin) / b.R
  v = np.array([-u[1], u[0]])
  total = white + np.outer(bias, bias)
  assert u @ total @ u > 4 * (v @ total @ v)            # far more certain across the view than along it
  assert abs(v @ bias) < 1e-9


def test_slow_error_grows_with_range_and_is_forgotten_with_the_view():
  s = [ME.range_bias_sigma(r) for r in (2, 3, 5, 7, 10, 14, 30)]
  assert s == sorted(s) and s[0] == pytest.approx(0.30 * 0.35) and s[3] == pytest.approx(0.30) and s[-1] == pytest.approx(0.40)
  assert ME.bias_keep(0.0, False) == 1.0
  assert ME.bias_keep(0.7, False) == pytest.approx(math.exp(-1))
  assert ME.bias_keep(2 * math.pi - 0.7, True) == pytest.approx(0.5 * math.exp(-1))


@pytest.mark.parametrize(("dp", "dr"), [(0.8, 0), (-0.8, 0), (0, 0.8), (0, -0.8)])
def test_calibration_off_by_0p8_deg(dp, dr):
  """the mounting lean is not settled: the pictures are made with the true mounting and read with a wrong one."""
  true, used = cam(1), cam(1, pitch=dp, roll=dr)
  for x, y in ((-5.0, 3.0), (-12.0, 3.5), (-25.0, 6.0)):
    b = ME.measure(used, 0, 0.8, *keypoints(true, x, y), VIS)
    ox, oy = true.position[:2]
    R, az = math.hypot(x - ox, y - oy), math.atan2(y - oy, x - ox)
    assert abs(b.az - az) * R < 0.35 * max(1.0, R / 12.0)
    assert abs(b.lr - math.log(R)) < 2 * ME.range_bias_sigma(R) * max(1.0, R / 14.0)


def test_points_beyond_65_degrees_are_kept_and_trusted_less():
  m = cam(1)
  R = m.rotation()
  seen = []
  for x in np.arange(-6.0, 6.0, 0.25):
    d = R.T @ (np.array([x, 3.0, 0.0]) - np.array(m.position))
    th = math.degrees(math.atan2(math.hypot(d[0], d[1]), d[2]))
    u, v = project(m, x, 3.0)
    if not (20 < u < 1900 and 20 < v < 1060):
      continue
    b = ME.measure(m, 0, 0.8, [u] * 5, [v] * 5, VIS)
    assert b is not None and b.az is not None
    seen.append((th, b.sigma_az * b.R, b.from_corners))
  far = [s for t, s, _ in seen if t > 72]
  near = [s for t, s, _ in seen if t < 60]
  assert far and near and min(far) > 3 * max(near)
  assert all(c == (t > math.degrees(1.15)) for t, _, c in seen)


def test_cut_vehicle_is_placed_by_its_inner_corners():
  m = cam(1)
  kx, ky = keypoints(m, -5.0, 3.2)
  kx[4], ky[4] = 5.0, ky[4]                             # the centre point is on the picture edge
  b = ME.measure(m, 0, 0.8, kx, ky, VIS)
  assert b.from_corners and b.pt_cut[4]
  got = ME.centre_from_corners(b, 0.0, 4.6, 1.85)
  assert ME.xy_cov(got)[0] == pytest.approx([-5.0, 3.2], abs=0.01)
  assert got.sigma_az * got.R >= 0.79


def test_nothing_usable_is_none():
  m = cam(1)
  assert ME.measure(m, 0, 0.8, [100.0] * 5, [5.0] * 5, VIS) is None          # above the horizon / cut
  assert ME.measure(m, 0, 0.8, [1.0] * 4, [1.0] * 4, VIS) is None
  assert ME.measure(m, 0, 0.8, [float("nan")] * 5, [1.0] * 5, VIS) is None
