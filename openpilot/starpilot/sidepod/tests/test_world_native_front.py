"""Native front end (world_front.cpp) against the Python reference (ownmask.py, track/measure.py, track/world/views.py and adapter.py).

Every input is made here from a few numbers and seeded random draws; the only outline used is the made-up example file.  Discrete answers must be
equal, numbers within 1e-9 relative + 1e-9 absolute.  `-s` prints the largest differences seen and the number of compared cases."""
import ctypes as C
import functools
import json
import math
from collections import Counter

import numpy as np
import pytest

from openpilot.starpilot.sidepod import calibration, ownmask as OM
from openpilot.starpilot.sidepod.podcal.lens import rising_end
from openpilot.starpilot.sidepod.tests.native_api import require_test_api
from openpilot.starpilot.sidepod.tests.test_owncar_filter import EXAMPLE, mirrored_outline_doc
from openpilot.starpilot.sidepod.track import measure as ME
from openpilot.starpilot.sidepod.track import native as N
from openpilot.starpilot.sidepod.track.world import views as VW
from openpilot.starpilot.sidepod.track.world.adapter import PodFrontEnd
from openpilot.starpilot.sidepod.track.world.config import WorldConfig
from openpilot.starpilot.sidepod.track.zone import ZoneConfig

W, H = 1920, 1080
ZCFG = ZoneConfig(ego_front=3.5, ego_rear=-1.0, ego_half_width=0.9)         # made-up round numbers
WORST = {}            # quantity -> largest absolute difference seen
CASES = Counter()     # what -> number of compared cases
D, I = C.c_double, C.c_int


class PwLens(C.Structure):
  _fields_ = [("fx", D), ("fy", D), ("cx", D), ("cy", D), ("k", D * 4), ("width", I), ("height", I)]


class PwCamera(C.Structure):
  _fields_ = [("side", I), ("view", I), ("lens", PwLens), ("R", D * 9), ("p", D * 3), ("n_poly", I), ("poly_n", I * 16), ("poly", D * 2 * 256 * 16),
              ("has_handle", I), ("handle_box", D * 4), ("handle_max_width", D), ("handle_grow_px", D), ("handle_grow_radius", D)]


class PwDet(C.Structure):
  _fields_ = [("cls", I), ("score", D), ("kx", D * 5), ("ky", D * 5), ("vis", D * 5)]


class Meas(C.Structure):
  _fields_ = [("cls", I), ("own", I), ("has_az", I), ("from_corners", I), ("score", D), ("origin", D * 2), ("lens_h", D), ("az", D), ("lr", D),
              ("s_az", D), ("s_lr", D), ("s_b", D), ("pt_az", D * 5), ("pt_R", D * 5), ("pt_th", D * 5), ("pt_ok", I * 5), ("pt_cut", I * 5)]


def ptr(a):
  return a.ctypes.data_as(C.c_void_p)


@functools.cache
def api():
  require_test_api("pt_test_world_front_new")
  lib = N.lib()
  V = C.c_void_p

  class A:
    pass
  a = A()
  for name, res, args in (
      ("new", V, [C.POINTER(PwCamera), C.POINTER(N.ZoneConfig)]), ("free", None, [V]), ("rays_of", D, [V, I, V, V, V, V, V]),
      ("mask_cell", I, [D, D, I, I]), ("mask", None, [C.POINTER(PwCamera), D, I, V]), ("own", None, [V, I, V, V, V, V]), ("spots", I, [V, V]),
      ("boxes", I, [V, D, C.POINTER(PwDet), I, V, C.POINTER(Meas)]), ("measure", I, [V, C.POINTER(PwDet), I, V, C.POINTER(Meas)]),
      ("corners", I, [C.POINTER(Meas), D, D, D, V, C.POINTER(Meas)]), ("bias_sigma", D, [D, V]), ("bias_keep", D, [D, I, V]),
      ("view_pd", D, [V, D, D, V]), ("line_rays", I, [V, I, V, V, V, V, I, V, V]), ("withheld", I, [V, D, C.POINTER(PwDet), I, V, D])):
    f = getattr(lib, "pt_test_world_front_" + name)
    f.restype, f.argtypes = res, args
    setattr(a, name, f)
  lib.pw_sizeof.argtypes = [I]
  assert lib.pw_sizeof(0) == C.sizeof(PwCamera) and lib.pw_sizeof(1) == C.sizeof(PwDet)
  return a


def close(what, got, want, rel=1e-9, absolute=1e-9, angle=False):
  got, want = np.asarray(got, float), np.asarray(want, float)
  assert got.shape == want.shape, (what, got.shape, want.shape)
  assert np.array_equal(np.isnan(got), np.isnan(want)), (what, got, want)
  with np.errstate(invalid="ignore"):
    d = got - want
    if angle:
      d = (d + math.pi) % (2 * math.pi) - math.pi
    d = np.where(got == want, 0.0, np.abs(d))
  d = d[~np.isnan(want)]
  if d.size:
    bound = absolute + rel * np.abs(want[~np.isnan(want)])
    assert np.all(d <= bound), (what, float(d.max()), got, want)
    WORST[what] = max(WORST.get(what, 0.0), float(d.max()))


# ------------------------------------------------------------------------------------------------ made-up cameras and outlines
def model(rng=None, side="left", view=0, wild=False):
  """a fisheye camera on the side of a car; `rng` varies everything, `wild` gives lenses whose theta_d turns back early."""
  g = (lambda a, b: 0.5 * (a + b)) if rng is None else rng.uniform
  k = (g(0.05, 0.11), g(-0.01, 0.0), g(-0.002, 0.002), g(-0.001, 0.001))
  if wild:
    k = tuple(float(rng.uniform(-s, s)) for s in (0.3, 0.1, 0.03, 0.008))
    k = tuple(0.0 if rng.random() < 0.2 else v for v in k)
  lens = calibration.Lens(g(500, 600), g(500, 600), g(940, 980), g(520, 560), k)
  yaw = g(35, 55) if view == 0 else g(125, 145)
  m = calibration.CameraModel(view, W, H, lens, 130.0, (g(2.0, 3.0), g(0.8, 1.0), g(0.7, 1.1)), yaw, g(15, 35), g(-10, 10))
  return m if side == "left" else mirror_model(m)


def mirror_model(m):
  lens = calibration.Lens(m.lens.fx, m.lens.fy, m.width - 1 - m.lens.cx, m.lens.cy, m.lens.k)
  p = (m.position[0], -m.position[1], m.position[2])
  return calibration.CameraModel(m.cam, m.width, m.height, lens, m.hfov_deg, p, -m.yaw_deg, m.pitch_down_deg, -m.roll_deg)


def example(side):
  return OM.load_outlines(EXAMPLE) if side == "left" else OM.load_outlines(mirrored_outline_doc())


def camera(m, outline, side="left", view=0):
  c = PwCamera()
  c.side, c.view = 0 if side == "left" else 1, view
  l = m.lens
  c.lens.fx, c.lens.fy, c.lens.cx, c.lens.cy, c.lens.width, c.lens.height = l.fx, l.fy, l.cx, l.cy, m.width, m.height
  c.lens.k[:] = l.k
  c.R[:] = m.rotation().ravel().tolist()
  c.p[:] = m.position
  c.n_poly = len(outline.polygons)
  for i, poly in enumerate(outline.polygons):
    c.poly_n[i] = len(poly)
    for j, (u, v) in enumerate(poly):
      c.poly[i][j][0], c.poly[i][j][1] = u, v
  h = outline.handle
  if h is not None:
    c.has_handle = 1
    c.handle_box[:] = h.box
    c.handle_max_width, c.handle_grow_px, c.handle_grow_radius = h.max_width, h.grow_px, h.grow_radius
  return c


class Nat:
  def __init__(self, m, outline, side="left", view=0, zone=ZCFG):
    z = N.ZoneConfig()
    for name, _ in N.ZoneConfig._fields_:
      setattr(z, name, getattr(zone, name))
    self.cam = camera(m, outline, side, view)
    self.h = api().new(C.byref(self.cam), C.byref(z))

  def __del__(self):
    if getattr(self, "h", None):
      api().free(self.h)

  def own(self, t, cls, kx, ky):
    n = len(t)
    t = np.ascontiguousarray(t, float)
    cls = np.ascontiguousarray(cls, np.int32)
    kxy = np.ascontiguousarray(np.concatenate([kx, ky], 1), float)
    out = np.zeros(n, np.int32)
    api().own(self.h, n, ptr(t), ptr(cls), ptr(kxy), ptr(out))
    return out

  def spots(self):
    out = np.zeros(32)
    n = api().spots(self.h, ptr(out))
    return out[:4 * n].reshape(n, 4).tolist()

  def line_rays(self, lines, cfg=None):
    counts = np.array([len(u) for u, _ in lines], np.int32)
    xs = np.ascontiguousarray(np.concatenate([u for u, _ in lines] + [[]]), float)
    ys = np.ascontiguousarray(np.concatenate([v for _, v in lines] + [[]]), float)
    cap = 4 * int(counts.sum()) + 1
    az, rng = np.zeros(cap), np.zeros(cap)
    n = api().line_rays(self.h, len(lines), ptr(counts), ptr(xs), ptr(ys), cfg_ptr(cfg), cap, ptr(az), ptr(rng))
    assert n < cap
    return az[:n], rng[:n]


def cfg_array(world=None, meas=None):
  """the constants in the order of world_config.def"""
  out = []
  for obj in (world or WorldConfig(), meas or ME.MeasureConfig()):
    for v in vars(obj).values():
      out.extend(v if isinstance(v, tuple) else [v])
  return np.array(out, float)


def cfg_ptr(a):
  return None if a is None else ptr(a)


def det(cls, score, kx, ky, vis):
  d = PwDet()
  d.cls, d.score = cls, score
  d.kx[:], d.ky[:], d.vis[:] = list(kx), list(ky), list(vis)
  return d


def same_meas(got: Meas, want: ME.BoxMeas):
  assert (got.cls, got.own, bool(got.from_corners), bool(got.has_az)) == (want.cls, want.own, want.from_corners, want.az is not None)
  close("meas.score", got.score, want.score)
  close("meas.origin", list(got.origin), want.origin)
  close("meas.lens_h", got.lens_h, want.lens_height)
  close("meas.az", got.az, math.nan if want.az is None else want.az, angle=True)
  for name, w in (("lr", want.lr), ("s_az", want.sigma_az), ("s_lr", want.sigma_lr), ("s_b", want.sigma_bias)):
    close("meas." + name, getattr(got, name), math.nan if w is None else w)
  close("meas.pt_az", list(got.pt_az), want.pt_az, angle=True)
  close("meas.pt_R", list(got.pt_R), want.pt_R)
  close("meas.pt_th", list(got.pt_th), want.pt_theta)
  assert [bool(x) for x in got.pt_ok] == want.pt_ok.tolist() and [bool(x) for x in got.pt_cut] == want.pt_cut.tolist()


def random_boxes(rng, n, outline):
  """boxes all over the picture, many near the edges of our outline and in the handle region, some partly or wholly outside the picture."""
  kind = rng.random(n)
  u, v = rng.uniform(-150, W + 150, n), rng.uniform(-100, H + 100, n)
  pts = np.array([p for poly in outline.polygons for p in poly], float)
  near = kind < 0.45
  k = rng.integers(0, len(pts), n)
  u = np.where(near, pts[k, 0] + rng.uniform(-200, 200, n), u)
  v = np.where(near, pts[k, 1] + rng.uniform(-200, 100, n), v)
  hw, hh = np.exp(rng.uniform(np.log(2), np.log(300), n)), np.exp(rng.uniform(np.log(1), np.log(90), n))
  if outline.handle is not None:
    b = outline.handle.box
    at = (kind >= 0.45) & (kind < 0.6)
    u = np.where(at, rng.uniform(b[0] - 60, b[2] + 60, n), u)
    v = np.where(at, rng.uniform(b[1] - 60, b[3] + 60, n), v)
    hw, hh = np.where(at, rng.uniform(2, 100, n), hw), np.where(at, rng.uniform(1, 40, n), hh)
  sx, sy = np.array([1, 1, -1, -1]), np.array([1, -1, -1, 1])
  kx = np.concatenate([u[:, None] + sx * hw[:, None] + rng.normal(0, 2, (n, 4)), u[:, None]], 1)
  ky = np.concatenate([v[:, None] + sy * hh[:, None] + rng.normal(0, 2, (n, 4)), v[:, None]], 1)
  return np.round(kx * 16) / 16, np.round(ky * 16) / 16


# ================================================================================================ lens
def test_lens_rays_table_and_rising_end():
  rng = np.random.default_rng(1)
  outline = example("left").view("left", "front")
  for trial in range(120):
    m = model(rng, view=trial % 2, wild=trial >= 20)
    nat = Nat(m, outline)
    uv = np.round(np.stack([rng.uniform(-300, W + 300, 300), rng.uniform(-300, H + 300, 300)], 1) * 8) / 8
    uv[0] = (m.lens.cx, m.lens.cy)
    uv[1] = (math.nan, 10.0)
    uv[2] = (math.inf, 10.0)
    uv[3] = (1e7, -1e7)
    n = len(uv)
    ray, theta, ok, size = np.zeros((n, 3)), np.zeros(n), np.zeros(n, np.int32), np.zeros(1, np.int32)
    end = api().rays_of(nat.h, n, ptr(uv), ptr(ray), ptr(theta), ptr(ok), ptr(size))
    close("rising_end", end, rising_end(tuple(m.lens.k)), 1e-9, 1e-9)
    assert size[0] == len(VW._inverse_table(tuple(m.lens.k))[0])
    with np.errstate(invalid="ignore", over="ignore"):
      for i in range(n):
        want_ray, want_th = m.pixel_to_ray(float(uv[i, 0]), float(uv[i, 1]))
        assert bool(ok[i]) == bool(np.all(np.isfinite(want_ray))), (i, uv[i], want_ray)
        if ok[i]:
          close("ray", ray[i], want_ray, 1e-9, 2e-9)
          close("theta", theta[i], want_th, 1e-9, 2e-9)
    CASES["pixels"] += n


# ================================================================================================ outline mask
def test_mask_cell_equals_reference():
  rng = np.random.default_rng(2)
  edge = [-0.5, -0.5000001, 0, W - 0.5, W - 0.4999999, 0.5 * (W - 1), 0.5 * (W - 1) - 0.25, 3.5, H, H - 1e-9, -1e-9, math.nan, math.inf, -math.inf]
  for w, h in ((W, H), (1928, 1208), (1922, 1082), (18, 19)):
    us = np.concatenate([edge, rng.uniform(-10, w + 10, 2000), np.arange(-2, 40) - 0.5])
    vs = np.concatenate([edge, rng.uniform(-10, h + 10, 2000), np.arange(-2, 40) - 0.5])
    for u, v in zip(us, rng.permutation(vs), strict=True):
      want = OM.mask_cell(float(u), float(v), w, h, (h // 4, w // 4))
      assert api().mask_cell(u, v, w, h) == (-1 if want is None else want[0] * (w // 4) + want[1]), (u, v, w, h)
      CASES["mask_cell"] += 1


def random_outline(rng, w, h):
  polys = []
  for _ in range(int(rng.integers(1, 4))):
    n = int(rng.integers(3, 12))
    cu, cv, r = rng.uniform(-100, w + 100), rng.uniform(-100, h + 100), rng.uniform(5, 500)
    p = np.stack([cu + rng.uniform(-r, r, n), cv + rng.uniform(-r, r, n)], 1)      # self-crossing and off-picture allowed
    if rng.random() < 0.3:
      p = np.round((p + 0.5) / 4) * 4 - 0.5                                        # vertices and edges exactly on cell centres
      p[1] = p[0]                                                                  # ... and a zero-length edge
    polys.append(tuple((float(a), float(b)) for a, b in p))
  handle = None
  if rng.random() < 0.6:
    a, b = polys[0][0]
    handle = OM.Handle((a - 30, b - 20, a + 30, b + 20), float(rng.uniform(20, 200)), float(rng.uniform(-10, 60)), float(rng.uniform(0, 150)))
  return OM.OutlineView("left", "front", w, h, tuple(polys), handle)


def test_body_mask_equals_reference():
  rng = np.random.default_rng(3)
  outlines = [example(s).view(s, v) for s in ("left", "right") for v in ("front", "rear")]
  outlines += [random_outline(rng, *((W, H) if i % 2 else (642, 362))) for i in range(40)]
  cells = 0
  for o in outlines:
    m = model(None)
    m = calibration.CameraModel(0, o.width, o.height, m.lens, 130.0, m.position, 45.0, 20.0, 0.0)
    cam = camera(m, o)
    for margin, growth in ((0.0, False), (12.0, True), (-3.0, True), (float(rng.uniform(0, 40)), bool(rng.integers(2)))):
      want = OM.BodyMask(o, margin, growth).mask
      got = np.zeros(want.shape, np.uint8)
      api().mask(C.byref(cam), margin, int(growth), ptr(got))
      assert np.array_equal(got.astype(bool), want), (o, margin, growth, np.argwhere(got.astype(bool) != want)[:5])
      cells += want.size
  CASES["mask cells"] += cells


# ================================================================================================ own-car rule
@pytest.mark.parametrize("side", ["left", "right"])
def test_100000_random_boxes_same_level_and_same_handle_memory(side):
  rng = np.random.default_rng(4)
  seen = Counter()
  for view, name in enumerate(("front", "rear")):
    m = model(None, side, view)
    outline = example(side).view(side, name)
    ref = OM.OwnCarFilter(outline, m, OM.Footprint(ZCFG.ego_rear, ZCFG.ego_front, ZCFG.ego_half_width))
    nat = Nat(m, outline, side, view)
    n = 50000
    kx, ky = random_boxes(np.random.default_rng(100 + view), n, example("left").view("left", name))
    if side == "right":
      kx = W - 1 - kx
    bad = rng.integers(0, n, 100)
    kx[bad[:50], rng.integers(0, 5, 50)] = math.nan
    ky[bad[50:], rng.integers(0, 5, 50)] = math.inf
    cls = rng.integers(0, 5, n)
    t = np.cumsum(rng.uniform(0.0, 0.004, n))
    got = nat.own(t, cls, kx, ky)
    want = np.array([ref.box(float(t[i]), int(cls[i]), kx[i].tolist(), ky[i].tolist()).level for i in range(n)])
    assert np.array_equal(got, want), np.nonzero(got != want)[0][:10]
    assert nat.spots() == ref.handle_spots.spots
    seen.update(want.tolist())
    CASES["own-car boxes"] += n
  assert min(seen[0], seen[1], seen[2]) > 1000, seen


@pytest.mark.parametrize("side", ["left", "right"])
def test_handle_memory_over_a_minute_and_more_spots_than_it_holds(side):
  """60 s of boxes standing, drifting and jumping in the handle region, with gaps, more than 8 places at once and an old picture now and then."""
  rng = np.random.default_rng(5)
  m = model(None, side, 1)
  outline = example(side).view(side, "rear")
  ref = OM.OwnCarFilter(outline, m, None)
  nat = Nat(m, outline, side, 1, ZoneConfig(ego_front=-50.0, ego_rear=50.0, ego_half_width=-5.0))     # an empty footprint: the handle rule alone
  u0, v0, u1, v1 = outline.handle.box
  t, places, verdicts = 0.0, [], Counter()
  for step in range(1200):
    t += 0.05 if rng.random() > 0.01 else 1.3
    if step % 200 == 0:
      places = [(rng.uniform(u0 - 30, u1 + 30), rng.uniform(v0 - 30, v1 + 30)) for _ in range(3 + step // 100)]
    for _ in range(int(rng.integers(0, 6))):
      u, v = places[int(rng.integers(len(places)))]
      u, v = u + rng.normal(0, 3), v + rng.normal(0, 3)
      kx = [u + 10, u + 10, u - 10, u - 10, u]
      ky = [v + 4, v - 4, v - 4, v + 4, v]
      tt = t - (0.4 if rng.random() < 0.02 else 0.0)
      got = int(nat.own([tt], [0], np.array([kx]), np.array([ky]))[0])
      v_ = ref.box(tt, 0, kx, ky)
      assert got == v_.level, (step, v_)
      verdicts[v_.reason] += 1
      assert nat.spots() == ref.handle_spots.spots, step
      CASES["handle boxes"] += 1
  assert verdicts["handle"] > 100 and len(verdicts) > 1, verdicts
  got = int(nat.own([math.nan], [0], np.array([kx]), np.array([ky]))[0])
  assert got == ref.box(math.nan, 0, kx, ky).level
  np.testing.assert_array_equal(np.array(nat.spots()), np.array(ref.handle_spots.spots))      # NaN first / last seen


def one_own(f, cls, kx, ky):
  return int(f.own([0.0], [cls], np.array([kx], float), np.array([ky], float))[0])


def test_every_answer_of_the_rule_at_its_limits():
  """named places of the example outline: on the body, part on it, off it, outside the picture, the trusted lens angle, footprint limits."""
  outline = example("left").view("left", "rear")
  m = model(None, "left", 1)
  wide = ZoneConfig(ego_front=8.0, ego_rear=-8.0, ego_half_width=3.0)
  for zone in (ZCFG, wide):
    ref = OM.OwnCarFilter(outline, m, OM.Footprint(zone.ego_rear, zone.ego_front, zone.ego_half_width))
    nat = Nat(m, outline, "left", 1, zone)
    for u in range(0, W + 41, 40):
      for v in range(0, H + 41, 40):
        for cls, hw in ((0, 30), (1, 250), (2, 30)):
          kx, ky = [u + hw, u + hw, u - hw, u - hw, u], [v + 4, v - 4, v - 4, v + 4, v]
          assert one_own(nat, cls, kx, ky) == ref.box(0.0, cls, kx, ky).level, (u, v, cls, hw)
          CASES["own-car boxes"] += 1
  # corners on the body one by one: 0 .. 4 corners, centre on and off
  ref = OM.OwnCarFilter(outline, m, None)
  nat = Nat(m, outline, "left", 1, ZoneConfig(ego_front=-50.0, ego_rear=50.0, ego_half_width=-5.0))
  on, off = (1300.0, 950.0), (500.0, 300.0)
  got = {}
  for centre in (on, off):
    for k in range(5):
      pts = [on] * k + [off] * (4 - k) + [centre]
      kx, ky = [p[0] for p in pts], [p[1] for p in pts]
      got[(centre == on, k)] = one_own(nat, 0, kx, ky)
      assert got[(centre == on, k)] == ref.box(0.0, 0, kx, ky).level
  assert got[(True, 0)] == OM.PARTIAL and got[(False, 3)] == OM.OWN and got[(False, 2)] == OM.CLEAR


def test_footprint_limits_to_the_micrometre():
  """road points lying just inside / outside the rear, front and side limits of the footprint with its margins."""
  far = OM.OutlineView("left", "rear", W, H, (((0.0, 0.0), (1.0, 0.0), (0.0, 1.0)),))      # no body: the footprint alone decides
  levels = Counter()
  for view in (0, 1):
    m = model(None, "left", view)
    ref = OM.OwnCarFilter(far, m, None)
    rng = np.random.default_rng(6 + view)
    done = 0
    while done < 40:
      u, v = float(rng.integers(0, W * 4)) / 4, float(rng.integers(0, H * 4)) / 4
      g = ref.road_point(u, v)
      if g is None:
        continue
      done += 1
      x, y = float(g[0]), float(g[1])
      for d in (1e-6, -1e-6):
        for zone in (ZoneConfig(ego_rear=x + 0.37 + d, ego_front=x + 5.0, ego_half_width=abs(y)),
                     ZoneConfig(ego_rear=x - 5.0, ego_front=x - 0.13 + d, ego_half_width=abs(y)),
                     ZoneConfig(ego_rear=x - 5.0, ego_front=x + 5.0, ego_half_width=abs(y) - 0.67 + d)):
          ref.footprint = OM.Footprint(zone.ego_rear, zone.ego_front, zone.ego_half_width)
          nat = Nat(m, far, "left", view, zone)
          kx, ky = [u] * 5, [v] * 5
          want = ref.box(0.0, 0, kx, ky).level
          assert one_own(nat, 0, kx, ky) == want, (u, v, d, zone)
          levels[want] += 1
          CASES["footprint limits"] += 1
  assert levels[OM.OWN] > 50 and levels[OM.CLEAR] > 50, levels


# ================================================================================================ measurement
def random_det(rng, k):
  cls = int(rng.integers(0, 5))
  u, v = rng.uniform(-100, W + 100), rng.uniform(100, H + 100)
  hw, hh = math.exp(rng.uniform(math.log(2), math.log(400))), math.exp(rng.uniform(0, math.log(100)))
  kx = [u + hw, u + hw, u - hw, u - hw, u]
  ky = [v + hh, v - hh, v - hh, v + hh, v]
  kx = [a + rng.normal(0, 3) for a in kx]
  ky = [a + rng.normal(0, 3) for a in ky]
  vis = [float(x) for x in np.where(rng.random(5) < 0.2, rng.uniform(0, 0.6, 5), rng.uniform(0.3, 1, 5))]
  score = float(rng.uniform(0.1, 1))
  if k % 97 == 0:
    bad = (math.nan, math.inf, -math.inf)[int(rng.integers(3))]
    which = int(rng.integers(4))
    if which == 3:
      score = bad
    else:
      (kx, ky, vis)[which][int(rng.integers(5))] = bad
  return cls, score, kx, ky, vis


def test_measure_and_placing_by_corners_equal_reference():
  rng = np.random.default_rng(7)
  outline = example("left").view("left", "front")
  other = ME.MeasureConfig(across_m=0.2, az_min=0.01, corr=1.5, r_fast=0.1, el=0.01, b_sig=0.4, b_near=0.2, b_far=0.6, b_kappa=0.5, b_cam=0.3,
                           edge_deg=(40.0, 55.0, 70.0), edge_factor=(1.5, 2.0, 7.0), trust_rad=0.9, corner_sigma_m=0.7, corner_max_range=12.0,
                           border_px=40.0, min_vis=0.6, min_down=0.05, max_range=30.0)
  outcomes = Counter()
  for trial in range(60):
    m = model(rng, ("left", "right")[trial % 2], (trial // 2) % 2, wild=trial >= 40)
    nat = Nat(m, outline)
    mc = other if trial % 5 == 4 else ME.MeasureConfig()
    cfg = cfg_array(meas=mc)
    for k in range(200):
      cls, score, kx, ky, vis = random_det(rng, k)
      with np.errstate(invalid="ignore"):
        want = ME.measure(m, cls, score, kx, ky, vis, mc, own=k % 2)
      got = Meas()
      ok = api().measure(nat.h, C.byref(det(cls, score, kx, ky, vis)), k % 2, ptr(cfg), C.byref(got))
      assert bool(ok) == (want is not None), (trial, k, kx, ky, vis)
      CASES["measure"] += 1
      if want is None:
        outcomes["none"] += 1
        continue
      same_meas(got, want)
      outcomes["no centre" if want.az is None else "corners" if want.from_corners else "good"] += 1
      heading = float(rng.uniform(-math.pi, math.pi)) if k % 50 else math.nan
      length, width = float(rng.uniform(0.5, 15)), float(rng.uniform(0.4, 3))
      want2 = ME.centre_from_corners(want, heading, length, width, mc)
      got2 = Meas()
      ok2 = api().corners(C.byref(got), heading, length, width, ptr(cfg), C.byref(got2))
      assert bool(ok2) == (want2 is not None)
      CASES["corner placing"] += 1
      if want2 is not None:
        same_meas(got2, want2)
        outcomes["placed"] += 1
  assert all(outcomes[x] > 100 for x in ("none", "no centre", "corners", "good", "placed")), outcomes


def test_no_measurement_from_a_lens_on_or_under_the_road():
  outline = example("left").view("left", "front")
  for z in (0.0, -0.5):
    m = model(None)
    m.position = (m.position[0], m.position[1], z)
    nat = Nat(m, outline)
    d = det(0, 0.9, [900] * 5, [800] * 5, [1] * 5)
    assert ME.measure(m, 0, 0.9, [900] * 5, [800] * 5, [1] * 5) is None
    assert api().measure(nat.h, C.byref(d), 0, None, C.byref(Meas())) == 0


def test_slow_error_functions_equal_reference():
  rng = np.random.default_rng(8)
  for R in [0.0, 0.5, 3.0, 3.000001, 6.999999, 7.0, 14.0, 14.5, 90.0, math.inf, math.nan, *rng.uniform(0, 40, 500)]:
    close("bias_sigma", api().bias_sigma(R, None), ME.range_bias_sigma(float(R)))
    CASES["bias"] += 1
  for a in [0.0, math.pi, -math.pi, 2 * math.pi, 100.0, math.nan, *rng.uniform(-10, 10, 500)]:
    for changed in (0, 1):
      close("bias_keep", api().bias_keep(a, changed, None), ME.bias_keep(float(a), bool(changed)))
      CASES["bias"] += 1


# ================================================================================================ what a camera sees
def test_view_chance_equals_reference():
  rng = np.random.default_rng(9)
  outline = example("left").view("left", "front")
  values = Counter()
  for trial in range(12):
    m = model(rng, ("left", "right")[trial % 2], (trial // 2) % 2)
    nat = Nat(m, outline)
    wc = WorldConfig() if trial % 4 else WorldConfig(view_target_h=1.0, view_max_deg=70.0, view_margin_px=-50.0, view_deg1=30.0, view_deg2=50.0,
                                                      view_pd1=0.9, view_pd2=0.6, view_pd3=0.1, view_near=10.0, view_far_floor=0.3)
    cfg = cfg_array(wc)
    f = VW.view_fn(m, wc)
    az = np.concatenate([rng.uniform(-math.pi, math.pi, 1000), [math.nan, 0.0, math.pi]])
    dist = np.concatenate([np.exp(rng.uniform(math.log(0.1), math.log(200), 1000)), [5.0, math.nan, 25.0]])
    for a, r in zip(az, dist, strict=True):
      want = f(float(a), float(r))
      close("view_pd", api().view_pd(nat.h, a, r, ptr(cfg)), want)
      values[round(want, 3)] += 1
      CASES["view"] += 1
  assert len(values) > 8, values


def random_lines(rng, outline):
  lines = []
  pts = np.array([p for poly in outline.polygons for p in poly], float)
  for _ in range(int(rng.integers(0, 7))):
    n = int(rng.choice([0, 1, 2, 3, 8, 30, 120]))
    a = np.array([rng.uniform(-200, W + 200), rng.uniform(-100, H + 100)])
    b = pts[int(rng.integers(len(pts)))] + rng.uniform(-100, 100, 2) if rng.random() < 0.7 else np.array([rng.uniform(-200, W + 200), rng.uniform(0, H)])
    s = np.linspace(0, 1, n)
    u = a[0] + s * (b[0] - a[0]) + rng.normal(0, 15, n)
    v = a[1] + s * (b[1] - a[1]) + rng.normal(0, 15, n)
    if n and rng.random() < 0.15:
      u[int(rng.integers(n))] = (math.nan, math.inf, -math.inf, 1e7)[int(rng.integers(4))]
    lines.append((u, v))
  return lines


@pytest.mark.parametrize("side", ["left", "right"])
def test_line_rays_same_count_and_values(side):
  rng = np.random.default_rng(10)
  other = WorldConfig(ray_max_theta=1.0, ray_far=50.0, ray_min_down=0.1)
  total = Counter()
  for trial in range(24):
    view = trial % 2
    m = model(rng, side, view, wild=trial >= 18)
    models = (m, None) if view == 0 else (None, m)
    wc = other if trial % 6 == 5 else WorldConfig()
    fe = PodFrontEnd(models, ZCFG, example(side), side, world_cfg=wc)
    nat = Nat(m, example(side).view(side, ("front", "rear")[view]), side, view)
    cfg = cfg_array(wc)
    for _ in range(40):
      lines = random_lines(rng, fe.filters[view].outline)
      with np.errstate(invalid="ignore", over="ignore"):
        az, dist = fe.rays(view, lines)
      got_az, got_dist = nat.line_rays(lines, cfg)
      assert len(got_az) == len(az), (trial, len(got_az), len(az))
      close("ray.az", got_az, az, angle=True)
      close("ray.range", got_dist, dist)
      total["rays"] += len(az)
      total["far"] += int(np.sum(dist == wc.ray_far))
      CASES["line pictures"] += 1
  assert total["rays"] > 20000 and total["far"] > 100, total
  CASES["rays"] += total["rays"]


def test_runs_of_one_point_off_the_body_are_dropped():
  """a line that leaves our body for a single interpolated point gives nothing there."""
  outline = OM.OutlineView("left", "front", W, H, (((0.0, 500.0), (1920.0, 500.0), (1920.0, 1080.0), (0.0, 1080.0)),))
  m = model(None)
  ref = OM.OwnCarFilter(outline, m, None)
  nat = Nat(m, outline)
  fe = PodFrontEnd((m, None), ZCFG, OM.Outlines([outline]), "left")
  for vs in ([800, 800, 300, 800, 800], [300, 800, 800], [800, 300], [300, 300], [300, 800, 300, 800, 300, 800]):
    for n_rep in (1, 2, 3):
      u = np.linspace(600, 1300, len(vs) * n_rep)
      v = np.repeat(np.array(vs, float), n_rep)
      az, dist = fe.rays(0, [(u, v)])
      got = nat.line_rays([(u, v)])
      assert len(got[0]) == len(az), (vs, n_rep)
      close("ray.az", got[0], az, angle=True)
  assert ref.line(np.array([1.0, 2.0, 3.0]), np.array([800.0, 300.0, 800.0])) == []
  assert len(nat.line_rays([])[0]) == 0


@pytest.mark.parametrize("side", ["left", "right"])
def test_one_camera_over_many_pictures_equals_the_reference_front_end(side):
  """boxes of one picture through the rule and the measurement, in the order sent, own car left out, handle memory carried on."""
  rng = np.random.default_rng(11)
  kept = Counter()
  for view in (0, 1):
    m = model(None, side, view)
    outline = example(side).view(side, ("front", "rear")[view])
    fe = PodFrontEnd((m, None) if view == 0 else (None, m), ZCFG, example(side), side)
    nat = Nat(m, outline, side, view)
    out = (Meas * 64)()
    stuck = random_boxes(rng, 6, example("left").view("left", ("front", "rear")[view]))
    for k in range(600):
      t = 0.05 * k
      kx, ky = random_boxes(rng, int(rng.integers(0, 6)), example("left").view("left", ("front", "rear")[view]))
      kx, ky = np.concatenate([kx, stuck[0][:2]]), np.concatenate([ky, stuck[1][:2]])
      if side == "right":
        kx = W - 1 - kx
      dets = [(int(rng.integers(0, 5)), float(rng.uniform(0.1, 1)), x.tolist(), y.tolist(), [1.0] * 5) for x, y in zip(kx, ky, strict=True)]
      want = fe.boxes(view, t, dets, 0.0, 0.0)
      arr = (PwDet * len(dets))(*[det(*d) for d in dets])
      n = api().boxes(nat.h, t, arr, len(dets), None, out)
      assert n == len(want), (view, k)
      for i in range(n):
        same_meas(out[i], want[i])
      kept["kept"] += n
      kept["left out"] += len(dets) - n
      CASES["pictures"] += 1
    assert api().boxes(nat.h, 100.0, None, 0, None, out) == 0
  assert kept["kept"] > 500 and kept["left out"] > 500, kept


@pytest.mark.parametrize("side", ["left", "right"])
def test_the_count_of_withheld_boxes_equals_the_reference(side):
  """rules.py 3c: vehicle boxes the own-car filter withholds that reach into the zone, picture by picture."""
  rng = np.random.default_rng(14)
  total = Counter()
  for view in (0, 1):
    m = model(None, side, view)
    outline = example(side).view(side, ("front", "rear")[view])
    zone = ZoneConfig(ego_front=3.5, ego_rear=-1.0, ego_half_width=0.9)
    fe = PodFrontEnd((m, None) if view == 0 else (None, m), zone, example(side), side)
    nat = Nat(m, outline, side, view, zone)
    for k in range(1500):
      t = 0.05 * k
      kx, ky = random_boxes(rng, int(rng.integers(1, 7)), example("left").view("left", ("front", "rear")[view]))
      if side == "right":
        kx = W - 1 - kx
      # scores on and around the limit, every class
      dets = [(int(rng.integers(0, 5)), float(rng.choice([0.2999999, 0.3, 0.6, 0.9])), x.tolist(), y.tolist(), [1.0] * 5)
              for x, y in zip(kx, ky, strict=True)]
      fe.boxes(view, t, dets, 0.0, 0.0)
      got = api().withheld(nat.h, t, (PwDet * len(dets))(*[det(*d) for d in dets]), len(dets), None, fe.rules.withheld_score)
      assert got == fe.withheld[view], (view, k)
      total[min(got, 2)] += 1
  assert total[0] > 100 and total[1] + total[2] > 100, total


def test_the_centre_is_not_a_corner_of_a_withheld_box():
  """rules.py 3c asks for a road corner in the zone; a centre keypoint there with every corner in the sky is not one."""
  zone = ZoneConfig(ego_front=3.5, ego_rear=-1.0, ego_half_width=0.9)
  x0, x1, (y0, y1) = zone.bsz(1)
  found = 0
  for view, name in enumerate(("front", "rear")):
    m = model(None, "left", view)
    fe = PodFrontEnd((m, None) if view == 0 else (None, m), zone, example("left"), "left")
    nat = Nat(m, example("left").view("left", name), "left", view, zone)
    for u in range(0, W, 16):
      for v in range(0, H, 16):
        kx, ky = [float(u)] * 5, [-4000.0] * 4 + [float(v)]
        g = fe.filters[view].road_point(u, v)
        why = fe.filters[view].box(0.0, 0, kx, ky, 0.0, 0.0).reason
        if why not in ("partial", "inside") or g is None or not (x0 <= g[0] <= x1 and y0 <= g[1] <= y1):
          continue
        found += 1
        assert not fe.speaks_against_empty(view, 0, 0.9, kx, ky, why)
        dets = (PwDet * 1)(det(0, 0.9, kx, ky, [1.0] * 5))
        assert api().withheld(nat.h, 0.0, dets, 1, None, 0.3) == 0, (view, u, v)
  assert found > 0


def test_right_side_is_the_exact_mirror_of_the_left():
  """same made-up scene, mirrored camera, outline and pictures: the same levels and ranges, the direction with its sign changed, to the last bit
  (to 1e-12 for angles, where the last bit of atan2 near pi may differ)."""
  rng = np.random.default_rng(12)
  for view, name in enumerate(("front", "rear")):
    left = model(None, "left", view)
    a = Nat(left, example("left").view("left", name), "left", view)
    b = Nat(mirror_model(left), example("right").view("right", name), "right", view)
    n = 50000
    kx, ky = random_boxes(rng, n, example("left").view("left", name))
    cls, t = rng.integers(0, 5, n), np.cumsum(rng.uniform(0.0, 0.004, n))
    mx = W - 1 - kx[:, [1, 0, 3, 2, 4]]                    # FL FR RR RL: left and right corners trade places
    my = ky[:, [1, 0, 3, 2, 4]]
    la, lb = a.own(t, cls, kx, ky), b.own(t, cls, mx, my)
    assert np.array_equal(la, lb), np.nonzero(la != lb)[0][:10]
    assert [[W - 1 - s[0], *s[1:]] for s in a.spots()] == b.spots()
    for i in range(0, n, 50):
      d1 = det(int(cls[i]), 0.5, kx[i], ky[i], [1] * 5)
      d2 = det(int(cls[i]), 0.5, mx[i], my[i], [1] * 5)
      m1, m2 = Meas(), Meas()
      ok = api().measure(a.h, C.byref(d1), 0, None, C.byref(m1))
      assert ok == api().measure(b.h, C.byref(d2), 0, None, C.byref(m2))
      if ok:
        assert (m1.from_corners, m1.has_az) == (m2.from_corners, m2.has_az)
        for x in ("lr", "s_az", "s_lr", "s_b"):
          close("mirror." + x, getattr(m2, x), getattr(m1, x), 0, 1e-12)
        close("mirror.az", m2.az, -m1.az, 0, 1e-12, angle=True)
    for _ in range(30):
      lines = random_lines(rng, example("left").view("left", name))
      az, dist = a.line_rays(lines)
      az2, dist2 = b.line_rays([(W - 1 - u, v) for u, v in lines])
      assert len(az) == len(az2)
      close("mirror.ray.az", az2, -az, 0, 1e-12, angle=True)
      close("mirror.ray.range", dist2, dist, 1e-12, 1e-12)
    CASES["mirrored boxes"] += n


def test_zz_report():
  print("\ncases:", dict(CASES))
  print("largest differences:", json.dumps({k: float(f"{v:.2g}") for k, v in sorted(WORST.items())}))
