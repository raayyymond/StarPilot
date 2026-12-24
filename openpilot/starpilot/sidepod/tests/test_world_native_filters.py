"""Native motion guesses and shape (world_filters.cpp) against the Python reference (track/world/filters.py, shape.py).  Owner: package 2.

Every input is made here from a few numbers and seeded random states.  Each side gets the same input; one function at a time must agree to
1e-9 relative + 1e-9 absolute, discrete results exactly.  The long runs carry each side's own state, so that drift would show."""
import ctypes as C
import math

import numpy as np
import pytest

from openpilot.starpilot.sidepod.tests.native_api import needs_test_api, require_test_api
from openpilot.starpilot.sidepod.track import native as N
from openpilot.starpilot.sidepod.track.world import filters as F
from openpilot.starpilot.sidepod.track.world import shape as S
from openpilot.starpilot.sidepod.track.world.config import WorldConfig
from openpilot.starpilot.sidepod.track.world.tracker import Track
from openpilot.starpilot.sidepod.track.zone import ZoneConfig

PREFIX = "pt_test_world_filters_"
FUNCS = ("start_states", "predict", "forget", "innovation", "update", "update_scalar", "shape_init", "shape_update", "overlap", "keep_off_ego")
pytestmark = needs_test_api(*(PREFIX + f for f in FUNCS))
CFG = WorldConfig()
WORST = {}                                     # what -> largest absolute difference seen (printed by the last test)
D, I = C.POINTER(C.c_double), C.POINTER(C.c_int)


def native(name, restype, *argtypes):
  require_test_api(PREFIX + name)
  f = getattr(N.lib(), PREFIX + name)
  f.restype, f.argtypes = restype, list(argtypes)
  return f


def buf(a):
  """a C-contiguous private copy and its pointer."""
  a = np.array(a, dtype=np.float64, order="C").reshape(-1)
  return a, a.ctypes.data_as(D)


def ibuf(a):
  a = np.array(a, dtype=np.int32).reshape(-1)
  return a, a.ctypes.data_as(I)


def same(what, got, want, rel=1e-9, abs_=1e-9):
  got, want = np.asarray(got, float).reshape(-1), np.asarray(want, float).reshape(-1)
  assert got.shape == want.shape, what
  assert np.array_equal(np.isnan(got), np.isnan(want)), (what, got, want)
  inf = np.isinf(want)
  assert np.array_equal(inf, np.isinf(got)) and np.array_equal(got[inf], want[inf]), (what, got, want)
  fin = np.isfinite(want)
  if fin.any():
    d = np.abs(got[fin] - want[fin])
    WORST[what] = max(WORST.get(what, 0.0), float(d.max()))
    assert (d <= abs_ + rel * np.abs(want[fin])).all(), (what, float(d.max()), got, want)


# ------------------------------------------------------------ the native side, one wrapper per function
def c_start(O, az, R, sa, sr, sb, psi):
  f = native("start_states", None, D, D, D, D, D)
  _, pin = buf([O[0], O[1], az, R, sa, sr, sb, psi])
  out = [np.full(n, np.nan) for n in (3, 9, 5, 25)]
  f(pin, *[a.ctypes.data_as(D) for a in out])
  return out[0], out[1].reshape(3, 3), out[2], out[3].reshape(5, 5)


def c_predict(k, dt):
  f = native("predict", None, D, D, D, D, D, C.c_double)
  st = [buf(a) for a in (k.xS, k.PS, k.xM, k.PM)]
  p = C.c_double(k.p_stand)
  f(*[s[1] for s in st], C.byref(p), dt)
  k.xS, k.PS, k.xM, k.PM = st[0][0], st[1][0].reshape(3, 3), st[2][0], st[3][0].reshape(5, 5)
  k.p_stand = p.value


def c_forget(k, keep, sb):
  f = native("forget", None, D, D, D, D, C.c_double, C.c_double)
  st = [buf(a) for a in (k.xS, k.PS, k.xM, k.PM)]
  f(*[s[1] for s in st], keep, sb)
  k.xS, k.PS, k.xM, k.PM = st[0][0], st[1][0].reshape(3, 3), st[2][0], st[3][0].reshape(5, 5)


def c_innovation(x, P, az, lr, sa, sr, O, lag):
  f = native("innovation", None, C.c_int, D, D, D, D)
  n = len(x)
  _, px = buf(x)
  _, pP = buf(P)
  _, pm = buf([az, lr, sa, sr, O[0], O[1], lag])
  out = np.full(2 + 2 * n + 2 + 4 + 4 + 2, np.nan)
  f(n, px, pP, pm, out.ctypes.data_as(D))
  o = 2 + 2 * n
  return dict(y=out[:2], H=out[2:o].reshape(2, n), Rn=out[o:o + 2], S=out[o + 2:o + 6].reshape(2, 2),
              Si=out[o + 6:o + 10].reshape(2, 2), d2=out[o + 10], det=out[o + 11])


def c_update(x, P, az, lr, sa, sr, O, lag, gate, raises=False):
  f = native("update", C.c_int, C.c_int, D, D, D, C.c_double)
  (ax, px), (aP, pP) = buf(x), buf(P)
  _, pm = buf([az, lr, sa, sr, O[0], O[1], lag])
  assert f(len(x), px, pP, pm, gate) == int(not raises)      # 0: the native one says the reference raises
  return ax, aP.reshape(len(x), len(x))


def c_scalar(x, P, i, y, var, outlier):
  f = native("update_scalar", C.c_double, C.c_int, D, D, C.c_int, C.c_double, C.c_double, C.c_double)
  (ax, px), (aP, pP) = buf(x), buf(P)
  r = f(len(x), px, pP, i, y, var, outlier)
  return r, ax, aP.reshape(len(x), len(x))


def c_shape_init(cls, psi):
  f = native("shape_init", None, C.c_int, C.c_double, D, D, I)
  hist, size, n = np.full(72, np.nan), np.full(5, np.nan), C.c_int(-1)
  f(cls, psi, hist.ctypes.data_as(D), size.ctypes.data_as(D), C.byref(n))
  return hist, size, n.value


def c_shape_update(k, box, O, psi, row, raises=False):
  f = native("shape_update", C.c_int, I, D, D, C.c_double, C.c_int, C.c_double, D, D, I)
  _, iv = ibuf([k.cls, k.stand, box.centre_ok, *box.pok])
  _, dv = buf([k.xS[0], k.xS[1], *k.xM[:4], k.PM[2, 2], k.PM[3, 3], box.R, box.az, *box.paz, *box.pR])
  _, po = buf(O)
  (hist, ph), (size, ps) = buf(k.hist), buf([k.L, k.vL, k.W, k.vW, k.h])
  n = C.c_int(k.n_shape)
  assert f(iv, dv, po, psi, 0 if row is None else 1, 0.0 if row is None else row, ph, ps, C.byref(n)) == int(not raises)
  k.hist, (k.L, k.vL, k.W, k.vW, k.h), k.n_shape = hist, (float(v) for v in size), n.value


def c_overlap(a, b):
  f = native("overlap", C.c_double, D, D)
  (_, pa), (_, pb) = buf(a), buf(b)
  return f(pa, pb)


def c_keep(x, y, h, L, W, z):
  f = native("keep_off_ego", C.c_double, D, D)
  (_, pa), (_, pz) = buf([x, y, h, L, W]), buf([z.ego_rear, z.ego_front, z.ego_half_width])
  return f(pa, pz)


# ------------------------------------------------------------ random states
def spd(rng, n, scale):
  A = rng.normal(size=(n, n)) * scale
  return A @ A.T + np.diag(rng.uniform(1e-4, 0.05, n))


def scales(n):
  return np.diag([1.0, 1.0, 0.1] if n == 3 else [1.0, 1.0, 2.0, 1.0, 0.1])


def random_meas(rng, x, P, outlier, lag):
  """-> az, lr, sa, sr, O for state x: near its own direction, or far off."""
  O = rng.uniform(-3, 3, 2) + [float(rng.uniform(-500, 500)), float(rng.uniform(-500, 500))]
  x[:2] = O + rng.uniform(0.6, 40) * np.array([math.cos(t := rng.uniform(-math.pi, math.pi)), math.sin(t)])
  d = x[:2] - (x[2:4] * lag if len(x) == 5 else 0) - O
  az, r = math.atan2(d[1], d[0]), max(math.hypot(*d), 0.5)
  k = 8.0 if outlier else 0.3
  return (F.wrap(az + rng.normal() * 0.05 * k), math.log(r) + x[-1] + rng.normal() * 0.15 * k,
          float(rng.uniform(0.006, 0.08)), float(rng.uniform(0.05, 0.5)), O)


class K:
  """the fields filters.py works on."""
  def __init__(self, xS, PS, xM, PM, p):
    self.xS, self.PS, self.xM, self.PM, self.p_stand = xS.copy(), PS.copy(), xM.copy(), PM.copy(), p

  def copy(self):
    return K(self.xS, self.PS, self.xM, self.PM, self.p_stand)

  def check(self, what, other):
    same(what + " xS", other.xS, self.xS)
    same(what + " PS", other.PS, self.PS)
    same(what + " xM", other.xM, self.xM)
    same(what + " PM", other.PM, self.PM)
    same(what + " p_stand", other.p_stand, self.p_stand)


def random_k(rng):
  return K(rng.normal(size=3) * [20, 20, 0.2], spd(rng, 3, scales(3)), rng.normal(size=5) * [20, 20, 8, 3, 0.2], spd(rng, 5, scales(5)),
           float(rng.uniform(0.001, 0.999)))


# ------------------------------------------------------------ one function at a time
def test_start_states():
  rng = np.random.default_rng(1)
  for i in range(2000):
    O = rng.uniform(-200, 200, 2)
    az = float(rng.choice([math.pi, -math.pi, 0.0, math.pi / 2])) if i % 10 == 0 else float(rng.uniform(-4, 4))
    psi = float(rng.uniform(-math.pi, math.pi))
    args = (O, az, float(rng.uniform(0.3, 60)), float(rng.uniform(0.006, 0.1)), float(rng.uniform(0.03, 0.6)), float(rng.uniform(0.0, 0.6)), psi)
    for name, got, want in zip(("xS", "PS", "xM", "PM"), c_start(*args), F.start_states(*args, CFG)):
      same("start " + name, got, want)


@pytest.mark.parametrize("dt", [0.05, 0.0, -0.05, 1e-9, 2.0, 60.0, None])
def test_predict(dt):
  rng = np.random.default_rng(2)
  for _ in range(300):
    py = random_k(rng)
    cpp = py.copy()
    step = float(rng.uniform(0.0, 0.2)) if dt is None else dt
    F.predict(py, step, CFG)
    c_predict(cpp, step)
    py.check("predict", cpp)


def test_forget_bias():
  rng = np.random.default_rng(3)
  for i in range(1500):
    keep = [1.0, 0.9999, math.nextafter(0.9999, 0), 0.0, float("nan")][i] if i < 5 else float(rng.uniform(0, 1.01))
    py = random_k(rng)
    cpp = py.copy()
    sb = float(rng.uniform(0.05, 0.6))
    F.forget_bias(py, keep, sb)
    c_forget(cpp, keep, sb)
    py.check("forget", cpp)
    if keep >= 0.9999:
      assert np.array_equal(cpp.PM, py.PM) and np.array_equal(cpp.xS, py.xS)


@pytest.mark.parametrize("n", [3, 5])
def test_innovation_and_update_10000_random(n):
  rng = np.random.default_rng(10 + n)
  outliers = late = 0
  with np.errstate(all="ignore"):
    for i in range(10000):
      x = rng.normal(size=n) * ([20, 20, 0.2] if n == 3 else [20, 20, 8, 3, 0.2])
      P = spd(rng, n, scales(n))
      lag = float(rng.uniform(0.0, 0.15)) if i % 3 == 0 else 0.0
      late += lag > 0
      az, lr, sa, sr, O = random_meas(rng, x, P, i % 4 == 1, lag)
      w = F.innovation(x, P, n - 1, az, lr, sa, sr, O, lag)
      g = c_innovation(x, P, az, lr, sa, sr, O, lag)
      for name in ("y", "H", "S", "Si", "d2", "det"):
        same(f"innov{n} {name}", g[name], getattr(w, name))
      same(f"innov{n} Rn", g["Rn"], np.diag(w.Rn))
      outliers += w.d2 > CFG.gate
      xw, Pw = x.copy(), P.copy()
      F.update(xw, Pw, w, CFG.gate)
      xg, Pg = c_update(x, P, az, lr, sa, sr, O, lag, CFG.gate)
      same(f"update{n} x", xg, xw)
      same(f"update{n} P", Pg, Pw)
      assert np.array_equal(Pg, Pg.T) and np.linalg.eigvalsh(Pg)[0] > -1e-9
  assert outliers > 1000 and late > 3000 and 10000 - outliers > 5000


@pytest.mark.parametrize("n", [3, 5])
def test_innovation_limits(n):
  """NaN / infinite measurement, the lens at the state (range floor), a lag of the standing state (ignored), a NaN lag."""
  rng = np.random.default_rng(20)
  x = rng.normal(size=n) * 5
  P = spd(rng, n, scales(n))
  cases = [(math.nan, 1.0, 0.1, (0.0, 0.0), 0.0), (0.5, math.nan, 0.1, (0.0, 0.0), 0.0), (0.5, math.inf, 0.1, (0.0, 0.0), 0.0),
           (0.5, 1.0, 0.1, (x[0], x[1]), 0.0), (0.5, 1.0, 0.1, (x[0] + 0.1, x[1]), 0.0), (math.pi, 1.0, 0.1, (x[0] + 9, x[1]), 0.0),
           (-math.pi, 1.0, 0.1, (x[0] + 9, x[1] - 1e-12), 0.0), (0.5, 1.0, 0.1, (0.0, 0.0), 0.1), (0.5, 1.0, 0.1, (0.0, 0.0), -0.1),
           (0.5, 1.0, 0.1, (0.0, 0.0), math.nan), (0.5, 1.0, 0.0, (0.0, 0.0), 0.0)]
  with np.errstate(all="ignore"):
    for az, lr, sa, O, lag in cases:
      O = np.array(O, float)
      w = F.innovation(x, P, n - 1, az, lr, sa, 0.2, O, lag)
      g = c_innovation(x, P, az, lr, sa, 0.2, O, lag)
      for name in ("y", "H", "S", "Si", "d2", "det"):
        same(f"innov-limit{n} {name}", g[name], getattr(w, name))
      xw, Pw = x.copy(), P.copy()
      F.update(xw, Pw, w, CFG.gate)
      xg, Pg = c_update(x, P, az, lr, sa, 0.2, O, lag, CFG.gate)
      same(f"update-limit{n} x", xg, xw)
      same(f"update-limit{n} P", Pg, Pw)


@pytest.mark.parametrize("n", [3, 5])
def test_update_scalar_10000_random(n):
  rng = np.random.default_rng(30 + n)
  outliers = 0
  for i in range(10000):
    x = rng.normal(size=n)
    P = spd(rng, n, scales(n))
    j = n - 1 if i % 5 else int(rng.integers(n))
    var = float(rng.uniform(0.01, 0.5))
    y = np.float64(rng.normal() * (4.0 if i % 4 == 0 else 0.3))
    outliers += y * y / (P[j, j] + var) > CFG.len_outlier ** 2
    xw, Pw = x.copy(), P.copy()
    w = F.update_scalar(xw, Pw, j, y, var, CFG.len_outlier)
    g, xg, Pg = c_scalar(x, P, j, y, var, CFG.len_outlier)
    same(f"scalar{n} ret", g, w)
    same(f"scalar{n} x", xg, xw)
    same(f"scalar{n} P", Pg, Pw)
  assert outliers > 300


@pytest.mark.parametrize("pii,var,y", [(0.0, 0.0, 0.0), (-0.5, 0.1, 0.3)])
def test_update_scalar_reports_what_python_raises(pii, var, y):
  """a variance of zero or less: math.log raises in the reference, the native one answers NaN."""
  x, P = np.zeros(3), np.diag([1.0, 1.0, pii])
  with np.errstate(all="ignore"), pytest.raises(ValueError):
    F.update_scalar(x.copy(), P.copy(), 2, np.float64(y), var, 3.0)
  assert math.isnan(c_scalar(x, P, 2, y, var, 3.0)[0])


def test_update_scalar_infinite_first_residual():
  x, P = np.zeros(3), np.diag([1.0, 1.0, 0.0])
  with np.errstate(all="ignore"):
    xw, Pw = x.copy(), P.copy()
    w = F.update_scalar(xw, Pw, 2, np.float64(0.3), 0.0, 3.0)
  g, xg, Pg = c_scalar(x, P, 2, 0.3, 0.0, 3.0)
  same("scalar-limit", [g, *xg, *Pg.reshape(-1)], [w, *xw, *Pw.reshape(-1)])


def test_shape_init():
  for cls in range(5):
    k = Track(1, 0.0)
    k.cls = cls
    S.init(k, 0.7)
    hist, size, n = c_shape_init(cls, 0.7)
    assert np.array_equal(hist, k.hist) and n == k.n_shape
    assert size.tolist() == [k.L, k.vL, k.W, k.vW, k.h]


# ------------------------------------------------------------ shape update
class Sight:
  pass


def sighting(rng, p, O, heading, L, W, noise=0.02):
  """a box of a rectangle at p with this heading seen from O (world frame)."""
  c, s = math.cos(heading), math.sin(heading)
  G = np.array([[p[0] + c * a * L - s * b * W, p[1] + s * a * L + c * b * W] for a, b in S.CORN]) - O
  b = Sight()
  b.paz = np.arctan2(G[:, 1], G[:, 0]) + rng.normal(0, noise / 3, 4)
  b.pR = np.minimum(np.hypot(G[:, 0], G[:, 1]) * np.exp(rng.normal(0, noise, 4)), 90.0)
  d = p - O
  b.az = math.atan2(d[1], d[0]) + float(rng.normal(0, noise / 3))
  b.R = max(math.hypot(*d) * math.exp(rng.normal(0, noise)), 0.3)
  b.centre_ok = bool(rng.random() < 0.8)
  b.pok = rng.random(4) < 0.93
  return b


def random_shape_track(rng, cls):
  k = Track(1, 0.0)
  k.cls = cls
  S.init(k, float(rng.uniform(-math.pi, math.pi)))
  k.stand = bool(rng.random() < 0.5)
  k.xS = rng.normal(size=3) * [15, 15, 0.1]
  speed = float(rng.choice([0.0, 0.5, 1.0, 1.5, 2.0, 2.5, 6.0, 20.0]))
  a = k.h + float(rng.choice([0.0, math.pi, math.pi / 2])) + float(rng.normal(0, 0.1))   # forwards, reversing, sideways
  k.xM = np.array([k.xS[0] + 0.3, k.xS[1] - 0.2, speed * math.cos(a), speed * math.sin(a), 0.0])
  k.PM = spd(rng, 5, scales(5))
  k.hist = -rng.uniform(0, 30, 72) * (rng.random() < 0.7)
  k.n_shape = int(rng.integers(0, 20))
  k.L, k.W = float(rng.uniform(3, 9)), float(rng.uniform(1.4, 2.8))
  k.vL, k.vW = float(rng.uniform(0.001, 4)), float(rng.uniform(0.001, 0.02))
  return k


def clone(k):
  c = Track(k.id, 0.0)
  for name in ("cls", "stand", "L", "vL", "W", "vW", "h", "n_shape"):
    setattr(c, name, getattr(k, name))
  c.xS, c.xM, c.PM, c.hist = k.xS.copy(), k.xM.copy(), k.PM.copy(), k.hist.copy()
  return c


def check_shape(what, got, want):
  same(what + " hist", got.hist, want.hist)
  assert got.n_shape == want.n_shape, what
  same(what + " h", got.h, want.h)
  same(what + " size", [got.L, got.vL, got.W, got.vW], [want.L, want.vL, want.W, want.vW])


def test_shape_update_10000_random():
  rng = np.random.default_rng(40)
  seen = dict(sized=0, row=0, other=0, velocity=0, none_ok=0)
  with np.errstate(all="ignore"):
    for i in range(10000):
      cls = int(rng.choice([0, 0, 0, 1, 1, 2, 3, 4]))
      k = random_shape_track(rng, cls)
      O = k.pos() + rng.uniform(0.2, 35) * np.array([math.cos(t := rng.uniform(-math.pi, math.pi)), math.sin(t)])
      box = sighting(rng, k.pos(), O, k.h + rng.normal(0, 0.5), k.L, k.W, noise=0.02 if i % 5 else 0.2)
      if i % 17 == 0:
        box.pok = np.zeros(4, bool)
      if i % 23 == 0:
        box.pR = np.array([90.0, 0.4, 90.0, 0.0])          # a corner at the lens, one at the horizon clip
      psi = float(rng.uniform(-math.pi, math.pi))
      row = float(rng.uniform(-math.pi / 2, math.pi / 2)) if i % 4 == 0 else None
      want, got = k, clone(k)
      seen["row"] += row is not None
      seen["other"] += cls > 1
      seen["sized"] += cls <= 1 and bool(box.pok.all())
      seen["none_ok"] += not box.pok.any()
      seen["velocity"] += (not k.stand) and math.hypot(*k.vel()) > CFG.sh_vel_min
      S.update(want, clone_box(box), O, psi, CFG, row)
      c_shape_update(got, box, O, psi, row)
      check_shape("shape", got, want)
  assert all(v > 300 for v in seen.values()), seen


def clone_box(b):
  c = Sight()
  c.__dict__ = {n: (v.copy() if isinstance(v, np.ndarray) else v) for n, v in b.__dict__.items()}
  return c


def test_heading_ties():
  """two bins made equal (within 1e-9) by the histogram: the one nearest the shown heading, then our direction, then the lowest."""
  rng = np.random.default_rng(50)
  ties = 0
  bins = np.arange(72) * 2 * math.pi / 72
  for _ in range(3000):
    k = random_shape_track(rng, 0)
    k.stand = True
    psi = float(rng.integers(-72, 73)) * math.pi / 72
    k.h = float(rng.integers(-72, 73)) * math.pi / 72
    k.n_shape = int(rng.choice([1, 40]))
    i, j = (int(v) for v in rng.choice(72, 2, replace=False))
    if rng.random() < 0.3:
      j = (i + 36) % 72
    prior = CFG.sh_prior_axis * np.maximum(np.cos(2 * (bins - psi)), 0) ** 4 + CFG.sh_prior_quad * np.cos(4 * (bins - psi))
    k.hist = np.zeros(72) - prior
    k.hist[i], k.hist[j] = 50 - prior[i], 50 - prior[j] + float(rng.choice([0.0, 3e-10, -3e-10]))
    box = sighting(rng, k.pos(), k.pos() + [9.0, 4.0], 0.0, 4.6, 1.8)
    box.pok = np.zeros(4, bool)
    H = k.hist + prior
    ties += int((H >= H.max() - 1e-9).sum()) == 2
    got = clone(k)
    S.update(k, clone_box(box), k.pos() + [9.0, 4.0], psi, CFG, None)
    c_shape_update(got, box, got.pos() + [9.0, 4.0], psi, None)
    check_shape("tie", got, k)
  assert ties > 2900


def test_shape_nan_heading_is_left_where_python_raises():
  k = random_shape_track(np.random.default_rng(51), 0)
  k.hist[3] = math.nan
  box = sighting(np.random.default_rng(52), k.pos(), k.pos() + [9.0, 4.0], 0.0, 4.6, 1.8)
  box.pok = np.zeros(4, bool)
  got = clone(k)
  with np.errstate(all="ignore"), pytest.raises(ValueError):
    S.update(k, box, k.pos() + [9.0, 4.0], 0.0, CFG, None)
  h = got.h
  c_shape_update(got, box, got.pos() + [9.0, 4.0], 0.0, None, raises=True)
  assert got.h == h


def test_shape_infinite_box_direction_is_signalled_where_python_raises():
  rng = np.random.default_rng(53)
  k = random_shape_track(rng, 0)
  box = sighting(rng, k.pos(), k.pos() + [9.0, 4.0], 0.0, 4.6, 1.8)
  box.pok, box.az, box.centre_ok = np.ones(4, bool), math.inf, False
  got = clone(k)
  with np.errstate(all="ignore"), pytest.raises(ValueError):
    S.update(k, clone_box(box), k.pos() + [9.0, 4.0], 0.0, CFG, None)
  c_shape_update(got, box, got.pos() + [9.0, 4.0], 0.0, None, raises=True)


def test_update_singular_is_signalled_and_nothing_is_written():
  """a broken P: innovation is regular (d2 = 16 > gate 4), the inflated S is exactly singular, np.linalg.inv raises before x and P change."""
  x, P, O = np.array([1.0, 0.0, 0.0]), np.diag([0.0, -4.0, 0.0]), np.zeros(2)
  n = F.innovation(x, P, 2, 0.0, 4.0, 1.0, 1.0, O)
  assert n.det != 0 and n.d2 > 4.0
  xw, Pw = x.copy(), P.copy()
  with pytest.raises(np.linalg.LinAlgError):
    F.update(xw, Pw, n, 4.0)
  xg, Pg = c_update(x, P, 0.0, 4.0, 1.0, 1.0, O, 0.0, 4.0, raises=True)
  assert np.array_equal(xg, x) and np.array_equal(Pg, P) and np.array_equal(xw, x) and np.array_equal(Pw, P)


# ------------------------------------------------------------ rectangles
def test_overlap():
  rng = np.random.default_rng(60)
  some = 0
  for i in range(10000):
    a = [*rng.uniform(-4, 4, 2), rng.uniform(-math.pi, math.pi), rng.uniform(0.5, 8), rng.uniform(0.5, 2.8)]
    b = [a[0] + rng.normal() * 2, a[1] + rng.normal(), a[2] + rng.normal() * 0.5, rng.uniform(0.5, 8), rng.uniform(0.5, 2.8)]
    if i % 7 == 0:                                        # exact values: same size, axis aligned, samples on edges
      a = [0.0, 0.0, 0.0, 4.0, 2.0]
      b = [float(rng.integers(-8, 9)) * 0.2, float(rng.integers(-8, 9)) * 0.14, float(rng.choice([0.0, math.pi, math.pi / 2])), 4.0, 2.0]
    if i % 11 == 0:
      b[3], b[4] = 2.0, a[3] * a[4] / 2.0                 # equal area: nobody is swapped
    w = S.overlap(np.array(a[:2]), a[2], a[3], a[4], np.array(b[:2]), b[2], b[3], b[4])
    assert c_overlap(a, b) == w, (a, b)
    some += 0 < w < 1
  assert some > 2000


def test_keep_off_ego():
  rng = np.random.default_rng(70)
  z = ZoneConfig()
  moved = 0
  for i in range(10000):
    x, y = rng.uniform(-10, 10), rng.uniform(-5, 5)
    h, L, W = rng.uniform(-math.pi, math.pi), rng.uniform(0.5, 9), rng.uniform(0.5, 2.8)
    if i % 9 == 0:
      y, h = float(rng.choice([0.0, -0.0, 1.0, -1.0, 2.0])), float(rng.choice([0.0, math.pi / 2, math.pi]))
    if i % 13 == 0:                                       # exactly touching our front or rear edge
      h, x = 0.0, float(rng.choice([z.ego_front + L / 2, z.ego_rear - L / 2]))
    w = S.keep_off_ego(x, y, h, L, W, z)
    same("keep", c_keep(x, y, h, L, W, z), w)
    moved += w != y
  assert moved > 1500
  for bad in [(math.nan, 0.5, 0.0, 4.0, 2.0), (0.0, math.nan, 0.0, 4.0, 2.0), (0.0, 0.5, math.nan, 4.0, 2.0)]:
    same("keep nan", c_keep(*bad, z), S.keep_off_ego(*bad, z))


# ------------------------------------------------------------ long runs: each side keeps its own state
@pytest.mark.parametrize("seed,speed,drift", [(0, 0.0, 0.0), (1, 12.0, 0.0), (2, -4.0, 0.0), (3, 2.0, 0.3), (4, 25.0, -0.3), (5, 0.0, 0.0)])
def test_long_run_drift(seed, speed, drift):
  """thousands of steps of predict, forget, innovation, update, length update, mode and shape: standing, driving, reversing, turning
  (the heading crosses +-pi), late pictures, outliers, repeated and long time steps."""
  rng = np.random.default_rng(100 + seed)
  STEPS = 3000
  p, heading = np.array([8.0, 3.0]), 3.12
  O = np.array([0.0, 0.0])
  az0, R0 = math.atan2(p[1], p[0]), math.hypot(*p)
  start = (O, az0, R0, 0.02, 0.2, 0.3, 0.0)
  sides = {}
  for name, states in (("py", F.start_states(*start, CFG)), ("cpp", c_start(*start))):
    k = Track(1, 0.0)
    k.cls = 0
    k.xS, k.PS, k.xM, k.PM = (a.copy() for a in states)
    k.p_stand = CFG.p_stand0
    S.init(k, 0.0)
    sides[name] = k
  stops = wraps = 0
  with np.errstate(all="ignore"):
    for step in range(STEPS):
      dt = float(rng.choice([0.0, 0.025, 0.05, 0.1], p=[0.05, 0.4, 0.4, 0.15])) if step % 500 != 499 else 3.0
      heading = F.wrap(heading + drift * dt)
      moving = speed if (seed != 5 or (step // 400) % 2) else 6.0
      p = p + moving * dt * np.array([math.cos(heading), math.sin(heading)])
      O = p + np.array([-7.0, -3.5]) + rng.normal(0, 0.3, 2)         # the lens goes along
      lag = float(rng.uniform(0.0, 0.15)) if step % 29 == 0 else 0.0
      d = p - O
      out = step % 97 == 0
      az = F.wrap(math.atan2(d[1], d[0]) + rng.normal(0, 0.3 if out else 0.01))
      R = math.hypot(*d)
      lr = math.log(R) + 0.1 + rng.normal(0, 0.8 if out else 0.05)
      keep = float(rng.uniform(0.9, 1.0001))
      length = math.log(rng.uniform(3.5, 6.0) / 4.6)
      box = sighting(rng, p, O, heading, 4.8, 1.9)
      row = None if step % 6 else 0.2
      for name, k in sides.items():
        cpp = name == "cpp"
        (c_predict if cpp else (lambda k_, dt_: F.predict(k_, dt_, CFG)))(k, dt)
        (c_forget if cpp else F.forget_bias)(k, keep, 0.3)
        d2 = {}
        lik = {}
        for x, P, key, lg in ((k.xS, k.PS, "S", 0.0), (k.xM, k.PM, "M", lag)):
          if cpp:
            n = c_innovation(x, P, az, lr, 0.02, 0.15, O, lg)
            d2[key], det = float(n["d2"]), float(n["det"])
            x[:], P[:] = c_update(x, P, az, lr, 0.02, 0.15, O, lg, CFG.gate)
          else:
            n = F.innovation(x, P, len(x) - 1, az, lr, 0.02, 0.15, O, lg)
            d2[key], det = n.d2, n.det
            F.update(x, P, n, CFG.gate)
          lik[key] = -0.5 * min(d2[key], CFG.d2_max) - 0.5 * math.log(det)
          if step % 3 == 0:
            y = np.float64(length - x[-1])
            if cpp:
              r, x[:], P[:] = c_scalar(x, P, len(x) - 1, y, 0.09, CFG.len_outlier)
            else:
              r = F.update_scalar(x, P, len(x) - 1, y, 0.09, CFG.len_outlier)
            lik[key] -= 0.5 * min(r, CFG.d2_max)
        q = math.log(k.p_stand / (1 - k.p_stand)) + CFG.temper * (lik["S"] - lik["M"])
        k.p_stand = 1 / (1 + math.exp(-min(CFG.mode_logit_max, max(-CFG.mode_logit_max, q))))
        if k.p_stand < CFG.mode_dead and d2["S"] > CFG.gate:
          k.xS = k.xM[[0, 1, 4]].copy()
          k.PS = k.PM[np.ix_([0, 1, 4], [0, 1, 4])].copy()
        if k.stand and k.p_stand < CFG.moving_below:
          k.stand = False
        elif not k.stand and k.p_stand > CFG.standing_above:
          k.stand = True
        if cpp:
          c_shape_update(k, box, O, 0.0, row)
        else:
          S.update(k, clone_box(box), O, 0.0, CFG, row)
      a, b = sides["py"], sides["cpp"]
      assert a.stand == b.stand and a.n_shape == b.n_shape, step
      stops += a.stand
      wraps += abs(heading) > 3.1
      same("run pos", [*b.xS[:2], *b.xM[:2]], [*a.xS[:2], *a.xM[:2]], rel=0.0, abs_=1e-6)
      same("run heading", math.remainder(b.h - a.h, 2 * math.pi), 0.0, rel=0.0, abs_=1e-6)
      same("run size", [b.L, b.W], [a.L, a.W], rel=0.0, abs_=1e-6)
      same("run p_stand", b.p_stand, a.p_stand, rel=0.0, abs_=1e-6)
      for P in (b.PS, b.PM):
        assert np.abs(P - P.T).max() <= 1e-9 * max(1.0, np.abs(P).max()), step
        assert np.linalg.eigvalsh((P + P.T) / 2)[0] > -1e-9, step
  assert all(np.isfinite(v).all() for v in (a.xS, a.xM, a.PS, a.PM))
  assert stops > 100 if seed == 0 else STEPS - stops > 1000 if abs(speed) > 1 else True, stops
  assert wraps > 0


def test_zz_report():
  """largest differences of this run (pytest -s shows them)."""
  for what in sorted(WORST):
    print(f"parity {what:24s} {WORST[what]:.3g}")
