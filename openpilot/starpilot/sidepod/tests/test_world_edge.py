"""The nearest-edge signal (track/world/edge.py)."""
import math

import numpy as np
import pytest

from openpilot.starpilot.sidepod.track.world import EdgeFilter, WorldConfig

CFG = WorldConfig()
XS = np.arange(-20.0, 20.1, 1.0)


def stations(y, known_from=-2.0, known_to=3.0):
  return XS, np.full(len(XS), y), (XS >= known_from) & (XS <= known_to), np.full(len(XS), 0.01)


def run(f, y, T=1.0, t0=0.0, **kw):
  for t in np.arange(t0, t0 + T, 0.05):
    e = f.update(t, *stations(y, **kw))
  return e


@pytest.mark.parametrize("side", [1, -1])
def test_distance_is_from_the_body_side(side):
  e = run(EdgeFilter(side, 0.93, CFG), side * 2.93)
  assert e.valid and e.dist == pytest.approx(2.0) and e.sigma == pytest.approx(0.1) and (e.x_from, e.x_to) == (-2.0, 3.0)


def test_must_hold_half_a_second():
  f = EdgeFilter(1, 0.93, CFG)
  assert not run(f, 2.0, T=0.45).valid
  assert run(f, 2.0, T=0.2, t0=0.45).valid


def test_drops_out():
  f = EdgeFilter(1, 0.93, CFG)
  run(f, 2.0)
  assert not f.update(2.0).valid


BAD = [("minus 2000", -2000.0), ("1.5e6", 1.5e6), ("60 m", 60.0), ("1 km", 1000.0), ("nan", float("nan")), ("inf", float("inf")),
       ("inside our car", 0.5), ("too far", 9.0), ("other side", -2.0)]


@pytest.mark.parametrize("name,y", BAD, ids=[b[0] for b in BAD])
def test_garbage_is_never_an_edge(name, y):
  e = run(EdgeFilter(1, 0.93, CFG), y)
  assert not e.valid and math.isnan(e.dist)


def test_too_few_stations():
  assert not run(EdgeFilter(1, 0.93, CFG), 2.0, known_from=0.0, known_to=1.0).valid


def test_spread():
  f = EdgeFilter(1, 0.93, CFG)
  xs, _, known, var = stations(2.0)
  for t in np.arange(0, 1, 0.05):
    e = f.update(t, xs, 2.0 + 0.3 * xs, known, var)
  assert not e.valid


def test_distance_is_the_nearest_station():
  f = EdgeFilter(1, 0.93, CFG)
  xs, ys, known, var = stations(2.93)
  ys = ys.copy()
  ys[xs == 1.0] = 2.53
  for t in np.arange(0, 1, 0.05):
    e = f.update(t, xs, ys, known, var)
  assert e.dist == pytest.approx(1.6)
