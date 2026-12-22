"""ACC_HUD set speed on imperial cars: the dash's mph must equal the comma/StarPort set mph."""
import math
from types import SimpleNamespace

import pytest

from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.honda.carcontroller import hud_cruise_speed


def cs(is_metric=False, factor=CV.KPH_TO_MS):
  return SimpleNamespace(is_metric=is_metric, v_cruise_factor=factor)


def dash_mph(kph, per_kph):
  return math.ceil(kph * per_kph - 1e-9)


@pytest.mark.parametrize("mph", [75, 76, 77, 80])
def test_named_speeds(mph):
  kph = hud_cruise_speed(mph * CV.MPH_TO_MS, cs())
  assert kph == int(kph) and dash_mph(kph, 0.6214) == mph


@pytest.mark.parametrize("per_kph", [0.6214, 1 / 1.609344])
def test_sweep_5_to_120(per_kph):
  for mph in range(5, 121):
    assert dash_mph(hud_cruise_speed(mph * CV.MPH_TO_MS, cs()), per_kph) == mph


def test_metric_and_mph_native_unchanged():
  v = 31.4
  assert hud_cruise_speed(v, cs(is_metric=True)) == v / CV.KPH_TO_MS
  assert hud_cruise_speed(v, cs(False, CV.MPH_TO_MS)) == v / CV.MPH_TO_MS
