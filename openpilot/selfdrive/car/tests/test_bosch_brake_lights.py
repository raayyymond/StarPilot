"""card publishes the Honda Bosch controller's brake decision in starpilotCarState.brakeLights, on every send."""
from types import SimpleNamespace

import pytest

from openpilot.selfdrive.car.card import Car, bosch_brake_lights


def owner(brand='honda', braking=None):
  bosch = None if braking is None else SimpleNamespace(bosch_braking=braking)
  car_owner = Car.__new__(Car)
  car_owner.CP = SimpleNamespace(brand=brand)
  car_owner.CI = SimpleNamespace(CC=SimpleNamespace(bosch_longitudinal=bosch))
  return car_owner


@pytest.mark.parametrize('braking', [True, False])
def test_follows_the_controllers_decision(braking):
  assert bosch_brake_lights(owner(braking=braking)) is braking


def test_none_where_the_car_does_not_decide():
  assert bosch_brake_lights(owner(braking=None)) is None, 'Honda without Bosch longitudinal'
  assert bosch_brake_lights(owner(brand='toyota', braking=True)) is None
  assert bosch_brake_lights(Car.__new__(Car)) is None, 'no CP yet'

