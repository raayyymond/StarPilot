"""card publishes the Honda Bosch controller's brake decision in starpilotCarState.brakeLights, on every send."""
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from opendbc.car.structs import car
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


@pytest.mark.parametrize('braking', [True, False])
def test_radar_status_message_carries_it(braking):
  # The Accord also sends starpilotCarState with each radar batch; without the decision it would read False and the
  # birds-eye bar would flicker.
  car_owner = owner(braking=braking)
  car_owner.pm = Mock()
  car_owner.RI = SimpleNamespace(point_statuses={3: 1})
  Car.radar_publish(car_owner, car.RadarData())
  services = [call.args[0] for call in car_owner.pm.send.call_args_list]
  assert services == ['radarTracks', 'starpilotCarState']
  status = car_owner.pm.send.call_args_list[1].args[1].starpilotCarState
  assert status.brakeLights is braking
  assert [(row.trackId, row.objectStatus) for row in status.radarPointStatus] == [(3, 1)]
