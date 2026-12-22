"""Accord angle-loop EPS: the setpoint leads the desired angle by a speed-scheduled time plus a small friction push."""
import pytest

from openpilot.cereal import log
from opendbc.car.structs import car
from opendbc.car.vehicle_model import VehicleModel
from openpilot.selfdrive.controls.lib.latcontrol_angle import ACCORD_FRICTION_DEG, AccordSetpointLead, LatControlAngle
from openpilot.selfdrive.controls.tests.test_latcontrol_angle_accord_saturation import (
  DT, angle_cp, fake_params, nissan_cp, torque_honda_cp,  # noqa: F401  (fake_params is an autouse fixture)
)

RATE = 10.0  # deg/s


def ramp(v_ego, seconds=3.0):
  lead = AccordSetpointLead(DT)
  angle = out = 0.0
  for i in range(round(seconds / DT)):
    angle = RATE * i * DT
    out = lead.update(angle, v_ego)
  return out - angle


@pytest.mark.parametrize("v_ego, lead_s", [(5.0, 0.0), (9.0, 0.0), (12.0, 0.23), (15.0, 0.27), (19.0, 0.11), (35.0, 0.05)])
def test_ramp_is_led_by_the_speed_table(v_ego, lead_s):
  assert ramp(v_ego) == pytest.approx(RATE * lead_s + ACCORD_FRICTION_DEG, abs=0.01)


def test_constant_angle_passes_through():
  lead = AccordSetpointLead(DT)
  assert all(lead.update(7.3, 15.0) == pytest.approx(7.3) for _ in range(100))


def test_odd_in_direction():
  up, down = AccordSetpointLead(DT), AccordSetpointLead(DT)
  for i in range(100):
    a = RATE * i * DT
    assert up.update(a, 15.0) == pytest.approx(-down.update(-a, 15.0))


def drive(cp, active_pattern, v_ego=15.0):
  cp = cp.as_reader()
  controller = LatControlAngle(cp, None, DT)
  VM = VehicleModel(cp)
  params = log.VehicleParameters.new_message()
  CS = car.CarState.new_message()
  CS.vEgo = v_ego
  rows = []
  for i, active in enumerate(active_pattern):
    _, out, lac_log = controller.update(active, CS, VM, params, False, 2e-5 * i, False, 0.2)
    rows.append((out, lac_log.steeringAngleDesiredDeg))
  return rows


def test_controller_leads_the_command_but_logs_the_desired_angle():
  rows = drive(angle_cp(), [True] * 200)
  out, desired = rows[-1]
  assert abs(out) > abs(desired) + 0.1
  assert out * desired > 0


def test_lead_restarts_clean_after_disengage():
  rows = drive(angle_cp(), [True] * 100 + [False] + [True])
  out, desired = rows[-1]
  assert out == pytest.approx(desired, abs=1e-4)


@pytest.mark.parametrize("cp_fn", [torque_honda_cp, nissan_cp], ids=["honda_torque_fw", "nissan"])
def test_other_cars_are_not_led(cp_fn):
  assert all(out == pytest.approx(desired, abs=1e-4) for out, desired in drive(cp_fn(), [True] * 100))
