"""A carState that is still missing at 30 ms, with the Accord's brake held in lateral-only, pauses and does not fault.

2026-12-02 route 00000085 t=429.432: cruise off, brake held, 6 m/s. card published one carState 30.7 ms after the
previous one (CAN itself kept its 10 ms). selfdrived gave up on the source at 31.2 ms, and because the held brake is
a user disable the gap could not be taken as the usual one-frame pause: controlsMismatch, latch cleared, steering off
for 24 s. Seven other 25-34 ms gaps on that drive, none with the brake down, healed unannounced.

test_honda_held_brake_source_gap.py is the neighbouring case, where the late sample arrived before the step.
"""
from contextlib import ExitStack
from unittest import mock

import pytest

from openpilot.cereal import log
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.starpilot.aol.tests import test_ioniq_availability as fixture
from openpilot.starpilot.aol.tests.test_honda_early_long_withdrawal import engaged
from openpilot.starpilot.aol.tests.test_honda_held_brake_source_gap import HELD, braking_in_lateral_only

Mismatch = log.OnroadEvent.EventName.controlsMismatch
RELEASED = dict(HELD, brake=False)
MISSED = dict(timeout=True, offset_ns=1_200_000)  # three ticks on: 31.2 ms past the last source, no sample to read


def lateral_only(case, *, brake):
  sd, drive = braking_in_lateral_only(case)   # last source at tick 30, brake held
  last = 30
  if not brake:
    for last in range(31, 37):
      axis, state, command = drive(last, **RELEASED)
      assert Mismatch not in sd.events.names and axis.lateralActive and command.latActive and not state.enabled
  return sd, drive, last


@pytest.mark.parametrize('brake', (False, True))
def test_a_missed_sample_pauses_and_the_next_one_steers_again(brake):
  case = fixture.IoniqAvailabilityTests(methodName='runTest')
  with ExitStack() as cleanup:
    cleanup.callback(case.doCleanups)
    cleanup.enter_context(OpenpilotPrefix())
    sd, drive, last = lateral_only(case, brake=brake)
    pedals = HELD if brake else RELEASED
    axis, state, command = drive(last + 3, **MISSED, **pedals)
    assert Mismatch not in sd.events.names, 'what the car did at t=429.432'
    assert str(axis.faultReason) == 'availabilityPause' and not sd.aol_authority_lost
    assert not axis.lateralActive and not axis.longitudinalActive, 'the gap frame still commands nothing'
    assert axis.desiredLateral and not state.enabled
    for tick in range(last + 4, last + 10):
      axis, state, command = drive(tick, **pedals)
      assert Mismatch not in sd.events.names and not state.enabled and not command.longActive
    assert str(axis.faultReason) == 'none' and axis.lateralActive and command.latActive


def test_without_the_honda_rule_the_held_brake_gap_is_the_recorded_fault():
  case = fixture.IoniqAvailabilityTests(methodName='runTest')
  with ExitStack() as cleanup:
    cleanup.callback(case.doCleanups)
    cleanup.enter_context(OpenpilotPrefix())
    sd, drive, last = lateral_only(case, brake=True)
    cleanup.enter_context(mock.patch(
      'openpilot.selfdrive.selfdrived.selfdrived.honda_held_brake_renews_lateral', return_value=False))
    axis, state, command = drive(last + 3, **MISSED, **HELD)
    assert Mismatch in sd.events.names and str(axis.faultReason) == 'critical' and not axis.lateralActive


def test_a_brake_pressed_inside_the_gap_is_not_a_held_brake():
  case = fixture.IoniqAvailabilityTests(methodName='runTest')
  with ExitStack() as cleanup:
    cleanup.callback(case.doCleanups)
    cleanup.enter_context(OpenpilotPrefix())
    sd, drive, last = lateral_only(case, brake=False)
    axis, state, command = drive(last + 3, **MISSED, **HELD)   # no sample: the brake seen is the previous, released one
    assert not axis.lateralActive and not axis.longitudinalActive and not state.enabled


def test_a_missed_sample_while_engaged_is_unchanged():
  outcomes = []
  for honda_rule in (False, True):
    case = fixture.IoniqAvailabilityTests(methodName='runTest')
    with ExitStack() as cleanup:
      cleanup.callback(case.doCleanups)
      cleanup.enter_context(OpenpilotPrefix())
      sd, drive = engaged(case)
      if not honda_rule:
        cleanup.enter_context(mock.patch(
          'openpilot.selfdrive.selfdrived.selfdrived.honda_held_brake_renews_lateral', return_value=False))
      axis, state, command = drive(12, **MISSED)
      outcomes.append((str(axis.faultReason), axis.lateralActive, axis.longitudinalActive, state.enabled,
                       tuple(sd.events.names)))
  assert outcomes[0] == outcomes[1]
