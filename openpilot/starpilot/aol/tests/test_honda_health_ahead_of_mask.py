"""The Accord's 10 Hz panda health can reach card a moment before the mask pandad reads after it.

Route 00000090 t=243.360, engaged at 12.4 m/s, the driver pressed the brake. pandad's cycle published
pandaStates with controls_allowed false, then the mask with longitudinal dropped. Card read the new health with
the previous cycle's mask, still granting longitudinal, called the transport unhealthy and cleared the latch.
selfdrived, one step later, saw the dropped mask with the latch already gone: Controls Mismatch. The brake was in
the very next carState. Five other brake presses on that drive, where the brake came first, were clean.
"""
from contextlib import ExitStack
from dataclasses import replace
from unittest import mock

import pytest

from openpilot.cereal import log, messaging
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.starpilot.aol.runtime import current_native
from openpilot.starpilot.aol.tests import test_ioniq_availability as fixture
from openpilot.starpilot.aol.tests.test_honda_cancel_intent_health import NOW, Peers, sample
from openpilot.starpilot.aol.tests.test_honda_early_long_withdrawal import engaged
from openpilot.starpilot.aol.transport_pause import TransportPauseFeedback
from openpilot.starpilot.aol.wire import decode_safety, encode_safety

Mismatch = log.OnroadEvent.EventName.controlsMismatch
AHEAD = 'openpilot.starpilot.aol.transport_pause.TransportPauseFeedback._honda_health_ahead_of_mask'


def health_first():
  """Card's view at t=243.360: new health says not allowed, the mask is the previous cycle's, longitudinal granted."""
  cp, cs, sm, feedback = sample(combined=True, panda_long=True, health_long=False)
  cs.buttonEvents = []
  stale = replace(decode_safety(sm.messages['aolSafetyWire'].aolSafetyWire),
                  observedMonoTime=NOW - 100_000_000, validUntilMonoTime=NOW + 100_000_000,
                  sourcePandaStatesMonoTime=NOW - 99_000_000)
  wire = messaging.new_message('aolSafetyWire', 0, valid=True, logMonoTime=stale.observedMonoTime)
  wire.aolSafetyWire = encode_safety(stale)
  sm = Peers([wire.as_reader(), *(m for name, m in sm.messages.items() if name != 'aolSafetyWire')])
  feedback.healthy_native_ns = stale.observedMonoTime
  return cp, cs, sm, feedback


def test_without_the_rule_the_route_sample_clears_the_latch():
  cp, cs, sm, feedback = health_first()
  with mock.patch(AHEAD, return_value=False):
    assert feedback.observe(sm, cp, cs, NOW, latched=True), 'what card did at t=243.360'


def test_health_ahead_of_its_mask_waits_for_the_cause():
  cp, cs, sm, feedback = health_first()
  assert not feedback.observe(sm, cp, cs, NOW, latched=True), 'the latch waits one axis age'
  assert feedback.honda_cause_wait_ns == NOW
  _, _, dropped, _ = sample(combined=True, health_long=False)   # the mask with longitudinal dropped, then the pedal
  cs.brakePressed = True
  later = NOW + 8_000_000
  assert not feedback.observe(dropped, cp, cs, later, latched=True, brake_source_ns=later), 'the brake explains it'
  assert feedback.honda_brake_ns == NOW and not feedback.honda_cause_wait_ns


def test_with_no_cause_the_fault_stands_one_axis_age_later():
  cp, cs, sm, feedback = health_first()
  assert not feedback.observe(sm, cp, cs, NOW, latched=True)
  assert feedback.observe(sm, cp, cs, NOW + 30_000_001, latched=True), 'the stale mask never renews the wait'
  cp, cs, sm, feedback = health_first()
  assert not feedback.observe(sm, cp, cs, NOW, latched=True)
  _, _, dropped, _ = sample(combined=True, health_long=False)
  assert not feedback.observe(dropped, cp, cs, NOW + 10_000_000, latched=True)
  assert feedback.observe(dropped, cp, cs, NOW + 30_000_001, latched=True), 'nor does the dropped mask'


def test_only_a_health_newer_than_the_mask_and_saying_not_allowed_counts():
  cp, cs, sm, feedback = health_first()
  native = current_native(sm, cp, now_ns=NOW, axis_session_id='axis-session')
  assert TransportPauseFeedback._honda_health_ahead_of_mask(sm, cp, native)
  assert not TransportPauseFeedback._honda_health_ahead_of_mask(sm, cp, replace(native, sourcePandaStatesMonoTime=NOW))
  assert not TransportPauseFeedback._honda_health_ahead_of_mask(sm, cp, replace(native, sourcePandaStatesMonoTime=0))
  assert not TransportPauseFeedback._honda_health_ahead_of_mask(sm, cp, replace(native, requestedLongitudinal=False))
  _, _, allowed, _ = sample(combined=True, panda_long=True, health_long=True)
  assert not TransportPauseFeedback._honda_health_ahead_of_mask(allowed, cp, native)
  cp.openpilotLongitudinalControl = False
  assert not TransportPauseFeedback._honda_health_ahead_of_mask(sm, cp, native)


# selfdrived with card's feedback in the loop: card reads the health first, selfdrived the dropped mask a step later.
TICK = 10_000_000


def chain(case, *, rule=True):
  sd, drive = engaged(case)
  feedback = TransportPauseFeedback(sd.CP)
  latched = [True]

  def card(tick, *, health=True, brake=False):
    """Card's step: the selfdrived outputs and mask of the previous tick, and a health 5 ms old."""
    now = 10_000_000_000 + tick * TICK   # the fixture's clock
    wire = messaging.new_message('aolSafetyWire', 0, valid=True, logMonoTime=sd.sm.logMonoTime['aolSafetyWire'])
    wire.aolSafetyWire = sd.sm['aolSafetyWire']
    pandas = messaging.new_message('pandaStates', 1, valid=True,
                                   logMonoTime=sd.sm.logMonoTime['pandaStates'] if health else now - 5_000_000)
    config = sd.CP.safetyConfigs[0]
    p = pandas.pandaStates[0]
    p.safetyModel, p.safetyParam, p.alternativeExperience = config.safetyModel, config.safetyParam, sd.CP.alternativeExperience
    p.controlsAllowed = health
    peers = Peers([wire.as_reader(), pandas.as_reader(), sd.pm.messages['aolAxisState'], sd.pm.messages['onroadEvents']])
    cs = fixture.car_state(brake=brake)
    cs.cruiseState.available = True
    with ExitStack() as patches:
      if not rule:
        patches.enter_context(mock.patch(AHEAD, return_value=False))
      reset = feedback.observe(peers, sd.CP, cs, now, latched=latched[0], brake_source_ns=now if brake else 0,
                               intent_producer_session='authority-card')
    latched[0] = latched[0] and not reset
    return latched[0]

  for tick in range(10, 13):   # card's healthy baseline, combined
    assert card(tick)
    axis, state, command = drive(tick)
    assert axis.lateralActive and axis.longitudinalActive
  dropped = dict(native_request_lat=True, native_request_long=True, long_allowed=False, panda_controls_allowed=False)
  return sd, drive, card, dropped


@pytest.mark.parametrize('rule', (False, True))
def test_a_brake_seen_by_the_health_first_is_an_ordinary_disengagement(rule):
  case = fixture.IoniqAvailabilityTests(methodName='runTest')
  with ExitStack() as cleanup:
    cleanup.callback(case.doCleanups)
    cleanup.enter_context(OpenpilotPrefix())
    sd, drive, card, dropped = chain(case, rule=rule)
    latched = card(13, health=False)                              # t=243.360: card, health ahead of its mask
    axis, state, command = drive(13, latched=latched, **dropped)  # t=243.366: selfdrived, the dropped mask, no brake yet
    if not rule:
      assert Mismatch in sd.events.names and str(axis.faultReason) == 'critical', 'what the car did at t=243.366'
      return
    assert Mismatch not in sd.events.names
    assert state.enabled and axis.lateralActive and not axis.longitudinalActive and not command.longActive
    latched = card(14, health=False, brake=True)                  # t=243.369: the brake
    axis, state, command = drive(14, latched=latched, brake=True, **dropped)
    assert Mismatch not in sd.events.names and str(axis.faultReason) == 'none'
    assert not state.enabled and not axis.longitudinalActive and not command.longActive
    assert axis.lateralActive and command.latActive, 'always-on lateral stays, as in the five clean presses'


def test_a_drop_with_no_cause_ends_as_it_does_when_the_mask_comes_first():
  """No brake, no CANCEL: the ordinary two-second mismatch owner faults, whichever of health and mask card saw first."""
  endings = []
  for health_first in (True, False):
    case = fixture.IoniqAvailabilityTests(methodName='runTest')
    with ExitStack() as cleanup:
      cleanup.callback(case.doCleanups)
      cleanup.enter_context(OpenpilotPrefix())
      sd, drive, card, dropped = chain(case)
      latched = card(13, health=False) if health_first else True   # otherwise card sees the dropped mask at 14
      for tick in range(13, 230):
        if tick > 13:
          latched = card(tick, health=False)
        axis, state, command = drive(tick, latched=latched, **dropped)
        assert not axis.longitudinalActive and not command.longActive
        if Mismatch in sd.events.names:
          break
      endings.append((tick, str(axis.faultReason), axis.lateralActive, state.enabled, sd.mismatch_counter >= 200))
  assert endings[0] == endings[1] == (219, 'critical', False, False, True)
