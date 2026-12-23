"""card reads Array B where it reads every radar: after carState and the control frames are out.

2026-12-02 route 00000085: the recorder ran before carState was published. carState intervals that carried its
20 Hz record averaged 12.4 ms against 9.45 ms without, and 5 of the 8 intervals of 24 ms or more had one; the
30.7 ms one at t=429.432 ended always-on lateral.
"""
from types import SimpleNamespace
from unittest.mock import Mock

from openpilot.selfdrive.car.card import Car


def card_with_recorder(order, batch):
  card = Car.__new__(Car)
  card.CP = SimpleNamespace(passive=False, brand='honda')
  card.vehicle_startup = SimpleNamespace(owner=None)
  card.ci_initialized = True
  card.ioniq6_startup_keepalive = Mock(return_value=False)
  card.sm = type('SM', (dict,), {'seen': {'onroadEvents': True}})(onroadEvents=[], carControl=object())
  cs = SimpleNamespace(vEgo=6.1, accFaulted=False)

  def state_update(*, defer_radar=False):
    assert defer_radar
    card._deferred_radar_can = batch
    return cs, None
  card.state_update = state_update
  card.state_publish = Mock(side_effect=lambda *_: order.append('carState'))
  card.controls_update = Mock(side_effect=lambda *_, **__: order.append('controls'))
  card.radar_update = Mock(side_effect=lambda can: order.append('radar') or None)
  card.radar_publish = Mock()
  card.xcp_radar_logger = SimpleNamespace(
    observe_can=Mock(side_effect=lambda can, now_ns, v_ego=0.0, acc_faulted=False: order.append(('array_b', can, v_ego))))
  return card


def test_the_recorder_sees_the_batch_after_carstate_and_controls():
  order, batch = [], [(0, [])]
  card = card_with_recorder(order, batch)
  card.step()
  assert order == ['carState', 'controls', 'radar', ('array_b', batch, 6.1)]
  assert card._deferred_radar_can is None


def test_a_step_with_no_batch_gives_the_recorder_nothing():
  order = []
  card = card_with_recorder(order, None)
  card.step()
  assert order == ['carState', 'controls', 'radar']
