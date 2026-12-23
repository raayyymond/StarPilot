"""The gate around the Accord radar reader: which car it runs on, its setting, when it gives up, what is read when."""
from __future__ import annotations

import sys
from types import SimpleNamespace

import pytest

from opendbc.car.honda.values import CAR, HondaFlags
from openpilot.starpilot.car.honda import array_b_recorder as recorder
from openpilot.starpilot.car.honda import array_b_read_order as order_mod
from openpilot.starpilot.car.honda import xcp_radar_log
import openpilot.starpilot.car.honda.xcp_radar_logger as xcp_mod


def _fw(version: bytes, *, ecu="fwdRadar", address=xcp_radar_log.RADAR_ADDRESS, logging=False):
  return SimpleNamespace(ecu=ecu, address=address, fwVersion=version, logging=logging)


def _cp(firmware=(), *, fingerprint=CAR.HONDA_ACCORD, radar_unavailable=True, passive=False):
  return SimpleNamespace(brand="honda", carFingerprint=fingerprint, flags=int(HondaFlags.BOSCH),
                         radarUnavailable=radar_unavailable, passive=passive, carFw=list(firmware),
                         notCar=False, dashcamOnly=False, alternativeExperience=0,
                         openpilotLongitudinalControl=True, pcmCruise=False)


class _Ignition:
  """pandaStates stand-in: ignition is whatever `on` says."""
  on = True

  def __call__(self, now_ns):
    return self.on

  def close(self):
    pass


def _build(monkeypatch, on=True, cp=None):
  monkeypatch.delenv("REPLAY", raising=False)
  monkeypatch.setattr(recorder.xcp_radar_log, "enabled", lambda params, CP: on and xcp_radar_log.capability(CP) is not None)
  monkeypatch.setattr(recorder, "Ignition", _Ignition)
  cp = cp if cp is not None else _cp([_fw(b"36802-TVA-A170\x00\x00")])
  return recorder.build(cp, send_lock=None, pm=None, params=None)


def test_the_radar_firmware_is_the_non_logging_radar_entry():
  cp = _cp([_fw(b"junk", ecu="eps"), _fw(b"\x0e74522", logging=True), _fw(b"36802-TVA-A170\x00\x00")])
  assert xcp_radar_log.radar_firmware(cp) == b"36802-TVA-A170"
  assert xcp_radar_log.radar_firmware(_cp([])) is None


def test_the_saved_setting_is_off_by_default_and_reaches_the_gate(tmp_path):
  params = SimpleNamespace(get_param_path=lambda key: str(tmp_path / key))
  cp = _cp([_fw(b"36802-TVA-A170\x00\x00")])
  assert xcp_radar_log.enabled(params, cp) is False                  # never saved
  assert xcp_radar_log.enabled(None, cp) is False
  (tmp_path / "AlphaHondaXcpRadarAssist").write_bytes(b"1")          # the removed setting's key switches nothing on
  assert xcp_radar_log.enabled(params, cp) is False
  (tmp_path / "HondaXcpRadarLog").write_bytes(b"1")
  assert xcp_radar_log.enabled(params, cp) is True
  (tmp_path / "HondaXcpRadarLog").write_bytes(b"0")
  assert xcp_radar_log.enabled(params, cp) is False
  (tmp_path / "HondaXcpRadarLog").write_bytes(b"1")
  (tmp_path / "IsReleaseBranch").write_bytes(b"1")
  assert xcp_radar_log.enabled(params, cp) is False


@pytest.mark.parametrize("cp", [
  _cp([_fw(b"36802-TVA-A170")], passive=True),
  _cp([_fw(b"36802-TWA-A330")]),                                       # another Accord radar: no known address
  _cp([_fw(b"36802-TBA-A150")], fingerprint=CAR.HONDA_CIVIC_BOSCH),    # the Civic's addresses are not restored
  _cp([]),
])
def test_unsupported_cars_get_no_recorder(monkeypatch, cp):
  assert _build(monkeypatch, cp=cp) is None


def test_the_setting_controls_whether_we_poll_at_all(monkeypatch):
  assert _build(monkeypatch, on=False) is None
  built = _build(monkeypatch)
  try:
    assert built is not None and built.logger.enabled
  finally:
    built.close()


def test_a_failing_logger_never_stops_card(monkeypatch):
  def boom(*args, **kwargs):
    raise RuntimeError("logger broke")
  monkeypatch.setattr(xcp_mod, "XcpRadarLogger", boom)
  assert _build(monkeypatch) is None


class _FakeLogger:
  def __init__(self):
    self.enabled = True
    self.may_send = True
    self.stop_reason = None
    self.state = "NEED_CONNECT"
    self.closed = False
    self.sends = 0

  def observe_can(self, can_list, now_ns, v_ego=0.0):
    pass

  def next_can_sends(self, now_ns):
    self.sends += 1
    return []

  def close(self):
    self.closed = True


def _recorder(ignition=None):
  logger = _FakeLogger()
  return recorder.ArrayBRecorder(logger, ignition=ignition), logger


def _given_up(rec, logger, reason, events):
  assert rec.stopped and logger.closed and not logger.enabled and not logger.may_send
  assert [kw["reason"] for name, kw in events if name == "array_b_recorder_stopped"] == [reason]
  sends = logger.sends
  assert rec.next_can_sends(10**12) == [] and logger.sends == sends


def test_gives_up_after_repeated_lost_sessions(monkeypatch):
  events = _slot_events(monkeypatch)
  rec, logger = _recorder()
  now = 1_000_000_000
  for _ in range(recorder.MAX_SESSION_LOSSES):
    assert not rec.stopped
    logger.state = "READY"
    rec.observe_can([], now)
    logger.state = "NEED_CONNECT"
    rec.observe_can([], now)
  _given_up(rec, logger, "lost_sessions", events)


def test_gives_up_when_the_radar_never_answers(monkeypatch):
  events = _slot_events(monkeypatch)
  rec, logger = _recorder()
  rec.observe_can([], 1)
  rec.observe_can([], 1 + recorder.CONNECT_DEADLINE_NS)
  assert not rec.stopped
  rec.observe_can([], 2 + recorder.CONNECT_DEADLINE_NS)
  _given_up(rec, logger, "no_answer", events)


def test_gives_up_when_a_lost_session_never_comes_back(monkeypatch):
  events = _slot_events(monkeypatch)
  rec, logger = _recorder()
  logger.state = "READY"
  rec.observe_can([], 1)
  logger.state = "NEED_CONNECT"
  rec.observe_can([], 2)
  rec.observe_can([], 3 + recorder.CONNECT_DEADLINE_NS)
  _given_up(rec, logger, "no_answer", events)


def test_the_loggers_own_stop_ends_the_recorder(monkeypatch):
  events = _slot_events(monkeypatch)
  rec, logger = _recorder()
  logger.stop_reason = "unlock_refused"
  rec.observe_can([], 1)
  _given_up(rec, logger, "unlock_refused", events)


def test_nothing_is_asked_without_ignition_and_the_wait_does_not_count(monkeypatch):
  ignition = _Ignition()
  ignition.on = False
  rec, logger = _recorder(ignition)
  assert rec.next_can_sends(1) == [] and logger.sends == 0 and not logger.may_send
  rec.observe_can([], 1)
  rec.observe_can([], 100 * recorder.CONNECT_DEADLINE_NS)
  assert not rec.stopped and not logger.may_send
  ignition.on = True
  rec.observe_can([], 100 * recorder.CONNECT_DEADLINE_NS + 1)
  assert logger.may_send
  rec.next_can_sends(2)
  assert logger.sends == 1
  ignition.on = False
  rec.observe_can([], 100 * recorder.CONNECT_DEADLINE_NS + 2)
  assert rec.next_can_sends(3) == [] and logger.sends == 1


def test_ignition_is_read_from_the_panda_states_and_goes_stale():
  from openpilot.cereal import log
  ignition = recorder.Ignition()
  msg = log.Event.new_message()
  states = msg.init("pandaStates", 1)
  states[0].pandaType = "dos"
  states[0].ignitionCan = True
  queue = [msg.as_reader()]
  ignition.recv = lambda sock: queue.pop(0) if queue else None
  assert ignition(10**9) is True
  assert ignition(10**9 + recorder.IGNITION_MAX_AGE_NS) is True
  assert ignition(10**9 + recorder.IGNITION_MAX_AGE_NS + 1) is False
  states[0].ignitionCan = False
  queue.append(msg.as_reader())
  assert ignition(10**9 + 1) is False


def test_a_cruise_fault_of_the_car_ends_the_polling(monkeypatch):
  events = _slot_events(monkeypatch)
  rec, logger = _recorder()
  rec.observe_can([], 1, acc_faulted=True)
  rec.observe_can([], recorder.CRUISE_FAULT_NS, acc_faulted=True)
  rec.observe_can([], recorder.CRUISE_FAULT_NS + 1, acc_faulted=False)      # a blip is not a fault
  rec.observe_can([], 2 * recorder.CRUISE_FAULT_NS, acc_faulted=True)
  assert not rec.stopped
  rec.observe_can([], 3 * recorder.CRUISE_FAULT_NS, acc_faulted=True)
  _given_up(rec, logger, "cruise_fault", events)


def test_a_failure_inside_the_recorder_stops_it_and_never_reaches_card(monkeypatch):
  events = _slot_events(monkeypatch)
  rec, logger = _recorder()
  logger.observe_can = lambda *a, **k: 1 / 0
  rec.observe_can([], 1)
  _given_up(rec, logger, "error", events)


def _slot_events(monkeypatch):
  seen = []
  monkeypatch.setattr(recorder.cloudlog, "event", lambda name, **kw: seen.append((name, kw)))
  return seen


def _accord_recorder(monkeypatch):
  built = _build(monkeypatch)
  assert built is not None and built.slot_table is not None
  built.ignition = None
  built.ignition_on = built.logger.may_send = True
  return built


def test_the_slot_table_records_every_slot_twice_a_second_once_the_session_is_up(monkeypatch):
  built = _accord_recorder(monkeypatch)
  try:
    seen = _slot_events(monkeypatch)
    logger = built.logger
    now = 10_000_000_000
    built.observe_can([], now)
    assert not [e for e in seen if e[0] == "xcp_array_b_slots"]        # no session yet
    logger.state = "READY"
    logger._handle_f4_reply_locked(7, xcp_mod.KIN_OFFSET, 6, b"\xff" + (1408).to_bytes(2, "big") + bytes(4), now, now)
    built.observe_can([], now)
    built.observe_can([], now + recorder.SLOT_TABLE_NS - 1)
    built.observe_can([], now + recorder.SLOT_TABLE_NS)
    tables = [kw for name, kw in seen if name == "xcp_array_b_slots"]
    assert len(tables) == 2
    slots = tables[0]["slots"]
    assert [row[0] for row in slots] == list(range(xcp_mod.NUM_SLOTS))
    # slot 7: active, X read just now, flags never read; it is in the table though the 20 Hz event would leave it out
    assert slots[7][:3] == [7, 1, 1408] and slots[7][11] == 0 and slots[7][14] == -1
    assert slots[8][1:3] == [0, 0] and slots[8][11] == -1
    assert tables[1]["slots"][7][11] == recorder.SLOT_TABLE_NS // 1_000_000
  finally:
    built.close()


def test_the_slot_table_counts_a_dropped_slot_and_keeps_the_flags_it_was_dropped_with(monkeypatch):
  built = _accord_recorder(monkeypatch)
  try:
    logger = built.logger
    now = 10_000_000_000
    logger._handle_f4_reply_locked(3, xcp_mod.KIN_OFFSET, 6, b"\xff" + (640).to_bytes(2, "big") + bytes(4), now, now)
    assert 3 in logger.active_slots
    logger._handle_f4_reply_locked(3, 106, 2, b"\xff\xc0\x40", now + 1, now + 1)   # flags without the valid bit
    assert 3 not in logger.active_slots
    row = built.slot_table.rows(now + 2)["slots"][3]
    assert row[1:3] == [0, 0] and row[15:] == [1, 0xC040, 640]
  finally:
    built.close()


def test_a_failing_slot_table_never_stops_the_recorder(monkeypatch):
  rec, _ = _recorder()
  assert rec.slot_table is None                       # a logger without a slot table gets none
  rec.slot_table = SimpleNamespace(log=lambda now_ns, more: 1 / 0)
  rec.observe_can([], 2)
  assert rec.slot_table is None and not rec.stopped


def _kin(logger, slot, now, *, x_m, v_rel=0.0):
  words = int(x_m * 128).to_bytes(2, "big", signed=True) + int(v_rel * 256).to_bytes(2, "big", signed=True) + bytes(2)
  logger._handle_f4_reply_locked(slot, xcp_mod.KIN_OFFSET, 6, b"\xff" + words, now, now)


def _lat(logger, slot, now, *, y_m):
  logger._handle_f4_reply_locked(slot, xcp_mod.LAT_OFFSET, 6, b"\xff" + int(y_m * 128).to_bytes(2, "big", signed=True) + bytes(4), now, now)


def _car(logger, slot, now, *, x_m, y_m=0.0, v_rel=-1.0):
  _kin(logger, slot, now, x_m=x_m, v_rel=v_rel)
  _lat(logger, slot, now, y_m=y_m)


def _led_recorder(monkeypatch, lead):
  """An Accord recorder at 20 m/s whose vision lead is whatever `lead` holds: (d, y, v, prob) or None."""
  built = _accord_recorder(monkeypatch)
  built.lead_source = lambda: lead[0]
  assert built.order is not None
  return built


def _can(logger, now, *tracks):
  logger._op_tracks = [dict(tid=i, dRel=d, yRel=y, vRel=v) for i, (d, y, v) in enumerate(tracks)]
  logger._op_tracks_ns = now


NOW = 10_000_000_000
STEP = 20_800_000        # 48 reads a second


def test_the_slot_that_answers_to_the_vision_lead_is_the_lead(monkeypatch):
  lead = [None]
  built = _led_recorder(monkeypatch, lead)
  try:
    logger = built.logger
    built.observe_can([], NOW, v_ego=20.0)
    _car(logger, 3, NOW, x_m=20.0)
    _car(logger, 9, NOW, x_m=60.0, y_m=0.2)
    assert logger._select_priority_slots_locked() == [3, 9]        # the logger's own choice: nearest moving in path
    assert built.order.leads == [3]
    lead[0] = (61.5, 0.0, 19.0, 0.95)
    built.observe_can([], NOW, v_ego=20.0)
    assert logger._select_priority_slots_locked() == [9, 3]
    assert built.order.state()["lead_slots"] == [9] and built.order.unanswered == 0
    lead[0] = (61.5, 0.0, 19.0, 0.2)                               # vision no longer sure: the logger's choice again
    built.observe_can([], NOW, v_ego=20.0)
    assert logger._select_priority_slots_locked() == [3, 9]
    lead[0] = None                                                 # and a lead that stopped arriving runs out
    built.order.vision = (61.5, 0.0, 19.0, 0.95)
    built.observe_can([], NOW + order_mod.VISION_MAX_AGE_NS + 1, v_ego=20.0)
    assert logger._select_priority_slots_locked() == [3, 9]
  finally:
    built.close()


def test_with_a_vision_lead_and_no_slot_for_it_a_car_beside_the_lane_or_beyond_the_lead_loses_priority(monkeypatch):
  lead = [(80.0, 0.0, 19.0, 0.95)]
  built = _led_recorder(monkeypatch, lead)
  try:
    logger = built.logger
    built.observe_can([], NOW, v_ego=20.0)
    _car(logger, 8, NOW, x_m=20.0, y_m=3.4, v_rel=-9.0)      # the car that left the lane, far too slow to be the lead
    _car(logger, 4, NOW, x_m=138.0, v_rel=-9.0)              # a car well beyond the lead
    assert logger._select_priority_slots_locked() == [] and built.order.unanswered == 1
    _car(logger, 6, NOW, x_m=40.0, y_m=0.5, v_rel=-9.0)      # in lane and nearer than the lead: stays
    assert logger._select_priority_slots_locked() == [6]
  finally:
    built.close()


def test_the_lead_is_matched_through_its_can_track_and_a_nearer_car_in_path_is_a_lead_too(monkeypatch):
  lead = [(61.5, 0.0, 19.0, 0.95)]
  built = _led_recorder(monkeypatch, lead)
  try:
    logger = built.logger
    built.observe_can([], NOW, v_ego=20.0)
    _car(logger, 9, NOW, x_m=60.0, y_m=0.1)                  # the lead: Array B reads 1.5 m longer than its CAN track
    _car(logger, 12, NOW, x_m=66.0, y_m=0.1)                 # the radar's second track on the same car
    _car(logger, 15, NOW, x_m=60.5, y_m=3.3)                 # a car beside it
    _can(logger, NOW, (58.5, 0.1, -1.0), (58.0, 3.3, -1.0))
    logger._select_priority_slots_locked()
    assert built.order.leads == [9] and built.order.unanswered == 0
    _can(logger, NOW, (58.5, 0.1, -1.0), (20.0, 0.4, -3.0))  # a car cuts in close: radard may take it before vision does
    logger._select_priority_slots_locked()
    assert built.order.leads == [9] and built.order.unanswered == 1
    _car(logger, 2, NOW, x_m=21.5, y_m=0.4, v_rel=-3.0)
    logger._select_priority_slots_locked()
    assert built.order.leads == [2, 9] and built.order.unanswered == 0
    _can(logger, NOW, (58.5, 0.1, -1.0), (40.0, 0.2, -2.0), (20.0, 0.4, -3.0))   # two short of the lead: the nearest counts
    logger._select_priority_slots_locked()
    assert built.order.leads == [2, 9] and built.order.unanswered == 0
    lead[0] = (0.0, 0.0, 0.0, 0.0)                           # no vision lead: the nearest CAN track in path
    built.observe_can([], NOW, v_ego=20.0)
    logger._select_priority_slots_locked()
    assert built.order.leads == [2]
  finally:
    built.close()


def test_of_two_tracks_on_the_lead_the_nearer_takes_the_match():
  def rec(x_m, kin_ns=NOW, y_m=0.0, flags_ns=0, flags=0):
    return dict(X_raw=int(x_m * 128), Vx_raw=0, Y_raw=int(y_m * 128), kin_updated_ns=kin_ns, lat_updated_ns=kin_ns,
                flags_updated_ns=flags_ns, flags=flags)
  vision = (30.0, 0.0, 0.0, False)
  slots = {5: rec(35.0)}                              # the second track, 6.5 m beyond the usual one
  assert order_mod.match(slots.items(), vision, NOW) == 5
  slots[2] = rec(28.5)
  assert order_mod.match(slots.items(), vision, NOW, held=[5]) == 2
  slots[7] = rec(28.6)                                # an equal one does not take it from the held slot
  assert order_mod.match(slots.items(), vision, NOW, held=[2]) == 2
  assert order_mod.match(slots.items(), vision, NOW, held=[2], taken=[2]) == 7
  slots[2] = rec(28.5, flags_ns=NOW, flags=0xA240)    # a coasting track loses to one radard would take
  assert order_mod.match(slots.items(), vision, NOW, held=[2]) == 7
  slots[2] = rec(28.5, flags_ns=NOW, flags=0xE260)    # a ghost never answers
  slots[7] = rec(28.6, kin_ns=NOW - 4_000_000_000)    # nor a read too old to say where the car is
  assert order_mod.match(slots.items(), vision, NOW, held=[7]) == 5
  assert order_mod.match({1: rec(28.5, y_m=2.6)}.items(), vision, NOW) is None
  can = (28.0, 0.0, 0.0, True)                        # against a CAN track the second track is too far on
  assert order_mod.match({5: rec(35.0), 1: rec(29.5)}.items(), can, NOW) == 1
  assert order_mod.match({5: rec(35.0)}.items(), can, NOW) is None


def _answer(built, radar, start, reads, v_ego=20.0):
  """Ask `reads` times and answer each from `radar` ({slot: dict(x, v, y, flags)}). Returns [(time, slot, offset)]."""
  logger, asked = built.logger, []
  for i in range(reads):
    now = start + i * STEP
    built.observe_can([], now, v_ego=v_ego)
    slot, offset, size = logger._next_read_task_locked(now)
    asked.append((now, slot, offset))
    car = radar.get(slot)
    if car is None:
      data = bytes(size)
    elif offset == xcp_mod.KIN_OFFSET:
      data = int(car["x"] * 128).to_bytes(2, "big", signed=True) + int(car["v"] * 256).to_bytes(2, "big", signed=True) + bytes(2)
    elif offset == xcp_mod.LAT_OFFSET:
      data = int(car["y"] * 128).to_bytes(2, "big", signed=True) + bytes(4)
    elif offset == 2:
      data = (50).to_bytes(2, "big") + bytes(4)
    else:
      data = car["flags"].to_bytes(2, "big") if offset == 106 else bytes(2)
    logger._handle_f4_reply_locked(slot, offset, size, b"\xff" + data, now + STEP // 2, now)
  return asked


def test_the_lead_is_read_every_radar_cycle_and_the_whole_list_every_three_seconds(monkeypatch):
  lead = [(43.0, 0.0, 19.0, 0.95)]
  built = _led_recorder(monkeypatch, lead)
  try:
    radar = {5: dict(x=41.5, v=-1.0, y=0.0, flags=0xE840),      # the lead
             11: dict(x=30.0, v=-2.0, y=3.5, flags=0xE840),     # a car beside the lane, nearer than the lead
             20: dict(x=60.0, v=-20.0, y=8.0, flags=0xE840),    # roadside clutter
             30: dict(x=50.0, v=-20.0, y=0.0, flags=0x0000)}    # words the radar left in a slot it freed
    asked = _answer(built, radar, NOW, 480)                     # ten seconds
    assert built.order.leads == [5] and not built.order.failed
    kin = {s: [t for t, slot, off in asked if slot == s and off == xcp_mod.KIN_OFFSET] for s in range(xcp_mod.NUM_SLOTS)}
    settled = [t for t in kin[5] if t > NOW + 4_000_000_000]
    assert max(b - a for a, b in zip(settled, settled[1:])) == 3 * STEP          # 62 ms: every radar cycle, never late
    for slot, times in kin.items():
      assert times and max(b - a for a, b in zip([NOW] + times, times + [asked[-1][0]])) < 3_500_000_000, slot
    assert len(kin[11]) > 4 * len(kin[20])                      # what may become the lead is read far more often
    assert len(kin[30]) <= 5                                    # a freed slot does not draw reads by being dropped
    lat = [t for t, slot, off in asked if slot == 5 and off == xcp_mod.LAT_OFFSET and t > NOW + 4_000_000_000]
    assert max(b - a for a, b in zip(lat, lat[1:])) < 400_000_000
    assert 30 not in built.logger.active_slots and not built.logger._init_queue
  finally:
    built.close()


def test_two_leads_on_a_slow_radar_leave_every_other_read_to_the_rest_of_the_list(monkeypatch):
  lead = [(43.0, 0.0, 19.0, 0.95)]
  built = _led_recorder(monkeypatch, lead)
  monkeypatch.setattr(sys.modules[__name__], "STEP", 31_000_000)       # 32 reads a second: two leads alone would take them all
  try:
    radar = {5: dict(x=41.5, v=-1.0, y=0.0, flags=0xE840), 7: dict(x=21.5, v=-3.0, y=0.3, flags=0xE840),
             11: dict(x=30.0, v=-2.0, y=3.5, flags=0xE840)}
    _answer(built, radar, NOW, 100)
    _can(built.logger, NOW + 100 * STEP, (40.0, 0.0, -1.0), (20.0, 0.3, -3.0))
    start = NOW + 100 * STEP
    built.logger._op_tracks_ns = start + 400 * STEP                    # the CAN tracks stay fresh for the run
    asked = _answer(built, radar, start, 320)                          # ten seconds
    assert built.order.leads == [7, 5]
    lead_kin = sum(1 for _, slot, off in asked if slot in (5, 7) and off == xcp_mod.KIN_OFFSET)
    assert 0.4 * len(asked) < lead_kin <= 0.5 * len(asked) + 1
    others = {slot for _, slot, off in asked if off == xcp_mod.KIN_OFFSET} - {5, 7}
    assert len(others) == xcp_mod.NUM_SLOTS - 2                        # the whole list was still read
    radar.pop(11)                                                      # the car beside leaves: the logger drops its slot
    _answer(built, radar, start + 320 * STEP, 320)
    assert 11 not in built.logger.active_slots
  finally:
    built.close()


def test_a_failing_order_hands_the_reading_back_to_the_logger(monkeypatch):
  lead = [(61.5, 0.0, 19.0, 0.95)]
  built = _led_recorder(monkeypatch, lead)
  try:
    logger, order = built.logger, built.order
    built.observe_can([], NOW, v_ego=20.0)
    monkeypatch.setattr(order_mod, "match", lambda *a, **k: 1 / 0)
    assert logger._select_priority_slots_locked() == []            # the logger's own answer, not an exception
    assert order.failed and logger._select_priority_slots_locked == order.own_priority
    assert logger._next_read_task_locked == order.own_task
    built.observe_can([], NOW + 1, v_ego=20.0)
    assert not built.stopped
  finally:
    built.close()
  monkeypatch.undo()

  built = _led_recorder(monkeypatch, lead)
  try:
    monkeypatch.setattr(order_mod, "references", lambda *a, **k: 1 / 0)
    assert built.logger._next_read_task_locked(NOW) is not None    # the read loop goes on in the logger's order
    assert built.order.failed
  finally:
    built.close()
  monkeypatch.undo()

  built = _led_recorder(monkeypatch, lead)
  try:
    built.lead_source = lambda: 1 / 0                              # the model socket failing: on from the CAN tracks
    built.observe_can([], NOW, v_ego=20.0)
    assert built.lead_source is None and not built.order.failed and not built.stopped
    assert built.logger._next_read_task_locked == built.order.task
  finally:
    built.close()


def test_closing_the_recorder_closes_the_model_socket(monkeypatch):
  closed = []
  built = _accord_recorder(monkeypatch)
  built.lead_source = SimpleNamespace(close=lambda: closed.append(True))
  built.close()
  assert closed == [True]


def test_the_table_carries_the_vision_lead_and_the_connect_reply_is_logged_once(monkeypatch):
  lead = [(61.5, 0.25, 19.0, 0.95)]
  built = _led_recorder(monkeypatch, lead)
  try:
    seen = _slot_events(monkeypatch)
    logger = built.logger
    logger.in_flight = ("CONNECT", -1, 0, 0, NOW)
    logger._process_dto_locked(b"\xff\x05\x80\x08\x08\x00\x01\x01", NOW)
    assert logger.state == "NEED_STATUS"                            # the logger still got its reply
    logger.in_flight = ("CONNECT", -1, 0, 0, NOW)
    logger._process_dto_locked(b"\xff\x01\x80\x08\x08\x00\x01\x01", NOW)
    connects = [kw for name, kw in seen if name == "array_b_recorder_connect"]
    assert connects == [dict(reply="ff05800808000101", daq=True)]
    logger.state = "READY"
    built.observe_can([], NOW, v_ego=20.0)
    table = [kw for name, kw in seen if name == "xcp_array_b_slots"][0]
    assert table["vision"] == [61.5, 0.25, 19.0, 0.95] and table["vision_age_ms"] == 0
    assert table["lead_slots"] == [] and table["unanswered"] == 1 and table["order_failed"] is False
  finally:
    built.close()


def _flags(logger, slot, now, flags):
  logger._handle_f4_reply_locked(slot, 106, 2, b"\xff" + flags.to_bytes(2, "big"), now, now)


def test_the_accord_gives_the_logger_no_can_tracks_and_its_lead_slots_are_the_nearest_in_the_path(monkeypatch):
  lead = [None]
  built = _led_recorder(monkeypatch, lead)
  try:
    logger = built.logger
    assert not built.order.can_tracks and logger._op_tracks == []    # the car has no radar tracks on CAN
    built.observe_can([], NOW, v_ego=0.0)
    for slot, x_m, y_m, flags in ((8, 4.2, 0.0, 0xE040), (15, 5.8, -0.3, 0xA040), (10, 13.9, -0.4, 0xE0D0),
                                  (21, 3.0, 3.2, 0xE040), (22, 2.0, 0.1, 0xE060), (23, 1.5, 0.0, 0x6040)):
      _car(logger, slot, NOW, x_m=x_m, y_m=y_m, v_rel=0.0)
      _flags(logger, slot, NOW, flags)
    logger._select_priority_slots_locked()
    assert built.order.leads == [8, 15]                              # not the one beside the lane, the ghost, the newborn
    lead[0] = (15.4, 0.4, 0.0, 0.95)                                 # vision's lead is the car ahead of that one
    built.observe_can([], NOW, v_ego=0.0)
    logger._select_priority_slots_locked()
    assert built.order.leads == [10, 8]                              # its slot, and the nearest in the path short of it
  finally:
    built.close()


FAR_CLASS, NEAR_CLASS = 0xE240, 0xF040    # TVA-A170: 0x0200 gives its range 5.8 m on; 0x1000 at the bumper


def test_stopping_behind_a_lead_no_fresh_slot_answers_to_searches_the_free_slots(monkeypatch):
  lead = [(4.0, 0.0, 0.0, 0.95)]                                    # vision: the car ahead's bumper 4 m on
  built = _led_recorder(monkeypatch, lead)
  try:
    logger, order = built.logger, built.order
    built.observe_can([], NOW, v_ego=0.5)
    _car(logger, 3, NOW, x_m=13.0, v_rel=0.0)                        # the radar's old slot on it, far class: 7.2 m
    _flags(logger, 3, NOW, FAR_CLASS)
    logger._select_priority_slots_locked()
    assert order.searching and order.leads == [3] and order.state()["searching"] is True
    cache = logger.slot_cache
    assert order.periods(3, cache[3], 200.0) is order_mod.AHEAD     # the lead at the ahead period
    assert order.periods(9, cache[9], 200.0) is order_mod.SEARCH_EMPTY
    logger.active_slots[9] = cache[9]                                # freed by the radar, still listed: a birth site too
    assert order.periods(9, cache[9], 200.0) is order_mod.SEARCH_FREED
    logger.active_slots.pop(9)
    order.ahead = 9
    assert order.periods(9, cache[9], 200.0) is order_mod.SEARCH_EMPTY   # no slot is read as the next ahead

    _car(logger, 20, NOW, x_m=4.2, v_rel=0.0)                        # a slot read at the bumper ends it
    built.observe_can([], NOW, v_ego=0.5)
    logger._select_priority_slots_locked()
    assert not order.searching and order.periods(9, cache[9], 200.0) is order_mod.EMPTY
    assert order.periods(order.leads[0], cache[order.leads[0]], 200.0) is order_mod.LEAD

    later = NOW + order_mod.SEARCH_FRESH_NS + 1_000_000                # a read too old to say the car is there
    built.observe_can([], later, v_ego=0.5)
    logger._select_priority_slots_locked()
    assert order.searching
    sure, quiet = (4.0, 0.0, 0.0, 0.95), later + order_mod.VISION_MAX_AGE_NS + 1
    for v_ego, vision, now in ((5.0, sure, later), (0.5, (25.0, 0.0, 0.0, 0.95), later), (0.5, (4.0, 0.0, 0.0, 0.3), later),
                               (0.5, sure, later), (0.5, None, quiet)):
      lead[0] = vision
      built.observe_can([], now, v_ego=v_ego)
      logger._select_priority_slots_locked()
      assert order.searching is ((v_ego, vision, now) == (0.5, sure, later))   # moving, too far, unsure, quiet: off
  finally:
    built.close()


def test_at_a_stop_a_new_slot_at_the_bumper_is_read_within_a_second_and_a_half(monkeypatch):
  built = _led_recorder(monkeypatch, [(4.0, 0.0, 0.0, 0.95)])
  try:
    radar = {3: dict(x=13.0, v=0.0, y=0.0, flags=FAR_CLASS)}
    radar.update({s: dict(x=30.0 + s, v=0.0, y=8.0, flags=0xE040) for s in range(21, 39)})   # roadside: 20 slots stay free
    _answer(built, radar, NOW, 150, v_ego=0.3)
    assert built.order.searching and built.order.leads == [3]
    born = NOW + 150 * STEP
    radar[20] = dict(x=4.2, v=0.0, y=0.0, flags=NEAR_CLASS)
    asked = _answer(built, radar, born, 150, v_ego=0.3)
    first = next(t for t, slot, off in asked if slot == 20 and off == xcp_mod.KIN_OFFSET)
    assert first - born < 1_500_000_000                                # was 3.2-3.5 s on routes 97/98
    lead_kin = [t for t, slot, off in asked if slot == 3 and off == xcp_mod.KIN_OFFSET and t <= first]
    assert max(b - a for a, b in zip(lead_kin, lead_kin[1:])) < 200_000_000   # still fresh for radard
    assert not built.order.searching
  finally:
    built.close()
