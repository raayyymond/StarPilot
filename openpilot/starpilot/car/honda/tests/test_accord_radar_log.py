"""The Accord radar log: what can be sent, when it gives up, what is recorded, and that nothing drives on it."""
from __future__ import annotations

import ast
from pathlib import Path
from types import SimpleNamespace

import pytest

from opendbc.car.honda.values import HondaFlags
import openpilot.starpilot.car.honda.xcp_radar_logger as xcp_mod
from openpilot.starpilot.car.honda import array_b_recorder as recorder

ROOT = Path(__file__).resolve().parents[5]
OK = b"\xFF" + bytes(7)
ERROR = b"\xFE\x25" + bytes(6)
SEED = b"\xFF\x00\x12\x34\x56\x78\x00\x00"
LOCKED = b"\xFF\x00\x04" + bytes(5)     # GET_STATUS: resource 0x04 protected
MS = 1_000_000


@pytest.fixture(autouse=True)
def _no_replay(monkeypatch):
  monkeypatch.delenv("REPLAY", raising=False)


def _logger():
  return xcp_mod.XcpRadarLogger(SimpleNamespace(brand="honda", flags=int(HondaFlags.BOSCH), passive=False))


def _drive(logger, answer, seconds: float, rtt_ms: int = 20):
  """Run the logger on a 1 ms clock against `answer(request) -> reply or None`. Returns [(ms, request)]."""
  sent, reply = [], None
  t0 = 10_000 * MS
  logger.next_can_sends(t0)
  for ms in range(int(seconds * 1000)):
    now = t0 + ms * MS
    if reply is not None and now >= reply[0]:
      logger.observe_can([(now, [(xcp_mod.XCP_DTO, reply[1], 1)])], now)
      reply = None
    for frame in logger.next_can_sends(now):
      assert frame.address == 0x1EC00079 and frame.src == 1
      sent.append((ms, bytes(frame.dat)))
      data = answer(bytes(frame.dat))
      reply = None if data is None else (now + rtt_ms * MS, data)
  return sent


def _radar(**replies):
  table = {0xFF: OK, 0xFD: LOCKED, 0xF8: SEED, 0xF7: OK, 0xF4: OK} | {int(k[1:], 16): v for k, v in replies.items()}
  return lambda pkt: table[pkt[0]]


def test_every_frame_of_a_working_session_is_allowed_and_rate_limited():
  logger = _logger()

  def radar(pkt):
    if pkt[0] != 0xF4:
      return _radar()(pkt)
    return b"\xFF\xE0\x40\x00\x10\x00\x00\x00"            # measured flags, so every slot holds something
  sent = _drive(logger, radar, 30.0, rtt_ms=1)                        # a radar answering almost at once
  assert [pkt[:3] for _, pkt in sent[:4]] == [b"\xFF\x00\x00", b"\xFD\x00\x00", b"\xF8\x00\x04", b"\xF7\x04" + xcp_mod.key_for_seed(SEED[2:6])[:1]]
  assert sent[0][0] >= 500                                            # not before the card loop has run 0.5 s
  assert all(xcp_mod.frame_allowed(pkt) for _, pkt in sent)
  assert min(b[0] - a[0] for a, b in zip(sent, sent[1:])) >= 18       # never above 55 requests a second
  reads = [pkt for _, pkt in sent if pkt[0] == 0xF4]
  offsets = {((int.from_bytes(p[4:8], "big") - 0x40034F9C) % 136, p[1]) for p in reads}
  assert offsets == {(18, 6), (24, 6), (2, 6), (106, 2), (127, 2)}
  assert {(int.from_bytes(p[4:8], "big") - 0x40034F9C) // 136 for p in reads} == set(range(40))
  assert logger.stop_reason is None


@pytest.mark.parametrize("pkt, allowed", [
  (b"\xFF" + bytes(7), True), (b"\xFD" + bytes(7), True), (b"\xF8\x00\x04" + bytes(5), True), (b"\xF7\x04\x01\x02\x03\x04\x00\x00", True),
  (b"\xF4\x06\x00\x00\x40\x03\x4F\x9C", True), (b"\xF4\x02\x00\x00\x40\x03\x64\xDA", True),
  (b"\xFE" + bytes(7), False), (b"\xF0" + bytes(7), False), (b"\xF6\x00\x00\x00\x40\x03\x4F\x9C", False),
  (b"\xF4\x07\x00\x00\x40\x03\x4F\x9C", False), (b"\xF4\x06\x00\x00\x40\x03\x4F\x9B", False), (b"\xF4\x02\x00\x00\x40\x03\x64\xDB", False),
  (b"\xF4\x06\x00\x01\x40\x03\x4F\x9C", False), (b"\xF8\x00\x00" + bytes(5), False), (b"\xFF\x01" + bytes(6), False),
])
def test_the_frame_allow_list(pkt, allowed):
  assert xcp_mod.frame_allowed(pkt) is allowed


def test_a_frame_outside_the_list_is_never_sent():
  logger = _logger()
  logger._next_cto_locked = lambda now_ns: b"\xF0" + bytes(7)
  assert logger.next_can_sends(1) == []
  assert logger.stop_reason == "frame_not_allowed"


def test_a_silent_radar_is_asked_every_two_seconds_and_no_faster():
  sent = _drive(_logger(), lambda pkt: None, 20.0)
  assert all(pkt == b"\xFF" + bytes(7) for _, pkt in sent)
  assert min(b[0] - a[0] for a, b in zip(sent, sent[1:])) >= 2000


@pytest.mark.parametrize("replies", [{"xF7": ERROR}, {"xF8": ERROR}, {"xF7": None}, {"xF8": None}, {"xF8": b"\xFF\x00\x12"}])
def test_an_unlock_that_is_refused_or_unanswered_is_tried_twice_and_never_again(replies):
  logger = _logger()
  sent = _drive(logger, _radar(**replies), 60.0)
  assert logger.stop_reason == "unlock_refused" and logger.state == "STOPPED"
  assert len([1 for _, pkt in sent if pkt[0] == 0xF8]) == 2
  assert len([1 for _, pkt in sent if pkt[0] == 0xF7]) <= 2
  assert not [1 for _, pkt in sent if pkt[0] == 0xF4]
  connects = [ms for ms, pkt in sent if pkt[0] == 0xFF]
  assert len(connects) == 2 and connects[1] - connects[0] >= 2000


@pytest.mark.parametrize("command", ["xFF", "xFD"])
def test_a_refused_connection_is_tried_three_times(command):
  logger = _logger()
  sent = _drive(logger, _radar(**{command: ERROR}), 60.0)
  assert logger.stop_reason == "connect_refused"
  assert len([1 for _, pkt in sent if pkt[0] == 0xFF]) == 3
  assert not [1 for _, pkt in sent if pkt[0] in (0xF8, 0xF7, 0xF4)]


def test_a_refused_read_reconnects_no_faster_than_every_two_seconds_and_the_recorder_gives_up():
  logger = _logger()
  rec = recorder.ArrayBRecorder(logger)
  sent, reply, radar = [], None, _radar(xF4=ERROR)
  for ms in range(60_000):
    now = (10_000 + ms) * MS
    if reply is not None and now >= reply[0]:
      rec.observe_can([(now, [(xcp_mod.XCP_DTO, reply[1], 1)])], now)
      reply = None
    elif ms % 10 == 0:
      rec.observe_can([], now)
    for frame in rec.next_can_sends(now):
      sent.append((ms, bytes(frame.dat)))
      reply = (now + 20 * MS, radar(bytes(frame.dat)))
  assert rec.stopped
  connects = [ms for ms, pkt in sent if pkt[0] == 0xFF]
  assert len(connects) == recorder.MAX_SESSION_LOSSES
  assert min(b - a for a, b in zip(connects, connects[1:])) >= 2000
  assert len([1 for _, pkt in sent if pkt[0] == 0xF4]) == recorder.MAX_SESSION_LOSSES


def test_nothing_is_sent_while_may_send_is_off():
  logger = _logger()
  logger.may_send = False
  assert _drive(logger, _radar(), 5.0) == []


def test_the_message_carries_position_speed_and_validity(monkeypatch):
  import openpilot.cereal.messaging as messaging
  sent = []
  publish = recorder.Publisher.__new__(recorder.Publisher)
  publish.messaging, publish.pm = messaging, SimpleNamespace(send=lambda name, msg: sent.append((name, msg)))
  target = dict(slot=5, radar_track_id=9, dRel_m=41.5, yRel_m=-0.5, vRel_mps=-1.0, vyRel_mps=0.25, ax_mps2=-0.5, stage="measured",
                measured=True, ghost=False, in_path=True, age=50, flags=0xE040, flags_wire=0xF040, qual=20, cls_conf=80,
                range_ahead_m=0.0, kin_age_ms=25.0, lat_updated_ns=900 * MS)
  publish(1000 * MS, 20.0, [target])
  (name, msg), = sent
  event = msg.as_reader()
  assert name == "accordRadarLog" and event.valid and event.which() == "accordRadarLog"
  assert event.accordRadarLog.vEgo == 20.0
  track = event.accordRadarLog.tracks[0]
  assert (track.slot, track.trackId, track.dRel, track.yRel, track.vRel) == (5, 9, 41.5, -0.5, -1.0)
  assert track.measured and not track.ghost and track.stage == "measured" and track.flags == 0xF040
  assert track.kinAgeMs == 25.0 and track.latAgeMs == 100.0


# ---- nothing that drives the car reads it
WRITERS = {
  "openpilot/starpilot/car/honda/array_b_recorder.py",
  "openpilot/cereal/services.py",
}
NAMES = ("accordRadarLog", "AccordRadarLog")
MODULES = ("array_b_recorder", "xcp_radar_logger", "array_b_read_order", "array_b_object_class")


def _sources():
  for top in ("openpilot", "opendbc_repo/opendbc"):
    for path in (ROOT / top).rglob("*.py"):
      relative = path.relative_to(ROOT).as_posix()
      if "/tests/" not in relative and not path.name.startswith("test_"):
        yield relative, path


def test_no_other_module_names_the_message():
  found = {relative for relative, path in _sources() if any(name in path.read_text(errors="ignore") for name in NAMES)}
  assert found == WRITERS


def test_only_card_imports_the_reader():
  users = set()
  for relative, path in _sources():
    text = path.read_text(errors="ignore")
    if not any(m in text for m in MODULES):
      continue
    for node in ast.walk(ast.parse(text)):
      if isinstance(node, (ast.Import, ast.ImportFrom)):
        imported = {a.name.split(".")[-1] for a in node.names} | {(getattr(node, "module", None) or "").split(".")[-1]}
        if imported & set(MODULES) and Path(relative).stem not in MODULES:
          users.add(relative)
  assert users == {"openpilot/selfdrive/car/card.py"}


def _code(name):
  """The module without its comments and docstrings."""
  tree = ast.parse((ROOT / f"openpilot/starpilot/car/honda/{name}.py").read_text())
  for node in ast.walk(tree):
    body = getattr(node, "body", None)
    if isinstance(body, list) and body and isinstance(body[0], ast.Expr) and isinstance(getattr(body[0], "value", None), ast.Constant):
      body[0] = ast.Pass()
  return ast.unparse(tree)


def test_the_reader_writes_no_file_and_no_driving_message():
  for name in MODULES:
    text = _code(name)
    for word in ("/dev/shm", "radarTracks", "liveTracks", "radarState", "carControl", "carState", "longitudinalPlan", "params.put"):
      assert word not in text, (name, word)


def test_the_accord_stays_radarless():
  from opendbc.car.honda.bosch_a_radar import VERIFIED_BOSCH_A_CARS
  from opendbc.car.honda.values import CAR
  assert CAR.HONDA_ACCORD not in VERIFIED_BOSCH_A_CARS


@pytest.mark.parametrize("parked, available", [(True, True), (False, False)])
def test_the_switch_is_off_by_default_and_changes_only_while_parked(tmp_path, parked, available):
  from openpilot.starpilot.car.honda import xcp_radar_log
  from openpilot.starpilot.ui.honda_xcp_radar_feature import HondaXcpRadarFeature
  params = SimpleNamespace(get_param_path=lambda key: str(tmp_path / key))
  cp = SimpleNamespace(brand="honda", carFingerprint="HONDA_ACCORD", flags=int(HondaFlags.BOSCH), notCar=False, passive=False,
                       dashcamOnly=False, openpilotLongitudinalControl=True, carFw=[SimpleNamespace(ecu="fwdRadar", address=0x18DAB0F1, fwVersion=b"36802-TVA-A170\x00\x00",
                                                                 logging=False)])
  authority = {"preferences": True, "parked_preferences": parked}
  owner = SimpleNamespace(params=params, vehicle_params=lambda: cp, authority=authority.__getitem__, vehicle_fingerprint=lambda: "fp")
  feature = HondaXcpRadarFeature(owner, galaxy=lambda: True)
  row, = feature.rows(parked)
  assert (row.key, row.value, row.default_value, row.available) == (xcp_radar_log.KEY, "Off", "Off", available)
  request = SimpleNamespace(key=row.key, value="On", expected=None, dependencies=(), related_source=None, display_unit="",
                            direction="", capability=row.capability, vehicle_fingerprint="fp")
  assert feature.apply(request) is available
  assert (tmp_path / xcp_radar_log.KEY).exists() is available
  assert xcp_radar_log.enabled(params, cp) is available
  assert HondaXcpRadarFeature(owner, galaxy=lambda: False).rows(parked) == ()


def test_the_radar_is_never_polled_with_factory_cruise(tmp_path):
  from openpilot.starpilot.car.honda import xcp_radar_log
  params = SimpleNamespace(get_param_path=lambda key: str(tmp_path / key))
  (tmp_path / xcp_radar_log.KEY).write_bytes(b"1")
  cp = SimpleNamespace(brand="honda", carFingerprint="HONDA_ACCORD", flags=int(HondaFlags.BOSCH), notCar=False, passive=False,
                       dashcamOnly=False, openpilotLongitudinalControl=True,
                       carFw=[SimpleNamespace(ecu="fwdRadar", address=0x18DAB0F1, fwVersion=b"36802-TVA-A170", logging=False)])
  assert xcp_radar_log.enabled(params, cp)
  cp.openpilotLongitudinalControl = False
  assert xcp_radar_log.capability(cp, params) is None
  assert not xcp_radar_log.enabled(params, cp)
  assert recorder.build(cp, send_lock=None, pm=None, params=params) is None


def test_a_radar_going_silent_mid_session_is_left_alone_and_given_up():
  logger = _logger()
  rec = recorder.ArrayBRecorder(logger)
  sent, reply, radar = [], None, _radar()
  silent_from = 5_000
  for ms in range(60_000):
    now = (10_000 + ms) * MS
    if reply is not None and now >= reply[0]:
      rec.observe_can([(now, [(xcp_mod.XCP_DTO, reply[1], 1)])], now)
      reply = None
    elif ms % 10 == 0:
      rec.observe_can([], now)
    for frame in rec.next_can_sends(now):
      sent.append((ms, bytes(frame.dat)))
      reply = (now + 20 * MS, radar(bytes(frame.dat))) if ms < silent_from else None
  after = [(ms, pkt) for ms, pkt in sent if ms >= silent_from]
  assert len([1 for ms, pkt in sent if pkt[0] == 0xF4 and ms < silent_from]) > 100
  reads = [ms for ms, pkt in after if pkt[0] == 0xF4]
  assert len(reads) == 5 and reads[-1] < silent_from + 1_000      # five unanswered reads end the session
  connects = [ms for ms, pkt in after if pkt[0] == 0xFF]
  assert all(b - a >= 2000 for a, b in zip(connects, connects[1:]))
  assert rec.stopped and after[-1][0] < silent_from + 33_000      # then CONNECT every 2 s, and nothing after 30 s
