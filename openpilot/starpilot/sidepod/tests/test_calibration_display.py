"""The one function behind every side-pod status surface: the table of POD_UI_DESIGN.md 2.2, per side and per screen."""
import itertools

import pytest

from openpilot.cereal import log, messaging  # noqa: F401  (log registers the cereal schemas)
from openpilot.cereal import custom
from openpilot.starpilot.sidepod import calibration_display as D
from openpilot.starpilot.sidepod.calibration_display import GRAY, GREEN, RED, YELLOW, Observed

NOW = 100_000_000_000
S = 1_000_000_000

CAL = custom.PodCalibration
LINK = custom.PodLinkState.Pod


def _set(builder, values):
  for key, value in values.items():
    if isinstance(value, dict):
      _set(getattr(builder, key), value)
    else:
      setattr(builder, key, value)


def link_message(pods):
  """pods: list of dicts for PodLinkState.Pod."""
  msg = messaging.new_message("podLinkState")
  items = msg.podLinkState.init("pods", len(pods))
  for item, values in zip(items, pods, strict=True):
    _set(item, values)
  return msg.podLinkState


def cal_message(pods):
  msg = messaging.new_message("podCalibration")
  items = msg.podCalibration.init("pods", len(pods))
  for item, values in zip(items, pods, strict=True):
    values = dict(values)
    reasons = values.pop("reasons", [])
    cameras = values.pop("cameras", [])
    _set(item, values)
    item.init("reasons", len(reasons))
    for i, reason in enumerate(reasons):
      item.reasons[i] = reason
    item.init("cameras", len(cameras))
    for i, camera in enumerate(cameras):
      _set(item.cameras[i], camera)
  return msg.podCalibration


BOOT = 9_000 * S          # the boot clock of the verdict times: a zone without a current one is never `free`


def tracks_message(left="free", right="free", stale_mask=0, measured=True, left_reason="none", right_reason="none", range_covers=True):
  msg = messaging.new_message("podTracks")
  t = msg.podTracks
  for zone, state, reason in ((t.left, left, left_reason), (t.right, right, right_reason)):
    zone.state, zone.reason, zone.calibrationMeasured = state, reason, measured
    zone.rangeCoversZone = range_covers
    zone.sinceNs = NOW - 10 * S
    zone.verdictTimeNs = BOOT
  t.health.staleCameraMask = stale_mask
  return t


GOOD_CAMERAS = [{"role": 0, "physical": 0, "trustedRangeM": 8.0, "mountBand": 0}, {"role": 1, "physical": 1, "trustedRangeM": 6.0, "mountBand": 0}]


def link_pod(side="left", slot=0, **kw):
  base = {"slot": slot, "connected": True, "serial": f"POD{slot}", "side": side, "state": "active", "recoveryStep": "none",
          "sync": {"state": "locked"}, "faultBits": 0}
  base.update(kw)
  return base


def cal_pod(side="left", slot=0, status="calibrated", progress=100, **kw):
  base = {"serial": f"POD{slot}", "slot": slot, "connected": True, "status": status, "progress": progress, "side": side,
          "sideConfirmed": True, "cameras": GOOD_CAMERAS}
  base.update(kw)
  return base


def run(link_pods, cal_pods, tracks=None, enabled=True, link_age=0, cal_age=0, tracks_age=0, screen=None, now=NOW):
  link = Observed(link_message(link_pods), now - link_age) if link_pods is not None else None
  cal = Observed(cal_message(cal_pods), now - cal_age) if cal_pods is not None else None
  trk = Observed(tracks if tracks is not None else tracks_message(), now - tracks_age) if tracks is not False else None
  return D.sides(enabled, link, cal, trk, now, BOOT)


def one(side_pair, side="left"):
  return side_pair[0 if side == "left" else 1]


# ---- the table of design 2.2: one row per case -------------------------------------------------------------------------------------

def left_case(link_extra=None, cal_extra=None, tracks=None, status="calibrated", progress=100, **kw):
  return run([link_pod(**(link_extra or {})), link_pod("right", 1)],
             [cal_pod(status=status, progress=progress, **(cal_extra or {})), cal_pod("right", 1)], tracks, **kw)


ROWS = [
  # id, builder -> pair, colour, row, percent, text, moved
  ("1 no link message", lambda: run(None, None), GRAY, 1, None, None, False),
  ("1 link stale", lambda: left_case(link_age=4 * S), GRAY, 1, None, None, False),
  ("1 not connected", lambda: run([link_pod(connected=False)], [cal_pod(connected=False)]), GRAY, 1, None, None, False),
  ("2 protocol mismatch", lambda: left_case({"protocolMismatch": True}), RED, 2, None, "update needed", False),
  ("3 pod fault", lambda: left_case({"state": "fault"}), RED, 3, None, "pod fault", False),
  ("4 waiting for pod", lambda: left_case({"recoveryStep": "waitingForPod"}), RED, 4, None, "not responding", False),
  ("5 both cameras", lambda: left_case({"faultBits": 3}), RED, 5, None, "both cams down", False),
  ("6 npu", lambda: left_case({"faultBits": D.NPU}), RED, 6, None, "npu fault", False),
  ("6 isp", lambda: left_case({"faultBits": D.ISP}), RED, 6, None, "isp fault", False),
  ("6 imu bit", lambda: left_case({"faultBits": D.IMU}), RED, 6, None, "imu dead", False),
  ("6 imu reason", lambda: left_case(cal_extra={"reasons": ["imuDead"]}), RED, 6, None, "imu dead", False),
  ("7 invalid", lambda: left_case(cal_extra={"reasons": ["sideContradicted"]}, status="invalid", progress=0), RED, 7, None, "side contradicted", False),
  ("7 invalid other", lambda: left_case(status="invalid", progress=0), RED, 7, None, "cal invalid", False),
  ("8 moved", lambda: left_case(cal_extra={"reasons": ["mountChanged"]}, status="recalibrating", progress=35), YELLOW, 8, 35, "Pod moved", True),
  ("9 link recovering", lambda: left_case({"recoveryStep": "usbReset"}), YELLOW, 9, None, "link recovering", False),
  ("9 updating", lambda: left_case({"state": "update"}), YELLOW, 9, None, "updating", False),
  ("10 no calibration message", lambda: left_case(cal_age=2 * S), YELLOW, 10, None, "no data", False),
  ("10 no tracks message", lambda: left_case(tracks_age=2 * S), YELLOW, 10, None, "no data", False),
  ("10 no tracks at all", lambda: left_case(tracks=False), YELLOW, 10, None, "no data", False),
  ("11 sync init", lambda: left_case({"sync": {"state": "init"}}), YELLOW, 11, None, "no time sync", False),
  ("11 sync lost", lambda: left_case({"sync": {"state": "lost"}}), YELLOW, 11, None, "no time sync", False),
  ("11 unsynced reason", lambda: left_case(cal_extra={"reasons": ["unsynced"]}), YELLOW, 11, None, "no time sync", False),
  ("12 front camera down", lambda: left_case({"faultBits": 1}), YELLOW, 12, None, "cam front down", False),
  ("12 rear camera down", lambda: left_case({"faultBits": 2}), YELLOW, 12, None, "cam rear down", False),
  ("12 rear stale", lambda: left_case(tracks=tracks_message(stale_mask=2)), YELLOW, 12, None, "cam rear down", False),
  ("12 both stale", lambda: left_case(tracks=tracks_message(stale_mask=3)), YELLOW, 12, None, "cams not updating", False),
  ("13 zone unknown", lambda: left_case(tracks=tracks_message(left="unknown", left_reason="warmup")), YELLOW, 13, None, "zone unknown", False),
  ("13 side not confirmed", lambda: left_case(cal_extra={"sideConfirmed": False}), YELLOW, 13, None, "zone unknown", False),
  ("21 zone not seen is not yellow", lambda: left_case(tracks=tracks_message(left="unknown", left_reason="noEvidence")), GRAY, 21, None, "zone not seen",
   False),
  ("13 not measured", lambda: left_case(tracks=tracks_message(measured=False)), YELLOW, 13, None, "zone unmeasured", False),
  ("14 holdover", lambda: left_case({"sync": {"state": "holdover"}}), YELLOW, 14, None, "sync holdover", False),
  ("15 overtemp", lambda: left_case({"faultBits": D.OVERTEMP}), YELLOW, 15, None, "thermal throttle", False),
  ("15 throttle level", lambda: left_case({"health": {"throttleLevel": 2}}), YELLOW, 15, None, "thermal throttle", False),
  ("16 reduced band", lambda: left_case(cal_extra={"cameras": [{"role": 0, "physical": 0, "trustedRangeM": 6.0, "mountBand": 1},
                                                              GOOD_CAMERAS[1]]}), YELLOW, 16, None, "range reduced", False),
  ("16 height suspect", lambda: left_case(cal_extra={"reasons": ["heightSuspect"]}), YELLOW, 16, None, "range reduced", False),
  ("16 no range", lambda: left_case(cal_extra={"cameras": [{"role": 0, "physical": 0, "trustedRangeM": 0.0}, GOOD_CAMERAS[1]]}), YELLOW, 16,
   None, "range reduced", False),
  ("17 other fault bit", lambda: left_case({"faultBits": D.WATCHDOG}), YELLOW, 17, None, "fault 0x100", False),
  ("18 uncalibrated", lambda: left_case(status="uncalibrated", progress=0), YELLOW, 18, 0, None, False),
  ("18 calibrating", lambda: left_case(status="calibrating", progress=42), YELLOW, 18, 42, None, False),
  ("18 redo", lambda: left_case(cal_extra={"reasons": ["redoRequested"]}, status="recalibrating", progress=60), YELLOW, 18, 60, None, False),
  ("20 range building, occupied", lambda: left_case(tracks=tracks_message(left="occupied", range_covers=False)), YELLOW, 20, None, "range building", False),
  ("20 range building, free", lambda: left_case(tracks=tracks_message(left="free", range_covers=False)), YELLOW, 20, None, "range building", False),
  ("19 working", lambda: left_case(), GREEN, 19, None, None, False),
]


@pytest.mark.parametrize("name,build,colour,row,percent,text,moved", ROWS, ids=[r[0] for r in ROWS])
def test_table_row(name, build, colour, row, percent, text, moved):
  status = one(build())
  assert (status.colour, status.row, status.percent, status.text, status.moved) == (colour, row, percent, text, moved)
  assert status.mark == D.MARKS[colour]
  if colour == GREEN and percent is None:
    assert status.zone_valid, "green without a number needs a valid zone"


def test_other_side_is_independent():
  pair = left_case({"state": "fault"})
  assert (pair[0].colour, pair[1].colour, pair[1].row) == (RED, GREEN, 19)
  pair = left_case(cal_extra={"reasons": ["mountChanged"]}, status="recalibrating", progress=10)
  assert (pair[0].colour, pair[0].percent, pair[1].colour, pair[1].percent) == (YELLOW, 10, GREEN, None)
  pair = run([link_pod("left", 0), link_pod("right", 1, faultBits=2)], [cal_pod("left", 0), cal_pod("right", 1)])
  assert (pair[0].colour, pair[1].colour, pair[1].text) == (GREEN, YELLOW, "cam rear down")


def test_each_side_has_its_own_zone():
  tracks = tracks_message(left="free", right="unknown")
  pair = run([link_pod("left", 0), link_pod("right", 1)], [cal_pod("left", 0), cal_pod("right", 1)], tracks)
  assert (pair[0].colour, pair[0].zone_valid, pair[1].colour, pair[1].text) == (GREEN, True, YELLOW, "zone unknown")


def test_side_conflict_turns_both_red():
  pair = run([link_pod("left", 0), link_pod("left", 1)], [cal_pod("left", 0, status="invalid", progress=0, reasons=["sideConflict"]),
                                                          cal_pod("left", 1, status="invalid", progress=0, reasons=["sideConflict"])])
  assert [s.colour for s in pair] == [RED, RED] and [s.text for s in pair] == ["side conflict"] * 2


def test_pod_without_decided_side_uses_its_slot():
  pair = run([link_pod("unassigned", 1)], [cal_pod("unassigned", 1, status="calibrating", progress=20)])
  assert (pair[0].colour, pair[1].colour, pair[1].percent) == (GRAY, YELLOW, 20)


def test_calibration_side_beats_link_side():
  pair = run([link_pod("left", 0)], [cal_pod("right", 0, status="calibrating", progress=5)])
  assert (pair[0].colour, pair[1].colour) == (GRAY, YELLOW)


def test_priority_red_beats_yellow_beats_green():
  # a fault plus thermal throttle stays red with the fault's line; thermal plus calibrating is yellow with its number
  pair = left_case({"state": "fault", "faultBits": D.OVERTEMP})
  assert (pair[0].colour, pair[0].text) == (RED, "overheating")
  pair = left_case({"faultBits": D.OVERTEMP}, status="calibrating", progress=50)
  assert (pair[0].colour, pair[0].percent, pair[0].text) == (YELLOW, 50, "thermal throttle")
  pair = left_case({"recoveryStep": "usbReset", "faultBits": 1}, cal_extra={"reasons": ["mountChanged"]}, status="recalibrating", progress=7)
  assert pair[0].row == 8                       # "moved" wins over every later yellow


def test_feature_off_is_empty():
  assert run([link_pod()], [cal_pod()], enabled=False) == ()


def test_number_only_while_calibrating():
  for status in ("uncalibrated", "calibrating", "recalibrating"):
    assert left_case(status=status, progress=33)[0].percent == 33
  assert left_case(status="calibrated", progress=100)[0].percent is None
  # never beside a red icon, never beside gray
  assert left_case({"state": "fault"}, status="calibrating", progress=33)[0].percent is None
  assert run(None, None)[0].percent is None
  # gone in the first message after calibrated, whatever refinement says
  assert left_case(cal_extra={"refinement": 40})[0].percent is None


def test_percent_is_clamped():
  assert left_case(status="calibrating", progress=250)[0].percent == 100


def test_unknown_status_value_is_never_green_alone():
  # the schema's enum is read as invalid by readers of a newer writer; a status string the table does not know cannot be green alone
  pair = left_case(status="calibrated", tracks=tracks_message(left="unknown"))
  assert pair[0].colour == YELLOW


def test_zone_valid_follows_the_tracker():
  pair = left_case()
  assert pair[0].zone_valid
  pair = left_case(tracks=tracks_message(left="occupied"))
  assert (pair[0].colour, pair[0].zone_valid) == (GREEN, True)       # occupied is a verdict, not unknown


# ---- every value of the schema ----------------------------------------------------------------------------------------------------

def test_every_calibration_status_of_the_schema_is_handled():
  names = list(CAL.Status.schema.enumerants)
  assert set(names) == {"uncalibrated", "calibrating", "calibrated", "recalibrating", "invalid"}
  for status in names:
    pair = left_case(status=status, progress=0 if status != "calibrated" else 100)
    colour = pair[0].colour
    assert colour == {"uncalibrated": YELLOW, "calibrating": YELLOW, "calibrated": GREEN, "recalibrating": YELLOW, "invalid": RED}[status]
    assert (pair[0].percent is not None) == (status in D.CALIBRATING)
    assert D.STATUS_WORDS[status]


def test_every_reason_of_the_schema_has_wording_and_a_short_line():
  for reason in CAL.Reason.schema.enumerants:
    if reason == "none":
      continue
    assert D.REASON_TEXTS.get(reason), reason
    pair = left_case(cal_extra={"reasons": [reason]}, status="invalid", progress=0)
    assert pair[0].colour == RED
    line = pair[0].identifier
    assert line.startswith("POD L: ") and len(line) <= D.LINE_MAX, line


def test_every_requirement_kind_has_a_label():
  for kind in CAL.Req.schema.enumerants:
    assert D.REQ_LABELS.get(kind) and D.REQ_TEXTS.get(kind), kind


def test_every_line_fits_28_characters_on_both_sides():
  lines = [r[5] for r in ROWS if r[5]] + [line for _, line in D.INVALID_LINES] + ["fault 0x3ff", "range reduced", D.RANGE_BUILDING_TEXT]
  for side in D.SIDES:
    for text in lines:
      status = D.PodSideStatus(side, RED, 7, None, text, text == D.MOVED_TEXT, False)
      line = status.identifier
      assert len(line) <= D.LINE_MAX if text != D.MOVED_TEXT else line == "Pod moved", line


def test_pod_moved_is_registered_for_translation():
  from openpilot.starpilot.ui import translation_strings
  assert D.MOVED_TEXT in translation_strings.MESSAGES


# ---- per screen -------------------------------------------------------------------------------------------------------------------

def test_compact_screen_never_has_a_word():
  for _, build, *_ in ROWS:
    for status in build():
      assert D.present(status, "compact").line is None


def test_large_and_starport_carry_the_line_and_moved_has_no_prefix():
  pair = left_case(cal_extra={"reasons": ["mountChanged"]}, status="recalibrating", progress=35)
  for screen in ("large", "starport"):
    p = D.present(pair[0], screen)
    assert (p.colour, p.number, p.line, p.mark) == (YELLOW, 35, "Pod moved", "!")
    assert D.present(pair[1], screen).line is None
  pair = run([link_pod("left", 0, faultBits=2), link_pod("right", 1)], [cal_pod("left", 0), cal_pod("right", 1, status="invalid", progress=0,
             reasons=["noFactoryRecord"])])
  assert D.present(pair[0], "large").line == "POD L: cam rear down"
  assert D.present(pair[1], "starport").line == "POD R: no factory record"
  with pytest.raises(ValueError):
    D.present(pair[0], "watch")


def test_gray_green_yellow_red_each_carry_a_mark():
  assert D.MARKS == {GRAY: "slash", GREEN: "", YELLOW: "!", RED: "x"}


# ---- the hard rule as a property -------------------------------------------------------------------------------------------------

LINK_CASES = [{}, {"state": "fault"}, {"state": "update"}, {"protocolMismatch": True}, {"recoveryStep": "usbReset"},
              {"recoveryStep": "waitingForPod"}, {"faultBits": 1}, {"faultBits": 3}, {"faultBits": D.OVERTEMP},
              {"faultBits": D.NPU}, {"sync": {"state": "lost"}}, {"sync": {"state": "holdover"}}, {"health": {"throttleLevel": 1}},
              {"connected": False}]
CAL_CASES = [{"status": "calibrated", "progress": 100}, {"status": "calibrating", "progress": 30}, {"status": "uncalibrated", "progress": 0},
             {"status": "recalibrating", "progress": 20, "reasons": ["mountChanged"]},
             {"status": "recalibrating", "progress": 60, "reasons": ["redoRequested"]},
             {"status": "invalid", "progress": 0, "reasons": ["tiltedDown"]}, {"status": "calibrated", "progress": 100, "sideConfirmed": False},
             {"status": "calibrated", "progress": 100, "reasons": ["heightSuspect"]},
             {"status": "calibrated", "progress": 100, "cameras": [{"role": 0, "physical": 0, "trustedRangeM": 0.0}]}]
TRACKS_CASES = [dict(), dict(left="unknown", left_reason="warmup"), dict(left="occupied"), dict(stale_mask=1), dict(measured=False),
               dict(range_covers=False), dict(left="occupied", range_covers=False), dict(left="unknown", left_reason="unconfirmed"),
               dict(left="unknown", left_reason="unconfirmed", range_covers=False), dict(left="unknown", left_reason="unconfirmed", measured=False), False]
AGE_CASES = [(0, 0, 0), (0, 2 * S, 0), (0, 0, 2 * S), (4 * S, 0, 0), (0, 5 * S, 5 * S)]


def test_hard_rule_sweep():
  """Whenever the icon is green without a number, that side's zone is fresh and not unknown (but for `unconfirmed`, which is never shown or
  used as free); checked over every combination."""
  count = 0
  for link_extra, cal_extra, tr, (la, ca, ta) in itertools.product(LINK_CASES, CAL_CASES, TRACKS_CASES, AGE_CASES):
    tracks = tracks_message(**tr) if tr is not False else False
    pair = run([link_pod("left", 0, **link_extra), link_pod("right", 1)], [cal_pod("left", 0, **cal_extra), cal_pod("right", 1)], tracks,
               link_age=la, cal_age=ca, tracks_age=ta)
    zone_fresh = tracks is not False and ta <= D.FRESH_MAX_AGE_NS
    zone_state = None if not zone_fresh else str(tracks.left.state)
    for status in pair[:1]:
      count += 1
      if status.colour == GREEN and status.percent is None:
        held = zone_state == "unknown" and str(tracks.left.reason) == "unconfirmed"
        assert zone_fresh and (zone_state in ("free", "occupied") or held) and la <= D.LINK_MAX_AGE_NS and ca <= D.FRESH_MAX_AGE_NS
        if held:
          assert not status.zone_valid and status.row == 23 and status.zone == D.zone_display.UNAVAILABLE and tracks.left.calibrationMeasured
          assert D.blindspot.side_block(tracks.left, BOOT) == D.blindspot.NO_VIEW        # the automatic change is held
        else:
          assert status.zone_valid and status.row == 19
        assert tracks.left.rangeCoversZone, "green only while the trusted range covers the zone (owner 2026-12-15)"
      if status.colour in (RED, GRAY):
        assert status.percent is None
      if status.percent is not None:
        assert cal_extra["status"] in D.CALIBRATING and status.colour in (GREEN, YELLOW)
      if status.identifier is not None:
        assert len(status.identifier) <= D.LINE_MAX
      assert (status.colour == GRAY) == (status.row == 1)
      assert (status.colour in (GRAY, GREEN) or status.row == 18) == (status.text is None)
      if status.colour == GREEN:   # owner 2026-12-14: never green while the pod calibrates or recalibrates
        assert cal_extra["status"] == "calibrated" and status.percent is None
      if cal_extra["status"] in D.CALIBRATING and status.percent is not None:
        assert status.colour == YELLOW or status.colour == YELLOW
  assert count > 1500


def test_both_sides_are_independent_in_the_sweep():
  for left_status, right_status in itertools.product(CAL_CASES[:6], CAL_CASES[:6]):
    pair = run([link_pod("left", 0), link_pod("right", 1)], [cal_pod("left", 0, **left_status), cal_pod("right", 1, **right_status)])
    alone_left = run([link_pod("left", 0)], [cal_pod("left", 0, **left_status)])
    alone_right = run([link_pod("right", 1)], [cal_pod("right", 1, **right_status)])
    assert pair[0] == alone_left[0] and pair[1] == alone_right[1]


def test_stale_tracker_and_dead_link():
  assert left_case(tracks_age=2 * S)[0].colour == YELLOW           # podTracks stops: yellow, never green
  assert left_case(cal_age=2 * S)[0].colour == YELLOW             # podcalibd stops
  assert left_case(link_age=4 * S)[0].colour == GRAY and left_case(link_age=4 * S)[1].colour == GRAY   # podLinkState stops: gray
  assert left_case(link_age=-S)[0].colour == GRAY                  # a message from the future is not fresh


# ---- text model ----------------------------------------------------------------------------------------------------------------------

def test_document_for_a_calibrating_and_a_moved_pod():
  link = Observed(link_message([link_pod("left", 0), link_pod("right", 1)]), NOW)
  cal = Observed(cal_message([cal_pod("left", 0, status="recalibrating", progress=35, reasons=["mountChanged"], mountEvents=1, refinement=10),
                              cal_pod("right", 1)]), NOW)
  doc = D.document(True, link, cal, Observed(tracks_message(), NOW), NOW)
  left, right = doc["pods"]
  assert doc["live"] and (left["side"], right["side"]) == ("left", "right")
  assert (left["status_text"], left["progress"], left["colour"], left["identifier"], left["moved"]) == ("Recalibrating", 35, YELLOW, "Pod moved", True)
  assert [r["text"] for r in left["reasons"]] == ["The pod has moved. Calibrating again."]
  assert (right["status_text"], right["colour"], right["identifier"], right["range"]) == ("Calibrated", GREEN, None, "front 8.0 m · rear 6.0 m")
  assert D.document(False, link, cal, None, NOW)["pods"] == []


def test_document_reduced_range_hint_and_fault():
  link = Observed(link_message([link_pod("left", 0)]), NOW)
  reduced = [{"role": 0, "physical": 0, "trustedRangeM": 6.0, "mountBand": 1}, GOOD_CAMERAS[1]]
  cal = Observed(cal_message([cal_pod("left", 0, reasons=["tiltedDown"], cameras=reduced)]), NOW)
  pod = D.document(True, link, cal, Observed(tracks_message(), NOW), NOW)["pods"][0]
  assert pod["reasons"][0]["severity"] == "hint" and pod["reasons"][0]["text"].startswith("Tilted down: range reduced")
  cal = Observed(cal_message([cal_pod("left", 0, status="invalid", progress=0, reasons=["tiltedDown"], cameras=[{"mountBand": 2}])]), NOW)
  pod = D.document(True, link, cal, Observed(tracks_message(), NOW), NOW)["pods"][0]
  assert pod["reasons"][0]["severity"] == "fault" and pod["colour"] == RED and pod["identifier"] == "POD L: mount tilted down"


def test_document_without_live_calibration():
  link = Observed(link_message([link_pod("left", 0)]), NOW)
  doc = D.document(True, link, None, None, NOW)
  assert not doc["live"] and doc["pods"][0]["colour"] == YELLOW and doc["pods"][0]["identifier"] == "POD L: no data"


def test_read_sm_handles_missing_and_dead_services():
  class Sm:
    seen = {"podLinkState": True, "podCalibration": False, "podTracks": True}
    alive = {"podLinkState": True, "podTracks": False}
    logMonoTime = {"podLinkState": 5, "podCalibration": 0, "podTracks": 9}

    def __getitem__(self, key):
      return key

  link, cal, tracks = D.read_sm(Sm(), NOW)
  assert link == Observed("podLinkState", 5) and cal is None and tracks is None
  assert D.read_sm(object(), NOW) == (None, None, None)


def test_green_needs_the_range_to_cover_the_zone_and_yellow_says_so_on_the_larger_screens():
  """owner 2026-12-15: going from yellow to green means this side can check lane-change clearance now"""
  for state in ("free", "occupied"):
    short = one(left_case(tracks=tracks_message(left=state, range_covers=False)))
    assert (short.colour, short.row, short.percent, short.text) == (YELLOW, 20, None, "range building")
    assert D.present(short, "compact").line is None and "range building" in D.present(short, "large").line
    assert one(left_case(tracks=tracks_message(left=state))).colour == GREEN
  # nothing else changes: an unknown zone and a calibrating pod keep their rows, the other side its own colour
  assert one(left_case(tracks=tracks_message(left="unknown", left_reason="warmup", range_covers=False))).row == 13
  assert one(left_case(status="calibrating", progress=40, tracks=tracks_message(range_covers=False))).row == 18
  assert one(left_case(tracks=tracks_message(range_covers=False)), "right").row == 20 and one(left_case(), "right").row == 19


# ---- `unconfirmed`: the raw-box guard holds one `free` back.  The named exception to "green needs a zone that is not unknown" ----------

def unconfirmed_tracks(**kw):
  return tracks_message(left="unknown", left_reason="unconfirmed", **kw)


def test_an_unconfirmed_zone_stays_green_and_is_not_the_zone_unknown_row():
  left = one(left_case(tracks=unconfirmed_tracks()))
  assert (left.colour, left.row, left.percent, left.text) == (GREEN, 23, None, None)


@pytest.mark.parametrize("kw,row", [
  ({"link_extra": {"sync": {"state": "holdover"}}}, 14),
  ({"link_extra": {"faultBits": D.OVERTEMP}}, 15),
  ({"cal_extra": {"reasons": ["heightSuspect"]}}, 16),
  ({"link_extra": {"faultBits": D.WATCHDOG}}, 17),
])
def test_a_degraded_or_fault_row_wins_over_the_green_of_an_unconfirmed_zone(kw, row):
  left = one(left_case(tracks=unconfirmed_tracks(), **kw))
  assert (left.colour, left.row) == (YELLOW, row)


def test_a_short_range_wins_over_the_green_of_an_unconfirmed_zone():
  left = one(left_case(tracks=unconfirmed_tracks(range_covers=False)))
  assert (left.colour, left.row, left.text) == (YELLOW, 20, "range building")


def test_an_unconfirmed_zone_is_never_free_on_the_tile_or_for_the_lane_change():
  """the same zone with a current verdict and `sight` alive: as `free` it blanks and releases, as `unconfirmed` it does neither."""
  def seen(msg):
    msg.left.sight = "alive"
    return msg

  free = seen(tracks_message())
  assert one(left_case(tracks=free)).zone == D.zone_display.FREE and D.blindspot.side_block(free.left, BOOT) is False     # the control
  held = seen(unconfirmed_tracks())
  left = one(left_case(tracks=held))
  assert not left.zone_valid and left.zone == D.zone_display.UNAVAILABLE
  assert D.blindspot.side_block(held.left, BOOT) == D.blindspot.NO_VIEW
  memory, t = D.zone_display.ZoneMemory(), [NOW]

  def step(zone, signal=False, dt=100_000_000):
    t[0] += dt
    return memory.step({"left": zone, "right": D.zone_display.NONE}, (signal, False), 20.0, t[0])["left"]

  assert step(D.zone_display.NONE) == D.zone_display.NONE
  assert step(left.zone) == D.zone_display.UNAVAILABLE
  assert [step(D.zone_display.FREE) for _ in range(10)] == [D.zone_display.UNAVAILABLE] * 10         # held 1 s
  assert step(D.zone_display.FREE) == D.zone_display.NONE
  assert step(left.zone, signal=True) == D.zone_display.ADVISORY                                      # the turn-signal advisory

