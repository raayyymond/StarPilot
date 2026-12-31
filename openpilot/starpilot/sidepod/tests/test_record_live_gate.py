"""A calibration file with a `podRecord` block is not usable by the tracker until a live `podCalibration` record of that pod exists: the file's
angles are then what `podcalibd` still has to check. A file without the block waits the same way (test_calsnap_unchecked.py); the tests here
run with calsnap.ALLOW_UNCHECKED (conftest.py), the replay case, where it is used as it is. All values made up."""
import numpy as np
import pytest

from openpilot.starpilot.sidepod import calibration, podtrackd
from openpilot.starpilot.sidepod.tests import handover_rig as HR
from openpilot.starpilot.sidepod.tests import test_podtrackd_util as U
from openpilot.starpilot.sidepod.tests.test_podcal_record import odd_document

SERIALS = {"left": "LSER", "right": "RSER"}


def document(side, block):
  """the example pod of `side`; `block`: None (no podRecord), "used" (one that passes) or "refused" (one that does not)"""
  if block is None:
    return U.example_document(SERIALS[side], side)
  doc = odd_document(SERIALS[side], side)
  if block == "refused":
    doc["podRecord"]["calFieldDeg"] = 12.5
  plain = U.example_document(SERIALS[side], side)
  for entry, example in zip(doc["cameras"], plain["cameras"], strict=True):     # the example lenses, which cover the zone
    for key in ("width", "height", "lens"):
      entry[key] = example[key]
  return doc


def calibrations(left, right):
  got = {SERIALS[s]: calibration.parse(document(s, b)) for s, b in (("left", left), ("right", right))}
  for serial, block in (("LSER", left), ("RSER", right)):
    cal = got[serial]
    assert (cal.pod_record is not None) == (block == "used") and bool(cal.pod_record_error) == (block == "refused"), cal.pod_record_error
  return got


def record(cals, side, status="calibrated", trusted=15.0):
  cal = cals[SERIALS[side]]
  return {"serial": SERIALS[side], "status": status, "side": side, "confirmed": True, "mount_events": 0, "position": cal.cameras[0].position,
          "cams": {c: (m.rotation(), trusted) for c, m in cal.cameras.items()}}


def drive(left, right, live=None, core=None, mode="old", secs=3.0, live_from=0.0, live_until=60.0):
  """the daemon over `secs` of frames; `live(cals)` -> the pod records sent at 4 Hz from `live_from` to `live_until` s (None: no podCalibration at all).
  -> (daemon, the last message, every zone state seen per side)"""
  cals = calibrations(left, right)
  factory = U.fake_factory() if core is None else (lambda cfg, cal, w=None: podtrackd.make_core(cfg, cal, core))
  d = U.new_daemon(core_factory=factory)
  d.load_calibration = lambda name, serial: cals[serial]
  d.set_preferences(d.prefs)
  if mode != "old":
    d.set_tracker_mode(mode, threaded=False, isolate=False)
  U.prime_bias(d)
  seen, last, sent = {"left": set(), "right": set()}, [None], [None]

  def tick(t):
    if live is not None and U.T0 + int(live_from * 1e9) <= t < U.T0 + int(live_until * 1e9) and (sent[0] is None or t - sent[0] >= 250 * U.MS):
      d.on_pod_calibration(HR.cal_message(live(cals)), t)
      sent[0] = t
    if t % (50 * U.MS) == 0:
      last[0] = d.build(t)
      for side in seen:
        seen[side].add(U.zone(last[0], side)[0])

  U.feed_stream(d, U.T0, U.T0 + int(secs * 1e9), on_tick=tick)
  return d, last[0], seen


def left_cameras(d):
  return {name: spec for name, spec in d.snap.cams.items() if name[0] == "l"}


@pytest.mark.parametrize("block", ["used", "refused"])
def test_a_record_file_is_not_used_before_a_live_message(block):
  d, msg, seen = drive(block, block)
  assert seen == {"left": {"unknown"}, "right": {"unknown"}}
  assert U.zone(msg, "left") == U.zone(msg, "right") == ("unknown", "uncalibrated")
  assert all(not spec.usable for spec in d.snap.cams.values()) and d.applied == {} and d.counters.refused_uncalibrated > 0
  for zone in (msg.podTracks.left, msg.podTracks.right):
    assert not zone.rangeCoversZone and not zone.calibrationMeasured


def test_a_file_without_a_record_is_used_as_before_beside_one_that_waits():
  d, msg, seen = drive("used", None)
  assert seen["left"] == {"unknown"} and "free" in seen["right"] and U.zone(msg, "right") == ("free", "none")
  right = {name: spec for name, spec in d.snap.cams.items() if name[0] == "r"}
  assert right and all(spec.usable and spec.trusted is None for spec in right.values()) and set(d.applied) == set(right)


def test_today_a_file_without_a_record_is_free_with_no_live_message_at_all():
  """NOT covered by the gate (see calsnap.py): pinned so that a change to it is made on purpose"""
  d, msg, _ = drive(None, None)
  assert U.zone(msg, "left") == U.zone(msg, "right") == ("free", "none")
  assert d.pcal == {} and all(spec.usable and spec.trusted is None for spec in d.snap.cams.values())


def test_it_stays_unused_until_the_first_live_record_and_while_that_one_says_calibrating():
  d, msg, seen = drive("used", "used", live=lambda cals: [record(cals, s, "calibrating") for s in SERIALS], live_from=1.5)
  assert seen == {"left": {"unknown"}, "right": {"unknown"}} and d.applied == {}
  assert U.zone(msg, "left") == ("unknown", "uncalibrated")


@pytest.mark.parametrize("trusted,state", [(15.0, ("free", "none")), (1.0, ("unknown", "uncalibrated"))])
def test_a_live_calibrated_record_brings_the_stated_range(trusted, state):
  before, _, seen = drive("used", "used")
  assert seen["left"] == {"unknown"}
  d, msg, _ = drive("used", "used", live=lambda cals: [record(cals, s, trusted=trusted) for s in SERIALS])
  assert all(spec.usable and spec.trusted == trusted for spec in left_cameras(d).values()) and set(d.applied) == set(d.snap.cams)
  assert U.zone(msg, "left") == state


def test_a_live_record_of_one_pod_says_nothing_about_the_other():
  d, msg, seen = drive("used", "used", live=lambda cals: [record(cals, "left")])
  assert U.zone(msg, "left") == ("free", "none") and seen["right"] == {"unknown"}
  assert set(d.applied) == set(left_cameras(d))


def test_when_the_live_records_stop_the_side_reads_unknown_again():
  """the daemon's existing limit on a silent podcalibd, pinned here because the gate is only about the time before its first word"""
  d, msg, seen = drive("used", "used", live=lambda cals: [record(cals, "left")], live_until=2.0, secs=5.0)
  assert "free" in seen["left"] and U.zone(msg, "left") == ("unknown", "stale") and seen["right"] == {"unknown"}


def test_a_live_record_that_cannot_be_read_is_no_record():
  def broken(cals):
    return [{**record(cals, s), "position": (99.0, 99.0, 99.0)} for s in SERIALS]
  d, _, seen = drive("used", "used", live=broken)
  assert seen == {"left": {"unknown"}, "right": {"unknown"}} and d.applied == {} and d.counters.calib_rejected > 0


@pytest.mark.parametrize("core", ["python", "native"])
def test_neither_core_is_given_a_camera_that_waits(core):
  """the native core reads no calibration file: it gets the cameras the daemon hands it, and those that wait are not among them"""
  d, msg, seen = drive("used", None, core=core)
  assert seen["left"] == {"unknown"} and set(d.applied) == {name for name in d.snap.cams if name[0] == "r"} and d.core is not None
  d, msg, _ = drive("used", None, core=core, live=lambda cals: [record(cals, "left")])
  assert len(d.applied) == 4


@pytest.mark.parametrize("mode", ["shadow", "new"])
def test_the_tracker_switch_gets_no_camera_that_waits(monkeypatch, mode):
  given = set()
  real = podtrackd.PodTrackDaemon._world_inputs

  def spy(self, used, snap):
    frames, specs = real(self, used, snap)
    given.update(("spec", side) for side, _ in specs)
    given.update(("frame", frame[0]) for frame in frames)
    return frames, specs
  monkeypatch.setattr(podtrackd.PodTrackDaemon, "_world_inputs", spy)
  _, _, seen = drive("used", None, mode=mode)
  assert seen["left"] == {"unknown"} and given == {("spec", "right"), ("frame", "right")}
