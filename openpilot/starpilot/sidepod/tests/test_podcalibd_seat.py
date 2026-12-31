"""The outline fields of `podCalibration` (always off / 0 / 0 so far) and the seat of each pod (`podcal/seat.py`): when a seat ends, when a
new one begins, and what happens when its file cannot be read or written.  All values made up."""
# ruff: noqa: C408
import dataclasses
import json
import math
import os
import stat
from types import SimpleNamespace as NS

import pytest

from openpilot.cereal import log, messaging
from openpilot.starpilot.sidepod import podcalibd
from openpilot.starpilot.sidepod.podcal import mount
from openpilot.starpilot.sidepod.podcal import msg as pm
from openpilot.starpilot.sidepod.podcal import seat as seat_mod
from openpilot.starpilot.sidepod.podcal.facade import PodCalibrator
from openpilot.starpilot.sidepod.tests import podcalibd_util as u
from openpilot.starpilot.sidepod.tests.test_podcal_wiring import run_main
from openpilot.starpilot.sidepod.tests.test_podcalibd_message import populated

OUTLINE = ("outlineState", "outlineProgress", "outlineId")


def cal_stub(crc=11, basis=0):
  return NS(factory_crc=crc, basis=basis, moved_log=[], disturbed=False, window_clip=0, flip=0, redo=lambda gen: None, export=lambda: None)


def pod_of(d, serial="P0", **kw):
  p = d.pods.get(serial)
  if p is None:
    p = d.pods[serial] = podcalibd._Pod(serial, len(d.pods), cal_stub(**kw))
  return p


def out_of(serial="P0", side="left", confirmed=True, status=pm.Status.calibrated, reasons=()):
  good = populated().pods[0]
  cams = [dataclasses.replace(c, mountBand=0, outlineState=pm.OutlineState.off, outlineProgress=0, outlineId=0) for c in good.cameras]
  return dataclasses.replace(good, serial=serial, side=side, sideConfirmed=confirmed, status=status, reasons=list(reasons), cameras=cams,
                             progress=100 if status == pm.Status.calibrated else 50,
                             laneMount=pm.LaneMount.inRange if status == pm.Status.calibrated else pm.LaneMount.notJudged)


def daemon(tmp_path, car="CAR A", params=None, **kw):
  d = u.new_daemon(params=params, seat_path=str(tmp_path / "seat.json"), **kw)
  if car is not None:
    d.car_key, d.fingerprint = (car, 2.7), car
  return d


def step(d, serial="P0", **kw):
  p = pod_of(d, serial)
  d._note_events(p)
  d._seat_step(p, out_of(serial, **kw))
  return d.seats.usable(serial)


def on_disk(tmp_path):
  return {s.serial: s for s in seat_mod.loads((tmp_path / "seat.json").read_bytes())}


# ---------------------------------------------------------------------------------------------------------------- the message
def test_the_published_fields_are_off_and_the_rest_is_as_without_a_seat_file(tmp_path):
  def run(**kw):
    d = u.new_daemon(**kw)
    f = u.Feeder(d, ("P0", "P1"))
    f.run(3.0)
    return d.build(f.t).podCalibration.to_dict()

  with_file, without = run(seat_path=str(tmp_path / "seat.json")), run()
  for doc in (with_file, without):
    for c in [c for p in doc["pods"] for c in p["cameras"]]:
      assert [c.pop(k) for k in OUTLINE] == ["off", 0, 0]
  assert repr(with_file) == repr(without)                                     # repr: the message holds NaNs


def test_the_outline_fields_round_trip_and_an_old_message_reads_as_off():
  cal = populated()
  cams = [dataclasses.replace(c, outlineState=pm.OutlineState(2 + c.role), outlineProgress=40 + c.role, outlineId=0xFFFFFFF0 + c.role)
          for c in cal.pods[0].cameras]
  cal.pods[0] = dataclasses.replace(cal.pods[0], cameras=cams)
  m = messaging.new_message("podCalibration")
  podcalibd.fill_message(m.podCalibration, cal)
  with log.Event.from_bytes(m.to_bytes()) as ev:
    back = podcalibd.read_message(ev.podCalibration)
  got = [(c.outlineState, c.outlineProgress, c.outlineId) for c in back.pods[0].cameras]
  assert got == [(pm.OutlineState.learned, 40, 0xFFFFFFF0), (pm.OutlineState.rejected, 41, 0xFFFFFFF1)]
  old = messaging.new_message("podCalibration")
  old.podCalibration.init("pods", 1)[0].init("cameras", 1)
  assert podcalibd._read_outline(old.podCalibration.pods[0].cameras[0]) == (pm.OutlineState.off, 0, 0)


def test_the_schema_enum_and_the_python_enum_are_the_five_frozen_values():
  from openpilot.cereal import custom
  want = {"off": 0, "learning": 1, "learned": 2, "rejected": 3, "gaveUp": 4}
  assert dict(custom.PodCalibration.OutlineState.schema.enumerants) == want == {e.name: int(e) for e in pm.OutlineState}


def test_a_state_this_code_does_not_know_reads_as_off_with_nothing_to_use():
  """a newer writer: only `.raw` of such a value can be read, `str` and `to_dict` raise"""
  cal = populated()
  m = messaging.new_message("podCalibration")
  podcalibd.fill_message(m.podCalibration, cal)
  c = m.podCalibration.pods[0].cameras[0]
  c.outlineState, c.outlineProgress, c.outlineId = 9, 100, 7
  with log.Event.from_bytes(m.to_bytes()) as ev:
    back = podcalibd.read_message(ev.podCalibration)
  got = back.pods[0].cameras[0]
  assert (got.outlineState, got.outlineProgress, got.outlineId) == (pm.OutlineState.off, 0, 0)
  assert back.pods[0].cameras[1].outlineState == pm.OutlineState.learned


@pytest.mark.parametrize("why,edit,state", [
  ("", dict(outlineState=pm.OutlineState.learned, outlineProgress=100, outlineId=5), pm.Status.calibrated),
  ("", dict(outlineState=pm.OutlineState.learning, outlineProgress=99), pm.Status.calibrating),
  ("outline", dict(outlineState=pm.OutlineState.learning, outlineProgress=100), pm.Status.calibrated),
  ("outline", dict(outlineState=pm.OutlineState.learning, outlineId=5), pm.Status.calibrated),
  ("outline", dict(outlineState=pm.OutlineState.learned, outlineId=5), pm.Status.calibrating),
  ("outline", dict(outlineState=2), pm.Status.calibrated),
  ("outline", dict(outlineProgress=101), pm.Status.calibrated),
  ("outline", dict(outlineState=pm.OutlineState.learned, outlineId=2 ** 32), pm.Status.calibrated),
])
def test_validate_pod_refuses_an_outline_nobody_may_use(why, edit, state):
  good = out_of(status=state)
  good = dataclasses.replace(good, cameras=[dataclasses.replace(good.cameras[0], **edit), good.cameras[1]])
  assert podcalibd.validate_pod(good) == why
  if edit.get("outlineId") == 5 and why == "":
    assert podcalibd.validate_pod(dataclasses.replace(good, sideConfirmed=False)) == "outline"


# ---------------------------------------------------------------------------------------------------------------- when a seat begins and ends
def test_a_seat_begins_only_calibrated_confirmed_settled_and_with_a_known_car(tmp_path):
  d = daemon(tmp_path, car=None)
  assert step(d) is None                                                  # no car parameters yet
  d.car_key, d.fingerprint = ("CAR A", 2.7), "CAR A"
  assert step(d, status=pm.Status.calibrating) is None and step(d, confirmed=False) is None
  d.flips["P0"] = [0, 1, False]                                           # the pod says another camera order than the one in use
  assert step(d) is None and not (tmp_path / "seat.json").exists()
  d.flips["P0"] = [1, 1, True]
  s = step(d)
  assert s.seat and (s.side, s.factory_crc, s.basis, s.car, s.redo) == ("left", 11, 0, "CAR A", 0) and on_disk(tmp_path)["P0"] == s
  assert stat.S_IMODE(os.stat(tmp_path / "seat.json").st_mode) == 0o600
  assert step(d, status=pm.Status.recalibrating, confirmed=False).seat == s.seat


def test_a_seat_is_kept_over_a_restart(tmp_path):
  s = step(daemon(tmp_path))
  d = daemon(tmp_path)
  assert step(d, status=pm.Status.calibrating, confirmed=False) == s and step(d) == s


@pytest.mark.parametrize("field,value", [("factory_crc", 12), ("basis", 5)])
def test_another_factory_record_or_basis_holds_the_seat_back_and_a_new_one_needs_calibration(tmp_path, field, value):
  d = daemon(tmp_path)
  s = step(d)
  p = pod_of(d)
  setattr(p.cal, field, value)
  step(d, status=pm.Status.calibrating, confirmed=False)
  assert d._seat_of(p, out_of(), "CAR A") == field.split("_")[0] and d.seats.usable("P0").seat == s.seat         # not usable, not rewritten
  setattr(p.cal, field, 11 if field == "factory_crc" else 0)
  assert d._seat_of(p, out_of(), "CAR A") == ""                                                                  # a moment's difference costs nothing
  setattr(p.cal, field, value)
  assert step(d).seat != s.seat


def test_the_other_side_ends_the_seat_and_swapping_back_does_not_revive_it(tmp_path):
  d = daemon(tmp_path)
  s = step(d)
  assert step(d, side="right", status=pm.Status.calibrating) is None and on_disk(tmp_path)["P0"].seat == 0
  assert step(d, status=pm.Status.calibrating) is None
  assert step(d).seat not in (0, s.seat)


def test_an_unconfirmed_side_ends_nothing(tmp_path):
  d = daemon(tmp_path)
  s = step(d)
  assert step(d, side="right", confirmed=False, status=pm.Status.calibrating) == s


def test_car_a_b_a_does_not_keep_the_seat(tmp_path):
  d = daemon(tmp_path)
  s = step(d)
  d.fingerprint = "CAR B"
  assert step(d, status=pm.Status.calibrating, confirmed=False) is None
  d.fingerprint = "CAR A"
  assert step(d, status=pm.Status.calibrating, confirmed=False) is None and step(d).seat != s.seat


def test_events_are_counted_on_the_calibrator_object(tmp_path):
  d = daemon(tmp_path)
  p = pod_of(d)
  s = step(d)
  p.cal.moved_log += [(1.0, "M2"), (2.0, "M3")]
  d._note_events(p)
  assert d.seats.usable("P0") is None and on_disk(tmp_path)["P0"].seat == 0
  s2 = step(d)
  assert s2.seat not in (0, s.seat)
  # a handler fault: the published count reads 2, 0, ..., 2 with the same object; nothing new happened
  p.fault_until_ns = u.T0 + 10 ** 10
  d.step_pods(u.T0 + 10 ** 9)
  p.fault_until_ns = 0
  d._note_events(p)
  assert d.seats.usable("P0") == s2
  # a new object starts at 0: an event before its first step counts
  p.cal = cal_stub()
  p.cal.moved_log.append((3.0, "M1tilt"))
  d._note_events(p)
  assert d.seats.usable("P0") is None


def test_an_event_of_a_calibrator_about_to_be_replaced_is_not_lost(tmp_path):
  d = daemon(tmp_path)
  s = step(d)
  p = pod_of(d)
  p.cal.moved_log.append((1.0, "M2"))
  d._rebuild_for_assumptions(p, ("design", 0), u.T0)
  assert d.seats.usable("P0") is None and s.seat and on_disk(tmp_path)["P0"].seat == 0


def test_an_event_in_the_published_daemon_path_ends_the_seat(tmp_path):
  d = daemon(tmp_path, car=None)
  u.Feeder(d, ("P0",)).run(1.0)
  d.seats.put(seat_mod.Seat("P0", 77, "left", 0, 0, "", 0))
  d.seats.save()
  d.pods["P0"].cal._moved(1.0, "M2tilt")
  d.step_pods(u.T0 + 2 * 10 ** 9)
  assert on_disk(tmp_path)["P0"].seat == 0


# ---------------------------------------------------------------------------------------------------------------- redo
def redo_params(text):
  return u.FakeParams(SidePodCalibrationReset=text.encode())


def test_a_redo_of_one_pod_keeps_the_others_seat_also_when_the_pod_is_not_here(tmp_path):
  d = daemon(tmp_path)
  a, b = step(d, "P0"), step(d, "P1")
  del d.pods["P0"]
  d.params.values["SidePodCalibrationReset"] = b"g1:P0"
  d.poll_slow(u.T0)
  disk = on_disk(tmp_path)
  assert disk["P0"].seat == 0 and disk["P0"].redo == seat_mod.redo_crc("g1") and disk["P1"] == b and a.seat
  s = step(d, "P0")
  assert s.seat not in (0, a.seat) and s.redo == seat_mod.redo_crc("g1")


def test_a_redo_of_all_ends_every_entry(tmp_path):
  d = daemon(tmp_path)
  step(d, "P0"), step(d, "P1")
  d = daemon(tmp_path, params=redo_params("g2:all"))                       # restart: no pod connected, the redo is read in the constructor
  assert {(s.seat, s.redo) for s in on_disk(tmp_path).values()} == {(0, seat_mod.redo_crc("g2"))}


def test_the_seat_file_is_read_before_the_first_redo_poll_and_written_before_the_redo_file(tmp_path, monkeypatch):
  step(daemon(tmp_path))
  redo_file = tmp_path / "redo.txt"
  real = os.replace

  def refuse_seats(a, b):
    if str(b).endswith("seat.json"):
      raise OSError(28, "disk full")
    real(a, b)

  monkeypatch.setattr(os, "replace", refuse_seats)
  d = daemon(tmp_path, params=redo_params("g3:P0"), redo_state_path=str(redo_file))
  assert not redo_file.exists() and on_disk(tmp_path)["P0"].seat and d.seats.usable("P0") is None and d.stats["seatUnwritable"] == 1
  d.poll_slow(u.T0 + 10 ** 9)
  d.poll_slow(u.T0 + 2 * 10 ** 9)
  assert d.stats["seatUnwritable"] == 1 and d.stats["redo"] == 1             # counted when it changes, applied once
  monkeypatch.setattr(os, "replace", real)
  d.poll_slow(u.T0 + 3 * 10 ** 9)
  assert on_disk(tmp_path)["P0"].seat == 0 and redo_file.read_text() == "g3"


def test_a_crash_before_the_seat_is_written_applies_the_redo_again(tmp_path, monkeypatch):
  step(daemon(tmp_path))
  redo_file = tmp_path / "redo.txt"
  monkeypatch.setattr(seat_mod.SeatFile, "save", lambda self: False)
  daemon(tmp_path, params=redo_params("g4:P0"), redo_state_path=str(redo_file))
  monkeypatch.undo()
  d = daemon(tmp_path, params=redo_params("g4:P0"), redo_state_path=str(redo_file))
  assert d.stats["redo"] == 1 and on_disk(tmp_path)["P0"].seat == 0 and redo_file.read_text() == "g4"


# ---------------------------------------------------------------------------------------------------------------- the file
@pytest.mark.parametrize("content", [None, b"", b"{", b"[]", b'{"version":1,"pods":[],"crc":1}', b"x" * 20000])
def test_a_missing_or_damaged_file_gives_new_seats(tmp_path, content):
  if content is not None:
    (tmp_path / "seat.json").write_bytes(content)
  d = daemon(tmp_path)
  assert d.seats.loaded and d.stats.get("seatDamaged", 0) == (content is not None) and step(d).seat and on_disk(tmp_path)["P0"].seat


def test_a_file_that_holds_a_bad_entry_is_refused_whole():
  good = seat_mod.Seat("P0", 5, "left", 1, 2, "CAR", 3)
  assert seat_mod.loads(seat_mod.dumps([good])) == [good]
  for bad in (dataclasses.replace(good, serial="a b"), dataclasses.replace(good, side="up"), dataclasses.replace(good, seat=2 ** 32),
              dataclasses.replace(good, car="x" * 200), dataclasses.replace(good, basis=-1), dataclasses.replace(good, redo=True)):
    assert seat_mod.loads(seat_mod.dumps([good, dataclasses.replace(bad, serial=bad.serial if bad.serial == "a b" else "P1")])) is None
  assert seat_mod.loads(seat_mod.dumps([good, good])) is None
  doc = json.loads(seat_mod.dumps([good]))
  assert seat_mod.loads(json.dumps({**doc, "crc": doc["crc"] + 1}).encode()) is None


@pytest.mark.parametrize("how", ["folder", "denied"])
def test_an_unreadable_file_is_not_a_missing_one(tmp_path, monkeypatch, how):
  s = step(daemon(tmp_path))
  path = tmp_path / "seat.json"
  before = path.read_bytes()
  real = os.stat
  if how == "folder":
    os.rename(path, tmp_path / "aside")
    path.mkdir()
  else:
    def denied(p, *a, **kw):
      if str(p) == str(path):
        raise PermissionError(13, "denied")
      return real(p, *a, **kw)
    monkeypatch.setattr(os, "stat", denied)
  d = daemon(tmp_path)
  assert step(d) is None and not d.seats.loaded and d.stats["seatUnreadable"] == 1
  assert d._seat_of(pod_of(d), out_of(), "CAR A") == "seatUnreadable"
  step(d, "P1")
  d.params.values["SidePodCalibrationReset"] = b"g5:P1"
  d.poll_slow(u.T0)                                                          # an end that comes now is remembered
  if how == "folder":
    path.rmdir()
    os.rename(tmp_path / "aside", path)
  else:
    assert path.read_bytes() == before
    monkeypatch.setattr(os, "stat", real)
  d.poll_slow(u.T0 + 10 ** 9)
  assert d.seats.usable("P0") == s and on_disk(tmp_path)["P1"].redo == seat_mod.redo_crc("g5")


def test_a_redo_of_all_while_the_file_is_unreadable_is_applied_to_its_entries_later(tmp_path):
  step(daemon(tmp_path))
  path = tmp_path / "seat.json"
  os.rename(path, tmp_path / "aside")
  path.mkdir()
  d = daemon(tmp_path, params=redo_params("g6:all"), redo_state_path=str(tmp_path / "redo.txt"))
  assert not (tmp_path / "redo.txt").exists()
  path.rmdir()
  os.rename(tmp_path / "aside", path)
  d.poll_slow(u.T0 + 10 ** 9)
  assert on_disk(tmp_path)["P0"].seat == 0 and (tmp_path / "redo.txt").read_text() == "g6"


@pytest.mark.parametrize("broken", ["open", "write", "fsync", "replace"])
def test_a_seat_that_is_not_on_disk_is_not_used(tmp_path, monkeypatch, broken):
  old = step(daemon(tmp_path))
  d = daemon(tmp_path)
  p = pod_of(d)
  p.cal.moved_log.append((1.0, "M2"))
  real = getattr(os, broken)

  def fail(*a, **kw):
    if broken != "open" or str(a[0]).endswith(".tmp"):
      raise OSError(5, "no")
    return real(*a, **kw)

  monkeypatch.setattr(os, broken, fail)
  assert step(d) is None and step(d) is None
  monkeypatch.setattr(os, broken, real)
  assert on_disk(tmp_path)["P0"] == old                                      # the old file is whole
  d.poll_slow(u.T0 + 10 ** 9)                                                 # the first wait
  assert d.seats.usable("P0").seat not in (0, old.seat) and d.stats["seatUnwritable"] == 1


def test_a_ninth_pod_drops_the_one_used_longest_ago(tmp_path):
  d = daemon(tmp_path)
  for i in range(8):
    step(d, f"P{i}")
  d2 = daemon(tmp_path)
  step(d2, "P0")                                                             # used in this run: no longer the oldest
  step(d2, "P8")
  assert sorted(on_disk(tmp_path)) == ["P0"] + [f"P{i}" for i in range(2, 9)]
  assert (tmp_path / "seat.json").stat().st_size <= seat_mod.MAX_BYTES


def test_the_largest_file_fits_the_size_limit():
  full = [seat_mod.Seat(f"{i}" * 64, 2 ** 32 - 1, "right", 2 ** 32 - 1, 2 ** 32 - 1, "c" * seat_mod.MAX_CAR, 2 ** 32 - 1) for i in range(seat_mod.MAX_PODS)]
  assert seat_mod.loads(seat_mod.dumps(full)) == full


def test_main_gives_the_daemon_its_seat_file_under_the_pod_root(monkeypatch, tmp_path):
  d, _ = run_main(monkeypatch, tmp_path)
  assert d.seats.path == str(tmp_path / "podcalibd_seat.json")


# ---------------------------------------------------------------------------------------------------------------- flags and counters
def test_disturbed_is_any_open_knock_or_a_tilt_above_half_a_degree():
  quiet = PodCalibrator("P0")
  assert quiet.disturbed is False
  for name, value in (("s1_open", True), ("w1_open", True), ("w1_phi", 0.01), ("w2_phi", 0.02), ("w3_s", 30.0)):
    c = PodCalibrator("P0")
    setattr(c, name, value)
    assert c.disturbed is True, name
  for name, value, want in (("s1_phi", 0.01, True), ("pending_tilt", math.radians(0.49), False), ("pending_tilt", math.radians(0.51), True)):
    c = PodCalibrator("P0")
    setattr(c.fusion, name, value)
    assert c.disturbed is want, (name, value)


def reasons_of(d):
  return {k: v for k, v in d.stats.items() if k.startswith("outline:")}


def test_the_reason_there_is_no_outline_is_counted_once_per_change(tmp_path):
  d = daemon(tmp_path)
  p = pod_of(d)

  def check(n=3, **kw):
    for _ in range(n):
      d._seat_step(p, out_of(**kw))
      d._outline_check(p, out_of(**kw))

  check(status=pm.Status.calibrating)
  check(confirmed=False)
  p.cal.disturbed = True
  check()
  p.cal.disturbed = None                                                      # not known is refused too
  check()
  p.cal.disturbed = False
  check(reasons=[pm.Reason.sourcesDisagree])
  check(reasons=[pm.Reason.heightSuspect])
  check()
  p.cal.factory_crc = 99
  check(confirmed=True, status=pm.Status.calibrated, n=1)                      # a new seat at once: calibrated under the new record
  assert reasons_of(d) == {"outline:notCalibrated": 2, "outline:sideNotConfirmed": 2, "outline:disturbed": 2, "outline:sourcesDisagree": 2,
                           "outline:heightSuspect": 2, "outline:noOutline": 2}


def test_a_reduced_band_is_allowed_and_an_invalid_one_is_that_cameras_reason_only(tmp_path):
  d = daemon(tmp_path)
  p = pod_of(d)
  d._seat_step(p, out_of())
  o = out_of()

  def bands(one, **kw):
    for _ in range(3):
      d._outline_check(p, dataclasses.replace(o, cameras=[o.cameras[0], dataclasses.replace(o.cameras[1], mountBand=one)], **kw))
    return d.outline_why[("P0", 0)], d.outline_why[("P0", 1)]

  assert bands(pm.MOUNT_REDUCED) == ("noOutline", "noOutline") and d.stats["outline:bandReduced"] == 1
  assert bands(pm.MOUNT_INVALID) == ("noOutline", "bandInvalid")
  assert bands(pm.MOUNT_INVALID, status=pm.Status.invalid) == ("notCalibrated", "bandInvalid")
  assert bands(pm.MOUNT_REDUCED, reasons=[pm.Reason.sourcesDisagree]) == ("sourcesDisagree", "sourcesDisagree")
  assert d.stats["outline:bandReduced"] == 2


def test_a_fault_in_the_check_changes_nothing_published(tmp_path, monkeypatch):
  def run(**kw):
    d = u.new_daemon(seat_path=str(tmp_path / "seat.json"), **kw)
    f = u.Feeder(d, ("P0",))
    f.run(2.0)
    return d, d.build(f.t).podCalibration.to_dict()

  _, good = run()
  monkeypatch.setattr(podcalibd.PodCalibDaemon, "_outline_check", lambda self, p, out: 1 / 0)
  d, doc = run()
  assert repr(doc) == repr(good) and d.stats["outline:checkError"] == 2


# ---------------------------------------------------------------------------------------------------------------- the loop is not held up
def test_a_failing_file_is_tried_less_and_less_often_and_from_the_start_again_after_a_success(tmp_path, monkeypatch):
  d = daemon(tmp_path)
  real_replace, real_fsync, broken, tries, syncs = os.replace, os.fsync, [True], [], []
  now = [0.0]

  def replace(a, b):
    if str(b).endswith("seat.json"):
      tries.append(now[0])
      if broken[0]:
        raise OSError(28, "disk full")
    real_replace(a, b)

  monkeypatch.setattr(os, "replace", replace)
  monkeypatch.setattr(os, "fsync", lambda fd: syncs.append(now[0]) or real_fsync(fd))

  def run(start, seconds):
    for k in range(4 * start, 4 * (start + seconds)):                 # the loop: a step at 4 Hz, the slow poll at 1 Hz
      now[0] = k / 4
      t = u.T0 + k * 250_000_000
      if k % 4 == 0:
        d.poll_slow(t)
      d.loop_ns = t
      step(d)

  run(0, 200)
  assert tries == [0, 1, 3, 7, 15, 31, 63, 123, 183] and syncs == tries
  broken[0] = False
  run(200, 100)
  assert tries[9:] == [243] and d.seats.usable("P0") is not None
  broken[0] = True
  del tries[:]
  pod_of(d).cal.moved_log.append((1.0, "M2"))
  run(300, 8)
  assert tries == [300, 301, 303, 307]


def test_the_last_write_at_exit_does_not_wait(tmp_path, monkeypatch):
  d = daemon(tmp_path)
  monkeypatch.setattr(os, "replace", lambda a, b: (_ for _ in ()).throw(OSError(28, "full")))
  step(d)
  monkeypatch.undo()
  d.shutdown(u.T0)
  assert on_disk(tmp_path)["P0"].seat


def test_no_more_than_the_size_limit_is_read(tmp_path, monkeypatch):
  (tmp_path / "seat.json").write_bytes(b"x" * 100_000)
  got = []

  def spy(path, mode):
    f = open(path, mode)
    real = f.read
    f.read = lambda *n: got.append(len(out := real(*n))) or out
    return f

  monkeypatch.setattr(seat_mod, "open", spy, raising=False)
  daemon(tmp_path)
  assert got == [seat_mod.MAX_BYTES + 1]


def test_a_short_write_is_not_a_success(tmp_path, monkeypatch):
  old = step(daemon(tmp_path))
  d = daemon(tmp_path)
  real = os.write
  monkeypatch.setattr(os, "write", lambda fd, data: real(fd, data[:len(data) // 2]))
  pod_of(d).cal.moved_log.append((1.0, "M2"))
  assert step(d) is None and d.stats["seatUnwritable"] == 1 and on_disk(tmp_path)["P0"] == old


def seated_pod(tmp_path):
  """a daemon with a real calibrator for P0, and a seat for it on disk"""
  d = daemon(tmp_path, car=None)
  u.Feeder(d, ("P0",)).run(1.0)
  d.seats.put(seat_mod.Seat("P0", 77, "left", 0, 0, "", 0))
  d.seats.save()
  return d, d.pods["P0"]


def test_an_event_inside_a_step_is_noted_in_that_step(tmp_path, monkeypatch):
  d, p = seated_pod(tmp_path)
  real = p.cal.step

  def moving(t):
    p.cal._moved(t, "M2tilt")
    return real(t)

  monkeypatch.setattr(p.cal, "step", moving)
  d.step_pods(u.T0 + 2 * 10 ** 9)
  assert on_disk(tmp_path)["P0"].seat == 0


def test_an_event_is_not_lost_when_a_fault_replaces_the_calibrator(tmp_path, monkeypatch):
  d, p = seated_pod(tmp_path)

  def moving_then_failing(t):
    p.cal._moved(t, "M2tilt")
    raise RuntimeError("handler")

  old = p.cal
  monkeypatch.setattr(p.cal, "step", moving_then_failing)
  d.step_pods(u.T0 + 2 * 10 ** 9)
  d.step_pods(p.fault_until_ns)
  assert p.cal is not old and on_disk(tmp_path)["P0"].seat == 0


def test_an_event_is_not_lost_when_the_car_parameters_change(tmp_path):
  d, p = seated_pod(tmp_path)
  old = p.cal
  p.cal._moved(1.0, "M2tilt")
  d.on_car_params(u.car_params_msg("CAR B", 2.8))
  assert p.cal is not old and on_disk(tmp_path)["P0"].seat == 0


def test_a_damaged_file_is_counted_once(tmp_path):
  (tmp_path / "seat.json").write_bytes(b"{")
  d = daemon(tmp_path)
  for k in range(1, 6):
    d.poll_slow(u.T0 + k * 10 ** 9)
    step(d)
  assert d.stats["seatDamaged"] == 1


def test_a_clipped_window_is_counted_when_it_starts(tmp_path):
  d = daemon(tmp_path)
  p = pod_of(d)
  for bits in (0, 2, 2, 0, 3, 3):
    p.cal.window_clip = bits
    d._note_window_clip(p)
  assert (d.stats["detWindowClipped"], d.stats["laneWindowClipped"]) == (2, 1)


def test_the_daemon_counts_a_clip_in_its_step(tmp_path, monkeypatch):
  d, p = seated_pod(tmp_path)
  real = p.cal.step

  def clipped(t):
    out = real(t)
    p.cal.window_clip = mount.DET_CLIPPED
    return out

  monkeypatch.setattr(p.cal, "step", clipped)
  d.step_pods(u.T0 + 2 * 10 ** 9)
  d.step_pods(u.T0 + 3 * 10 ** 9)
  assert d.stats["detWindowClipped"] == 1
