"""The outline learner process (`podoutlined`), its status file, and the seam in podcalibd (`outline_publish.py`).  Made-up mountings and
scenes only (`bodylearn_scene.py`).  `test_c1_` .. `test_c8_`: one per agreed condition of the calibration-daemon side."""
# ruff: noqa: C408
import dataclasses
import json
import math
import os
import stat
from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.starpilot.sidepod import outline_publish, outline_source, outline_video, podcalibd, podoutlined, supervisor
from openpilot.starpilot.sidepod.bodylearn import record
from openpilot.starpilot.sidepod.bodylearn.cut import LineCut
from openpilot.starpilot.sidepod.bodylearn.learner import Evidence, Learner, Prior
from openpilot.starpilot.sidepod.podcal import msg as pm
from openpilot.starpilot.sidepod.podcal import outline_status as st
from openpilot.starpilot.sidepod.podcal import seat as seat_mod
from openpilot.starpilot.sidepod.tests import bodylearn_scene as S
from openpilot.starpilot.sidepod.tests import podcalibd_util as u
from openpilot.starpilot.sidepod.tests import test_bodylearn_record as rec

SERIAL, ROUTE, SEC = "SYNTH1", "00000001--aaaaaaaaaa", 1_000_000_000
BOOT = "made-up-boot"
STD = (0.5, 0.5, 0.5)


class Params(u.FakeParams):
  def __init__(self, on=True, **kw):
    super().__init__(**({"SidePodOutlineLearner": True} if on else {}), **kw)
    self.asked = []

  def get(self, key):
    self.asked.append(key)
    return super().get(key)


def write_seat(root, seat=99, side="left", serial=SERIAL, redo=0):
  f = seat_mod.SeatFile(str(root / "podcalibd_seat.json"))
  f.load()
  f.put(seat_mod.Seat(serial, seat, side, 1234, 5, "MADE_UP_CAR", redo))
  f.save()


def cap(scene, status="calibrated", side="left", confirmed=True, reasons=(), events=0, disturbances=0, band=0, std=STD, serial=SERIAL,
        rotation=None):
  m = scene.model
  c = NS(physical=m.cam, vehicleFromCamera=[float(x) for x in (m.rotation() if rotation is None else rotation).ravel()],
         rpyStd=[math.radians(x) for x in std], mountBand=band)
  return NS(podCalibration=NS(pods=[NS(serial=serial, status=status, side=side, sideConfirmed=confirmed, position=list(m.position),
                                       reasons=[NS(raw=int(r)) for r in reasons], mountEvents=events, disturbances=disturbances, cameras=[c])]))


class World:
  """a daemon fed a made-up drive: one key picture per second, the files replaced by a decoder that renders the scene"""

  def __init__(self, root, scene, params=None, others=(), **cal):
    self.root, self.scene, self.cal = root, scene, cal
    self.scenes = {sc.model.cam: sc for sc in (scene, *others)}
    self.params = params or Params()
    self.now, self.travel, self.n = 1000 * SEC, 0.0, 0
    self.pictures = {}                    # offset -> (index, distance)
    self.decodes = []
    self.d = podoutlined.OutlineDaemon(self.params, str(root), lambda serial: {c: sc.model for c, sc in self.scenes.items()}, decode=self.decode,
                                       clock_ns=lambda: self.now, boot_id=BOOT)

  def decode(self, path, offset, length, codec, cam, width, height):
    self.decodes.append((path, offset, codec, cam, width, height))
    i, travel = self.pictures[offset]
    return self.scenes[cam].picture(i, travel)

  def feed(self, v, standstill=False, **cal):
    d = self.d
    msg = cap(self.scene, **{**self.cal, **cal})
    for sc in list(self.scenes.values())[1:]:
      msg.podCalibration.pods[0].cameras += cap(sc, **{**self.cal, **cal}).podCalibration.pods[0].cameras
    d.ingest(d.on_calibration, msg, self.now)
    d.ingest(d.on_car_state, NS(carState=NS(vEgo=v, standstill=standstill)), self.now)
    files = ["", ""]
    for c in self.scenes:
      files[c] = ("pod_lf.hevc", "pod_lr.hevc")[c]
    d.ingest(d.on_link_state, NS(podLinkState=NS(pods=[NS(serial=SERIAL, slot=0, recording=NS(directory=ROUTE + "--0", files=files))])), self.now)

  def encode(self, **kw):
    self.pictures[self.n] = (self.n, self.travel)
    for cam in self.scenes:
      m = dict(pod=0, cam=cam, codec="h265", flags=3, written=True, segmentNum=0, fileOffset=self.n, length=10, width=1920,
               height=1080, midExposureNs=self.now, rxNs=self.now)
      self.d.ingest(self.d.on_encode, NS(podEncodeIdx=NS(**{**m, **kw})), self.now)

  def drive(self, seconds, v=15.0, **cal):
    for _ in range(seconds):
      self.feed(v, **cal)
      self.d.tick(self.now)
      self.encode()
      self.now += SEC
      self.travel += v
      self.n += 1

  def stop(self, passes=2000, **cal):
    for _ in range(passes):
      self.feed(0.0, True, **cal)
      decoded = self.d.tick(self.now)
      self.now += 10_000_000
      if not decoded and not any(self.d.source.queues.values()):
        break

  def camera(self):
    return self.d.cameras[(SERIAL, self.scene.role)]

  def status(self):
    return st.read(str(self.root / st.STATUS_NAME))

  def entries(self):
    return record.read(str(self.root / st.OUTLINE_NAME))[0]


@pytest.fixture
def scene():
  return S.Scene()


@pytest.fixture(scope="module")
def learned(tmp_path_factory):
  """one finished drive, shared: (scene, the bytes of the outline file, the entry)"""
  root = tmp_path_factory.mktemp("learned")
  write_seat(root)
  w = World(root, S.Scene())
  w.drive(400)
  w.stop()
  assert w.camera().learner.state == "learned"
  return w.scene, (root / st.OUTLINE_NAME).read_bytes(), w.entries()[0]


def stored(root, learned, progress=100):
  """the files as the learner leaves them after `learned`"""
  write_seat(root)
  (root / st.OUTLINE_NAME).write_bytes(learned[1])
  os.chmod(root / st.OUTLINE_NAME, 0o600)
  st.write(str(root / st.STATUS_NAME), {SERIAL: {"seat": 99, "cams": {"front": ("learned", progress)}}}, BOOT, 1000 * SEC)


# ======================================================================================== the learner process
def test_learns_only_while_standing_and_persists(tmp_path, scene):
  write_seat(tmp_path)
  w = World(tmp_path, scene)
  w.drive(400)
  assert w.decodes == [] and not (tmp_path / st.OUTLINE_NAME).exists()          # nothing is decoded while the car moves
  assert w.status()[0][SERIAL]["cams"]["front"] == ("learning", 0)
  w.stop()
  assert w.camera().learner.state == "learned" and w.decodes[0][0] == os.path.join(str(tmp_path), ROUTE + "--0", "pod_lf.hevc")
  assert w.decodes[0][2:] == ("h265", 0, 480, 270)
  entry = w.entries()[0]
  assert (entry["serial"], entry["seat"], entry["side"], entry["car"]) == (SERIAL, 99, "left", "MADE_UP_CAR")
  assert w.status()[0][SERIAL] == {"seat": 99, "cams": {"front": ("learned", 100)}}
  for name in (st.OUTLINE_NAME, st.STATUS_NAME):
    assert stat.S_IMODE(os.stat(tmp_path / name).st_mode) == 0o600
  assert w.params.puts == []


@pytest.mark.parametrize("v,standstill", [(0.0, False), (5.0, True)])
def test_no_decode_unless_the_car_stands(tmp_path, scene, v, standstill):
  write_seat(tmp_path)
  w = World(tmp_path, scene)
  w.drive(30)
  w.feed(v, standstill)
  assert not w.d.tick(w.now) and w.decodes == []


def test_a_stale_speed_is_not_standing(tmp_path, scene):
  write_seat(tmp_path)
  w = World(tmp_path, scene)
  w.drive(30)
  w.feed(0.0, True)
  assert not w.d.may_deliver(w.now + SEC) and w.d.may_deliver(w.now)


@pytest.mark.parametrize("pitch,yaw,roll", [(48.0, 65.0, 20.0), (12.0, 25.0, -20.0)])
def test_off_nominal_mountings_at_the_error_gates_learn_the_right_line(tmp_path, pitch, yaw, roll):
  """pitch 30+-18, yaw 45+-20, lean 20, with a stated error at the gates"""
  scene = S.Scene.__new__(S.Scene)
  plain = S.model
  S.model = lambda role="front", side="left", yaw=yaw, pitch=pitch, roll=roll, height=0.9, lateral=0.95, cam=None, lines=1080: \
      plain(role, side, yaw, pitch, roll, height, lateral, cam, lines)
  try:
    scene.__init__()
  finally:
    S.model = plain
  write_seat(tmp_path)
  w = World(tmp_path, scene, std=(2.2, 2.2, 1.9))
  w.drive(400)
  w.stop()
  assert w.camera().learner.state == "learned" and not w.d.stats.get("fault")
  cols = np.array(w.entries()[0]["cams"][0]["columns"])
  road = Prior(scene.model, "left").road_rows(cols)
  assert np.percentile(np.abs(cols - scene.true_columns())[road], 90) * 4 <= 24


REFUSALS = [dict(status="calibrating"), dict(status="invalid"), dict(confirmed=False), dict(side="unknown"), dict(band=2),
            dict(reasons=(pm.Reason.sourcesDisagree,)), dict(reasons=(pm.Reason.heightSuspect,)), dict(std=(2.3, 0.5, 0.5)),
            dict(std=(0.5, 2.3, 0.5)), dict(std=(0.5, 0.5, 2.1)), dict(std=(float("nan"), 0.5, 0.5))]


@pytest.mark.parametrize("cal", REFUSALS)
def test_every_refusal_of_the_calibration_fails_closed(tmp_path, scene, cal):
  write_seat(tmp_path)
  w = World(tmp_path, scene, **cal)
  w.drive(20)
  assert not any(len(q) > 1 for q in w.d.source.queues.values()) and w.d.condition(SERIAL, scene.model.cam, w.now - SEC) is None
  w.stop(20)
  assert not any(w.d.source.queues.values()) and w.decodes == [] and not (tmp_path / st.OUTLINE_NAME).exists()


@pytest.mark.parametrize("seat", [None, dict(seat=0), dict(side="right"), dict(serial="OTHER")])
def test_without_a_usable_seat_nothing_is_noted(tmp_path, scene, seat):
  if seat is not None:
    write_seat(tmp_path, **seat)
  w = World(tmp_path, scene)
  w.drive(20)
  assert not any(w.d.source.queues.values()) and not (tmp_path / st.STATUS_NAME).exists()


def test_a_redo_not_yet_applied_refuses(tmp_path, scene):
  write_seat(tmp_path)
  w = World(tmp_path, scene, params=Params(SidePodCalibrationReset="g2:all"))
  w.drive(10)
  assert not any(w.d.source.queues.values())
  write_seat(tmp_path, redo=seat_mod.redo_crc("g2"))
  w.drive(10)
  assert any(w.d.source.queues.values())


@pytest.mark.parametrize("kw", [dict(written=False), dict(flags=1), dict(flags=2), dict(segmentNum=-1), dict(codec="unknown"), dict(cam=3),
                                dict(pod=4), dict(height=960)])
def test_only_a_written_key_picture_of_the_right_shape_is_noted(tmp_path, scene, kw):
  write_seat(tmp_path)
  w = World(tmp_path, scene)
  w.drive(3)
  before = sum(map(len, w.d.source.queues.values()))
  w.feed(15.0)
  w.encode(**kw)
  assert sum(map(len, w.d.source.queues.values())) == before


def test_pictures_wait_while_something_is_wrong_and_go_after(tmp_path, scene):
  write_seat(tmp_path)
  w = World(tmp_path, scene)
  w.drive(30)
  w.stop(50, reasons=(pm.Reason.heightSuspect,))
  assert w.decodes == [] and any(w.d.source.queues.values())
  w.stop()
  assert w.decodes


def test_a_moved_pod_drops_everything(tmp_path, learned):
  stored(tmp_path, learned)
  w = World(tmp_path, learned[0])
  w.drive(3)
  assert w.entries() and w.camera().learner.state == "learned"
  w.feed(15.0, events=1)
  assert w.entries() == [] and not w.d.cameras and SERIAL not in w.d.status and not w.d.source.queues


def test_an_invalid_mount_band_keeps_the_stored_outline(tmp_path, learned):
  stored(tmp_path, learned)
  w = World(tmp_path, learned[0])
  w.drive(3)
  w.drive(5, band=2)
  assert (tmp_path / st.OUTLINE_NAME).read_bytes() == learned[1] and w.camera().learner.state == "learned"


def test_a_new_seat_drops_the_stored_outline(tmp_path, learned):
  stored(tmp_path, learned)
  w = World(tmp_path, learned[0])
  w.drive(3)
  write_seat(tmp_path, seat=100)
  w.drive(3)
  assert w.entries() == [] and w.camera().key.seat == 100 and w.camera().learner.state == "learning"


def test_an_ended_seat_removes_the_stored_outline(tmp_path, learned):
  stored(tmp_path, learned)
  w = World(tmp_path, learned[0])
  w.drive(3)
  write_seat(tmp_path, seat=0)
  w.drive(3)
  assert w.entries() == [] and not w.d.cameras


def test_an_old_calibration_message_is_not_used(tmp_path, scene):
  write_seat(tmp_path)
  w = World(tmp_path, scene)
  w.drive(3)
  cam = scene.model.cam
  assert w.d.condition(SERIAL, cam, w.now) is not None and w.d.condition(SERIAL, cam, w.now + 3 * SEC) is None


def test_the_stored_part_of_an_unchanged_line_is_not_rewritten(tmp_path, learned):
  stored(tmp_path, learned)
  w = World(tmp_path, learned[0])
  w.drive(3)
  c = w.camera()
  c.learner.used = c.learner.latest = dataclasses.replace(c.learner.used, pictures=c.learner.used.pictures + 1)
  w.d._sync(c)
  assert (tmp_path / st.OUTLINE_NAME).read_bytes() == learned[1]


def turned(deg):
  return S.model(yaw=45.0 + deg).rotation()


@pytest.mark.parametrize("deg,std", [(1.2, STD), (1.2, (0.5, 0.5, 2.0)), (5.0, STD)])
def test_angles_off_for_a_few_seconds_never_delete_and_never_restart(tmp_path, learned, deg, std):
  stored(tmp_path, learned)
  w = World(tmp_path, learned[0])
  w.drive(3)
  first = w.camera()
  w.drive(30, rotation=turned(deg), std=std)
  w.stop(rotation=turned(deg), std=std)
  w.drive(3)
  assert w.camera() is first and first.learner.state == "learned" and "restarted" not in w.d.stats
  assert (tmp_path / st.OUTLINE_NAME).read_bytes() == learned[1]


def test_angles_far_off_for_long_start_a_new_learner_beside_the_stored_outline(tmp_path, learned):
  stored(tmp_path, learned)
  w = World(tmp_path, learned[0])
  w.drive(3)
  first = w.camera()
  w.drive(50, rotation=turned(5.0))
  assert w.camera() is first
  w.drive(20, rotation=turned(5.0))
  assert w.camera() is not first and w.camera().learner.state == "learning" and w.d.stats["restarted"] == 1
  assert (tmp_path / st.OUTLINE_NAME).read_bytes() == learned[1]               # the new one has no line: the old one stays
  w.drive(70)
  assert w.camera().learner.state == "learned" and w.camera().owned             # back again: restored


def test_within_the_stated_error_the_learner_keeps_its_evidence(tmp_path, scene):
  write_seat(tmp_path)
  w = World(tmp_path, scene)
  w.drive(3)
  first = w.camera()
  w.drive(90, rotation=turned(1.5), std=(0.5, 0.5, 2.0))
  assert w.camera() is first
  w.drive(90, rotation=turned(1.5))                                             # a small stated error: 1.5 deg is far
  assert w.camera() is not first


def test_a_picture_noted_more_than_a_degree_off_is_dropped(tmp_path, scene):
  write_seat(tmp_path)
  w = World(tmp_path, scene)
  w.drive(30, rotation=turned(1.2))
  first = w.camera()
  w.stop()
  assert w.decodes == [] and w.d.stats["stalePicture"] >= 25 and w.camera() is first


def test_a_refined_angle_within_the_error_writes_the_line_with_the_angles_it_was_seen_at(tmp_path, scene):
  write_seat(tmp_path)
  w = World(tmp_path, scene)
  w.drive(3)
  kw = dict(rotation=turned(1.2), std=(0.5, 0.5, 2.0))
  w.drive(400, **kw)
  w.stop(**kw)
  assert w.camera().learner.state == "learned"
  assert np.allclose(w.entries()[0]["cams"][0]["rotation"], turned(1.2).ravel())


def test_an_outline_stored_at_other_angles_is_written_anew_once_judged(tmp_path, learned):
  stored(tmp_path, learned)
  w = World(tmp_path, learned[0])
  w.drive(3)
  kw = dict(rotation=turned(1.2), std=(0.5, 0.5, 2.0))
  w.drive(3, **kw)
  w.stop(**kw)
  assert (tmp_path / st.OUTLINE_NAME).read_bytes() == learned[1]                # restored, not yet judged: kept as stored
  w.drive(400, **kw)
  w.stop(**kw)
  assert not w.camera().learner.restored and np.allclose(w.entries()[0]["cams"][0]["rotation"], turned(1.2).ravel())


def test_a_stored_outline_refused_at_start_is_taken_when_the_angles_return(tmp_path, learned):
  stored(tmp_path, learned)
  w = World(tmp_path, learned[0])
  w.drive(3, rotation=turned(1.5), std=(0.5, 0.5, 2.0))
  assert not w.camera().owned and w.camera().learner.state == "learning"
  w.drive(3, std=(0.5, 0.5, 2.0))
  assert w.camera().owned and w.camera().learner.state == "learned"


def test_a_line_lost_to_new_evidence_is_removed(tmp_path, learned):
  stored(tmp_path, learned)
  w = World(tmp_path, learned[0])
  w.drive(3)
  w.camera().learner.state, w.camera().learner.line = "rejected", None
  w.d._sync(w.camera())
  assert w.entries() == []


def test_restart_restores_the_learned_outline_and_keeps_it(tmp_path, learned):
  stored(tmp_path, learned)
  w = World(tmp_path, learned[0])
  w.drive(3)
  c = w.camera()
  assert c.learner.state == "learned" and list(c.learner.columns) == learned[2]["cams"][0]["columns"]
  w.drive(40)
  w.stop()                                        # little new evidence: the restored line stands
  assert w.camera().learner.state == "learned" and (tmp_path / st.OUTLINE_NAME).read_bytes() == learned[1]


def test_restore_is_refused_for_a_bad_line():
  learner = Learner(Prior(S.model(), "left"))
  with pytest.raises(ValueError):
    learner.restore([0] * 10, None)
  with pytest.raises(ValueError):
    learner.restore([999] * 270, None)


def test_a_restored_line_is_not_judged_on_short_evidence(learned):
  """three blocks on less than 1000 m: with no restore rule they would be three bad judgements and the line would go"""
  entry = learned[2]["cams"][0]
  learner = Learner(Prior(learned[0].model, "left"))
  learner.restore(entry["columns"], Evidence(**entry["evidence"]))
  drive = S.Drive(learner)
  while learner.blocks < 3:
    drive.run(learned[0], 1)
  assert learner.metres < 1000 and learner.state == "learned" and list(learner.columns) == entry["columns"]


def test_a_restored_line_is_judged_again_once_the_new_evidence_is_enough(learned):
  entry = learned[2]["cams"][0]
  stored_evidence = Evidence(**entry["evidence"])
  learner = Learner(Prior(learned[0].model, "left"))
  learner.restore(entry["columns"], stored_evidence)
  S.Drive(learner).run(learned[0], 300)
  assert not learner.restored and learner.state == "learned" and learner.used is not stored_evidence


def test_a_restored_line_is_dropped_when_new_evidence_contradicts_it(learned):
  entry = learned[2]["cams"][0]
  wrong = [min(479, c + 60) for c in entry["columns"]]
  learner = Learner(Prior(learned[0].model, "left"))
  learner.restore(wrong, Evidence(**entry["evidence"]))
  drive = S.Drive(learner)
  drive.run(learned[0], 900)
  assert learner.state != "learned" or list(learner.columns) != wrong


def test_the_picture_function_is_called_only_when_the_gate_takes_it(scene):
  learner, calls = Learner(Prior(scene.model, "left")), []
  def load():
    calls.append(1)
    return scene.picture(0, 0.0)
  learner.picture(0.0, 0.0, load)                 # standing: not taken
  assert calls == []
  for t in range(1, 4):
    learner.picture(float(t), 15.0, load)
  assert calls
  assert learner.picture(10.0, 15.0, lambda: None) is None


def test_an_unreadable_outline_file_is_never_overwritten(tmp_path, learned, monkeypatch):
  stored(tmp_path, learned)
  w = World(tmp_path, learned[0])
  w.drive(3)
  def fail(path):
    raise OSError("made up")
  monkeypatch.setattr(record, "read", fail)
  w.camera().learner.state, w.camera().learner.line = "rejected", None
  w.d._sync(w.camera())
  assert (tmp_path / st.OUTLINE_NAME).read_bytes() == learned[1] and (SERIAL, "front") in w.d.unsynced


def test_switched_off_the_process_reads_and_writes_nothing(tmp_path, scene):
  write_seat(tmp_path)
  before = sorted(os.listdir(tmp_path))
  w = World(tmp_path, scene, params=Params(on=False))
  w.drive(50)
  w.stop(20)
  assert sorted(os.listdir(tmp_path)) == before and w.decodes == [] and not w.d.source.queues and not w.d.cameras
  assert set(w.params.asked) == {"SidePodOutlineLearner"} and w.params.puts == []


def test_nothing_the_loop_meets_escapes_it(tmp_path, scene):
  write_seat(tmp_path)
  w = World(tmp_path, scene)
  for handler in (w.d.on_calibration, w.d.on_encode, w.d.on_link_state, w.d.on_car_state):
    w.d.ingest(handler, NS(), w.now)
  w.d.params = None
  assert w.d.tick(w.now + 5 * SEC) is False and w.d.stats["fault"] == 1


def test_a_knock_drops_the_noted_pictures_and_the_unfinished_block(tmp_path, scene):
  write_seat(tmp_path)
  w = World(tmp_path, scene)
  w.drive(30)
  w.stop()
  assert w.camera().learner.k > 0
  w.drive(30)
  w.feed(15.0, disturbances=1)
  learner = w.camera().learner
  assert learner.k == 0 and not learner.paused and not w.d.source.queues and learner.gate.fast_until > learner.gate.d
  assert w.camera().learner is learner


def test_a_note_taken_with_an_old_speed_is_not_kept(tmp_path, scene):
  write_seat(tmp_path)
  w = World(tmp_path, scene)
  w.drive(3)
  before = sum(map(len, w.d.source.queues.values()))
  w.d.ingest(w.d.on_calibration, cap(scene), w.now + SEC)
  w.now += SEC
  w.encode()
  assert sum(map(len, w.d.source.queues.values())) == before


def test_pictures_of_an_ended_seat_are_not_learned(tmp_path, scene):
  write_seat(tmp_path)
  w = World(tmp_path, scene)
  w.drive(30)
  write_seat(tmp_path, seat=100)
  w.stop()
  assert w.decodes == [] and w.d.stats["stalePicture"] >= 25
  assert w.camera().key.seat == 100 and w.camera().learner.k == 0 and w.d.status[SERIAL]["seat"] == 100


def test_an_ended_seat_takes_evidence_and_status(tmp_path, scene):
  write_seat(tmp_path)
  w = World(tmp_path, scene)
  w.drive(10)
  write_seat(tmp_path, seat=0)
  w.drive(3)
  assert not w.d.cameras and SERIAL not in w.d.status and w.status()[0] == {}


def other_entry(learned):
  return {**learned[2], "serial": "SYNTH2"}


def test_the_other_pod_and_the_other_camera_keep_their_entries(tmp_path, learned):
  stored(tmp_path, learned)
  entry = {**learned[2], "cams": [*learned[2]["cams"], rec.camera("rear")]}
  record.write(str(tmp_path / st.OUTLINE_NAME), [entry, other_entry(learned)])
  w = World(tmp_path, learned[0])
  w.drive(3)
  w.drive(400)
  w.stop()
  got = {e["serial"]: e for e in w.entries()}
  assert got["SYNTH2"] == other_entry(learned) and [c["role"] for c in got[SERIAL]["cams"]] == ["front", "rear"]
  w.feed(15.0, events=1)
  assert [e["serial"] for e in w.entries()] == ["SYNTH2"]


def test_both_cameras_of_a_pod_learn(tmp_path, scene):
  write_seat(tmp_path)
  rear = S.Scene("rear", "left")
  w = World(tmp_path, scene, others=(rear,))
  w.drive(400)
  w.stop(5000)
  assert [c["role"] for c in w.entries()[0]["cams"]] == ["front", "rear"]
  assert set(w.status()[0][SERIAL]["cams"]) == {"front", "rear"} and {k[1] for k in w.d.cameras} == {"front", "rear"}


def test_a_swapped_camera_order_starts_again(tmp_path, scene):
  write_seat(tmp_path)
  w = World(tmp_path, scene)
  w.drive(3)
  cond = w.d.condition(SERIAL, 0, w.now - SEC)
  assert cond.key.cam == 0 and w.d._camera_for(dataclasses.replace(cond, key=dataclasses.replace(cond.key, cam=1)), w.now) is not None
  assert w.d.stats["restarted"] == 1


def test_the_heartbeat_goes_on_while_nothing_changes_and_is_not_synced(tmp_path, scene, monkeypatch):
  write_seat(tmp_path)
  synced, real = [], os.fsync
  w = World(tmp_path, scene)
  w.drive(3)
  first = w.status()[2]
  monkeypatch.setattr(os, "fsync", lambda fd: synced.append(fd) or real(fd))
  w.drive(20)
  assert w.status()[2] >= first + 18 * SEC and synced == []
  write_seat(tmp_path, seat=100)
  synced.clear()
  w.drive(3)
  assert synced                                   # a changed content is synced


def test_a_failed_deletion_is_tried_again(tmp_path, learned, monkeypatch):
  stored(tmp_path, learned)
  w = World(tmp_path, learned[0])
  w.drive(3)
  real = record.write
  def fail(path, entries):
    raise OSError("made up")
  monkeypatch.setattr(record, "write", fail)
  w.feed(15.0, events=1)
  assert w.entries() and (SERIAL, None) in w.d.unsynced
  monkeypatch.setattr(record, "write", real)
  write_seat(tmp_path, seat=0)
  w.d.seats = None
  w.d.next_slow_ns = 0
  monkeypatch.setattr(seat_mod.SeatFile, "load", lambda self: False)            # only the retry can remove it now
  w.d.tick(w.now)
  assert w.entries() == [] and not w.d.unsynced


def test_a_source_that_delivers_nothing_never_gives_up(tmp_path, scene):
  write_seat(tmp_path)
  w = World(tmp_path, scene)
  w.d.source.decode = lambda *a: None
  w.drive(900)
  w.stop(5000)
  assert w.camera().learner.state == "learning" and w.camera().learner.gate.d > 10_000
  assert w.d.stats["sourceSilent"] == 1 and w.d.stats["decodeFailed"] > 100


def test_road_without_pictures_does_not_count_to_giving_up(scene):
  learner = Learner(Prior(scene.model, "left"))
  for i in range(900):
    learner.picture(float(i), 15.0, lambda: None)
  assert learner.state == "learning" and learner.gate.d > 10_000 and learner.gate.d - learner.lost < 100


# ======================================================================================== the status file and the decoder
@pytest.mark.parametrize("name,mode", [(st.STATUS_NAME, 0o620), (st.STATUS_NAME, 0o602), (st.OUTLINE_NAME, 0o620), (st.OUTLINE_NAME, 0o602),
                                       (st.STATUS_NAME, "link"), (st.OUTLINE_NAME, "link")])
def test_a_file_others_may_write_or_a_link_is_refused(tmp_path, learned, name, mode):
  stored(tmp_path, learned)
  s = Seam(tmp_path, learned[0])
  assert fields(s.step())[2]
  if mode == "link":
    os.rename(tmp_path / name, tmp_path / "real")
    os.symlink(tmp_path / "real", tmp_path / name)
  else:
    os.chmod(tmp_path / name, mode)
  s.pub.next_read_ns, s.pub.outline_key = 0, None
  assert fields(s.step(1001 * SEC)) == ("off", 0, 0) and s.stats["outlineFile"] == 1


@pytest.mark.parametrize("name", [st.STATUS_NAME, st.OUTLINE_NAME])
def test_a_file_of_another_owner_is_refused(tmp_path, learned, monkeypatch, name):
  stored(tmp_path, learned)
  uid = os.geteuid()
  monkeypatch.setattr(os, "geteuid", lambda: uid + 1)
  if name == st.STATUS_NAME:
    with pytest.raises(OSError):
      st.read(str(tmp_path / name))
  else:
    assert record.read(str(tmp_path / name)) == ([], "unsafe file")


def test_status_round_trip_and_refusals(tmp_path):
  pods = {SERIAL: {"seat": 99, "cams": {"front": ("learning", 40), "rear": ("learned", 100)}}}
  raw = st.dumps(pods, BOOT, 5)
  assert st.loads(raw) == (pods, BOOT, 5)
  doc = json.loads(raw)
  for bad in (raw[:-1], raw.replace(b'"seat":99', b'"seat":98'), json.dumps({**doc, "version": 2}).encode(), b"[]", b"{}", b"x" * 9000):
    assert st.loads(bad) is None
  for cams in ({"front": ("off", 0)}, {"front": ("learning", 100)}, {"front": ("learned", 40)}, {"side": ("learning", 1)}):
    with pytest.raises(ValueError):
      st.dumps({SERIAL: {"seat": 1, "cams": cams}}, BOOT, 0)
  assert st.read(str(tmp_path / "none")) is None
  os.mkfifo(tmp_path / "pipe")
  with pytest.raises(OSError):
    st.read(str(tmp_path / "pipe"))


@pytest.mark.parametrize("value,on", [(True, True), (b"1", True), ("1", True), (False, False), (None, False), (b"0", False), (1.5, False)])
def test_the_switch_is_on_only_for_a_plain_yes(value, on):
  assert st.switched_on(value) is on


def test_the_real_decoder_reads_one_recorded_key_picture(tmp_path):
  av = pytest.importorskip("av")
  grey = np.zeros((270 * 4, 1920), np.uint8)
  grey[:, 960:] = 200
  enc = av.CodecContext.create("libx265", "w")
  enc.width, enc.height, enc.pix_fmt, enc.framerate = 1920, 1080, "yuv420p", 20
  enc.options = {"x265-params": "log-level=none:repeat-headers=1", "preset": "ultrafast"}
  frame = av.VideoFrame.from_ndarray(grey, format="gray").reformat(format="yuv420p")
  unit = b"".join(bytes(p) for p in [*enc.encode(frame), *enc.encode(None)])
  path = tmp_path / "pod_lf.hevc"
  path.write_bytes(b"junk" + unit)
  got = outline_video.decode_key_picture(str(path), 4, len(unit), "h265", 0, 480, 270)
  assert got.shape == (270, 480) and got.dtype == np.uint8 and got[:, :230].mean() < 30 < 170 < got[:, 250:].mean()
  for offset, length in ((0, len(unit)), (4, len(unit) + 1), (4, 0), (-1, 5), (4, outline_video.MAX_UNIT_BYTES + 1)):
    assert outline_video.decode_key_picture(str(path), offset, length, "h265", 0, 480, 270) is None
  assert outline_video.decode_key_picture(str(path), 4, len(unit), "mjpeg", 0, 480, 270) is None
  try:
    os.setxattr(path, outline_video.CAM_XATTR, b"1")
  except OSError:
    return
  assert outline_video.decode_key_picture(str(path), 4, len(unit), "h265", 0, 480, 270) is None


@pytest.mark.parametrize("marked", ["", ":range=limited", ":range=full"])
def test_both_kinds_of_source_give_the_same_picture_of_the_same_scene(tmp_path, marked):
  av = pytest.importorskip("av")
  row, col = np.mgrid[0:1080, 0:1920]
  plane = (30 + col * 150 // 1920 + row * 30 // 1080 + 20 * ((col // 160 + row // 120) % 2)).astype(np.uint8)    # camera values
  enc = av.CodecContext.create("libx265", "w")
  enc.width, enc.height, enc.pix_fmt, enc.framerate = 1920, 1080, "yuv420p", 20
  enc.options = {"x265-params": "log-level=none:repeat-headers=1:lossless=1" + marked, "preset": "ultrafast"}
  frame = av.VideoFrame(1920, 1080, "yuv420p")
  for i, data in enumerate((plane, np.full((540, 960), 128, np.uint8), np.full((540, 960), 128, np.uint8))):
    buf = np.frombuffer(frame.planes[i], np.uint8).reshape(data.shape[0], frame.planes[i].line_size)
    buf[:, :data.shape[1]] = data
  unit = b"".join(bytes(p) for p in [*enc.encode(frame), *enc.encode(None)])
  path = tmp_path / "pod_lf.hevc"
  path.write_bytes(unit)
  shot = outline_source.Shot(None, 0.0, 0.0, (0, 0, 0), 0, len(unit), "h265", str(path))
  video = outline_source.RecordedPictures(str(tmp_path)).load(shot, 480, 270)
  shrunk = (plane.reshape(270, 4, 480, 4).mean((1, 3)) + 0.5).astype(np.uint8)                                 # what a pod would send
  camera = outline_source.from_camera(shrunk)
  assert np.abs(video.astype(int) - camera).max() <= 1
  assert outline_source.from_camera(np.array([0, 16, 235, 255], np.uint8)).tolist() == [0, 0, 255, 255]


def test_road_between_rare_pictures_does_not_count_to_giving_up(scene):
  learner = Learner(Prior(scene.model, "left"))
  for i in range(200):
    learner.picture(100.0 * i, 15.0, lambda: None)                              # one (lost) picture per 1.5 km of road
  assert learner.state == "learning" and learner.gate.d <= 200 * 15.0 * learner.params.max_step_s


def test_the_decoder_reads_no_unit_over_its_limit(tmp_path):
  path = tmp_path / "big.hevc"
  path.write_bytes(b"\x00\x00\x00\x01" + bytes(outline_video.MAX_UNIT_BYTES))
  assert outline_video.read_unit(str(path), 0, outline_video.MAX_UNIT_BYTES, 0) is not None
  assert outline_video.read_unit(str(path), 0, outline_video.MAX_UNIT_BYTES + 1, 0) is None


# ======================================================================================== the seam in podcalibd
def pod_out(scene, rotation=None, std=STD, status=pm.Status.calibrated, side="left", confirmed=True, reasons=(), band=0, serial=SERIAL):
  m = scene.model
  r = tuple(float(x) for x in (m.rotation() if rotation is None else rotation).ravel())
  eye = (1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)
  cams = [pm.Camera(0, 0, r, tuple(math.radians(x) for x in std), 8.0, band, 0, 0, 0, 0, 0),
          pm.Camera(1, 1, eye, (0.01,) * 3, 8.0, band, 0, 0, 0, 0, 0)]
  return pm.Pod(serial, 0, True, status, 100 if status == pm.Status.calibrated else 50, list(reasons), side, pm.SideSource.none, confirmed,
                (0.0, 0.0, 0.0), (0.01,) * 3, tuple(m.position), (0.1,) * 3, pm.Source.prior, 0, "", cams, [], [], 0, 0)


class Now:
  """an executor that answers at once"""

  def submit(self, fn, *args):
    value = fn(*args)
    return NS(done=lambda: True, result=lambda: value)

  def shutdown(self, **kw):
    pass


SEAT = seat_mod.Seat(SERIAL, 99, "left", 1234, 5, "MADE_UP_CAR", 0)


class Seam:
  def __init__(self, root, scene, executor=None, params=None, **kw):
    self.stats = {}
    self.params = params or Params()
    self.scene = scene
    self.pub = outline_publish.OutlinePublisher(self.params, str(root), lambda k: self.stats.__setitem__(k, self.stats.get(k, 0) + 1),
                                                executor=executor or Now(), boot_id=BOOT, **kw)

  def step(self, now=1000 * SEC, out=None, seat=SEAT, settled=True, disturbed=False, car="MADE_UP_CAR", poll=True):
    if poll:
      self.pub.poll(now)
    out = out or pod_out(self.scene)
    return self.pub.apply(now, out, seat, {self.scene.model.cam: self.scene.model}, settled, disturbed, 1234, 5, car)


def fields(out):
  c = out.cameras[0]
  return c.outlineState.name, c.outlineProgress, c.outlineId


def test_learned_is_published_with_the_id_record_gives(tmp_path, learned):
  stored(tmp_path, learned)
  got = Seam(tmp_path, learned[0]).step()
  state, progress, oid = fields(got)
  assert (state, progress) == ("learned", 100) and oid and podcalibd.validate_pod(got) == ""
  assert got.cameras[1].outlineState == pm.OutlineState.off


def test_c1_read_once_per_second_no_write_and_errors_back_off(tmp_path, learned, monkeypatch):
  stored(tmp_path, learned)
  reads, real = [], st.read
  monkeypatch.setattr(st, "read", lambda p: reads.append(p) or real(p))
  s = Seam(tmp_path, learned[0])
  before = {n: os.stat(tmp_path / n).st_mtime_ns for n in os.listdir(tmp_path)}
  for i in range(100):
    s.step(1000 * SEC + i * 50_000_000)
  assert len(reads) == 5 and {n: os.stat(tmp_path / n).st_mtime_ns for n in os.listdir(tmp_path)} == before
  (tmp_path / st.STATUS_NAME).write_bytes(b"x" * 100_000)
  reads.clear()
  times = []
  for i in range(400):
    n = len(reads)
    assert i < 1 or fields(s.step(2000 * SEC + i * SEC)) == ("off", 0, 0)
    if len(reads) > n:
      times.append(i)
  gaps = np.diff(times)
  assert [int(g) for g in gaps[:7]] == [1, 2, 4, 8, 16, 32, 60] and max(gaps) == 60 and s.stats["outlineFile"] == len(reads)
  monkeypatch.setattr(st, "read", lambda p: 1 / 0)
  s.pub.poll(5000 * SEC)                          # nothing comes out of the step


def test_c1_an_unchanged_outline_file_is_not_parsed_again(tmp_path, learned, monkeypatch):
  stored(tmp_path, learned)
  reads, real = [], record.read
  s = Seam(tmp_path, learned[0])
  monkeypatch.setattr(s.pub, "record", NS(read=lambda p: reads.append(p) or real(p), check_keys=record.check_keys, Context=record.Context,
                                          validate=record.validate))
  for i in range(5):
    s.step(1000 * SEC + i * SEC)
  assert len(reads) == 1
  record.write(str(tmp_path / st.OUTLINE_NAME), [])
  assert fields(s.step(1010 * SEC))[2] == 0 and len(reads) == 2


def test_c2_the_file_is_checked_versioned_private_and_reuses_the_seat_helpers(tmp_path):
  path = str(tmp_path / st.STATUS_NAME)
  st.write(path, {SERIAL: {"seat": 9, "cams": {"front": ("learning", 1)}}}, BOOT, 1)
  doc = json.loads((tmp_path / st.STATUS_NAME).read_bytes())
  assert doc["version"] == 1 and "crc" in doc and stat.S_IMODE(os.stat(path).st_mode) == 0o600 and os.listdir(tmp_path) == [st.STATUS_NAME]
  assert st.seat_mod is seat_mod
  s = Seam(tmp_path, S.Scene())
  assert os.path.dirname(s.pub.status_path) == str(tmp_path) == os.path.dirname(s.pub.outline_path)


@pytest.mark.parametrize("change,why", [("serial", "noStatus"), ("seat", "otherSeat"), ("noSeat", "noSeat"), ("role", "noStatus"),
                                        ("unsettled", "unsettled"), ("side", "otherSeat"), ("car", "otherSeat"), ("factory", "otherSeat"),
                                        ("basis", "otherSeat"), ("noCar", "noCar")])
def test_c3_the_status_applies_only_to_this_pod_seat_and_camera(tmp_path, learned, change, why):
  stored(tmp_path, learned)
  s = Seam(tmp_path, learned[0])
  assert fields(s.step())[2] and s.pub.why[(SERIAL, "front")] == ""
  out = {"serial": pod_out(learned[0], serial="OTHER"), "role": pod_out(learned[0], rotation=S.model("rear").rotation()),
         "side": pod_out(learned[0], side="right")}.get(change)
  kw = {"seat": dict(seat=dataclasses.replace(SEAT, seat=100)), "noSeat": dict(seat=None), "unsettled": dict(settled=False),
        "car": dict(car="ANOTHER"), "factory": dict(seat=dataclasses.replace(SEAT, factory_crc=1)),
        "basis": dict(seat=dataclasses.replace(SEAT, basis=1)), "noCar": dict(car=None)}.get(change, {})
  got = s.step(1000 * SEC + 1, poll=False, out=out, **kw)                          # in the same step, without a new read
  assert fields(got) == ("off", 0, 0)
  role = "rear" if change == "role" else "front"
  assert s.pub.why[(got.serial, role)] == why


def test_c4_a_stale_heartbeat_keeps_learned_and_shows_no_learning(tmp_path, learned):
  stored(tmp_path, learned)
  s = Seam(tmp_path, learned[0])
  assert fields(s.step(5000 * SEC))[:2] == ("learned", 100)
  for progress_state, boot in (("learning", BOOT), ("rejected", BOOT), ("gaveUp", BOOT)):
    st.write(str(tmp_path / st.STATUS_NAME), {SERIAL: {"seat": 99, "cams": {"front": (progress_state, 40)}}}, boot, 6000 * SEC)
    assert fields(s.step(6001 * SEC)) == (progress_state, 40, 0)
    assert fields(s.step(6011 * SEC)) == ("off", 0, 0)
    s.pub.next_read_ns = 0
  st.write(str(tmp_path / st.STATUS_NAME), {SERIAL: {"seat": 99, "cams": {"front": ("learning", 40)}}}, "another-boot", 7000 * SEC)
  s.pub.next_read_ns = 0
  assert fields(s.step(7000 * SEC)) == ("off", 0, 0)


@pytest.mark.parametrize("kw", [dict(std=(2.3, 0.5, 0.5)), dict(std=(0.5, 0.5, 2.1)), dict(band=2), dict(reasons=(pm.Reason.sourcesDisagree,)),
                                dict(reasons=(pm.Reason.heightSuspect,)), dict(status=pm.Status.calibrating), dict(confirmed=False),
                                dict(rotation=S.model(yaw=47.0).rotation())])
def test_c5_no_id_unless_validate_passes_for_what_is_published(tmp_path, learned, kw):
  stored(tmp_path, learned)
  got = Seam(tmp_path, learned[0]).step(out=pod_out(learned[0], **kw))
  assert got.cameras[0].outlineId == 0 and got.cameras[0].outlineState == pm.OutlineState.learned


def test_c5_no_id_without_learned_or_when_disturbed_and_the_cut_takes_the_published_errors(tmp_path, learned):
  stored(tmp_path, learned)
  s = Seam(tmp_path, learned[0])
  assert fields(s.step(disturbed=True))[2] == 0
  got = s.step()
  c = got.cameras[0]
  errors = [float(math.degrees(x)) for x in c.rpyStd]
  cut = LineCut(learned[2]["cams"][0]["columns"], learned[0].model, "left", S.HALF_WIDTH, S.ENDS, errors)
  assert c.outlineId and not cut.cut([100.0], [900.0], errors).refused
  st.write(str(tmp_path / st.STATUS_NAME), {SERIAL: {"seat": 99, "cams": {"front": ("learning", 99)}}}, BOOT, 1001 * SEC)
  assert fields(s.step(1001 * SEC)) == ("learning", 99, 0) and s.pub.why[(SERIAL, "front")] == "notLearned"
  assert fields(s.step(1020 * SEC)) == ("off", 0, 0) and s.pub.why[(SERIAL, "front")] == "stale"


def test_a_heartbeat_from_the_future_is_not_believed():
  assert st.visible("learning", 5, BOOT, 100 * SEC, BOOT, 50 * SEC) == ("off", 0)
  assert st.visible("learning", 5, BOOT, 100 * SEC, BOOT, 100 * SEC) == ("learning", 5)


class Held:
  """an executor whose answers come when told"""

  def __init__(self):
    self.jobs = []

  def submit(self, fn, *args):
    job = NS(ready=False, fail=False)
    job.done = lambda: job.ready
    def result():
      if job.fail:
        raise RuntimeError("made up")
      return fn(*args)
    job.result = result
    self.jobs.append(job)
    return job

  def shutdown(self, **kw):
    pass


def answered(tmp_path, learned):
  stored(tmp_path, learned)
  held = Held()
  s = Seam(tmp_path, learned[0], executor=held)
  s.step()
  held.jobs[-1].ready = True
  assert fields(s.step(1001 * SEC))[2]
  return s, held


@pytest.mark.parametrize("deg,kept", [(0.1, True), (0.6, False)])
def test_an_old_answer_stands_only_after_a_small_turn_and_at_most_five_seconds(tmp_path, learned, deg, kept):
  s, held = answered(tmp_path, learned)
  out = pod_out(learned[0], rotation=turned(deg))
  assert bool(fields(s.step(1003 * SEC, out=out))[2]) is kept
  assert bool(fields(s.step(1007 * SEC, out=out))[2]) is kept
  assert fields(s.step(1009 * SEC, out=out))[2] == 0 and s.pub.why[(SERIAL, "front")] == "checking"


def test_a_lens_that_moved_takes_no_old_answer(tmp_path, learned):
  s, held = answered(tmp_path, learned)
  out = dataclasses.replace(pod_out(learned[0]), position=(2.0, 0.95, 0.3))
  assert fields(s.step(1003 * SEC, out=out))[2] == 0


def test_a_failed_check_gives_no_id(tmp_path, learned):
  stored(tmp_path, learned)
  held = Held()
  s = Seam(tmp_path, learned[0], executor=held)
  s.step()
  held.jobs[-1].ready = held.jobs[-1].fail = True
  assert fields(s.step(1001 * SEC))[2] == 0 and s.stats["outlineCheck"] == 1


def test_c5_the_slow_check_runs_outside_the_step(tmp_path, learned):
  stored(tmp_path, learned)
  import threading
  gate, threads, real = threading.Event(), [], record.validate
  def slow(*a):
    threads.append((threading.current_thread() is threading.main_thread(), os.getpriority(os.PRIO_PROCESS, threading.get_native_id())))
    gate.wait(10)
    return real(*a)
  s = Seam(tmp_path, learned[0])
  s.pub.executor, s.pub.record = None, NS(read=record.read, check_keys=record.check_keys, Context=record.Context, validate=slow)
  assert fields(s.step()) == ("learned", 100, 0) and s.pub.why[(SERIAL, "front")] == "checking"
  gate.set()
  s.pub.executor.shutdown(wait=True)
  assert fields(s.step(1001 * SEC))[2] and threads == [(False, 19)]


def daemon(tmp_path, on):
  return u.new_daemon(params=Params(on=on), seat_path=str(tmp_path / "podcalibd_seat.json"), outline_dir=str(tmp_path))


def test_c6_switched_off_no_file_is_opened_and_the_message_is_the_same_bytes(tmp_path, learned, monkeypatch):
  stored(tmp_path, learned)
  def run(d):
    feeder = u.Feeder(d, real=False)
    return [feeder.run(1.0) for _ in range(3)]
  def bytes_of(m):
    from openpilot.cereal import messaging
    b = messaging.new_message("podCalibration")
    b.logMonoTime = 0
    podcalibd.fill_message(b.podCalibration, m)
    return b.to_bytes()
  without = [bytes_of(m) for m in run(u.new_daemon(params=Params(on=False), seat_path=str(tmp_path / "podcalibd_seat.json")))]
  opened = []
  monkeypatch.setattr(st, "read", lambda p: opened.append(p))
  monkeypatch.setattr(record, "read", lambda p: opened.append(p))
  d = daemon(tmp_path, False)
  assert [bytes_of(m) for m in run(d)] == without and opened == []
  out = pod_out(learned[0])
  assert d._outline_fields(None, out, 0) is out


def test_c7_the_ceilings_are_checked_once_per_pod_and_lens_file(tmp_path, learned):
  stored(tmp_path, learned)
  asked, lines = [], []
  s = Seam(tmp_path, learned[0], floors_of=lambda lenses: asked.append(1) or (3.0, 3.0, 3.0), log=lines.append)
  for i in range(5):
    s.step(1000 * SEC + i * SEC)
  assert len(asked) == 1 and len(lines) == 1 and s.stats["outlineLensUncertain"] == 1 and SERIAL not in lines[0]
  s.step(1010 * SEC, seat=dataclasses.replace(SEAT, basis=1))              # the seat does not matter: pod and lens file do
  assert len(asked) == 1
  assert record.CEILINGS == (record.PARAMS.gate_roll_std_deg, record.PARAMS.gate_pitch_std_deg, record.PARAMS.gate_yaw_std_deg)
  good = Seam(tmp_path, learned[0], floors_of=lambda lenses: (0.5, 0.5, 0.5), log=lines.append)
  good.step()
  assert len(lines) == 1 and "outlineLensUncertain" not in good.stats
  assert "HOOK(pod-app)" in open(outline_publish.__file__).read()


def test_c7_nothing_is_checked_with_the_switch_off(tmp_path, learned):
  asked = []
  s = Seam(tmp_path, learned[0], params=Params(on=False), floors_of=lambda lenses: asked.append(1))
  s.step()
  assert asked == []


def test_c8_no_process_without_the_switch_not_car_off_and_nice(monkeypatch):
  table = {p.name: p for p in supervisor.table()}
  should = table["podoutlined"].should_run
  monkeypatch.setattr(supervisor, "sidepod_tracking", lambda started, params, CP: started)
  assert should(True, Params(), None) and not should(False, Params(), None) and not should(True, Params(on=False), None)
  assert not should(True, NS(get=lambda k: 1 / 0), None)
  assert "os.nice(19)" in open(podoutlined.__file__).read()


# ======================================================================================== through the daemon's own tick, switch on
class Real:
  """a daemon with one pod whose calibrator's output is made up; everything from its step to the message is the daemon's own"""

  def __init__(self, root, learned):
    self.d = daemon(root, True)
    self.root, self.learned = root, learned
    feeder = u.Feeder(self.d, serials=(SERIAL,))
    self.d.ingest(self.d.on_car_params, u.car_params_msg("MADE_UP_CAR"), feeder.t)
    self.d.outline.boot_id, self.d.outline.executor = BOOT, Now()
    self.d.record_files[SERIAL] = (None, NS(cameras={learned[0].model.cam: learned[0].model}), "")
    self.now, self.out = feeder.t, pod_out(learned[0])
    self.tick()
    self.seat = self.d.seats.usable(SERIAL)
    assert self.seat is not None
    p = self.d.pods[SERIAL]
    entry = {**learned[2], "seat": self.seat.seat, "factoryCrc": int(p.cal.factory_crc), "basis": int(p.cal.basis), "car": self.seat.car,
             "redo": self.seat.redo}
    record.write(str(root / st.OUTLINE_NAME), [entry])
    st.write(str(root / st.STATUS_NAME), {SERIAL: {"seat": self.seat.seat, "cams": {"front": ("learned", 100)}}}, BOOT, self.now)

  def tick(self):
    self.now += SEC
    p = self.d.pods[SERIAL]
    p.cal.step = lambda t: self.out
    m = self.d.tick(self.now)
    c = m.podCalibration.pods[0].cameras[0]
    return str(c.outlineState), int(c.outlineProgress), int(c.outlineId)


def test_the_daemons_own_step_publishes_the_id(tmp_path, learned):
  r = Real(tmp_path, learned)
  r.tick()
  state, progress, oid = r.tick()
  assert (state, progress) == ("learned", 100) and oid
  assert r.d.outline.why[(SERIAL, "front")] == "" and r.d.outline_why[(SERIAL, 0)] == "usable"


@pytest.mark.parametrize("change,why", [("unsettled", "unsettled"), ("unsaved", "noSeat"), ("factory", "otherSeat"), ("turn", "turned"),
                                        ("noStatus", "noStatus")])
def test_the_daemons_own_step_takes_the_id_away_and_says_why(tmp_path, learned, change, why):
  r = Real(tmp_path, learned)
  r.tick()
  assert r.tick()[2]
  if change == "unsettled":
    r.d.flips[SERIAL] = (0, 1, False)
  elif change == "unsaved":
    r.d.seats.disk = []
    r.d.seats.save = lambda: True
  elif change == "factory":
    r.d.pods[SERIAL].cal.factory_crc = 7
  elif change == "turn":
    r.out = pod_out(learned[0], rotation=turned(1.5))
  else:
    os.remove(tmp_path / st.STATUS_NAME)
  r.tick()
  assert r.tick()[2] == 0
  r.tick()
  # the daemon's own line names the reason the step before found
  assert r.d.outline_why[(SERIAL, 0)] in (why, "noSeat" if change == "unsaved" else why) and r.d.stats["outline:" + r.d.outline_why[(SERIAL, 0)]]
  if change not in ("unsaved", "factory"):
    assert r.d.outline.why[(SERIAL, "front")] == why


def test_the_daemons_own_step_survives_a_check_that_raises(tmp_path, learned):
  r = Real(tmp_path, learned)
  def fail(*a):
    raise RuntimeError("made up")
  r.d.outline.record = NS(read=record.read, check_keys=fail, Context=record.Context, validate=record.validate, ceiling_margin_ok=None, CEILINGS=None)
  r.tick()
  assert r.tick() == ("off", 0, 0) and r.d.stats["outlineError"] >= 1


def test_a_message_the_check_refuses_is_not_published_and_counted(tmp_path, learned, monkeypatch):
  r = Real(tmp_path, learned)
  r.tick()
  monkeypatch.setattr(r.d.outline, "apply", lambda now_ns, out, *a: dataclasses.replace(
    out, cameras=[dataclasses.replace(c, outlineProgress=101) for c in out.cameras]))
  assert r.tick() == ("off", 0, 0) and r.d.stats["outlineRefusedMessage"] >= 1
  assert r.d.pods[SERIAL].out.status == pm.Status.calibrated
