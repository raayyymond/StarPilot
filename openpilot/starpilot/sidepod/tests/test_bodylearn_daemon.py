"""The outline learner process (`podoutlined`), its status file, and the seam in podcalibd (`outline_publish.py`).  Made-up mountings and
scenes only (`bodylearn_scene.py`).  `test_c1_` .. `test_c8_`: one per agreed condition of the calibration-daemon side."""
# ruff: noqa: C408
import dataclasses
import json
import math
import os
import stat
from types import SimpleNamespace as NS
import zlib

import numpy as np
import pytest

from openpilot.starpilot.sidepod import outline_publish, outline_source, outline_video, podcalibd, podoutlined, supervisor
from openpilot.starpilot.sidepod.bodylearn import record
from openpilot.starpilot.sidepod.bodylearn.cut import LineCut
from openpilot.starpilot.sidepod.bodylearn.learner import Evidence, Learner, Prior
from openpilot.starpilot.sidepod.podcal import msg as pm
from openpilot.starpilot.sidepod.bodylearn.params import PARAMS
from openpilot.starpilot.sidepod.podcal import outline_status as st
from openpilot.starpilot.sidepod.podcal import seat as seat_mod
from openpilot.starpilot.sidepod.tests import bodylearn_scene as S
from openpilot.starpilot.sidepod.tests import podcalibd_util as u
from openpilot.starpilot.sidepod.tests import test_bodylearn_record as rec
from openpilot.starpilot.sidepod.tests.strict import skip_missing_tool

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
  """a daemon fed a made-up drive, one step a second.  The test is the link daemon: for every request file it hands over a grey picture of
  the scene, as camera values (limited range), captured at that moment.  `recorded`: the bring-up source instead (recorded pictures)."""

  def __init__(self, root, scene, params=None, others=(), recorded=False, **cal):
    self.root, self.scene, self.cal, self.recorded = root, scene, cal, recorded
    self.grey = root / "grey"
    self.scenes = {sc.model.cam: sc for sc in (scene, *others)}
    self.params = params or Params(**({"SidePodOutlineRecordedSource": True} if recorded else {}))
    self.now, self.travel, self.n = 1000 * SEC, 0.0, 0
    self.pictures = {}                    # offset -> (index, distance)
    self.loads, self.answered = [], {}
    self.d = podoutlined.OutlineDaemon(self.params, str(root), lambda serial: {c: sc.model for c, sc in self.scenes.items()}, decode=self.decode,
                                       clock_ns=lambda: self.now, boot_id=BOOT, grey_dir=str(self.grey))

  def plane(self, cam, i, travel):
    return np.round(16 + self.scenes[cam].picture(i, travel) * (219 / 255)).astype(np.uint8)

  def decode(self, path, offset, length, codec, cam, width, height):
    self.loads.append((path, offset, codec, cam, width, height))
    i, travel = self.pictures[offset]
    return self.plane(cam, i, travel), False

  def feed(self, v, **cal):
    d = self.d
    msg = cap(self.scene, **{**self.cal, **cal})
    for sc in list(self.scenes.values())[1:]:
      msg.podCalibration.pods[0].cameras += cap(sc, **{**self.cal, **cal}).podCalibration.pods[0].cameras
    d.ingest(d.on_car_state, NS(carState=NS(vEgo=v)), self.now)
    d.ingest(d.on_calibration, msg, self.now)
    files = ["", ""]
    for c in self.scenes:
      files[c] = ("pod_lf.hevc", "pod_lr.hevc")[c]
    d.ingest(d.on_link_state, NS(podLinkState=NS(pods=[NS(serial=SERIAL, slot=0, recording=NS(directory=ROUTE + "--0", files=files))])), self.now)

  def deliver(self, t_ns=None, form=0, status=0, plane=None, **header):
    """answer every request not answered yet.  -> the cameras answered"""
    out = []
    for path in sorted(self.grey.glob("*.req")):
      _, _, cam, number, _ = outline_source.REQUEST.unpack(path.read_bytes())
      if self.answered.get(cam) == number:
        continue
      self.answered[cam] = number
      pixels = (self.plane(cam, self.n, self.travel) if plane is None else plane).tobytes()
      write_grey(self.grey, cam, self.now if t_ns is None else t_ns, pixels, number=number, form=form, status=status, **header)
      out.append(cam)
    return out

  def encode(self, **kw):
    self.pictures[self.n] = (self.n, self.travel)
    for cam in self.scenes:
      m = dict(pod=0, cam=cam, codec="h265", flags=3, written=True, segmentNum=0, fileOffset=self.n, length=10, width=1920,
               height=1080, midExposureNs=self.now, rxNs=self.now)
      self.d.ingest(self.d.on_encode, NS(podEncodeIdx=NS(**{**m, **kw})), self.now)

  def step(self, v=15.0, deliver=True, **cal):
    self.feed(v, **cal)
    self.d.tick(self.now)                       # asks
    if self.recorded:
      self.encode()
    elif deliver:
      for cam in self.deliver():
        self.loads.append((cam,))
    while self.d.tick(self.now):                # takes, one a pass
      pass
    self.now += SEC
    self.travel += v
    self.n += 1

  def drive(self, seconds, v=15.0, **kw):
    for _ in range(seconds):
      self.step(v, **kw)

  def camera(self):
    return self.d.cameras[(SERIAL, self.scene.role)]

  def status(self):
    return st.read(str(self.root / st.STATUS_NAME))

  def entries(self):
    return record.read(str(self.root / st.OUTLINE_NAME))[0]


def write_grey(directory, cam, t_ns, pixels, width=480, height=270, number=1, form=0, status=0, magic=b"PGRY", version=1, header_bytes=48,
               head_cam=None, crc=None, serial=SERIAL):
  directory.mkdir(mode=0o700, exist_ok=True)
  head = outline_source.PICTURE.pack(magic, version, header_bytes, cam if head_cam is None else head_cam, status, form, 0, number, number,
                                     t_ns, width, height, zlib.crc32(pixels) if crc is None else crc)
  path = directory / f"{serial}.{cam}.pic"
  tmp = directory / "tmp"
  tmp.write_bytes(head.ljust(48, b"\x00") + pixels)
  os.chmod(tmp, 0o600)
  os.replace(tmp, path)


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
  assert w.camera().learner.state == "learned"
  return w.scene, (root / st.OUTLINE_NAME).read_bytes(), w.entries()[0]


def stored(root, learned, progress=100):
  """the files as the learner leaves them after `learned`"""
  write_seat(root)
  (root / st.OUTLINE_NAME).write_bytes(learned[1])
  os.chmod(root / st.OUTLINE_NAME, 0o600)
  st.write(str(root / st.STATUS_NAME), {SERIAL: {"seat": 99, "cams": {"front": ("learned", progress)}}}, BOOT, 1000 * SEC)


# ======================================================================================== the learner process
def test_learns_while_driving_without_a_single_stop_and_persists(tmp_path, scene):
  write_seat(tmp_path)
  w = World(tmp_path, scene)
  w.drive(400)
  assert w.camera().learner.state == "learned" and w.loads
  entry = w.entries()[0]
  assert (entry["serial"], entry["seat"], entry["side"], entry["car"]) == (SERIAL, 99, "left", "MADE_UP_CAR")
  assert w.status()[0][SERIAL] == {"seat": 99, "cams": {"front": ("learned", 100)}}
  for name in (st.OUTLINE_NAME, st.STATUS_NAME):
    assert stat.S_IMODE(os.stat(tmp_path / name).st_mode) == 0o600
  assert w.params.puts == []
  cols = np.array(entry["cams"][0]["columns"])
  assert np.percentile(np.abs(cols - scene.true_columns())[Prior(scene.model, "left").road_rows(cols)], 90) * 4 <= 24


def test_39_km_without_a_stop_stays_learned_and_never_gives_up(tmp_path, scene):
  write_seat(tmp_path)
  w = World(tmp_path, scene)
  w.drive(1300, v=30.0)
  learner = w.camera().learner
  assert learner.state == "learned" and learner.gate.d > 38_000


def test_short_trips_add_up(tmp_path, scene):
  write_seat(tmp_path)
  trips = 0
  for trips in range(1, 9):
    w = World(tmp_path, scene)
    w.now += trips * 1000 * SEC
    w.drive(45)                                     # under 700 m: too little for one trip
    w.d.stop()
    if w.camera().learner.state == "learned":
      break
  assert 1 < trips < 8 and w.d.stats["continued"] == 1
  assert not list(tmp_path.glob("podoutline_evidence_*"))          # learned: the evidence is not needed any more


@pytest.mark.parametrize("change", ["seat", "angles", "mode", "junk"])
def test_evidence_of_something_else_is_not_continued(tmp_path, scene, change):
  write_seat(tmp_path)
  w = World(tmp_path, scene)
  w.drive(45)
  w.d.stop()
  [path] = tmp_path.glob("podoutline_evidence_*.npz")
  assert stat.S_IMODE(path.stat().st_mode) == 0o600
  if change == "seat":
    write_seat(tmp_path, seat=100)
  elif change == "mode":
    os.chmod(path, 0o620)
  elif change == "junk":
    path.write_bytes(b"junk")
  w = World(tmp_path, scene)
  w.drive(3, **(dict(rotation=turned(1.5)) if change == "angles" else {}))
  assert "continued" not in w.d.stats and w.camera().learner.blocks == 0 and not w.d.stats.get("fault")


def test_a_counted_move_removes_the_evidence(tmp_path, scene):
  write_seat(tmp_path)
  w = World(tmp_path, scene)
  w.drive(60)
  assert list(tmp_path.glob("podoutline_evidence_*.npz"))                        # stored on the way, not only at exit
  w.feed(15.0, events=1)
  assert not list(tmp_path.glob("podoutline_evidence_*"))


def test_the_blocks_since_the_last_store_are_stored_at_exit(tmp_path, scene):
  write_seat(tmp_path)
  w = World(tmp_path, scene)
  while not w.d.cameras or w.camera().learner.blocks <= w.camera().saved_blocks:
    w.drive(1)
    assert w.n < 200
  blocks = w.camera().learner.blocks
  w.d.stop()
  [path] = tmp_path.glob("podoutline_evidence_*.npz")
  with np.load(path) as data:
    assert int(data["scalars"][1]) == blocks


@pytest.mark.parametrize("v,asked", [(0.0, False), (3.0, False), (3.5, True)])
def test_a_picture_is_asked_for_only_while_moving(tmp_path, scene, v, asked):
  write_seat(tmp_path)
  w = World(tmp_path, scene)
  w.step(v, deliver=False)
  assert bool(list(w.grey.glob("*.req"))) is asked


def test_the_request_is_private_withdrawn_when_not_needed_and_paced(tmp_path, scene):
  write_seat(tmp_path)
  w = World(tmp_path, scene)
  w.step(deliver=False)
  [req] = w.grey.glob("*.req")
  assert stat.S_IMODE(req.stat().st_mode) == 0o600 and stat.S_IMODE(w.grey.stat().st_mode) == 0o700
  first = req.read_bytes()
  w.now -= SEC - 100_000_000                       # 0.1 s later
  w.d.tick(w.now)
  assert req.read_bytes() == first                 # not asked anew so soon
  w.now += SEC
  w.step(deliver=False)
  assert req.read_bytes() != first                 # unanswered: asked anew
  w.step(0.0)
  assert not list(w.grey.glob("*.req"))


def test_an_answered_request_is_removed_too(tmp_path, scene):
  write_seat(tmp_path)
  w = World(tmp_path, scene)
  w.drive(3)
  w.step(0.0)
  assert not list(w.grey.glob("*.req"))


@pytest.mark.parametrize("prefix,name", [(None, "sidepod_grey"), ("", "sidepod_grey"), ("w7", "sidepod_grey_w7")])
def test_the_hand_over_folder_follows_the_prefix(monkeypatch, prefix, name):
  if prefix is None:
    monkeypatch.delenv("OPENPILOT_PREFIX", raising=False)
  else:
    monkeypatch.setenv("OPENPILOT_PREFIX", prefix)
  assert outline_source.PodGreyPictures().directory == "/dev/shm/" + name


def test_no_picture_is_asked_for_until_enough_road_is_driven(tmp_path, scene):
  write_seat(tmp_path)
  w = World(tmp_path, scene)
  w.drive(3)
  w.drive(3, v=3.5)                                 # 3.5 m a second against 8 m wanted
  assert 3 < len(w.loads) <= 5


def test_a_stale_speed_asks_for_nothing(tmp_path, scene):
  write_seat(tmp_path)
  w = World(tmp_path, scene)
  w.drive(3)
  w.feed(15.0)
  assert w.d.wanted(w.now + SEC) == set()


@pytest.mark.parametrize("pitch,yaw,roll", [(48.0, 65.0, 20.0), (12.0, 25.0, -20.0)])
def test_off_nominal_mountings_at_the_error_gates_learn_the_right_line(tmp_path, pitch, yaw, roll):
  """pitch 30+-18, yaw 45+-20, lean 20, with a stated error at the gates"""
  scene = S.Scene(mounting=(yaw - 45.0, pitch - 30.0, roll))
  write_seat(tmp_path)
  w = World(tmp_path, scene, std=(2.2, 2.2, 1.9))
  w.drive(400)
  assert w.camera().learner.state == "learned" and not w.d.stats.get("fault")
  cols = np.array(w.entries()[0]["cams"][0]["columns"])
  road = Prior(scene.model, "left").road_rows(cols)
  assert np.percentile(np.abs(cols - scene.true_columns())[road], 90) * 4 <= 24


# ---- speed, road and angles at the time of CAPTURE
def test_speed_and_road_are_taken_at_the_capture_time(tmp_path, scene):
  write_seat(tmp_path)
  w = World(tmp_path, scene)
  w.feed(10.0)
  w.now += 400_000_000
  w.feed(20.0)
  speed, odo, _ = w.d.motion_at(1000 * SEC + 100_000_000)
  assert speed == pytest.approx(12.5) and odo == pytest.approx(2.0)
  assert w.d.motion_at(w.now + 1) == "wait" and w.d.motion_at(999 * SEC) is None and w.d.motion_at(w.now + 2 * SEC) is None
  w.now += 3 * SEC
  w.feed(20.0)
  assert w.d.motion_at(w.now - SEC) is None             # a hole in the speed: not known


def test_angles_are_taken_at_the_capture_time(tmp_path, scene):
  write_seat(tmp_path)
  w = World(tmp_path, scene)
  w.feed(10.0)
  w.d.tick(w.now)                                       # reads the seat
  w.feed(10.0)
  w.now += SEC
  w.feed(10.0, rotation=turned(0.8))
  got = w.d.condition_at((SERIAL, 0), w.now - SEC // 2)
  want = (np.array(S.model().rotation()) + turned(0.8)).ravel() / 2
  assert np.allclose(got.rotation, want)


def test_a_late_picture_is_judged_by_the_speed_of_its_capture(tmp_path, scene):
  write_seat(tmp_path)
  w = World(tmp_path, scene)
  w.drive(3)
  seen = []
  learner = w.camera().learner
  real = learner.picture
  learner.picture = lambda t, speed, grey, **kw: seen.append((t, speed, kw["road"])) or real(t, speed, grey, **kw)
  w.step(10.0, deliver=False)
  captured = w.now - SEC
  w.feed(20.0)
  w.d.tick(w.now)
  write_grey(w.grey, 0, captured, w.plane(0, 0, 0.0).tobytes())
  w.d.tick(w.now)
  assert len(seen) == 1 and seen[0][0] == captured / 1e9 and seen[0][1] == 10.0


def test_a_picture_newer_than_the_messages_waits_for_them(tmp_path, scene):
  write_seat(tmp_path)
  w = World(tmp_path, scene)
  w.drive(3)
  w.feed(15.0)
  w.d.tick(w.now)
  n = len(w.loads)
  w.deliver(t_ns=w.now + 100_000_000)
  assert not w.d.tick(w.now) and w.d.held
  w.now += 200_000_000
  w.feed(15.0)
  assert w.d.tick(w.now) and not w.d.held and len(w.loads) == n


def test_a_picture_from_before_the_history_or_at_other_angles_is_dropped(tmp_path, scene):
  write_seat(tmp_path)
  w = World(tmp_path, scene)
  w.drive(3)
  w.feed(15.0)
  w.d.tick(w.now)
  w.d.pod_source.taken.clear()
  w.deliver(t_ns=900 * SEC)
  assert not w.d.tick(w.now) and w.d.stats["greyOld"] == 1
  w.now += SEC
  w.drive(1, rotation=turned(1.5), deliver=False)
  captured = w.now - SEC
  w.feed(15.0)
  before = w.d.stats.get("stalePicture", 0)
  write_grey(w.grey, 0, captured, w.plane(0, 0, 0.0).tobytes())
  assert not w.d.tick(w.now) and w.d.stats["stalePicture"] == before + 1


@pytest.mark.parametrize("age,taken", [(2 * SEC, True), (2 * SEC + 1, False)])
def test_a_picture_older_than_two_seconds_is_no_picture(tmp_path, age, taken):
  source = outline_source.PodGreyPictures(str(tmp_path / "grey"))
  write_grey(tmp_path / "grey", 0, 100 * SEC - age, bytes(480 * 270))
  assert (source.take((SERIAL, 0), 100 * SEC) is not None) is taken


def test_the_link_sides_two_spare_bytes_are_accepted(tmp_path):
  source = outline_source.PodGreyPictures(str(tmp_path / "grey"))
  write_grey(tmp_path / "grey", 0, SEC, bytes(480 * 270))
  path = tmp_path / "grey" / f"{SERIAL}.0.pic"
  data = path.read_bytes()
  path.write_bytes(data[:36] + b"\x21\x43" + data[38:])
  assert source.take((SERIAL, 0), SEC) is not None


# ---- the hand-over file
@pytest.mark.parametrize("kw", [dict(magic=b"XXXX"), dict(version=2), dict(header_bytes=40), dict(head_cam=1), dict(crc=1), dict(form=2),
                                dict(width=479), dict(height=269), dict(status=1)])
def test_a_wrong_or_dropped_picture_is_not_learned_from(tmp_path, scene, kw):
  write_seat(tmp_path)
  w = World(tmp_path, scene)
  w.drive(3)
  w.feed(15.0)
  w.d.tick(w.now)
  k = w.camera().learner.k
  assert k and w.deliver(**kw) == [0]
  w.d.tick(w.now)
  assert w.camera().learner.k == k


@pytest.mark.parametrize("how", ["mode", "readable", "link", "big"])
def test_an_unsafe_hand_over_file_is_not_read(tmp_path, scene, how):
  write_seat(tmp_path)
  w = World(tmp_path, scene)
  w.drive(3)
  w.feed(15.0)
  w.d.tick(w.now)
  k = w.camera().learner.k
  w.deliver(**(dict(plane=np.zeros((400, 480), np.uint8)) if how == "big" else {}))
  path = w.grey / f"{SERIAL}.0.pic"
  if how == "mode":
    os.chmod(path, 0o602)
  elif how == "readable":
    os.chmod(path, 0o640)
  elif how == "link":
    os.rename(path, tmp_path / "real")
    os.symlink(tmp_path / "real", path)
  assert not w.d.tick(w.now) and w.camera().learner.k == k


def test_the_same_picture_is_taken_once(tmp_path, scene):
  write_seat(tmp_path)
  w = World(tmp_path, scene)
  w.drive(3)
  n = w.camera().learner.k
  for _ in range(3):
    w.feed(15.0)
    w.d.tick(w.now)
    w.now += SEC
  assert w.camera().learner.k == n


def test_the_stretch_is_applied_once_and_only_to_camera_values(tmp_path):
  source = outline_source.PodGreyPictures(str(tmp_path / "grey"))
  plane = np.tile(np.arange(16, 256, dtype=np.uint8), (270, 2))
  for form, want in ((0, outline_source.from_camera(plane)), (1, plane)):
    write_grey(tmp_path / "grey", 0, 10 + form, plane.tobytes(), form=form)
    got = source.load(source.take((SERIAL, 0), 0), 480, 270)
    assert (got == want).all()


def pyav():
  try:
    import av
  except ImportError:
    skip_missing_tool("PyAV (av) makes the recorded pictures of this test: the comma has no av")
  return av


def test_what_the_learner_finds_is_the_same_from_a_pod_picture_and_a_decoded_one(tmp_path, scene):
  av = pyav()
  pod, video = outline_source.PodGreyPictures(str(tmp_path / "grey")), outline_source.RecordedPictures(str(tmp_path))
  learners = [Learner(Prior(scene.model, "left")) for _ in range(2)]
  travel = 0.0
  for i in range(130):
    plane = np.round(16 + scene.picture(i, travel) * (219 / 255)).astype(np.uint8)
    write_grey(tmp_path / "grey", 0, i + 1, plane.tobytes())
    enc = av.CodecContext.create("libx265", "w")
    enc.width, enc.height, enc.pix_fmt, enc.framerate = 480, 270, "yuv420p", 20
    enc.options = {"x265-params": "log-level=none:repeat-headers=1", "preset": "ultrafast", "crf": "18"}
    frame = av.VideoFrame(480, 270, "yuv420p")
    for k, data in enumerate((plane, np.full((135, 240), 128, np.uint8), np.full((135, 240), 128, np.uint8))):
      buf = np.frombuffer(frame.planes[k], np.uint8).reshape(data.shape[0], frame.planes[k].line_size)
      buf[:, :data.shape[1]] = data
    unit = b"".join(bytes(p) for p in [*enc.encode(frame), *enc.encode(None)])
    (tmp_path / "pod_lf.hevc").write_bytes(unit)
    shot = outline_source.Shot(0, 0, (str(tmp_path / "pod_lf.hevc"), 0, len(unit), "h265"), (480, 270))
    for learner, grey in zip(learners, (pod.load(pod.take((SERIAL, 0), 0), 480, 270), video.load(shot, 480, 270)), strict=True):
      learner.picture(float(i), 15.0, grey)
    travel += 15.0
    if all(x.state == "learned" for x in learners):
      break
  raw, decoded = learners
  assert raw.state == decoded.state == "learned"
  road = raw.prior.road_rows(np.array(raw.columns))
  assert np.percentile(np.abs(np.array(raw.columns) - decoded.columns)[road], 90) <= 2
  assert abs(raw.evidence.support - decoded.evidence.support) <= 0.05 and abs(raw.evidence.share - decoded.evidence.share) <= 0.02


def test_road_driven_without_delivered_pictures_never_counts_to_giving_up(tmp_path, scene):
  write_seat(tmp_path)
  w = World(tmp_path, scene)
  w.drive(900, deliver=False)
  assert not w.d.cameras or w.camera().learner.road == 0
  w.drive(3)
  w.drive(900, deliver=False)
  w.drive(1)
  learner = w.camera().learner
  assert learner.state == "learning" and learner.gate.d > 10_000 and learner.road <= 5 * learner.params.step_learned_m


def test_the_library_counts_only_road_near_delivered_pictures(scene):
  learner = Learner(Prior(scene.model, "left"))
  for i in range(900):
    learner.picture(float(i), 15.0, lambda: None, road=15.0 * i)
  assert learner.state == "learning" and learner.road == 0 and learner.gate.d > 10_000
  learner.picture(900.0, 15.0, scene.picture(0, 0.0), road=13_500.0)
  assert learner.road == learner.params.step_learned_m


def test_the_metres_of_the_evidence_count_only_road_near_delivered_pictures(scene):
  learner = Learner(Prior(scene.model, "left"))
  for i in range(2 * learner.params.block):
    learner.picture(float(i), 15.0, scene.picture(i, 15.0 * i), road=1000.0 * i)           # a kilometre between two pictures
  assert learner.blocks == 2 and learner.metres <= 2 * learner.params.block * learner.params.step_learned_m < learner.gate.d / 10


# ---- a wrong capture time
def test_a_picture_stamped_in_the_future_is_refused_and_does_not_deafen_the_camera(tmp_path, scene):
  write_seat(tmp_path)
  w = World(tmp_path, scene)
  w.drive(3)
  w.feed(15.0)
  w.d.tick(w.now)
  w.deliver(t_ns=w.now + 10_000 * SEC)
  assert not w.d.tick(w.now) and w.d.stats["greyFuture"] == 1 and not w.d.held
  w.now += SEC
  k = w.camera().learner.k
  w.drive(5)
  assert w.camera().learner.k == k + 5                      # learned from, not only handed over


@pytest.mark.parametrize("ahead,taken", [(200_000_000, True), (200_000_001, False)])
def test_how_far_ahead_a_stamp_may_be(tmp_path, ahead, taken):
  source = outline_source.PodGreyPictures(str(tmp_path / "grey"))
  write_grey(tmp_path / "grey", 0, 100 * SEC + ahead, bytes(480 * 270))
  assert (source.take((SERIAL, 0), 100 * SEC) is not None) is taken


def test_a_recorded_picture_stamped_in_the_future_is_not_noted(tmp_path, scene):
  write_seat(tmp_path)
  w = World(tmp_path, scene, recorded=True)
  w.drive(2)
  w.d.recorded_source.newest.clear()
  w.feed(15.0)
  w.d.tick(w.now)
  w.encode(midExposureNs=w.now + 10_000 * SEC)
  assert not w.d.recorded_source.newest and w.d.stats["greyFuture"] == 1


# ---- a source that does not answer, and why a camera gave up
def test_a_silent_source_is_counted_logged_and_noted_after_a_kilometre(tmp_path, scene):
  write_seat(tmp_path)
  w = World(tmp_path, scene)
  said = []
  w.d.log = said.append
  w.drive(3)
  w.step(0.0)
  w.drive(590, deliver=False)
  assert "sourceSilent" not in w.d.stats and len(w.status()[0][SERIAL]["cams"]["front"]) == 2
  w.drive(20, deliver=False)
  assert w.d.stats["sourceSilent"] == 1 and len(said) == 1 and "front" in said[0] and SERIAL not in said[0]
  assert w.status()[0][SERIAL]["cams"]["front"] == ("learning", w.camera().learner.progress, "sourceSilent")
  road = w.camera().learner.road
  w.drive(900, deliver=False)
  assert w.d.stats["sourceSilent"] == 1 and w.camera().learner.road == road and w.camera().learner.state == "learning"
  w.drive(2)
  assert len(w.status()[0][SERIAL]["cams"]["front"]) == 2


def test_standing_and_answering_are_not_silence(tmp_path, scene):
  write_seat(tmp_path)
  w = World(tmp_path, scene)
  w.drive(300)
  w.drive(1000, v=0.0, deliver=False)                       # standing: nothing is asked for, so nothing is silent
  w.drive(3)
  assert "sourceSilent" not in w.d.stats


@pytest.mark.parametrize("note,kw", [("frontFit", dict(turn=6.0))])
def test_why_a_camera_gave_up_is_in_the_status(tmp_path, note, kw):
  scene = S.Scene(**kw)
  write_seat(tmp_path)
  w = World(tmp_path, scene)
  w.drive(500, v=50.0)
  assert w.camera().learner.state == "gaveUp"
  assert w.status()[0][SERIAL]["cams"]["front"] == ("gaveUp", w.camera().learner.progress, note)
  w.drive(3, v=50.0)
  assert not list(w.grey.glob("*.req"))                                        # and it asks for no more pictures


def test_the_horizon_is_named_as_a_reason(tmp_path, scene, monkeypatch):
  write_seat(tmp_path)
  w = World(tmp_path, scene)
  w.drive(30)
  learner = w.camera().learner
  learner.state, learner.judged, learner.fit = "gaveUp", True, -1.0
  learner.candidate = scene.true_columns()
  assert w.d._note(SERIAL, "front") == ""
  monkeypatch.setattr(podoutlined, "horizon_bulge", lambda columns, prior: PARAMS.horizon_bulge_deg + 0.1)
  assert w.d._note(SERIAL, "front") == "horizon"


def test_the_seam_counts_and_logs_a_note_once_and_gives_it_as_the_reason(tmp_path, learned):
  stored(tmp_path, learned)
  said = []
  s = Seam(tmp_path, learned[0], log=said.append)
  for i, note in enumerate(("sourceSilent", "sourceSilent", "frontFit")):
    st.write(str(tmp_path / st.STATUS_NAME), {SERIAL: {"seat": 99, "cams": {"front": ("gaveUp", 40, note)}}}, BOOT, (1001 + i) * SEC)
    s.pub.next_read_ns = 0
    assert fields(s.step((1001 + i) * SEC)) == ("gaveUp", 40, 0) and s.pub.why[(SERIAL, "front")] == note
  assert s.stats["outlineNote:sourceSilent"] == 1 and s.stats["outlineNote:frontFit"] == 1 and len(said) == 2
  st.write(str(tmp_path / st.STATUS_NAME), {SERIAL: {"seat": 99, "cams": {"front": ("learned", 100, "sourceSilent")}}}, BOOT, 1010 * SEC)
  s.pub.next_read_ns = 0
  assert fields(s.step(1010 * SEC)) == ("learned", 100, 0) and s.pub.why[(SERIAL, "front")] == "sourceSilent"
  for now, note, kept in ((1011, "unconfirmed", False), (1012, "", True)):
    st.write(str(tmp_path / st.STATUS_NAME), {SERIAL: {"seat": 99, "cams": {"front": ("learned", 100, note)}}}, BOOT, now * SEC)
    s.pub.next_read_ns = 0
    assert bool(fields(s.step(now * SEC))[2]) is kept and s.pub.why[(SERIAL, "front")] == note
  with pytest.raises(ValueError):
    st.dumps({SERIAL: {"seat": 99, "cams": {"front": ("learning", 4, "anything")}}}, BOOT, 1)


def test_dark_blocks_are_counted(tmp_path, scene):
  write_seat(tmp_path)
  w = World(tmp_path, scene)
  w.plane = lambda cam, i, travel: np.full((270, 480), 16, np.uint8)
  w.drive(45)
  assert w.d.stats["darkBlock"] == 2 and w.camera().learner.road < 100


def published(w, tmp_path, learned):
  s = Seam(tmp_path, learned[0])
  s.pub.boot_id = BOOT
  return fields(s.step(w.now))


def test_a_learned_line_has_no_id_while_the_source_is_silent_and_gets_it_back(tmp_path, learned):
  w = World(tmp_path, learned[0])
  stored(tmp_path, learned)
  w.drive(3)
  note = lambda: w.status()[0][SERIAL]["cams"]["front"][2:]
  assert w.camera().learner.state == "learned" and note() == () and published(w, tmp_path, learned)[2]
  line = w.entries()
  w.drive(1200, deliver=False)
  assert note() == ("sourceSilent",) and published(w, tmp_path, learned) == ("learned", 100, 0) and w.entries() == line
  w.drive(40)
  assert note() == () and published(w, tmp_path, learned)[2]


def test_after_a_restart_without_pictures_there_is_no_id_until_one_loads(tmp_path, learned):
  w = World(tmp_path, learned[0])
  stored(tmp_path, learned)
  w.drive(3)
  for start in (2000, 3000, 4000):                        # short drives, each shorter than the silent time
    w = World(tmp_path, learned[0])
    w.now = start * SEC
    w.drive(100, deliver=False)
    assert w.status()[0][SERIAL]["cams"]["front"] == ("learned", 100, "unconfirmed")
    assert published(w, tmp_path, learned) == ("learned", 100, 0) and w.entries()
  w.d.pod_source.load = lambda *a: None                   # a picture that does not load confirms nothing
  w.drive(20)
  assert published(w, tmp_path, learned)[2] == 0
  del w.d.pod_source.load
  w.drive(20)
  assert w.status()[0][SERIAL]["cams"]["front"] == ("learned", 100) and published(w, tmp_path, learned)[2]


def test_a_slow_source_that_loses_most_pictures_is_never_called_silent(tmp_path, scene):
  """one opportunity in 15 s (two cameras sharing 8 a minute), 80 % lost, and once 38 lost in a row"""
  write_seat(tmp_path)
  w = World(tmp_path, scene)
  rng = np.random.default_rng(3)
  for second in range(5400):
    w.step(15.0, deliver=False)
    lost = 1500 < second <= 1500 + 38 * 15
    if second % 15 == 0 and not lost and (rng.random() < 0.2 or second in (1500, 1500 + 39 * 15)):
      w.now -= SEC
      w.deliver()
      w.d.tick(w.now)
      w.now += SEC
    elif second % 15 == 0:                                # that request is lost: the next opportunity is 15 s on
      for path in w.grey.glob("*.req"):
        w.answered[0] = w.answered[1] = outline_source.REQUEST.unpack(path.read_bytes())[3]
  assert "sourceSilent" not in w.d.stats and w.camera().learner.k + w.camera().learner.blocks > 0


@pytest.mark.parametrize("heard", [0, 1])
def test_one_camera_answering_does_not_end_the_silence_of_the_other(tmp_path, scene, heard):
  cameras = (scene, S.Scene("rear", "left"))
  write_seat(tmp_path)
  w = World(tmp_path, scene, others=cameras[1:])
  w.drive(3)
  answer, silent = cameras[heard], cameras[1 - heard]
  for _ in range(700):
    w.step(15.0, deliver=False)
    w.now -= SEC
    for path in w.grey.glob("*.req"):
      if outline_source.REQUEST.unpack(path.read_bytes())[2] != answer.model.cam:
        w.answered[silent.model.cam] = outline_source.REQUEST.unpack(path.read_bytes())[3]
    w.deliver()
    w.d.tick(w.now)
    w.now += SEC
  cams = w.status()[0][SERIAL]["cams"]
  assert cams[silent.role][2:] == ("sourceSilent",) and cams[answer.role][2:] == ()


def test_a_camera_that_is_not_asked_is_not_silent(tmp_path, scene):
  write_seat(tmp_path)
  w = World(tmp_path, scene)
  w.drive(3)
  w.drive(5, deliver=False)                                 # a request is open when it stops being asked
  w.camera().learner.state = "gaveUp"
  w.drive(900, deliver=False)
  assert "sourceSilent" not in w.d.stats and not w.d.silent


def test_a_note_in_a_status_too_old_to_be_believed_is_not_shown(tmp_path, learned):
  stored(tmp_path, learned)
  said = []
  s = Seam(tmp_path, learned[0], log=said.append)
  st.write(str(tmp_path / st.STATUS_NAME), {SERIAL: {"seat": 99, "cams": {"front": ("gaveUp", 40, "frontFit")}}}, BOOT, 1000 * SEC)
  s.pub.next_read_ns = 0
  assert fields(s.step(1020 * SEC)) == ("off", 0, 0)
  assert s.pub.why[(SERIAL, "front")] == "stale" and not said and "outlineNote:frontFit" not in s.stats


# ---- what mutations got through the second review
def test_a_knock_speeds_up_the_sampling(tmp_path, scene):
  write_seat(tmp_path)
  w = World(tmp_path, scene)
  w.drive(400)
  learner = w.camera().learner
  assert learner.spacing == 30.0
  w.feed(15.0, disturbances=1)
  assert learner.spacing == 8.0


def test_only_a_learned_state_is_carried_over_a_restart(tmp_path, scene):
  cams = {"front": ("learning", 40), "rear": ("learned", 100)}
  st.write(str(tmp_path / st.STATUS_NAME), {SERIAL: {"seat": 99, "cams": cams}}, BOOT, 1)
  assert World(tmp_path, scene).d.status == {SERIAL: {"seat": 99, "cams": {"rear": ("learned", 100)}}}


def test_a_bad_calibration_message_takes_the_old_one_with_it(tmp_path, scene):
  write_seat(tmp_path)
  w = World(tmp_path, scene)
  w.drive(3)
  msg = cap(scene)
  msg.podCalibration.pods[0].cameras[0].vehicleFromCamera = [1.0]
  w.d.ingest(w.d.on_calibration, msg, w.now)
  assert SERIAL not in w.d.snaps and w.d.stats["refusedCalibration"] == 1


def test_a_redo_of_another_pod_changes_nothing(tmp_path, scene):
  write_seat(tmp_path)
  w = World(tmp_path, scene, params=Params(SidePodCalibrationReset="abc:OTHER"))
  w.drive(3)
  assert w.loads


def test_the_status_file_is_replaced_whole(tmp_path, scene):
  write_seat(tmp_path)
  w = World(tmp_path, scene)
  w.drive(3)
  os.link(tmp_path / st.STATUS_NAME, tmp_path / "before")
  old = (tmp_path / "before").read_bytes()
  w.drive(5)
  assert (tmp_path / "before").read_bytes() == old != (tmp_path / st.STATUS_NAME).read_bytes()


def test_a_late_picture_takes_road_angles_and_stops_of_its_capture(tmp_path, scene):
  write_seat(tmp_path)
  w = World(tmp_path, scene)
  w.drive(3)
  learner, cam = w.camera().learner, w.camera()
  seen, real = [], learner.picture
  learner.picture = lambda t, speed, grey, **kw: seen.append(kw) or real(t, speed, grey, **kw)
  w.step(15.0, deliver=False)
  captured = w.now - SEC
  w.feed(15.0, rotation=turned(0.8))
  w.d.tick(w.now)
  write_grey(w.grey, 0, captured, w.plane(0, 0, 0.0).tobytes())
  w.d.tick(w.now)
  assert seen[-1]["road"] == w.d.motion_at(captured)[1] != w.d.motion[-1][2] and not seen[-1]["stopped"]
  assert np.allclose(cam.seen, np.ravel(scene.model.rotation()))
  w.now += SEC
  w.step(0.0, rotation=None)
  w.drive(3)
  assert any(kw["stopped"] for kw in seen)


def test_the_road_towards_giving_up_is_kept_over_a_restart(tmp_path, scene):
  write_seat(tmp_path)
  w = World(tmp_path, scene)
  w.drive(45)
  road = w.camera().learner.block_from
  w.d.stop()
  w2 = World(tmp_path, scene)
  w2.now += 1000 * SEC
  w2.drive(2)
  assert road > 500 and w2.camera().learner.block_from == pytest.approx(road)


def test_a_long_gap_is_not_counted_as_road(tmp_path, scene):
  w = World(tmp_path, scene)
  w.feed(15.0)
  w.now += 60 * SEC
  w.feed(15.0)
  assert w.d.motion[-1][2] == pytest.approx(15.0 * PARAMS.max_step_s)


def test_a_pod_picture_of_another_size_is_not_loaded(tmp_path):
  source = outline_source.PodGreyPictures(str(tmp_path / "grey"))
  write_grey(tmp_path / "grey", 0, SEC, bytes(480 * 270), width=270, height=480)
  assert source.load(source.take((SERIAL, 0), SEC), 480, 270) is None


def test_a_linked_evidence_file_is_not_read(tmp_path, scene):
  write_seat(tmp_path)
  w = World(tmp_path, scene)
  w.drive(45)
  w.d.stop()
  [path] = tmp_path.glob("podoutline_evidence_*.npz")
  os.replace(path, tmp_path / "elsewhere")
  os.symlink(tmp_path / "elsewhere", path)
  w = World(tmp_path, scene)
  w.drive(3)
  assert "continued" not in w.d.stats and w.d.stats["evidenceRefused"]


def test_the_mark_of_the_device_is_the_trees_own(monkeypatch):
  asked, pinned = [], []
  monkeypatch.setattr(podoutlined.os.path, "isfile", lambda p: asked.append(p) or True)
  assert podoutlined.pin_to_small_cores(setaffinity=lambda pid, cores: pinned.append(cores))
  assert asked == ["/AGNOS"] and pinned == [podoutlined.SMALL_CORES]


# ---- the bring-up source
def test_the_recorded_source_is_off_unless_its_own_switch_is_on(tmp_path, scene):
  write_seat(tmp_path)
  w = World(tmp_path, scene)
  w.step(deliver=False)
  w.encode()
  assert w.d.source is w.d.pod_source and not w.d.recorded_source.newest and w.loads == []


def test_the_recorded_source_learns_while_moving_at_eight_pictures_a_minute_at_most(tmp_path, scene):
  write_seat(tmp_path)
  w = World(tmp_path, scene, recorded=True)
  w.drive(120)
  assert 14 <= len(w.loads) <= 17 and not list(w.grey.glob("*"))
  assert w.loads[0][0] == os.path.join(str(tmp_path), ROUTE + "--0", "pod_lf.hevc") and w.loads[0][2:] == ("h265", 0, 480, 270)
  assert w.camera().learner.k == len(w.loads)


def test_two_cameras_share_the_bring_up_rate_in_turn(tmp_path, scene):
  write_seat(tmp_path)
  w = World(tmp_path, scene, others=(S.Scene("rear", "left"),), recorded=True)
  w.drive(120)
  cams = [x[3] for x in w.loads]
  assert len(cams) <= 17 and abs(cams.count(0) - cams.count(1)) <= 1


def test_the_recorded_source_holds_nothing_when_not_needed(tmp_path, scene):
  write_seat(tmp_path)
  w = World(tmp_path, scene, recorded=True)
  w.drive(3)
  w.step(0.0)
  assert not w.d.recorded_source.newest and not w.d.recorded_source.wanted


def test_switching_sources_withdraws_the_requests(tmp_path, scene):
  write_seat(tmp_path)
  w = World(tmp_path, scene)
  w.step(deliver=False)
  w.params.values["SidePodOutlineRecordedSource"] = True
  w.step(deliver=False)
  assert not list(w.grey.glob("*.req")) and w.d.source is w.d.recorded_source


@pytest.mark.parametrize("kw", [dict(written=False), dict(flags=1), dict(flags=2), dict(segmentNum=-1), dict(codec="unknown"), dict(cam=3),
                                dict(pod=4)])
def test_only_a_written_key_picture_is_noted(tmp_path, scene, kw):
  write_seat(tmp_path)
  w = World(tmp_path, scene, recorded=True)
  w.drive(2)                                       # the source is in place and knows the pod's slot
  w.d.recorded_source.newest.clear()
  w.feed(15.0)
  w.d.tick(w.now)
  w.encode()
  assert w.d.recorded_source.newest                # a good one is noted ...
  w.d.recorded_source.newest.clear()
  w.encode(**kw)
  assert not w.d.recorded_source.newest            # ... this one is not


def test_a_cropped_video_is_not_learned_from(tmp_path, scene):
  write_seat(tmp_path)
  w = World(tmp_path, scene, recorded=True)
  w.step(deliver=False)
  w.d.recorded_source.clear()
  w.d.recorded_source.next_ns = 0
  w.feed(15.0)
  w.d.tick(w.now)
  w.encode(height=960)
  w.d.tick(w.now)
  assert w.loads == [] and w.d.stats["videoShape"] == 1


def test_the_process_is_pinned_to_the_small_cores_on_the_device_only():
  asked = []
  assert not podoutlined.pin_to_small_cores(False, lambda *a: asked.append(a)) and asked == []
  assert podoutlined.pin_to_small_cores(True, lambda *a: asked.append(a)) and asked == [(0, {0, 1, 2, 3})]


# ---- conditions, deletion, restore
REFUSALS = [dict(status="calibrating"), dict(status="invalid"), dict(confirmed=False), dict(side="unknown"), dict(band=2),
            dict(reasons=(pm.Reason.sourcesDisagree,)), dict(reasons=(pm.Reason.heightSuspect,)), dict(std=(2.3, 0.5, 0.5)),
            dict(std=(0.5, 2.3, 0.5)), dict(std=(0.5, 0.5, 2.1)), dict(std=(float("nan"), 0.5, 0.5))]


@pytest.mark.parametrize("cal", REFUSALS)
def test_every_refusal_of_the_calibration_fails_closed(tmp_path, scene, cal):
  write_seat(tmp_path)
  w = World(tmp_path, scene, **cal)
  w.drive(20)
  assert w.d.condition(SERIAL, scene.model.cam, w.now - SEC) is None
  assert w.loads == [] and not w.grey.exists() and not (tmp_path / st.OUTLINE_NAME).exists()


@pytest.mark.parametrize("seat", [None, dict(seat=0), dict(side="right"), dict(serial="OTHER")])
def test_without_a_usable_seat_nothing_is_asked_for(tmp_path, scene, seat):
  if seat is not None:
    write_seat(tmp_path, **seat)
  w = World(tmp_path, scene)
  w.drive(20)
  assert not w.grey.exists() and not (tmp_path / st.STATUS_NAME).exists()


def test_a_redo_not_yet_applied_refuses(tmp_path, scene):
  write_seat(tmp_path)
  w = World(tmp_path, scene, params=Params(SidePodCalibrationReset="g2:all"))
  w.drive(10)
  assert w.loads == []
  write_seat(tmp_path, redo=seat_mod.redo_crc("g2"))
  w.drive(10)
  assert w.loads


def test_a_moved_pod_drops_everything(tmp_path, learned):
  stored(tmp_path, learned)
  w = World(tmp_path, learned[0])
  w.drive(3)
  assert w.entries() and w.camera().learner.state == "learned"
  w.feed(15.0, events=1)
  assert w.entries() == [] and not w.d.cameras and SERIAL not in w.d.status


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


def test_the_hold_starts_again_after_the_angles_return(tmp_path, scene):
  write_seat(tmp_path)
  w = World(tmp_path, scene)
  w.drive(3)
  first = w.camera()
  for _ in range(2):
    w.drive(40, rotation=turned(5.0))
    w.drive(3)
  assert w.camera() is first


def test_within_the_stated_error_the_learner_keeps_its_evidence(tmp_path, scene):
  write_seat(tmp_path)
  w = World(tmp_path, scene)
  w.drive(3)
  first = w.camera()
  w.drive(90, rotation=turned(1.5), std=(0.5, 0.5, 2.0))
  assert w.camera() is first
  w.drive(90, rotation=turned(1.5))                                             # a small stated error: 1.5 deg is far
  assert w.camera() is not first


def test_a_refined_angle_within_the_error_writes_the_line_with_the_angles_it_was_seen_at(tmp_path, scene):
  write_seat(tmp_path)
  w = World(tmp_path, scene)
  w.drive(3)
  w.drive(400, rotation=turned(1.2), std=(0.5, 0.5, 2.0))
  assert w.camera().learner.state == "learned"
  assert np.allclose(w.entries()[0]["cams"][0]["rotation"], turned(1.2).ravel())


def test_an_outline_stored_at_other_angles_is_written_anew_once_judged(tmp_path, learned):
  stored(tmp_path, learned)
  w = World(tmp_path, learned[0])
  w.drive(3)
  kw = dict(rotation=turned(1.2), std=(0.5, 0.5, 2.0))
  w.drive(3, **kw)
  assert (tmp_path / st.OUTLINE_NAME).read_bytes() == learned[1]                # restored, not yet judged: kept as stored
  w.drive(400, **kw)
  assert not w.camera().learner.restored and np.allclose(w.entries()[0]["cams"][0]["rotation"], turned(1.2).ravel())


def test_a_judged_line_with_the_same_columns_takes_the_angles_it_was_seen_at(tmp_path, learned):
  stored(tmp_path, learned)
  w = World(tmp_path, learned[0])
  w.drive(3)
  cam = w.camera()
  cam.learner.restored, cam.seen = False, tuple(float(x) for x in turned(0.5).ravel())
  w.d._sync(cam)
  assert (tmp_path / st.OUTLINE_NAME).read_bytes() == learned[1]                      # within a degree: kept as stored
  cam.seen = tuple(float(x) for x in turned(1.2).ravel())
  w.d._sync(cam)
  assert np.allclose(w.entries()[0]["cams"][0]["rotation"], turned(1.2).ravel())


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
  w.drive(40)                                       # little new evidence: the restored line stands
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
  w.drive(20)
  assert sorted(os.listdir(tmp_path)) == before and w.loads == [] and not w.d.cameras and not w.d.recorded_source.newest

def test_nothing_the_loop_meets_escapes_it(tmp_path, scene):
  write_seat(tmp_path)
  w = World(tmp_path, scene)
  for handler in (w.d.on_calibration, w.d.on_encode, w.d.on_link_state, w.d.on_car_state):
    w.d.ingest(handler, NS(), w.now)
  w.d.params = None
  assert w.d.tick(w.now + 5 * SEC) is False and w.d.stats["fault"] == 1


def test_a_knock_drops_the_waiting_picture_and_the_unfinished_block(tmp_path, scene):
  write_seat(tmp_path)
  w = World(tmp_path, scene)
  w.drive(30)
  learner = w.camera().learner
  assert learner.k > 0
  w.feed(15.0)
  w.d.tick(w.now)
  w.deliver(t_ns=w.now + 100_000_000)
  w.d.tick(w.now)
  assert w.d.held
  w.feed(15.0, disturbances=1)
  assert learner.k == 0 and not learner.paused and not w.d.held and learner.gate.fast_until > learner.gate.d
  assert not list(w.grey.glob("*.req"))                                        # the source dropped what it had asked for
  assert w.camera().learner is learner

def test_pictures_of_an_ended_seat_are_not_learned(tmp_path, scene):
  write_seat(tmp_path)
  w = World(tmp_path, scene)
  w.drive(30)
  captured = w.now - SEC
  write_seat(tmp_path, seat=100)
  w.drive(1, deliver=False)
  w.d.pod_source.taken.clear()
  write_grey(w.grey, 0, captured, w.plane(0, 0, 0.0).tobytes())
  w.feed(15.0)
  assert not w.d.tick(w.now) and w.d.stats["stalePicture"] >= 1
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
  got = {e["serial"]: e for e in w.entries()}
  assert got["SYNTH2"] == other_entry(learned) and [c["role"] for c in got[SERIAL]["cams"]] == ["front", "rear"]
  w.feed(15.0, events=1)
  assert [e["serial"] for e in w.entries()] == ["SYNTH2"]


def test_both_cameras_of_a_pod_learn(tmp_path, scene):
  write_seat(tmp_path)
  rear = S.Scene("rear", "left")
  w = World(tmp_path, scene, others=(rear,))
  w.drive(400)
  assert [c["role"] for c in w.entries()[0]["cams"]] == ["front", "rear"]
  assert set(w.status()[0][SERIAL]["cams"]) == {"front", "rear"} and {k[1] for k in w.d.cameras} == {"front", "rear"}
  assert sorted(c.key.cam for c in w.d.cameras.values()) == [0, 1]                       # the wire camera is part of the key

def test_the_picture_of_another_pod_is_never_taken(tmp_path, scene):
  write_seat(tmp_path)
  w = World(tmp_path, scene)
  for _ in range(40):
    w.step(15.0, deliver=False)
    w.now -= SEC
    write_grey(w.grey, 0, w.now, w.plane(0, w.n, w.travel).tobytes(), serial="SYNTH2")
    w.d.tick(w.now)
    w.now += SEC
  assert w.camera().learner.k == 0 and w.camera().learner.blocks == 0 and w.d.asking
  source = w.d.pod_source
  assert source.take((SERIAL, 0), w.now - SEC) is None and source.take(("SYNTH2", 0), w.now - SEC) is not None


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
  w.drive(20, v=0.0)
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


def test_pictures_that_do_not_load_are_counted_and_never_lead_to_giving_up(tmp_path, scene):
  write_seat(tmp_path)
  w = World(tmp_path, scene)
  w.d.pod_source.load = lambda *a: None
  w.drive(900)
  assert w.camera().learner.state == "learning" and w.camera().learner.gate.d > 10_000
  assert w.d.stats["sourceSilent"] == 2 and w.d.stats["decodeFailed"] > 100      # 20 failures in a row, and ten minutes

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
  av = pyav()
  grey = np.zeros((270 * 4, 1920), np.uint8)
  grey[:, 960:] = 200
  enc = av.CodecContext.create("libx265", "w")
  enc.width, enc.height, enc.pix_fmt, enc.framerate = 1920, 1080, "yuv420p", 20
  enc.options = {"x265-params": "log-level=none:repeat-headers=1", "preset": "ultrafast"}
  frame = av.VideoFrame.from_ndarray(grey, format="gray").reformat(format="yuv420p")
  unit = b"".join(bytes(p) for p in [*enc.encode(frame), *enc.encode(None)])
  path = tmp_path / "pod_lf.hevc"
  path.write_bytes(b"junk" + unit)
  got, full = outline_video.decode_key_picture(str(path), 4, len(unit), "h265", 0, 480, 270)
  assert not full and got.shape == (270, 480) and got.dtype == np.uint8 and got[:, :230].mean() < 30 < 170 < got[:, 250:].mean()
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
  av = pyav()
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
  shot = outline_source.Shot(0, 0, (str(path), 0, len(unit), "h265"), (1920, 1080))
  video = outline_source.RecordedPictures(str(tmp_path)).load(shot, 480, 270)
  shrunk = (plane.reshape(270, 4, 480, 4).mean((1, 3)) + 0.5).astype(np.uint8)                                 # what a pod would send
  camera = shrunk if marked == ":range=full" else outline_source.from_camera(shrunk)
  assert np.abs(video.astype(int) - camera).max() <= 1
  assert outline_source.from_camera(np.array([0, 16, 235, 255], np.uint8)).tolist() == [0, 0, 255, 255]


def test_levels_outside_the_marked_range_are_cut_not_wrapped(tmp_path, scene):
  """marked limited, levels 7..252: both kinds of source cut them to 0 / 255 and give the learner the same picture and the same outline"""
  av = pyav()
  pod, video = outline_source.PodGreyPictures(str(tmp_path / "grey")), outline_source.RecordedPictures(str(tmp_path))
  learners = [Learner(Prior(scene.model, "left")) for _ in range(2)]
  travel = 0.0
  for i in range(130):
    picture = scene.picture(i, travel).astype(np.float32)
    low, high = float(picture.min()), float(picture.max())
    plane = np.round(7 + (picture - low) * (245 / (high - low))).astype(np.uint8)
    assert plane.min() == 7 and plane.max() == 252
    write_grey(tmp_path / "grey", 0, i + 1, plane.tobytes())
    enc = av.CodecContext.create("libx265", "w")
    enc.width, enc.height, enc.pix_fmt, enc.framerate = 480, 270, "yuv420p", 20
    enc.options = {"x265-params": "log-level=none:repeat-headers=1:lossless=1:range=limited", "preset": "ultrafast"}
    frame = av.VideoFrame(480, 270, "yuv420p")
    for k, data in enumerate((plane, np.full((135, 240), 128, np.uint8), np.full((135, 240), 128, np.uint8))):
      buf = np.frombuffer(frame.planes[k], np.uint8).reshape(data.shape[0], frame.planes[k].line_size)
      buf[:, :data.shape[1]] = data
    unit = b"".join(bytes(p) for p in [*enc.encode(frame), *enc.encode(None)])
    (tmp_path / "pod_lf.hevc").write_bytes(unit)
    shot = outline_source.Shot(0, 0, (str(tmp_path / "pod_lf.hevc"), 0, len(unit), "h265"), (480, 270))
    greys = pod.load(pod.take((SERIAL, 0), 0), 480, 270), video.load(shot, 480, 270)
    assert np.abs(greys[0].astype(int) - greys[1]).max() <= 1
    assert (greys[1][plane <= 16] <= 1).all() and (greys[1][plane >= 235] >= 254).all()
    for learner, grey in zip(learners, greys, strict=True):
      learner.picture(float(i), 15.0, grey)
    travel += 15.0
    if all(x.state == "learned" for x in learners):
      break
  raw, decoded = learners
  assert raw.state == decoded.state == "learned"
  road = raw.prior.road_rows(np.array(raw.columns))
  assert np.abs(np.array(raw.columns) - np.array(decoded.columns))[road].max() <= 4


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
                (0.0, 0.0, 0.0), (0.01,) * 3, tuple(m.position), (0.1,) * 3, pm.Source.prior, 0, "", cams, [], [], 0, 0,
                laneMount=pm.LaneMount.inRange if status == pm.Status.calibrated else pm.LaneMount.notJudged)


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


def test_c4_without_a_young_heartbeat_of_this_boot_there_is_no_outline(tmp_path, learned):
  stored(tmp_path, learned)                                                          # heartbeat at 1000 s
  s = Seam(tmp_path, learned[0])
  assert fields(s.step(1000 * SEC))[:2] == ("learned", 100) and fields(s.step(1010 * SEC))[2]
  for now in (1011 * SEC, 90_000 * SEC):                                             # the learner stopped, or is dead for a day
    s.pub.next_read_ns = 0
    assert fields(s.step(now)) == ("off", 0, 0) and s.pub.why[(SERIAL, "front")] == "stale"
  for state, progress in (("learned", 100), ("learning", 40), ("rejected", 40), ("gaveUp", 40)):
    st.write(str(tmp_path / st.STATUS_NAME), {SERIAL: {"seat": 99, "cams": {"front": (state, progress)}}}, "another-boot", 7000 * SEC)
    s.pub.next_read_ns = 0
    assert fields(s.step(7000 * SEC)) == ("off", 0, 0)


def test_c4_no_outline_in_the_first_seconds_of_a_drive_and_none_when_the_learner_can_no_longer_write(tmp_path, learned, monkeypatch):
  stored(tmp_path, learned)
  s = Seam(tmp_path, learned[0])
  assert fields(s.step(5000 * SEC)) == ("off", 0, 0)                                 # the last drive's file says learned
  w = World(tmp_path, learned[0])
  w.now = 5001 * SEC
  w.drive(3)
  s.pub.next_read_ns = 0
  assert fields(s.step(w.now))[:2] == ("learned", 100)
  monkeypatch.setattr(st, "write", lambda *a, **k: (_ for _ in ()).throw(OSError("full disk")))
  w.drive(30)
  s.pub.next_read_ns = 0
  assert fields(s.step(w.now)) == ("off", 0, 0) and w.d.stats["statusUnwritable"]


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
  assert st.visible("learned", 100, BOOT, 100 * SEC, BOOT, 50 * SEC) == ("off", 0)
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
    self.d.pods[SERIAL].cal.factory_crc = 5                       # not zero: it has to be passed on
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
