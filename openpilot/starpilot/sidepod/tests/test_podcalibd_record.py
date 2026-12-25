"""podcalibd and the pod record: the camera order from the link, the chip axes and lenses from the file the preference names, a changed
file, a refused one, and the stored calibration that was learned under other assumptions."""
import functools
import json
import os
from dataclasses import replace

import numpy as np
import pytest

from openpilot.starpilot.sidepod import calibration, podcalibd
from openpilot.starpilot.sidepod.podcal import record, store
from openpilot.starpilot.sidepod.preferences import PodEntry, Preferences
from openpilot.starpilot.sidepod.tests import podcal_odd as odd
from openpilot.starpilot.sidepod.tests import podcal_sim as ps
from openpilot.starpilot.sidepod.tests import podcalibd_util as u
from openpilot.starpilot.sidepod.tests.test_podcal_record import odd_document
from openpilot.starpilot.sidepod.tests.test_podtrackd_util import example_document

NAME = "P0.json"
S = 1_000_000_000
SIZE = (1600, 1000)
FLIPPED = [(0, "rear", *SIZE), (1, "forward", *SIZE)]          # a left pod of odd.FLIP
PLAIN = [(0, "forward", *SIZE), (1, "rear", *SIZE)]


def put(folder, doc, name=NAME):
  path = os.path.join(folder, name)
  with open(path + ".new", "w") as f:
    f.write(doc if isinstance(doc, str) else json.dumps(doc))
  os.replace(path + ".new", path)


def listed(side="left", name=NAME):
  return replace(Preferences(enabled=True), pods=(("P0", PodEntry(side, name)),))


class World:
  """a daemon whose record files are in `folder`, fed link states by hand"""

  def __init__(self, folder, side="left", params=None):
    self.folder, self.lines, self.t = str(folder), [], u.T0
    self.d = u.new_daemon(params=params, read_prefs=lambda: listed(side), read_record=podcalibd.file_record_reader(str(folder)),
                          log=self.lines.append)

  def link(self, n=1, applied=1, cameras=FLIPPED, **more):
    for _ in range(n):
      self.t += S // 2
      self.d.ingest(self.d.on_link_state, u.link_msg([{"serial": "P0", "applied": applied, "cameras": cameras} | more]), self.t)
    return self

  def poll(self):
    self.t += 2 * S
    self.d.poll_slow(self.t)
    return self.link(2)

  @property
  def cal(self):
    return self.d.pods["P0"].cal

  def refused(self):
    return {k.split(":", 1)[1]: v for k, v in self.d.stats.items() if k.startswith("recordRefused:")}


def true_axes(w):
  return np.array_equal(w.cal.body_from_imu, np.array(odd.AXES).reshape(3, 3))


def built_in(w):
  return w.cal.body_from_imu is None and w.cal.lenses is None


# ======================================================================================== one change at a time
def test_the_order_comes_from_two_agreeing_link_states_and_one_odd_message_changes_nothing(tmp_path):
  w = World(tmp_path).link()
  assert w.cal.flip == 0
  w.link()
  assert w.cal.flip == 1 and w.d.stats["assumptionsChanged"] == 1
  first = w.cal
  w.link(1, cameras=PLAIN).link(3)                              # one message that says otherwise
  w.link(1, cameras=None).link(1, applied=None).link(2)         # and messages that say nothing
  assert w.cal is first and w.d.stats["assumptionsChanged"] == 1
  w.link(2, cameras=PLAIN)
  assert w.cal.flip == 0 and w.d.stats["assumptionsChanged"] == 2


def test_the_record_is_read_through_the_file_the_preference_names(tmp_path):
  put(tmp_path, odd_document())
  w = World(tmp_path).link(3)
  assert w.cal.flip == 1 and true_axes(w) and [c.width for c in w.cal.lenses] == [1600, 1600]
  assert w.cal.basis == record.from_calibration(w.d.record_files["P0"][1], 1, {})[0].basis() != 0
  assert w.refused() == {} and w.lines == []


@pytest.mark.parametrize("content, why", [("missing", None), ("", "unreadable"), ("{", "unreadable"), ("directory", "unreadable"),
                                          ("oversized", "unreadable"), ("deep", "unreadable"), ("other serial", "unreadable"),
                                          ("example", "unreadable")])
def test_a_file_that_cannot_be_used_is_refused_once_and_the_daemon_goes_on(tmp_path, content, why):
  path = tmp_path / NAME
  if content == "directory":
    path.mkdir()
  elif content == "oversized":
    put(tmp_path, json.dumps(odd_document()) + " " * 100_000)
  elif content == "deep":
    put(tmp_path, "[" * 50_000)
  elif content == "other serial":
    put(tmp_path, odd_document(serial="P9"))
  elif content == "example":
    put(tmp_path, odd_document() | {"provenance": "example"})
  elif content != "missing":
    put(tmp_path, content)
  w = World(tmp_path).link(3)
  for _ in range(3):
    w.poll()
  assert built_in(w) and w.cal.flip == 1
  assert w.refused() == ({why: 1} if why else {})
  assert len(w.lines) == (1 if why else 0)
  assert w.d.step_pods(w.t).pods[0].serial == "P0"


def test_a_broken_block_is_counted_and_logged_once_with_nothing_from_the_file(tmp_path):
  doc = odd_document()
  doc["podRecord"]["calFieldDeg"] = 12.5
  put(tmp_path, doc)
  w = World(tmp_path).link(5)
  w.poll().poll()
  assert built_in(w) and w.refused() == {"calFieldDeg": 1}
  assert w.lines == ["podcalibd: record of the pod in slot 0 refused (calFieldDeg): using the built-in values"]


def test_a_file_that_contradicts_the_pods_camera_order_is_refused(tmp_path):
  put(tmp_path, odd_document(flip=0))
  w = World(tmp_path).link(4)
  assert w.cal.flip == 1 and built_in(w) and w.refused() == {"order": 1}


def test_no_refusal_is_reported_before_the_pod_has_said_its_camera_order(tmp_path):
  put(tmp_path, odd_document())
  w = World(tmp_path).link(3, applied=None)                     # as a recording starts: no valid configuration yet
  assert w.refused() == {} and w.lines == []
  w.link(3)
  assert true_axes(w) and w.refused() == {} and w.lines == []


def test_a_file_replaced_while_running_is_read_again(tmp_path):
  w = World(tmp_path).link(3)
  assert built_in(w)
  put(tmp_path, odd_document())
  w.poll()
  assert true_axes(w) and w.cal.flip == 1
  cal = w.cal
  w.poll()
  assert w.cal is cal                                           # unchanged file: nothing is rebuilt
  put(tmp_path, "{")
  w.poll()
  assert built_in(w) and w.refused() == {"unreadable": 1}
  os.remove(tmp_path / NAME)
  w.poll()
  assert built_in(w) and w.refused() == {"unreadable": 1}


def test_the_reader_opens_a_file_only_when_it_has_changed(tmp_path):
  put(tmp_path, odd_document())
  read = podcalibd.file_record_reader(str(tmp_path))
  stamp, cal, why = read(NAME, "P0", None)
  assert cal.pod_record is not None and why == ""
  assert read(NAME, "P0", stamp) is None
  put(tmp_path, odd_document())                                 # the same content written anew is another file
  assert read(NAME, "P0", stamp) is not None
  os.remove(tmp_path / NAME)
  stamp, cal, why = read(NAME, "P0", stamp)
  assert cal is None and why == "" and read(NAME, "P0", stamp) is None


def test_a_reader_that_raises_is_no_record(tmp_path):
  def broken(name, serial, stamp):
    raise MemoryError
  d = u.new_daemon(read_prefs=listed, read_record=broken)
  for i in range(3):
    d.ingest(d.on_link_state, u.link_msg([{"serial": "P0", "applied": 1, "cameras": PLAIN}]), u.T0 + i * S)
  assert d.pods["P0"].cal.lenses is None and d.stats["recordRefused:unreadable"] == 1


# ======================================================================================== whole drives
def drive(folder, side, doc, spec=None, flip=odd.FLIP, params=None, **daemon_kw):
  """the odd pod of the simulator through the daemon -> (steps, daemon)"""
  if doc is not None:
    put(folder, doc)
  truth, why = record.from_calibration(calibration.parse(odd_document(side=side)), odd.FLIP, {})
  assert not why
  log, serials = u.record(odd.scenario(side, spec), cal_args=truth.calibrator_args())     # the same sensor input, whatever the daemon knows
  assert any(ev[0] == "lanes" for ev in log)
  cameras = FLIPPED if flip ^ (side == "right") else PLAIN
  d = u.new_daemon(params=params, read_prefs=lambda: listed(side), t0=0, **daemon_kw)
  return u.replay_daemon(log, serials, daemon=d, link_fields={"P0": {"applied": 1 if side == "left" else 2, "cameras": cameras}})


@functools.cache
def learned(side):
  import tempfile
  with tempfile.TemporaryDirectory() as folder:
    steps, d = drive(folder, side, odd_document(side=side), read_record=podcalibd.file_record_reader(folder))
    d.shutdown(u.ns_of(steps[-1][0]))
    return steps, d, d.params.values["SidePodCalibration"], odd_document(side=side)


@pytest.mark.parametrize("side", ["left", "right"])
def test_the_odd_pod_with_its_record_calibrates_through_the_daemon(side):
  steps, d, stored, _ = learned(side)
  p = steps[-1][1]["P0"]
  assert p.status.name == "calibrated" and p.side == side and min(c.trustedRangeM for c in p.cameras) > 0
  world = ps.World(odd.scenario(side))
  spec = odd.spec(side)
  for cam in p.cameras:
    true = world.r_vb(spec, steps[-1][0]) @ ps.camera_axes(np.radians(45.0 if cam.physical ^ odd.FLIP == 0 else 135.0), np.radians(30.0))
    published = np.array(cam.vehicleFromCamera).reshape(3, 3)
    assert all(np.degrees(np.arccos(min(1.0, float(published[:, a] @ true[:, a])))) < 3.0 for a in range(3))
  records, why = store.loads(stored)
  assert not why and records["P0"].basis != 0


def test_the_odd_pod_without_a_record_never_calibrates_through_the_daemon(tmp_path):
  steps, _ = drive(tmp_path, "left", None, read_record=podcalibd.file_record_reader(str(tmp_path)))
  assert all(o["P0"].status.name != "calibrated" and c.trustedRangeM == 0 for _, o in steps for c in o["P0"].cameras)


def restart(tmp_path, stored, doc, cameras=FLIPPED):
  """a new daemon over the stored calibration"""
  if doc is None:
    (tmp_path / NAME).unlink(missing_ok=True)
  else:
    put(tmp_path, doc)
  w = World(tmp_path, params=u.FakeParams(SidePodCalibration=stored)).link(4, cameras=cameras)
  return w


def test_a_stored_calibration_is_kept_under_the_same_assumptions_and_dropped_under_others(tmp_path):
  _, _, stored, doc = learned("left")
  same = restart(tmp_path, stored, doc)
  assert "storeVoidBasis" not in same.d.stats and "storeVoidFactory" not in same.d.stats and same.cal.recal
  for other, cameras in ((None, FLIPPED),                       # the record removed
                         (doc | {"podRecord": doc["podRecord"] | {"calFieldDeg": 60.0}}, FLIPPED),        # another record
                         (doc, PLAIN)):                         # the pod announces the other camera order
    w = restart(tmp_path, stored, other, cameras)
    assert w.d.stats.get("storeVoidBasis", 0) >= 1 and "storeVoidFactory" not in w.d.stats and not w.cal.recal


def test_a_calibration_stored_without_a_record_is_dropped_when_one_appears(tmp_path):
  old = store.dumps([replace(store.loads(learned("left")[2])[0]["P0"], basis=0)])
  w = restart(tmp_path, old, odd_document())
  assert w.d.stats["storeVoidBasis"] >= 1 and not w.cal.recal


@pytest.mark.parametrize("side", ["left", "right"])
def test_a_pod_with_nothing_special_is_published_and_stored_byte_for_byte_with_or_without_the_reader(tmp_path, side):
  scn = ps.Scenario(profile="town", duration_s=odd.DRIVE_S, seed=3, pods=(ps.PodSpec("P0", side, dev_deg=odd.DEV_DEG),))
  log, serials = u.record(scn)
  log = [ev for ev in log if ev[0] != "applied"]        # the pod is configured throughout: its positions and its side stay consistent
  # as today's pod program announces: camera 0 is forward on a left pod and rear on a right one
  link = {"applied": 1 if side == "left" else 2, "cameras": [(0, "forward" if side == "left" else "rear", 1280, 720),
                                                            (1, "rear" if side == "left" else "forward", 1280, 720)]}
  doc = example_document("P0", side, provenance="measured")               # a file as they are today: no record block

  def run(reader, document=None):
    if document is not None:
      put(tmp_path, document)
    lines = []
    d = u.new_daemon(read_prefs=lambda: listed(side), t0=0, read_record=reader, log=lines.append)
    steps, d = u.replay_daemon(log, serials, daemon=d, link_fields={"P0": link})
    d.shutdown(u.ns_of(steps[-1][0]))
    assert "assumptionsChanged" not in d.stats
    return repr(steps), d.params.puts, d.stats, lines

  today = run(None)
  assert "calibrated" in today[0] and today[1]
  assert run(podcalibd.file_record_reader(str(tmp_path))) == today           # no file
  assert run(podcalibd.file_record_reader(str(tmp_path)), doc) == today      # a file without the block


pytestmark = pytest.mark.montecarlo
