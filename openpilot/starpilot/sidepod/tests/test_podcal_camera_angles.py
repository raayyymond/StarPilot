"""Measured camera angles (`podRecord.camerasInBody`): what is accepted, what is refused and how, and that the calibrator takes the camera
angles from one place.  All angles here are invented round numbers."""
import copy
import ast
import functools
import inspect
import json
import math
from pathlib import Path
from dataclasses import replace

import numpy as np
import pytest

from openpilot.cereal import custom
from openpilot.starpilot.sidepod import calibration, podcalibd
from openpilot.starpilot.sidepod.podcal import facade, msg as pm, record, rot
from openpilot.starpilot.sidepod.podcal.frames import body_from_camera
from openpilot.starpilot.sidepod.preferences import PodEntry, Preferences
from openpilot.starpilot.sidepod.tests import podcal_odd as odd
from openpilot.starpilot.sidepod.tests import podcalibd_util as u
from openpilot.starpilot.sidepod.tests import test_podcalibd_record as R
from openpilot.starpilot.sidepod.tests.test_podcal_record import odd_document

D = math.pi / 180.0
DESIGN, MEASURED, REFUSED = (False, False), (True, False), (False, True)     # (cameraAnglesMeasured, cameraAnglesRefused)
OFF = ((1.25, -0.75, 0.5), (-0.5, 1.5, -1.25))     # lean, pitch, heading of wire camera 0 / 1 against the drawing, deg
SIDES = ["left", "right"]


@pytest.fixture(autouse=True)
def switched_on(request, monkeypatch):
  """Not a product setting: the product runs with record.USE_MEASURED_CAMERA_ANGLES off.  Every test here runs with it on, except those named
  `test_switched_off_...` / `test_the_switch_is_off_...`."""
  if not request.node.name.startswith(("test_switched_off_", "test_the_switch_is_off_")):
    monkeypatch.setattr(record, "USE_MEASURED_CAMERA_ANGLES", True)


def measured(flip=odd.FLIP, off=OFF):
  """the rotations of wire camera 0 / 1 of a made-up pod whose cameras sit `off` the drawing (turned about the body's axes)"""
  return [rot.from_euler(*(np.array(off[cam]) * D)) @ body_from_camera(cam ^ flip) for cam in (0, 1)]


def document(side="left", flip=odd.FLIP, off=OFF, sigmas=True, serial="P0"):
  doc = odd_document(serial, side, flip=flip)
  if sigmas:
    doc["podRecord"] |= {"lensSigmaDeg": 0.3, "cameraAngleSigmaDeg": 0.4}
  doc["podRecord"]["camerasInBody"] = {
    "version": 1, "method": "floorMarks", "bodyFromCamera": [[float(x) for x in r.ravel()] for r in measured(flip, off)],
    "relativeSigmaDeg": [0.2, 0.2, 0.2], "sensorSigmaDeg": [0.3, 0.3, 1.0],
    "lensDigest": calibration.lens_digest([c["lens"] for c in doc["cameras"]]), "measuredUtc": "2000-01-01T00:00:00Z"}
  return doc


def without(doc):
  doc = copy.deepcopy(doc)
  doc["podRecord"].pop("camerasInBody")
  return doc


def assumed(doc, flip=odd.FLIP):
  return record.from_calibration(calibration.parse(doc), flip, {})


# ======================================================================================== a good block
@pytest.mark.parametrize("side", SIDES)
@pytest.mark.parametrize("flip", [0, 1])
def test_a_good_block_gives_the_measured_angle_of_each_body_slot(side, flip):
  got, why = assumed(document(side, flip), flip)
  assert why == "" and got.angles_refused == ""
  for wire, want in enumerate(measured(flip)):                 # the file lists wire cameras, the calibrator counts body slots
    np.testing.assert_allclose(np.array(got.body_from_cameras[wire ^ flip]).reshape(3, 3), want, atol=1e-9)
  plain = assumed(without(document(side, flip)), flip)[0]
  assert got.optics_sigma_deg == plain.optics_sigma_deg == pytest.approx(0.5)     # the stated error is the file's, as without the block
  assert got.basis() != plain.basis() != 0 and got.lenses == plain.lenses and got.body_from_imu == plain.body_from_imu


def test_the_basis_changes_with_any_measured_angle():
  a = assumed(document())[0].basis()
  assert assumed(document(off=(OFF[0], (-0.5, 1.5, -1.0))))[0].basis() != a
  only = record.Assumptions(body_from_cameras=tuple(tuple(body_from_camera(s).ravel()) for s in (0, 1)))
  assert only.basis() != 0 and record.Assumptions().basis() == 0


def test_the_basis_covers_both_cameras():
  def turned(cam):
    return tuple(tuple((rot.from_euler(0.0, 0.01 if s == cam else 0.0, 0.0) * rot(body_from_camera(s))).ravel()) for s in (0, 1))
  drawn, first, second = (record.Assumptions(body_from_cameras=turned(cam)).basis() for cam in (None, 0, 1))
  assert len({drawn, first, second}) == 3


def test_without_a_block_nothing_is_new():
  got = assumed(without(document()))[0]
  assert got.body_from_cameras is None and got.angles_refused == ""
  assert set(got.calibrator_args()) == {"body_from_imu", "lenses", "flip", "basis", "optics_sigma_deg"}
  cal = facade.PodCalibrator("P0", **got.calibrator_args())
  assert cal.body_from_cameras is None and not cal.angles_refused
  for slot in (0, 1):
    assert np.array_equal(cal._r_bc(slot), body_from_camera(slot))
  assert calibration.parse(without(document())).states_camera_angles is False


# ======================================================================================== every refusal
def block(d):
  return d["podRecord"]["camerasInBody"]


def lens_digest_one_digit(d):
  digest = block(d)["lensDigest"]
  block(d)["lensDigest"] = ("0" if digest[0] != "0" else "1") + digest[1:]


def lens_changed(d):
  d["cameras"][1]["lens"]["cx"] += 1.0


def swapped(d):
  block(d)["bodyFromCamera"].reverse()


def transposed(d):
  block(d)["bodyFromCamera"] = [[float(x) for x in np.array(m).reshape(3, 3).T.ravel()] for m in block(d)["bodyFromCamera"]]


def mirrored(d):
  block(d)["bodyFromCamera"][0][0:3] = [-x for x in block(d)["bodyFromCamera"][0][0:3]]


def scaled(d):
  block(d)["bodyFromCamera"][1] = [1.01 * x for x in block(d)["bodyFromCamera"][1]]


def one_axis_far(axis):
  def f(d):
    off = [0.0, 0.0, 0.0]
    off[axis] = 3.2
    block(d)["bodyFromCamera"] = [[float(x) for x in r.ravel()] for r in measured(off=(off, (0.0, 0.0, 0.0)))]
  return f


def apart(d):
  block(d)["bodyFromCamera"] = [[float(x) for x in r.ravel()] for r in measured(off=((0.0, 0.0, 1.8), (0.0, 0.0, -1.8)))]


def put_in(key, value):
  def f(d):
    block(d)[key] = value
  return f


def drop(key):
  def f(d):
    del block(d)[key]
  return f


def not_a_dict(d):
  d["podRecord"]["camerasInBody"] = None


BROKEN = [(lens_digest_one_digit, "lensDigest"), (lens_changed, "lensDigest"), (swapped, "design"), (transposed, "design"), (mirrored, "rotation"),
          (scaled, "rotation"), (one_axis_far(0), "design"), (one_axis_far(1), "design"), (one_axis_far(2), "design"), (apart, "pair"),
          (put_in("version", 2), "version"), (put_in("version", True), "version"), (put_in("method", "guessed"), "method"),
          (put_in("measuredUtc", 5), "method"), (put_in("extra", 1), "keys"), (drop("lensDigest"), "keys"), (drop("sensorSigmaDeg"), "keys"),
          (not_a_dict, "keys"), (put_in("relativeSigmaDeg", [0.2, 0.2]), "relativeSigmaDeg"), (put_in("relativeSigmaDeg", [0.0, 0.2, 0.2]), "relativeSigmaDeg"),
          (put_in("sensorSigmaDeg", [0.2, 0.2, 3.5]), "sensorSigmaDeg"), (put_in("sensorSigmaDeg", "0.2"), "sensorSigmaDeg"),
          (put_in("bodyFromCamera", [[1.0] * 9]), "bodyFromCamera"), (put_in("bodyFromCamera", [[float("nan")] * 9] * 2), "bodyFromCamera"),
          (put_in("bodyFromCamera", [[10 ** 400] * 9] * 2), "bodyFromCamera"), (put_in("bodyFromCamera", [[[1]] * 9] * 2), "bodyFromCamera"),
          (put_in("method", ["floorMarks"]), "method")]


@pytest.mark.parametrize("side", SIDES)
@pytest.mark.parametrize("breaker, why", BROKEN)
def test_a_broken_block_is_refused_alone_and_the_error_is_larger(side, breaker, why):
  doc = document(side)
  breaker(doc)
  cal = calibration.parse(doc)
  assert cal.pod_record_error == "" and cal.pod_record.camera_angles is None and cal.pod_record.camera_angles_error == why
  got, record_why = record.from_calibration(cal, odd.FLIP, {})
  plain = record.from_calibration(calibration.parse(without(doc)), odd.FLIP, {})[0]
  assert record_why == "" and got.angles_refused == why and got.body_from_cameras is None
  assert got.lenses == plain.lenses and got.body_from_imu == plain.body_from_imu and got.basis() == plain.basis()
  assert got.optics_sigma_deg == pytest.approx(math.hypot(0.3, record.DESIGN_ANGLE_SIGMA_DEG)) and got.optics_sigma_deg > plain.optics_sigma_deg
  cal = facade.PodCalibrator("P0", **got.calibrator_args())
  assert cal.angles_refused and cal.body_from_cameras is None


def test_the_refused_error_never_goes_below_the_files_and_covers_a_file_that_states_none():
  doc = document()
  doc["podRecord"]["cameraAngleSigmaDeg"] = 2.5
  block(doc)["version"] = 2
  assert assumed(doc)[0].optics_sigma_deg == pytest.approx(math.hypot(0.3, 2.5))
  doc = document(sigmas=False)
  block(doc)["version"] = 2
  assert assumed(doc)[0].optics_sigma_deg == pytest.approx(record.DESIGN_ANGLE_SIGMA_DEG)
  assert assumed(without(doc))[0].optics_sigma_deg is None and assumed(document(sigmas=False))[0].optics_sigma_deg is None


@pytest.mark.parametrize("make, why", [(lambda d: d["podRecord"].update(calFieldDeg=10.0), "calFieldDeg"), (None, "size"), (None, "order")])
def test_a_refused_record_takes_the_measured_angles_with_it(make, why):
  doc = document()
  sizes, flip = {}, odd.FLIP
  if make:
    make(doc)
  elif why == "size":
    sizes = {0: (640, 480)}
  else:
    flip = 1 - odd.FLIP
  got, said = record.from_calibration(calibration.parse(doc), flip, sizes)
  assert said == why and got.body_from_cameras is None and got.angles_refused == "record" and got.optics_sigma_deg == record.DESIGN_ANGLE_SIGMA_DEG
  assert got.basis() == record.Assumptions(flip=flip).basis()


# ======================================================================================== the daemon
@pytest.mark.parametrize("side", SIDES)
def test_the_daemon_says_where_the_angles_come_from(tmp_path, side):
  def said(doc):
    R.put(tmp_path, doc)
    w = R.World(tmp_path, side).link(3, applied=1 if side == "left" else 2, cameras=R.FLIPPED if side == "left" else R.PLAIN)
    pod = w.d.build(w.t).podCalibration.pods[0]
    return w, (bool(pod.cameraAnglesMeasured), bool(pod.cameraAnglesRefused))
  assert said(without(document(side)))[1] == DESIGN
  w, got = said(document(side))
  assert got == MEASURED and not [x for x in w.lines if "camera angles" in x]
  doc = document(side)
  lens_digest_one_digit(doc)
  w, got = said(doc)
  w.link(5, applied=1 if side == "left" else 2, cameras=R.FLIPPED if side == "left" else R.PLAIN)
  assert got == REFUSED and w.d.stats["cameraAnglesRefused:lensDigest"] == 1 and not w.refused() and w.cal.lenses is not None
  lines = [x for x in w.lines if "camera angles" in x]
  assert lines == ["podcalibd: measured camera angles of the pod in slot 0 refused (lensDigest): using the drawing's angles, with a larger stated error"]


def test_two_pods_keep_their_own_angles(tmp_path):
  left, right = document("left", serial="P0"), document("right", serial="P1", off=((-1.0, 0.25, -0.25), (0.75, -1.0, 1.0)))
  R.put(tmp_path, left, "P0.json")
  R.put(tmp_path, right, "P1.json")
  prefs = Preferences(enabled=True, pods=(("P0", PodEntry("left", "P0.json")), ("P1", PodEntry("right", "P1.json"))))
  d = u.new_daemon(read_prefs=lambda: prefs, read_record=podcalibd.file_record_reader(str(tmp_path)))
  pods = [{"serial": "P0", "slot": 0, "applied": 1, "cameras": R.FLIPPED}, {"serial": "P1", "slot": 1, "applied": 2, "cameras": R.PLAIN}]
  t = u.T0
  for _ in range(4):
    t += R.S // 2
    d.ingest(d.on_link_state, u.link_msg(pods), t)
  for serial, doc in (("P0", left), ("P1", right)):
    want = [np.array(m).reshape(3, 3) for m in block(doc)["bodyFromCamera"]]
    for wire in (0, 1):
      np.testing.assert_allclose(d.pods[serial].cal._r_bc(wire ^ odd.FLIP), want[wire], atol=1e-9)
  d.build(t)


def test_every_camera_angle_the_calibrator_uses_comes_from_one_function():
  source = inspect.getsource(facade)
  assert source.count("self._r_bc(") == 7 and source.count("frames.body_from_camera(") == 1
  assert source.count("body_from_camera(slot)") == 1


# ======================================================================================== whole drives
@functools.cache
def driven(side, kind, folder, used=True):
  doc = {"none": without(document(side)), "drawing": document(side, off=((0.0, 0.0, 0.0), (0.0, 0.0, 0.0))), "measured": document(side)}[kind]
  steps, d = R.drive(folder, side, doc, read_record=podcalibd.file_record_reader(folder))
  return steps[-1][1]["P0"]


@pytest.fixture(scope="module")
def folder(tmp_path_factory):
  return str(tmp_path_factory.mktemp("angles"))


def angles(pod):
  return (pod.cameraAnglesMeasured, pod.cameraAnglesRefused)


def between(pod):
  """camera 0 -> camera 1 by wire number: independent of how the pod sits on the car"""
  r = {c.physical: np.array(c.vehicleFromCamera).reshape(3, 3) for c in pod.cameras}
  return r[0].T @ r[1]


@pytest.mark.parametrize("side", SIDES)
def test_the_published_cameras_carry_the_measured_angles(side, folder):
  none, drawing, got = (driven(side, kind, folder) for kind in ("none", "drawing", "measured"))
  m = measured()
  assert got.status == pm.Status.calibrated and angles(got) == MEASURED and angles(none) == DESIGN
  np.testing.assert_allclose(between(got), m[0].T @ m[1], atol=1e-6)
  want = [body_from_camera(wire ^ odd.FLIP) for wire in (0, 1)]
  np.testing.assert_allclose(between(none), want[0].T @ want[1], atol=1e-6)
  assert np.abs(between(got) - between(none)).max() > 0.01
  # a block that states the drawing's angles changes the label and nothing else that matters
  for a, b in zip(none.cameras, drawing.cameras, strict=True):
    np.testing.assert_allclose(a.vehicleFromCamera, b.vehicleFromCamera, atol=1e-6)
    assert a.rpyStd == pytest.approx(b.rpyStd, abs=1e-6)


# ======================================================================================== the message
def test_the_message_round_trip_and_the_default():
  pod = podcalibd.safe_pod("P0", 0, True)
  assert angles(pod) == DESIGN and podcalibd.validate_pod(pod) == ""
  for measured_, refused in (DESIGN, MEASURED, REFUSED):
    b = custom.PodCalibration.new_message()
    podcalibd.fill_message(b, pm.PodCalibration(pods=[replace(pod, cameraAnglesMeasured=measured_, cameraAnglesRefused=refused)]))
    with custom.PodCalibration.from_bytes(b.to_bytes()) as r:
      assert angles(podcalibd.read_message(r).pods[0]) == (measured_, refused)
  assert podcalibd.validate_pod(replace(pod, cameraAnglesMeasured=True, cameraAnglesRefused=True)) == "cameraAngles"
  assert podcalibd.validate_pod(replace(pod, cameraAnglesMeasured=1)) == "cameraAngles"


def test_the_two_bits_cost_no_bytes():
  """both are in the padding of `Pod`: 6 data words, as before them"""
  assert custom.PodCalibration.Pod.schema.node.struct.dataWordCount == 6


def test_a_file_that_cannot_be_parsed_does_not_raise(tmp_path):
  doc = document()
  text = json.dumps(doc).replace('"floorMarks"', "[" * 40 + "]" * 40)
  (tmp_path / "P0.json").write_text(text)
  assert calibration.load("P0.json", "P0", str(tmp_path)) is None


# ======================================================================================== the switch (off in the product)
def test_the_switch_is_off_and_no_product_code_sets_it():
  assert record.USE_MEASURED_CAMERA_ANGLES is False
  root = Path(__file__).resolve().parents[4]                  # the tree: openpilot/starpilot/sidepod/tests/<this file>
  assert (root / "tools" / "release").is_dir()
  files = [p for top in ("openpilot", "tools", "scripts") for p in (root / top).rglob("*.py") if "tests" not in p.parts]
  naming, setting = [], []
  for p in files:
    try:
      text = p.read_text(errors="replace")
    except OSError:
      continue
    if "USE_MEASURED_CAMERA_ANGLES" not in text:
      continue
    naming.append(p.name)
    for node in ast.walk(ast.parse(text)):
      targets = node.targets if isinstance(node, ast.Assign) else [node.target] if isinstance(node, (ast.AnnAssign, ast.AugAssign)) else []
      setting += [(p.name, ast.unparse(node)) for t in targets if "USE_MEASURED_CAMERA_ANGLES" in ast.unparse(t)]
      if isinstance(node, ast.Call) and any(isinstance(a, ast.Constant) and a.value == "USE_MEASURED_CAMERA_ANGLES" for a in node.args):
        setting.append((p.name, ast.unparse(node)))
  assert naming == ["record.py"] and setting == [("record.py", "USE_MEASURED_CAMERA_ANGLES = False")]


@pytest.mark.parametrize("side", SIDES)
@pytest.mark.parametrize("flip", [0, 1])
def test_switched_off_a_good_block_changes_nothing_the_calibrator_is_told(side, flip):
  with_block, plain_doc = document(side, flip), without(document(side, flip))
  got, why = assumed(with_block, flip)
  plain = assumed(plain_doc, flip)[0]
  assert why == "" and got == plain and got.angles_not_used and not plain.angles_not_used and got.basis() == plain.basis()
  args, want = got.calibrator_args(), plain.calibrator_args()
  assert set(args) == set(want) == {"body_from_imu", "lenses", "flip", "basis", "optics_sigma_deg"}
  assert args["optics_sigma_deg"] == want["optics_sigma_deg"]
  cal = facade.PodCalibrator("P0", **args)
  for slot in (0, 1):
    assert np.array_equal(cal._r_bc(slot), body_from_camera(slot))
  assert calibration.parse(with_block).pod_record.camera_angles is not None          # parsed and kept all the same


@pytest.mark.parametrize("sigmas", [True, False])
def test_switched_off_a_refused_record_with_a_good_block_is_as_without_it(sigmas):
  doc = document(sigmas=sigmas)
  for flip, sizes in ((1 - odd.FLIP, {}), (odd.FLIP, {0: (640, 480)})):
    got = record.from_calibration(calibration.parse(doc), flip, sizes)
    assert got == record.from_calibration(calibration.parse(without(doc)), flip, sizes) and got[0].optics_sigma_deg is None


def test_switched_off_a_bad_block_is_still_refused_with_the_larger_error():
  doc = document()
  lens_digest_one_digit(doc)
  for flip, said in ((odd.FLIP, "lensDigest"), (1 - odd.FLIP, "record")):
    got = assumed(doc, flip)[0]
    assert got.angles_refused == said and not got.angles_not_used and got.optics_sigma_deg >= record.DESIGN_ANGLE_SIGMA_DEG
    assert facade.PodCalibrator("P0", **got.calibrator_args()).angles_refused


@pytest.mark.parametrize("side", SIDES)
def test_switched_off_the_daemon_says_it_once_and_publishes_as_without_the_block(tmp_path, side):
  link = {"applied": 1 if side == "left" else 2, "cameras": R.FLIPPED if side == "left" else R.PLAIN}
  def run(doc):
    R.put(tmp_path, doc)
    w = R.World(tmp_path, side).link(8, **link)
    m = w.d.build(w.t)
    m.logMonoTime = 0                                      # the envelope's wall clock stamp
    return w, m.to_bytes()
  w, got = run(document(side))
  plain, want = run(without(document(side)))
  assert got == want and w.d.stats.pop("cameraAnglesPresentNotUsed") == 1 and w.d.stats == plain.d.stats
  lines = [x for x in w.lines if "cameraAngles" in x]
  assert lines == ["podcalibd: cameraAnglesPresentNotUsed: the file of the pod in slot 0 has measured camera angles; using the drawing's angles"]
  assert not [x for x in plain.lines if "cameraAngles" in x]


@pytest.mark.parametrize("side", SIDES)
def test_switched_off_a_whole_drive_is_published_as_without_the_block(side, folder):
  none, got = (driven(side, kind, folder, used=False) for kind in ("none", "measured"))
  assert got.status == pm.Status.calibrated and angles(got) == DESIGN and repr(got) == repr(none)     # repr: a NaN field is not == itself
