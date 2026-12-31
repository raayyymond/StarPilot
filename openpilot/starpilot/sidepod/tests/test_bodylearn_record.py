"""The private outline file and `validate`."""
import copy
from dataclasses import replace
import json
import math
import os
import zlib

import numpy as np
import pytest

from openpilot.starpilot.sidepod.bodylearn import record
from openpilot.starpilot.sidepod.bodylearn.cut import allowed_mask, cut_mask
from openpilot.starpilot.sidepod.bodylearn.learner import Prior
from openpilot.starpilot.sidepod.bodylearn.params import PARAMS
from openpilot.starpilot.sidepod.podcal import fusion as fu, msg, rot
from openpilot.starpilot.sidepod.tests import bodylearn_scene as S

D = math.pi / 180

# The agreed refusal numbers, written down a second time on purpose: `params.py` holds the values in use, and these tests fail when one of
# them moves either way.  A deliberate change is that value in `params.py` and its line here; nothing else in the tests needs to follow.
AGREED = {"gate_roll_std_deg": 2.25, "gate_pitch_std_deg": 2.25, "gate_yaw_std_deg": 2.0,      # stated angle error, one standard deviation
          "max_outside_deg": 2.0,      # a stored outline with a road row farther outside the body plane is refused
          "max_turn_deg": 1.0,         # angles now against those the outline was learned with
          "ceiling_margin": 1.2}       # each ceiling at least this many times the calibrator's floor


def columns_of(model, side):
  """a made-up learned line: a little inside the body plane."""
  prior = Prior(model, side)
  step = 6 if prior.car_right else -6
  return [int(x) for x in np.clip(np.round(prior.plane if prior.car_right else 479 - prior.plane) + step, 0, 479)]


def camera(role="front", side="left"):
  m = S.model(role, side)
  return {"role": role, "width": 1920, "height": 1080, "rotation": [float(x) for x in m.rotation().ravel()], "columns": columns_of(m, side),
          "evidence": {"pictures": 100, "metres": 1500.0, "stretches": 4, "half90": 4.0, "halfMax": 8.0, "support": 0.9, "share": 0.25}}


def pod(serial="SYNTH1", side="left", roles=("front", "rear")):
  return {"serial": serial, "factoryCrc": 1234, "basis": 5, "side": side, "car": "MADE_UP_CAR", "redo": 2, "seat": 99,
          "cams": [camera(r, side) for r in roles]}


def context(**kw):
  base = dict(serial="SYNTH1", factory_crc=1234, basis=5, side="left", side_confirmed=True, status="calibrated", car="MADE_UP_CAR", redo=2,
              seat=99, model=S.model(), rpy_std_deg=(0.5, 0.5, 0.5), disturbed=False, mount_band=0,
              sources_disagree=False, height_suspect=False)
  return record.Context(**{**base, **kw})


def signed(doc):
  """the bytes of a document with a correct checksum, whatever it holds."""
  body = {"version": doc["version"], "pods": doc["pods"]}
  canon = lambda o: json.dumps(o, sort_keys=True, separators=(",", ":"))
  return canon({**doc, "crc": zlib.crc32(canon(body).encode())}).encode()


def document():
  return json.loads(record.dumps([pod(), pod("SYNTH2", "right", ("rear",))]))


def test_28_round_trip(tmp_path):
  entries = [pod(), pod("SYNTH2", "right", ("rear",))]
  got, reason = record.loads(record.dumps(entries))
  assert reason == "" and got == entries
  path = str(tmp_path / "outline.json")
  record.write(path, entries)
  assert record.read(path) == (entries, "")
  assert os.stat(path).st_mode & 0o777 == 0o600 and os.listdir(tmp_path) == ["outline.json"]
  assert len(record.dumps([pod(f"S{i}") for i in range(8)])) <= record.MAX_BYTES
  for bad in ([pod(f"S{i}") for i in range(9)], [pod(), pod()], [pod(roles=("front", "front"))], [pod(roles=())]):
    with pytest.raises(ValueError):
      record.dumps(bad)


def places(node, path=()):
  """every dict key and the first element of every list, as (path, value)."""
  if isinstance(node, dict):
    for k, v in node.items():
      yield (*path, k), v
      yield from places(v, (*path, k))
  elif isinstance(node, list) and node:
    yield (*path, 0), node[0]
    yield from places(node[0], (*path, 0))


def changed(doc, path, value=None, delete=False, add=False):
  doc = copy.deepcopy(doc)
  node = doc
  for k in path[:-1]:
    node = node[k]
  if delete:
    del node[path[-1]]
  elif add:
    node[path[-1]]["extra"] = 1
  else:
    node[path[-1]] = value
  return doc


def test_29_every_defect_refuses_the_whole_file():
  doc = document()
  assert record.loads(signed(doc))[1] == ""
  tried = 0

  def refused(d, what):
    nonlocal tried
    tried += 1
    try:
      raw = signed(d)
    except KeyError:                                          # version or pods itself is gone
      raw = json.dumps(d, sort_keys=True, separators=(",", ":")).encode()
    got, reason = record.loads(raw)
    assert got == [] and reason, what

  for path, value in places(doc):
    if path[0] == "crc":
      continue
    wrong = [None, True]
    wrong.append(5 if isinstance(value, str) else "5")
    wrong.append({} if isinstance(value, list) else [])
    if type(value) in (int, float):
      wrong += [float("nan"), float("inf"), 2 ** 40, -(2 ** 40), 10 ** 400]
    if isinstance(value, str):
      wrong.append("x" * 500)
    for w in wrong:
      refused(changed(doc, path, w), (path, w))
    if isinstance(path[-1], str):
      refused(changed(doc, path, delete=True), (path, "missing"))
    if isinstance(value, dict):
      refused(changed(doc, path, add=True), (path, "extra"))
  assert tried > 200
  refused({**doc, "extra": 1}, "extra at the top")
  cam = ("pods", 0, "cams", 0)
  refused(changed(doc, (*cam, "columns", 5), 480), "column outside")
  refused(changed(doc, (*cam, "columns"), doc["pods"][0]["cams"][0]["columns"][:-1]), "one column short")
  refused(changed(doc, (*cam, "rotation", 0), 0.5), "not a rotation")
  refused(changed(doc, (*cam, "height"), 1280), "columns for another height")
  refused(changed(doc, (*cam, "width"), 1922), "not whole cells")


def test_29b_damaged_bytes():
  raw = record.dumps([pod()])
  for n in range(0, len(raw), 10):
    assert record.loads(raw[:n])[0] == []
  for i in range(0, len(raw), 7):
    for bit in range(8):
      b = bytearray(raw)
      b[i] ^= 1 << bit
      got, reason = record.loads(bytes(b))
      assert got == [] and reason, (i, bit)
  for bad in (b"", b"{}", b"[]", b"null", b"[" * 60000, b'{"a":' * 10000, b"x" * 70000, "text", None):
    got, reason = record.loads(bad)
    assert got == [] and reason


def test_29c_a_stale_checksum_is_refused():
  doc = document()
  doc["pods"][0]["seat"] += 1
  got, reason = record.loads(json.dumps(doc, sort_keys=True, separators=(",", ":")).encode())
  assert got == [] and reason == "crc"


def test_29c2_only_the_canonical_bytes_are_read():
  raw = record.dumps([pod()])
  doc = json.loads(raw)
  first = raw.index(b'"car"')
  twice = raw[:first] + b'"basis":5,' + raw[first:]            # a repeated key: the same content after parsing
  for other in (json.dumps(doc).encode(), raw + b" ", raw.replace(b"1500.0", b"1.5e3"), twice):
    assert other != raw and record.loads(other) == ([], "not canonical"), other[:80]


def test_29d_what_is_not_a_file(tmp_path):
  assert record.read(str(tmp_path / "none")) == ([], "missing")
  assert record.read(str(tmp_path))[1] == "not a regular file"
  fifo = str(tmp_path / "pipe")
  os.mkfifo(fifo)
  assert record.read(fifo)[1] == "not a regular file"
  big = tmp_path / "big"
  big.write_bytes(b" " * (record.MAX_BYTES + 1))
  assert record.read(str(big)) == ([], "empty or too large")


def test_30_a_crash_before_the_rename_leaves_the_old_file(tmp_path, monkeypatch):
  path = str(tmp_path / "outline.json")
  record.write(path, [pod()])

  def crash(*a):
    raise OSError("power cut")
  monkeypatch.setattr(record.os, "replace", crash)
  with pytest.raises(OSError):
    record.write(path, [pod("SYNTH2")])
  assert record.read(path)[0][0]["serial"] == "SYNTH1" and os.listdir(tmp_path) == ["outline.json"]


def test_31_validate_accepts_the_good_case():
  for side, role in (("left", "front"), ("left", "rear"), ("right", "front"), ("right", "rear")):
    e = pod(side=side)
    oid, reason = record.validate(e, role, context(side=side, model=S.model(role, side)))
    assert reason == "" and oid == record._outline_id(e, role) != 0


def evidence(key, value):
  e = pod()
  e["cams"][0]["evidence"][key] = value
  return e


@pytest.mark.parametrize("change,reason", [
  ({"status": "recalibrating"}, "notCalibrated"), ({"side_confirmed": False}, "sideNotConfirmed"), ({"disturbed": True}, "disturbed"),
  ({"mount_band": 2}, "mountInvalid"), ({"side_confirmed": 1}, "sideNotConfirmed"),
  ({"disturbed": None}, "disturbed"), ({"disturbed": float("nan")}, "disturbed"), ({"disturbed": 0}, "disturbed"),
  ({"mount_band": None}, "mountInvalid"), ({"mount_band": 3}, "mountInvalid"), ({"mount_band": -1}, "mountInvalid"),
  ({"mount_band": False}, "mountInvalid"), ({"mount_band": 1.0}, "mountInvalid"), ({"mount_band": "full"}, "mountInvalid"),
  ({"sources_disagree": True}, "sourcesDisagree"), ({"sources_disagree": None}, "sourcesDisagree"), ({"sources_disagree": 0}, "sourcesDisagree"),
  ({"height_suspect": True}, "heightSuspect"), ({"height_suspect": None}, "heightSuspect"), ({"height_suspect": 0}, "heightSuspect"),
  ({"serial": "OTHER"}, "serial"), ({"factory_crc": 1}, "factory"), ({"basis": 6}, "basis"),
  ({"side": "right"}, "side"), ({"car": "OTHER"}, "car"), ({"redo": 3}, "redo"), ({"seat": 100}, "seat"),
  ({"model": S.model(lines=1280)}, "size"),
  ({"rpy_std_deg": (PARAMS.gate_roll_std_deg + 0.01, 0.5, 0.5)}, "angleError"),
  ({"rpy_std_deg": (0.5, PARAMS.gate_pitch_std_deg + 0.01, 0.5)}, "angleError"),
  ({"rpy_std_deg": (0.5, 0.5, PARAMS.gate_yaw_std_deg + 0.01)}, "angleError"), ({"rpy_std_deg": (float("nan"), 0.5, 0.5)}, "angleError"),
  ({"rpy_std_deg": (0.5, 0.5, -0.1)}, "angleError"), ({"model": S.model(yaw=46.2)}, "turned"),
])
def test_31b_one_reason_per_change(change, reason):
  assert record.validate(pod(), "front", context(**change)) == (0, reason)


def test_31b2_angles_that_are_not_numbers():
  assert record.validate(pod(), "rear", context(model=S.model("rear", yaw=float("nan")))) == (0, "turned")


def test_31c_the_gate_at_its_boundaries():
  at = (PARAMS.gate_roll_std_deg, PARAMS.gate_pitch_std_deg, PARAMS.gate_yaw_std_deg)
  assert record.validate(pod(), "front", context(rpy_std_deg=at))[1] == ""


@pytest.mark.parametrize("key,value", [("pictures", 59), ("metres", 999.0), ("stretches", 2), ("half90", 16.1), ("halfMax", 48.1), ("support", 0.34)])
def test_31d_thin_evidence(key, value):
  assert record.validate(evidence(key, value), "front", context()) == (0, "evidence")


def test_31e_role_share_and_order():
  assert record.validate(pod(roles=("rear",)), "front", context()) == (0, "role")
  assert record.validate(pod(), "front", context(model=S.model("rear"))) == (0, "role")
  e = pod()
  e["cams"][0]["columns"] = [100] * 270                       # covers far more of the picture than our car can; the stored share is not read
  assert record.validate(e, "front", context()) == (0, "share")
  assert record.validate(pod(), "front", context(status="off", seat=0, disturbed=True)) == (0, "notCalibrated")


def test_32_a_small_refinement_keeps_the_entry_and_the_limits_follow():
  e = pod()
  old, new = S.model(), S.model(yaw=45.8)
  e["cams"][0]["columns"] = columns_of(old, "left")
  assert record.validate(e, "front", context(model=new))[1] == ""
  everything = np.zeros(270, int)
  before = cut_mask(everything, old, "left", S.HALF_WIDTH, 0.0)
  after = cut_mask(everything, new, "left", S.HALF_WIDTH, 0.0)
  assert not np.array_equal(before, after)
  prior = Prior(new, "left")
  assert not (after & (prior.a > 1.0)).any() and np.array_equal(after, allowed_mask(new, "left", S.HALF_WIDTH, 0.0))


def test_33_outline_id(monkeypatch):
  e = pod()
  base = record._outline_id(e, "front")
  seen = {base, record._outline_id(e, "rear")}
  assert len(seen) == 2 and 0 not in seen and record._outline_id(pod(roles=("rear",)), "front") == 0
  for key, value in (("serial", "X"), ("factoryCrc", 2), ("basis", 2), ("side", "right"), ("car", "X"), ("redo", 7), ("seat", 7)):
    seen.add(record._outline_id({**e, key: value}, "front"))
  for i in (0, 100, 269):
    c = copy.deepcopy(e)
    c["cams"][0]["columns"][i] += 1
    seen.add(record._outline_id(c, "front"))
  assert len(seen) == 12
  other = copy.deepcopy(e)
  other["cams"][1]["columns"][0] += 1
  assert record._outline_id(other, "front") == base             # per camera
  monkeypatch.setattr(record.zlib, "crc32", lambda *_: 0)
  assert record._outline_id(e, "front") == 1


def test_34_a_stored_bump_is_refused():
  e = pod()
  prior = Prior(S.model(), "left")
  c = np.array(e["cams"][0]["columns"])
  per_deg = 1.0 / np.abs(np.diff(prior.a[150, 300:400])).mean()
  c[150:158] -= int(round(2.5 * per_deg))
  e["cams"][0]["columns"] = [int(x) for x in c]
  assert record.validate(e, "front", context()) == (0, "bump")


def fusion_std(blocks=15, lane_pairs=0, gravity=False, optics=None):
  """the stated angle uncertainty of a real podcal estimate from made-up, noise-free blocks, degrees (roll, pitch, yaw).  `optics`: a
  made-up stated uncertainty of lens and camera angles, root-summed by the estimate into every axis."""
  f = fu.Fusion(optics_sigma_deg=optics)
  for _ in range(blocks):
    f.add_a1(rot.from_euler(0, 0, 0), np.eye(3))
  for _ in range(lane_pairs):
    f.add_pair(np.array([1.0, 0.0, 0.0]), 0.0, np.eye(3))
  est = f.estimate(np.eye(3), g_b=np.array([0.0, 0.0, 1.0]) if gravity else None)
  return tuple(float(x) / D for x in est.sigma)


def test_a_real_fusion_estimate_passes_the_gate():
  """without the gravity source and without lane pairs."""
  std = fusion_std(optics=0.7)
  roll, _, yaw = std
  assert 1.5 < roll <= PARAMS.gate_roll_std_deg and 1.0 < yaw <= PARAMS.gate_yaw_std_deg
  assert record.validate(pod(), "front", context(rpy_std_deg=std))[1] == ""
  assert record.validate(pod(), "front", context(rpy_std_deg=std), replace(PARAMS, gate_roll_std_deg=1.5))[1] == "angleError"
  assert record.validate(pod(), "front", context(rpy_std_deg=std), replace(PARAMS, gate_yaw_std_deg=1.0))[1] == "angleError"
  prior = Prior(S.model(), "left")
  mask = cut_mask(np.array(columns_of(S.model(), "left")), S.model(), "left", S.HALF_WIDTH, max(roll, yaw))
  assert mask.any() and not (mask & (prior.a > 0)).any()       # it cuts our car and nothing outward of the plane


def test_a_single_block_is_refused():
  std = fusion_std(blocks=1, optics=0.7)                       # the preliminary uncertainty, far above any gate
  assert std[0] > PARAMS.gate_roll_std_deg
  assert record.validate(pod(), "front", context(rpy_std_deg=std)) == (0, "angleError")


WIDER = replace(PARAMS, gate_roll_std_deg=PARAMS.gate_roll_std_deg + 1.0, gate_pitch_std_deg=PARAMS.gate_pitch_std_deg + 0.75,
                gate_yaw_std_deg=PARAMS.gate_yaw_std_deg + 1.25)


@pytest.mark.parametrize("params", [PARAMS, WIDER], ids=["as set", "widened"])
@pytest.mark.parametrize("axis,name", [(0, "gate_roll_std_deg"), (1, "gate_pitch_std_deg"), (2, "gate_yaw_std_deg")])
def test_a_stated_error_just_below_a_gate_passes_and_just_above_refuses(axis, name, params):
  """one axis of a real estimate at a time: the stated optics are solved for, so that the estimate itself lands beside the gate, whatever
  number the parameters hold."""
  gate = getattr(params, name)
  low = {"gravity": True, "lane_pairs": 20}
  base, bare = fusion_std(**low), fusion_std(**low)[axis]
  assert all(x < getattr(params, n) for x, n in zip(base, ("gate_roll_std_deg", "gate_pitch_std_deg", "gate_yaw_std_deg"), strict=True))
  for off, reason in ((-0.005, ""), (0.005, "angleError")):
    value = fusion_std(**low, optics=math.sqrt((gate + off) ** 2 - bare ** 2))[axis]
    assert abs(value - (gate + off)) < 1e-6
    std = tuple(value if i == axis else x for i, x in enumerate(base))
    assert record.validate(pod(), "front", context(rpy_std_deg=std), params)[1] == reason, (axis, value)


def test_the_ceilings_leave_room_above_what_the_calibration_states():
  """without the gravity source and lane pairs, with a lens file that states one degree (made up): a fifth of room on every axis."""
  std = fusion_std(optics=1.0)
  gates = (PARAMS.gate_roll_std_deg, PARAMS.gate_pitch_std_deg, PARAMS.gate_yaw_std_deg)
  assert all(1.2 * x <= gate for x, gate in zip(std, gates, strict=True)), (std, gates)
  assert record.validate(pod(), "front", context(rpy_std_deg=std))[1] == ""


@pytest.mark.parametrize("band,reason", [("MOUNT_FULL", ""), ("MOUNT_REDUCED", ""), ("MOUNT_INVALID", "mountInvalid")])
def test_the_mount_band(band, reason):
  """the numbers are those of the calibration message."""
  assert record.validate(pod(), "front", context(mount_band=getattr(msg, band)))[1] == reason


def test_the_turn_is_given_for_the_log():
  m = S.model(yaw=46.2)
  assert record.turn_deg(pod(), "front", m) == pytest.approx(1.2, abs=1e-6)
  assert record.validate(pod(), "front", context(model=m)) == (0, "turned")
  assert record.turn_deg(pod(), "front", S.model()) == pytest.approx(0.0, abs=1e-5)
  assert record.turn_deg(pod(roles=("rear",)), "front", S.model()) is None and record.turn_deg(pod(), "front", None) is None
  assert record.turn_deg(pod(), "rear", S.model("rear", yaw=float("nan"))) is None


def test_the_gate_numbers_are_separate_from_the_cut():
  strict = replace(PARAMS, gate_roll_std_deg=1.0)
  assert record.validate(pod(), "front", context(rpy_std_deg=(1.03, 0.5, 0.5)), strict) == (0, "angleError")
  assert record.validate(pod(), "front", context(rpy_std_deg=(1.03, 0.5, 0.5)))[1] == ""
  assert PARAMS.limit_deg == 1.0


@pytest.mark.parametrize("std", [None, 0.5, "abc", (), (0.5, 0.5), (0.5, 0.5, 0.5, 0.5), (0.5, None, 0.5), (0.5, 0.5, "0.5"),
                                 (0.5, float("nan"), 0.5), (0.5, 0.5, float("nan")), (float("inf"), 0.5, 0.5), (True, 0.5, 0.5)])
def test_31f_a_malformed_angle_uncertainty_is_a_refusal_not_an_error(std):
  assert record.validate(pod(), "front", context(rpy_std_deg=std)) == (0, "angleError")


def test_31g_a_camera_model_that_is_not_usable():
  def broken(**kw):
    m = S.model()
    for k, v in kw.items():
      setattr(m, k, v)
    return m

  nan = float("nan")
  lens = S.model().lens
  models = [None, broken(position=(2.0, 0.95, nan)), broken(position=(2.0, nan, 0.9)), broken(position=(nan, 0.95, 0.9)),
            broken(position=(2.0, 0.95, float("inf"))), broken(position=(2.0, 0.95, 0.0)), broken(position=(2.0, 0.95, -0.9)),
            broken(position=(2.0, 0.95)), broken(position=None), broken(lens=None), broken(pitch_down_deg=None),
            broken(lens=replace(lens, fx=nan)), broken(lens=replace(lens, cy=float("inf"))), broken(lens=replace(lens, k=(nan, 0.0, 0.0, 0.0))),
            broken(lens=replace(lens, fy=0.0))]
  for i, m in enumerate(models):
    assert record.validate(pod(), "front", context(model=m)) == (0, "model"), i


def test_31h_stored_numbers_that_are_not_finite():
  for key in ("pictures", "metres", "stretches", "half90", "halfMax", "support", "share"):
    for value in (float("nan"), float("inf"), float("-inf")):
      assert record.validate(evidence(key, value), "front", context()) == (0, "evidence"), (key, value)
  e = pod()
  e["cams"][0]["rotation"][4] = float("nan")
  assert record.validate(e, "front", context()) == (0, "turned")


@pytest.mark.parametrize("kw", [{"roll": 10.0}, {"roll": -10.0}, {"pitch": 40.0}])
def test_31j_outside_is_tested_in_every_row_that_shows_road(kw):
  """with roll or a steeper pod the road reaches the top rows, which the learner does not judge."""
  m = S.model(**kw)
  prior = Prior(m, "left")
  far = np.where((prior.el < 0) & ~prior.bad, prior.a, -1e9)
  rows = [r for r in range(prior.road_row + 1) if far[r].max() > 5.0][:8]
  if not rows:
    pytest.skip("no road in the top rows at this mounting")
  e = pod()
  cam = e["cams"][0]
  cam["rotation"], cam["columns"] = [float(x) for x in m.rotation().ravel()], columns_of(m, "left")
  assert record.validate(e, "front", context(model=m)) != (0, "outside")
  for r in rows:
    cam["columns"][r] = int(far[r].argmax())
  assert record.validate(e, "front", context(model=m)) == (0, "outside"), (rows, kw)


@pytest.mark.parametrize("k", [(), (0.0,), (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 0.0, 0.0), None])
def test_31k_a_lens_without_four_distortion_numbers(k):
  m = S.model()
  m.lens = replace(m.lens, k=k)
  assert record.validate(pod(), "front", context(model=m)) == (0, "model")


def at_degrees(model, side, degrees):
  """the line that lies `degrees` outside the body plane in every row."""
  prior = Prior(model, side)
  want = np.abs(prior.a - degrees) + np.where(prior.bad, 1e9, 0)
  return [int(x) for x in want.argmin(1)]


@pytest.mark.parametrize("degrees,reason", [(0.9, ""), (1.8, ""), (2.3, "outside"), (8.0, "outside")])
@pytest.mark.parametrize("role", ["front", "rear"])
def test_31i_an_outline_far_outside_the_body_plane_is_refused(role, degrees, reason):
  e = pod()
  cam = e["cams"][0 if role == "front" else 1]
  cam["columns"] = at_degrees(S.model(role), "left", degrees)
  assert record.validate(e, role, context(model=S.model(role)))[1] == reason


CONTEXT_FIELDS = ["serial", "factory_crc", "basis", "side", "side_confirmed", "status", "car", "redo", "seat", "model", "rpy_std_deg",
                  "disturbed", "mount_band", "sources_disagree", "height_suspect"]
# the refusal each wrong field gives
REFUSAL = dict(zip(CONTEXT_FIELDS, ["serial", "factory", "basis", "side", "sideNotConfirmed", "notCalibrated", "car", "redo", "seat", "model",
                                    "angleError", "disturbed", "mountInvalid", "sourcesDisagree", "heightSuspect"], strict=True))


def wrong_types(good):
  """the right value in a wrong container or type: nothing here is the plain value."""
  out = [np.array(good), np.array([good]), np.array([good, good]), [good], (good,), {good: 1} if good.__hash__ else None, None]
  if isinstance(good, (bool, int, float, str)):
    out.append(np.array(good)[()])                             # a numpy scalar, also one that compares equal (np.str_, np.int64)
  return out


def test_every_context_field_is_in_the_array_test():
  assert CONTEXT_FIELDS == list(record.Context.__dataclass_fields__)


@pytest.mark.parametrize("field", CONTEXT_FIELDS)
def test_an_array_or_another_type_in_a_context_field_is_a_refusal_not_an_error(field):
  c = context()
  good = getattr(c, field)
  for bad in wrong_types(good):
    got = record.validate(pod(), "front", replace(c, **{field: bad}))
    assert got == (0, REFUSAL[field]), (field, type(bad), got)
    assert record.check_keys(pod(), "front", replace(c, **{field: bad})) == REFUSAL[field]
    assert isinstance(record.check_geometry(pod(), "front", replace(c, **{field: bad})), str)


@pytest.mark.parametrize("axis", [0, 1, 2])
def test_an_array_or_another_type_for_one_angle_is_a_refusal(axis):
  for bad in (np.array(0.5), np.array([0.5]), np.array([0.5, 0.5]), np.float64(0.5), np.float32(0.5), np.int64(0), [0.5], (0.5,), {}):
    std = [0.5, 0.5, 0.5]
    std[axis] = bad
    assert record.validate(pod(), "front", context(rpy_std_deg=std)) == (0, "angleError"), type(bad)
  assert record.validate(pod(), "front", context(rpy_std_deg=[0.5, 0.5, 0.5]))[1] == ""          # three plain numbers in a list are fine


def test_wrong_things_inside_the_camera_model_and_the_role():
  for key in ("width", "height"):
    for bad in (np.array(1920), np.array([1920]), np.array([1920, 1920]), [1920], None, "1920", 1920.0):
      m = S.model()
      setattr(m, key, bad)
      assert record.validate(pod(), "front", context(model=m)) == (0, "model"), (key, type(bad))
      assert record.check_geometry(pod(), "front", context(model=m)) == "model"
  for bad in (np.array("front"), np.array(["front", "rear"]), ["front"], None, 0):
    assert record.validate(pod(), bad, context()) == (0, "role")
    assert record.check_geometry(pod(), bad, context()) == "role"


class NoModel:
  """a camera model that fails only in the geometry."""

  def __getattr__(self, name):
    raise RuntimeError(name)


def test_the_cheap_part_does_no_geometry(monkeypatch):
  def never(*a, **kw):
    raise AssertionError("geometry in the cheap part")
  for name in ("Prior", "region", "outward_bump"):
    monkeypatch.setattr(record, name, never)
  assert record.check_keys(pod(), "front", context()) == ""
  assert record.check_keys(pod(), "front", context(seat=1)) == "seat"
  assert record.check_keys(pod(), "front", context(model=S.model(lines=1280))) == "size"    # on its own, not only behind the geometry
  assert record.validate(pod(), "front", context(seat=1)) == (0, "seat")     # a cheap refusal never reaches the geometry


def outline_at(degrees):
  e = pod()
  e["cams"][0]["columns"] = at_degrees(S.model("front"), "left", degrees)
  return e


def bumped():
  e = pod()
  prior = Prior(S.model(), "left")
  c = np.array(e["cams"][0]["columns"])
  c[150:158] -= int(round(2.5 / np.abs(np.diff(prior.a[150, 300:400])).mean()))
  e["cams"][0]["columns"] = [int(x) for x in c]
  return e


def test_the_geometry_part_alone_and_the_order_of_the_two():
  share = pod()
  share["cams"][0]["columns"] = [100] * 270
  cases = ((pod(), ""), (share, "share"), (bumped(), "bump"), (outline_at(8.0), "outside"))
  for e, reason in cases:
    assert record.check_geometry(e, "front", context()) == reason
    assert record.check_keys(e, "front", context()) == ""      # the cheap part does not see it
    assert record.validate(e, "front", context()) == ((0, reason) if reason else (record._outline_id(e, "front"), ""))
    # a cheap refusal comes first
    assert record.validate(e, "front", context(rpy_std_deg=(9.0, 0.5, 0.5))) == (0, "angleError")
  # the geometry part alone says nothing about flags, keys or gates
  assert record.check_geometry(pod(), "front", context(disturbed=True, seat=1, rpy_std_deg=(9.0, 9.0, 9.0))) == ""


def test_the_geometry_part_alone_never_raises(monkeypatch):
  assert record.check_geometry(pod(), "front", context(model=NoModel())) == "model"
  assert record.check_geometry(pod(roles=("rear",)), "front", context()) == "role"
  assert record.check_geometry(pod(), "front", context(model=S.model(lines=1280))) == "size"
  assert record.check_geometry(pod(), "front", context(side="right")) == "side"

  def broken(*a, **kw):
    raise RuntimeError("geometry")
  monkeypatch.setattr(record, "Prior", broken)
  assert record.check_geometry(pod(), "front", context()) == "model"
  assert record.validate(pod(), "front", context()) == (0, "model")


def test_the_agreed_numbers_are_the_ones_in_use():
  assert {name: getattr(PARAMS, name) for name in AGREED} == AGREED


@pytest.mark.parametrize("axis,name", [(0, "gate_roll_std_deg"), (1, "gate_pitch_std_deg"), (2, "gate_yaw_std_deg")])
def test_each_ceiling_at_its_agreed_value(axis, name):
  for off, reason in ((-0.001, ""), (0.001, "angleError")):
    std = tuple(AGREED[name] + off if i == axis else 0.5 for i in range(3))
    assert record.validate(pod(), "front", context(rpy_std_deg=std))[1] == reason, std


def beside_the_outside_edge(role, above):
  """a stored line whose farthest road cell lies just below (or just above) the agreed distance outside the body plane: a smooth line a
  little inside that distance, with one row moved to the cell of the whole picture that lies nearest the edge."""
  m = S.model(role)
  prior, edge = Prior(m, "left"), AGREED["max_outside_deg"]
  off = prior.a - edge if above else edge - prior.a
  usable = (prior.el < 0) & ~prior.bad & (prior.rows > prior.road_row)[:, None] & (off > 0 if above else off >= 0)
  off = np.where(usable, off, np.inf)
  row, column = np.unravel_index(off.argmin(), off.shape)
  assert off[row, column] < 0.005, "no cell close enough to the edge"
  columns = at_degrees(m, "left", edge - 0.2)
  columns[row] = int(column)
  e = pod()
  e["cams"][0 if role == "front" else 1]["columns"] = columns
  return e, m


@pytest.mark.parametrize("role", ["front", "rear"])
def test_the_outside_refusal_at_its_edge(role):
  for above, reason in ((False, ""), (True, "outside")):
    e, m = beside_the_outside_edge(role, above)
    assert record.check_geometry(e, role, context(model=m)) == reason, above


def test_the_turn_refusal_at_its_edge():
  for off, reason in ((-0.001, ""), (0.001, "turned")):
    m = S.model(yaw=45.0 + AGREED["max_turn_deg"] + off)
    assert record.turn_deg(pod(), "front", m) == pytest.approx(AGREED["max_turn_deg"] + off, abs=1e-4)
    assert record.check_keys(pod(), "front", context(model=m)) == reason, off


@pytest.mark.parametrize("band", [0, 1])
def test_no_usable_mount_band_skips_the_geometry(band):
  share = pod()
  share["cams"][0]["columns"] = [100] * 270
  for e, reason in ((share, "share"), (bumped(), "bump"), (outline_at(8.0), "outside")):
    assert record.validate(e, "front", context(mount_band=band)) == (0, reason)


@pytest.mark.parametrize("change,reason", [({"max_share": 0.01}, "share"), ({"max_bump_deg": -1.0}, "bump"),
                                           ({"max_outside_deg": -5.0}, "outside")])
def test_the_parameters_given_reach_the_geometry(change, reason):
  assert record.validate(pod(), "front", context())[1] == ""
  assert record.validate(pod(), "front", context(), replace(PARAMS, **change)) == (0, reason)


CEILINGS = (PARAMS.gate_roll_std_deg, PARAMS.gate_pitch_std_deg, PARAMS.gate_yaw_std_deg)


@pytest.mark.parametrize("axis", [0, 1, 2])
def test_the_ceiling_margin_on_each_axis(axis):
  """the floors are made up: the axis under test is the worst one, just above and just below the margin."""
  for ratio, ok in ((AGREED["ceiling_margin"] + 0.001, True), (AGREED["ceiling_margin"] - 0.001, False)):
    floors = tuple(c / (ratio if i == axis else 2.0) for i, c in enumerate(CEILINGS))
    got, worst = record.ceiling_margin_ok(CEILINGS, floors)
    assert got is ok and worst == pytest.approx(ratio, abs=1e-9)
    assert record.ceiling_margin_ok(list(CEILINGS), list(floors)) == (got, worst)


def test_the_ceiling_margin_exactly_and_from_the_parameters():
  assert record.ceiling_margin_ok((2.4, 3, 3), (2.0, 1, 1)) == (True, 1.2)
  assert record.ceiling_margin_ok((2.4, 3, 3), (2.0, 1, 1), replace(PARAMS, ceiling_margin=1.3)) == (False, 1.2)


GOOD = (2.0, 2.0, 2.0)
BAD_TRIPLES = [None, 1.0, "abc", b"abc", {0: 1.0, 1: 1.0, 2: 1.0}, {1.0, 1.1, 1.2}, (), (1.0, 1.0), (1.0, 1.0, 1.0, 1.0), np.array(GOOD),
               [np.array(1.0), 1.0, 1.0], (np.float64(1.0), 1.0, 1.0), (1.0, np.float32(1.0), 1.0), (1.0, 1.0, np.int64(1)), (True, 1.0, 1.0),
               (None, 1.0, 1.0), (1.0, "1", 1.0), (1.0, float("nan"), 1.0), (1.0, 1.0, float("inf")), (float("-inf"), 1.0, 1.0),
               (0.0, 1.0, 1.0), (1.0, 0, 1.0), (1.0, 1.0, -0.5), (10 ** 400, 1.0, 1.0)]


@pytest.mark.parametrize("bad", BAD_TRIPLES, ids=repr)
def test_the_ceiling_margin_fails_closed(bad):
  for ceilings, floors in ((bad, (1.0, 1.0, 1.0)), (CEILINGS, bad), (bad, bad)):
    got = record.ceiling_margin_ok(ceilings, floors)
    assert got == (False, 0.0) and type(got[0]) is bool and type(got[1]) is float


def test_the_ceiling_margin_with_a_ratio_beyond_a_float():
  assert record.ceiling_margin_ok((1e308, 1e308, 1e308), (1e-308, 1e-308, 1e-308)) == (False, 0.0)


def test_an_outline_id_is_handed_out_only_after_both_parts():
  assert not hasattr(record, "outline_id")
  e = outline_at(8.0)                                              # the cheap part accepts it, the geometry does not
  assert record.check_keys(e, "front", context()) == "" and record.validate(e, "front", context()) == (0, "outside")
  assert record.check_keys(pod(), "front", context()) == "" and record.check_geometry(pod(), "front", context()) == ""
