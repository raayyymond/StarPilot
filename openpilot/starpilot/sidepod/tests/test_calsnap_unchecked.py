"""A side reads `free` only with a mounting that `podcalibd` has vouched for and camera fields that cover the zone. All values made up."""
from openpilot.starpilot.sidepod import calibration, calsnap, podtrackd
from openpilot.starpilot.sidepod.tests import test_podtrackd_util as U
from openpilot.starpilot.sidepod.tests.test_record_live_gate import document, drive, record


# No switch is set here: these run with the product's own calsnap.ALLOW_UNCHECKED (conftest.py does not list this file).

def both(cals):
  return [record(cals, "left"), record(cals, "right")]


def test_a_file_without_a_pod_record_is_never_free_while_podcalibd_is_unheard():
  _, msg, seen = drive(None, None)
  assert seen == {"left": {"unknown"}, "right": {"unknown"}}
  assert U.zone(msg, "left") == ("unknown", "uncalibrated") and not msg.podTracks.left.calibrationMeasured


def test_a_file_without_a_pod_record_is_used_once_podcalibd_vouches():
  _, _, seen = drive(None, None, live=both)
  assert "free" in seen["left"] and "free" in seen["right"]


def test_the_prototype_file_that_stands_in_for_the_factory_record_loads_as_before(tmp_path):
  """the shape of the home-made lens file: a pod record with `standsInForFactory`"""
  import json
  doc = document("left", "used")
  doc["podRecord"]["standsInForFactory"] = True
  (tmp_path / "pod.json").write_text(json.dumps(doc))
  cal = calibration.load("pod.json", "LSER", str(tmp_path))
  assert cal is not None and cal.pod_record_error == "" and cal.pod_record.stands_in_for_factory
  assert cal.digest == calibration.parse(doc).digest and sorted(cal.cameras) == [0, 1]
  snap = calsnap.build(None, {"left": ("LSER", cal)}, {}, U.new_daemon().zone_wanted, 0)
  assert not snap.cov_fail and snap.side["left"] == "uncalibrated"         # waits for podcalibd, as every record file did


def test_a_pod_declared_with_one_camera_must_still_cover_the_zone():
  full = calibration.parse(document("left", None))
  one = calibration.parse(dict(document("left", None), cameras=document("left", None)["cameras"][:1]))
  zone = U.new_daemon().zone_wanted
  for cal, uncovered in ((full, False), (one, True)):
    rec = calsnap.PodRec("LSER", "calibrated", "left", True, 0, cal.cameras[0].position,
                         {c: (tuple(m.rotation().ravel()), 15.0, 0) for c, m in cal.cameras.items()}, 0)
    snap = calsnap.build(None, {"left": ("LSER", cal)}, {"LSER": rec}, zone, 0)
    assert (snap.side["left"] == "uncalibrated") == uncovered and ("left" in snap.cov_fail) == uncovered


# ---- a pod known only from its file gives the tracker nothing: no cars, and no lane lines either (its `lane_ok` is not what keeps them out) ------

def file_only_left(d):
  assert calsnap.ALLOW_UNCHECKED is False and "LSER" not in d.pcal
  left = [spec for name, spec in d.snap.cams.items() if name[0] == "l"]
  assert len(left) == 2 and not any(spec.usable for spec in left) and {name[0] for name in d.applied} == {"r"}


def test_the_lanes_of_a_pod_known_only_from_its_file_do_not_reach_the_tracker():
  """the left pod has a calibration file and no live record, the right one is vouched for; both send cars and lane lines"""
  d, msg, seen = drive(None, None, live=lambda cals: [record(cals, "right")])
  file_only_left(d)
  assert seen["left"] == {"unknown"} and U.zone(msg, "left") == ("unknown", "uncalibrated") and U.zone(msg, "right") == ("free", "none")
  assert {cam for cam, none in d.core.lanes_none if not none} == {"r0", "r1"}
  assert not [cam for cam, _ in d.core.lanes_none if cam[0] == "l"] and d.counters.refused_uncalibrated > 0


def test_a_late_lane_part_of_a_pod_known_only_from_its_file_is_not_attached():
  """per-frame mode: the lane part that arrives after its detections were processed"""
  from openpilot.starpilot.sidepod.tests import handover_rig as HR
  cals = {serial: calibration.parse(document(side, None)) for side, serial in (("left", "LSER"), ("right", "RSER"))}
  late = []

  def factory(config, calibs, which=None):
    core, name = podtrackd.make_core(config, calibs, "python")
    attach = core.attach_lanes
    core.attach_lanes = lambda cam, t, lanes: (late.append(cam), attach(cam, t, lanes))[1]
    return core, name
  d = U.new_daemon(per_frame=True, core_factory=factory)
  d.load_calibration = lambda name, serial: cals[serial]
  d.set_preferences(d.prefs)
  d.on_pod_calibration(HR.cal_message([record(cals, "right")]), U.T0)
  d.on_link_state(U.link_msg([{"serial": "LSER"}, {"serial": "RSER"}]), U.T0)

  def work(t):
    d.tick(t)
    while d.process_one():
      pass
  for k in range(1, 11):
    mid = U.T0 + k * 50 * U.MS
    d.on_car_state(U.car_msg(mid), mid)
    for send in (U.det_msg, U.lane_msg):                       # all detections are through before the first lane part comes
      for side in ("left", "right"):
        (d.on_detections if send is U.det_msg else d.on_lanes)(send(side, 1, k, mid), mid + 15 * U.MS)
      work(mid + 15 * U.MS)
  file_only_left(d)
  assert late and set(late) == {"r1"} and d.counters.malformed == d.counters.core_errors == d.counters.worker_errors == 0
