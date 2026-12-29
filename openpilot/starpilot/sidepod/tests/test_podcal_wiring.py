"""Where the pod record and the camera order have to arrive: the daemon's `main()`, the calibrator after a re-link, a rebuild and a fault,
and every place that reads pixels with a lens."""
import os
import signal
from dataclasses import replace
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.cereal import messaging
from openpilot.common import params as params_module
from openpilot.common import pod_isolation
from openpilot.starpilot.sidepod import podcalibd, preferences
from openpilot.starpilot.sidepod.podcal import facade, frames, record
from openpilot.starpilot.sidepod.podcal.lane_direction import LaneLine
from openpilot.starpilot.sidepod.podcal.lens import Lens
from openpilot.starpilot.sidepod.podcal.shadow import HeightShadow
from openpilot.starpilot.sidepod.podlog import log as podlog_module
from openpilot.starpilot.sidepod.preferences import Preferences
from openpilot.starpilot.sidepod.tests import podcal_odd as odd
from openpilot.starpilot.sidepod.tests import podcal_sim as ps
from openpilot.starpilot.sidepod.tests import podcalibd_util as u
from openpilot.starpilot.sidepod.tests.test_podcal_odd_pod import AXES, LENSES, TRUE
from openpilot.starpilot.sidepod.tests.test_podcal_record import odd_document
from openpilot.starpilot.sidepod.tests.test_podcalibd_record import FLIPPED, World, built_in, listed, put, true_axes

S = 1_000_000_000


# ======================================================================================== main()
def run_main(monkeypatch, folder, passes=8):
  """the real `main()` with its sockets, Params, folders, log and signals replaced; two agreeing link states reach the daemon.
  -> (the daemon it built, the lines it logged)"""
  made, lines, handlers, count = [], [], [], [0]

  class Spy(podcalibd.PodCalibDaemon):
    def __init__(self, *a, **kw):
      super().__init__(*a, **kw)
      made.append(self)

  def drain(name):
    if name != "podLinkState":
      return []
    count[0] += 1
    if count[0] >= passes:
      handlers[0](signal.SIGTERM, None)
    return [u.link_msg([{"serial": "P0", "applied": 1, "cameras": FLIPPED}], real=True)]

  monkeypatch.setattr(podcalibd, "PodCalibDaemon", Spy)
  monkeypatch.setattr(podcalibd, "signal", SimpleNamespace(signal=lambda sig, h: handlers.append(h), SIGINT=signal.SIGINT, SIGTERM=signal.SIGTERM))
  monkeypatch.setattr(messaging, "sub_sock", lambda name, **kw: name)
  monkeypatch.setattr(messaging, "drain_sock", drain)
  monkeypatch.setattr(messaging, "PubMaster", lambda services: SimpleNamespace(send=lambda *a: None))
  monkeypatch.setattr(params_module, "Params", u.FakeParams)
  monkeypatch.setattr(pod_isolation, "pod_root", lambda: str(folder))
  monkeypatch.setattr(preferences, "effective", lambda params: listed())
  monkeypatch.setattr(preferences, "calibration_dir", lambda: str(folder))
  monkeypatch.setattr(podlog_module, "podlog", SimpleNamespace(info=lines.append, warning=lines.append))
  podcalibd.main()
  return made[0], lines


def test_main_gives_the_daemon_the_reader_of_the_record_file(monkeypatch, tmp_path):
  put(tmp_path, odd_document())
  d, _ = run_main(monkeypatch, tmp_path)
  cal = d.pods["P0"].cal
  assert cal.lenses is not None and cal.flip == 1 and np.array_equal(cal.body_from_imu, AXES)


def test_main_gives_the_daemon_the_log_so_a_refused_record_is_said(monkeypatch, tmp_path):
  doc = odd_document()
  doc["podRecord"]["calFieldDeg"] = 12.5
  put(tmp_path, doc)
  _, lines = run_main(monkeypatch, tmp_path)
  assert [ln for ln in lines if "refused" in ln] == ["podcalibd: record of the pod in slot 0 refused (calFieldDeg): using the built-in values"]


# ======================================================================================== the calibrator
def test_the_chip_axes_are_still_applied_after_an_unplug_and_after_redo():
  cal = facade.PodCalibrator("P0", **TRUE)
  cal.disconnect(1.0)
  cal.connect(20.0)
  assert np.array_equal(cal.al.body_from_imu, AXES)
  cal.redo("1:P0")
  assert np.array_equal(cal.al.body_from_imu, AXES)


@pytest.mark.parametrize("side", ["left", "right"])
def test_the_aiming_hint_is_worked_out_with_each_cameras_own_lens(monkeypatch, side):
  used, wanted_window = set(), facade.mount.wanted_window

  def spy(lens, r_vc, r_design, role):
    used.add((role, lens))
    return wanted_window(lens, r_vc, r_design, role)

  monkeypatch.setattr(facade.mount, "wanted_window", spy)
  ps.drive(odd.scenario(side), {"P0": facade.PodCalibrator("P0", **TRUE)})
  assert used == {(role, LENSES[frames.physical_of_role(side, role) ^ odd.FLIP]) for role in (0, 1)}


@pytest.mark.parametrize("side", ["left", "right"])
@pytest.mark.parametrize("flip", [0, 1])
def test_the_side_check_reads_the_forward_camera_with_its_own_lens(monkeypatch, side, flip):
  used = []
  monkeypatch.setattr(facade.ld, "near_line_offset", lambda lens, *a: used.append(lens))
  cal = facade.PodCalibrator("P0", lenses=LENSES, flip=flip)
  cal.decider.side = side
  cal.step(10.0)
  cal.v, cal.gear_forward = 10.0, True
  cal.feed_comma_lanes(10.0, 1.8, 0.9, -1.8, 0.9, 0.0)
  forward = frames.physical_of_role(side, frames.ROLE_FORWARD) ^ flip
  for wire in (0, 1):
    cal.feed_pod_lanes(10.0, wire, [LaneLine(0, 0.9, np.array([[10.0, 10.0], [20.0, 20.0]]))])
  assert used == [LENSES[forward]]


def test_the_checksum_changes_with_the_distortion_alone():
  base = Lens(1600, 1000, 700.0, 700.0, 800.0, 500.0, (0.01, 0.0, 0.0, 0.0), 67.0)
  for n in range(4):
    k = list(base.k)
    k[n] += 0.001
    other = replace(base, k=tuple(k))
    assert record.Assumptions(lenses=(base, base)).basis() != record.Assumptions(lenses=(other, base)).basis(), n
    assert record.Assumptions(lenses=(base, base)).basis() != record.Assumptions(lenses=(base, other)).basis(), n


@pytest.mark.parametrize("flip", [0, 1])
def test_a_tracked_object_is_counted_for_the_end_of_the_car_its_camera_really_looks_at(flip):
  cal = facade.PodCalibrator("P0", flip=flip)
  cal.decider.side = "left"
  cal.step(10.0)
  cal.v, cal.gear_forward = 10.0, True
  cal.feed_object(10.0, flip, True)                             # the wire camera in body slot 0: forward on a left pod
  assert cal.stats.get("objFwdExpand") == 1 and "objRearExpand" not in cal.stats


# ======================================================================================== the daemon
def test_a_picture_size_other_than_the_files_refuses_the_record(tmp_path):
  put(tmp_path, odd_document())
  other = [(0, "rear", 1920, 1080), (1, "forward", 1920, 1080)]
  w = World(tmp_path).link(3, cameras=other)
  assert built_in(w) and w.cal.flip == 1 and w.refused() == {"size": 1}


def test_the_height_shadow_is_given_both_lenses(tmp_path, monkeypatch):
  put(tmp_path, odd_document())
  offered = []
  shadow = HeightShadow(emit=lambda rec: None)
  monkeypatch.setattr(shadow, "offer_cal", lambda *a: offered.append(a))
  d = u.new_daemon(read_prefs=listed, read_record=podcalibd.file_record_reader(str(tmp_path)), shadow=shadow)
  for i in range(3):
    d.ingest(d.on_link_state, u.link_msg([{"serial": "P0", "applied": 1, "cameras": FLIPPED}]), u.T0 + i * S // 2)
  d.step_pods(u.T0 + 2 * S)
  assert offered[-1][7] == LENSES and offered[-1][6] == (1, 0)


def fallback_cameras(w, monkeypatch):
  """the cameras of what is published for a pod whose calibrator fails at its step: [wire camera of role 0, of role 1]"""
  def fail(t):
    raise RuntimeError("step")
  monkeypatch.setattr(w.cal, "step", fail)
  out = w.d.step_pods(w.t).pods[0]
  assert out.status.name == "invalid"
  return [c.physical for c in sorted(out.cameras, key=lambda c: c.role)]


def test_the_fallback_message_keeps_the_camera_order_of_a_calibrator_just_made(tmp_path, monkeypatch):
  w = World(tmp_path)
  w.d.flips["P0"] = [1, 1, True]                                # the order is already known when the pod's calibrator is first made
  w.link()
  assert w.cal.flip == 1 and "assumptionsChanged" not in w.d.stats
  assert fallback_cameras(w, monkeypatch) == [1, 0]


def test_the_fallback_message_keeps_the_camera_order_of_a_rebuilt_calibrator(tmp_path, monkeypatch):
  w = World(tmp_path).link(2)
  assert w.d.stats["assumptionsChanged"] == 1
  assert fallback_cameras(w, monkeypatch) == [1, 0]


def test_a_rebuild_leaves_an_unplugged_pod_unplugged(tmp_path):
  w = World(tmp_path).link(3)
  w.link(2, connected=False)
  assert not w.cal.connected
  old = w.cal
  put(tmp_path, odd_document())
  w.t += 2 * S
  w.d.poll_slow(w.t)
  w.link(2, connected=False)
  assert w.cal is not old and true_axes(w) and not w.cal.connected


def test_a_rebuild_forgets_the_time_of_the_last_motion_sample(tmp_path):
  w = World(tmp_path).link()
  w.t += S

  def motion(t_ns):
    w.d.ingest(w.d.on_imu, u.imu_msg(0, [t_ns], [[0.0, 0.0, u.G]], [[0.0, 0.0, 0.0]]), w.t)

  motion(w.t)
  last = w.t
  old = w.cal
  w.link()                                                      # the second agreeing link state: the calibrator is rebuilt
  assert w.cal is not old
  motion(last - S // 10)                                        # an earlier stamp than the old calibrator saw: new to this one
  assert "outOfOrder:podImu" not in w.d.stats and "refusedStamp:podImu" not in w.d.stats
  motion(last - S // 5)
  assert w.d.stats["outOfOrder:podImu"] == 1


def test_a_pod_taken_out_of_the_preferences_loses_its_record(tmp_path):
  put(tmp_path, odd_document())
  prefs = [listed()]
  d = u.new_daemon(read_prefs=lambda: prefs[0], read_record=podcalibd.file_record_reader(str(tmp_path)))

  def link(k):
    for i in range(k, k + 3):
      d.ingest(d.on_link_state, u.link_msg([{"serial": "P0", "applied": 1, "cameras": FLIPPED}]), u.T0 + i * S // 2)

  link(1)
  assert d.pods["P0"].cal.lenses is not None
  prefs[0] = Preferences(enabled=True)
  d.poll_slow(u.T0 + 5 * S)
  link(11)
  assert d.pods["P0"].cal.lenses is None and d.pods["P0"].cal.body_from_imu is None and "P0" not in d.record_files
  assert os.path.exists(tmp_path / "P0.json")                   # the file itself is left alone


pytestmark = pytest.mark.montecarlo
