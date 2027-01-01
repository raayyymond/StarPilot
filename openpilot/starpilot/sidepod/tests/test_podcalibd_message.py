"""podcalibd: the `podCalibration` message (every field round-trips; nothing outside the design's schema), the output check before publishing,
and the process registration (a pod process, preference-gated)."""
import dataclasses
import math

import pytest

from openpilot.cereal import log, messaging
from openpilot.starpilot.sidepod import podcalibd, supervisor
from openpilot.starpilot.sidepod.podcal import msg as pm
from openpilot.starpilot.sidepod.tests import podcalibd_util as u
from openpilot.starpilot.sidepod.tests.test_podcalibd_parity import same


def populated():
  """a message in which EVERY field of the schema has a value other than its default, and every enum value appears"""
  cams = [pm.Camera(r, 1 - r, tuple(float(x) for x in (0.0, -1.0, 0.0, 0.0, 0.0, -1.0, 1.0, 0.0, 0.0)), (0.01, 0.02, 0.03), 6.5 + r, 1 + r, 5 - r, -7, 9, 123456 + r, 78 + r, pm.OutlineState.learned, 100, 4242 + r) for r in (0, 1)]
  reqs = [pm.Requirement(k, 3 + int(k), 7 + int(k), int(k) % 2) for k in pm.Req]
  pods = []
  for i, s in enumerate(("S0", "S1")):
    pods.append(pm.Pod(s, i + 1, i == 0, pm.Status.recalibrating, 77, [r for r in pm.Reason if r != pm.Reason.none], "left" if i == 0 else "right",
                       pm.SideSource.manual, i == 0, (0.1, -0.2, 0.3), (0.01, 0.02, 0.03), (1.5, -0.9, 0.95), (0.3, 0.1, 0.1), pm.Source.override, 0xDEADBEEF,
                       "jig-7", cams, reqs, list(pm.Req), 12, 123_456_789_012, 44, 1.25, 2.25, 17, 0.75 if i == 0 else float("nan"), 3, 0.5,
                       pm.LaneMount.outside if i == 0 else pm.LaneMount.inRange))
  return pm.PodCalibration(2, "gen-42", True, pods)


def test_every_field_round_trips_through_the_wire():
  cal = populated()
  m = messaging.new_message("podCalibration")
  podcalibd.fill_message(m.podCalibration, cal)
  with log.Event.from_bytes(m.to_bytes()) as ev:
    back = podcalibd.read_message(ev.podCalibration)
  # float32 on the wire: compared at its precision
  for a, b in zip(cal.pods, back.pods, strict=True):
    for f in dataclasses.fields(a):
      x, y = getattr(a, f.name), getattr(b, f.name)
      if f.name in ("rpy", "rpyStd", "position", "positionStd", "tiltMaxDeg", "handlingMaxDeg", "m1ReadingDeg", "restTurnMax"):
        assert [round(v, 5) if not math.isnan(v) else "nan" for v in (x if isinstance(x, tuple) else [x])] == [round(v, 5) if not math.isnan(v) else "nan" for v in (y if isinstance(y, tuple) else [y])], f.name
      elif f.name == "cameras":
        for ca, cb in zip(x, y, strict=True):
          for g in dataclasses.fields(ca):
            va, vb = getattr(ca, g.name), getattr(cb, g.name)
            assert [round(v, 5) for v in va] == [round(v, 5) for v in vb] if isinstance(va, tuple) else va == vb, g.name
      else:
        assert x == y, f.name
  assert (back.version, back.resetGeneration, back.commaCalibrated) == (2, "gen-42", True)


def test_the_populated_message_leaves_no_schema_field_at_its_default():
  """a field that fill_message forgets would stay at its default and be caught here: the test message sets every field to a non-default value"""
  m = messaging.new_message("podCalibration")
  podcalibd.fill_message(m.podCalibration, populated())
  with log.Event.from_bytes(m.to_bytes()) as ev:
    d = ev.podCalibration.to_dict()
  from openpilot.cereal import custom
  def check(struct, doc, path):
    for name in struct.schema.fields:
      assert name in doc, f"{path}.{name} is at its default in a message that sets every field"
  check(custom.PodCalibration, d, "podCalibration")
  check(custom.PodCalibration.Pod, d["pods"][0], "pod")
  check(custom.PodCalibration.Camera, d["pods"][0]["cameras"][0], "camera")
  check(custom.PodCalibration.Requirement, d["pods"][0]["requirements"][1], "requirement")
  assert len(d["pods"][0]["reasons"]) == len(pm.Reason) - 1 and len(d["pods"][0]["waitingFor"]) == len(pm.Req)


def test_no_field_beyond_the_design_and_the_enums_match():
  from openpilot.cereal import custom
  for py, cp in ((pm.PodCalibration, custom.PodCalibration), (pm.Pod, custom.PodCalibration.Pod), (pm.Camera, custom.PodCalibration.Camera),
                 (pm.Requirement, custom.PodCalibration.Requirement)):
    assert sorted(f.name for f in dataclasses.fields(py)) == sorted(cp.schema.fields)
  for py, cp in ((pm.Status, custom.PodCalibration.Status), (pm.Reason, custom.PodCalibration.Reason), (pm.Req, custom.PodCalibration.Req),
                 (pm.SideSource, custom.PodCalibration.SideSource), (pm.Source, custom.PodCalibration.Source)):
    assert [e.name for e in py] == list(cp.schema.enumerants.keys())


def test_library_output_from_a_quiet_world_publishes_and_validates():
  d = u.new_daemon()
  f = u.Feeder(d, ("P0", "P1"))
  out = f.run(3.0)
  assert [p.serial for p in out.pods] == ["P0", "P1"] and all(podcalibd.validate_pod(p) == "" for p in out.pods)
  m = d.build(f.t)
  back = podcalibd.read_message(m.podCalibration)
  assert m.valid and [p.serial for p in back.pods] == ["P0", "P1"] and all(p.status != pm.Status.calibrated for p in back.pods)


@pytest.mark.parametrize("why,edit", [
  ("attitude", lambda p: dataclasses.replace(p, rpy=(float("nan"), 0.0, 0.0))),
  ("attitude", lambda p: dataclasses.replace(p, rpy=(0.0, 2.0, 0.0))),
  ("sigma", lambda p: dataclasses.replace(p, rpyStd=(0.1, 0.0, 0.1))),
  ("sigma", lambda p: dataclasses.replace(p, positionStd=(0.1, -0.1, 0.1))),
  ("rotation", lambda p: dataclasses.replace(p, cameras=[dataclasses.replace(p.cameras[0], vehicleFromCamera=(2.0,) * 9), p.cameras[1]])),
  ("cameraValue", lambda p: dataclasses.replace(p, cameras=[dataclasses.replace(p.cameras[0], trustedRangeM=16.0), p.cameras[1]])),
  ("cameraValue", lambda p: dataclasses.replace(p, cameras=[dataclasses.replace(p.cameras[0], trustedRangeM=float("nan")), p.cameras[1]])),
  ("cameraValue", lambda p: dataclasses.replace(p, cameras=[dataclasses.replace(p.cameras[0], trustedRangeM=-0.5), p.cameras[1]])),
  ("progressStatus", lambda p: dataclasses.replace(p, status=pm.Status.calibrated, progress=99)),
  ("progressStatus", lambda p: dataclasses.replace(p, status=pm.Status.calibrating, progress=100)),
  ("enum", lambda p: dataclasses.replace(p, status=2)),
  ("shape", lambda p: dataclasses.replace(p, position=(1.0, 2.0))),
])
def test_validate_pod_refuses_each_kind_of_bad_output(why, edit):
  good = populated().pods[0]
  good = dataclasses.replace(good, status=pm.Status.calibrating, progress=77, laneMount=pm.LaneMount.notJudged,
                             cameras=[dataclasses.replace(c, outlineId=0) for c in good.cameras])
  assert podcalibd.validate_pod(good) == ""
  assert podcalibd.validate_pod(edit(good)) == why


def test_safe_pod_is_invalid_and_trusts_nothing():
  p = podcalibd.safe_pod("S", 1, True)
  assert p.status == pm.Status.invalid and p.progress < 100 and not p.sideConfirmed and p.side == "unknown"
  assert all(c.trustedRangeM == 0.0 for c in p.cameras) and podcalibd.validate_pod(p) == ""


def test_build_never_raises_and_says_invalid():
  d = u.new_daemon()
  d.step_pods = lambda now: (_ for _ in ()).throw(RuntimeError("boom"))
  m = d.build(u.T0)
  assert not m.valid and len(m.podCalibration.pods) == 0 and d.stats["fault:build"] == 1


def test_tick_publishes_at_four_hz_on_its_own_grid():
  d = u.new_daemon()
  sent = [d.tick(u.T0 + i * 50 * u.MS) is not None for i in range(41)]       # a pass every 50 ms for 2 s
  assert sum(sent) == 9 and sent[0]                                            # t = 0, 0.25, ... 2.0


# ---------------------------------------------------------------------------------------------------------------- process registration
class _Params:
  def __init__(self, path):
    self.path = path

  def get_param_path(self, key):
    return str(self.path)


def _procs(tmp_path, enabled):
  from openpilot.starpilot.sidepod.preferences import Preferences, encode
  p = tmp_path / "prefs"
  p.write_bytes(encode(Preferences(enabled=enabled)))
  table = {x.name: x for x in supervisor.table(str(tmp_path / "podlog"))}
  return table, _Params(p)


def test_the_supervisor_starts_podcalibd_only_with_the_feature_on_and_onroad(tmp_path):
  on, params_on = _procs(tmp_path, True)
  assert "podcalibd" in on and on["podcalibd"].restart_on_exit
  assert on["podcalibd"].should_run(True, params_on, None) and not on["podcalibd"].should_run(False, params_on, None)       # offroad: not started
  off, params_off = _procs(tmp_path, False)
  assert not off["podcalibd"].should_run(True, params_off, None) and not off["podcalibd"].should_run(False, params_off, None)   # preference off: never


def test_podcalibd_runs_as_a_pod_process_under_the_supervisor_launcher(tmp_path):
  proc = {x.name: x for x in supervisor.table(str(tmp_path))}["podcalibd"]
  assert proc.launcher is supervisor.pod_launcher and proc.module == "openpilot.starpilot.sidepod.entry_podcalibd"


def test_entry_refuses_to_start_without_the_pod_marker(monkeypatch, capsys):
  from openpilot.starpilot.sidepod import entry_podcalibd
  monkeypatch.delenv("SIDEPOD_PROC", raising=False)
  with pytest.raises(SystemExit) as e:
    entry_podcalibd.main()
  assert e.value.code == 2 and "SIDEPOD_PROC" in capsys.readouterr().err


def test_the_daemon_writes_one_pod_key_and_reads_only_its_two_pod_keys():
  import re
  src = open(podcalibd.__file__).read()
  assert re.findall(r"params\.put\((\w+)", src) == ["KEY_STORE"]
  assert sorted(set(re.findall(r"params\.get\((\w+)", src))) == ["KEY_RESET", "KEY_STORE"]     # the outline switch: outline_publish.py
  keys = open(podcalibd.__file__.replace("starpilot/sidepod/podcalibd.py", "common/params_keys.h")).read()
  for k in (podcalibd.KEY_STORE, podcalibd.KEY_RESET):
    assert k.startswith("SidePod") and re.search(r'\{"%s", \{[^}]*DONT_LOG' % k, keys), k
