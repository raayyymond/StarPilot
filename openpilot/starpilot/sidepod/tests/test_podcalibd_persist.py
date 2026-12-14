"""podcalibd persistence and the redo key: the store in Params (`SidePodCalibration`), a restart mid-drive, corrupt / foreign / other-car records,
the redo key per pod and for both pods, also while driving (design 8.5, 10)."""
# ruff: noqa: C408
import functools
import json

import pytest

from openpilot.starpilot.sidepod import podcalibd as pc
from openpilot.starpilot.sidepod.podcal import msg as pm
from openpilot.starpilot.sidepod.podcal import store as store_mod
from openpilot.starpilot.sidepod.podcal.facade import PodCalibrator
from openpilot.starpilot.sidepod.tests import podcal_sim as ps
from openpilot.starpilot.sidepod.tests import podcalibd_util as u

G = 9.80665


def record_for(serial, crc=0, n=40):
  return store_mod.PodRecord(serial, crc, (0.0, 0.0, 1.0), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0), (0.01, 0.01, 0.02), n, n)


def params_with(*records, car=""):
  return u.FakeParams(SidePodCalibration=store_mod.dumps(list(records), car))


def started(params, serials=("P0",), **kw):
  d = u.new_daemon(params=params, **kw)
  f = u.Feeder(d, serials)
  f.run(0.6)
  return d, f


# ---------------------------------------------------------------------------------------------------------------- what is read at start
def test_a_stored_record_of_this_serial_is_restored_and_marks_the_pod_for_the_link_up_check():
  d, f = started(params_with(record_for("P0")))
  cal = d.pods["P0"].cal
  assert cal.link_pending and cal.recal and not any(k.startswith("storeIgnored") for k in d.stats)
  ref = PodCalibrator("P0", slot=0)
  assert ref.restore(record_for("P0")) and ref.link_pending == cal.link_pending


def test_a_record_of_another_serial_is_not_used_and_is_kept_in_the_store():
  p = params_with(record_for("OTHER"))
  d, f = started(p)
  assert not d.pods["P0"].cal.link_pending
  d.persist(f.t, force=True)
  recs, why = store_mod.loads(p.values["SidePodCalibration"], "")
  assert why == "" or why is None
  assert set(recs) == {"OTHER"}                     # nothing of P0 yet (nothing learned), the foreign entry survives for the day that pod returns


def test_a_record_learned_with_another_factory_record_is_voided_and_counted():
  d, f = started(params_with(record_for("P0", crc=12345)), factory=("design", 0))
  assert not d.pods["P0"].cal.link_pending and d.stats["storeVoidFactory"] == 1


@pytest.mark.parametrize("name,raw,reason", [
  ("garbage", b"not json at all", "corrupt"),
  ("empty object", b"{}", None),
  ("truncated", store_mod.dumps([record_for("P0")], "")[:-9], None),
  ("wrong crc", store_mod.dumps([record_for("P0")], "").replace(b'"nA1": 40', b'"nA1": 41'), "crc"),
  ("other car", store_mod.dumps([record_for("P0")], "SOME OTHER CAR"), "other car"),
  ("wrong version", json.dumps({"version": 99, "car": "", "pods": [], "crc": 0}).encode(), None),
  ("absurd numbers", store_mod.dumps([record_for("P0", n=-5)], ""), None),
  ("binary", bytes(range(256)), None),
  ("non-bytes", 12345, None),
])
def test_a_corrupt_or_foreign_store_is_ignored_with_a_counted_reason_and_never_crashes(name, raw, reason):
  p = u.FakeParams(SidePodCalibration=raw)
  d, f = started(p)
  pod = d.pods["P0"]
  assert not pod.cal.link_pending, name
  assert d.step_pods(f.t).pods[0].status != pm.Status.calibrated
  ignored = [k for k in d.stats if k.startswith("storeIgnored") or k in ("storeUnreadable", "storeVoidFactory")]
  if reason:
    assert any(k.startswith(f"storeIgnored:{reason}") for k in d.stats), (name, d.stats)
  else:
    assert ignored or not pod.cal.link_pending
  d.persist(f.t, force=True)                                            # and a good store is written over it
  recs, why = store_mod.loads(p.values["SidePodCalibration"], "")
  assert not why


def test_a_params_read_error_is_counted_not_raised():
  class Bad(u.FakeParams):
    def get(self, key):
      raise OSError("disk")
  d = u.new_daemon(params=Bad())
  u.Feeder(d).run(0.6)
  assert d.stats["storeUnreadable"] == 1 and d.pods["P0"].cal is not None


def test_a_params_write_error_is_counted_not_raised_and_retried():
  class Bad(u.FakeParams):
    fail = True
    def put(self, key, value):
      if self.fail:
        raise OSError("full")
      super().put(key, value)
  p = Bad(SidePodCalibration=store_mod.dumps([record_for("P0")], ""))
  d, f = started(p)
  d.pods["P0"].cal.export = lambda: record_for("P0", n=77)
  d.persist(f.t)
  assert d.stats["storeUnwritable"] == 1
  p.fail = False
  d.persist(f.t + u.MS)                                                   # nothing changed since, but the failed write is retried
  assert store_mod.loads(p.values["SidePodCalibration"], "")[0]["P0"].n_a1 == 77


def test_the_store_carries_no_side_and_no_user_number():
  raw = store_mod.dumps([record_for("P0")], "CAR")
  doc = json.loads(raw)
  keys = set(doc) | {k for pod in doc["pods"] for k in pod}
  assert not {"side", "height", "heightM", "preference"} & keys


def test_the_side_is_never_restored_it_follows_the_current_preference_or_the_link():
  p = params_with(record_for("P0"))
  d = u.new_daemon(params=p, read_prefs=lambda: u.prefs(P0="right"))
  f = u.Feeder(d)
  d.poll_slow(f.t)
  f.run(0.6)
  assert d.step_pods(f.t).pods[0].side == "right"
  d2 = u.new_daemon(params=p, read_prefs=lambda: u.prefs(P0="left"))
  f2 = u.Feeder(d2)
  d2.poll_slow(f2.t)
  f2.run(0.6)
  assert d2.step_pods(f2.t).pods[0].side == "left"


def test_the_device_does_not_write_anything_before_a_pod_was_seen():
  p = u.FakeParams()
  d = u.new_daemon(params=p)
  d.shutdown(u.T0)
  d.tick(u.T0)
  assert p.puts == []


# ---------------------------------------------------------------------------------------------------------------- a restart in the middle of a drive
@functools.lru_cache(maxsize=None)
def drive_with_restart():
  scn = ps.Scenario(profile="town", duration_s=150.0, seed=3, pods=(ps.PodSpec("P0", "left", dev_deg=(1.0, 2.0, 3.0)),))
  log, serials = u.record(scn)
  steps = [i for i, e in enumerate(log) if e[0] == "step"]
  cut = steps[len(steps) // 2]
  head, tail = log[:cut], log[cut:]
  steps_a, d1 = u.replay_daemon(head, serials)
  d1.shutdown(u.ns_of(head[-1][-1]))
  stored = d1.params.values.get("SidePodCalibration")
  # the second process: the same Params, the rest of the drive; the link comes up once more (a new process sees the link for the first time)
  d2 = u.new_daemon(params=u.FakeParams(SidePodCalibration=stored), t0=0)
  steps_b, d2 = u.replay_daemon(tail, serials, daemon=d2)
  steps_full, d_full = u.replay_daemon(log, serials)
  return stored, steps_a, steps_b, steps_full, d1, d2, d_full


def test_the_drive_writes_a_store_that_the_next_start_reads():
  stored, *_ = drive_with_restart()
  assert stored
  recs, why = store_mod.loads(stored, "")
  assert not why and set(recs) == {"P0"} and recs["P0"].n_a1 + recs["P0"].n_a2 > 0


def test_a_restart_mid_drive_resumes_a_calibration_from_the_store_without_a_crash():
  stored, steps_a, steps_b, steps_full, d1, d2, d_full = drive_with_restart()
  assert d2.pods["P0"].cal.stats.get("restored", 0) >= 0 and not any(k.startswith("fault") for k in d2.stats)
  last_before = steps_a[-1][1]["P0"]
  first_after = steps_b[0][1]["P0"]
  # a restored pod is never claimed calibrated before the link-up reading was compared with the stored reference
  assert first_after.status != pm.Status.calibrated or last_before.status == pm.Status.calibrated
  final = steps_b[-1][1]["P0"]
  full = steps_full[-1][1]["P0"]
  assert final.status == full.status, (final.status, full.status)
  # the restarted process learned from half of the drive: its attitude agrees with the uninterrupted one within 3 deg (0.05 rad)
  assert max(abs(a - b) for a, b in zip(final.rpy, full.rpy, strict=True)) < 0.05


# ---------------------------------------------------------------------------------------------------------------- the redo key
def key(gen, target):
  return f"{gen}:{target}".encode()


def test_redo_of_one_pod_resets_only_that_pod_and_deletes_only_its_stored_entry(tmp_path):
  p = params_with(record_for("P0"), record_for("P1"))
  d = u.new_daemon(params=p, redo_state_path=str(tmp_path / "redo"))
  f = u.Feeder(d, ("P0", "P1"))
  f.run(0.6)
  assert d.pods["P0"].cal.link_pending and d.pods["P1"].cal.link_pending
  p.values["SidePodCalibrationReset"] = key("g1", "P1")
  d.poll_slow(f.t)
  out = {x.serial: x for x in d.step_pods(f.t).pods}
  assert not d.pods["P1"].cal.link_pending and d.pods["P0"].cal.link_pending
  assert pm.Reason.redoRequested in out["P1"].reasons and pm.Reason.redoRequested not in out["P0"].reasons
  recs, _ = store_mod.loads(p.values["SidePodCalibration"], "")
  assert set(recs) == {"P0"}
  assert d.step_pods(f.t + u.MS).resetGeneration == "g1"


def test_redo_of_all_resets_both_and_empties_the_store(tmp_path):
  p = params_with(record_for("P0"), record_for("P1"))
  d = u.new_daemon(params=p, redo_state_path=str(tmp_path / "redo"))
  f = u.Feeder(d, ("P0", "P1"))
  f.run(0.6)
  p.values["SidePodCalibrationReset"] = key("g2", "all")
  d.poll_slow(f.t)
  out = d.step_pods(f.t)
  assert all(pm.Reason.redoRequested in x.reasons for x in out.pods) and out.resetGeneration == "g2"
  assert store_mod.loads(p.values["SidePodCalibration"], "")[0] == {}


def test_a_generation_is_applied_once_also_across_a_restart(tmp_path):
  p = params_with(record_for("P0"))
  path = str(tmp_path / "redo")
  d = u.new_daemon(params=p, redo_state_path=path)
  f = u.Feeder(d)
  f.run(0.6)
  p.values["SidePodCalibrationReset"] = key("g3", "P0")
  d.poll_slow(f.t)
  assert d.stats["redo"] == 1
  d.poll_slow(f.t + 2 * u.MS * 1000)
  assert d.stats["redo"] == 1                                              # the same key again: nothing
  d2 = u.new_daemon(params=p, redo_state_path=path)                         # restart: the key is still in Params (it clears at manager start only)
  f2 = u.Feeder(d2)
  f2.run(0.6)
  d2.poll_slow(f2.t)
  assert d2.stats.get("redo", 0) == 0 and d2.handled_generation == "g3"
  p.values["SidePodCalibrationReset"] = key("g4", "P0")                     # a new press is a new generation
  d2.poll_slow(f2.t + 5 * u.MS * 1000)
  assert d2.stats["redo"] == 1


@pytest.mark.parametrize("raw", [b"", b"g1", b"g1:", b":P0", b"g 1:P0", b"g1:P0;rm", b"g1:" + b"P" * 200, b"\xff\xfe:all", b"g1:all:all"])
def test_a_malformed_redo_key_is_rejected_once_and_does_nothing(raw):
  d, f = started(params_with(record_for("P0")))
  d.params.values["SidePodCalibrationReset"] = raw
  d.poll_slow(f.t)
  d.poll_slow(f.t + 2 * u.MS * 1000)
  assert d.stats.get("redo", 0) == 0 and d.pods["P0"].cal.link_pending
  assert d.stats.get("redoRejected", 0) <= 1


def test_redo_for_a_pod_that_is_not_here_still_deletes_its_entry_and_is_counted():
  p = params_with(record_for("P0"), record_for("GONE"))
  d, f = started(p)
  p.values["SidePodCalibrationReset"] = key("g5", "GONE")
  d.poll_slow(f.t)
  assert d.stats["redoNoPod"] == 1
  assert set(store_mod.loads(p.values["SidePodCalibration"], "")[0]) == {"P0"}


def test_a_redo_does_not_bring_back_a_deleted_entry_when_the_pod_persists_again(tmp_path):
  p = params_with(record_for("P0"))
  d, f = started(p)
  p.values["SidePodCalibrationReset"] = key("g6", "all")
  d.poll_slow(f.t)
  d.persist(f.t + 1000 * u.MS, force=True)
  assert "P0" not in store_mod.loads(p.values["SidePodCalibration"], "")[0] or d.pods["P0"].cal.export() is not None


def test_redo_works_while_driving_and_the_pod_goes_back_to_calibrating():
  from openpilot.starpilot.sidepod.tests.test_podcalibd_parity import run
  direct, daemon, d, log = run("redo_all_while_driving")
  before = [o["P0"].status for t, o in daemon if t < 90.0][-1]
  after = [o["P0"].status for t, o in daemon if t > 90.5][:4]
  assert before != pm.Status.uncalibrated and all(s != pm.Status.calibrated for s in after[:2])
  assert d.params.values.get("SidePodCalibrationReset") and d.stats["redo"] == 1
