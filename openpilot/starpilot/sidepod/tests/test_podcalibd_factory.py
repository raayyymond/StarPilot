"""podcalibd and the pod's factory record (POD_FACTORY_CAL.md 3.7; calibration design 4.6): what `PodLinkState.Pod` says about the record becomes
`factorySource` / `factoryCrc` and the reason `noFactoryRecord`.  A record that verified is reported (the jig id is the source) but, until the library
reads its lens, it earns NO range over the stub (interim, review of link-factory); every other case is `noFactoryRecord`, range 0 and `factorySource` "" (no fallback to the design lens: it exists only as an explicit stub record,
source 2, which reads "design" and keeps its floor).  The standard simulated drive gives the trusted range with a record and with the stub."""
import copy
import dataclasses
import functools
import json
from types import SimpleNamespace as NS

import pytest

from openpilot.starpilot.sidepod import calibration, podcalibd
from openpilot.starpilot.sidepod.podcal import record as podcal_record
from openpilot.starpilot.sidepod.podcal import msg as pm
from openpilot.starpilot.sidepod.preferences import PodEntry, Preferences
from openpilot.starpilot.sidepod.tests import factory_util as fu
from openpilot.starpilot.sidepod.tests import podcal_sim as ps
from openpilot.starpilot.sidepod.tests import podcalibd_util as u
from openpilot.starpilot.sidepod.tests.test_podcal_record import odd_document
from openpilot.starpilot.sidepod.tests.test_podcalibd_parity import compare


def lp(serial="P0", state="open", record=None, crc=None):
  rec = fu.record_for(serial) if record is None else record
  c = int.from_bytes(rec[284:288], "little") if crc is None and len(rec) == 288 else (crc or 0)
  return NS(serial=serial, factoryState=state, factoryRecord=rec, factoryCrc=c)


# ---------------------------------------------------------------------------------------------------- factory_from_link
def test_a_verified_record_gives_its_jig_id_and_crc():
  src, crc = podcalibd.factory_from_link(lp())
  assert src == "BOOTH-P1-R1" and crc == int.from_bytes(fu.record_for("P0")[284:288], "little")
  assert podcalibd.factory_from_link(lp(state="sealed"))[0] == "BOOTH-P1-R1"


def test_a_stub_record_reads_design():
  assert podcalibd.factory_from_link(lp(record=fu.record_for("P0", source=2)))[0] == "design"
  assert podcalibd.factory_from_link(lp(record=fu.record_for("P0", source=3)))[0] == "design"


@pytest.mark.parametrize("pod", [
  lp(state="none", record=b"", crc=0), lp(state="unsupported", record=b"", crc=0), lp(state="unknown", record=b"", crc=0),
  lp(state="corrupt", record=b"", crc=0), lp(state="rejected", record=b"", crc=0), lp(state="wrongSerial", record=b"", crc=0),
  lp(state="open", record=b"", crc=0),                                           # "open" but no record
  lp(state="open", record=fu.record_for("OTHER")),                                # podlinkd's check missed it: the library's own check binds the serial
  lp(state="open", record=fu.flip(fu.record_for("P0"), 100)),                     # crc broken
  lp(state="open", record=fu.record_for("P0", version=2)),                        # another version
  lp(state="open", crc=12345),                                                    # the crc field contradicts the record
  NS(serial="P0"),                                                                # an old podlinkd: the fields do not exist
])
def test_every_other_case_has_no_record(pod):
  assert podcalibd.factory_from_link(pod) == (None, 0)


# ---------------------------------------------------------------------------------------------------- the daemon, real capnp messages
def published(feeder, secs=2.0):
  out = feeder.run(secs)
  return {p.serial: p for p in out.pods}


def test_the_daemon_publishes_the_source_the_crc_and_the_reason_for_each_state():
  d = u.new_daemon(factory="link")
  f = u.Feeder(d, serials=("P0", "P1", "P2"), real=True)
  rec = fu.record_for("P0")
  f.factory = {"P0": ("open", rec, int.from_bytes(rec[284:288], "little")), "P1": ("none", b"", 0), "P2": ("corrupt", b"", 0)}
  f.link()
  pods = published(f)
  assert pods["P0"].factorySource == "BOOTH-P1-R1" and pods["P0"].factoryCrc == int.from_bytes(rec[284:288], "little")
  assert pm.Reason.noFactoryRecord not in pods["P0"].reasons
  for s in ("P1", "P2"):
    assert pods[s].factorySource == "" and pods[s].factoryCrc == 0
    assert pm.Reason.noFactoryRecord in pods[s].reasons
    assert [c.trustedRangeM for c in pods[s].cameras] == [0.0, 0.0] and pods[s].status != pm.Status.calibrated


def test_a_record_that_arrives_later_is_taken_and_one_that_goes_bad_is_dropped():
  d = u.new_daemon(factory="link")
  f = u.Feeder(d, real=True)
  assert pm.Reason.noFactoryRecord in published(f)["P0"].reasons
  rec = fu.record_for("P0")
  f.factory = {"P0": ("open", rec, int.from_bytes(rec[284:288], "little"))}
  f.link()
  p = published(f)["P0"]
  assert p.factorySource == "BOOTH-P1-R1" and pm.Reason.noFactoryRecord not in p.reasons
  f.factory = {"P0": ("corrupt", b"", 0)}
  f.link()
  p = published(f)["P0"]
  assert p.factorySource == "" and pm.Reason.noFactoryRecord in p.reasons
  assert d.stats.get("storeVoidFactory", 0) == 0                          # nothing was stored yet: nothing to void


def test_the_bytes_ride_only_some_messages_and_the_record_is_held_between_them():
  """podlinkd sends the 288 bytes when new and every 10 s; the messages between say open + crc and carry no bytes: the verified record is held, no flapping"""
  d = u.new_daemon(factory="link")
  f = u.Feeder(d, real=True)
  rec = fu.record_for("P0")
  crc = int.from_bytes(rec[284:288], "little")
  f.factory = {"P0": ("open", rec, crc)}
  f.link()
  assert published(f)["P0"].factorySource == "BOOTH-P1-R1"
  f.factory = {"P0": ("open", b"", crc)}                                    # the next 2 Hz messages: state and crc only
  for _ in range(6):
    f.link()
    p = published(f, 0.5)["P0"]
    assert p.factorySource == "BOOTH-P1-R1" and p.factoryCrc == crc and pm.Reason.noFactoryRecord not in p.reasons
  assert d.stats.get("factoryRecordInvalid", 0) == 0


def test_a_daemon_restarted_mid_drive_has_no_record_until_the_bytes_come_and_is_not_counted_as_bad():
  """podcalibd restarted: its first messages are bytes-less (podlinkd re-sends every 10 s): noFactoryRecord, range 0, no `factoryRecordInvalid`; the re-send fixes it"""
  d = u.new_daemon(factory="link")
  f = u.Feeder(d, real=True)
  rec = fu.record_for("P0")
  crc = int.from_bytes(rec[284:288], "little")
  f.factory = {"P0": ("open", b"", crc)}
  for _ in range(4):
    f.link()
    p = published(f, 0.5)["P0"]
    assert p.factorySource == "" and pm.Reason.noFactoryRecord in p.reasons and [c.trustedRangeM for c in p.cameras] == [0.0, 0.0]
  assert d.stats.get("factoryRecordInvalid", 0) == 0
  f.factory = {"P0": ("open", rec, crc)}                                    # the re-send
  f.link()
  p = published(f, 0.5)["P0"]
  assert p.factorySource == "BOOTH-P1-R1" and pm.Reason.noFactoryRecord not in p.reasons


def test_a_changed_crc_without_bytes_is_not_the_held_record_and_a_withdrawn_state_clears_it():
  d = u.new_daemon(factory="link")
  f = u.Feeder(d, real=True)
  rec = fu.record_for("P0")
  crc = int.from_bytes(rec[284:288], "little")
  f.factory = {"P0": ("open", rec, crc)}
  f.link()
  assert published(f)["P0"].factorySource == "BOOTH-P1-R1"
  f.factory = {"P0": ("open", b"", crc ^ 1)}                                 # another record is announced, its bytes not here yet
  f.link()
  assert published(f, 0.5)["P0"].factorySource == ""
  f.factory = {"P0": ("open", b"", crc)}                                     # the old crc again without bytes: still not held (it was dropped)
  f.link()
  assert published(f, 0.5)["P0"].factorySource == ""


def test_an_open_state_with_a_bad_record_is_counted():
  d = u.new_daemon(factory="link")
  f = u.Feeder(d, real=True)
  f.factory = {"P0": ("open", fu.record_for("OTHER"), 1)}
  f.link()
  published(f)
  assert d.stats.get("factoryRecordInvalid", 0) >= 1


# ---------------------------------------------------------------------------------------------------- the trusted range on the standard drive
DRIVE_S = 330.0


def drive():
  """the library's simulated town drive (as the parity test's clean_drive, long enough for the ceiling to reach the record's limit)"""
  scn = ps.Scenario(profile="town", duration_s=DRIVE_S, seed=3, pods=(ps.PodSpec("P0", "left", dev_deg=(1.0, 2.0, 3.0)),))
  log, serials = u.record(scn)
  return log, serials


def final_range(steps):
  return max(c.trustedRangeM for _, out in steps for p in out.values() for c in p.cameras)


@pytest.fixture(scope="module")
def runs():
  log, serials = drive()
  rec = fu.record_for("P0")
  crc = int.from_bytes(rec[284:288], "little")
  stub_direct = u.replay_direct(log, serials)                                                 # the library with the design-lens stub
  with_direct = u.replay_direct(log, serials, factory_source="design", factory_crc=crc)         # the library as the daemon drives it today: a record = the stub's floor
  trusting = u.replay_direct(log, serials, factory_source="BOOTH-P1-R1", factory_crc=crc)       # what the library WOULD do for a jig record (the follow-up, not today)
  stub_daemon, _ = u.replay_daemon(log, serials, daemon=u.new_daemon(t0=0))                     # the daemon: stub forced (the test harness way)
  link_daemon, d = u.replay_daemon(log, serials, daemon=u.new_daemon(t0=0, factory="link"), factory={"P0": ("open", rec, crc)})
  wrong_rec = fu.refresh_crc(fu.lens_changed(rec))
  wrong_crc = int.from_bytes(wrong_rec[284:288], "little")
  wrong_daemon, _ = u.replay_daemon(log, serials, daemon=u.new_daemon(t0=0, factory="link"), factory={"P0": ("open", wrong_rec, wrong_crc)})
  none_daemon, _ = u.replay_daemon(log, serials, daemon=u.new_daemon(t0=0, factory="link"))     # a pod that publishes no record (today's real pods)
  return dict(stub_direct=stub_direct, with_direct=with_direct, trusting=trusting, stub_daemon=stub_daemon, link_daemon=link_daemon, wrong_daemon=wrong_daemon,
              none_daemon=none_daemon, d=d, crc=crc, wrong_crc=wrong_crc)


def relabel(steps, label):
  return [(t, {s: dataclasses.replace(p, factorySource=label) for s, p in out.items()}) for t, out in steps]


def test_with_a_record_over_the_link_the_library_is_driven_with_the_stub_floor_and_the_message_says_what_was_received(runs):
  compare(relabel(runs["with_direct"], "BOOTH-P1-R1"), runs["link_daemon"])    # the daemon adds nothing else: every field of every step equals the library driven directly
  last = runs["link_daemon"][-1][1]["P0"]
  assert last.factorySource == "BOOTH-P1-R1" and last.factoryCrc == runs["crc"]


def test_a_record_buys_no_range_over_the_stub_until_the_library_uses_its_lens(runs):
  """INTERIM (review of link-factory): the library still computes with the design lens, so the record's trust must not exceed the stub's."""
  r_rec, r_stub = final_range(runs["link_daemon"]), final_range(runs["stub_daemon"])
  print(f"trusted range after the standard drive: stub {r_stub} m, record {r_rec} m; a library that trusted the jig id: {final_range(runs['trusting'])} m")
  assert r_stub <= 6.5 + 1e-9                                 # the design-lens stub: capped by its 1.0 deg floor
  assert abs(r_rec - r_stub) < 1e-9                           # a record: the same
  assert final_range(runs["trusting"]) >= 7.5                 # what the follow-up unlocks (calibration design 4.6, 8.0 m); shows the test drive can tell the two apart
  compare(runs["stub_direct"], runs["stub_daemon"])


def test_a_valid_crc_record_with_a_wrong_lens_block_gains_no_range(runs):
  """the unearned-trust case of the review: the crc and the serial are right, the lens numbers are not, and the library does not read them"""
  assert runs["wrong_crc"] != runs["crc"]
  last = runs["wrong_daemon"][-1][1]["P0"]
  assert last.factorySource == "BOOTH-P1-R1" and last.factoryCrc == runs["wrong_crc"]
  assert final_range(runs["wrong_daemon"]) <= final_range(runs["stub_daemon"]) + 1e-9 <= 6.5 + 1e-9


def test_a_pod_with_no_published_record_never_gets_a_range(runs):
  assert final_range(runs["none_daemon"]) == 0.0
  last = runs["none_daemon"][-1][1]["P0"]
  assert last.factorySource == "" and pm.Reason.noFactoryRecord in last.reasons        # the library keeps its status; the range and the reason say it (calibration design 2.2)
  assert all(c.trustedRangeM == 0.0 for c in last.cameras)


# ---------------------------------------------------------------------------------------------------- a daemon that starts while the pod is already linked
# podlinkd sends the 288 bytes only on a link-up, a change and every 10 s: a podcalibd that (re)starts in between sees state open + the crc and NO bytes.
# The stored calibration is kept or voided by comparing the record's crc, so the pod must not be built (and the store not judged) with "no record" in that gap.
from openpilot.starpilot.sidepod.podcal import store as store_mod  # noqa: E402
from openpilot.starpilot.sidepod.tests.test_podcalibd_persist import params_with, record_for  # noqa: E402


def late_start(stored_crc, secs_without_bytes=3.0):
  rec = fu.record_for("P0")
  crc = int.from_bytes(rec[284:288], "little")
  d = u.new_daemon(params=params_with(record_for("P0", crc=stored_crc)), factory="link")
  f = u.Feeder(d, real=True, factory={"P0": ("open", b"", crc)})     # the daemon's very first message already says open + crc, with no bytes
  f.run(secs_without_bytes)
  return d, f, rec, crc


def test_pending_record_builds_no_pod_and_judges_no_store_until_the_bytes_come():
  d, f, rec, crc = late_start(int.from_bytes(fu.record_for("P0")[284:288], "little"))
  assert "P0" not in d.pods and d.stats.get("storeVoidFactory", 0) == 0
  out = published(f, 0.3)
  assert "P0" not in out                                    # not published as a pod yet: no status, no "Pod moved", no reason
  assert d.stats.get("factoryRecordInvalid", 0) == 0


def test_late_start_with_a_stored_calibration_and_the_matching_record_keeps_the_store():
  crc = int.from_bytes(fu.record_for("P0")[284:288], "little")
  d, f, rec, _ = late_start(crc)
  f.factory = {"P0": ("open", rec, crc)}                    # the 10 s re-send
  f.link()
  f.run(0.6)
  cal = d.pods["P0"].cal
  assert cal.link_pending and cal.recal                      # restored: the gravity reference is carried over
  assert d.stats.get("storeVoidFactory", 0) == 0


def test_late_start_with_a_stored_calibration_of_another_record_voids_the_store_as_designed():
  crc = int.from_bytes(fu.record_for("P0")[284:288], "little")
  d, f, rec, _ = late_start(crc ^ 0x55)
  f.factory = {"P0": ("open", rec, crc)}
  f.link()
  f.run(0.6)
  assert not d.pods["P0"].cal.link_pending and d.stats["storeVoidFactory"] == 1


def test_bytes_that_never_come_end_in_the_no_record_path_with_a_counted_fault():
  crc = int.from_bytes(fu.record_for("P0")[284:288], "little")
  d, f, _, _ = late_start(crc, secs_without_bytes=podcalibd.FACTORY_PENDING_MAX_S - 1.0)
  assert "P0" not in d.pods                                  # still inside the wait
  f.run(3.0)                                                 # past it
  p = published(f, 0.3)["P0"]
  assert pm.Reason.noFactoryRecord in p.reasons and p.factorySource == "" and [c.trustedRangeM for c in p.cameras] == [0.0, 0.0]
  assert d.stats.get("factoryBytesNeverArrived", 0) == 1 and d.stats.get("storeVoidFactory", 0) == 1


def test_a_pod_with_no_record_at_all_is_not_made_to_wait():
  d = u.new_daemon(factory="link")
  f = u.Feeder(d, real=True)
  f.factory = {"P0": ("none", b"", 0)}
  f.link()
  f.run(0.6)
  assert "P0" in d.pods


# ---------------------------------------------------------------------------------------------------- a re-plug of a calibrated pod
def record_state(rec):
  """(factoryState, factoryRecord, factoryCrc) of a pod that serves the record `rec`"""
  return ("open", rec, int.from_bytes(rec[284:288], "little"))


MINE = record_state(fu.record_for("P0"))
OTHER = record_state(fu.refresh_crc(fu.lens_changed(fu.record_for("P0"))))   # valid, this serial, another content
NONE = ("none", b"", 0)
CORRUPT = ("corrupt", b"", 0)


@functools.cache
def calibrated_daemon():
  """(daemon, its last time in ns) after the standard drive with the record MINE; `Replug` works on a copy"""
  log, serials = drive()
  steps, d = u.replay_daemon(log, serials, daemon=u.new_daemon(t0=0, factory="link"), factory={"P0": MINE})
  assert steps[-1][1]["P0"].status == pm.Status.calibrated and final_range(steps[-1:]) > 0.0
  return d, u.ns_of(steps[-1][0])


class Replug:
  """the calibrated pod, and what the car and the link do next (real capnp messages)"""

  def __init__(self):
    d, self.t = calibrated_daemon()
    self.d = copy.deepcopy(d)
    self.d.factory_of = lambda lp: podcalibd.factory_from_link(lp, self.d.factory_held)
    self.up = self.pod.link_up_count

  @property
  def pod(self):
    return self.d.pods["P0"]

  @property
  def cal(self):
    return self.pod.cal

  def car(self, v):
    self.d.ingest(self.d.on_car_state, u.car_msg(self.t, v, v == 0.0, real=True), self.t)

  def link(self, factory, connected=True, secs=0.1, serial="P0"):
    self.t += int(secs * 1e9)
    applied = {"left": 1, "right": 2}.get(self.cal.applied_side) if connected else None
    pod = dict(serial=serial, slot=0, connected=connected, up=self.up, applied=applied, factory=factory)
    self.d.ingest(self.d.on_link_state, u.link_msg([pod], real=True), self.t)

  def replug(self, after, stopped, gap=0):
    """the cable out and in: at a stop for 5 s, or for a moment while moving.  gap: that many messages of a new USB session before the HELLO
    (`unknown`, not connected); then the link state of the pod's HELLO with the record `after`"""
    self.car(0.0 if stopped else 10.0)
    self.link(MINE, connected=False)
    self.up += 1
    for _ in range(gap):
      self.link(UNKNOWN, connected=False, secs=0.02)
    self.link(after, secs=5.0 if stopped else 0.1)

  def events(self):
    return [kind for _, kind in self.cal.moved_log]

  def out(self):
    return self.d.step_pods(self.t).pods[0]


UNKNOWN = ("unknown", b"", 0)


def ranges(pod):
  return [c.trustedRangeM for c in pod.cameras]


@pytest.mark.parametrize("after", [OTHER, NONE, CORRUPT], ids=["other", "none", "corrupt"])
def test_another_record_at_a_replug_at_a_stop_counts_as_moved(after):
  w = Replug()
  w.replug(after, stopped=True)
  assert w.events() == ["M1factory"]
  out = w.out()
  assert pm.Reason.mountChanged in out.reasons and ranges(out) == [0.0, 0.0]


def test_the_same_record_at_a_replug_at_a_stop_is_not_moved():
  w = Replug()
  w.replug(MINE, stopped=True)
  assert w.events() == [] and w.cal.tilt.ref is not None and w.cal.link_pending
  out = w.out()
  assert out.status == pm.Status.recalibrating and pm.Reason.mountChanged not in out.reasons and ranges(out) == [0.0, 0.0]


def restored_pod():
  """a daemon that has just started with a stored calibration of MINE: it holds the gravity reference and no estimate yet -> (daemon, feeder)"""
  d = u.new_daemon(params=params_with(record_for("P0", crc=MINE[2])), factory="link")
  f = u.Feeder(d, real=True, factory={"P0": MINE})
  f.run(0.6)
  cal = d.pods["P0"].cal
  assert cal.link_pending and cal.tilt.ref is not None and cal._estimate().r_wb is None
  return d, f


def replug_feeder(f, after):
  """at a stop: the cable out for 5 s, then the pod's HELLO with the record `after`"""
  f.connected["P0"] = False
  f.link()
  f.run(5.0)
  f.connected["P0"], f.up["P0"], f.factory["P0"] = True, 1, after
  f.link()


@pytest.mark.parametrize("after", [OTHER, NONE, CORRUPT], ids=["other", "none", "corrupt"])
def test_another_record_voids_a_held_gravity_reference_without_an_estimate(after):
  """the link-up has no estimate to compare: the held reference alone is what was learned with the old record"""
  d, f = restored_pod()
  replug_feeder(f, after)
  cal = d.pods["P0"].cal
  assert [k for _, k in cal.moved_log] == ["M1factory"] and cal.tilt.ref is None and not cal.link_pending
  out = d.step_pods(f.t).pods[0]
  assert pm.Reason.mountChanged in out.reasons and ranges(out) == [0.0, 0.0]


def test_the_same_record_keeps_a_held_gravity_reference_without_an_estimate():
  d, f = restored_pod()
  replug_feeder(f, MINE)
  cal = d.pods["P0"].cal
  assert cal.moved_log == [] and cal.tilt.ref is not None


# ---------------------------------------------------------------------------------------- `unknown` while not connected: "not asked yet"
# podlinkd clears its picture of a pod at every new USB session and fills it again at the pod's HELLO: in between it may publish `unknown`, not connected.
@pytest.mark.parametrize("gap", [1, 3])
def test_a_data_gap_in_motion_with_unknown_leaves_the_pod_calibrated(gap):
  w = Replug()
  before = w.out()
  w.car(10.0)
  w.link(MINE, connected=False)
  w.up += 1
  for _ in range(gap):
    w.link(UNKNOWN, connected=False, secs=0.02)
    out = w.out()
    assert ranges(out) == [0.0, 0.0] and (out.factorySource, out.factoryCrc) == (before.factorySource, before.factoryCrc)   # no range while not connected
  w.link(MINE)
  out = w.out()
  assert w.events() == [] and w.cal.tilt.ref is not None
  assert out.status == pm.Status.calibrated and pm.Reason.mountChanged not in out.reasons
  assert (out.factorySource, out.factoryCrc) == (before.factorySource, before.factoryCrc)


@pytest.mark.parametrize("gap", [1, 3])
def test_a_replug_at_a_stop_with_unknown_keeps_the_reference_for_the_link_up_check(gap):
  w = Replug()
  w.replug(MINE, stopped=True, gap=gap)
  assert w.events() == [] and w.cal.tilt.ref is not None and w.cal.link_pending
  out = w.out()
  assert out.status == pm.Status.recalibrating and pm.Reason.mountChanged not in out.reasons and ranges(out) == [0.0, 0.0]


@pytest.mark.parametrize("stopped", [True, False], ids=["at a stop", "moving"])
@pytest.mark.parametrize("after", [OTHER, NONE, CORRUPT], ids=["other", "none", "corrupt"])
def test_another_record_after_unknown_is_exactly_one_event(after, stopped):
  w = Replug()
  w.replug(after, stopped=stopped, gap=2)
  assert w.events() == ["M1factory"]
  out = w.out()
  assert pm.Reason.mountChanged in out.reasons and ranges(out) == [0.0, 0.0]


def test_unknown_from_a_connected_pod_still_means_no_record():
  """a podlinkd without the field says `unknown` for ever, also while connected"""
  w = Replug()
  w.car(10.0)
  w.link(UNKNOWN)
  out = w.out()
  assert w.events() == ["M1factory"] and (out.factorySource, out.factoryCrc) == ("", 0)
  assert pm.Reason.noFactoryRecord in out.reasons and ranges(out) == [0.0, 0.0]


def not_asked(d, t, serial="P0"):
  d.ingest(d.on_link_state, u.link_msg([dict(serial=serial, slot=0, connected=False, factory=UNKNOWN)], real=True), t)


def hello(d, t, factory=MINE, serial="P0", **more):
  d.ingest(d.on_link_state, u.link_msg([dict(serial=serial, slot=0, factory=factory) | more], real=True), t)


@pytest.mark.parametrize("gap", [1, 2, 5])
def test_a_start_that_sees_unknown_first_keeps_the_stored_calibration(gap):
  d = u.new_daemon(params=params_with(record_for("P0", crc=MINE[2])), factory="link")
  for i in range(gap):
    not_asked(d, u.T0 + i * 20_000_000)
    assert "P0" not in d.pods
  hello(d, u.T0 + 500_000_000)
  cal = d.pods["P0"].cal
  assert cal.link_pending and cal.recal and cal.tilt.ref is not None
  assert d.stats.get("storeVoidFactory", 0) == 0 and cal.moved_log == []


def test_a_start_that_sees_unknown_first_keeps_what_was_learned_with_the_file_standing_in(tmp_path):
  doc = odd_document()
  doc["podRecord"]["standsInForFactory"] = True
  (tmp_path / "P0.json").write_text(json.dumps(doc))
  basis = podcal_record.from_calibration(calibration.parse(doc), 1, {})[0].basis()
  stored = dataclasses.replace(record_for("P0", crc=basis), basis=basis)
  listed = Preferences(enabled=True, pods=(("P0", PodEntry("left", "P0.json")),))
  d = u.new_daemon(params=params_with(stored), factory="link", read_prefs=lambda: listed, read_record=podcalibd.file_record_reader(str(tmp_path)))
  for i in range(3):
    not_asked(d, u.T0 + i * 20_000_000)
    assert "P0" not in d.pods
  for i in range(1, 4):                                       # two agreeing messages settle the camera order
    hello(d, u.T0 + i * 500_000_000, NONE, applied=1, cameras=[(0, "rear", 1600, 1000), (1, "forward", 1600, 1000)])
  cal = d.pods["P0"].cal
  assert cal.factory_crc == basis and cal.link_pending and cal.tilt.ref is not None
  assert not [k for k in d.stats if k.startswith("storeVoid")]


def test_a_pod_that_is_never_asked_waits_at_most_the_bound_and_is_counted_once():
  d = u.new_daemon(factory="link")
  end = int(podcalibd.FACTORY_PENDING_MAX_S * 1e9)
  for t in range(0, end, 500_000_000):
    not_asked(d, u.T0 + t)
    assert "P0" not in d.pods
  for t in range(end, end + 3_000_000_000, 500_000_000):
    not_asked(d, u.T0 + t)
  out = d.step_pods(u.T0 + end + 3_000_000_000).pods[0]
  assert pm.Reason.noFactoryRecord in out.reasons and (out.factorySource, out.factoryCrc) == ("", 0) and ranges(out) == [0.0, 0.0]
  assert d.stats["factoryNeverAsked"] == 1 and "factoryBytesNeverArrived" not in d.stats


def test_another_serial_after_unknown_starts_from_nothing():
  w = Replug()
  w.car(0.0)
  w.link(MINE, connected=False)
  w.link(UNKNOWN, connected=False, secs=0.02, serial="P1")
  assert "P1" not in w.d.pods and not w.pod.connected
  theirs = record_state(fu.record_for("P1"))
  w.t += 100_000_000
  hello(w.d, w.t, theirs, serial="P1")
  new = w.d.pods["P1"].cal
  assert new is not w.cal and new.factory_crc == theirs[2] and new.tilt.ref is None and new.moved_log == []
  assert w.events() == []                                     # P0 keeps what it has for the day it returns
  assert ranges(w.d.step_pods(w.t).pods[-1]) == [0.0, 0.0]


@functools.cache
def drive_with_a_link_loss():
  """the standard drive with the link lost for 200 ms while moving, long after it calibrated -> (log, serials)"""
  log, serials = drive()
  i = next(i for i, ev in enumerate(log) if ev[0] == "car" and ev[-1] > 300.0 and ev[2] > 3.0)
  t = log[i][-1]
  j = next(j for j, ev in enumerate(log) if ev[-1] > t + 0.2)
  return log[:i + 1] + [("disconnect", "P0", t, t)] + log[i + 1:j] + [("connect", "P0", t + 0.2, t + 0.2)] + log[j:], serials


def test_a_200_ms_link_loss_in_motion_reads_the_same_with_and_without_unknown(monkeypatch):
  log, serials = drive_with_a_link_loss()

  def run():
    return u.replay_daemon(log, serials, daemon=u.new_daemon(t0=0, factory="link"), factory={"P0": MINE})

  plain, _ = run()                                             # the down message still carries the record
  down, make = [], u.link_msg

  def link_msg(pods, real=False):
    for p in pods:
      if not p.get("connected", True):
        down.append(p["serial"])
        p["factory"] = UNKNOWN
    return make(pods, real)

  monkeypatch.setattr(u, "link_msg", link_msg)
  steps, d = run()
  assert down and d.pods["P0"].cal.stats["shortOutage"] >= 1
  assert d.pods["P0"].cal.moved_log == [] and steps[-1][1]["P0"].status == pm.Status.calibrated
  compare(plain, steps)


def test_a_pod_that_left_the_list_waits_again_when_it_returns():
  """`unknown`, the pod gone from the link state for 20 s, `unknown` again: the wait starts afresh, so the stored calibration is still there at the HELLO"""
  d = u.new_daemon(params=params_with(record_for("P0", crc=MINE[2])), factory="link")
  not_asked(d, u.T0)
  d.ingest(d.on_link_state, u.link_msg([], real=True), u.T0 + 500_000_000)
  back = u.T0 + 20_500_000_000
  not_asked(d, back)
  assert "P0" not in d.pods
  not_asked(d, back + int(podcalibd.FACTORY_PENDING_MAX_S * 1e9) - 100_000_000)
  assert "P0" not in d.pods
  hello(d, back + int(podcalibd.FACTORY_PENDING_MAX_S * 1e9) - 50_000_000)
  cal = d.pods["P0"].cal
  assert cal.link_pending and cal.tilt.ref is not None and cal.moved_log == []
  assert d.stats.get("storeVoidFactory", 0) == 0 and "factoryNeverAsked" not in d.stats


def test_a_new_pod_that_is_not_connected_but_says_none_is_built_at_once():
  """only `unknown` means "not asked": any other state of a disconnected pod is what the pod said"""
  d = u.new_daemon(factory="link")
  hello(d, u.T0, NONE, connected=False)
  assert "P0" in d.pods and "P0" not in d.factory_pending_since


FILE_SHOWN = dict(applied=1, cameras=[(0, "rear", 1600, 1000), (1, "forward", 1600, 1000)])


@pytest.mark.parametrize("after,events", [(NONE, 0), (MINE, 1), (CORRUPT, 1), (UNKNOWN, 1)], ids=["none", "a real record", "corrupt", "unknown while connected"])
def test_a_replug_while_the_file_stands_in(tmp_path, after, events):
  """a restored calibration learned with the calibration file standing in; the cable out and in: through the gap the file stays in force and there is no
  range; the HELLO's `none` changes nothing, everything else is one event"""
  doc = odd_document()
  doc["podRecord"]["standsInForFactory"] = True
  (tmp_path / "P0.json").write_text(json.dumps(doc))
  basis = podcal_record.from_calibration(calibration.parse(doc), 1, {})[0].basis()
  stored = dataclasses.replace(record_for("P0", crc=basis), basis=basis)
  listed = Preferences(enabled=True, pods=(("P0", PodEntry("left", "P0.json")),))
  d = u.new_daemon(params=params_with(stored), factory="link", read_prefs=lambda: listed, read_record=podcalibd.file_record_reader(str(tmp_path)))
  t = u.T0
  for _ in range(3):
    t += 500_000_000
    hello(d, t, NONE, **FILE_SHOWN)
  cal = d.pods["P0"].cal
  assert cal.factory_crc == basis and cal.tilt.ref is not None and cal.moved_log == []
  source = d.step_pods(t).pods[0].factorySource

  def shows_the_file():
    out = d.step_pods(t).pods[0]
    assert (out.factorySource, out.factoryCrc) == (source, basis) and ranges(out) == [0.0, 0.0] and cal.moved_log == []

  t += 500_000_000
  hello(d, t, NONE, connected=False)
  shows_the_file()
  for _ in range(3):
    t += 20_000_000
    not_asked(d, t)
    shows_the_file()
  for _ in range(3):
    t += 500_000_000
    hello(d, t, after, up=1, **FILE_SHOWN)
  assert [k for _, k in cal.moved_log] == ["M1factory"] * events
  out = d.step_pods(t).pods[0]
  assert ranges(out) == [0.0, 0.0] and (pm.Reason.mountChanged in out.reasons) == bool(events)
  if not events:
    assert (out.factorySource, out.factoryCrc) == (source, basis) and cal.tilt.ref is not None
