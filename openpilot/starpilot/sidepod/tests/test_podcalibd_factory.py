"""podcalibd and the pod's factory record (POD_FACTORY_CAL.md 3.7; calibration design 4.6): what `PodLinkState.Pod` says about the record becomes
`factorySource` / `factoryCrc` and the reason `noFactoryRecord`.  A record that verified is used (the jig id is the source, the range loses the design-lens
floor); every other case is `noFactoryRecord`, range 0 and `factorySource` "" (no fallback to the design lens: it exists only as an explicit stub record,
source 2, which reads "design" and keeps its floor).  The standard simulated drive gives the trusted range with a record and with the stub."""
from types import SimpleNamespace as NS

import pytest

from openpilot.starpilot.sidepod import podcalibd
from openpilot.starpilot.sidepod.podcal import msg as pm
from openpilot.starpilot.sidepod.tests import factory_util as fu
from openpilot.starpilot.sidepod.tests import podcal_sim as ps
from openpilot.starpilot.sidepod.tests import podcalibd_util as u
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
  with_direct = u.replay_direct(log, serials, factory_source="BOOTH-P1-R1", factory_crc=crc)    # the library with a record
  stub_daemon, _ = u.replay_daemon(log, serials, daemon=u.new_daemon(t0=0))                     # the daemon: stub forced (the test harness way)
  link_daemon, d = u.replay_daemon(log, serials, daemon=u.new_daemon(t0=0, factory="link"), factory={"P0": ("open", rec, crc)})
  none_daemon, _ = u.replay_daemon(log, serials, daemon=u.new_daemon(t0=0, factory="link"))     # a pod that publishes no record (today's real pods)
  return dict(stub_direct=stub_direct, with_direct=with_direct, stub_daemon=stub_daemon, link_daemon=link_daemon, none_daemon=none_daemon, d=d, crc=crc)


def test_with_a_record_over_the_link_the_range_is_the_librarys_range_with_a_record(runs):
  compare(runs["with_direct"], runs["link_daemon"])           # the daemon adds nothing: every field of every step equals the library driven directly
  last = runs["link_daemon"][-1][1]["P0"]
  assert last.factorySource == "BOOTH-P1-R1" and last.factoryCrc == runs["crc"]


def test_the_record_lifts_the_trusted_range_over_the_stub(runs):
  r_rec, r_stub = final_range(runs["link_daemon"]), final_range(runs["stub_daemon"])
  print(f"trusted range after the standard drive: stub {r_stub} m, record {r_rec} m")
  assert r_stub <= 6.5 + 1e-9                                 # the design-lens stub: capped by its 1.0 deg floor
  assert r_rec >= 7.5 and r_rec <= 8.0 + 1e-9                 # a record: calibration design 4.6 (8.0 m once the ceiling allows it)
  assert r_rec > r_stub
  compare(runs["stub_direct"], runs["stub_daemon"])


def test_a_pod_with_no_published_record_never_gets_a_range(runs):
  assert final_range(runs["none_daemon"]) == 0.0
  last = runs["none_daemon"][-1][1]["P0"]
  assert last.factorySource == "" and pm.Reason.noFactoryRecord in last.reasons        # the library keeps its status; the range and the reason say it (calibration design 2.2)
  assert all(c.trustedRangeM == 0.0 for c in last.cameras)
