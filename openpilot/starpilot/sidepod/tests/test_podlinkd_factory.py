"""podlinkd and the pod's factory record (POD_FACTORY_CAL.md 3.1 / 3.7): the record rides in the pod's HELLO; podlinkd checks it (magic, version, size,
crc32, the pod's own serial) and publishes `factoryState` / `factoryRecord` / `factoryCrc` in `PodLinkState.Pod`.  Absent, corrupt, another unit's,
rejected, an old pod build: each reads its own state, the record is never published unless it verified, the link carries on regardless, and a re-plug
fetches again.  The pods are the vendored core's fakepod (`--factory MODE`, stdin `factory MODE`)."""
import struct
import zlib

import pytest

from openpilot.starpilot.sidepod.tests.test_podlinkd_util import make_bench, podlinkd_bin, fakepod_bin  # noqa: F401  (fixtures)
from openpilot.starpilot.sidepod.tests.test_podlinkd_util import prefs_doc  # noqa: F401


from openpilot.starpilot.sidepod.tests.factory_util import record_for as golden  # noqa: E402  what fakepod serves for a serial


def up(b, serial, **opts):
  pod = b.add_pod(serial, **opts)
  b.set_prefs(prefs_doc({serial: "left"}))
  b.start()
  b.wait_active(serial)
  return pod


def state_of(b, serial):
  p = b.pod_state(serial)
  return str(p.factoryState), bytes(p.factoryRecord), int(p.factoryCrc)


@pytest.mark.parametrize("mode,state", [("none", "unsupported"), ("empty", "none"), ("corrupt", "corrupt"), ("other", "wrongSerial"),
                                        ("badcrc", "rejected"), ("badver", "rejected")])
def test_every_way_a_record_can_be_missing_or_bad_has_its_own_state_and_no_record(make_bench, mode, state):
  b = make_bench()
  up(b, "PF1", factory=mode)
  b.wait_for(lambda: str(b.pod_state("PF1").factoryState) == state, 10, f"factoryState {state}")
  st, rec, crc = state_of(b, "PF1")
  assert st == state and rec == b"" and crc == 0
  p = b.pod_state("PF1")                      # the link is untouched: the pod is configured, active, and the clock locks
  assert p.connected and str(p.state) == "active" and not p.protocolMismatch
  b.wait_locked("PF1")


@pytest.mark.parametrize("mode,source", [("valid", 1), ("design", 2)])
def test_a_valid_record_is_published_verbatim_with_its_crc(make_bench, mode, source):
  b = make_bench()
  up(b, "PF2", factory=mode)
  b.wait_for(lambda: str(b.pod_state("PF2").factoryState) == "open", 10, "factoryState open")
  st, rec, crc = state_of(b, "PF2")
  want = golden("PF2", source)
  assert rec == want and len(rec) == 288
  assert crc == struct.unpack_from("<I", want, 284)[0] == zlib.crc32(want[:284]) & 0xFFFFFFFF
  b.wait_locked("PF2")


def test_the_record_follows_the_pod_through_a_replug_and_a_swap_of_the_store(make_bench):
  b = make_bench()
  pod = up(b, "PF3", factory="empty")
  b.wait_for(lambda: str(b.pod_state("PF3").factoryState) == "none", 10, "none")
  pod.cmd("factory valid")
  pod.cmd("disconnect")                       # re-plug: a new link-up, a new HELLO
  b.wait_for(lambda: str(b.pod_state("PF3").factoryState) == "open" and b.pod_state("PF3").connected, 20, "open after the re-plug")
  assert state_of(b, "PF3")[1] == golden("PF3")
  pod.cmd("factory corrupt")                  # a record that goes bad is withdrawn at the next link-up: never a stale copy
  pod.cmd("disconnect")
  b.wait_for(lambda: str(b.pod_state("PF3").factoryState) == "corrupt" and b.pod_state("PF3").connected, 20, "corrupt after the re-plug")
  assert state_of(b, "PF3")[1:] == (b"", 0)
  pod.cmd("factory valid")                    # and a pod process restart (new session, same link) is picked up too
  pod.cmd("restart")
  b.wait_for(lambda: str(b.pod_state("PF3").factoryState) == "open", 20, "open after a pod restart")


def test_two_pods_each_hold_their_own_record(make_bench):
  b = make_bench()
  p1 = b.add_pod("PF4", factory="valid")
  p2 = b.add_pod("PF5", factory="design")
  b.set_prefs(prefs_doc({"PF4": "left", "PF5": "right"}))
  b.start()
  b.wait_for(lambda: all(b.pod_state(s) and str(b.pod_state(s).factoryState) == "open" for s in ("PF4", "PF5")), 15, "both open")
  assert state_of(b, "PF4")[1] == golden("PF4", 1) and state_of(b, "PF5")[1] == golden("PF5", 2)
  del p1, p2


def test_the_record_rides_the_2hz_message_and_adds_no_service(make_bench):
  """what is published, and how often: the 288 bytes ride the existing 2 Hz podLinkState message (no service of their own)"""
  b = make_bench()
  up(b, "PF6", factory="valid")
  b.wait_for(lambda: str(b.pod_state("PF6").factoryState) == "open", 10, "open")
  n0 = b.collector.count("podLinkState")
  b.settle(4.0)
  n = b.collector.count("podLinkState") - n0
  assert 6 <= n <= 10                         # about 2 Hz
  raw = b.collector.raw["podLinkState"][-1][1]
  assert len(raw) < 4096                      # a whole message with one pod and its record: far inside the queue's slot


def test_an_old_podlinkd_still_links_a_pod_that_serves_a_record(make_bench):
  """old comma, new pod: the podlinkd built from the sources before this change (PODLINKD_OLD_BIN, see lfr1/old_podlinkd.sh) ignores the two new HELLO TLVs
  as unknown ones: the pod is configured, active and locked as ever; its message simply has no factory state (the default `unknown`, no record)"""
  import os
  old = os.environ.get("PODLINKD_OLD_BIN")
  if not old:
    pytest.skip("PODLINKD_OLD_BIN not set")
  b = make_bench()
  b.podlinkd_bin = old
  up(b, "PF7", factory="valid")
  b.wait_locked("PF7")
  p = b.pod_state("PF7")
  assert p.connected and str(p.state) == "active" and not p.protocolMismatch
  assert str(p.factoryState) == "unknown" and bytes(p.factoryRecord) == b"" and p.factoryCrc == 0
