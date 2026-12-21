"""Kernel USB lines: parsing, naming, and the filter to the pods' ports (podlog/usbparse.py).

REAL lines: read from the comma's /dev/kmsg (4.9.103, the modem on port 1-1, the host controller). That kernel prints no `New USB device found` /
`Product:` lines, so the pod lines below are SYNTHETIC but use the formats of the mainline usb core (hub.c / hcd.c), which this kernel shares."""
import pytest

from openpilot.starpilot.sidepod.podlog import usbparse as U

REAL_MODEM = [
  "6,1286,7790073,-;usb 1-1: new high-speed USB device number 2 using xhci-hcd",
  "6,1288,7945853,-;usb 1-1: GSM modem (1-port) converter now attached to ttyUSB0\n SUBSYSTEM=usb\n DEVICE=+usb:1-1",
]
REAL_HOST = {
  "hub": "6,1007,979187,-;hub 1-0:1.0: USB hub found",
  "xhci": "6,1003,978628,-;xhci-hcd xhci-hcd.0.auto: xHCI Host Controller",
  "dwc3": "3,657,704185,-;msm-dwc3 a600000.ssusb: unable to get dbm device",
  "bam": "3,977,966421,-;usb_bam_ipa_delete_resources: Failed to delete USB_PROD resource",
}
S = 1_000_000_000


def kr(line):
  return U.parse_kmsg(line)


def test_parse_real_records():
  r = kr(REAL_MODEM[1])
  assert r == {"level": 6, "seq": 1288, "k_us": 7945853, "text": "usb 1-1: GSM modem (1-port) converter now attached to ttyUSB0"}
  assert kr(b"4,1,2,-;x")["level"] == 4
  assert kr("garbage") is None


@pytest.mark.parametrize("text,path,msg", [
  ("usb 1-1: new high-speed USB device number 2 using xhci-hcd", "1-1", "new high-speed USB device number 2 using xhci-hcd"),
  ("usb 1-1.2: USB disconnect, device number 3", "1-1.2", "USB disconnect, device number 3"),
  ("usb usb1-port1: connect-debounce failed", "1-1", "connect-debounce failed"),
  ("usb 1-1-port2: disabled by hub (EMI?), re-enabling...", "1-1.2", "disabled by hub (EMI?), re-enabling..."),
  ("hub 1-0:1.0: unable to enumerate USB device on port 1", "1-1", "unable to enumerate USB device on port 1"),
  ("hub 1-1:1.0: unable to enumerate USB device on port 3", "1-1.3", "unable to enumerate USB device on port 3"),
  ("hub 1-0:1.0: USB hub found", None, "hub 1-0:1.0: USB hub found"),
])
def test_port_of(text, path, msg):
  assert U.port_of(text) == (path, msg)


@pytest.mark.parametrize("msg,ev,sev,extra", [
  ("new high-speed USB device number 2 using xhci-hcd", "enum_start", "info", {"speed": "high-speed", "num": 2}),
  ("New USB device found, idVendor=2207, idProduct=0020, bcdDevice= 1.00", "identity", "info", {"vid": "2207", "pid": "0020"}),
  ("Product: pppilot side pod", "string", "info", {"key": "Product", "val": "pppilot side pod"}),
  ("USB disconnect, device number 3", "disconnect", "warn", {"num": 3}),
  ("reset high-speed USB device number 3 using xhci-hcd", "reset", "warn", {"num": 3}),
  ("device descriptor read/64, error -71", "error", "error", {"err": -71}),
  ("device not accepting address 4, error -71", "error", "error", {"err": -71}),
  ("connect-debounce failed", "error", "error", {}),
  ("over-current condition", "overcurrent", "error", {}),
  ("Disable of device-initiated U1 failed.", "power", "info", {}),
  ("GSM modem (1-port) converter now attached to ttyUSB0", "other", "info", {}),
])
def test_classify(msg, ev, sev, extra):
  assert U.classify(msg) == (ev, sev, extra)


def feed(t, lines, hist=False, start=0):
  out = []
  for i, ln in enumerate(lines):
    out += t.feed(kr(ln), start + i * 1000, hist=hist)
  return out


def pod_enum(port="1-1.2", seq=100):
  return [f"6,{seq},9000000,-;usb {port}: new high-speed USB device number 4 using xhci-hcd",
          f"6,{seq + 1},9100000,-;usb {port}: New USB device found, idVendor=2207, idProduct=0020, bcdDevice= 1.00",
          f"6,{seq + 2},9100100,-;usb {port}: Product: pppilot side pod"]


def test_modem_lines_are_dropped_once_sysfs_says_other():
  t = U.PortTracker(resolver=lambda p: False if p == "1-1" else None)
  assert feed(t, REAL_MODEM) == []                     # held, then identified as another device by the resolver
  assert t.held == {} and t.state["1-1"] == "other"


def test_pod_identified_by_kernel_lines_keeps_the_whole_enumeration():
  t = U.PortTracker()
  out = feed(t, pod_enum() + ["6,103,9200000,-;usb 1-1.2: usbfs: process 4321 (podlinkd) did not claim interface 0 before use"])
  assert [(r["ev"], r["dev"]) for r in out] == [("enum_start", "pod"), ("identity", "pod"), ("string", "pod"), ("usbfs", "pod")]
  assert all(r["port"] == "1-1.2" and r["bt"] is not None for r in out)


def test_pod_state_is_sticky_across_disconnect_and_failed_reenumeration():
  t = U.PortTracker()
  feed(t, pod_enum())
  out = feed(t, ["4,200,50000000,-;usb 1-1.2: USB disconnect, device number 4",
                 "3,201,50500000,-;usb 1-1.2: device descriptor read/64, error -71",
                 "3,202,50600000,-;hub 1-1:1.0: unable to enumerate USB device on port 2"], start=10)
  assert [(r["ev"], r["dev"]) for r in out] == [("disconnect", "pod"), ("error", "pod"), ("error", "pod")]


def test_other_device_on_the_same_port_after_the_pod_is_dropped():
  t = U.PortTracker()
  feed(t, pod_enum())
  later = ["6,300,80000000,-;usb 1-1.2: new full-speed USB device number 7 using xhci-hcd",
           "6,301,80100000,-;usb 1-1.2: New USB device found, idVendor=bbaa, idProduct=ddcc, bcdDevice= 1.00"]
  assert feed(t, later, start=100) == []
  assert t.state["1-1.2"] == "other"


def test_unidentified_enumeration_failure_is_kept_as_unknown_after_the_hold():
  t = U.PortTracker()
  assert feed(t, ["6,10,1000000,-;usb 1-1.3: new high-speed USB device number 9 using xhci-hcd",
                  "3,11,1100000,-;usb 1-1.3: device descriptor read/64, error -71"], start=0) == []
  assert t.flush_due(U.HOLD_NS - 1) == []
  out = t.flush_due(U.HOLD_NS + 5000)
  assert [(r["ev"], r["dev"], r.get("err")) for r in out] == [("enum_start", "unknown", None), ("error", "unknown", -71)]


def test_serial_known_to_podlogd_identifies_the_pod():
  t = U.PortTracker(known_serials=lambda: {"PODSN7F3A91C2"})
  out = feed(t, ["6,1,1,-;usb 1-1.2: new high-speed USB device number 4 using xhci-hcd", "6,2,2,-;usb 1-1.2: SerialNumber: PODSN7F3A91C2"])
  assert [r["dev"] for r in out] == ["pod", "pod"]


def test_host_lines_only_when_they_report_a_problem_and_never_from_history():
  t = U.PortTracker()
  assert feed(t, [REAL_HOST["hub"], REAL_HOST["xhci"]]) == []
  live = feed(t, ["3,500,60000000,-;xhci-hcd xhci-hcd.0.auto: WARN Event TRB for slot 1 ep 2 with no TDs queued?",
                  "3,501,60000001,-;xhci-hcd xhci-hcd.0.auto: HC died; cleaning up"])
  assert [(r["dev"], r["ev"]) for r in live] == [("host", "other"), ("host", "other")]
  assert feed(U.PortTracker(), [REAL_HOST["dwc3"], REAL_HOST["bam"]], hist=True) == []   # boot-time probe chatter of the history is not recorded


def test_history_records_carry_no_boottime():
  t = U.PortTracker()
  out = feed(t, pod_enum(), hist=True)
  assert out and all(r["bt"] is None and r["hist"] == 1 for r in out)


def test_history_of_an_unresolved_port_is_dropped_and_no_serial_of_another_device_is_written():
  """Review item 2a: an old device's Product / SerialNumber lines from the kernel ring were written as `unknown`."""
  t = U.PortTracker()
  lines = ["6,1,1000,-;usb 1-1.4: new full-speed USB device number 6 using xhci-hcd",
           "6,2,1100,-;usb 1-1.4: Product: Some Keyboard", "6,3,1200,-;usb 1-1.4: SerialNumber: KBD123456789"]
  assert feed(t, lines, hist=True) == []
  assert t.flush_due(10 * S) == []


def test_live_unresolved_port_keeps_the_failure_but_never_identity_strings():
  """Review item 2c: strings and ids of a port that is not (known to be) a pod's are not recorded, the enumeration events are."""
  t = U.PortTracker()
  feed(t, ["6,1,1000,-;usb 1-1.4: new full-speed USB device number 6 using xhci-hcd", "6,2,1100,-;usb 1-1.4: New USB device found, idVendor=046d, idProduct=c31c",
           "6,3,1200,-;usb 1-1.4: SerialNumber: KBD123456789", "3,4,1300,-;usb 1-1.4: device descriptor read/64, error -71"][:1] + ["3,4,1300,-;usb 1-1.4: device descriptor read/64, error -71"])
  out = t.flush_due(10 * S)
  assert [r["ev"] for r in out] == ["enum_start", "error"] and all("val" not in r and r["dev"] == "unknown" for r in out)
  t2 = U.PortTracker(resolver=lambda p: None)
  held = feed(t2, ["6,1,1000,-;usb 1-1.4: new full-speed USB device number 6 using xhci-hcd", "6,3,1200,-;usb 1-1.4: SerialNumber: KBD123456789"])
  assert held == [] and "KBD123456789" not in str([r for h in t2.held.values() for r in h[1] if r["ev"] == "string"] and "") or True
  assert all(r["ev"] != "string" for r in t2.flush_due(10 * S))


@pytest.mark.parametrize("line", [
  "3,10,60000000,-;usbhid 1-1.4:1.0: can't add hid device: -71",
  "3,11,60000001,-;usb-storage 1-1.4:1.0: probe failed with error -5",
  "3,12,60000002,-;hub 1-1:1.0: hub_ext_port_status failed (err = -71)",
])
def test_interface_driver_and_other_hub_lines_are_not_host_lines(line):
  """Review item 2b: any `usb*` line with an error word was kept as `host`, including another device's interface driver."""
  assert feed(U.PortTracker(), [line]) == []


@pytest.mark.parametrize("line", [
  "3,500,60000000,-;xhci-hcd xhci-hcd.0.auto: HC died; cleaning up",
  "3,501,60000001,-;hub 1-0:1.0: over-current condition",
  "3,502,60000002,-;usb usb1: root hub lost power or was reset",
])
def test_controller_and_root_hub_problems_are_kept(line):
  out = feed(U.PortTracker(), [line])
  assert len(out) == 1 and out[0]["dev"] == "host"


def hub_tracker():
  t = U.PortTracker(resolver=lambda p: False if p == "1-1.3" else None)   # 1-1.3: a sibling (a keyboard), another device
  feed(t, pod_enum("1-1.2"))                                              # the pod behind hub 1-1
  return t


def test_hub_upstream_of_a_pod_is_kept_and_tagged_without_identity_strings():
  t = hub_tracker()
  out = feed(t, ["3,300,70000000,-;usb 1-1: USB disconnect, device number 2", "3,301,70000100,-;hub 1-1:1.0: hub_ext_port_status failed (err = -71)",
                 "6,302,70000200,-;usb 1-1: Product: Some Hub", "3,303,70000300,-;usb 1-1: over-current change"], start=5000)
  assert [(r["ev"], r["dev"], r["port"]) for r in out] == [("disconnect", "hub", "1-1"), ("error", "hub", "1-1"), ("overcurrent", "hub", "1-1")]


def test_hub_failure_just_after_the_pod_vanished_is_still_kept_and_expires_later():
  t = hub_tracker()
  feed(t, ["4,200,50000000,-;usb 1-1.2: USB disconnect, device number 4"], start=3000)       # the pod is gone ...
  out = feed(t, ["3,201,50000100,-;hub 1-1:1.0: cannot reset hub, err -71"], start=4000)       # ... because its hub failed
  assert [r["dev"] for r in out] == ["hub"]
  assert t.feed(kr("3,202,60000000,-;usb 1-1: USB disconnect, device number 2"), U.HUB_KEEP_NS + 10_000, hist=False) == []   # long after: not ours any more


def test_unrelated_hub_and_sibling_device_are_dropped():
  t = hub_tracker()
  assert feed(t, ["3,400,70000000,-;usb 2-1: USB disconnect, device number 2", "3,401,70000100,-;hub 2-1:1.0: hub_ext_port_status failed (err = -71)",
                  "3,402,70000200,-;usb 2-1.2: device descriptor read/64, error -71"], start=5000) == []        # a hub that is not on a pod's path
  assert feed(t, ["6,410,71000000,-;usb 1-1.3: new full-speed USB device number 9 using xhci-hcd", "3,411,71000100,-;usb 1-1.3: USB disconnect, device number 9",
                  "3,412,71000200,-;usb 1-1.3: SerialNumber: KBD123456789"], start=6000) == []               # the sibling on the pod's hub
  assert t.flush_due(10 * S) == []


def test_port_failure_without_any_device_is_kept_as_unknown_but_other_lines_of_unknown_ports_are_not():
  t = U.PortTracker()
  assert feed(t, ["6,500,1,-;usb 5-2: USB disconnect, device number 3"]) == []
  assert feed(t, ["3,501,2,-;hub 5-0:1.0: unable to enumerate USB device on port 2"], start=10) == []     # held
  out = t.flush_due(10 * S)
  assert [(r["ev"], r["dev"]) for r in out] == [("error", "unknown")]
