"""Forbidden tokens and stock canaries of the upload-isolation proof (docs POD_UPLOAD_ISOLATION.md 8.3).

Everything here is a literal on purpose: the proof must not import the registry it checks (`common/pod_isolation.py`), or a wrong registry
would also weaken the test. Do not weaken a token to get green; report instead.
"""
SERIALS = ("PODSN7F3A91C2", "PODSN11D0E5B8")
USB_VENDOR, USB_PRODUCT = 0x2207, 0x0020
POD_USB_STRING = "pppilot side pod"              # product (pod-gadget.sh); the production manufacturer string is added by device check D11
PAYLOAD_MARK = "PODMARK1"                        # first uint64 of every pod message that has no text field
LOG_MARK = "PODLOGMARK_"                         # + level, in every pod log line
VALUE_MARK = "PODVALUE_"                         # + key, the value of every SidePod* Params key
STOCK_CANARY = "STOCKCANARY_"                    # + channel, in every stock channel of the scan set

# (token, case_sensitive). The bare word `sidepod` is deliberately not a token: it is also a branch name (design 8.3).
FORBIDDEN: tuple[tuple[str, bool], ...] = (
  *((s, False) for s in SERIALS),
  (POD_USB_STRING, False),
  ("idVendor=2207", False), ("idProduct=0020", False), ("2207:0020", False),
  ("podlinkd", False), ("podlogd", False), ("podtrackd", False), ("podcalibd", False), ("sidepod.supervisor", False),
  ("starpilot/sidepod", False), ("starpilot.sidepod", False), ("starpilot_sidepod", False), ("/podlog", False),
  ("podlog.zst", False), ("pod_lf", False), ("pod_lr", False), ("pod_rf", False), ("pod_rr", False), ("pod_index", False),
  ("SidePod", True),                              # every pod Params key name, see test_static.T-PARAM
  (VALUE_MARK, False), (LOG_MARK, False), (PAYLOAD_MARK, False),
)

SERVICES_WITH_SERIAL = ("podLinkState", "podCalibration")   # pod services whose payload carries a serial text
