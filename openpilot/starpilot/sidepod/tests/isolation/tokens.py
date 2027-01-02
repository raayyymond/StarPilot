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
GREY_MARK = "FAKEPOD-GREY-PIC"                  # first bytes of every picture of a made-up pod (fakepod.cpp)
FACTORY_JIG = "BOOTH-P1-R1"                      # jig id inside the factory record every world pod serves (fakepod --factory valid; the golden record's)
FACTORY_MAGIC = "PFCR\x01\x00\x20\x01"           # the record's first 8 bytes (magic, version 1, size 288): the record itself, in any file or message, whatever its jig id

# (token, case_sensitive). The bare word `sidepod` is deliberately not a token: it is also a branch name (design 8.3).
FORBIDDEN: tuple[tuple[str, bool], ...] = (
  *((s, False) for s in SERIALS),
  (POD_USB_STRING, False),
  (POD_USB_STRING.replace(" ", "_"), False), (POD_USB_STRING.replace(" ", "-"), False),   # the udev / systemd forms (`usb-Rockchip_pppilot_side_pod_<serial>`), re-check 3
  ("idVendor=2207", False), ("idProduct=0020", False), ("2207:0020", False),
  ("podlinkd", False), ("podlogd", False), ("podtrackd", False), ("podcalibd", False), ("podoutlined", False), ("sidepod.supervisor", False),
  ("starpilot/sidepod", False), ("starpilot.sidepod", False), ("starpilot_sidepod", False), ("/podlog", False),
  ("podlog.zst", False), ("pod_lf", False), ("pod_lr", False), ("pod_rf", False), ("pod_rr", False), ("pod_index", False),
  ("SidePod", True),                              # every pod Params key name, see test_static.T-PARAM
  (VALUE_MARK, False), (LOG_MARK, False), (PAYLOAD_MARK, False),
  ("sidepod_grey", False), (GREY_MARK, False),     # small grey pictures: the memory folder's name, and the marker inside every made-up pod's picture
  ("sidepod_outline", False),                      # the memory folder of the outline learner that runs on the pod (podlinkd/outline.h)
  (FACTORY_JIG, False), (FACTORY_MAGIC, True),    # the pod's factory record (POD_FACTORY_CAL.md 3.7): pod information like a serial; never in an uploadable item
  ("libpodtrack", False), ("podtrack_bench", False),                      # literal floor of the derived names below (review 2: `libpodtrack.so` in a kernel line)
)

def native_artifact_tokens() -> tuple[tuple[str, bool], ...]:
  """Names of the pod package's native artifacts, found on the file system (built libraries, ELF executables, SConscript / Makefile targets), never
  from the registry under test and never from a hand-kept list: a library added tomorrow becomes a forbidden token without an edit here."""
  import os
  import re
  root = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..")
  exes: set[str] = set()
  libs: set[str] = set()
  for base, dirs, files in os.walk(root):
    dirs[:] = [d for d in dirs if d not in ("tests", "__pycache__")]
    for fn in files:
      path = os.path.join(base, fn)
      if fn.startswith("SConscript") or fn == "Makefile":
        text = open(path, errors="replace").read()
        for kind, name in re.findall(r"""\b(Program|SharedLibrary|StaticLibrary|Library)\(\s*['"]([\w.+-]+)['"]""", text):
          (exes if kind == "Program" else libs).add(name)
        for t in re.findall(r"^\$\(BUILD\)/([\w.+-]+)\s*:", text, re.M):
          if not t.endswith((".o", ".os")) and "%" not in t:
            (libs if t.endswith((".so", ".a")) else exes).add(t)
      elif fn.endswith((".so", ".a")):
        libs.add(fn)
      elif os.access(path, os.X_OK) and not fn.endswith((".py", ".sh", ".o", ".os")) and open(path, "rb").read(4) == b"\x7fELF":
        exes.add(fn)
  out = set(exes)
  for n in libs:
    stem = re.sub(r"\.(so|a)$", "", n)
    out |= {stem[3:] if stem.startswith("lib") else stem, stem if stem.startswith("lib") else "lib" + stem}
  return tuple((n.lower(), False) for n in sorted(out) if len(n) >= 6)


FORBIDDEN = FORBIDDEN + tuple(t for t in native_artifact_tokens() if t not in FORBIDDEN)      # noqa: E305

SERVICES_WITH_SERIAL = ("podLinkState", "podCalibration")   # pod services whose payload carries a serial text
