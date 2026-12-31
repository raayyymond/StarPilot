"""T-SCRUB: the bootlog text scrub (`pod_isolation::scrub`, design 4) on a corpus of real kernel text, through the `podscrub` command.

Corpus files hold the text as the kernel prints it; a line that starts with `@@ ` is a pod line (or an accepted loss, see pstore_mid.txt:
a ring that starts inside a device's attach: an orphan `Manufacturer:` / `SerialNumber:` line is a pod line only when an identity line of the SAME
port in the same uninterrupted run shows pod evidence): the prefix is stripped for the input and the line is absent from the expected output. Asserted: no forbidden token is left, every other line is present, byte-identical and in order, a text
without pod content comes back byte-identical. The device check D2 adds captured AGNOS text to the corpus.
"""
import subprocess
from pathlib import Path

import pytest

from openpilot.starpilot.sidepod.tests.isolation import hostbin
from openpilot.starpilot.sidepod.tests.isolation.scan import find_tokens
from openpilot.starpilot.sidepod.tests.isolation.tokens import FORBIDDEN

CORPUS = Path(__file__).parent / "corpus"
FILES = sorted(p.name for p in CORPUS.glob("*.txt"))


def split(name: str) -> tuple[bytes, bytes]:
  """-> (input text, expected output text)."""
  raw = (CORPUS / name).read_bytes().decode().splitlines(keepends=True)
  inp = "".join(ln[3:] if ln.startswith("@@ ") else ln for ln in raw)
  exp = "".join(ln for ln in raw if not ln.startswith("@@ "))
  return inp.encode(), exp.encode()


@pytest.fixture(scope="module")
def podscrub():
  return str(hostbin.podscrub_binary())


def run(binary: str, data: bytes, serials: list[str] | None = None, tmp=None) -> bytes:
  """`serials`: the known pod serials, as the pod side records them in `<pod root>/known_serials` (one per line); the tool takes the pod root directory as argv[1]."""
  args = [binary]
  if serials is not None:
    path = Path(tmp) / "known_serials"
    path.write_text("".join(s + "\n" for s in serials))
    args.append(str(path.parent))
  return subprocess.run(args, input=data, capture_output=True, check=True, timeout=20).stdout


@pytest.mark.parametrize("name", FILES)
def test_corpus(podscrub, name):
  inp, expected = split(name)
  out = run(podscrub, inp)
  assert find_tokens({name: out}) == [], [ln for ln in out.decode().splitlines() if find_tokens({"l": ln.encode()})]
  assert out == expected, f"{name}: stock lines lost or altered\n--- got\n{out.decode()}\n--- expected\n{expected.decode()}"


def test_text_without_pod_content_is_byte_identical(podscrub):
  inp, expected = split("clean.txt")
  assert inp == expected and run(podscrub, inp) == inp
  assert run(podscrub, b"") == b"" and run(podscrub, b"no newline") == b"no newline"


def test_the_bare_word_sidepod_is_not_an_identifier(podscrub):
  text = b"manager: branch sidepod origin github.com/x/sp-sidepod\n"
  assert run(podscrub, text) == text


def test_a_line_that_names_the_grey_picture_folder_is_dropped(podscrub):
  text = b"a: open /dev/shm/sidepod_grey/x failed\nb: rm /dev/shm/sidepod_grey_w1\nstock: keeps\n"
  assert run(podscrub, text) == b"stock: keeps\n"


def test_the_params_prefix_is_case_sensitive(podscrub):
  assert run(podscrub, b"params: SidePodPreferences set\nparams: sidepodpreferences stays\n") == b"params: sidepodpreferences stays\n"


def test_unmatched_session_does_not_swallow_the_rest(podscrub):
  """A pod attach whose disconnect line is lost (ring ends) must not drop lines of other ports afterwards. Review 2: the first stock line
  `usb 1-1.3: Product: panda` (an orphan of a ring that starts mid-attach, no pod evidence on its port) is kept too: the earlier expectation dropped it."""
  inp = (b"usb 1-1.2: New USB device found, idVendor=2207, idProduct=0020\nusb 1-1.2: SerialNumber: X1\nusb 1-1.3: Product: panda\n"
         b"usb 1-1.3: New USB device found, idVendor=bbaa, idProduct=ddcc\nusb 1-1.3: Product: panda\n")
  assert run(podscrub, inp) == (b"usb 1-1.3: Product: panda\nusb 1-1.3: New USB device found, idVendor=bbaa, idProduct=ddcc\nusb 1-1.3: Product: panda\n")
  assert find_tokens({"x": run(podscrub, inp)}, FORBIDDEN) == []


def test_corpora_without_pod_lines_come_back_byte_identical(podscrub):
  """Review 2, over-blocking: with no pod anywhere the scrub changes nothing, including the panda's identity lines at the start of a ring."""
  nopod = [n for n in FILES if not any(ln.startswith("@@ ") for ln in (CORPUS / n).read_text().splitlines())]
  assert {"clean.txt", "nopod_ring_start.txt"} <= set(nopod)
  for n in nopod:
    inp, _ = split(n)
    assert run(podscrub, inp) == inp, n


def test_a_new_enumeration_of_a_port_ends_the_pod_session_there(podscrub):
  """A pod session with no disconnect line: the next enumeration of the port is another device (stock unless it shows pod evidence itself)."""
  stock = b"usb 1-1.2: new full-speed USB device number 4 using xhci-hcd\nusb 1-1.2: New USB device found, idVendor=bbaa, idProduct=ddcc\nusb 1-1.2: Product: panda\n"
  pod = b"usb 1-1.2: new high-speed USB device number 3 using xhci-hcd\nusb 1-1.2: New USB device found, idVendor=2207, idProduct=0020\nusb 1-1.2: Manufacturer: x\n"
  assert run(podscrub, pod + stock) == stock
  assert run(podscrub, pod + stock.split(b"\n", 1)[1]) == stock.split(b"\n", 1)[1]        # the stock device's own "new ... number" line was lost
  assert run(podscrub, stock + pod + stock) == stock + stock


# ----------------------------------------------------------------------------------------------------------- re-check 3, item 4
STRING_ONLY = (b"usb 1-1.2: new high-speed USB device number 4 using xhci-hcd\n"
               b"usb 1-1.2: New USB device found, idVendor=1234, idProduct=5678, bcdDevice= 1.00\n"
               b"usb 1-1.2: New USB device strings: Mfr=1, Product=2, SerialNumber=3\n"
               b"usb 1-1.2: Product: pppilot side pod\n"
               b"usb 1-1.2: Manufacturer: Rockchip\n"
               b"usb 1-1.2: SerialNumber: PODSN7F3A91C2\n")


def test_a_pod_recognised_by_its_strings_opens_a_session_like_one_recognised_by_ids(podscrub):
  """(4a) The ids are not the registry's (a production gadget), only the Product string is: the whole enumeration block of the port goes."""
  stock = b"usb 1-1.4: new full-speed USB device number 9 using xhci-hcd\nstock line\n"
  out = run(podscrub, STRING_ONLY + stock)
  assert out == stock, out.decode()
  assert find_tokens({"x": out}, FORBIDDEN) == []
  # and the same block with the registry's ids is dropped the same way
  with_ids = STRING_ONLY.replace(b"idVendor=1234, idProduct=5678", b"idVendor=2207, idProduct=0020")
  assert run(podscrub, with_ids + stock) == stock


def test_underscore_dash_and_lower_case_forms_of_the_pod_strings_are_pod_lines(podscrub):
  """(4b) The udev form `usb-Rockchip_pppilot_side_pod_<serial>-if00` and its dash form; the forms are derived from the registry."""
  keep = b"Found device /dev/serial/by-id/usb-comma_ai_panda_4a0036-if00\n"
  for pod in (b"systemd[1]: Found device /dev/serial/by-id/usb-Rockchip_pppilot_side_pod_PODSN7F3A91C2-if00\n",
              b"systemd[1]: Found device /dev/disk/by-id/usb-Rockchip_PPPilot_Side_Pod-0:0\n",
              b"udev: pppilot-side-pod ttyACM0\n"):
    assert run(podscrub, pod + keep) == keep, pod


def test_a_serial_line_with_a_known_pod_serial_is_dropped_and_residual_is_unchanged_without_it(podscrub, tmp_path):
  """(4c) The pod side records the serials it has seen; a `SerialNumber:` line (or any line) that carries one is a pod line."""
  only_serial = b"usb 1-1.2: Manufacturer: Rockchip\nusb 1-1.2: SerialNumber: PODSN7F3A91C2\nstock line\n"
  panda = b"usb 1-1.3: Manufacturer: comma.ai\nusb 1-1.3: SerialNumber: 4a0036000c51303136383232\n"
  known = ["podsn7f3a91c2", "PODSN11D0E5B8"]
  assert run(podscrub, only_serial + panda, known, tmp_path) == b"stock line\n" + panda
  # the stated residual: nothing identifies the pod in this ring and the serial is not known: the lines stay
  assert run(podscrub, only_serial + panda) == only_serial + panda
  assert run(podscrub, only_serial + panda, [], tmp_path) == only_serial + panda
  # a known serial anywhere in a line
  anywhere = b"udisksd[5]: unrelated PODSN11D0E5B8 appears\n"
  assert run(podscrub, anywhere + panda, known, tmp_path) == panda
  # a list that names other serials changes nothing
  assert run(podscrub, only_serial, ["x"], tmp_path) == only_serial


STOCK_BOOT = (b"[    0.000000] Booting Linux on physical CPU 0x0\n[    0.000000] Linux version 5.10.0 (builder@host) #1 SMP\n"
              b"usb 1-1.3: new high-speed USB device number 4 using xhci-hcd\nsystemd[1]: Found device /dev/ttyACM0.\n"
              b"usb 1-1.3: Product: panda\nusb 1-1.3: SerialNumber: 4a0036000c51303136383232\nudev: device removed\n")


def test_a_recorded_value_that_is_not_a_serial_drops_no_stock_line(podscrub, tmp_path):
  """Review rpl4 item 1b: the two constructed cases of the review ("000000" drops the kernel's `[0.000000]` lines, "device" drops every USB line)
  plus other values of the wrong shape: the reader re-validates every line of the file and ignores a bad one."""
  bad = ["000000", "device", "0000000000", "aaaaaaaaaaaaaaaa", "usbdevice", "xhci-hcd-usb", "systemd-udevd", "abcdefghijkl", "1234567890123", "0.000000"]
  assert run(podscrub, STOCK_BOOT, bad, tmp_path) == STOCK_BOOT
  # a bad line beside a good one: the good one still works, the bad one stays ignored
  pod = b"udisksd[5]: unrelated PODSN11D0E5B8 appears\n"
  assert run(podscrub, STOCK_BOOT + pod, bad + ["PODSN11D0E5B8"], tmp_path) == STOCK_BOOT


def test_a_serial_matches_only_as_a_whole_token(podscrub, tmp_path):
  """Review rpl4 item 1b: no substring match; bounded by non-alphanumeric characters or the line ends."""
  known = ["PODSN7F3A91C2"]
  inside = b"stock: xPODSN7F3A91C2y is a longer token\nstock: PODSN7F3A91C2extra\nstock: 1PODSN7F3A91C2\n"
  assert run(podscrub, inside, known, tmp_path) == inside
  forms = (b"usb 1-1.2: SerialNumber: PODSN7F3A91C2\n", b"udev: Rockchip_PODSN7F3A91C2-if00 added\n", b"(PODSN7F3A91C2)\n", b"PODSN7F3A91C2\n",
           b"x: podsn7f3a91c2\n", b"serial=PODSN7F3A91C2,next\n")
  for f in forms:
    assert run(podscrub, b"keep\n" + f + b"keep2\n", known, tmp_path) == b"keep\nkeep2\n", f


def test_a_serial_line_that_follows_pod_evidence_on_its_port_is_dropped_without_a_known_serial(podscrub):
  """(4c) Orphan lines of a ring that starts inside the pod's attach: evidence earlier on the same port, serial unknown."""
  text = (b"usb 1-1.2: usbfs: process 4321 (podlinkd) did not claim interface 0 before use\n"
          b"usb 1-1.2: SerialNumber: UNKNOWNSN123\n"
          b"usb 1-1.3: SerialNumber: 4a0036000c51303136383232\n")
  assert run(podscrub, text) == b"usb 1-1.3: SerialNumber: 4a0036000c51303136383232\n"
  # evidence on another port does not count; a disconnect of the port ends the evidence
  other = b"usb 1-1.2: usbfs: process 4321 (podlinkd) did not claim interface 0 before use\nusb 1-1.3: SerialNumber: S3\n"
  assert run(podscrub, other) == b"usb 1-1.3: SerialNumber: S3\n"
  ended = b"usb 1-1.2: usbfs: process 4321 (podlinkd) did not claim interface 0 before use\nusb 1-1.2: USB disconnect, device number 3\nusb 1-1.2: SerialNumber: S3\n"
  assert run(podscrub, ended) == b"usb 1-1.2: USB disconnect, device number 3\nusb 1-1.2: SerialNumber: S3\n"


def test_an_orphan_identity_run_is_dropped_only_with_pod_evidence_on_its_port(podscrub):
  panda = b"usb 1-1.3: Manufacturer: comma.ai\nusb 1-1.3: SerialNumber: 4a0036000c51303136383232\n"
  assert run(podscrub, panda) == panda
  pod = b"usb 1-1.2: Manufacturer: pppilot\nusb 1-1.2: SerialNumber: PODSN7F3A91C2\nusb 1-1.2: Product: pppilot side pod\n"
  assert run(podscrub, pod + panda) == panda                  # evidence (the Product line) is later in the same run
  assert run(podscrub, panda + pod) == panda
