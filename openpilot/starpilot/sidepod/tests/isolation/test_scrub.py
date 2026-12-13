"""T-SCRUB: the bootlog text scrub (`pod_isolation::scrub`, design 4) on a corpus of real kernel text, through the `podscrub` command.

Corpus files hold the text as the kernel prints it; a line that starts with `@@ ` is a pod line (or an accepted loss, see pstore_mid.txt:
a ring that starts inside a device's attach cannot attribute the orphan `Product:` line): the prefix is stripped for the input and the line
is absent from the expected output. Asserted: no forbidden token is left, every other line is present, byte-identical and in order, a text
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


def run(binary: str, data: bytes) -> bytes:
  return subprocess.run([binary], input=data, capture_output=True, check=True, timeout=20).stdout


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


def test_the_params_prefix_is_case_sensitive(podscrub):
  assert run(podscrub, b"params: SidePodPreferences set\nparams: sidepodpreferences stays\n") == b"params: sidepodpreferences stays\n"


def test_unmatched_session_does_not_swallow_the_rest(podscrub):
  """A pod attach whose disconnect line is lost (ring ends) must not drop lines of other ports afterwards."""
  inp = (b"usb 1-1.2: New USB device found, idVendor=2207, idProduct=0020\nusb 1-1.2: SerialNumber: X1\nusb 1-1.3: Product: panda\n"
         b"usb 1-1.3: New USB device found, idVendor=bbaa, idProduct=ddcc\nusb 1-1.3: Product: panda\n")
  assert run(podscrub, inp) == b"usb 1-1.3: New USB device found, idVendor=bbaa, idProduct=ddcc\nusb 1-1.3: Product: panda\n"
  assert find_tokens({"x": run(podscrub, inp)}, FORBIDDEN) == []
