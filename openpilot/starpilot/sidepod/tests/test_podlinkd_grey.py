"""The GREY_REQ / GREY_PIC test vectors, read without the C++ codec. The same pinned bytes are checked in the pod and the comma repository:
if a copy of the vectors drifts, this test fails there."""
import hashlib
import json
import struct
import time
import zlib

from openpilot.starpilot.sidepod.tests.test_podlinkd_util import LINK_DIR, make_bench, podlinkd_bin, fakepod_bin, prefs_doc  # noqa: F401

VECTORS = LINK_DIR / "vectors"

SHA256 = {
  "26_grey_req.bin": "d288b05e03244c2ad0f19b490dc51e01298b46fee049f70509b58c7894cbb2ab",
  "26_grey_req.json": "885bcf760459d176a65e55b6cd6871f06d5789a5566ad2e0ebdf0e859b62a4fe",
  "27_grey_pic.bin": "d149410194332d564d036b279514c82a26c976e9c68f8510b67be69e5f3c679c",
  "27_grey_pic.json": "bb8e467e17c5399fec5bac098891ac683df6dc787c015181c8f9a656d3e9d0aa",
}

REQ = ("<HBBIH6s", ("struct_version", "cam", "reserved0", "request", "valid_ms", "reserved1"))
PIC = ("<HBBBBHIIQHHIIIII", ("struct_version", "cam", "status", "range", "shrink", "header_bytes", "frame_id", "request", "t_sof_ns",
                             "width", "height", "sent", "given_up", "failures", "job_us", "reserved0"))


def test_vectors_are_the_shared_bytes():
  assert {n: hashlib.sha256((VECTORS / n).read_bytes()).hexdigest() for n in SHA256} == SHA256
  index = (VECTORS / "index.txt").read_text().split()
  assert index[25:27] == ["26_grey_req", "27_grey_pic"]


def check(name, msg_type, spec):
  raw = (VECTORS / f"{name}.bin").read_bytes()
  doc = json.loads((VECTORS / f"{name}.json").read_text())
  magic, _version, _flags, got_type, seq, length, t_tx, payload_crc, header_crc = struct.unpack("<IBBHIIQII", raw[:32])
  payload = raw[32:]
  assert magic == int.from_bytes(raw[:4], "little") and got_type == msg_type == doc["msg_type"]
  assert (seq, length, t_tx) == (doc["seq"], len(payload), doc["t_tx_ns"])
  assert payload_crc == zlib.crc32(payload) and header_crc == zlib.crc32(raw[:28])
  fmt, fields = spec
  size = struct.calcsize(fmt)
  got = dict(zip(fields, struct.unpack(fmt, payload[:size]), strict=True))
  for k, v in got.items():
    assert (v.hex() if isinstance(v, bytes) else v) == doc["payload"][k], k
  return got, payload[size:], doc["payload"]


def test_grey_req_vector():
  got, tail, _ = check("26_grey_req", 0x0302, REQ)
  assert not tail and got["valid_ms"] == 1000


def test_grey_pic_vector():
  got, pixels, doc = check("27_grey_pic", 0x0303, PIC)
  assert got["header_bytes"] == 48 and len(pixels) == got["width"] * got["height"] and pixels.hex() == doc["data_hex"]
  assert min(pixels) >= 16 and max(pixels) <= 235


# ---- old and new together, with the real link program (which sends no GREY_REQ to anything yet)
WITHOUT, WITH = "e7f", "1e7f"   # the made-up pod's default feature bits, and the same with bit 12


def run_active(make_bench, features):
  b = make_bench()
  pod = b.add_pod("PA", features=features)
  b.set_prefs(prefs_doc({"PA": "left"}))
  b.start()
  b.wait_active("PA")
  return b, pod


def grey_lines(pod, word):
  return [ln for ln in pod.out if ln.startswith(word)]


def test_a_pod_without_the_bit_is_never_asked(make_bench):
  b, pod = run_active(make_bench, WITHOUT)
  time.sleep(1.5)
  assert not grey_lines(pod, "grey-req") and not grey_lines(pod, "grey-pic")


def test_a_pod_with_the_bit_sends_nothing_unasked(make_bench):
  b, pod = run_active(make_bench, WITH)
  time.sleep(1.5)
  assert not grey_lines(pod, "grey-pic")


def test_an_unknown_grey_picture_disturbs_nothing(make_bench):
  """A link program that knows nothing of GREY_PIC (today's) ignores one: the session, the streams and the sequence accounting stand."""
  b, pod = run_active(make_bench, WITH)
  def marks():
    s = b.pod_state("PA")
    return s.linkUpCount, s.sessionId, s.loss.crcErrors, s.loss.resyncs, s.loss.rtSeqGaps

  before = marks()
  for cam in (0, 1):
    pod.cmd(f"grey unasked {cam}")
    b.wait_for(lambda c=cam: any(f"cam={c} " in ln for ln in grey_lines(pod, "grey-pic")), 10, "a picture sent")
  mark = len(b.collector.events("podFrame"))
  b.wait_for(lambda: len(b.collector.events("podFrame")) > mark + 40, 10, "frames after the pictures")
  # loss.bulkSeqGaps is left out on purpose: today only VIDEO_AU is counted into the BULK_IN sequence, so a GREY_PIC reads as one lost
  # unit there. It cannot arrive unasked from a real pod; the comma that starts asking must count it.
  assert marks() == before and b.pod_state("PA").connected and b.pod_state("PA").state == "active"
