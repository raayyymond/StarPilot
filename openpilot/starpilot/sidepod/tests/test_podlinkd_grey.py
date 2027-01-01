"""The GREY_REQ / GREY_PIC test vectors, read without the C++ codec. The same pinned bytes are checked in the pod and the comma repository:
if a copy of the vectors drifts, this test fails there."""
import hashlib
import json
import os
import shutil
import struct
import subprocess
import sys
import threading
import time
import zlib
from pathlib import Path

import pytest

from openpilot.cereal import custom, messaging
from openpilot.cereal.services import SERVICE_LIST
from openpilot.starpilot.sidepod import outline_source
from openpilot.starpilot.sidepod.tests.cxx import cxx_command
from openpilot.starpilot.sidepod.tests.isolation import world
from openpilot.starpilot.sidepod.tests.isolation.helpers import grey_reader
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
  assert marks() == before and b.pod_state("PA").connected and b.pod_state("PA").state == "active"
  assert b.pod_state("PA").loss.bulkSeqGaps == 0                       # every bulk message takes a number: a picture is not a lost unit


# ---- the link program asks (grey.h): switch on, a pod that offers pictures, and a request file of the learner ------------------------
MARK = b"FAKEPOD-GREY-PIC"
HEADER = struct.Struct("<4sHHBBBBIIQHHIH10s")     # PGRY version header cam status range 0 frame request t_ns width height crc32 uncertainty 0


def boot_ns():
  return time.clock_gettime_ns(time.CLOCK_BOOTTIME)


class Learner:
  """The learner's side of the folder: request files, and what it finds there."""

  def __init__(self, bench):
    self.dir = Path(f"/dev/shm/sidepod_grey_{bench.prefix}")
    self.number = 0

  def pic(self, serial="PA", cam=0):
    return self.dir / f"{serial}.{cam}.pic"

  def req(self, serial="PA", cam=0):
    return self.dir / f"{serial}.{cam}.req"

  def mkdir(self):
    self.dir.mkdir(mode=0o700, exist_ok=True)
    os.chmod(self.dir, 0o700)

  def ask(self, serial="PA", cam=0, *, number=None, t=None, mode=0o600, magic=b"PGRQ", version=1, wire_cam=None, tail=b""):
    self.mkdir()
    self.number += 1
    n = self.number if number is None else number
    raw = struct.pack("<4sHHIQ", magic, version, cam if wire_cam is None else wire_cam, n, boot_ns() if t is None else t) + tail
    tmp = self.dir / f"{serial}.{cam}.req.tmp"
    tmp.write_bytes(raw)
    os.chmod(tmp, mode)
    os.replace(tmp, self.req(serial, cam))
    return n

  def read(self, serial="PA", cam=0):
    raw = self.pic(serial, cam).read_bytes()
    f = dict(zip(("magic", "version", "header", "cam", "status", "range", "zero", "frame", "request", "t_ns", "width", "height", "crc",
                  "uncertainty", "rest"), HEADER.unpack(raw[:48]), strict=True))
    f["pixels"] = raw[48:]
    return f


class Wanting(threading.Thread):
  """rewrites the requests every 0.9 s, as the learner does while it wants pictures"""

  def __init__(self, learner, keys=(("PA", 0),), period=0.9):
    super().__init__(daemon=True)
    self.learner, self.keys, self.period, self.done = learner, keys, period, threading.Event()
    self.start()

  def run(self):
    while True:
      for serial, cam in self.keys:
        self.learner.ask(serial, cam)
      if self.done.wait(self.period):
        return

  def stop(self):
    self.done.set()
    self.join()


@pytest.fixture
def grey(make_bench):
  made = []

  def start(features=WITH, on=True, pods=("PA",), prepare=None, fakepod=None):
    b = make_bench()
    if fakepod:
      b.fakepod_bin = fakepod
    learner = Learner(b)
    made.append((b, learner))
    sim = [b.add_pod(serial, features=features) for serial in pods]
    b.set_prefs(prefs_doc(dict(zip(pods, ("left", "right"), strict=False))))
    if on is not None:
      b.params.put_bool("SidePodOutlineLearner", on, block=True)
    if prepare:
      prepare(learner)
    b.start()
    for serial in pods:
      b.wait_active(serial)
      b.wait_locked(serial)
    return b, sim[0] if len(sim) == 1 else sim, learner

  yield start
  for _, learner in made:
    if learner.dir.is_symlink():
      learner.dir.unlink()
    else:
      shutil.rmtree(learner.dir, ignore_errors=True)


def requests_seen(pod):
  return len(grey_lines(pod, "grey-req"))


def counts(b, serial="PA"):
  p = b.pod_state(serial)
  return p.greyRequested, p.greyDelivered, p.greyRefused, p.greyNoTime


def test_wanted_pictures_are_written_dated_complete_and_private(grey):
  b, pod, learner = grey()
  w = Wanting(learner, (("PA", 0), ("PA", 1)))
  try:
    seen = {}
    for cam in (0, 1):
      b.wait_for(lambda c=cam: learner.pic(cam=c).exists(), 10, f"a picture of camera {cam}")
      seen[cam] = learner.read(cam=cam)
    time.sleep(3.0)
  finally:
    w.stop()
  assert oct(os.stat(learner.dir).st_mode & 0o7777) == "0o700"
  for cam, f in seen.items():
    assert (f["magic"], f["version"], f["header"], f["cam"], f["status"], f["range"], f["zero"], f["rest"]) == (b"PGRY", 1, 48, cam, 0, 0, 0, bytes(10))
    assert (f["width"], f["height"], len(f["pixels"])) == (480, 270, 480 * 270)
    assert zlib.crc32(f["pixels"]) == f["crc"] and f["pixels"].startswith(MARK)
    assert 1 <= f["request"] <= learner.number
    # the capture time is the mid exposure of that very frame, as podFrame has it, and never the arrival
    frames = [e.podFrame for _, e in b.collector.events("podFrame") if e.podFrame.frameId == f["frame"] and e.podFrame.cam == cam]
    assert len(frames) == 1 and frames[0].timesConverted
    assert abs(f["t_ns"] - frames[0].midExposureNs) <= f["uncertainty"] * 100_000 + 200_000, f["t_ns"] - frames[0].midExposureNs
    assert f["t_ns"] < frames[0].rxNs < boot_ns()
    assert 1 <= f["uncertainty"] < 150
    assert oct(os.stat(learner.pic(cam=cam)).st_mode & 0o7777) == "0o600"
  assert not list(learner.dir.glob("*.tmp"))
  asked, sent = grey_lines(pod, "grey-req"), grey_lines(pod, "grey-pic")
  assert all("valid=1000" in ln and "ok=1" in ln for ln in asked) and 0 <= len(asked) - len(sent) <= 2    # one request, one picture
  b.wait_for(lambda: counts(b)[1] >= 4, 5, "the counters")
  requested, delivered, refused, no_time = counts(b)
  assert refused == 0 and no_time == 0 and requested >= delivered
  assert b.pod_state("PA").greyState == 1
  assert b.pod_state("PA").loss.bulkSeqGaps == 0 and b.pod_state("PA").loss.auSeqGaps == 0
  log = (b.dir / "daemon.log").read_text(errors="replace")
  assert "sidepod_grey" not in log and not [ln for ln in log.splitlines() if "grey" in ln and "PA" in ln]


def test_requests_of_one_camera_are_900_ms_apart(grey):
  b, pod, learner = grey()
  w = Wanting(learner, period=0.1)                      # a new request number every 0.1 s
  try:
    t0 = time.monotonic()
    n0 = requests_seen(pod)
    time.sleep(4.0)
    n, dt = requests_seen(pod) - n0, time.monotonic() - t0
  finally:
    w.stop()
  assert 2 <= n <= dt / 0.9 + 1, (n, dt)


@pytest.mark.parametrize("on", [False, None])
def test_switch_off_asks_nothing_and_makes_no_folder(grey, on):
  b, pod, learner = grey(on=on)
  time.sleep(1.0)
  assert not learner.dir.exists()
  w = Wanting(learner)
  try:
    time.sleep(2.0)
  finally:
    w.stop()
  assert not grey_lines(pod, "grey-req") and not list(learner.dir.glob("*.pic*"))
  assert counts(b) == (0, 0, 0, 0) and b.pod_state("PA").greyState == 0


def test_switching_off_removes_the_picture_and_stops_asking(grey):
  b, pod, learner = grey()
  w = Wanting(learner)
  try:
    b.wait_for(lambda: learner.pic().exists(), 10, "a picture")
    b.params.put_bool("SidePodOutlineLearner", False, block=True)
    b.wait_for(lambda: not learner.pic().exists(), 3, "the picture removed")
    n = requests_seen(pod)
    time.sleep(2.0)
    assert requests_seen(pod) == n and not learner.pic().exists()
  finally:
    w.stop()


def test_a_pod_without_the_bit_is_not_asked_even_when_wanted(grey):
  b, pod, learner = grey(features=WITHOUT)
  w = Wanting(learner)
  try:
    time.sleep(2.5)
  finally:
    w.stop()
  assert not grey_lines(pod, "grey-req") and not learner.pic().exists() and counts(b) == (0, 0, 0, 0)


def test_the_request_gone_stops_the_pod_and_the_picture_goes_after_5_s(grey):
  b, pod, learner = grey()
  learner.ask()
  b.wait_for(lambda: learner.pic().exists(), 10, "a picture")
  t0 = time.monotonic()
  learner.req().unlink()
  n = requests_seen(pod)
  time.sleep(2.0)
  assert requests_seen(pod) == n
  assert learner.pic().exists() or time.monotonic() - t0 > 4.5
  b.wait_for(lambda: not learner.pic().exists(), 8, "the old picture removed")
  assert 4.0 < time.monotonic() - t0 < 9.0


HOSTILE = ("symlink", "mode", "version", "magic", "huge", "short", "camera", "old", "future", "fifo", "folder_mode", "folder_link",
           "serial_dir")


@pytest.mark.parametrize("what", HOSTILE)
def test_a_hostile_request_asks_nothing(grey, what, tmp_path):
  b, pod, learner = grey()
  learner.mkdir()
  if what == "symlink":
    learner.ask(cam=1)
    shutil.move(str(learner.req(cam=1)), str(tmp_path / "elsewhere"))        # (another file system: a copy)
    raw = bytearray((tmp_path / "elsewhere").read_bytes())
    raw[6] = 0                                                       # a perfectly good camera 0 request, behind a link
    (tmp_path / "elsewhere").write_bytes(bytes(raw))
    learner.req().symlink_to(tmp_path / "elsewhere")
  elif what == "mode":
    learner.ask(mode=0o644)
  elif what == "version":
    learner.ask(version=2)
  elif what == "magic":
    learner.ask(magic=b"PGRY")
  elif what == "huge":
    learner.ask(tail=bytes(4 << 20))
  elif what == "short":
    learner.ask()
    os.truncate(learner.req(), 19)
  elif what == "camera":
    learner.ask(wire_cam=1)
  elif what == "old":
    learner.ask(t=boot_ns() - 2_100_000_000)
  elif what == "future":
    learner.ask(t=boot_ns() + 10_000_000_000)
  elif what == "fifo":
    os.mkfifo(learner.req(), 0o600)
  elif what == "folder_mode":
    learner.ask()
    os.chmod(learner.dir, 0o755)
  elif what == "folder_link":
    learner.ask()
    real = tmp_path / "real"
    shutil.move(str(learner.dir), str(real))
    learner.dir.symlink_to(real)
  elif what == "serial_dir":
    learner.req().mkdir()
  mark = len(b.collector.events("podFrame"))
  time.sleep(1.5)
  assert not grey_lines(pod, "grey-req") and not list(learner.dir.glob("*.pic*"))
  assert len(b.collector.events("podFrame")) > mark + 20 and b.daemon.proc.poll() is None     # the link is not held up by it


BAD = {"cam": "refused", "shrink": "refused", "range": "refused", "header": "refused", "size": "refused", "short": "refused",
       "long": "refused", "request": "refused", "frame": "no_time"}


def test_a_spoiled_answer_never_becomes_a_file(grey):
  b, pod, learner = grey()
  for i, (what, kind) in enumerate(BAD.items()):
    before = counts(b)
    pod.cmd(f"grey bad {what}")
    n = len(grey_lines(pod, "grey-pic"))
    learner.ask()
    b.wait_for(lambda n=n: len(grey_lines(pod, "grey-pic")) > n, 10, f"the spoiled answer ({what})")
    col = 2 if kind == "refused" else 3
    b.wait_for(lambda before=before, col=col: counts(b)[col] == before[col] + 1, 5, f"counted ({what})")
    assert not list(learner.dir.glob("*.pic*")), what
    assert counts(b)[1] == 0, (i, what)
    time.sleep(0.9)                                                  # the next request of this camera may follow
  pod.cmd("grey status 0")
  learner.ask()
  b.wait_for(lambda: learner.pic().exists(), 10, "a good picture afterwards")
  assert b.pod_state("PA").loss.bulkSeqGaps == 0 and b.pod_state("PA").connected


def test_a_picture_nobody_asked_for_is_refused(grey):
  b, pod, learner = grey()
  learner.mkdir()
  pod.cmd("grey unasked 0")
  b.wait_for(lambda: counts(b)[2] == 1, 10, "refused")
  assert not list(learner.dir.glob("*.pic*")) and counts(b)[:2] == (0, 0)


def test_no_answer_gives_no_file_and_the_next_request_works(grey):
  b, pod, learner = grey()
  pod.cmd("grey drop 1")
  w = Wanting(learner)
  try:
    b.wait_for(lambda: requests_seen(pod) >= 1, 10, "asked")
    b.wait_for(lambda: learner.pic().exists(), 10, "the next one answered")
    b.wait_for(lambda: counts(b)[1] >= 1, 5, "the counters")          # published at 2 Hz
  finally:
    w.stop()
  requested, delivered, refused, no_time = counts(b)
  assert requested >= 2 and refused == 0 and no_time == 0


@pytest.mark.parametrize("status", [1, 2, 3, 4])
def test_a_status_answer_is_counted_and_writes_nothing(grey, status):
  b, pod, learner = grey()
  pod.cmd(f"grey status {status}")
  w = Wanting(learner)
  try:
    b.wait_for(lambda: counts(b)[2] >= 1, 10, "counted")
    assert not learner.pic().exists()
    n = requests_seen(pod)
    if status == 3:                                  # switched off: nothing more in this pod session
      time.sleep(7.0)
      assert requests_seen(pod) == n and b.pod_state("PA").greyState == 2
      pod.cmd("restart")                             # the pod program restarts: a new session, asked again
      b.wait_for(lambda: learner.pic().exists(), 20, "asked again after the restart")
    else:
      if status == 2:                                # not running: again only after a HEALTH that shows it active
        time.sleep(3.0)
        assert requests_seen(pod) - n <= 3
      pod.cmd("grey status 0")
      b.wait_for(lambda: learner.pic().exists(), 15, "asked again")
  finally:
    w.stop()


def test_link_loss_leaves_no_picture_behind(grey):
  b, pod, learner = grey()
  w = Wanting(learner)
  try:
    b.wait_for(lambda: learner.pic().exists(), 10, "a picture")
    w.stop()
    ups = b.pod_state("PA").linkUpCount
    pod.cmd("disconnect")
    b.wait_for(lambda: not learner.pic().exists(), 1.5, "the picture removed with the link")
    b.wait_for(lambda: b.pod_state("PA").linkUpCount > ups and b.pod_state("PA").state == "active", 20, "the link again")
    assert not learner.pic().exists()                                # nothing comes back without a new request
    w = Wanting(learner)
    b.wait_for(lambda: learner.pic().exists(), 15, "a picture of the new session")
  finally:
    w.stop()


def test_a_silent_pod_takes_the_picture_with_it(grey):
  b, pod, learner = grey()
  learner.ask()
  b.wait_for(lambda: learner.pic().exists(), 10, "a picture")
  t0 = time.monotonic()
  pod.cmd("stall 4000")
  b.wait_for(lambda: not learner.pic().exists(), 4.0, "removed once the pod is silent")
  assert time.monotonic() - t0 < 4.0


def test_no_request_while_the_pod_clock_cannot_be_converted(grey):
  b, pod, learner = grey()
  mark = len(b.collector.events("podFrame"))
  pod.cmd("step 20000000")
  b.wait_for(lambda: any(not e.podFrame.timesConverted for _, e in b.collector.events("podFrame", mark)), 30, "the estimate dropped")
  t0, n = time.monotonic(), len(b.collector.events("podFrame"))
  learner.ask()
  asked = requests_seen(pod)
  time.sleep(0.5)
  converted = [e.podFrame.timesConverted for _, e in b.collector.events("podFrame", n)]
  if any(converted):
    pytest.skip("the estimate came back before the request could be judged")
  assert requests_seen(pod) == asked and not learner.pic().exists(), time.monotonic() - t0     # unconverted all along: nothing asked


def test_a_lost_video_unit_is_still_counted_with_pictures_on_the_same_endpoint(grey):
  b, pod, learner = grey()
  w = Wanting(learner, (("PA", 0), ("PA", 1)))
  try:
    b.wait_for(lambda: learner.pic().exists(), 10, "a picture")
    assert b.pod_state("PA").loss.bulkSeqGaps == 0
    pod.cmd("drop-au 3")
    b.wait_for(lambda: b.pod_state("PA").loss.auSeqGaps == 3, 10, "the lost units")
    b.wait_for(lambda: b.pod_state("PA").loss.bulkSeqGaps == 3, 5, "and on the endpoint")
    time.sleep(2.0)
    assert b.pod_state("PA").loss.bulkSeqGaps == 3
  finally:
    w.stop()


def test_start_and_stop_remove_our_pictures_and_nothing_else(grey):
  def prepare(learner):
    learner.mkdir()
    for name in ("PA.0.pic", "PZ.1.pic", "PA.1.pic.tmp", "PA.0.req", "notes.txt", "PA.2.pic", "bad name.0.pic"):
      (learner.dir / name).write_bytes(b"x")
    (learner.dir / "sub.0.pic").mkdir()
  b, pod, learner = grey(prepare=prepare)
  assert sorted(p.name for p in learner.dir.iterdir()) == ["PA.0.req", "PA.2.pic", "bad name.0.pic", "notes.txt", "sub.0.pic"]
  learner.ask()
  b.wait_for(lambda: learner.pic().exists(), 10, "a picture")
  b.daemon.stop()
  assert not learner.pic().exists() and (learner.dir / "notes.txt").exists()


def test_two_pods_each_get_their_own_file(grey):
  b, (pa, pb), learner = grey(pods=("PA", "PB"))
  w = Wanting(learner, (("PA", 0), ("PB", 0)))
  try:
    for serial in ("PA", "PB"):
      b.wait_for(lambda s=serial: learner.pic(s).exists(), 15, f"a picture of {serial}")
  finally:
    w.stop()
  pa.cmd("disconnect")
  b.wait_for(lambda: not learner.pic("PA").exists(), 1.5, "only the lost pod's picture goes")
  assert learner.pic("PB").exists()


def odd_fakepod(tmp_path, old, new):
  """A copy of the vendored made-up pod with one thing changed, built here: for what the vendored one cannot send."""
  link = shutil.copytree(LINK_DIR, tmp_path / "link")
  src = link / "tests" / "fakepod.cpp"
  text = src.read_text()
  assert text.count(old) == 1, old
  src.write_text(text.replace(old, new))
  out = tmp_path / "fakepod_odd"
  subprocess.run([*cxx_command(), "-std=c++17", "-O1", "-pthread", "-o", str(out), str(src)], check=True)
  return str(out)


def test_a_picture_of_another_size_than_the_sensor_is_refused_however_well_formed(grey, tmp_path):
  # 320x180 from a 1920x1080 sensor, every length agreeing
  small = odd_fakepod(tmp_path, "h.width = 1920 / PL_GREY_SHRINK; h.height = 1080 / PL_GREY_SHRINK;",
                      "h.width = 1280 / PL_GREY_SHRINK; h.height = 720 / PL_GREY_SHRINK;")
  b, pod, learner = grey(fakepod=small)
  learner.ask()
  b.wait_for(lambda: counts(b)[2] == 1, 10, "refused")
  assert grey_lines(pod, "grey-pic") and not list(learner.dir.glob("*.pic*")) and counts(b)[1] == 0


# A pod that answers "switched off" or "not running" while its HEALTH says nothing of the kind: what stops the asking is then podlinkd's own memory
HEALTH_SAYS_NOTHING = {
  3: ("grey_status.load() == PL_GREY_SWITCHED_OFF ? PL_GREY_HEALTH_OFF : PL_GREY_HEALTH_READY", "PL_GREY_HEALTH_READY"),
  2: ("h.throttle_level = static_cast<uint8_t>(hot() ? 3 :", "h.throttle_level = static_cast<uint8_t>(offers_grey() ? 1 : hot() ? 3 :"),
}


@pytest.mark.parametrize("status", [2, 3])
def test_after_that_status_nothing_more_is_asked_whatever_health_says(grey, tmp_path, status):
  b, pod, learner = grey(fakepod=odd_fakepod(tmp_path, *HEALTH_SAYS_NOTHING[status]))
  pod.cmd(f"grey status {status}")
  w = Wanting(learner)
  try:
    b.wait_for(lambda: counts(b)[2] >= 1, 10, "answered")
    pod.cmd("grey status 0")
    n = requests_seen(pod)
    time.sleep(4.0)                                                   # several HEALTH messages, several fresh requests of the learner
    assert requests_seen(pod) == n and not learner.pic().exists()
  finally:
    w.stop()


def test_a_picture_grows_no_older_than_five_seconds_while_the_learner_keeps_asking(grey):
  b, pod, learner = grey()
  w = Wanting(learner)
  try:
    b.wait_for(lambda: learner.pic().exists(), 10, "a picture")
    pod.cmd("grey status 4")                                           # from here the pod gives nothing
    time.sleep(0.5)
    captured = learner.read()["t_ns"]
    b.wait_for(lambda: not learner.pic().exists(), 8, "the stale picture removed")
    age = (boot_ns() - captured) / 1e9
    n = requests_seen(pod)
    time.sleep(1.5)
    assert requests_seen(pod) > n and not learner.pic().exists()      # the learner was still asking
  finally:
    w.stop()
  assert 4.9 < age < 6.5, age


def test_the_picture_of_a_pod_that_is_gone_for_good_is_removed(grey):
  b, pod, learner = grey()
  w = Wanting(learner)
  try:
    b.wait_for(lambda: learner.pic().exists(), 10, "a picture")
    pod.stop()                                                        # unplugged, not coming back
    b.wait_for(lambda: not learner.pic().exists(), 1.5, "the picture removed")
  finally:
    w.stop()


def test_a_picture_that_overtakes_its_frame_meta_waits_for_it(grey):
  b, pod, learner = grey()
  pod.cmd("rt-late 60")                                                # FRAME_META about one frame behind the picture
  time.sleep(1.0)
  w = Wanting(learner)
  try:
    b.wait_for(lambda: counts(b)[1] >= 5, 20, "pictures delivered")
  finally:
    w.stop()
  assert counts(b)[3] == 0, counts(b)


META_NOW = "frame_push(s, PL_MSG_FRAME_META, mb, build_frame_meta(mb, sizeof mb, m));"
META_THREE_FRAMES_LATE = """{
                        static std::deque<pl_frame_meta> kept[2];
                        kept[cam].push_back(m);
                        if (kept[cam].size() > 3) {
                            frame_push(s, PL_MSG_FRAME_META, mb, build_frame_meta(mb, sizeof mb, kept[cam].front()));
                            kept[cam].pop_front();
                        }
                    }"""


def test_a_picture_whose_frame_meta_is_far_behind_is_dropped_not_kept_waiting(grey, tmp_path):
  # three frames behind, counted and not timed: the first count that is not waited for
  b, pod, learner = grey(fakepod=odd_fakepod(tmp_path, META_NOW, META_THREE_FRAMES_LATE))
  time.sleep(1.0)
  w = Wanting(learner)
  try:
    b.wait_for(lambda: counts(b)[3] >= 4, 20, "pictures without a time")
    assert counts(b)[1] == 0 and not learner.pic().exists(), counts(b)
  finally:
    w.stop()


def test_a_picture_captured_after_it_arrived_is_never_written(grey, tmp_path):
  """The pod stamps its frames 40 ms ahead. By the time the late FRAME_META dates the picture that moment has passed, so the time map and
  "not later than now" both accept it: only the comparison with the picture's own arrival refuses it."""
  b, pod, learner = grey(fakepod=odd_fakepod(tmp_path, "const int64_t t_sof = now - 12000000, t_isp = now;",
                                             "const int64_t t_sof = now + 40000000, t_isp = now;"))
  pod.cmd("rt-late 60")
  time.sleep(1.0)
  w = Wanting(learner)
  try:
    b.wait_for(lambda: counts(b)[2] >= 4, 20, "pictures refused")
    assert counts(b)[1] == 0 and not learner.pic().exists(), counts(b)
  finally:
    w.stop()


def test_a_picture_whose_frame_meta_never_comes_is_never_written(grey):
  b, pod, learner = grey()
  pod.cmd(f"drop {0x200} 1000000")                                     # FRAME_META
  time.sleep(0.5)
  w = Wanting(learner)
  try:
    b.wait_for(lambda: counts(b)[3] >= 3, 20, "pictures without a time")
    assert counts(b)[1] == 0 and not learner.pic().exists(), counts(b)
    pod.cmd(f"drop {0x200} 0")
    b.wait_for(lambda: learner.pic().exists(), 10, "pictures again")
  finally:
    w.stop()


def test_a_picture_that_names_another_frame_time_is_never_written(grey, tmp_path):
  b, pod, learner = grey(fakepod=odd_fakepod(tmp_path, "h.frame_id = frame_id; h.t_sof_ns = t_sof;", "h.frame_id = frame_id; h.t_sof_ns = t_sof + 1;"))
  w = Wanting(learner)
  try:
    b.wait_for(lambda: counts(b)[3] >= 2, 10, "pictures without a time")
  finally:
    w.stop()
  assert counts(b)[1] == 0 and not learner.pic().exists(), counts(b)


def test_health_alone_saying_switched_off_stops_the_asking(grey, tmp_path):
  off = odd_fakepod(tmp_path, "grey_status.load() == PL_GREY_SWITCHED_OFF ? PL_GREY_HEALTH_OFF : PL_GREY_HEALTH_READY", "PL_GREY_HEALTH_OFF")
  b, pod, learner = grey(fakepod=off)
  b.wait_for(lambda: b.pod_state("PA").greyState == 2, 10, "the pod's health byte")
  n = requests_seen(pod)                                               # at most what went out before the first HEALTH
  w = Wanting(learner)
  try:
    time.sleep(3.5)
    assert requests_seen(pod) == n and not learner.pic().exists()
  finally:
    w.stop()


def test_the_world_sees_a_second_writer_of_requests():
  helper = subprocess.Popen([sys.executable, "-c", "import time; time.sleep(30)", "podoutlined"])
  try:
    time.sleep(0.3)
    assert any("podoutlined" in line for line in world.other_writers())
  finally:
    helper.kill()
    helper.wait()


def test_the_picture_file_reads_as_the_layout_says_with_a_reader_of_its_own(grey):
  b, pod, learner = grey()
  learner.mkdir()
  path = learner.dir / "PA.1.req"
  path.write_bytes(grey_reader.request_bytes(1, 4711, boot_ns()))     # the reader's own writer of requests
  os.chmod(path, 0o600)
  b.wait_for(lambda: learner.pic(cam=1).exists(), 10, "a picture")
  p = grey_reader.read_picture(learner.pic(cam=1))
  assert (p["camera"], p["request"], p["width"], p["height"], p["range"]) == (1, 4711, 480, 270, 0)
  assert p["pixels"].startswith(MARK) and p["uncertainty"] >= 1
  frames = [e.podFrame for _, e in b.collector.events("podFrame") if e.podFrame.frameId == p["frame_id"] and e.podFrame.cam == 1]
  assert len(frames) == 1 and abs(p["t_ns"] - frames[0].midExposureNs) <= p["uncertainty"] * 100_000 + 200_000


def test_the_stand_in_learner_of_the_isolation_world_gets_pictures_and_leaves_no_request(grey, tmp_path):
  b, pod, learner = grey()
  facts = tmp_path / "facts.json"
  helper = subprocess.Popen([sys.executable, "-m", "openpilot.starpilot.sidepod.tests.isolation.helpers.grey_learner", str(facts), "60", "PA"],
                            env={**os.environ, "OPENPILOT_PREFIX": b.prefix})
  try:
    b.wait_for(lambda: facts.exists() and len(json.loads(facts.read_text())["pictures"]) == 2, 15, "pictures of both cameras")
  finally:
    helper.terminate()
    helper.wait(10)
  got = json.loads(facts.read_text())
  assert got["marked"] and not got["bad"] and got["requests"] >= 2, got
  assert not list(learner.dir.glob("*.req*"))


def test_no_message_service_carries_a_picture(grey):
  """Nothing is recorded or uploadable because no message holds a picture: no service is made for them, and while pictures flow no
  message of any service holds a picture's bytes."""
  assert not [s for s in SERVICE_LIST if "grey" in s.lower() or "gray" in s.lower()]
  fields = custom.PodLinkState.Pod.schema.fields
  assert {n: fields[n].proto.slot.type.which() for n in fields if n.startswith("grey")} == {
    "greyState": "uint8", "greyRequested": "uint32", "greyDelivered": "uint32", "greyRefused": "uint32", "greyNoTime": "uint32"}
  b, pod, learner = grey()
  socks = [messaging.sub_sock(s, conflate=False, timeout=10) for s in SERVICE_LIST if s.startswith("pod")]
  w = Wanting(learner)
  try:
    b.wait_for(lambda: learner.pic().exists(), 10, "a picture")
    t0, seen = time.monotonic(), 0
    while time.monotonic() - t0 < 3.0:
      for sock in socks:
        for raw in messaging.drain_sock_raw(sock):
          seen += 1
          assert MARK not in raw
      time.sleep(0.05)
  finally:
    w.stop()
  assert seen > 50


def test_the_product_daemon_has_no_gate_switch(podlinkd_bin):
  """The mutation gate builds a podlinkd whose planted breaks are switched on by an environment variable. Nothing of that is in the
  product: not in the program built from this tree, and not in any committed source or build file outside the tests."""
  assert b"SIDEPOD_GATE_BREAK" not in Path(podlinkd_bin).read_bytes()
  sidepod = LINK_DIR.parent
  sources = [f for f in sidepod.rglob("*") if f.is_file() and "tests" not in f.relative_to(sidepod).parts
             and (f.suffix in (".h", ".hpp", ".cc", ".cpp", ".py") or f.name == "SConscript")]
  assert len(sources) > 20
  assert not [str(f) for f in sources if b"gate_break" in f.read_bytes() or b"SIDEPOD_GATE_BREAK" in f.read_bytes()]


def test_the_picture_side_unit_tests(tmp_path):
  """podlinkd/tests/test_grey.cpp (also in the link program's C++ run): here too, so that a planted break in grey.h fails a pytest test."""
  out = os.environ.get("GREY_UNIT_BIN")                          # the mutation gate builds it once for all its cases
  if not out:
    out = tmp_path / "test_grey"
    subprocess.run([*cxx_command(), "-std=c++17", "-O1", "-pthread", "-o", str(out), str(LINK_DIR / "tests" / "main.cpp"),
                    str(LINK_DIR.parent / "podlinkd" / "tests" / "test_grey.cpp")], check=True)
  r = subprocess.run([str(out)], capture_output=True, text=True, timeout=120)
  assert r.returncode == 0, r.stdout[-4000:]


def test_the_learners_own_source_gets_and_reads_the_link_daemons_pictures(grey, monkeypatch):
  """The two sides of the hand-over folder were written separately: the link daemon (podlinkd/grey.h) against the learner's own picture source
  (outline_source.PodGreyPictures), not against a reader of the harness."""
  b, pod, learner = grey()
  monkeypatch.setenv("OPENPILOT_PREFIX", b.prefix)
  counts = []
  source = outline_source.PodGreyPictures(count=counts.append)
  assert source.directory == str(learner.dir)
  keys, got, loaded = {("PA", 0), ("PA", 1)}, dict.fromkeys((("PA", 0), ("PA", 1)), 0), 0
  t_end = time.monotonic() + 20
  while time.monotonic() < t_end and min(got.values()) < 3:
    source.want(keys, boot_ns())
    for key in keys:
      shot = source.take(key, boot_ns())
      if shot is not None:
        got[key] += 1
        assert shot.cam == key[1] and 0 <= boot_ns() - shot.t_ns < 2_000_000_000
        picture = source.load(shot, *shot.size)
        loaded += picture is not None and picture.shape == (shot.size[1], shot.size[0])
    time.sleep(0.05)
  assert min(got.values()) >= 3 and loaded == sum(got.values()) and counts == [], (got, loaded, counts)
  source.clear()
  assert not list(learner.dir.glob("*.req*"))
