"""P7 proof: a drive with the stock logger, fake publishers for every Pod* service and podlog leaves comma connect with stock data only.

Real parts: loggerd + encoderd (the fork's own loggerd test configuration), the uploader's file listing, athenad's
listDataDirectory / uploadFilesToUrls / getMessage. The pod serial marker is in every pod message that has a text field, an 8-byte marker
is in the first uint64 of every other pod message and in the pod video bytes. `check_isolation` is the single assertion routine; the
negative controls run it against a tampered copy and against a flipped service table and show it fails.
"""
import hashlib
import os
import platform
import shutil
import subprocess
import sys
import threading
import time
from pathlib import Path

import numpy as np
import zstandard as zstd

import openpilot.cereal.messaging as messaging
from openpilot.cereal import log
from openpilot.cereal.services import SERVICE_LIST
from openpilot.cereal.visionipc import VisionStreamType
from msgq.visionipc import VisionIpcServer
from openpilot.common.basedir import BASEDIR
from openpilot.common.hardware.hw import Paths
from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.starpilot.sidepod.podlog.paths import MARKERS_FILE, POD_MARKERS, is_pod_service, is_pod_text, pod_log_root
from openpilot.starpilot.sidepod.podlog.podlogd import LOG_NAME, SEGMENT_RE, PodLog, read_podlog
from openpilot.system.athena import athenad
from openpilot.system.loggerd.uploader import Uploader
from openpilot.system.manager.process_config import managed_processes
from openpilot.tools.lib.logreader import LogReader

SERIAL = b"PODSERIAL-7f3a91c2"
TOKEN = b"PODMARK1"
POD_SERVICES = sorted(s for s in SERVICE_LIST if is_pod_service(s))
STOCK_SEGMENT_FILES = {"rlog.zst", "qlog.zst", "qcamera.ts", "fcamera.hevc", "dcamera.hevc", "ecamera.hevc", ".cloud-provider"}


def ensure_host_loggerd(names=("loggerd", "encoderd")):
  """The tracked loggerd / encoderd are the device (aarch64) builds and the host sync restores them: build the host ones when needed."""
  want = {"x86_64": 0x3E, "aarch64": 0xB7}[platform.machine()]
  targets = [f"openpilot/system/loggerd/{n}" for n in names]
  def machine(path):
    with open(os.path.join(BASEDIR, path), "rb") as f:
      return int.from_bytes(f.read(20)[18:20], "little")
  if any(machine(t) != want for t in targets):
    for t in targets:                                  # scons would call the restored device binary up to date
      os.unlink(os.path.join(BASEDIR, t))
    subprocess.check_call([sys.executable, "-m", "SCons", "-j6", *targets], cwd=BASEDIR)


def pod_message(name: str, i: int):
  msg = messaging.new_message(name)
  body = getattr(msg, name)
  if name in ("podLinkState", "podCalibration"):
    body.init("pods", 1)[0].serial = SERIAL.decode()
  else:
    for fname, field in body.schema.fields.items():
      if field.proto.slot.type.which() == "uint64":
        setattr(body, fname, int.from_bytes(TOKEN, "little"))
        break
    else:
      raise AssertionError(f"{name} has no uint64 field to carry the marker")
  return msg


def _bytes_of(path: Path) -> bytes:
  data = path.read_bytes()
  if path.suffix == ".zst":
    with zstd.ZstdDecompressor().stream_reader(data) as reader:
      data = reader.read()
  return data


def check_isolation(stock_root: str, services=None):
  """Everything that must hold about the stock root; raises AssertionError."""
  services = services or SERVICE_LIST
  stock = Path(stock_root)
  # (a) the service table
  for name, service in services.items():
    if is_pod_service(name):
      assert not service.should_log and service.decimation is None, f"{name} would reach rlog / qlog"
  # the stock set of files and no pod name anywhere
  segments = [d for d in stock.iterdir() if d.is_dir() and SEGMENT_RE.fullmatch(d.name)]
  assert segments, "no stock segments"
  for d in stock.rglob("*"):
    assert "pod" not in d.name.lower(), f"pod name in the stock root: {d}"
  for d in segments:
    names = {f.name for f in d.iterdir() if f.is_file()}
    assert names == STOCK_SEGMENT_FILES, f"{d.name}: {names ^ STOCK_SEGMENT_FILES}"
    for log_name in ("rlog.zst", "qlog.zst"):
      kinds = {e.which() for e in LogReader(str(d / log_name))}
      assert not {k for k in kinds if k.lower().startswith("pod")}, f"{d.name}/{log_name}: {sorted(k for k in kinds if k.lower().startswith('pod'))}"
  # no marker anywhere, also inside the compressed logs
  for f in stock.rglob("*"):
    if f.is_file():
      data = _bytes_of(f)
      assert SERIAL not in data and TOKEN not in data, f"pod marker in {f}"
  # what the uploader would send, and what athenad lists
  uploader = Uploader("0000000000000000", stock_root)
  for name, key, fn in uploader.list_upload_files(False):
    assert name in STOCK_SEGMENT_FILES and "pod" not in key.lower(), (name, key)
  listed = athenad.listDataDirectory()
  assert listed and all(os.path.basename(p) in STOCK_SEGMENT_FILES for p in listed), listed


class TestUploadIsolation(OpenpilotTestCase):
  def _drive(self, num_segs=3, segment_length=4):
    w, h = 320, 240
    spec = (w, h, w * h * 3 // 2, w, w * h)
    streams = [(VisionStreamType.VISION_STREAM_NARROW_ROAD, "narrowRoadCameraState"), (VisionStreamType.VISION_STREAM_CABIN, "cabinCameraState"),
               (VisionStreamType.VISION_STREAM_WIDE_ROAD, "wideRoadCameraState")]
    ensure_host_loggerd()
    Params().put("RecordFront", True, block=True)
    os.environ["LOGGERD_TEST"] = "1"
    os.environ["LOGGERD_SEGMENT_LENGTH"] = str(segment_length)

    sm = messaging.SubMaster(["narrowRoadEncodeData"])
    pm = messaging.PubMaster([s for _, s in streams] + ["rawAudioData"] + POD_SERVICES)
    vipc = VisionIpcServer("camerad")
    for stream_type, _ in streams:
      vipc.create_buffers_with_sizes(stream_type, 40, *spec)
    vipc.start_listener()

    params = Params()
    socks = [messaging.sub_sock(s, conflate=False, timeout=0) for s in POD_SERVICES]
    podlog = PodLog(pod_log_root(), Paths.log_root(), POD_SERVICES, lambda: params.get("CurrentRoute"), sockets=socks)
    stop = threading.Event()

    def pump():
      while not stop.is_set():
        podlog.step()
        time.sleep(0.01)
    thread = threading.Thread(target=pump)

    managed_processes["loggerd"].start()                                  # forked before any thread of ours exists
    managed_processes["encoderd"].start()
    assert pm.wait_for_readers_to_update("narrowRoadCameraState", timeout=10, dt=0.001)
    thread.start()
    sent = 0
    try:
      for n in range(1, num_segs * segment_length * 20 + 1):
        for stream_type, state in streams:
          vipc.send(stream_type, np.empty(spec[2], dtype=np.uint8).tobytes(), n, int(n / 20 * 1e9), int(n / 20 * 1e9))
          msg = messaging.new_message(state)
          getattr(msg, state).frameId = n
          pm.send(state, msg)
        audio = messaging.new_message("rawAudioData")
        audio.rawAudioData.data = bytes(1600)
        audio.rawAudioData.sampleRate = 16000
        pm.send("rawAudioData", audio)
        for name in POD_SERVICES:
          pm.send(name, pod_message(name, n))
          sent += 1
        if podlog.dir:                                              # the part podlinkd plays: video bytes into the pod tree
          with open(os.path.join(podlog.dir, "pod_lf.hevc"), "ab") as f:
            f.write(b"\x00\x00\x00\x01" + SERIAL + TOKEN * 20)
        for _, state in streams:
          assert pm.wait_for_readers_to_update(state, timeout=5, dt=0.001)
        sm.update(100)
        time.sleep(0.01)
    finally:
      managed_processes["loggerd"].stop()
      managed_processes["encoderd"].stop()
      time.sleep(0.3)
      stop.set()
      thread.join()
      podlog.close()
    return podlog, sent

  def test_drive(self):
    podlog, sent = self._drive()
    stock = Paths.log_root()
    check_isolation(stock)

    # the pod tree DOES hold the messages, in segments aligned with the stock ones, and parses
    pod_root = Path(pod_log_root())
    assert pod_root.parent == Path(stock.rstrip("/")).parent and not str(pod_root).startswith(stock.rstrip("/") + "/")
    stock_names = {d.name for d in Path(stock).iterdir() if SEGMENT_RE.fullmatch(d.name)}
    pod_dirs = {d.name: d for d in pod_root.iterdir() if SEGMENT_RE.fullmatch(d.name)}
    assert len(pod_dirs) >= 3 and set(pod_dirs) <= stock_names
    seen, total = set(), 0
    for name, d in pod_dirs.items():
      events = read_podlog(str(d / LOG_NAME))
      total += len(events)
      seen |= {e.which() for e in events}
      meta = (d / "segment.json").read_text()
      assert f'"segment": {name.rsplit("--", 1)[1]}' in meta and name.rsplit("--", 1)[0] in meta
      assert SERIAL in (d / "pod_lf.hevc").read_bytes() if (d / "pod_lf.hevc").exists() else True
    assert seen == set(POD_SERVICES), set(POD_SERVICES) ^ seen
    assert total >= 0.7 * sent, (total, sent)                       # a few frames at the edges of a segment may fall between rotations
    assert any((d / "pod_lf.hevc").exists() for d in pod_dirs.values())

    # athenad cannot be asked for a pod path nor a pod service
    seg = sorted(pod_dirs)[0]
    for fn in (f"../podlog/{seg}/{LOG_NAME}", f"/{pod_root}/{seg}/{LOG_NAME}", f"{seg}/pod_lf.hevc", f"{seg}/../../podlog/{seg}/{LOG_NAME}"):
      try:
        res = athenad.dispatcher["uploadFilesToUrls"]([{"fn": fn, "url": "https://example.invalid/u", "headers": {}}])
      except TypeError:
        continue                                                    # refused by the request validator (absolute path, `..`)
      assert res["enqueued"] == 0 and res.get("failed") == [fn], (fn, res)
    assert athenad.listDataDirectory(f"{seg}/pod") == [] and all("pod" not in p for p in athenad.listDataDirectory())
    for name in POD_SERVICES:
      try:
        athenad.dispatcher["getMessage"](name)
      except TypeError:
        continue
      raise AssertionError(f"getMessage({name}) was accepted")

  def test_negative_control_tampered_stock_root_fails(self):
    self._drive(num_segs=2)
    stock = Paths.log_root()
    check_isolation(stock)                                           # passes as recorded
    seg = sorted(d for d in Path(stock).iterdir() if SEGMENT_RE.fullmatch(d.name))[0]
    # a pod event slipped into the rlog, as if one service had should_log True
    rlog = seg / "rlog.zst"
    with zstd.ZstdDecompressor().stream_reader(rlog.read_bytes()) as reader:
      data = reader.read()
    rlog.write_bytes(zstd.compress(data + pod_message("podFrame", 0).to_bytes(), 3))
    try:
      check_isolation(stock)
    except AssertionError:
      pass
    else:
      raise AssertionError("check_isolation did not notice a pod event in rlog")

  def test_negative_control_flipped_service_fails(self):
    flipped = dict(SERVICE_LIST)
    name = POD_SERVICES[0]
    flipped[name] = type(SERVICE_LIST[name])(True, SERVICE_LIST[name].frequency)
    self._drive(num_segs=2)
    check_isolation(Paths.log_root())
    try:
      check_isolation(Paths.log_root(), flipped)
    except AssertionError as e:
      assert name in str(e)
    else:
      raise AssertionError("a should_log pod service was not noticed")

  def test_retention_deletes_oldest_pod_segments_and_never_the_stock_root(self):
    stock, pod = Path(Paths.log_root()), Path(pod_log_root())
    stock.mkdir(parents=True, exist_ok=True)
    for n in range(4):
      (stock / f"2026-01-01--00-00-00--{n}").mkdir()
      (stock / f"2026-01-01--00-00-00--{n}" / "rlog.zst").write_bytes(b"s" * 1000)
      (pod / f"2026-01-01--00-00-00--{n}").mkdir(parents=True)
      (pod / f"2026-01-01--00-00-00--{n}" / LOG_NAME).write_bytes(b"p" * 1000)
      os.utime(pod / f"2026-01-01--00-00-00--{n}", (1000 + n, 1000 + n))
    (pod / "swaglog.txt").write_text("not a segment")
    digest = lambda: sorted((str(p), hashlib.sha256(p.read_bytes()).hexdigest()) for p in stock.rglob("*") if p.is_file())  # noqa: E731
    before = digest()
    podlog = PodLog(str(pod), str(stock), POD_SERVICES, lambda: "", cap_bytes=2500)
    assert podlog.retention() == 2
    assert sorted(d.name for d in pod.iterdir() if d.is_dir()) == ["2026-01-01--00-00-00--2", "2026-01-01--00-00-00--3"]
    assert (pod / "swaglog.txt").exists() and digest() == before
    assert PodLog(str(pod), str(stock), POD_SERVICES, lambda: "", cap_bytes=0).retention() == 2   # cap 0 empties the pod tree, not the stock root
    assert digest() == before
    for bad in (str(stock), str(stock / "x")):
      try:
        PodLog(bad, str(stock), POD_SERVICES, lambda: "")
      except ValueError:
        continue
      raise AssertionError("a pod root inside the stock root was accepted")

  # ---- bootlog: `journalctl -b` and the launch log go to comma connect (system/loggerd/bootlog.cc drops pod lines) ----
  JOURNAL_STOCK = ["[   12.001] comma systemd[1]: Started comma.service.", "[   13.250] comma manager[812]: starting loggerd"]
  JOURNAL_POD = [f"[   14.100] comma podlinkd[900]: link up serial {SERIAL.decode()}", "[   14.200] comma PodTrackd[901]: track 3 lost",
                 "[   14.300] comma manager[812]: start Sidepod stack", "[   14.400] comma python3[902]: podlogd: retention 2 segments",
                 "[   14.500] comma python3[903]: podinspect opened route"]

  def _gen_bootlog(self, journal_lines, launch_lines, copy_elsewhere=False):
    ensure_host_loggerd(("bootlog",))
    fake = Path(os.environ.get("TMPDIR", "/tmp")) / f"fakejournal_{os.getpid()}"
    fake.mkdir(exist_ok=True)
    script = fake / "journalctl"
    script.write_text("#!/bin/sh\ncat <<'EOF'\n" + "\n".join(journal_lines) + "\nEOF\n")
    script.chmod(0o755)
    Path("/tmp/launch_log").write_text("\n".join(launch_lines) + "\n")
    env = {**os.environ, "PATH": f"{fake}:{os.environ['PATH']}"}
    cwd = os.path.join(BASEDIR, "openpilot/system/loggerd")
    if copy_elsewhere:                                               # the word list is found relative to system/loggerd: not found from here
      cwd = fake / "elsewhere"
      cwd.mkdir(exist_ok=True)
      shutil.copy(os.path.join(BASEDIR, "openpilot/system/loggerd/bootlog"), cwd / "bootlog")
    subprocess.check_call(["./bootlog"], cwd=cwd, env=env, stdout=subprocess.DEVNULL)
    boot_dir = Path(Paths.log_root()) / "boot"
    return max((p for p in boot_dir.glob("*.zst") if not p.name.startswith(".")), key=lambda p: p.stat().st_mtime_ns)

  @staticmethod
  def check_bootlog(path):
    """No pod marker in the boot message's command output and launch log, none of the serial anywhere, stock lines kept."""
    events = list(LogReader(str(path)))
    boot = next(e for e in events if e.which() == "boot").boot
    texts = [bytes(c.value).decode() for c in boot.commands.entries] + [boot.launchLog]
    for text in texts:
      assert not is_pod_text(text), [ln for ln in text.splitlines() if is_pod_text(ln)]
    assert SERIAL not in _bytes_of(Path(path))
    assert all(any(line in t for t in texts) for line in TestUploadIsolation.JOURNAL_STOCK + ["launch stock line"]), texts

  def test_bootlog_drops_pod_lines(self):
    path = self._gen_bootlog(self.JOURNAL_STOCK + self.JOURNAL_POD, ["launch stock line", "launch podlinkd line"])
    self.check_bootlog(path)

  def test_bootlog_negative_control_unfiltered_text_fails_the_check(self):
    path = self._gen_bootlog(self.JOURNAL_STOCK + self.JOURNAL_POD, ["launch stock line", "launch podlinkd line"])
    self.check_bootlog(path)                                         # the real one passes
    raw = "\n".join(self.JOURNAL_STOCK + self.JOURNAL_POD + ["launch stock line"]) + "\n"
    out = []
    for ev in LogReader(str(path)):                                   # the same log with the journal text as an unfiltered bootlog would carry it
      b = ev.as_builder()
      if b.which() == "boot":
        b.boot.commands.entries[0].value = raw.encode()
      out.append(b.to_bytes())
    tampered = path.with_name("tampered.zst")
    tampered.write_bytes(zstd.compress(b"".join(out), 3))
    try:
      self.check_bootlog(tampered)
    except AssertionError:
      pass
    else:
      raise AssertionError("check_bootlog did not notice unfiltered pod lines")

  def test_bootlog_fails_closed_when_the_word_list_is_not_found(self):
    path = self._gen_bootlog(self.JOURNAL_STOCK + self.JOURNAL_POD, ["launch stock line"], copy_elsewhere=True)
    boot = next(e for e in LogReader(str(path)) if e.which() == "boot").boot
    assert all(bytes(c.value) == b"" for c in boot.commands.entries) and boot.launchLog == ""

  def test_bootlog_and_python_share_one_pod_word_list(self):
    src = (Path(BASEDIR) / "openpilot/system/loggerd/bootlog.cc").read_text()
    assert "pod_markers.txt" in src and not any(m in src.lower() for m in POD_MARKERS if m != "sidepod"), "a second copy of the words"
    lines = MARKERS_FILE.read_text().splitlines()
    assert lines and all(ln and ln == ln.strip().lower() for ln in lines), lines   # no blank / comment lines: the C++ reader takes every line
    assert tuple(lines) == POD_MARKERS and is_pod_text("x PodLinkD y") and not is_pod_text("manager: starting loggerd")

  def test_pod_stack_is_configured_away_from_the_stock_tree(self):
    cmd = managed_processes["podlinkd"].cmdline
    root = cmd[cmd.index("--log-root") + 1]                         # fixed when the manager config is imported (a test prefix differs from it)
    assert root.rstrip("/").endswith("/podlog") and "realdata" not in root and not root.startswith(Paths.log_root())
    assert "podlogd" in managed_processes
    shutil.rmtree(pod_log_root(), ignore_errors=True)
