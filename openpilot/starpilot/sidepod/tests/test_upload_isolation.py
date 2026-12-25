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
import tempfile
import threading
import time
from pathlib import Path
from unittest import mock

import numpy as np
import zstandard as zstd

import openpilot.cereal.messaging as messaging
from openpilot.cereal import log
from openpilot.cereal.services import SERVICE_LIST
from openpilot.cereal.visionipc import VisionStreamType
from msgq.visionipc import VisionIpcServer
from openpilot.common.basedir import BASEDIR
from openpilot.common.hardware import COMMA_HARDWARE
from openpilot.common.hardware.hw import Paths
from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.cereal.services import POD_SERVICES as POD_SERVICE_SET
from openpilot.starpilot.sidepod.tests import podlog_guard
from openpilot.starpilot.sidepod.podlog.paths import pod_log_root
from openpilot.starpilot.sidepod.podlog.podlogd import LOG_NAME, SEGMENT_RE, PodLog, log_files, read_podlog_dir
from openpilot.system.athena import athenad
from openpilot.system.camerad.cameras.nv12_info import get_nv12_info
from openpilot.system.loggerd.uploader import Uploader
from openpilot.system.manager.process_config import managed_processes
from openpilot.tools.lib.logreader import LogReader

SERIAL = b"PODSERIAL-7f3a91c2"
TOKEN = b"PODMARK1"
POD_SERVICES = sorted(POD_SERVICE_SET)
STOCK_SEGMENT_FILES = {"rlog.zst", "qlog.zst", "qcamera.ts", "fcamera.hevc", "dcamera.hevc", "ecamera.hevc", ".cloud-provider"}


def ensure_host_loggerd(names=("loggerd", "encoderd")):
  """The tracked loggerd / encoderd are the device (aarch64) builds and the host sync restores them: build the host ones when needed."""
  want = {"x86_64": 0x3E, "aarch64": 0xB7}[platform.machine()]
  targets = [f"openpilot/system/loggerd/{n}" for n in names]
  def machine(path):
    try:
      with open(os.path.join(BASEDIR, path), "rb") as f:
        return int.from_bytes(f.read(20)[18:20], "little")
    except FileNotFoundError:                          # the source-build branch does not track the device builds (sidepod/BUILD.md): nothing there yet
      return None
  if any(machine(t) != want for t in targets):
    for t in targets:                                  # scons would call the restored device binary up to date
      if machine(t) is not None:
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
    if name in POD_SERVICE_SET:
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
  with mock.patch.object(os, "nice"):      # Uploader.__init__ lowers its process's priority: here that is the test worker, for every later test
    uploader = Uploader("0000000000000000", stock_root)
  for name, key, fn in uploader.list_upload_files(False):
    assert name in STOCK_SEGMENT_FILES and "pod" not in key.lower(), (name, key)
  listed = athenad.listDataDirectory()
  assert listed and all(os.path.basename(p) in STOCK_SEGMENT_FILES for p in listed), listed


class TestUploadIsolation(OpenpilotTestCase):
  def setUp(self):
    super().setUp()
    # no test here may leave the worker at another priority (it cannot be raised back without privilege)
    niceness = os.getpriority(os.PRIO_PROCESS, 0)
    self.addCleanup(lambda: self.assertEqual(os.getpriority(os.PRIO_PROCESS, 0), niceness, "the test changed the worker's priority"))
    # A test must never write into the product's pod log folder (podlog_guard.py), so this class does not clear POD_LOG_ROOT: it points it at a folder of its
    # own, named `podlog` like the product one, and every expected path below is derived from the variable.
    saved = os.environ.get("POD_LOG_ROOT")
    base = tempfile.mkdtemp(prefix="sidepod_upload_isolation_")
    self.pod_root = os.path.join(base, "podlog")
    os.environ["POD_LOG_ROOT"] = self.pod_root
    self.addCleanup(shutil.rmtree, base, ignore_errors=True)
    self.addCleanup(os.environ.pop, "POD_LOG_ROOT", None) if saved is None else self.addCleanup(os.environ.__setitem__, "POD_LOG_ROOT", saved)
    podlog_guard.check()                                              # still refuses a product location
    assert pod_log_root() == self.pod_root

  def _drive(self, num_segs=3, segment_length=4):
    if COMMA_HARDWARE:      # the device encoder (V4L, VENUS) refuses 320x240 (VIDIOC_STREAMON fails and encoderd aborts, also with camerad's aligned layout;
      w, h = 640, 480       # measured on the comma 4, 2026-12-14): a size it takes, in camerad's buffer layout
      stride, y_height, _, size = get_nv12_info(w, h)
      spec = (w, h, size, stride, stride * y_height)
    else:                   # the host encoder (ffmpeg) takes the small packed layout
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
        seg_dir = podlog.dir                                        # read once: the pump thread changes it (a second read can be "")
        if seg_dir:                                                 # the part podlinkd plays: video bytes into the pod tree
          with open(os.path.join(seg_dir, "pod_lf.hevc"), "ab") as f:
            f.write(b"\x00\x00\x00\x01" + SERIAL + TOKEN * 20)
        for _, state in streams:
          assert pm.wait_for_readers_to_update(state, timeout=5, dt=0.001)
        sm.update(100)
        time.sleep(0.01)
      for name in ("encoderd", "loggerd"):                          # a dead encoder writes no camera files: say so here, not as a file-set mismatch
        proc = managed_processes[name].proc
        assert proc is not None and proc.is_alive(), f"{name} died during the drive (exit code {getattr(proc, 'exitcode', None)})"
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
    assert str(pod_root) == self.pod_root and not str(pod_root).startswith(stock.rstrip("/") + "/")
    stock_names = {d.name for d in Path(stock).iterdir() if SEGMENT_RE.fullmatch(d.name)}
    all_dirs = {d.name: d for d in pod_root.iterdir() if SEGMENT_RE.fullmatch(d.name)}
    pod_dirs = {n: d for n, d in all_dirs.items() if not n.startswith("offroad_")}
    for name, d in all_dirs.items():                              # P5: link / calibration state while offroad lives in offroad_<UTC>--<n>, nothing else does
      if name.startswith("offroad_"):
        off_events, off_damaged = read_podlog_dir(str(d))
        assert off_damaged == 0 and {e.which() for e in off_events} <= {"podLinkState", "podCalibration"}, name
    assert len(pod_dirs) >= 3 and set(pod_dirs) <= stock_names
    seen, total = set(), 0
    for name, d in pod_dirs.items():
      events, damaged = read_podlog_dir(str(d))
      assert damaged == 0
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

  def test_pod_stack_is_configured_away_from_the_stock_tree(self):
    from openpilot.starpilot.sidepod import supervisor
    table = {p.name: p for p in supervisor.table()}
    cmd = table["podlinkd"].cmdline
    root = cmd[cmd.index("--log-root") + 1]
    assert root == self.pod_root and "realdata" not in root and not root.startswith(Paths.log_root())
    assert "podlogd" in table
    assert not any("pod" in name.lower() for name in managed_processes), "the stock manager knows no pod process (design 2.2)"
    shutil.rmtree(pod_log_root(), ignore_errors=True)


def test_report_closes_its_socket_when_nobody_listens(monkeypatch):
  """A socket dropped open is freed with a ResourceWarning, and a SIGTERM exit that lands inside that warning is silently lost."""
  import gc
  import warnings
  from openpilot.common import pod_isolation
  monkeypatch.setattr(pod_isolation, "pod_log_ipc", lambda: "/nonexistent/pod-log-socket")     # nobody listens: sendto fails
  gc.collect()                                                                                 # leftovers of earlier tests warn here, not below
  with warnings.catch_warnings(record=True) as seen:
    warnings.simplefilter("always")
    pod_isolation.report("nobody hears this")
    gc.collect()
  assert not [str(w.message) for w in seen if issubclass(w.category, ResourceWarning) and "socket" in str(w.message)]
