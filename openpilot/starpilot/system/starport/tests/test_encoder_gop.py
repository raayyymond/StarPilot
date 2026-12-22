"""Keyframes on demand only, the encoder rate-control fps, and the frame-order trace (video hitch diagnosis)."""
import ctypes
from pathlib import Path
from types import SimpleNamespace

import pytest

from openpilot.starpilot.system.starport import hw_encoder, supervisor
from openpilot.starpilot.system.starport.hw_encoder import CAMERA_FPS, HW_FPS, HardwareH264Encoder

KEY = b"\x00\x00\x00\x01\x67\x42\x00\x1f\x00\x00\x00\x01\x68\xce\x3c\x80\x00\x00\x00\x01\x65\x88\x84\x00"
INTER = b"\x00\x00\x00\x01\x41\x9a\x00\x10"


class FakeFunction:
  def __init__(self, impl):
    self.impl = impl
    self.argtypes = self.restype = None

  def __call__(self, *args):
    return self.impl(*args)


class FakeLibrary:
  def __init__(self, abi: int):
    self.abi = abi
    self.created = []
    self.keys = []
    self.starport_encoder_abi = FakeFunction(lambda: self.abi)
    self.starport_encoder_create = FakeFunction(self._create)
    self.starport_encoder_encode = FakeFunction(self._encode)
    self.starport_encoder_encode_nv12 = FakeFunction(self._encode)
    self.starport_encoder_destroy = FakeFunction(lambda _handle: None)

  def _create(self, *args):
    self.created.append(args[:-2])
    return 1

  def _encode(self, _handle, _source, _length, key, output, _capacity, _error, _size):
    self.keys.append(int(key))
    data = KEY if key else INTER
    ctypes.memmove(output, data, len(data))
    return len(data)


def make(monkeypatch, tmp_path, abi: int, **kwargs):
  library = FakeLibrary(abi)
  monkeypatch.setattr(hw_encoder.ctypes, "CDLL", lambda _path: library)
  return library, HardwareH264Encoder(1280, 720, library=tmp_path / "lib.so", **kwargs)


def test_keyframes_only_when_asked_no_periodic_idr(monkeypatch, tmp_path):
  library, encoder = make(monkeypatch, tmp_path, 5)
  pixels = bytes(1280 * 720 * 4)
  encoder.encode_rgba(pixels, keyframe=True)  # session start / focus / reset
  for _ in range(299):
    encoder.encode_rgba(pixels)
  encoder.encode_rgba(pixels, keyframe=True)  # a later reset asks again
  assert library.keys[0] == 1 and library.keys[-1] == 1 and sum(library.keys) == 2
  assert encoder.periodic_idr is False


def test_rate_fps_follows_content_when_library_supports_it(monkeypatch, tmp_path):
  library, encoder = make(monkeypatch, tmp_path, 5, rate_fps=CAMERA_FPS)
  assert library.created[0][2] == CAMERA_FPS and encoder.rate_fps == CAMERA_FPS and encoder.fps == HW_FPS
  library, encoder = make(monkeypatch, tmp_path, 5)
  assert library.created[0][2] == HW_FPS
  library, encoder = make(monkeypatch, tmp_path, 5, rate_fps=24)
  assert library.created[0][2] == HW_FPS  # only the two rates the library accepts


def test_older_library_keeps_30_fps_and_reports_periodic_idr(monkeypatch, tmp_path):
  library, encoder = make(monkeypatch, tmp_path, 4, rate_fps=CAMERA_FPS)
  assert library.created[0][2] == HW_FPS and encoder.rate_fps == HW_FPS and encoder.periodic_idr is True


def test_encoder_source_requests_idr_only_on_demand():
  source = (Path(hw_encoder.__file__).parent / "hw" / "starport_encoder.cc").read_text()
  assert "NUM_P_FRAMES, 1 << 24" in source and "if (key) control(V4L2_CID_MPEG_VIDC_VIDEO_REQUEST_IFRAME" in source
  assert "(fps != 30 && fps != 20)" in source and "return 5; }" in source


def frame(frame_id: int, captured_ms: float):
  return SimpleNamespace(frame_id=frame_id, captured_ns=int(captured_ms * 1e6))


def test_trace_counts_keyframes_and_backsteps():
  events = []
  owner = SimpleNamespace(log=lambda name, **fields: events.append((name, fields)))
  trace = {"keyframes": 0, "unrequested_keyframes": 0, "frames_since_key": 0, "max_gap_frames": 0, "backsteps": 0,
           "repeats": 0, "max_captured_gap_ms": 0.0, "min_captured_gap_ms": None, "logged_backsteps": 0}
  record = lambda previous, current, key, requested: supervisor.Supervisor._trace_frame(
    owner, trace, previous, current, 100, key, requested)
  first = frame(10, 0)
  record(None, first, True, True)                     # requested start keyframe
  second = frame(11, 50)
  record(first, second, False, False)
  third = frame(12, 100)
  record(second, third, True, False)                  # an IDR nobody asked for
  back = frame(11, 90)
  record(third, back, False, False)                   # goes back in time
  assert trace["keyframes"] == 2 and trace["unrequested_keyframes"] == 1 and trace["max_gap_frames"] == 1
  assert trace["backsteps"] == 1 and trace["max_captured_gap_ms"] == 50.0 and trace["min_captured_gap_ms"] == 50.0
  names = [name for name, _ in events]
  assert names == ["video_unrequested_keyframe", "video_backstep"]


@pytest.mark.parametrize("name", ["_trace_frame"])
def test_supervisor_has_trace_hook(name):
  assert hasattr(supervisor.Supervisor, name)
