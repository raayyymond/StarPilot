"""ABI checks of the ctypes binding of the native tracker: version at load, struct sizes against the C header, fallback to Python."""
import ctypes as C
import subprocess
from pathlib import Path

import pytest

from openpilot.starpilot.sidepod.tests.cxx import cxx_command

try:
  from openpilot.starpilot.sidepod.track import native
  LIB = native.lib()
except ImportError:   # library not built
  native, LIB = None, None

HEADER_DIR = Path(__file__).parents[1] / "track" / "native"
needs_lib = pytest.mark.skipif(LIB is None, reason="libpodtrack.so not built")
C_NAMES = {"Config": "pt_config", "CamCalib": "pt_camera_calib", "Detection": "pt_detection", "CameraFrame": "pt_camera_frame",
           "EgoSampleC": "pt_ego_sample", "OutputC": "pt_output", "LaneLine": "pt_lane_line", "CommaLanes": "pt_comma_lanes",
           "Measurements": "pt_measurements", "TrackOutC": "pt_track_out"}


@needs_lib
def test_binding_sizes_match_the_header_for_every_struct(tmp_path):
  # LaneLine, CommaLanes, Measurements and TrackOut were not covered by the library's own pt_sizeof (before: a layout change of
  # those would have crashed or silently corrupted); the header is compiled here and compared with the ctypes layouts
  cxx = cxx_command()
  if cxx is None:
    pytest.skip("no C++ compiler")
  names = native.ABI_STRUCTS
  assert set(names) == set(C_NAMES)
  src = tmp_path / "sizes.cpp"
  src.write_text('#include <cstdio>\n#include "podtrack.h"\nint main() {\n' +
                 "".join(f'  std::printf("{n} %zu\\n", sizeof({C_NAMES[n]}));\n' for n in names) +
                 '  std::printf("ABI %d\\n", PT_ABI_VERSION);\n  return 0;\n}\n')
  exe = tmp_path / "sizes"
  subprocess.run([*cxx, "-std=c++17", f"-I{HEADER_DIR}", str(src), "-o", str(exe)], check=True, capture_output=True)
  out = dict(line.split() for line in subprocess.run([str(exe)], check=True, capture_output=True, text=True).stdout.splitlines())
  assert int(out["ABI"]) == native.ABI_VERSION
  for n in names:
    assert int(out[n]) == C.sizeof(getattr(native, n)), n


@needs_lib
def test_library_exports_what_the_binding_checks():
  assert LIB.pt_abi_version() == native.ABI_VERSION
  for which, name in enumerate(native.ABI_STRUCTS):
    size = LIB.pt_sizeof(which)
    assert size == -1 or size == C.sizeof(getattr(native, name)), name


class Fn:
  """a callable that, like a ctypes function, accepts argtypes / restype."""

  def __init__(self, fn):
    self.fn = fn

  def __call__(self, *args):
    return self.fn(*args)


class Wrapper:
  """the real library with a different answer to `pt_abi_version` / `pt_sizeof`."""

  def __init__(self, real, abi=None, sizes=None):
    self.real = real
    self.pt_abi_version = Fn(lambda: real.pt_abi_version() if abi is None else abi)
    self.pt_sizeof = Fn(lambda which: (sizes or {}).get(which, real.pt_sizeof(which)))

  def __getattr__(self, name):
    return getattr(self.real, name)


@needs_lib
@pytest.mark.parametrize("abi,sizes,words", [(native and native.ABI_VERSION + 1, None, "pt_abi_version"), (None, {6: 1}, "LaneLine"),
                                             (None, {7: 1}, "CommaLanes"), (None, {8: 1}, "Measurements"), (None, {9: 1}, "TrackOutC"),
                                             (None, {5: 1}, "OutputC")])
def test_mismatch_makes_the_native_core_unavailable_and_the_factory_falls_back(monkeypatch, abi, sizes, words):
  from openpilot.starpilot.sidepod import podtrackd
  real = C.CDLL(str(native._find_lib()))
  monkeypatch.setattr(native, "_lib", None)
  monkeypatch.setattr(native.C, "CDLL", lambda path: Wrapper(real, abi, sizes))
  with pytest.raises(native.NativeTrackerUnavailable, match=words):
    native.lib()
  from openpilot.starpilot.sidepod.tests.test_podtrackd_util import example_calibration
  core, name = podtrackd.make_core(None, [example_calibration("x").calibs("left")["l0"]], "native")
  assert name == "python"                                   # the daemon reports core 0 in its health
