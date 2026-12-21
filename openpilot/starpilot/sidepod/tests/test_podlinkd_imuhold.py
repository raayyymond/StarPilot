"""podlinkd/imuhold.h: IMU batches held while the comma-side IMU clock warms up (C++ unit tests, built here, no podlinkd binary needed)."""
import subprocess

from openpilot.common.basedir import BASEDIR
from openpilot.starpilot.sidepod.tests.cxx import cxx_command
from pathlib import Path

SIDEPOD = Path(BASEDIR) / "openpilot" / "starpilot" / "sidepod"


def test_imuhold_cpp_tests(tmp_path):
  cxx = cxx_command()
  assert cxx, "no C++ compiler (CXX, c++, g++, clang++)"
  exe = tmp_path / "imuhold_tests"
  srcs = [SIDEPOD / "link" / "tests" / "main.cpp", SIDEPOD / "podlinkd" / "tests" / "test_imuhold.cpp"]
  r = subprocess.run([*cxx, "-std=c++17", "-O1", "-Wall", "-Wextra", "-pthread", "-o", str(exe), *map(str, srcs)], capture_output=True, text=True)
  assert r.returncode == 0, r.stderr[-4000:]
  r = subprocess.run([str(exe)], capture_output=True, text=True, timeout=120)
  assert r.returncode == 0, r.stdout[-4000:] + r.stderr[-2000:]
  assert "0 failures" in r.stdout and "imuhold_warm_up" in r.stdout
