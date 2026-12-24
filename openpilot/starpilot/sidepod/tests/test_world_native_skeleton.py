"""The native world tracker is in libpodtrack.so: the library loads, exports every function of podtrack_world.h and has the header's interface version.

A missing or stale library FAILS here (no skip).  Uses no test-only symbol, so it also runs where the test interface is not built."""
import ctypes as C
import re
from pathlib import Path

from openpilot.starpilot.sidepod.track import native as N

HEADER = (Path(__file__).parents[1] / "track" / "native" / "podtrack_world.h").read_text()


def test_the_library_exports_every_function_of_the_header():
  names = re.findall(r"^PT_API\s+[\w\s\*]+?\b(pw_\w+)\s*\(", HEADER, re.M)
  assert len(names) >= 14, names
  lib = N.lib()
  assert not [n for n in names if not hasattr(lib, n)]


def test_interface_version_and_struct_numbers():
  lib = N.lib()
  assert lib.pw_abi() == int(re.search(r"#define PW_ABI (\d+)", HEADER).group(1))
  lib.pw_sizeof.argtypes = [C.c_int]
  assert all(lib.pw_sizeof(i) > 0 for i in range(10))
  assert lib.pw_sizeof(-1) == -1 and lib.pw_sizeof(10) == -1
