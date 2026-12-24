"""The constants of the native world tracker equal the Python reference's: the checked-in world_config.def is what the generator writes today, and the
built library was compiled from it."""
import ctypes as C
import math

from openpilot.starpilot.sidepod.track import native as N
from openpilot.starpilot.sidepod.track.native.tools import gen_world_config as G


def test_world_config_def_is_up_to_date():
  assert G.OUT.read_text() == G.text(), "run track/native/tools/gen_world_config.py"


def test_library_constants_equal_the_reference():
  lib = N.lib()
  lib.pw_config_name.argtypes = [C.c_int]
  lib.pw_config_name.restype = C.c_char_p
  lib.pw_config_default.argtypes = [C.c_int]
  lib.pw_config_default.restype = C.c_double
  want = [(name, float(value)) for _, _, name, value in G.constants()]
  assert lib.pw_config_count() == len(want)
  assert [(lib.pw_config_name(i).decode(), lib.pw_config_default(i)) for i in range(len(want))] == want
  assert lib.pw_config_name(len(want)) is None and lib.pw_config_name(-1) is None
  assert math.isnan(lib.pw_config_default(len(want)))
