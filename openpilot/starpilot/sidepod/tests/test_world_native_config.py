"""The constants of the native world tracker equal the Python reference's: the checked-in world_config.def is what the generator writes today, and the
built library was compiled from it."""
import ctypes as C
import dataclasses
import math

from openpilot.starpilot.sidepod.track import native as N
from openpilot.starpilot.sidepod.tests.tools import gen_world_config as G
from openpilot.starpilot.sidepod.track.world.rules import ZoneRules


def test_world_config_def_is_up_to_date():
  assert G.OUT.read_text() == G.text(), "run tests/tools/gen_world_config.py"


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


def test_library_safety_rules_equal_the_reference():
  """names, order and defaults of world_rules.def are those of rules.ZoneRules (NaN = None)."""
  lib = N.lib()
  lib.pw_rules_name.argtypes, lib.pw_rules_name.restype = [C.c_int], C.c_char_p
  lib.pw_rules_default.argtypes, lib.pw_rules_default.restype = [C.c_int], C.c_double
  want = [(f.name, None if f.default is None else float(f.default)) for f in dataclasses.fields(ZoneRules)]
  assert lib.pw_rules_count() == len(want)
  got = [(lib.pw_rules_name(i).decode(), lib.pw_rules_default(i)) for i in range(len(want))]
  assert [(n, None if math.isnan(v) else v) for n, v in got] == want
  assert lib.pw_rules_name(len(want)) is None and lib.pw_rules_name(-1) is None
  assert math.isnan(lib.pw_rules_default(len(want)))
